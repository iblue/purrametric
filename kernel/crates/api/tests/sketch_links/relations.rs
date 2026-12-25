//! How far the relations of a solved sketch are off, measured from the places of its points and the radii of its
//! circles alone, without the residuals of the solver.

use std::f64::consts::PI;

use pm_geometric_algorithms::prelude::*;
use pm_geometry::CurveEval;
use pm_numerics::{Vec2, Vec3};
use pm_sketch::{
    Constraint, EntityGeometry, EntityId, GeometricConstraint as G, Sketch, SketchPointId, SketchSpace,
    ValueConstraint as V,
};

/// Where a point lies in the coordinates of the sketch.
fn place(s: &Sketch, point: SketchPointId) -> Vec3 {
    s.point(point).position
}

/// The ends of a line; none of another entity.
fn line(s: &Sketch, entity: EntityId) -> Option<[Vec3; 2]> {
    match &s.entity(entity).geometry {
        EntityGeometry::Line(l) => Some([place(s, l.start), place(s, l.end)]),
        _ => None,
    }
}

/// The centre and the radius of a circle or an arc; none of another entity.
fn round(s: &Sketch, entity: EntityId) -> Option<(Vec3, f64)> {
    match &s.entity(entity).geometry {
        EntityGeometry::Circle(c) => Some((place(s, c.center), c.radius)),
        EntityGeometry::Arc(a) => {
            let center = place(s, a.center);
            Some((center, place(s, a.start).dist(center)))
        }
        _ => None,
    }
}

/// The start, the end, the apex and the shoulder of a conic; none of another entity.
fn conic(s: &Sketch, entity: EntityId) -> Option<[Vec3; 4]> {
    match &s.entity(entity).geometry {
        EntityGeometry::Conic(c) => Some([c.start, c.end, c.apex, c.shoulder].map(|p| place(s, p))),
        _ => None,
    }
}

/// The point of the median of the triangle of a conic at the fraction `rho` of the way from the chord to the apex.
fn on_median([start, end, apex, _]: [Vec3; 4], rho: f64) -> Vec3 {
    let middle = (start + end) * 0.5;
    middle + (apex - middle) * rho
}

/// How far `p` lies from the whole conic, which its arc runs on along beyond both ends, to first order. With a, b and c
/// the shares of the start, the apex and the end in `p`, the conic is b² = (2ω)²·a·c, where ω = ρ / (1 − ρ).
fn from_whole([start, end, apex, shoulder]: [Vec3; 4], p: Vec3) -> f64 {
    let normal = (apex - start).cross(end - start);
    let share = |from: Vec3, to: Vec3, q: Vec3| (to - from).cross(q - from).dot(normal) / normal.dot(normal);
    let middle = (start + end) * 0.5;
    let rho = shoulder.dist(middle) / apex.dist(middle);
    let weight = 2.0 * rho / (1.0 - rho);
    let value = |q: Vec3| {
        let (a, b, c) = (share(apex, end, q), share(end, start, q), share(start, apex, q));
        b * b - weight * weight * a * c
    };
    // The equation is quadratic, so that central differences are its derivatives, with any step.
    let step = start.dist(end);
    let slope = |along: Vec3| (value(p + along * step) - value(p - along * step)) / (2.0 * step);
    value(p).abs() / Vec2::new(slope(Vec3::X), slope(Vec3::Y)).length()
}

/// How far `p` lies from the straight line through two points.
fn from_line(p: Vec3, [a, b]: [Vec3; 2]) -> f64 {
    (p - a).cross(b - a).length() / (b - a).length()
}

/// The angle between two directions, in [0, π].
fn angle(a: Vec3, b: Vec3) -> f64 {
    pm_numerics::atan2(a.cross(b).length(), a.dot(b))
}

/// How far a conic is from touching a line, a circle or an arc at one of its ends: the end from the curve, or the leg
/// there from its tangent.
fn conic_from_touching(s: &Sketch, conic: [Vec3; 4], other: EntityId) -> Option<f64> {
    let [start, end, apex, _] = conic;
    let at = |end: Vec3| -> Option<f64> {
        if let Some((center, radius)) = round(s, other) {
            let from_end = (end.dist(center) - radius).abs();
            return Some(from_end.max((from_line(center, [end, apex]) - radius).abs()));
        }
        let ends = line(s, other)?;
        let (leg, along) = (apex - end, ends[1] - ends[0]);
        let turned = leg.cross(along).length() / leg.length().max(along.length());
        Some(from_line(end, ends).max(turned))
    };
    Some(at(start)?.min(at(end)?))
}

/// Whether two conics leave a point with the same tangent and the same curvature, as a conic and its image across the
/// normal of one of its ends do: which of the two lies inside there the regions do not tell.
pub fn osculate(s: &Sketch, a: EntityId, b: EntityId) -> bool {
    // The curvature at an end is |a × e| / (2ω²·|a|³), with a from the end to the apex, e to the other end and
    // ω = ρ / (1 − ρ).
    let ends = |entity: EntityId| -> Option<[(Vec3, Vec3, f64); 2]> {
        let [start, end, apex, shoulder] = conic(s, entity)?;
        let middle = (start + end) * 0.5;
        let rho = shoulder.dist(middle) / apex.dist(middle);
        let weight = rho / (1.0 - rho);
        Some([(start, end), (end, start)].map(|(at, other)| {
            let leg = apex - at;
            let reach = leg.length();
            let curvature = leg.cross(other - at).z / (2.0 * weight * weight * reach * reach * reach);
            (at, leg * (1.0 / reach), curvature)
        }))
    };
    let (Some(a), Some(b)) = (ends(a), ends(b)) else {
        return false;
    };
    a.iter().any(|(p, u, k)| {
        let same = |(q, v, l): &(Vec3, Vec3, f64)| {
            p.dist(*q) < 1e-5 && u.dist(*v) < 1e-6 && (k - l).abs() < 1e-6 * k.abs().max(l.abs())
        };
        b.iter().any(same)
    })
}

/// How far two circles, a line and a circle, or a conic and one of them are from touching.
fn from_touching(s: &Sketch, a: EntityId, b: EntityId) -> Option<f64> {
    match (conic(s, a), conic(s, b)) {
        (Some(conic), None) => return conic_from_touching(s, conic, b),
        (None, Some(conic)) => return conic_from_touching(s, conic, a),
        _ => {}
    }
    if let (Some((p, r)), Some((q, t))) = (round(s, a), round(s, b)) {
        let apart = p.dist(q);
        return Some((apart - (r + t)).abs().min((apart - (r - t).abs()).abs()));
    }
    let (line, (center, radius)) = line(s, a).zip(round(s, b)).or(line(s, b).zip(round(s, a)))?;
    Some((from_line(center, line) - radius).abs())
}

/// How far two curves that share an end are from running on in one another there, in mm: how far the shorter one, as long
/// as its chord, turns from the other. None where they share none or one of them has no curve.
fn from_running_on(s: &Sketch, a: EntityId, b: EntityId) -> Option<f64> {
    let ends = |entity: EntityId| s.entity(entity).geometry.ends().map(|(start, end)| [start, end]);
    let ([a0, a1], of_b) = (ends(a)?, ends(b)?);
    let shared = [a0, a1].into_iter().find(|p| of_b.contains(p))?;
    let leaving = |entity: EntityId| {
        let curve = s.entity_curve(entity).ok()??;
        let t = if ends(entity)?[0] == shared { curve.t0 } else { curve.t1 };
        let [start, end] = ends(entity)?.map(|p| place(s, p));
        Some((curve.curve.derivative(t).normalized()?, start.dist(end)))
    };
    let ((u, long), (v, wide)) = (leaving(a)?, leaving(b)?);
    Some(u.cross(v).length() * long.min(wide))
}

/// The normal of a plane of the sketch and a point on it; none of another entity.
fn plane(s: &Sketch, entity: EntityId) -> Option<(Vec3, Vec3)> {
    match &s.entity(entity).geometry {
        EntityGeometry::FixedPlane(plane) => Some((plane.normal, plane.origin)),
        _ => None,
    }
}

/// How far a relation is off, in mm: an angle by what it makes at the end of the shorter line. None for a relation that
/// is not measured here.
pub fn off(s: &Sketch, relation: &Constraint<SketchPointId, EntityId>) -> Option<f64> {
    let p = |point: SketchPointId| place(s, point);
    let along = |entity: EntityId| line(s, entity).map(|[a, b]| b - a);
    let shorter = |a: Vec3, b: Vec3| a.length().min(b.length());
    Some(match *relation {
        Constraint::Geometric(G::HorizontalLine { line }) => {
            let d = along(line)?;
            Vec2::new(d.y, d.z).length()
        }
        Constraint::Geometric(G::VerticalLine { line }) => {
            let d = along(line)?;
            Vec2::new(d.x, d.z).length()
        }
        Constraint::Geometric(G::DepthLine { line }) => {
            let d = along(line)?;
            Vec2::new(d.x, d.y).length()
        }
        Constraint::Geometric(G::DepthPoints { a, b }) => {
            let d = p(b) - p(a);
            Vec2::new(d.x, d.y).length()
        }
        Constraint::Geometric(G::PointOnPlane { point, plane: on }) => {
            let (normal, origin) = plane(s, on)?;
            (p(point) - origin).dot(normal).abs()
        }
        Constraint::Geometric(G::LineOnPlane { line: l, plane: on }) => {
            let (normal, origin) = plane(s, on)?;
            let [a, b] = line(s, l)?.map(|end| (end - origin).dot(normal).abs());
            a.max(b)
        }
        Constraint::Geometric(G::Parallel { line_a, line_b }) => {
            let (a, b) = (along(line_a)?, along(line_b)?);
            a.cross(b).length() / a.length().max(b.length())
        }
        Constraint::Geometric(G::Perpendicular { line_a, line_b }) => {
            let (a, b) = (along(line_a)?, along(line_b)?);
            a.dot(b).abs() / a.length().max(b.length())
        }
        Constraint::Geometric(G::Collinear { line_a, line_b }) => {
            // The ends of the shorter line from the longer one.
            let (a, b) = (line(s, line_a)?, line(s, line_b)?);
            let is_first = a[0].dist(a[1]) > b[0].dist(b[1]);
            let (long, short) = if is_first { (a, b) } else { (b, a) };
            from_line(short[0], long).max(from_line(short[1], long))
        }
        // In space two curves touch where they end together, and circles in two planes are no measure for it.
        Constraint::Geometric(
            G::Tangent { curve_a, curve_b } | G::CurvatureContinuous { curve_a, curve_b } | G::G3 { curve_a, curve_b },
        ) if s.space() == SketchSpace::Spatial => from_running_on(s, curve_a, curve_b)?,
        Constraint::Geometric(G::Tangent { curve_a, curve_b }) => from_touching(s, curve_a, curve_b)?,
        Constraint::Geometric(G::Concentric { a, b }) => round(s, a)?.0.dist(round(s, b)?.0),
        Constraint::Geometric(G::EqualLength { line_a, line_b }) => {
            (along(line_a)?.length() - along(line_b)?.length()).abs()
        }
        Constraint::Geometric(G::EqualDistance { a, b, c, d }) => (p(a).dist(p(b)) - p(c).dist(p(d))).abs(),
        Constraint::Geometric(G::EqualRadius { a, b }) => (round(s, a)?.1 - round(s, b)?.1).abs(),
        Constraint::Geometric(G::Midpoint { point, curve }) => {
            let [a, b] = line(s, curve)?;
            p(point).dist((a + b) * 0.5)
        }
        Constraint::Geometric(G::Symmetric { a, b, line: axis }) => {
            let [from, to] = line(s, axis)?;
            let along = to - from;
            let foot = from + along * ((p(a) - from).dot(along) / along.dot(along));
            (foot + (foot - p(a))).dist(p(b))
        }
        Constraint::Geometric(G::PointOnCurve { point, curve }) => match (line(s, curve), round(s, curve)) {
            _ if let Some(conic) = conic(s, curve) => from_whole(conic, p(point)),
            (Some(line), _) => from_line(p(point), line),
            (_, Some((center, radius))) => {
                // In space the point also lies in the plane of an arc.
                let height = match &s.entity(curve).geometry {
                    EntityGeometry::Arc(arc) => {
                        let [start, mid, end] = [arc.start, arc.mid, arc.end].map(p);
                        let normal = (mid - start).cross(end - start).normalized()?;
                        (p(point) - center).dot(normal).abs()
                    }
                    _ => 0.0,
                };
                (p(point).dist(center) - radius).abs().max(height)
            }
            (None, None) => {
                let curve = s.entity_curve(curve).ok()??;
                let (t, away) = curve.curve.project(p(point), curve.t0, curve.t1);
                // Beyond its ends the curve runs on in a way of its own.
                let is_end = !curve.closed && (t - curve.t0).min(curve.t1 - t) < 1e-9;
                (!is_end).then_some(away)?
            }
        },
        Constraint::Value(V::PointPointDistance { a, b, value }) => (p(a).dist(p(b)) - value).abs(),
        Constraint::Value(V::PointLineDistance { point, line: l, value }) => {
            (from_line(p(point), line(s, l)?) - value).abs()
        }
        Constraint::Value(V::LineLineDistance { line_a, line_b, value }) => {
            let (a, [c, d]) = (line(s, line_a)?, line(s, line_b)?);
            (from_line(c, a) - value).abs().max((from_line(d, a) - value).abs())
        }
        Constraint::Value(V::HorizontalDistance { a, b, value }) => ((p(b) - p(a)).x.abs() - value).abs(),
        Constraint::Value(V::VerticalDistance { a, b, value }) => ((p(b) - p(a)).y.abs() - value).abs(),
        Constraint::Value(V::DepthDistance { a, b, value }) => ((p(b) - p(a)).z.abs() - value).abs(),
        Constraint::Value(V::Angle {
            line_a,
            line_b,
            value,
            supplementary,
        }) => {
            let (a, b) = (along(line_a)?, along(line_b)?);
            let between = angle(a, b);
            let is = if supplementary { PI - between } else { between };
            (is - value).abs() * shorter(a, b)
        }
        Constraint::Value(V::Rho { conic: of, value }) => {
            let conic = conic(s, of)?;
            conic[3].dist(on_median(conic, value))
        }
        Constraint::Value(V::Radius { circle, value }) => (round(s, circle)?.1 - value).abs(),
        Constraint::Value(V::Diameter { circle, value }) => (2.0 * round(s, circle)?.1 - value).abs(),
        _ => return None,
    })
}

/// Whether a constraint of the sketch takes its direction from a line of nearly no length, which a change of the model
/// can leave: what hangs on that direction is only as sure as the ends of the line against its length.
pub fn hangs_on_a_short_line(s: &Sketch) -> bool {
    // A micrometre: an end that is off by the target of the solver, 1e-6 mm, turns a line this long by a thousandth.
    let is_short = |[a, b]: [Vec3; 2]| a.dist(b) < 1e-3;
    let mut taken = s.constraints().flat_map(|(_, c)| c.constraint.directions());
    taken.any(|entity| line(s, entity).is_some_and(is_short))
}

/// Whether an entity of the sketch has nearly no size, which a solve can leave of a line whose ends come to lie on each
/// other: nothing is measured from it.
pub fn has_collapsed(s: &Sketch) -> bool {
    // A hundredth of a millimetre: a direction measured from less is off by more than the relations are checked to.
    let small = |a: SketchPointId, b: SketchPointId| place(s, a).dist(place(s, b)) < 0.01;
    s.entities().any(|(_, e)| match &e.geometry {
        EntityGeometry::Line(l) => small(l.start, l.end),
        EntityGeometry::Arc(a) => small(a.start, a.mid) || small(a.mid, a.end) || small(a.start, a.center),
        EntityGeometry::Circle(c) => c.radius < 0.01,
        EntityGeometry::Conic(c) => {
            let chord = [c.start, c.end].map(|p| place(s, p));
            small(c.start, c.end) || from_line(place(s, c.apex), chord) < 0.01
        }
        _ => false,
    })
}
