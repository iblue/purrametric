//! How far the relations of a solved sketch are off, measured from the places of its points and the radii of its
//! circles alone, without the residuals of the solver.

use std::f64::consts::PI;

use pm_geometric_algorithms::prelude::*;
use pm_numerics::{Vec2, Vec3};
use pm_sketch::{
    Constraint, EntityGeometry, EntityId, GeometricConstraint as G, Sketch, SketchPointId, ValueConstraint as V,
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

/// How far `p` lies from the straight line through two points.
fn from_line(p: Vec3, [a, b]: [Vec3; 2]) -> f64 {
    (p - a).cross(b - a).length() / (b - a).length()
}

/// The angle between two directions, in [0, π].
fn angle(a: Vec3, b: Vec3) -> f64 {
    pm_numerics::atan2(a.cross(b).length(), a.dot(b))
}

/// How far two circles, or a line and a circle, are from touching.
fn from_touching(s: &Sketch, a: EntityId, b: EntityId) -> Option<f64> {
    if let (Some((p, r)), Some((q, t))) = (round(s, a), round(s, b)) {
        let apart = p.dist(q);
        return Some((apart - (r + t)).abs().min((apart - (r - t).abs()).abs()));
    }
    let (line, (center, radius)) = line(s, a).zip(round(s, b)).or(line(s, b).zip(round(s, a)))?;
    Some((from_line(center, line) - radius).abs())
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
            (Some(line), _) => from_line(p(point), line),
            (_, Some((center, radius))) => (p(point).dist(center) - radius).abs(),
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
        Constraint::Value(V::Radius { circle, value }) => (round(s, circle)?.1 - value).abs(),
        Constraint::Value(V::Diameter { circle, value }) => (2.0 * round(s, circle)?.1 - value).abs(),
        _ => return None,
    })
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
        _ => false,
    })
}
