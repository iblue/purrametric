//! The start points of two tubes of one radius about middle curves in one plane, in closed form, the way of the tubes
//! (see the deviations of the module above): two tori about parallel axes in one middle plane, or a torus and a
//! cylinder whose axis lies in that plane. The rounds of two edges of a planar profile that meet at a kink are such a
//! pair, their mitre a branch of it.
//!
//! A point at the height z over the plane, with the point q in the plane under it, lies on a tube where its offset δ
//! from the middle curve (from a circle of radius R the distance from the centre less R, from a line the signed
//! distance) has δ² + z² = r². On both tubes |δ₁| = |δ₂|: q lies on one of two conics, whatever z is, and z follows
//! from δ. For two circles these are ρ₁ − ρ₂ = R₁ − R₂ and ρ₁ + ρ₂ = R₁ + R₂ with the foci at the centres, for a circle
//! and a line the parabolas with the focus at the centre. They meet where the middle curves cross, and there the tubes
//! touch in two points at the heights ±r, where four half branches cross.
//!
//! Why: the search for start points needs what the conics give at once. Where two edges meet at a shallow kink, the
//! tubes stay nearly tangent along the whole mitre, with the normals only k · w / r apart at the distance w from the
//! plane of the touches (k the angle of the kink), and the normal cones of the pieces separate only below a size of
//! about k · w: the implicit way laid out more than [`SUBDIVISION_MAX_PAIRS`](super::SUBDIVISION_MAX_PAIRS) pieces at
//! a kink of 2.4°, growing with 1 / k.
//!
//! The start points are finite and in closed form: where a conic crosses a rim of the range of either tube, where its
//! height changes sign (|δ| = r) and, for an ellipse that stays within |δ| < r and so forms two closed branches, on the
//! line of the centres. Every branch within the ranges holds one of them: it ends on a rim of a range, or it closes;
//! a branch that closes either changes the sign of its height, or runs around a whole ellipse. The special case of the
//! implicit way, tested against the general way.
//!
//! Decision: a way of the search for start points, not a closed form of the branches: the curves on the tubes have no
//! type of their own, and tracing them from the start points keeps every decision about the ends of a branch in one
//! place. Rejected: a larger limit of pieces, which grows with 1 / k and still pays for the subdivision; finding the
//! touches during the subdivision, where the pieces around them are the expensive ones.
//!
//! Where the middle curves touch (a line that runs tangentially into an arc, two arcs in an S) the two conics fall
//! together but for one that degenerates to the line across both curves at the touch: there the tubes share a whole
//! circle of the tube, and touch along it. That circle is a touch along a curve, known exactly, a tangential branch
//! from the start; where a branch of the other conic reaches it, the classification of the singular points finds its
//! end as for any touch along a rim. Rejected: leaving such a pair to the implicit way, whose normal cones never
//! separate along the circle: 150,000 pieces where the rounds of a line and an arc of 1.6 mm with r = 9.5 meet.

use std::cmp::Ordering;
use std::f64::consts::TAU;

use pm_geometry::{Curve, CurveEval, Frame, Line2, PCurve, ParameterAxis, Surface, SurfaceEval};
use pm_numerics::{Box2, Comparison, Vec2, Vec3, classify, compare_exact, compare_with_tolerance, larger_exact, sqrt};

use super::{Candidate, KnownTouch, Search};
use crate::curve_distance::project;
use crate::march::{GuidePoint, Side};
use crate::surface_surface::{Geometry, Raw};
use crate::{Contact, Hints, IntersectionError, surface_distance};

/// The curve a tube runs about, in the coordinates of the common plane.
///
/// Invariant: `normal` is a unit vector across the axis. Established by [`Middle::of`].
#[derive(Clone, Copy, Debug)]
enum Middle {
    /// The circle about `centre` of the signed radius of a torus.
    Circle { centre: Vec2, radius: f64 },
    /// The axis of a cylinder through `point`.
    Line { point: Vec2, normal: Vec2 },
}

/// A line across a middle curve, on which the offset from that curve is the distance from `base`, with its sign along
/// `direction`: a rim of a range along the circle of a tube.
#[derive(Clone, Copy, Debug)]
struct Across {
    base: Vec2,
    direction: Vec2,
}

impl Middle {
    /// The middle curve of `surface` in the coordinates of `plane`; empty where it is no torus and no cylinder.
    fn of(surface: &Surface, plane: &Frame) -> Option<Middle> {
        match surface {
            Surface::Torus(t) => Some(Middle::Circle {
                centre: plane.local(t.frame().origin()).xy(),
                radius: t.major(),
            }),
            Surface::Cylinder(c) => {
                let along = plane
                    .local_vector(c.frame().z())
                    .xy()
                    .normalized()
                    .expect("the axis of the cylinder lies in the plane");
                Some(Middle::Line {
                    point: plane.local(c.frame().origin()).xy(),
                    normal: along.perpendicular(),
                })
            }
            _ => None,
        }
    }

    /// The offset δ of `q` from the curve.
    fn offset(&self, q: Vec2) -> f64 {
        match *self {
            Middle::Circle { centre, radius } => (q - centre).length() - radius,
            Middle::Line { point, normal } => (q - point).dot(normal),
        }
    }

    /// The points that lie at the offset `at` from this curve and at the offset `other_at` from `other`.
    fn offsets_meet(&self, at: f64, other: &Middle, other_at: f64) -> Option<[Vec2; 2]> {
        match (*self, *other) {
            (Middle::Circle { centre: c1, radius: r1 }, Middle::Circle { centre: c2, radius: r2 }) => {
                Vec2::circles_meet(c1, r1 + at, c2, r2 + other_at)
            }
            (Middle::Line { point, normal }, Middle::Circle { centre, radius }) => {
                Vec2::line_meets_circle(normal, point.dot(normal) + at, centre, radius + other_at)
            }
            (Middle::Circle { .. }, Middle::Line { .. }) => other.offsets_meet(other_at, self, at),
            (Middle::Line { .. }, Middle::Line { .. }) => None,
        }
    }

    /// The offset λ along the line `line` at which the offset from this curve is `sign` · λ: where the distance from
    /// the centre R + sign · λ squared gives a linear equation for λ, or the offset from the axis one directly. Empty
    /// where the line runs along a parabola to infinity.
    fn along(&self, line: Across, sign: f64) -> Option<f64> {
        let lambda = match *self {
            Middle::Circle { centre, radius } => {
                let w = line.base - centre;
                (radius * radius - w.dot(w)) / (2.0 * (w.dot(line.direction) - radius * sign))
            }
            Middle::Line { point, normal } => (line.base - point).dot(normal) / (sign - line.direction.dot(normal)),
        };
        lambda.is_finite().then_some(lambda)
    }

    /// The point where the curve touches `other` within the tolerance `tol`, a distance of the centres or of the centre
    /// from the line against the radii; empty where it does not.
    fn touch(&self, other: &Middle, tol: f64) -> Option<Vec2> {
        let within = |gap: f64| classify(gap, tol) == Comparison::Within;
        match (*self, *other) {
            (Middle::Circle { centre: c1, radius: r1 }, Middle::Circle { centre: c2, radius: r2 }) => {
                let d = (c2 - c1).length();
                if !within(d - (r1 + r2).abs()) && !within(d - (r1 - r2).abs()) {
                    return None;
                }
                let e = (c2 - c1).normalized()?;
                // Of the two points of the first circle on the line of the centres, the one on the second.
                [c1 + e * r1, c1 - e * r1]
                    .into_iter()
                    .find(|&q| within(other.offset(q)))
            }
            (Middle::Line { point, normal }, Middle::Circle { centre, radius }) => {
                let d = (centre - point).dot(normal);
                within(d.abs() - radius.abs()).then(|| centre - normal * d)
            }
            (Middle::Circle { .. }, Middle::Line { .. }) => other.touch(self, tol),
            (Middle::Line { .. }, Middle::Line { .. }) => None,
        }
    }
}

/// Two tubes of one radius about middle curves in one plane, see the module.
///
/// Invariant: `plane` is the frame of a torus of the pair, `middles` the curves of the surfaces a and b in it, which
/// do not share their circle, and `touch` the point where they touch, if they do. Established by [`Tubes::of`].
///
/// # Cost
/// About 200 bytes, `Copy`.
#[derive(Clone, Copy, Debug)]
pub(super) struct Tubes {
    plane: Frame,
    middles: [Middle; 2],
    touch: Option<Vec2>,
    radius: f64,
}

impl Tubes {
    /// The tubes `a` and `b`, if they are such a pair by the rules for positions over the size `size` with the
    /// tolerance `tol`: axes parallel (a torus) or perpendicular (a cylinder to a torus) to the normal of the middle
    /// plane, the centres or axes in it, the radii equal, and no circles about one centre. Two cylinders have their
    /// closed form.
    ///
    /// # Cost
    /// O(1).
    pub(super) fn of(a: &Surface, b: &Surface, size: f64, tol: f64) -> Option<Tubes> {
        let (plane, r_a, r_b) = match (a, b) {
            (Surface::Torus(x), Surface::Torus(y)) => {
                let (fx, fy) = (x.frame(), y.frame());
                if !fx.z().is_parallel_within(fy.z(), size, tol)
                    || classify((fy.origin() - fx.origin()).dot(fx.z()), tol) != Comparison::Within
                {
                    return None;
                }
                (*fx, x.minor(), y.minor())
            }
            (Surface::Torus(t), Surface::Cylinder(c)) | (Surface::Cylinder(c), Surface::Torus(t)) => {
                let (ft, fc) = (t.frame(), c.frame());
                if !ft.z().is_perpendicular_within(fc.z(), size, tol)
                    || classify((fc.origin() - ft.origin()).dot(ft.z()), tol) != Comparison::Within
                {
                    return None;
                }
                let (r_t, r_c) = (t.minor(), c.radius());
                if matches!(a, Surface::Torus(_)) {
                    (*ft, r_t, r_c)
                } else {
                    (*ft, r_c, r_t)
                }
            }
            _ => return None,
        };
        if compare_with_tolerance(r_a, r_b, tol) != Comparison::Within {
            return None;
        }
        let middles = [Middle::of(a, &plane)?, Middle::of(b, &plane)?];
        let concentric = match middles {
            [Middle::Circle { centre: c1, .. }, Middle::Circle { centre: c2, .. }] => c1.coincides(c2, tol),
            _ => false,
        };
        (!concentric).then(|| Tubes {
            plane,
            middles,
            touch: middles[0].touch(&middles[1], tol),
            radius: r_a,
        })
    }

    /// The point of space over `q` at the height `z`, if it lies on both tubes within the tolerance: what squaring gave
    /// beside the solutions is none.
    fn on_both(&self, q: Vec2, z: f64, tol: f64) -> Option<Vec3> {
        let on = |m: &Middle| {
            let d = m.offset(q);
            classify(sqrt(d * d + z * z) - self.radius, tol) == Comparison::Within
        };
        (on(&self.middles[0]) && on(&self.middles[1])).then(|| self.plane.global(q.with_z(z)))
    }

    /// The points of both tubes over the line `line` across the curve of `side`: at the offset λ from that curve and ±λ
    /// from the other one, at both heights.
    fn over_line(&self, side: usize, line: Across, tol: f64, out: &mut Vec<Vec3>) {
        for sign in [1.0, -1.0] {
            let Some(lambda) = self.middles[1 - side].along(line, sign) else {
                continue;
            };
            if classify(lambda.abs() - self.radius, tol) == Comparison::Greater {
                continue;
            }
            let height = sqrt(larger_exact(
                self.radius * self.radius - lambda * lambda,
                0.0,
                "a square of a height within the tolerance of the middle plane, 0 where it falls below; a tie changes \
                 nothing",
            ));
            let q = line.base + line.direction * lambda;
            for z in [height, -height] {
                out.extend(self.on_both(q, z, tol));
            }
        }
    }

    /// The points of both tubes at the offset `at` from the curve of `side` and the height `z`.
    fn at_offset(&self, side: usize, at: f64, z: f64, tol: f64, out: &mut Vec<Vec3>) {
        for other_at in [at, -at] {
            let Some(points) = self.middles[side].offsets_meet(at, &self.middles[1 - side], other_at) else {
                continue;
            };
            for q in points {
                out.extend(self.on_both(q, z, tol));
            }
        }
    }

    /// The start points on the rims of the range `range` of the surface `surface` of `side`, see the module: a rim
    /// along the middle curve has one offset and one height, one across it is a line.
    fn on_rims(&self, side: usize, surface: &Surface, range: Box2, tol: f64, out: &mut Vec<Vec3>) {
        let rims = rim_lines(surface, range, &self.plane);
        for line in rims.across {
            self.over_line(side, line, tol, out);
        }
        for p in rims.along {
            self.at_offset(side, self.middles[side].offset(p.xy()), p.z, tol, out);
        }
    }

    /// Where the middle curves cross, in the plane: the tubes touch at the heights ±r over these points. None where
    /// they touch instead, as the circle of the tube holds those points.
    fn crossings(&self) -> Option<[Vec2; 2]> {
        match self.touch {
            Some(_) => None,
            None => self.middles[0].offsets_meet(0.0, &self.middles[1], 0.0),
        }
    }

    /// The circle of the tube both share over the touch `q` of their middle curves, as a tangential branch: the
    /// circle as the parameter line of a, and on b with the angle of b running with or against it.
    fn touch_circle(&self, a: &Surface, b: &Surface, q: Vec2) -> Option<Raw> {
        let line_a = self.circle_line(a, q);
        let line_b = self.circle_line(b, q);
        let curve = a.parameter_line(line_a.0, line_a.1)?;
        let Curve::Circle(on_b) = b.parameter_line(line_b.0, line_b.1)? else {
            return None;
        };
        // The angle on the circle of b at t = 0, and whether it runs with the circle of a.
        let start = on_b.frame().local(curve.eval(0.0)).xy().azimuth();
        let turn = match classify(
            curve.derivative(0.0).dot(on_b.derivative(start)),
            self.radius * self.radius / 2.0,
        ) {
            Comparison::Greater => 1.0,
            Comparison::Less => -1.0,
            Comparison::Within => return None,
        };
        Some(Raw::exact(
            curve,
            PCurve::Line2(circle_pcurve(line_a, 0.0, 1.0)),
            PCurve::Line2(circle_pcurve(line_b, start, turn)),
            (0.0, TAU),
            true,
            Contact::Tangential,
        ))
    }

    /// Which parameter line of the tube `surface` is its circle over the point `q` of its middle curve, the line and
    /// the value of the other parameter.
    fn circle_line(&self, surface: &Surface, q: Vec2) -> (ParameterAxis, f64) {
        let p = self.plane.global(q.with_z(0.0));
        match surface {
            Surface::Torus(t) => {
                let local = t.frame().local(p).xy();
                // The point lies at R along the direction r(u), for R < 0 opposite to it.
                let opposite = compare_exact(t.major(), 0.0, "the stored radius, whose sign is that of the type")
                    == Ordering::Less;
                (ParameterAxis::V, if opposite { local * -1.0 } else { local }.azimuth())
            }
            Surface::Cylinder(c) => (ParameterAxis::U, (p - c.frame().origin()).dot(c.frame().z())),
            _ => unreachable!("the way of the tubes takes tori and cylinders"),
        }
    }

    /// The start points on a closed ellipse: on the line of the centres of two circles, where every such ellipse has
    /// its vertices.
    fn on_line_of_centres(&self, tol: f64, out: &mut Vec<Vec3>) {
        let [
            Middle::Circle { centre: c1, radius: r1 },
            Middle::Circle { centre: c2, .. },
        ] = self.middles
        else {
            return;
        };
        let Some(direction) = (c2 - c1).normalized() else {
            return;
        };
        for direction in [direction, direction * -1.0] {
            let base = c1 + direction * r1;
            self.over_line(0, Across { base, direction }, tol, out);
        }
    }
}

/// The curve of the circle `line` of a tube in its parameter plane, the angle `start` + `turn` · t at t.
fn circle_pcurve((axis, at): (ParameterAxis, f64), start: f64, turn: f64) -> Line2 {
    match axis {
        ParameterAxis::V => Line2::new(Vec2::new(at, start), Vec2::new(0.0, turn)),
        ParameterAxis::U => Line2::new(Vec2::new(start, at), Vec2::new(turn, 0.0)),
    }
}

/// The rims of a range: those across the middle curve as lines, those along it as one of their points in the
/// coordinates of the plane, its offset and height being those of the whole rim.
struct RimLines {
    across: [Across; 2],
    along: [Vec3; 2],
}

/// The rims of `range` on the torus or the cylinder `surface` in the coordinates of `plane`.
///
/// # Preconditions
/// `surface` is a torus or a cylinder.
fn rim_lines(surface: &Surface, range: Box2, plane: &Frame) -> RimLines {
    let (min, max) = (range.min, range.max);
    let at = |u: f64, v: f64| plane.local(surface.eval(u, v));
    match surface {
        Surface::Torus(t) => RimLines {
            across: [min.x, max.x].map(|u| {
                let direction = plane.local_vector(t.frame().radial(u)).xy();
                Across {
                    base: plane.local(t.frame().origin()).xy() + direction * t.major(),
                    direction,
                }
            }),
            along: [at(min.x, min.y), at(min.x, max.y)],
        },
        Surface::Cylinder(c) => RimLines {
            across: [min.y, max.y].map(|v| {
                let along = plane.local_vector(c.frame().z()).xy();
                Across {
                    base: plane.local(c.frame().origin() + c.frame().z() * v).xy(),
                    direction: along.perpendicular(),
                }
            }),
            along: [at(min.x, min.y), at(max.x, min.y)],
        },
        _ => unreachable!("the way of the tubes takes tori and cylinders"),
    }
}

impl Search<'_> {
    /// The start points of the way of the tubes and the candidates for singular points where the middle curves cross,
    /// see the module, and to `touches` the circle along which they touch. Nothing beyond the ranges: such a seed
    /// starts no branch.
    ///
    /// # Cost
    /// O(1): at most about a hundred points in closed form, per point a projection onto each surface.
    fn tube_start_points(&self, tubes: &Tubes, touches: &mut Vec<Raw>) -> (Vec<GuidePoint>, Vec<Candidate>) {
        let tol = self.tol;
        touches.extend(tubes.touch.and_then(|q| tubes.touch_circle(self.a, self.b, q)));
        let mut points = Vec::new();
        for (side, which) in [Side::A, Side::B].into_iter().enumerate() {
            tubes.on_rims(side, self.pair.surface(which), self.uv(which), tol, &mut points);
        }
        for at in [tubes.radius, -tubes.radius] {
            tubes.at_offset(0, at, 0.0, tol, &mut points);
        }
        tubes.on_line_of_centres(tol, &mut points);
        let starts = points.into_iter().filter_map(|p| self.on_ranges(p)).collect();
        let mut candidates = Vec::new();
        for q in tubes.crossings().into_iter().flatten() {
            for z in [tubes.radius, -tubes.radius] {
                if let Some(point) = self.on_ranges(tubes.plane.global(q.with_z(z))) {
                    candidates.push(Candidate {
                        point,
                        ends: Vec::new(),
                    });
                }
            }
        }
        (starts, candidates)
    }

    /// The point `p` with its feet on both surfaces, if it lies within the tolerance of both over their ranges.
    ///
    /// # Cost
    /// One projection, and a second one where the first finds it on its surface.
    fn on_ranges(&self, p: Vec3) -> Option<GuidePoint> {
        let foot = |surface: &Surface, range: Box2| {
            let (uv, distance) = surface_distance::project(surface, p, range);
            (classify(distance, self.tol) == Comparison::Within).then_some(uv)
        };
        let uv_a = foot(self.a, self.region.uv_a)?;
        let uv_b = foot(self.b, self.region.uv_b)?;
        Some(GuidePoint {
            position: p,
            uv_a,
            uv_b,
        })
    }

    /// The intersection by the way of the tubes: where the middle curves cross within the ranges, first from the
    /// crossings alone, whose half branches reach what most pairs hold, and from the start points only where one of
    /// them lies on none of those branches.
    ///
    /// Why: a start on a branch through a crossing traces it once, and the crossing replaces it by its halves, traced
    /// again from beside the crossing. About the corner of a block most branches are of that kind, and tracing them
    /// twice cost 60 % more marching steps than the implicit way, which finds the crossing from its hint and no start
    /// on such a branch. Rejected: leaving out the starts where the middle curves cross within the ranges: a branch of
    /// the other sign of the height, or one beyond a rim that cuts a conic in two, has no crossing to start from.
    ///
    /// # Errors
    /// As for [`traced`](super::traced).
    pub(super) fn traced_as_tubes(
        &self,
        tubes: &Tubes,
        hints: &Hints,
        zones: &[KnownTouch],
    ) -> Result<Geometry, IntersectionError> {
        let mut touches = Vec::new();
        let (starts, candidates) = self.tube_start_points(tubes, &mut touches);
        // What tracing from the crossings alone left undecided goes with it where the starts trace anew.
        let before = self.uncertain.borrow().len();
        if !candidates.is_empty()
            && let Ok(found) = self.trace(Vec::new(), candidates.clone(), touches.clone(), hints, zones, false)
            && starts.iter().all(|s| {
                found.branches.iter().any(|b| {
                    classify(project(&b.curve, s.position, b.t0, b.t1).1, self.tol + b.deviation) == Comparison::Within
                })
            })
        {
            return Ok(found);
        }
        self.uncertain.borrow_mut().truncate(before);
        self.trace(starts, candidates, touches, hints, zones, false)
    }
}
