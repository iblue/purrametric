//! The ball of a blend that stands still on a closed run: where the offset of one support by the radius collapses to a
//! curve ([`Surface::offset_spine`]) and meets the offset of the other in one point, the path of the centres is that
//! point, and the round is the part of the ball bounded by the curves in which it touches its supports. With a common
//! axis of the Edge and both supports it is the sphere that the folding of a circle gives where the centre lies on the
//! axis; off it the sphere turned about an axis of its own ([`crate::Blended::standing`]), which the folding tries
//! where no common axis folds the Edge ([`Surface::folded_blend`]).

use std::cmp::Ordering;
use std::f64::consts::{FRAC_PI_2, TAU};

use pm_numerics::{
    Box2, CORRECTOR_TARGET, Comparison, LINEAR_RESOLUTION, Newton, Range, Vec2, Vec3, acos, atan2, clamp_exact,
    classify, compare_exact, compare_with_tolerance, cos, same_parameter, sin, sqrt,
};

use crate::blend::{BlendSection, BlendSupport, Blended, ON_AXIS, SupportFoot, foot_on_edge};
use crate::blend_surface::BlendStart;
use crate::circle::Circle;
use crate::curve::Curve;
use crate::eval::{CurveEval, SurfaceEval};
use crate::frame::Frame;
use crate::line::Line;
use crate::periodic::unroll;
use crate::surface::Surface;

/// How many Newton steps [`edge_in_half_plane`] takes at most. Each step turns the edge point by at most a quarter turn
/// about the axis, so that a start anywhere on the turn reaches the neighbourhood of the half plane in two, after which
/// the steps converge quadratically on the angle, which grows monotonically along the edge; the bound leaves room for a
/// slow start where the edge passes close to the axis. Depends on nothing else.
pub(crate) const HALF_PLANE_STEPS: usize = 64;

/// In how many steps the feet of a touch circle on its support are followed around the turn to find the winding of its
/// curve in the parameters of the support ([`crate::Blended::folded_contact`] off a common axis): eight, so that each
/// step turns by an eighth of the circle, well within the reach of Newton from the foot before, and no step comes near
/// half a period of a parameter, which would make the change ambiguous. Depends on nothing else.
pub(crate) const WINDING_STEPS: usize = 8;

/// How a blend touches one of its supports as a whole, where it traces no contact curve along it
/// ([`crate::Blended::touch`]): how a ball that stands still touches its supports, and the pole of a folded blend.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Touch {
    /// In one point: the support lies whole in the strip about it, and its face is consumed.
    Point(Vec3),
    /// Along a circle of the ball: the circle in which a support whose offset collapses to a curve meets the ball about
    /// a point of that curve, or a circle about the common axis. It bounds the round.
    Circle(Circle),
}

impl Touch {
    /// The point of a touch in a point; empty for a circle.
    ///
    /// # Cost
    /// O(1).
    pub fn point(self) -> Option<Vec3> {
        match self {
            Touch::Point(p) => Some(p),
            Touch::Circle(_) => None,
        }
    }
}

/// The ball of a blend whose path of centres is a point, with how it touches its supports left and right
/// ([`crate::SupportSide`]).
///
/// Invariant: every touch lies on the sphere of `radius` about `centre` within the linear resolution. Established by
/// [`StandingBall::between`] and by the folding of a circle with a common axis, which
/// [`crate::Blended::standing_ball`] reads back.
///
/// # Cost
/// The size of two circles, `Copy`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct StandingBall {
    /// The centre of the ball.
    pub centre: Vec3,
    /// Its radius.
    pub radius: f64,
    /// How it touches the supports left and right.
    pub touches: [Touch; 2],
}

/// What a blend whose ball stands still keeps of it besides its sphere: the touches, and whether the supports keep
/// their shape under the turns about the axis of the sphere (a common axis), where the closed forms of a folded blend
/// hold for every touch.
///
/// # Cost
/// The size of two circles and a number; boxed in a [`crate::Blended`], whose other kinds do without it.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct Standing {
    /// How the ball touches the supports left and right.
    pub(crate) touches: [Touch; 2],
    /// Off a common axis, the angle about the axis by which the cross section turns per unit of u: a whole turn over
    /// the period of the closed edge, whose parameter u is. Empty with a common axis, where u is that angle itself, the
    /// parameter of the circle of the edge.
    pub(crate) turn_rate: Option<f64>,
}

/// The circle across `spine` about `centre`, of `radius`, at the parameter `at` of the curve, the foot of the centre
/// on it: where the offset of a surface by the radius collapses to that curve ([`Surface::offset_spine`]), the circle
/// in which the ball about a point of it touches the surface whole, its axis the tangent of the curve there. Empty
/// where the centre lies off the curve by more than [`ON_AXIS`], the bound by which the folding takes a centre for one
/// on its axis, or where the curve has no tangent at `at`.
///
/// # Cost
/// O(1): one evaluation of the curve and its derivative.
///
/// # Examples
/// ```
/// use pm_geometry::{Curve, Line, circle_across};
/// use pm_numerics::Vec3;
///
/// let axis = Curve::Line(Line::new(Vec3::ZERO, Vec3::Z));
/// let circle = circle_across(&axis, 3.0, Vec3::new(0.0, 0.0, 3.0), 7.5).expect("on the axis");
/// assert!(circle.frame().z().dist(Vec3::Z) < 1e-15 && (circle.radius() - 7.5).abs() < 1e-15);
/// assert!(circle_across(&axis, 3.0, Vec3::new(1.0, 0.0, 3.0), 7.5).is_none());
/// ```
pub fn circle_across(spine: &Curve, at: f64, centre: Vec3, radius: f64) -> Option<Circle> {
    match classify(spine.eval(at).dist(centre), ON_AXIS) {
        Comparison::Less | Comparison::Within => {}
        Comparison::Greater => return None,
    }
    let tangent = spine.derivative(at).normalized()?;
    Some(Circle::new(
        Frame::new(centre, tangent, tangent.any_perpendicular())?,
        radius,
    ))
}

/// How the ball of `radius` about `centre` touches `surface`, whose offset by the radius does not collapse through the
/// centre, from the foot `foot` of the centre on it: in the circle about the axis of a surface of revolution through
/// the foot where that axis passes through the centre within [`ON_AXIS`] ([`Surface::revolution_axis`]), every point
/// of which is a foot, as the ball inside a cone about its axis touches it; in the foot alone where the surface bends
/// less than the ball there in every direction ([`crate::Principal::side_of_centre`]), so that the ball touches it
/// nowhere else near it. Empty for every other foot: there the ball touches the surface along a curve it does not
/// know, or crosses it.
///
/// # Cost
/// O(1): one evaluation of the surface with its second derivatives.
pub(crate) fn touch_at_foot(surface: &Surface, foot: &SupportFoot, centre: Vec3, radius: f64) -> Option<Touch> {
    if let Some(axis) = surface.revolution_axis() {
        let along = axis.direction();
        let on_axis = |p: Vec3| axis.origin() + along * (p - axis.origin()).dot(along);
        let off = |p: Vec3| classify(p.dist(on_axis(p)), ON_AXIS);
        // A distance is not negative.
        if let (Comparison::Less | Comparison::Within, Comparison::Greater) = (off(centre), off(foot.point)) {
            let middle = on_axis(foot.point);
            let frame = Frame::new(middle, along, foot.point - middle)?;
            return Some(Touch::Circle(Circle::new(frame, foot.point.dist(middle))));
        }
    }
    let at = surface.derivatives(foot.uv.x, foot.uv.y, 2);
    let towards = match compare_exact(
        foot.towards_centre.dot(at.normal()?),
        0.0,
        "the normal of the surface against the unit normal towards the centre, ±1: far from zero",
    ) {
        Ordering::Greater => radius,
        Ordering::Less | Ordering::Equal => -radius,
    };
    match at.fundamental_forms()?.principal().side_of_centre(towards) {
        Comparison::Greater => Some(Touch::Point(foot.point)),
        Comparison::Within | Comparison::Less => None,
    }
}

/// The point where the half plane about the axis through `centre` along the unit `axis` that holds the unit direction
/// `radial` (perpendicular to the axis) crosses `circle`, a circle of the sphere of `radius` about `centre`.
///
/// The points of the half plane on the sphere are c + r (cos φ · radial + sin φ · axis), φ in [−π/2, π/2]; in the plane
/// n · (x − m) = 0 of the circle they solve A cos φ + B sin φ = K with A = n · radial, B = n · axis and
/// K = n · (m − c) / r, φ = ψ ± acos(K / √(A² + B²)) with ψ = atan2(B, A). Of the two roots the one on the side of
/// `radial`, the larger cos φ.
///
/// # Preconditions
/// The half plane crosses the circle once: the poles c ± r · axis lie on opposite sides of its plane, and that plane
/// does not hold the axis.
///
/// # Cost
/// O(1).
pub(crate) fn meridian_crossing(circle: &Circle, centre: Vec3, axis: Vec3, radial: Vec3, radius: f64) -> Vec3 {
    let frame = circle.frame();
    let n = frame.z();
    let (a, b) = (n.dot(radial), n.dot(axis));
    let m = sqrt(a * a + b * b);
    let k = n.dot(frame.origin() - centre) / radius;
    let psi = atan2(b, a);
    let spread = acos(clamp_exact(
        k / m,
        -1.0,
        1.0,
        "the cosine of the angle between the root and ψ, within ±1 but for rounding where the half plane touches the \
         circle",
    ));
    let (first, second) = (psi + spread, psi - spread);
    let phi = match compare_exact(
        cos(first),
        cos(second),
        "the two roots on the great circle of the half plane, one on its side and one opposite, whose cosines differ \
         in sign; a tie only on the axis, which the precondition excludes",
    ) {
        Ordering::Greater | Ordering::Equal => first,
        Ordering::Less => second,
    };
    centre + (radial * cos(phi) + axis * sin(phi)) * radius
}

/// Whether the half planes about the axis through `centre` along the unit `axis` cross `circle`, a circle of the
/// sphere of `radius` about `centre`, once each: the poles c ± r · axis lie on opposite sides of its plane, each beyond
/// the linear resolution.
///
/// # Cost
/// O(1).
pub(crate) fn crossed_once(circle: &Circle, centre: Vec3, axis: Vec3, radius: f64) -> bool {
    let frame = circle.frame();
    let side = |pole: Vec3| classify((pole - frame.origin()).dot(frame.z()), LINEAR_RESOLUTION);
    matches!(
        (side(centre + axis * radius), side(centre - axis * radius)),
        (Comparison::Less, Comparison::Greater) | (Comparison::Greater, Comparison::Less)
    )
}

/// The angle about the axis of `frame` of the point `p` off the axis, from x towards y.
///
/// # Cost
/// O(1).
pub(crate) fn angle_about(frame: &Frame, p: Vec3) -> f64 {
    let q = p - frame.origin();
    atan2(q.dot(frame.y()), q.dot(frame.x()))
}

/// The parameter of `edge` next to `near` at which it passes the half plane about the axis of `frame` at the angle `u`
/// (from x towards y): Newton on the angle of the edge point about the axis less u, unrolled into (−π, π], with the
/// rate (q × e′) · z / |q⊥|² of that angle, each step held to a quarter turn.
///
/// # Preconditions
/// The edge winds once about the axis, the angle of its point growing along it, and keeps off the axis.
///
/// # Cost
/// At most [`HALF_PLANE_STEPS`] evaluations of the edge and its derivative, typically a few.
pub(crate) fn edge_in_half_plane(edge: &Curve, frame: &Frame, u: f64, near: f64) -> f64 {
    let z = frame.z();
    let mut t = near;
    for _ in 0..HALF_PLANE_STEPS {
        let point = edge.eval(t);
        let q = point - frame.origin();
        let across = q.perpendicular_to(z);
        let rate = q.cross(edge.derivative(t)).dot(z) / across.dot(across);
        let off = unroll(angle_about(frame, point) - u, 0.0, TAU);
        let held = clamp_exact(
            off,
            -FRAC_PI_2,
            FRAC_PI_2,
            "an angle unrolled into (−π, π], held to a quarter turn per step; the bounds are the step's own",
        );
        let next = t - held / rate;
        let settled = same_parameter(next, t);
        t = next;
        if settled {
            break;
        }
    }
    t
}

impl Surface {
    /// The curve onto which the offset of the surface by `radius` towards the centres of its curvature collapses: the
    /// axis of a cylinder of that radius, the middle circle of a torus of that minor radius (the circle of the centres
    /// of its tube, beyond the axis for a lemon), the spine of a sweep of a circle of that radius that lies across the
    /// spine and about it, the line of the centres of a blend surface of circles of that radius over a line. A ball of
    /// that radius about a point of the curve touches the surface along a whole circle, the cross circle there
    /// ([`circle_across`]). With the index of the parameter of the surface (0 for u, 1 for v) that is the parameter of
    /// the curve along it. Empty for every other surface, or where the radius differs by more than [`ON_AXIS`]: there
    /// the centres of the balls of `radius` run on a tube about the curve of the difference as its radius, a circle of
    /// the diameter of the linear resolution at most, the bound by which the folding takes a centre on its axis for one
    /// on it.
    ///
    /// # Cost
    /// O(1); a blend surface two evaluations of its circles.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Curve, Cylinder, Frame, Surface};
    /// use pm_numerics::Vec3;
    ///
    /// let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame");
    /// let wall = Surface::Cylinder(Cylinder::new(frame, 7.5));
    /// assert!(matches!(wall.offset_spine(7.5), Some((Curve::Line(_), 1))));
    /// assert!(wall.offset_spine(7.4).is_none());
    /// ```
    pub fn offset_spine(&self, radius: f64) -> Option<(Curve, usize)> {
        let (spine, along, own_radius) = match self {
            Surface::Cylinder(cylinder) => (
                Curve::Line(Line::new(cylinder.frame().origin(), cylinder.frame().z())),
                1,
                cylinder.radius(),
            ),
            Surface::Torus(torus) => {
                // The centres of the cross circles lie at R · r(u): on the far side of the axis for a lemon (R < 0),
                // the circle of |R| turned by a half turn, so that it keeps u as its parameter.
                let frame = torus.frame();
                let middle = match compare_exact(torus.major(), 0.0, "the sign of a stored radius, never zero") {
                    Ordering::Greater | Ordering::Equal => *frame,
                    Ordering::Less => Frame::new(frame.origin(), frame.z(), -frame.x()).expect("the x of a frame"),
                };
                (
                    Curve::Circle(Circle::new(middle, torus.major().abs())),
                    0,
                    torus.minor(),
                )
            }
            Surface::Sweep(sweep) => {
                let Curve::Circle(profile) = sweep.profile() else {
                    return None;
                };
                let spine = sweep.spine();
                let at = sweep.motion().at();
                let tangent = spine.derivative(at).normalized()?;
                let own = profile.radius();
                // The motion keeps the tangent of the spine as the z of its frame: a profile about the spine and
                // across it there stays so along the whole spine.
                let about = classify(profile.frame().origin().dist(spine.eval(at)), LINEAR_RESOLUTION);
                let across = profile.frame().z().is_parallel_within(tangent, own, LINEAR_RESOLUTION);
                if about != Comparison::Within || !across {
                    return None;
                }
                (spine.clone(), 1, own)
            }
            Surface::Blend(blend) if blend.profile().is_circle() => {
                let Curve::Line(line) = blend.edge() else {
                    return None;
                };
                // The edge lies in the space of the definition and the circles in the world: its direction is placed
                // as they are, and the placement, a rigid motion, keeps its parameter.
                let direction = blend.placement().apply_direction(line.direction());
                let (u0, u1) = blend.range();
                let circle = blend.circle(u0);
                let off_the_line = blend.circle((u0 + u1) / 2.0).centre - circle.centre;
                match classify(off_the_line.perpendicular_to(direction).length(), LINEAR_RESOLUTION) {
                    Comparison::Within => {}
                    Comparison::Less | Comparison::Greater => return None,
                }
                (
                    Curve::Line(Line::new(circle.centre - direction * u0, direction)),
                    0,
                    circle.x.length(),
                )
            }
            _ => return None,
        };
        (compare_with_tolerance(own_radius, radius, ON_AXIS) == Comparison::Within).then_some((spine, along))
    }

    /// The axis about which the surface turns into itself, its points going round on circles about it: of a cylinder,
    /// a cone and a torus. Empty for every other surface: a plane and a sphere turn into themselves about every axis
    /// along their normals, so that about the one through a point off them the foot of that point is single, and the
    /// others have no axis of their own.
    ///
    /// # Cost
    /// O(1).
    pub(crate) fn revolution_axis(&self) -> Option<Line> {
        let frame = match self {
            Surface::Cylinder(cylinder) => cylinder.frame(),
            Surface::Cone(cone) => cone.frame(),
            Surface::Torus(torus) => torus.frame(),
            Surface::Plane(_)
            | Surface::Sphere(_)
            | Surface::Nurbs(_)
            | Surface::Extrusion(_)
            | Surface::Blend(_)
            | Surface::Sweep(_)
            | Surface::Loft(_)
            | Surface::GuidedLoft(_)
            | Surface::Offset(_)
            | Surface::Straight(_) => return None,
        };
        Some(Line::new(frame.origin(), frame.z()))
    }
}

impl StandingBall {
    /// The ball of `radius` that stands still between the supports `left` and `right` of a closed run: the offset of
    /// one of them collapses to a curve ([`Surface::offset_spine`]), which the offset of the other meets in one point,
    /// the centre, at the distance `radius` from it on the side of its centre (Newton along the curve from the place
    /// of the edge on the collapsing support, [`BlendSupport::distance`]). The ball touches the collapsing support in
    /// its cross circle about the centre, the circle across the curve there. It touches the other one in its own cross
    /// circle where its offset collapses to a curve through the centre too, in the circle about its axis where it is a
    /// surface of revolution about an axis through the centre, and in the foot of the centre only where it bends less
    /// than the ball there in every direction; every other foot is refused.
    ///
    /// # Parameters
    /// - `left`, `right`: the supports, surfaces with the sides of their centres.
    /// - `radius`: the radius of the ball.
    /// - `seeds`: the places of a point of the edge on both supports, from which the feet are sought.
    ///
    /// # Returns
    /// The ball, or empty where a support is a curve, no offset collapses, the other offset does not meet the curve
    /// near the edge, the centre lies on the far side of the collapsing support, or the touch of the other one is not
    /// known.
    ///
    /// # Cost
    /// A few steps of Newton per collapsing support, each a foot on the other support.
    pub fn between(left: &BlendSupport, right: &BlendSupport, radius: f64, seeds: [Vec2; 2]) -> Option<StandingBall> {
        let supports = [left, right];
        if supports.iter().any(|support| matches!(support, BlendSupport::Curve(_))) {
            return None;
        }
        let region = |side: usize| supports[side].surface().held_at_ends(Box2::unbounded());
        // The range of a search along a curve: half a period on either side of the start of a closed one, the whole
        // domain of an open one.
        let around = |spine: &Curve, start: f64| match spine.period() {
            Some(period) => (start - period / 2.0, start + period / 2.0),
            None => spine.defined_range(start),
        };
        (0..2).find_map(|side| {
            let (spine, along) = supports[side].surface().offset_spine(radius)?;
            let other = 1 - side;
            let start = [seeds[side].x, seeds[side].y][along];
            let (lower, upper) = around(&spine, start);
            let s = Newton::solve(
                |x: &[f64; 1]| match supports[other].distance(spine.eval(x[0]), seeds[other], region(other)) {
                    Ok(foot) => (
                        [foot.distance - radius],
                        [[foot.towards_centre.dot(spine.derivative(x[0]))]],
                    ),
                    Err(_) => ([f64::NAN], [[0.0]]),
                },
                [start],
                [lower],
                [upper],
                CORRECTOR_TARGET,
            )
            .ok()?[0];
            let centre = spine.eval(s);
            // The centre lies on the side of the centre of the collapsing support: a radius away towards that side
            // from a point of its cross circle at s, where every point of it is a foot of the centre, not against it.
            let BlendSupport::Surface(surface, centre_side) = supports[side] else {
                return None;
            };
            let mut on_circle = [seeds[side].x, seeds[side].y];
            on_circle[along] = s;
            let [u, v] = on_circle;
            let reach = (centre - surface.eval(u, v)).dot(surface.normal(u, v) * centre_side.sign());
            match compare_with_tolerance(reach, radius, LINEAR_RESOLUTION) {
                Comparison::Within => {}
                Comparison::Less | Comparison::Greater => return None,
            }
            let foot = supports[other].distance(centre, seeds[other], region(other)).ok()?;
            // Where the offset of the other support collapses too, through the centre, the ball touches it in the
            // circle across that curve at the point of it nearest the centre, sought from the place of the edge.
            let far_circle = supports[other]
                .surface()
                .offset_spine(radius)
                .and_then(|(spine, along)| {
                    let start = [seeds[other].x, seeds[other].y][along];
                    let (lower, upper) = around(&spine, start);
                    let nearest = foot_on_edge(|t| spine.derivatives(t, 2), centre, start, Range::new(lower, upper));
                    circle_across(&spine, nearest.ok()?, centre, radius)
                });
            let far = match far_circle {
                Some(circle) => Touch::Circle(circle),
                None => touch_at_foot(supports[other].surface(), &foot, centre, radius)?,
            };
            let near = Touch::Circle(circle_across(&spine, s, centre, radius)?);
            let mut touches = [near, far];
            if side == 1 {
                touches.swap(0, 1);
            }
            Some(StandingBall {
                centre,
                radius,
                touches,
            })
        })
    }
}

impl Surface {
    /// The blend of a ball that stands still on the closed `edge` between `left` and `right` off a common axis
    /// ([`StandingBall::between`], [`Blended::standing`]); empty where the section is no ball of a constant radius with
    /// its arc, the range is not the whole closed edge, the blend does not start at the edge, or no ball stands still.
    ///
    /// # Cost
    /// That of [`StandingBall::between`], and a foot per contact point at `t0`.
    pub(crate) fn standing_blend(
        left: &BlendSupport,
        right: &BlendSupport,
        section: &BlendSection,
        edge: &Curve,
        (t0, t1): (f64, f64),
        start: BlendStart,
    ) -> Option<Blended> {
        let radius = section.constant_size()?;
        let BlendStart::Edge(seeds) = start else {
            return None;
        };
        if !edge.period().is_some_and(|period| same_parameter(t1, t0 + period)) {
            return None;
        }
        let ball = StandingBall::between(left, right, radius, seeds)?;
        let supports = [left, right];
        let place = |side: usize, p: Vec3| {
            let region = supports[side].surface().held_at_ends(Box2::unbounded());
            supports[side].distance(p, seeds[side], region).ok().map(|foot| foot.uv)
        };
        Blended::standing(&ball, [left.surface(), right.surface()], place, edge, (t0, t1))
    }
}
