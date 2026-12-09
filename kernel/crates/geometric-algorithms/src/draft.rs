//! The draft of a surface about a neutral plane ([`crate::GeometricAlgorithmsSurface::drafted`]): the ruled surface
//! through the curve in which the rulings of the surface meet the plane, whose rulings make the draft angle with the
//! pull, each in the plane across that curve at its foot, leaning into the material along the pull; and the map of the
//! parameters that takes each point of the surface along its ruling, turned about its foot, onto it.
//!
//! The drafted surface of a surface ruled along a spine is the sweep of its new ruling along that spine without twist
//! ([`crate::GeometricAlgorithmsCurve::sweep_along`], which gives a plane or a cone where the spine is a line or a
//! circle); a plane is turned about the line in which it meets the neutral plane.

use std::cmp::Ordering;
use std::f64::consts::FRAC_PI_2;

use pm_geometry::{
    Circle, Cone, Curve, CurveEval, CurvePlane, Cylinder, ExtrusionSurface, Frame, Frame2, Line, NormalSide, Plane,
    Surface, SurfaceEval, SweepMotion, SweepSurface, Twist,
};
use pm_numerics::{
    Box2, Comparison, Transform, Vec2, Vec3, classify, compare_exact, largest_exact, same_parameter, sin_cos,
    smallest_exact,
};

use crate::GeometricAlgorithmsCurve;

/// A draft about a neutral plane: the plane P through `origin` across the unit pull d, and the draft angle α that every
/// drafted face makes with d. The part narrows along d: a point of a drafted face at the length v along its ruling from
/// the neutral plane lies v · sin α further into the material than its foot.
///
/// Invariant: `pull` is a unit vector; 0 < `angle` < π/2. Established by [`Draft::new`].
///
/// # Cost
/// 56 bytes, `Copy`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Draft {
    origin: Vec3,
    pull: Vec3,
    angle: f64,
}

impl Draft {
    /// The draft about the plane through `origin` across `pull` by `angle`.
    ///
    /// # Parameters
    /// - `origin`: a point of the neutral plane.
    /// - `pull`: the pull d, a unit normal of the neutral plane: the direction along which the part narrows.
    /// - `angle`: the draft angle α in radians.
    ///
    /// # Preconditions
    /// `pull` is a unit vector; 0 < `angle` < π/2.
    ///
    /// # Examples
    /// ```
    /// use pm_geometric_algorithms::Draft;
    /// use pm_numerics::Vec3;
    ///
    /// let draft = Draft::new(Vec3::ZERO, Vec3::Z, 0.1);
    /// assert_eq!((draft.origin(), draft.pull(), draft.angle()), (Vec3::ZERO, Vec3::Z, 0.1));
    /// ```
    pub fn new(origin: Vec3, pull: Vec3, angle: f64) -> Draft {
        assert!(pull.is_unit(), "the pull of a draft is a unit vector, got {pull:?}");
        let within = |end: f64, side: Ordering| {
            compare_exact(angle, end, "an angle as given against the ends of its range") == side
        };
        assert!(
            within(0.0, Ordering::Greater) && within(FRAC_PI_2, Ordering::Less),
            "a draft angle lies in (0, π/2), got {angle}"
        );
        Draft { origin, pull, angle }
    }

    /// A point of the neutral plane.
    pub fn origin(&self) -> Vec3 {
        self.origin
    }

    /// The pull d: the unit normal of the neutral plane along which the part narrows.
    pub fn pull(&self) -> Vec3 {
        self.pull
    }

    /// The draft angle α, in radians.
    pub fn angle(&self) -> f64 {
        self.angle
    }

    /// The height of `point` above the neutral plane along `normal`, a unit normal of it.
    fn height(&self, point: Vec3, normal: Vec3) -> f64 {
        (point - self.origin).dot(normal)
    }
}

/// Why a surface has no drafted surface ([`crate::GeometricAlgorithmsSurface::drafted`]).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum DraftRefusal {
    /// The rulings of the surface do not meet the neutral plane: a plane parallel to it, a ruling along it, a cone whose
    /// half does not reach it or that has its apex in it.
    NoNeutralCurve,
    /// The surface is outside the table of the draft: no rulings, rulings that do not lie in the planes across the curve
    /// of their feet, or a spine that has no fit.
    NotDraftable,
}

/// A surface as rulings carried along a spine in a plane across the pull, what the draft turns: the ruling through the
/// foot of the spine at `at`, and how the parameters of the surface run along the rulings and across them.
struct Rulings {
    /// The curve the rulings are carried along, in a plane across `pull`; its parameter is that of the surface across
    /// the rulings.
    spine: Curve,
    /// The unit normal of the plane of the spine on the side of the pull: the direction of the motion along it.
    pull: Vec3,
    /// The parameter of the spine at which the ruling is taken.
    at: f64,
    /// The foot of the ruling at `at` on the neutral plane.
    foot: Vec3,
    /// Whether the parameter of the surface across the rulings is its u (else its v).
    across_is_u: bool,
    /// The parameter of the surface along the rulings at the foot.
    along_foot: f64,
    /// ±1: the length along a ruling from its foot, positive along the pull, per unit of the parameter along it.
    sense: f64,
}

impl Rulings {
    /// The parameters of the surface at (`along`, `across`).
    fn uv(&self, along: f64, across: f64) -> Vec2 {
        if self.across_is_u {
            Vec2::new(across, along)
        } else {
            Vec2::new(along, across)
        }
    }

    /// The parameters of the drafted sweep of the place `uv` of the surface: the length t along the ruling from its foot
    /// and the parameter w of the spine.
    fn swept(&self, uv: Vec2) -> (f64, f64) {
        let (along, across) = if self.across_is_u { (uv.y, uv.x) } else { (uv.x, uv.y) };
        (self.sense * (along - self.along_foot), across)
    }
}

/// See [`crate::GeometricAlgorithmsSurface::drafted`].
pub(crate) fn drafted(
    surface: &Surface,
    region: Box2,
    draft: &Draft,
    outside: NormalSide,
    tol: f64,
) -> Result<(Surface, Frame2), DraftRefusal> {
    let size = surface.bounding_box(region).diagonal();
    let rulings = match surface {
        Surface::Plane(plane) => return turned_plane(plane, draft, outside, size, tol),
        Surface::Cylinder(cylinder) => about_axis(cylinder.frame().z(), draft, size, tol)
            .map(|pull| cylinder_rulings(cylinder, region, draft, pull)),
        Surface::Cone(cone) => {
            about_axis(cone.frame().z(), draft, size, tol).and_then(|pull| cone_rulings(cone, region, draft, pull, tol))
        }
        Surface::Extrusion(extrusion) => extrusion_rulings(extrusion, region, draft, size, tol),
        Surface::Sweep(sweep) => sweep_rulings(sweep, draft, size, tol),
        Surface::Sphere(_)
        | Surface::Torus(_)
        | Surface::Nurbs(_)
        | Surface::Loft(_)
        | Surface::GuidedLoft(_)
        | Surface::Offset(_)
        | Surface::Blend(_)
        | Surface::Straight(_) => Err(DraftRefusal::NotDraftable),
    }?;
    swept_ruling(surface, &rulings, region, draft, outside, (size, tol))
}

/// The plane turned about the line L in which it meets the neutral plane, its frame turned with it rigidly, so that the
/// map of the parameters is the identity: its rulings are its lines across L, and the one along the pull, ℓ, turns about
/// L onto the ruling cos α · d − sin α · m, with m the direction in the neutral plane across L out of the material
/// (the part of the normal the face faces there).
fn turned_plane(
    plane: &Plane,
    draft: &Draft,
    outside: NormalSide,
    size: f64,
    tol: f64,
) -> Result<(Surface, Frame2), DraftRefusal> {
    let frame = plane.frame();
    let normal = frame.x().cross(frame.y());
    let d = draft.pull();
    if normal.is_parallel_within(d, size, tol) {
        return Err(DraftRefusal::NoNeutralCurve);
    }
    let out = (normal * outside.sign())
        .perpendicular_to(d)
        .normalized()
        .expect("a normal not parallel to the pull beyond the tolerance has a part across it");
    let line = out.cross(d);
    let ruling = d
        .perpendicular_to(normal)
        .normalized()
        .expect("a pull not parallel to the normal beyond the tolerance has a part along the plane");
    let height = draft.height(frame.origin(), d);
    let foot = frame.origin() - ruling * (height / ruling.dot(d));
    let (s, c) = sin_cos(draft.angle());
    let turn = Transform::from_turn_between(foot, ruling, d * c - out * s, Some(line));
    Ok((
        Surface::Plane(Plane::new(frame.transformed(&turn))),
        Frame2::new(Vec2::ZERO, Vec2::X, Vec2::Y),
    ))
}

/// The axis `axis` of a cylinder or a cone turned to the side of the pull, where it lies along the pull within `tol`
/// over `size`.
///
/// # Errors
/// [`DraftRefusal::NotDraftable`] for an axis along another direction.
fn about_axis(axis: Vec3, draft: &Draft, size: f64, tol: f64) -> Result<Vec3, DraftRefusal> {
    if !axis.is_parallel_within(draft.pull(), size, tol) {
        return Err(DraftRefusal::NotDraftable);
    }
    Ok(along(axis, draft.pull()))
}

/// `direction` or its opposite, whichever points to the side of `pull`: two directions parallel within a tolerance,
/// whose dot product is ±1 and far from zero.
fn along(direction: Vec3, pull: Vec3) -> Vec3 {
    match compare_exact(direction.dot(pull), 0.0, "the dot product of parallel unit vectors, ±1") {
        Ordering::Less => -direction,
        Ordering::Greater | Ordering::Equal => direction,
    }
}

/// The middle of the range of the parameter across the rulings in `region`, at which the ruling is taken.
fn middle(range: (f64, f64)) -> f64 {
    (range.0 + range.1) / 2.0
}

/// The rulings of a cylinder about an axis along the pull: its generators, along z, with their feet on its circle in the
/// neutral plane, whose parameter is the u of the cylinder; v counts along z from the circle.
fn cylinder_rulings(cylinder: &Cylinder, region: Box2, draft: &Draft, pull: Vec3) -> Rulings {
    let frame = cylinder.frame();
    let along_foot = -draft.height(frame.origin(), frame.z());
    let spine = Curve::Circle(Circle::new(
        circle_frame(frame, frame.origin() + frame.z() * along_foot),
        cylinder.radius(),
    ));
    let at = middle((region.min.x, region.max.x));
    Rulings {
        foot: spine.eval(at),
        spine,
        pull,
        at,
        across_is_u: true,
        along_foot,
        sense: frame.z().dot(pull),
    }
}

/// The right-handed frame at `origin` with the x and y axes of `frame`: that of the circle whose parameter is the angle
/// u of a surface about the axis of `frame`.
fn circle_frame(frame: &Frame, origin: Vec3) -> Frame {
    let right = frame.right_handed();
    Frame::from_axes(origin, right.x(), right.y(), right.z())
}

/// The rulings of a cone about an axis along the pull: its generators, with their feet on its circle in the neutral
/// plane, whose parameter is the u of the cone; v counts along the generator from the circle.
///
/// # Errors
/// [`DraftRefusal::NoNeutralCurve`] where the radius of the cone at the neutral plane is within `tol` of zero or below:
/// its half does not reach the plane, or has its apex in it.
fn cone_rulings(cone: &Cone, region: Box2, draft: &Draft, pull: Vec3, tol: f64) -> Result<Rulings, DraftRefusal> {
    let frame = cone.frame();
    let (_, c) = sin_cos(cone.half_angle());
    let along_foot = -draft.height(frame.origin(), frame.z()) / c;
    let radius = cone.radius_at(along_foot);
    match classify(radius, tol) {
        Comparison::Less | Comparison::Within => return Err(DraftRefusal::NoNeutralCurve),
        Comparison::Greater => {}
    }
    let spine = Curve::Circle(Circle::new(
        circle_frame(frame, frame.origin() + frame.z() * (along_foot * c)),
        radius,
    ));
    let at = middle((region.min.x, region.max.x));
    Ok(Rulings {
        foot: spine.eval(at),
        spine,
        pull,
        at,
        across_is_u: true,
        along_foot,
        sense: frame.z().dot(pull),
    })
}

/// The rulings of an extrusion along the pull whose profile lies in a plane across it: its lines along the direction e
/// of the extrusion, their feet on the profile moved along e into the neutral plane. The spine is the profile itself
/// (its spine, [`GeometricAlgorithmsCurve::spine`], a fit over the range of the region for a curve without its higher
/// derivatives), whose parameter is the u of the extrusion; v counts along e.
///
/// # Errors
/// [`DraftRefusal::NotDraftable`] for a direction not along the pull within `tol` over `size`, a profile in no plane
/// across it, or a profile without a spine.
fn extrusion_rulings(
    extrusion: &ExtrusionSurface,
    region: Box2,
    draft: &Draft,
    size: f64,
    tol: f64,
) -> Result<Rulings, DraftRefusal> {
    let e = extrusion.direction();
    let d = draft.pull();
    if !e.is_parallel_within(d, size, tol) {
        return Err(DraftRefusal::NotDraftable);
    }
    let profile = extrusion.profile();
    let pull = match profile.plane(tol) {
        CurvePlane::In(plane) => {
            let normal = plane.frame().z();
            if !normal.is_parallel_within(d, size, tol) {
                return Err(DraftRefusal::NotDraftable);
            }
            along(normal, d)
        }
        CurvePlane::Straight => {
            let line = profile
                .derivative(region.min.x)
                .normalized()
                .expect("a profile has a tangent everywhere");
            if !line.is_perpendicular_within(d, size, tol) {
                return Err(DraftRefusal::NotDraftable);
            }
            along(e, d)
        }
        CurvePlane::Spatial => return Err(DraftRefusal::NotDraftable),
    };
    let (u0, u1) = (region.min.x, region.max.x);
    let closed = profile.period().is_some_and(|period| same_parameter(u1 - u0, period));
    let (spine, _) = profile.spine(u0, u1, closed).map_err(|_| DraftRefusal::NotDraftable)?;
    let at = middle((u0, u1));
    let base = profile.eval(at);
    let along_foot = -draft.height(base, pull) / e.dot(pull);
    Ok(Rulings {
        foot: base + e * along_foot,
        spine,
        pull,
        at,
        across_is_u: true,
        along_foot,
        sense: along(e, pull).dot(e),
    })
}

/// The rulings of a sweep of a line along a spine in a plane across the pull without twist, the line across the
/// spine (a drafted surface): its lines, their feet where they meet the neutral plane, at one parameter of the line,
/// since the motion keeps the height of every point along the pull. The spine and the start of the motion are those of
/// the sweep, whose v is the parameter of the spine; u counts along the line.
///
/// # Errors
/// [`DraftRefusal::NotDraftable`] for any other sweep; [`DraftRefusal::NoNeutralCurve`] for a line along the neutral
/// plane within `tol` over `size`.
fn sweep_rulings(sweep: &SweepSurface, draft: &Draft, size: f64, tol: f64) -> Result<Rulings, DraftRefusal> {
    let Curve::Line(line) = sweep.profile() else {
        return Err(DraftRefusal::NotDraftable);
    };
    let motion = sweep.motion();
    let d = draft.pull();
    if !motion.untwisted() || !motion.lies_across() || !motion.direction().is_parallel_within(d, size, tol) {
        return Err(DraftRefusal::NotDraftable);
    }
    let at = motion.at();
    let tangent = motion
        .spine()
        .derivative(at)
        .normalized()
        .expect("the spine of a sweep has a tangent everywhere");
    if !line.direction().is_perpendicular_within(tangent, size, tol) {
        return Err(DraftRefusal::NotDraftable);
    }
    let pull = along(motion.direction(), d);
    let rise = match line.direction().side_within(pull, size, tol) {
        Comparison::Within => return Err(DraftRefusal::NoNeutralCurve),
        Comparison::Greater => 1.0,
        Comparison::Less => -1.0,
    };
    let along_foot = -draft.height(line.origin(), pull) / line.direction().dot(pull);
    Ok(Rulings {
        foot: line.eval(along_foot),
        spine: motion.spine().clone(),
        pull,
        at,
        across_is_u: false,
        along_foot,
        sense: rise,
    })
}

/// The drafted surface of `surface` with the rulings `rulings`: the sweep of the ruling cos α · B − sin α · m through
/// the foot at `at` along the spine without twist, B the binormal of the motion (the pull) and m the normal N of its
/// frame turned out of the material (the side of the normal the face faces), so that every ruling lies across the
/// spine at its foot; with the map of the parameters (t along the ruling from its foot, w of the spine) of the surface,
/// composed with the place of the sweep ([`crate::SweptAlong::place`]). The sweep is taken over the rulings from their
/// feet to the far side of `region`, so that a region beyond a fold is no part of an analytic form of it.
///
/// # Errors
/// [`DraftRefusal::NoNeutralCurve`] where the normal of the surface at the foot lies along the pull within `tol` over
/// `size`: the rulings lie along the neutral plane.
fn swept_ruling(
    surface: &Surface,
    rulings: &Rulings,
    region: Box2,
    draft: &Draft,
    outside: NormalSide,
    (size, tol): (f64, f64),
) -> Result<(Surface, Frame2), DraftRefusal> {
    let motion = SweepMotion::new(rulings.spine.clone(), rulings.pull, rulings.at, Twist::Rate(0.0));
    let frame = motion.start();
    let (normal, binormal) = (frame.x(), frame.y());
    let at_foot = rulings.uv(rulings.along_foot, rulings.at);
    let facing = surface.normal(at_foot.x, at_foot.y) * outside.sign();
    let out = match facing.side_within(normal, size, tol) {
        Comparison::Within => return Err(DraftRefusal::NoNeutralCurve),
        Comparison::Greater => normal,
        Comparison::Less => -normal,
    };
    let (s, c) = sin_cos(draft.angle());
    let ruling = Curve::Line(Line::new(rulings.foot, binormal * c - out * s));
    let (lo, hi) = (rulings.swept(region.min), rulings.swept(region.max));
    let (t0, t1) = (
        smallest_exact(
            [lo.0, hi.0],
            0.0,
            "lengths along a ruling from its foot, whose hull with the foot at 0 is taken",
        ),
        largest_exact(
            [lo.0, hi.0],
            0.0,
            "lengths along a ruling from its foot, whose hull with the foot at 0 is taken",
        ),
    );
    let to = match compare_exact(
        hi.1,
        rulings.at,
        "the end of the range across the rulings against the parameter the ruling is taken at, both as given",
    ) {
        Ordering::Equal => lo.1,
        Ordering::Less | Ordering::Greater => hi.1,
    };
    let swept = ruling.sweep_along(t0, t1, &motion, to, tol);
    let place = |uv: Vec2| {
        let (t, w) = rulings.swept(uv);
        swept.place(t, w)
    };
    let origin = place(Vec2::ZERO);
    let map = Frame2::new(origin, place(Vec2::X) - origin, place(Vec2::Y) - origin);
    Ok((swept.surface, map))
}
