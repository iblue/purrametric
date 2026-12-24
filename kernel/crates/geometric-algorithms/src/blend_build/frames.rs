//! The frame in which the solver of the cross sections of a blend parametrizes a sphere support. The solver runs Newton
//! in the parameters (u, v) of each support from a place near the edge to the contact point; at a pole of a sphere the
//! parameters resolve no direction, and a contact point that lies across a pole from the edge is out of its reach. The
//! poles are those of the frame, not places of the sphere: where a pole of the sphere as given lies near the piece, in
//! the band on the sphere between the edge and the contact curve, the solver takes the sphere in a frame whose poles
//! lie off the piece ([`Sphere::with_poles_off`]); everywhere else it takes the sphere as given.
//!
//! | The support | The frame of the solver |
//! |---|---|
//! | not a sphere | its own |
//! | a sphere, no pole as given in the band | the one given |
//! | a sphere, a pole as given in the band | the frame of [`Sphere::with_poles_off`] over the points of the edge, for a chord measured from it also over the contact points, where neither of its poles lies in the band |
//! | a sphere, a pole of every frame offered in the band | the one given |
//! | the band not measured: the other support is a surface without a signed distance in closed form | the one given |
//!
//! The places the blend takes and hands back on a support stay in the parameters of the support as its caller gave it:
//! the start comes into the solver's frame in [`pm_geometry::BlendDefinition::solved_in`], a place goes back in
//! [`pm_geometry::BlendDefinition::given_place`], and a contact curve in [`given_curve`].

use std::f64::consts::{FRAC_PI_2, TAU};
use std::sync::Arc;

use pm_geometry::{
    BlendDefinition, BlendSupport, BlendSurfaceError, Curve, CurveEval, DomainLimit, EdgeChord, Implicit, Line,
    NormalSide, PCurve, SectionStop, Sphere, SupportSide, Surface, SurfaceCurve,
};
use pm_numerics::{
    ANGULAR_RESOLUTION, Box2, CORRECTOR_TARGET, Comparison, LINEAR_RESOLUTION, Newton, Vec2, Vec3, classify,
    compare_with_tolerance, part_bounds, same_parameter, sin_cos,
};

use super::edge_chord::{ChordTurn, measure_on};
use crate::GeometricAlgorithmsCurve;

/// The parts into which the edge is cut over the range of a piece for the points whose directions the frame of the
/// solver keeps its poles away from ([`Sphere::with_poles_off`]): 24, so that an edge that is a whole circle about the
/// centre is sampled every 15°, the step between the directions that chooser tries for the axis. The samples only steer
/// the choice; whether the poles of the frame chosen lie off the band is decided by [`in_band`].
const FRAME_EDGE_PARTS: usize = 24;

/// `definition` with each sphere support that has a pole of its frame as given in the band of the piece parametrized
/// by the solver in a frame whose poles lie off the band ([`BlendDefinition::solved_in`]); `definition` itself where no
/// support has (see the module for the table). A side the solver parametrizes in a frame of its own already stays.
///
/// # Cost
/// Per sphere support, per pole a projection onto the edge and the distances of two points from the other support in
/// closed form ([`in_band`]); where a pole lies in the band, [`FRAME_EDGE_PARTS`] + 1 points of the edge, the chooser
/// over them and the same test of its two poles; for a chord measured from the edge also as many contact points
/// ([`EdgePlane::contact_on`]).
pub(crate) fn framed(definition: BlendDefinition) -> BlendDefinition {
    let frames = solver_frames(&definition);
    if frames.iter().all(Option::is_none) {
        return definition;
    }
    definition.solved_in(frames)
}

/// Frames shared by both prescribed terminal contacts of one roll.
pub(super) fn solver_frames(definition: &BlendDefinition) -> [Option<Sphere>; 2] {
    [0, 1].map(|side| solver_frame(definition, side))
}

/// The sphere of the support `side` (0 left, 1 right) in the frame the solver takes for it, where that is not the
/// frame given (see the module): none for a support that is no sphere, one already parametrized in a frame of its own,
/// one with no pole of its given frame in the band, and one where the frame chosen has a pole in the band too.
///
/// # Cost
/// As for [`framed`], per side.
fn solver_frame(definition: &BlendDefinition, side: usize) -> Option<Sphere> {
    if definition.reframes(side) {
        return None;
    }
    let BlendSupport::Surface(Surface::Sphere(sphere), _) = definition.support_at(side) else {
        return None;
    };
    let range = definition.edge().domain(definition.t0(), definition.t1()).range?;
    let range = (range.lo(), range.hi());
    if !poles_of(sphere)
        .into_iter()
        .any(|pole| in_band(definition, side, range, pole))
    {
        return None;
    }
    let places = || part_bounds(range.0, range.1, FRAME_EDGE_PARTS);
    let mut rim: Vec<Vec3> = places().map(|t| definition.edge().eval(t)).collect();
    let centre = sphere.frame().origin();
    let towards = rim.iter().fold(Vec3::ZERO, |sum, &p| sum + (p - centre));
    if let Some(chord) = definition.section().edge_chord() {
        // The contact points of a chord can lie far around the sphere from the edge.
        rim.extend(places().filter_map(|t| EdgePlane::at(definition, side, t, chord)?.contact_on(sphere)));
    }
    let chosen = sphere.with_poles_off(towards, &rim)?;
    (!poles_of(&chosen)
        .into_iter()
        .any(|pole| in_band(definition, side, range, pole)))
    .then_some(chosen)
}

/// The two poles of the frame of `sphere`: its centre plus and minus the radius along its axis.
fn poles_of(sphere: &Sphere) -> [Vec3; 2] {
    let frame = sphere.frame();
    [1.0, -1.0].map(|along| frame.origin() + frame.z() * (along * sphere.radius()))
}

/// Whether `point`, a point of the sphere support `side` (0 left, 1 right) of `definition`, lies in the band of the
/// piece over `range` of the edge: on the sphere between the edge and the contact curve of that side, widened by the
/// angular resolution times the radius of the sphere, the tolerance of each comparison; a comparison within it counts
/// as in the band. A point X of the support lies in the band where it lies in the plane of a cross section over the range
/// (the plane through the foot of X on the edge, across it), on the side of the centre of the other support, and the
/// ball of the section tangent to the support at X reaches the other support: its centre, X moved along the normal by
/// the size of the section on the side of the centre, lies within the size of the section on the other side from the
/// other support. Between the edge and the contact point that ball cuts into the other support, at the contact point it
/// touches it, and beyond it the ball stands clear of it. The size is the largest of the section along the edge, its
/// offset on each side for a chord: the band of the widest section. A chord measured from its edge has its band without
/// a ball ([`EdgePlane`]).
///
/// Not measured, and so not in the band, where the other support is a surface without a signed distance in closed form
/// ([`Surface::implicit`]).
///
/// # Preconditions
/// The support `side` is a sphere; `range` lies within the range of the edge of the definition, where its curve is
/// defined.
///
/// # Cost
/// A projection onto the edge over `range` and two distances from the other support in closed form, or two projections
/// onto its curve.
fn in_band(definition: &BlendDefinition, side: usize, (t0, t1): (f64, f64), point: Vec3) -> bool {
    let BlendSupport::Surface(Surface::Sphere(sphere), normal) = definition.support_at(side) else {
        panic!("the band of a piece is measured on a sphere support");
    };
    let tol = ANGULAR_RESOLUTION * sphere.radius();
    let edge = definition.edge();
    let (t, _) = edge.project(point, t0, t1);
    if !definition.is_closed() {
        // Beyond an end of an open range the point lies in the plane of no cross section of the piece.
        let d = edge.derivatives(t, 1);
        let along = d
            .at(1)
            .normalized()
            .map_or(0.0, |tangent| (point - d.at(0)).dot(tangent));
        let beyond = (same_parameter(t, t0) && classify(along, tol) == Comparison::Less)
            || (same_parameter(t, t1) && classify(along, tol) == Comparison::Greater);
        if beyond {
            return false;
        }
    }
    if let Some(chord) = definition.section().edge_chord() {
        return EdgePlane::at(definition, side, t, chord).is_some_and(|plane| plane.holds(point, tol));
    }
    let other = definition.support_at(1 - side);
    let size = definition.section().max_size();
    let offsets = definition.offset_scale().map(|scale| scale * size);
    let Some(at_point) = towards_centre(other, point) else {
        return false;
    };
    match classify(at_point, tol) {
        Comparison::Less => return false,
        Comparison::Within | Comparison::Greater => {}
    }
    let outward = (point - sphere.frame().origin())
        .normalized()
        .expect("a point of a sphere lies off its centre, by the radius, which is positive")
        * sphere.frame().sigma();
    let centre = point + outward * (normal.sign() * offsets[side]);
    let Some(at_centre) = towards_centre(other, centre) else {
        return false;
    };
    match compare_with_tolerance(at_centre, offsets[1 - side], tol) {
        Comparison::Less | Comparison::Within => true,
        Comparison::Greater => false,
    }
}

/// The plane across the edge at one place of a chamfer measured from it, as the band on a sphere support reads it.
///
/// Invariant: `tangent` and `runs` are unit vectors perpendicular to each other. Established by [`EdgePlane::at`].
struct EdgePlane {
    /// The point of the edge.
    at: Vec3,
    tangent: Vec3,
    /// The direction in which the sphere runs from the edge.
    runs: Vec3,
    /// What fixes the contact point on the sphere: its own length, or the point the chord starts at with its turn.
    contact: BandEnd,
}

/// What fixes the contact point of a chamfer on a sphere support ([`EdgePlane`]).
enum BandEnd {
    /// Its length from the edge.
    Length(f64),
    /// The line of the chord from the contact point of the other support.
    Chord(Vec3, ChordTurn),
}

impl EdgePlane {
    /// The plane at `t` of the edge of `definition` for the chord `chord` on the sphere support `side`. Empty where the
    /// edge has no tangent, and beside an angle where the other support has no signed distance in closed form or does
    /// not reach the length.
    ///
    /// # Cost
    /// O(1): a point of the edge and beside an angle a few distances from the other support in closed form.
    fn at(definition: &BlendDefinition, side: usize, t: f64, chord: EdgeChord) -> Option<EdgePlane> {
        let [
            BlendSupport::Surface(own, own_side),
            BlendSupport::Surface(other, other_side),
        ] = [side, 1 - side].map(|k| definition.support_at(k))
        else {
            panic!("a chord measured from its edge lies between two surfaces");
        };
        let d = definition.edge().derivatives(t, 1);
        let (at, tangent) = (d.at(0), d.at(1).normalized()?);
        let runs = |surface: &Implicit<'_>, normal: &NormalSide, on: SupportSide| {
            let towards_centre = surface.signed_distance(at).1 * normal.sign();
            on.quarter_turn(towards_centre, tangent).normalized()
        };
        let on = [SupportSide::Left, SupportSide::Right][side];
        let ((given, length), turn) = measure_on(chord, on);
        let contact = match turn {
            None => BandEnd::Length(length),
            Some(turn) => {
                let other = other.implicit()?;
                let along = runs(&other, other_side, given)?;
                BandEnd::Chord(at_length_in_plane(&other, (at, tangent), along, length)?, turn)
            }
        };
        Some(EdgePlane {
            at,
            tangent,
            runs: runs(&own.implicit()?, own_side, on)?,
            contact,
        })
    }

    /// Whether `point`, a point of the sphere in this plane, lies between the edge and the contact point within `tol`:
    /// on the side to which the sphere runs from the edge, and within the length of the contact point from it, or
    /// beside an angle not beyond the line of the chord.
    ///
    /// The angle of a chord is below a right one, so that the contact point beside it lies less than half a turn around
    /// the sphere from the edge, where every point on the way lies on the side to which the sphere runs.
    fn holds(&self, point: Vec3, tol: f64) -> bool {
        let way = point - self.at;
        let within = match &self.contact {
            BandEnd::Length(length) => compare_with_tolerance(*length, way.length(), tol),
            BandEnd::Chord(from, turn) => {
                classify((point - *from).dot(turn.normal(self.at - *from, self.tangent)), tol)
            }
        };
        classify(way.dot(self.runs), tol) != Comparison::Less && within != Comparison::Less
    }

    /// The contact point on `sphere`, the support of this plane; empty where the sphere does not reach it.
    ///
    /// # Cost
    /// The point at the length, or the closed form of a line against a sphere.
    fn contact_on(&self, sphere: &Sphere) -> Option<Vec3> {
        match &self.contact {
            BandEnd::Length(length) => {
                at_length_in_plane(&Implicit::Sphere(sphere), (self.at, self.tangent), self.runs, *length)
            }
            BandEnd::Chord(from, turn) => {
                let along = turn.direction(self.at - *from, self.tangent).normalized()?;
                let whole = Box2::new(Vec2::new(0.0, -FRAC_PI_2), Vec2::new(TAU, FRAC_PI_2));
                // Beyond this way the line has left the sphere.
                let way = from.dist(sphere.frame().origin()) + sphere.radius();
                Curve::Line(Line::new(*from, along))
                    .intersect_surface(&Surface::Sphere(*sphere), 0.0, way, whole, LINEAR_RESOLUTION)
                    .ok()?
                    .points
                    .first()
                    .map(|hit| hit.position)
            }
        }
    }
}

/// The point of `surface` at the distance `length` from its point `at`, in the plane through `at` across `tangent` and
/// on the side of the direction `runs`, along the surface there: the zero of the signed distance on the circle of that
/// radius, by Newton in the angle from `runs`. Empty where the surface does not reach the length.
///
/// # Preconditions
/// `tangent` and `runs` are unit vectors perpendicular to each other.
///
/// # Cost
/// A signed distance per step of Newton.
fn at_length_in_plane(surface: &Implicit<'_>, (at, tangent): (Vec3, Vec3), runs: Vec3, length: f64) -> Option<Vec3> {
    let across = tangent.cross(runs);
    let on_circle = |angle: f64| {
        let (sin, cos) = sin_cos(angle);
        (
            at + (runs * cos + across * sin) * length,
            (across * cos - runs * sin) * length,
        )
    };
    let distance = |angle: &[f64; 1]| {
        let (point, turned) = on_circle(angle[0]);
        let (value, gradient) = surface.signed_distance(point);
        ([value], [[gradient.dot(turned)]])
    };
    let [angle] = Newton::solve(distance, [0.0], [-FRAC_PI_2], [FRAC_PI_2], CORRECTOR_TARGET).ok()?;
    Some(on_circle(angle).0)
}

/// The distance of `p` from `support` towards the side of the centre of a blend on it: the signed distance in closed
/// form of a surface that has one ([`Surface::implicit`]), positive on the side of the centre; the distance from the
/// curve of a cliff edge over its reach, one turn of a closed curve, along which a ball touches it from every side.
/// None for a surface without a signed distance in closed form, and for an open curve other than a line that runs on
/// without end, which has no nearest point to project to.
///
/// # Cost
/// O(1) on a surface; a projection onto the curve of a cliff edge.
fn towards_centre(support: &BlendSupport, p: Vec3) -> Option<f64> {
    match support {
        BlendSupport::Surface(surface, side) => Some(side.sign() * surface.implicit()?.signed_distance(p).0),
        BlendSupport::Curve(support) => {
            let curve = support.curve();
            let (t0, t1) = match curve.period() {
                Some(period) => (0.0, period),
                None => (support.reach().lo(), support.reach().hi()),
            };
            let projectable = (t0.is_finite() && t1.is_finite()) || matches!(curve, Curve::Line(_));
            projectable.then(|| curve.project(p, t0, t1).1)
        }
    }
}

/// The contact Curve `on_support` on the support `side` of `definition` over [u0, u1], in the solver parameters,
/// taken into the parameter plane of the support as its caller gave it, where the solver parametrizes it in a frame of
/// its own ([`BlendDefinition::reframes`]): the curve in space on the solver's sphere, fitted on the given one with the
/// same parameter ([`GeometricAlgorithmsCurve::pcurve_on`]), periodic over a period of a closed edge, ending with its
/// data otherwise as the contact Curves of a blend do. With the deviation of that fit.
/// When the frames agree, keep the input PCurve with zero added error.
///
/// # Preconditions
/// `on_support` is a contact PCurve on the solver support over [u0, u1].
///
/// # Errors
/// [`BlendSurfaceError::NoSection`] at u0 where the fit does not converge, as where the curve passes through a pole of
/// the given frame.
///
/// # Cost
/// O(1) in the same frame and that of [`GeometricAlgorithmsCurve::pcurve_on`] otherwise.
pub(super) fn given_curve(
    definition: &BlendDefinition,
    side: SupportSide,
    on_support: PCurve,
    (u0, u1): (f64, f64),
) -> Result<(PCurve, f64), BlendSurfaceError> {
    if !definition.reframes(side.index()) {
        return Ok((on_support, 0.0));
    }
    let solver = definition.support_at(side.index()).surface().clone();
    let period = definition.t1() - definition.t0();
    let closed = definition.is_closed() && same_parameter(u1 - u0, period);
    // Over a period of a closed edge the contact curve closes on the sphere by its construction.
    let curve = Curve::Surface(Arc::new(if closed {
        SurfaceCurve::closing(solver, on_support, period)
    } else {
        SurfaceCurve::new(solver, on_support)
    }));
    let given = definition.given_support(side.index()).surface();
    let (pcurve, deviation) = curve.pcurve_on(given, u0, u1, closed).map_err(|error| {
        let failure = pm_geometry::SectionRejection::Contact(error.near());
        BlendSurfaceError::NoSection(SectionStop::unresolved(u0, failure))
    })?;
    let pcurve = match pcurve {
        PCurve::Nurbs2(fit) if !closed => {
            PCurve::Nurbs2(Arc::new(Arc::unwrap_or_clone(fit).bounded([DomainLimit::EndOfData; 2])))
        }
        other => other,
    };
    Ok((pcurve, deviation))
}

#[cfg(test)]
pub(super) mod tests {
    use std::f64::consts::TAU;

    use pm_geometry::{
        AnalyticSurface, BlendSection, BlendStart, BlendSurface, Blended, Circle, ExtrusionSurface, Frame, Law, Line,
        NormalSide, PCurveEval, SurfaceEval,
    };
    use pm_numerics::{FIT_ACCURACY, LINEAR_RESOLUTION, Vec2, atan2, cos, sin, sqrt};

    use super::*;
    use crate::{GeometricAlgorithmsBlendSurface, GeometricAlgorithmsBlended};

    /// The radius of the ball of the tests.
    const BALL: f64 = 5.0;

    /// The height of the plate the ball stands on, which cuts it in a circle of radius 4.
    const PLATE: f64 = 3.0;

    /// The radius of the round between the ball and the plate.
    const ROUND: f64 = 1.0;

    /// The angle from z of the place on the ball between the edge (53.1° from z) and the contact circle of the round
    /// (48.2°): a pole there lies in the band.
    const IN_THE_BAND: f64 = 0.88;

    /// The angle from z of a place on the ball below the plate, off the side of the centre of the round on it.
    const BELOW_THE_PLATE: f64 = 0.98;

    /// The ball about the origin, its sphere in the frame whose axis lies `from_z` from z towards x: a pole at that
    /// angle above the circle of the plate at the angle 0 about z.
    fn ball(from_z: f64) -> Sphere {
        let axis = Vec3::new(sin(from_z), 0.0, cos(from_z));
        Sphere::new(Frame::new(Vec3::ZERO, axis, Vec3::Y).expect("not parallel"), BALL)
    }

    /// The circle where the ball meets the plate, about z from x.
    fn rim() -> Circle {
        let r = sqrt(BALL * BALL - PLATE * PLATE);
        Circle::new(
            Frame::new(Vec3::new(0.0, 0.0, PLATE), Vec3::Z, Vec3::X).expect("a frame"),
            r,
        )
    }

    /// The definition of the round of the ball standing on the plate (the material below the plate and in the ball),
    /// with the sphere `sphere` on the left and `plate` on the right, along the circle where they meet over `range`,
    /// started at its edge.
    fn round(sphere: Sphere, plate: Surface, range: (f64, f64)) -> BlendDefinition {
        let p = rim().eval(range.0);
        let plate_place = plate.uv_of(p, Vec2::ZERO).unwrap_or(Vec2::new(p.x, p.y));
        BlendDefinition::new(
            BlendSupport::Surface(Surface::Sphere(sphere), NormalSide::Positive),
            BlendSupport::Surface(plate, NormalSide::Positive),
            Arc::new(BlendSection::circular(Law::Constant(ROUND))),
            Curve::Circle(rim()),
            range,
            BlendStart::Edge([sphere.uv_of(p, Vec2::ZERO), plate_place]),
        )
        .expect("a circle")
    }

    /// The plate z = 3, its normal up.
    fn plate() -> Surface {
        Surface::Plane(pm_geometry::Plane::new(
            Frame::new(Vec3::new(0.0, 0.0, PLATE), Vec3::Z, Vec3::X).expect("a frame"),
        ))
    }

    #[test]
    fn a_pole_in_the_band_gives_the_solver_a_frame_whose_poles_lie_off_it() {
        let given = round(ball(IN_THE_BAND), plate(), (0.0, TAU));
        let range = (0.0, TAU);
        assert!(in_band(&given, 0, range, poles_of(&ball(IN_THE_BAND))[0]));
        let framed = framed(given.clone());
        assert!(framed.reframes(0) && !framed.reframes(1));
        assert_eq!(framed.given_support(0), given.left());
        let BlendSupport::Surface(Surface::Sphere(solver), _) = framed.left() else {
            panic!("the solver's support is a sphere");
        };
        assert!(
            poles_of(solver)
                .into_iter()
                .all(|pole| !in_band(&given, 0, range, pole))
        );
        // The same sphere, its normal the same.
        assert!(solver.frame().origin().coincides(Vec3::ZERO, 1e-12) && solver.radius() == BALL);
        assert_eq!(solver.frame().is_mirrored(), ball(IN_THE_BAND).frame().is_mirrored());
    }

    #[test]
    fn without_a_pole_in_the_band_the_solver_takes_the_frame_given() {
        // About z the poles lie 53° from the edge, on the plate's side of the centre but far beyond the contact circle;
        // below the plate a pole lies beside the edge, on the other side of the plate from the centre.
        for from_z in [0.0, BELOW_THE_PLATE] {
            let given = round(ball(from_z), plate(), (0.0, TAU));
            assert!(
                poles_of(&ball(from_z))
                    .into_iter()
                    .all(|pole| !in_band(&given, 0, (0.0, TAU), pole))
            );
            assert!(framed(given.clone()) == given, "{from_z}");
        }
    }

    #[test]
    fn a_pole_beyond_the_end_of_an_open_piece_lies_in_no_band() {
        // The pole lies in the band of the whole circle at the angle 0; the piece runs from 1 to 3.
        let given = round(ball(IN_THE_BAND), plate(), (1.0, 3.0));
        assert!(!in_band(&given, 0, (1.0, 3.0), poles_of(&ball(IN_THE_BAND))[0]));
        assert!(framed(given.clone()) == given);
        // Reaching back over the angle 0 it holds the pole.
        assert!(framed(round(ball(IN_THE_BAND), plate(), (-1.0, 3.0))).reframes(0));
    }

    #[test]
    fn the_band_is_not_measured_against_a_support_without_a_signed_distance_in_closed_form() {
        // The plate as the extrusion of a line, the same plane without a distance in closed form.
        let line = Curve::Line(Line::new(Vec3::new(0.0, 0.0, PLATE), Vec3::X));
        let extruded = Surface::Extrusion(Arc::new(ExtrusionSurface::new(line, Vec3::Y)));
        let given = round(ball(IN_THE_BAND), extruded, (0.0, TAU));
        assert!(!in_band(&given, 0, (0.0, TAU), poles_of(&ball(IN_THE_BAND))[0]));
        assert!(framed(given.clone()) == given);
    }

    #[test]
    fn the_band_of_a_chord_ends_at_its_contact_point_however_little_the_edge_opens() {
        // The ball below the plate, which opens by 53.1° against it: from the contact point on the plate, 0.6 inside the
        // edge, the line of the chord leaves the ball at every angle α. From D = E − 0.6 x it runs along
        // (cos α, 0, −sin α).
        let (length, range) = (0.6, (-0.3, 0.3));
        let start = rim().eval(0.0) - Vec3::X * length;
        for degrees in [20.0f64, 53.0, 60.0, 80.0] {
            let angle = degrees.to_radians();
            let along = Vec3::new(cos(angle), 0.0, -sin(angle));
            let half = start.dot(along);
            let contact = start + along * (sqrt(half * half + BALL * BALL - start.dot(start)) - half);
            let from_z = atan2(contact.x, contact.z);
            for (beside, holds) in [(-1e-3, true), (1e-3, false)] {
                let sphere = ball(from_z + beside);
                let round = round(sphere, plate(), range);
                let chord = EdgeChord::LengthAngle {
                    side: SupportSide::Right,
                    length,
                    angle,
                };
                let inside =
                    |support: &BlendSupport| BlendSupport::Surface(support.surface().clone(), NormalSide::Negative);
                let given = BlendDefinition::new(
                    inside(round.left()),
                    inside(round.right()),
                    Arc::new(BlendSection::EdgeChord(chord)),
                    round.edge().clone(),
                    range,
                    *round.start(),
                )
                .expect("a circle");
                assert_eq!(
                    in_band(&given, 0, range, poles_of(&sphere)[0]),
                    holds,
                    "at {degrees}, {beside} beyond the contact point"
                );
            }
        }
    }

    /// The same round in two frames of the given sphere. The first
    /// arrangement requires a change of frame on the way to contact.
    pub(in crate::blend_build) fn sphere_on_plate(near_pole: bool, range: (f64, f64)) -> BlendSurface {
        let sphere = ball(if near_pole { IN_THE_BAND } else { 0.0 });
        let d = round(sphere, plate(), range);
        BlendSurface::new(
            d.left().clone(),
            d.right().clone(),
            d.section().clone(),
            d.edge().clone(),
            range.0,
            range.1,
            *d.start(),
        )
        .expect("a ball fits between the ball and the plate")
    }

    #[test]
    fn a_round_by_a_pole_is_the_round_of_the_ball_in_another_frame_on_the_given_sphere() {
        let by_the_pole = sphere_on_plate(true, (0.0, TAU));
        let general = sphere_on_plate(false, (0.0, TAU));
        assert!(by_the_pole.definition().reframes(0) && !general.definition().reframes(0));
        let given = ball(IN_THE_BAND);
        assert_eq!(by_the_pole.left().surface(), &Surface::Sphere(given));
        // The contact curve on the sphere as given: closed, on the contact points of the general case.
        let (_, on_support, deviation) = by_the_pole.contact_pcurves(SupportSide::Left, 0.0, TAU).expect("fits");
        assert!(deviation < LINEAR_RESOLUTION, "{deviation}");
        for k in 0..=24 {
            let u = TAU * f64::from(k) / 24.0;
            let exact = general.contact(u, SupportSide::Left).expect("a cross section").position;
            let uv = on_support.eval(u);
            assert!(
                given.eval(uv.x, uv.y).dist(exact) < 2.0 * FIT_ACCURACY + deviation,
                "at {u}"
            );
            // A contact point and the start of another blend on the sphere as given.
            let contact = by_the_pole.contact(u, SupportSide::Left).expect("a cross section");
            assert!(
                given.eval(contact.uv.x, contact.uv.y).dist(exact) < LINEAR_RESOLUTION,
                "at {u}"
            );
        }
        let blended = Blended::new(by_the_pole.clone()).expect("a cross section at the start");
        let start = blended.contact_ref[0];
        assert!(given.eval(start.uv.x, start.uv.y).dist(start.position) < LINEAR_RESOLUTION);
        let places = blended.start_places(1.0).expect("a cross section");
        let at = general
            .contact(1.0, SupportSide::Left)
            .expect("a cross section")
            .position;
        assert!(given.eval(places[0].x, places[0].y).dist(at) < LINEAR_RESOLUTION);
        // The plate keeps its parameters.
        let plate_contact = by_the_pole.contact(1.0, SupportSide::Right).expect("a cross section");
        assert!(plate().eval(places[1].x, places[1].y).dist(plate_contact.position) < LINEAR_RESOLUTION);
    }

    #[test]
    fn an_open_contact_curve_on_the_given_sphere_ends_with_its_data() {
        let d = round(ball(IN_THE_BAND), plate(), (-1.0, 1.0));
        let surface = BlendSurface::new(
            d.left().clone(),
            d.right().clone(),
            d.section().clone(),
            d.edge().clone(),
            -1.0,
            1.0,
            *d.start(),
        )
        .expect("a ball fits between the ball and the plate");
        assert!(surface.definition().reframes(0));
        let (_, on_support, _) = surface.contact_pcurves(SupportSide::Left, -1.0, 1.0).expect("fits");
        let domain = on_support.domain(f64::NEG_INFINITY, f64::INFINITY);
        assert_eq!(
            (domain.start, domain.end),
            (Some(DomainLimit::EndOfData), Some(DomainLimit::EndOfData))
        );
    }
}
