//! Points with a known start: the point at given distances from three surfaces, and the place where a curve lifted off
//! its surface reaches a given distance from another surface. Each is one small system that Newton solves from a start
//! the caller knows; a lifted curve is also walked from its start, to the first place on its way, and nothing is asked
//! of a surface beyond its points and derivatives along the way.
//!
//! They are the points an operation builds its vertices from before it builds an edge: the corner of three faces that
//! each move by a distance is the point at those distances from their three surfaces, whatever the offset of each
//! surface is as a surface; a corner where an edge keeps its image on one face is the place where that image first
//! reaches the distance of the next face on its way from the vertex. A distance of 0 is the surface itself, so the
//! point of three surfaces is the case of three distances 0. Where two of the three surfaces touch at the start, the
//! three distances have two points beside it, and the direction of the branch that is meant tells which
//! ([`MeetingPoint::leaving_touch`]). A point of the curve of two surfaces that move far against the size of that curve
//! is followed on their way ([`MeetingPoint::followed`]), and so is a corner of three surfaces that meet more than once
//! ([`MeetingPoint::followed_corner`]).

use pm_geometry::{Carrier, Frame, PCurveEval, Plane, Surface, SurfaceEval};
use std::cmp::Ordering;

use pm_numerics::{
    ANGULAR_RESOLUTION, Box2, Box3, CORRECTOR_TARGET, Comparison, GN_MAX_SHRINKS, LINEAR_RESOLUTION, NEWTON_MAX_STEPS,
    Newton, Placement, Range, Roots, SolveError, Vec2, Vec3, clamp_exact, classify, compare_exact,
    compare_with_tolerance, larger_exact, parameter_step, second_order_step, smaller_exact, solve_small,
};

use crate::PROJECTION_TARGET;

/// By how much the rate of the miss of a walk along a lifted curve ([`LiftedCurve::first_reaching`]) may change more
/// per parameter over a step than it did over the step before: twice as much. The step by the rate is taken with the
/// change seen before times this margin, and holds where the change over the step itself allows it. With it a step
/// towards a touch of the second order covers (√3 − 1) / 2, a good third, of the way that is left, whatever the
/// curvatures: a margin of 1 would aim at the touch itself and leave no room for a change that grows, a larger one
/// costs steps (a margin of 4 a quarter of the way).
const WALK_CURVATURE_MARGIN: f64 = 2.0;

/// By how much a step of the walk by the rate may be longer than the step before: twice as long. The change of the
/// rate is known over the step before only; a step that long again samples what lies beyond it before the next one
/// relies on it, and the steps still reach any length in a number that grows with its logarithm. A step that does
/// not hold is retried at this part of itself, a half.
const WALK_STEP_GROWTH: f64 = 2.0;

/// The parts of the way from two surfaces to the distances asked from them in which [`MeetingPoint::followed`] counts
/// its steps: its shortest step is one part, a thousandth of the way. A point whose curve shrinks onto a centre stays
/// followed until less than that is left of its radius.
const FOLLOWED_PARTS: u32 = 1024;

/// The first step of [`MeetingPoint::followed`] in parts of the way ([`FOLLOWED_PARTS`]), an eighth: a curve whose
/// radius the distances leave a quarter of still crosses the plane across it at every such step.
const FOLLOWED_STEP: u32 = FOLLOWED_PARTS / 8;

/// The least cosine of the angle by which a normal may turn over a step of [`MeetingPoint::followed`]: that of 60°. A
/// point that keeps its place on the curve turns by far less in a step; one on another branch, as on the far side of a
/// round, by more than a right angle.
const FOLLOWED_TURN: f64 = 0.5;

/// Why a corner has no point at the distances of its three surfaces ([`MeetingPoint::followed_corner`]).
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum CornerLoss {
    /// The three normals lie in one plane at the corner itself, or a surface has none there: the surfaces do not tell
    /// which way it moves.
    Undetermined,
    /// The corner was followed to the share `at` of the way, in 0..1, and is gone there within the shortest step: it met
    /// another common point of the three surfaces, and beyond that they share neither, or a surface ends.
    Ends {
        /// The share of the distances up to which the three surfaces have the corner.
        at: f64,
    },
}

/// The normals of the surfaces of `sides` at `feet`.
///
/// # Errors
/// [`SolveError::Unheld`] where a surface has none.
fn normals_at<const N: usize>(sides: &[AtDistance<'_>; N], feet: [Vec2; N]) -> Result<[Vec3; N], SolveError> {
    let mut normals = [Vec3::ZERO; N];
    for ((normal, side), foot) in normals.iter_mut().zip(sides).zip(feet) {
        let at = side.surface.derivatives(foot.x, foot.y, 1);
        *normal = at.normal().ok_or(SolveError::Unheld)?;
    }
    Ok(normals)
}

/// Whether no normal of `before` has turned by more than [`FOLLOWED_TURN`] allows to that of `after`.
fn keep_direction<const N: usize>(before: [Vec3; N], after: [Vec3; N]) -> bool {
    before.into_iter().zip(after).all(|(before, after)| {
        compare_with_tolerance(before.dot(after), FOLLOWED_TURN, ANGULAR_RESOLUTION) == Comparison::Greater
    })
}

/// Where `start` comes to over the whole way: `step` takes what is followed from one share of the way to the next, in
/// steps of `longest` parts of [`FOLLOWED_PARTS`]; one that fails is taken again half as long, down to one part, and a
/// step does not grow again.
///
/// # Errors
/// That of the shortest step, with the share of the way reached before it.
fn followed_over_the_way<T: Copy, E>(
    start: T,
    longest: u32,
    step: impl Fn(T, f64) -> Result<T, E>,
) -> Result<T, (E, f64)> {
    let share = |parts: u32| f64::from(parts) / f64::from(FOLLOWED_PARTS);
    let mut state = start;
    let (mut done, mut parts) = (0, longest);
    while done < FOLLOWED_PARTS {
        match step(state, share(done + parts)) {
            Ok(next) => {
                state = next;
                done += parts;
                parts = parts.min(FOLLOWED_PARTS - done);
            }
            Err(error) if parts == 1 => return Err((error, share(done))),
            Err(_) => parts /= 2,
        }
    }
    Ok(state)
}

/// A surface and a signed distance from it: the points S(u, v) + distance · n(u, v), n the unit normal S_u × S_v of
/// the surface, as far as each has (u, v) for its foot on the surface.
///
/// # Cost
/// A reference and 24 bytes, `Copy`.
#[derive(Clone, Copy, Debug)]
pub struct AtDistance<'s> {
    /// The surface the distance is measured from.
    pub surface: &'s Surface,
    /// The signed distance along the normal of the surface, in mm: 0 for the surface itself, negative against its
    /// normal.
    pub distance: f64,
    /// (u, v) near the foot of the point sought: where the foot is first sought from, and the turn a periodic
    /// parameter is taken in.
    pub near: Vec2,
}

impl AtDistance<'_> {
    /// The part of the parameter plane the foot of a point is sought in: where the surface is defined and regular.
    fn region(&self) -> Box2 {
        self.surface.domain(Box2::unbounded()).range
    }

    /// How far `p` lies from where it should: its signed distance from the surface along the normal at its foot, less
    /// the distance asked, with the foot (sought from `from`, within `region`) and the unit normal there. None where
    /// no foot is found from there or the surface has no normal at it.
    ///
    /// # Cost
    /// One foot ([`Surface::foot`]) and the first derivatives of the surface there.
    fn miss(&self, region: Box2, p: Vec3, from: Vec2) -> Option<(f64, Vec2, Vec3)> {
        let foot = self.surface.foot(p, from, region, PROJECTION_TARGET).ok()?;
        let at = self.surface.derivatives(foot.x, foot.y, 1);
        let normal = at.normal()?;
        Some(((p - at.at(0, 0)).dot(normal) - self.distance, foot, normal))
    }
}

/// A point at given distances from three surfaces.
///
/// Invariant: the signed distance of `position` from each surface, along the normal at `feet` of it, is the distance
/// asked: within [`CORRECTOR_TARGET`] from [`MeetingPoint::at_distances`]; within the tolerance given to
/// [`MeetingPoint::leaving_touch`] where the touch itself is the point.
///
/// # Cost
/// 72 bytes, `Copy`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MeetingPoint {
    /// The point.
    pub position: Vec3,
    /// (u, v) of its foot on each surface, in their order.
    pub feet: [Vec2; 3],
}

impl MeetingPoint {
    /// The point near `start` that lies at the distance of each of `sides` from its surface.
    ///
    /// Newton on the point: the signed distance of a point from a surface has the unit normal at its foot for its
    /// gradient, so the three distances are three equations in the three coordinates whose Jacobian has the three
    /// normals for its rows. The first step from a start on all three surfaces is the common point of the three
    /// tangent planes, each moved by its distance. A step to a point without a foot on one of the surfaces is
    /// shortened like one that does not improve.
    ///
    /// # Parameters
    /// - `sides`: the three surfaces with the distance from each and (u, v) near the foot on each. A plane through a
    ///   point with the distance 0 holds the point sought in that plane, e.g. across an edge.
    /// - `start`: the point Newton starts from, in mm, near the one sought: e.g. the common point of the three
    ///   surfaces, whose moved neighbour is sought.
    ///
    /// # Returns
    /// The point with its feet on the three surfaces.
    ///
    /// # Preconditions
    /// Every distance is finite, `start` is finite, and every `near` lies where its surface is defined.
    ///
    /// # Errors
    /// [`SolveError::Singular`] where the three normals lie in one plane at an iterate (two of the surfaces are
    /// tangent there, or all three contain one direction): the distances leave a line or nothing, not a point;
    /// [`SolveError::Unheld`] where `start` has no foot on one of the surfaces; [`SolveError::NotConverged`] where
    /// Newton does not reach [`CORRECTOR_TARGET`], also because the point would lie beyond the end of a surface.
    ///
    /// # Cost
    /// Per step of Newton three feet and three evaluations of first derivatives, no allocation; a few steps from a
    /// start in the basin of convergence.
    ///
    /// # Examples
    /// ```
    /// use pm_geometric_algorithms::{AtDistance, MeetingPoint};
    /// use pm_geometry::{Frame, Plane, Surface};
    /// use pm_numerics::{Vec2, Vec3};
    ///
    /// // The three coordinate planes, with their normals along z, x and y, moved by 1, 2 and 3: they meet in (2, 3, 1).
    /// let plane = |normal: Vec3, x: Vec3| Surface::Plane(Plane::new(Frame::new(Vec3::ZERO, normal, x).expect("a frame")));
    /// let (floor, wall, side) = (plane(Vec3::Z, Vec3::X), plane(Vec3::X, Vec3::Y), plane(Vec3::Y, Vec3::Z));
    /// let at = |surface, distance| AtDistance { surface, distance, near: Vec2::ZERO };
    /// let corner = MeetingPoint::at_distances([at(&floor, 1.0), at(&wall, 2.0), at(&side, 3.0)], Vec3::ZERO)
    ///     .expect("three planes across each other");
    /// assert!(corner.position.coincides(Vec3::new(2.0, 3.0, 1.0), 1e-9));
    /// ```
    pub fn at_distances(sides: [AtDistance<'_>; 3], start: Vec3) -> Result<MeetingPoint, SolveError> {
        assert!(
            start.is_finite() && sides.iter().all(|side| side.distance.is_finite()),
            "a point is sought from a finite start at finite distances, got {start:?} and {sides:?}"
        );
        let regions = sides.map(|side| side.region());
        let mut feet = sides.map(|side| side.near);
        let system = |x: &[f64; 3]| {
            let p = Vec3::new(x[0], x[1], x[2]);
            let mut values = [0.0; 3];
            let mut jacobian = [[0.0; 3]; 3];
            for k in 0..3 {
                let Some((miss, foot, normal)) = sides[k].miss(regions[k], p, feet[k]) else {
                    return (values, jacobian, false);
                };
                feet[k] = foot;
                values[k] = miss;
                jacobian[k] = [normal.x, normal.y, normal.z];
            }
            (values, jacobian, true)
        };
        let unbounded = ([f64::NEG_INFINITY; 3], [f64::INFINITY; 3]);
        let x = Newton::solve_held(
            system,
            [start.x, start.y, start.z],
            unbounded,
            CORRECTOR_TARGET,
            (NEWTON_MAX_STEPS, GN_MAX_SHRINKS),
        )?;
        let position = Vec3::new(x[0], x[1], x[2]);
        // The feet of the point itself: the last evaluation of the system may have been a step that was not taken.
        let mut at = feet;
        for k in 0..3 {
            let (_, foot, _) = sides[k]
                .miss(regions[k], position, feet[k])
                .ok_or(SolveError::NotConverged)?;
            at[k] = foot;
        }
        Ok(MeetingPoint { position, feet: at })
    }

    /// The point at the distance of each of `sides` from its surface that lies beside their feet: sought from the
    /// common point of the three tangent planes at the feet `near`, each moved by its distance.
    ///
    /// Each side names a point of its own, the one at its distance above its foot `near`, and around that point its
    /// surface at the distance is its tangent plane there to first order. Where the three points lie apart (the
    /// images of one place under surfaces that moved differently), the common point of the three planes is the point
    /// sought to first order, and Newton starts from it ([`MeetingPoint::at_distances`]). A start at a point none of
    /// the surfaces names, e.g. the place before the surfaces moved, may lie nearer to another common point of the
    /// three: within a cylinder moved across by more than its radius, nearer to its far side.
    ///
    /// The initial feet come from the same tangent planes. Project the common point into each basis
    /// (S_u, S_v) at `near` and hold the parameters within the Surface domain. This starts the foot of a
    /// point beyond a straight continuation on that continuation, even where Newton from the old foot
    /// would follow the curvature inside the old boundary. At an unresolved basis keep `near` itself.
    ///
    /// # Parameters
    /// - `sides`: the three surfaces with the distance from each and (u, v) of the foot on each that the point is
    ///   sought beside. A plane through a point with the distance 0 and its origin for its foot holds the point
    ///   sought in that plane.
    ///
    /// # Returns
    /// The point with its feet on the three surfaces.
    ///
    /// # Preconditions
    /// Every distance is finite, and every `near` lies where its surface is defined.
    ///
    /// # Errors
    /// [`SolveError::Unheld`] where a surface has no normal at its foot; [`SolveError::Singular`] where the three
    /// normals at the feet lie in one plane, or all but: the common point of the tangent planes is none, or lies
    /// outside the model space ([`Box3::model_space`]); those of [`MeetingPoint::at_distances`] from that point.
    ///
    /// # Cost
    /// Three evaluations of first derivatives and a system of three equations, then
    /// [`MeetingPoint::at_distances`]; no allocation.
    ///
    /// # Examples
    /// ```
    /// use pm_geometric_algorithms::{AtDistance, MeetingPoint};
    /// use pm_geometry::{Cylinder, Frame, Plane, Surface, SurfaceEval};
    /// use pm_numerics::{Box2, Vec2, Vec3};
    ///
    /// // A cylinder of radius 2 about the x axis, the wall x = 0 and the plane y = 0 across both: they meet at the top
    /// // (0, 0, 2) and at the bottom (0, 0, -2) of the circle in the wall. Beside the foot at the bottom of the
    /// // cylinder the point is the bottom one.
    /// let frame = |normal: Vec3, x: Vec3| Frame::new(Vec3::ZERO, normal, x).expect("a frame");
    /// let wall = Surface::Plane(Plane::new(frame(Vec3::X, Vec3::Y)));
    /// let across = Surface::Plane(Plane::new(frame(Vec3::Y, Vec3::Z)));
    /// let round = Surface::Cylinder(Cylinder::new(frame(Vec3::X, Vec3::Y), 2.0));
    /// let everywhere = round.domain(Box2::unbounded()).range;
    /// let bottom = round.foot(Vec3::new(0.0, 0.0, -2.0), Vec2::ZERO, everywhere, 1e-12).expect("a foot");
    /// let at = |surface, near| AtDistance { surface, distance: 0.0, near };
    /// let found = MeetingPoint::beside_feet([at(&round, bottom), at(&wall, Vec2::ZERO), at(&across, Vec2::ZERO)])
    ///     .expect("three surfaces across each other");
    /// assert!(found.position.coincides(Vec3::new(0.0, 0.0, -2.0), 1e-9));
    /// ```
    pub fn beside_feet(sides: [AtDistance<'_>; 3]) -> Result<MeetingPoint, SolveError> {
        assert!(
            sides.iter().all(|side| side.distance.is_finite()),
            "a point is sought at finite distances, got {sides:?}"
        );
        let mut normals = [[0.0; 3]; 3];
        let mut levels = [0.0; 3];
        let tangents = sides.map(|side| side.surface.derivatives(side.near.x, side.near.y, 1));
        for (k, (side, at)) in sides.iter().zip(&tangents).enumerate() {
            let normal = at.normal().ok_or(SolveError::Unheld)?;
            normals[k] = [normal.x, normal.y, normal.z];
            levels[k] = at.at(0, 0).dot(normal) + side.distance;
        }
        let [x, y, z] = solve_small(normals, levels).ok_or(SolveError::Singular)?;
        let start = Vec3::new(x, y, z);
        if !Box3::model_space().contains(start) {
            return Err(SolveError::Singular);
        }
        let mut predicted = sides;
        for (side, at) in predicted.iter_mut().zip(&tangents) {
            if let Some(step) = at.tangent_step_to(start) {
                side.near = side.region().held(side.near + step);
            }
        }
        MeetingPoint::at_distances(predicted, start)
    }

    /// The point `start` common to two surfaces, followed while both move to their distances: at every share of the way
    /// it lies on the curve in which the two surfaces at that share of their distances meet, and moves across that
    /// curve. For two offsets it is the point of their intersection that has come from `start`.
    ///
    /// The plane across the old curve at `start` need not meet the new one: where the distances leave little of the
    /// radius of the curve (the mitre of two rounds hollowed to nearly their radius), the new curve is a small one
    /// inside the old, and a plane across the old one passes beside it. The curve at a part of the way is close to
    /// the one before, so the plane across that one meets it. Each step solves for the point at the shares of both
    /// distances in that plane ([`MeetingPoint::at_distances`]). A step that has no such point, or over which a normal
    /// turns by more than [`FOLLOWED_TURN`] allows, is taken again half as long, down to one of [`FOLLOWED_PARTS`].
    ///
    /// The point tells the branch of the new curve, not a place of an edge on it: moving across the curve it drifts
    /// along it towards where the curve bends most, and where little of the curve is left it can come to lie a
    /// little past the image of the end of an edge that `start` lies on.
    ///
    /// # Parameters
    /// - `sides`: the two surfaces, each with its distance and (u, v) near the foot of `start` on it.
    /// - `start`: the point on both surfaces, in mm.
    ///
    /// # Returns
    /// The point at both distances, with its feet on the two surfaces.
    ///
    /// # Preconditions
    /// `start` is finite and lies on both surfaces within the tolerance of their curve; every distance is finite and
    /// every `near` lies where its surface is defined.
    ///
    /// # Errors
    /// [`SolveError::Unheld`] where a surface has no normal at a foot on the way; [`SolveError::Singular`] where the
    /// two surfaces are tangent there, so that no curve tells a direction; those of [`MeetingPoint::at_distances`]
    /// from the shortest step.
    ///
    /// # Cost
    /// That of [`MeetingPoint::at_distances`] per step: eight steps where none is taken again. A step does not grow
    /// again once it was halved, so where little of the curve is left there are more, at worst one per part
    /// ([`FOLLOWED_PARTS`]); a way that ends at its first step costs the attempts of the halvings. No allocation.
    ///
    /// # Examples
    /// ```
    /// use pm_geometric_algorithms::prelude::*;
    /// use pm_geometric_algorithms::{AtDistance, MeetingPoint};
    /// use pm_geometry::{Cylinder, Frame, Surface, SurfaceEval};
    /// use pm_numerics::{Box2, Vec3, sqrt};
    ///
    /// // Two cylinders of radius 3 about the x and the y axis meet in the mitre x = y, half an ellipse. Moved inwards
    /// // by 2.5 they meet in the same shape at a sixth of its size, on which the point stays in the plane x = y.
    /// let frame = |axis: Vec3| Frame::new(Vec3::ZERO, axis, Vec3::Z).expect("a frame");
    /// let [first, second] = [Vec3::X, Vec3::Y].map(|axis| Surface::Cylinder(Cylinder::new(frame(axis), 3.0)));
    /// let start = Vec3::new(sqrt(4.5), sqrt(4.5), sqrt(4.5));
    /// let at = |surface: &Surface| surface.project(start, surface.domain(Box2::unbounded()).range).0;
    /// let sides = [&first, &second].map(|surface| AtDistance { surface, distance: -2.5, near: at(surface) });
    /// let (found, _) = MeetingPoint::followed(sides, start).expect("the mitre shrinks towards its centre");
    /// assert!((found.x - found.y).abs() < 1e-9);
    /// assert!((sqrt(found.x * found.x + found.z * found.z) - 0.5).abs() < 1e-9);
    /// ```
    pub fn followed(sides: [AtDistance<'_>; 2], start: Vec3) -> Result<(Vec3, [Vec2; 2]), SolveError> {
        assert!(
            start.is_finite() && sides.iter().all(|side| side.distance.is_finite()),
            "a point is followed from a finite place to finite distances, got {start:?} and {sides:?}"
        );
        let feet = sides.map(|side| side.near);
        let from = (start, feet, normals_at(&sides, feet)?);
        let step = |(position, feet, normals): (Vec3, [Vec2; 2], [Vec3; 2]), share: f64| {
            let [first, second] = [0, 1].map(|k| AtDistance {
                surface: sides[k].surface,
                distance: sides[k].distance * share,
                near: feet[k],
            });
            let along = normals[0].cross(normals[1]);
            if classify(along.length(), ANGULAR_RESOLUTION) != Comparison::Greater {
                return Err(SolveError::Singular);
            }
            let frame = along
                .normalized()
                .and_then(|along| Frame::new(position, along, normals[0]))
                .ok_or(SolveError::Singular)?;
            let across = Surface::Plane(Plane::new(frame));
            let in_plane = AtDistance {
                surface: &across,
                distance: 0.0,
                near: Vec2::ZERO,
            };
            let found = MeetingPoint::at_distances([first, second, in_plane], position)?;
            let there = [found.feet[0], found.feet[1]];
            let turned = normals_at(&sides, there)?;
            if keep_direction(normals, turned) {
                Ok((found.position, there, turned))
            } else {
                Err(SolveError::NotConverged)
            }
        };
        let (position, feet, _) = followed_over_the_way(from, FOLLOWED_STEP, step).map_err(|(error, _)| error)?;
        Ok((position, feet))
    }

    /// The corner `start` of three surfaces, followed while they move to their distances: at every share of the way it
    /// lies at that share of each distance.
    ///
    /// Three surfaces can meet in several points: the line in which two planes meet passes through a cylinder twice.
    /// Which of them a corner has moved to is a property of the corner, not of the place the point is sought from. The
    /// three normals tell which way it moves, and the sense in which they turn (the sign of n₁ · (n₂ × n₃)) tells it
    /// from its neighbour: along the curve of two of the surfaces the next common point with the third passes that
    /// surface from the other side. Where the two come together the three normals lie in one plane, and beyond that the
    /// surfaces share neither. So a step holds where the point keeps that sense and no normal turns by more than
    /// [`FOLLOWED_TURN`] allows; any other is taken again half as long, down to one of [`FOLLOWED_PARTS`].
    ///
    /// # Parameters
    /// - `sides`: the three surfaces, each with its distance and (u, v) near the foot of `start` on it. In another order
    ///   the point is the same within [`CORRECTOR_TARGET`], not to the last bit.
    /// - `start`: the corner of the three surfaces themselves, in mm.
    ///
    /// # Returns
    /// The point at the three distances, with its feet on the three surfaces.
    ///
    /// # Preconditions
    /// `start` is finite and lies on the three surfaces within the tolerance of their corner; every distance is finite
    /// and every `near` lies where its surface is defined. No two of the surfaces are tangent at `start` within a
    /// tolerance above [`ANGULAR_RESOLUTION`], e.g. a round and the wall it runs into: the way the normals turn is noise
    /// there, which can be read as an end. Not checked: only the caller knows how exactly its surfaces meet.
    ///
    /// # Errors
    /// [`CornerLoss::Undetermined`] where the three normals at `start` lie in one plane within [`ANGULAR_RESOLUTION`];
    /// [`CornerLoss::Ends`] with the share of the way at which the corner is gone.
    ///
    /// # Cost
    /// Between three planes that of [`MeetingPoint::at_distances`] once, otherwise that of [`MeetingPoint::followed`].
    ///
    /// # Examples
    /// ```
    /// use pm_geometric_algorithms::prelude::*;
    /// use pm_geometric_algorithms::{AtDistance, CornerLoss, MeetingPoint};
    /// use pm_geometry::{Cylinder, Frame, Plane, Surface, SurfaceEval};
    /// use pm_numerics::{Box2, Vec3};
    ///
    /// // The x axis, the line of the planes across y and z, meets a cylinder of radius 5 about the z axis at x = 5 and
    /// // x = −5. With the plane across y moved by 3 the two points are x = 4 and x = −4, and by 5 they are one.
    /// let frame = |axis: Vec3, x: Vec3| Frame::new(Vec3::ZERO, axis, x).expect("a frame");
    /// let round = Surface::Cylinder(Cylinder::new(frame(Vec3::Z, Vec3::X), 5.0));
    /// let [side, floor] = [(Vec3::Y, Vec3::X), (Vec3::Z, Vec3::X)].map(|(n, x)| Surface::Plane(Plane::new(frame(n, x))));
    /// let corner = |x: f64, by: f64| {
    ///     let start = Vec3::new(x, 0.0, 0.0);
    ///     let sides = [(&round, 0.0), (&side, by), (&floor, 0.0)].map(|(surface, distance)| AtDistance {
    ///         surface,
    ///         distance,
    ///         near: surface.project(start, surface.domain(Box2::unbounded()).range).0,
    ///     });
    ///     MeetingPoint::followed_corner(sides, start)
    /// };
    /// for x in [5.0, -5.0] {
    ///     let found = corner(x, 3.0).expect("the line still meets the cylinder");
    ///     assert!(found.position.coincides(Vec3::new(0.8 * x, 3.0, 0.0), 1e-9));
    ///     let Err(CornerLoss::Ends { at }) = corner(x, 10.0) else { panic!("the line has left the cylinder") };
    ///     assert!((at - 0.5).abs() < 1e-3);
    /// }
    /// ```
    pub fn followed_corner(sides: [AtDistance<'_>; 3], start: Vec3) -> Result<MeetingPoint, CornerLoss> {
        assert!(
            start.is_finite() && sides.iter().all(|side| side.distance.is_finite()),
            "a corner is followed from a finite place to finite distances, got {start:?} and {sides:?}"
        );
        let sense = |[a, b, c]: [Vec3; 3]| classify(a.dot(b.cross(c)), ANGULAR_RESOLUTION);
        let feet = sides.map(|side| side.near);
        let normals = normals_at(&sides, feet).map_err(|_| CornerLoss::Undetermined)?;
        let turns = sense(normals);
        if turns == Comparison::Within {
            return Err(CornerLoss::Undetermined);
        }
        let step = |(position, feet, normals): (Vec3, [Vec2; 3], [Vec3; 3]), share: f64| {
            let at_share = [0, 1, 2].map(|k| AtDistance {
                surface: sides[k].surface,
                distance: sides[k].distance * share,
                near: feet[k],
            });
            let found = MeetingPoint::at_distances(at_share, position)?;
            let turned = normals_at(&sides, found.feet)?;
            if sense(turned) == turns && keep_direction(normals, turned) {
                Ok((found.position, found.feet, turned))
            } else {
                Err(SolveError::NotConverged)
            }
        };
        // The common point of three planes moves in a straight line at one speed: the whole way is one step.
        let straight = sides.iter().all(|side| matches!(side.surface, Surface::Plane(_)));
        let longest = if straight { FOLLOWED_PARTS } else { FOLLOWED_STEP };
        let (position, feet, _) =
            followed_over_the_way((start, feet, normals), longest, step).map_err(|(_, at)| CornerLoss::Ends { at })?;
        Ok(MeetingPoint { position, feet })
    }

    /// The point at the distances of three surfaces of which the first two touch: where the branch of the points at
    /// the distances of the two that leaves their touch along `along` reaches the distance of the third.
    ///
    /// Two surfaces that are tangent at a point, but not around it, cross there in two branches. Near the point each
    /// branch reaches the distance of a third surface once, so the three distances do not tell one point, and Newton
    /// has no step at the touch itself, where two of the three normals are one. The direction of the branch at the
    /// touch tells the point: Newton starts where the line through `touch` along `along` reaches the distance of the
    /// third surface to first order, a place that lies on that branch to first order and off the touch, where the two
    /// normals have parted ([`MeetingPoint::at_distances`]). Where `touch` itself lies at the distance of the third
    /// within `tol`, it is the point.
    ///
    /// # Parameters
    /// - `touching`: the two surfaces that touch, each with its distance and (u, v) near the foot of `touch` on it.
    /// - `third`: the third surface with its distance and (u, v) near the foot of `touch` on it.
    /// - `touch`: the point at the distances of the two at which they are tangent, in mm: e.g. the image of the end
    ///   of an edge at which its two faces are tangent, on the offsets of both.
    /// - `along`: the direction of the branch at `touch`, either way along it and of any length.
    /// - `tol`: how near to a distance counts as at it for `touch`, in mm.
    ///
    /// # Returns
    /// The point with its feet on the two touching surfaces and on the third, in that order.
    ///
    /// # Preconditions
    /// `touch` is finite and lies at the distances of the two `touching` surfaces within `tol`; `tol` is positive;
    /// every distance is finite and every `near` lies where its surface is defined.
    ///
    /// # Errors
    /// [`SolveError::Unheld`] where `touch` has no foot on one of the surfaces; [`SolveError::Singular`] where
    /// `along` has no direction or runs across the normal of the third surface at the foot of `touch`, so that the
    /// line reaches its distance nowhere; those of [`MeetingPoint::at_distances`] from the start on the line.
    ///
    /// # Cost
    /// One foot on the third surface and that of [`MeetingPoint::at_distances`]; three feet where `touch` is the
    /// point.
    ///
    /// # Examples
    /// ```
    /// use pm_geometric_algorithms::{AtDistance, MeetingPoint};
    /// use pm_geometry::{Frame, Plane, Surface, Torus};
    /// use pm_numerics::{Vec2, Vec3, sqrt};
    ///
    /// // A torus about z with the radii 10 and 3 and the plane x = 7 touch at (7, 0, 0), on the inner equator, and
    /// // cross there in two branches that leave along (0, 1, ±√(3/7)). The plane y = 0.4 cuts both; the direction
    /// // tells which of the two points is meant.
    /// let frame = |origin, z, x| Frame::new(origin, z, x).expect("not parallel");
    /// let torus = Surface::Torus(Torus::new(frame(Vec3::ZERO, Vec3::Z, Vec3::X), 10.0, 3.0));
    /// let touching = Surface::Plane(Plane::new(frame(Vec3::new(7.0, 0.0, 0.0), Vec3::X, Vec3::Y)));
    /// let cut = Surface::Plane(Plane::new(frame(Vec3::new(0.0, 0.4, 0.0), Vec3::Y, Vec3::Z)));
    /// let at = |surface, near| AtDistance { surface, distance: 0.0, near };
    /// let inner = Vec2::new(0.0, std::f64::consts::PI);
    /// let touch = Vec3::new(7.0, 0.0, 0.0);
    /// let slope = sqrt(3.0 / 7.0);
    /// let off_axis = sqrt(49.0 + 0.16) - 10.0;
    /// let height = sqrt(9.0 - off_axis * off_axis);
    /// for sign in [1.0, -1.0] {
    ///     let along = Vec3::new(0.0, 1.0, sign * slope);
    ///     let sides = [at(&torus, inner), at(&touching, Vec2::ZERO)];
    ///     let found = MeetingPoint::leaving_touch(sides, at(&cut, Vec2::ZERO), touch, along, 1e-5)
    ///         .expect("the branch crosses the plane");
    ///     assert!(found.position.coincides(Vec3::new(7.0, 0.4, sign * height), 1e-7));
    /// }
    /// ```
    pub fn leaving_touch(
        touching: [AtDistance<'_>; 2],
        third: AtDistance<'_>,
        touch: Vec3,
        along: Vec3,
        tol: f64,
    ) -> Result<MeetingPoint, SolveError> {
        assert!(
            touch.is_finite() && tol.is_finite(),
            "a point is sought from a finite touch with a finite tolerance, got {touch:?} and {tol}"
        );
        let (miss, foot, normal) = third
            .miss(third.region(), touch, third.near)
            .ok_or(SolveError::Unheld)?;
        match classify(miss, tol) {
            Comparison::Within => {
                let mut feet = [touching[0].near, touching[1].near, foot];
                for k in 0..2 {
                    let (_, at, _) = touching[k]
                        .miss(touching[k].region(), touch, touching[k].near)
                        .ok_or(SolveError::Unheld)?;
                    feet[k] = at;
                }
                return Ok(MeetingPoint { position: touch, feet });
            }
            Comparison::Less | Comparison::Greater => {}
        }
        let along = along.normalized().ok_or(SolveError::Singular)?;
        // The distance from the third surface changes along the line by the part of its direction along the normal.
        let rate = normal.dot(along);
        match classify(rate, ANGULAR_RESOLUTION) {
            Comparison::Within => return Err(SolveError::Singular),
            Comparison::Less | Comparison::Greater => {}
        }
        let start = touch - along * (miss / rate);
        let third = AtDistance { near: foot, ..third };
        MeetingPoint::at_distances([touching[0], touching[1], third], start)
    }
}

/// A curve on a surface lifted off it: the points S(c(t)) + lift · n(c(t)) for the curve c in the parameter plane of
/// the surface S, n the unit normal S_u × S_v. The image of an edge of a face on the offset of that face, without the
/// offset as a surface.
///
/// # Cost
/// The carrier (a reference and a curve in the parameter plane, cheap to clone) and 8 bytes.
#[derive(Clone, Debug)]
pub struct LiftedCurve<'s> {
    /// The surface and the curve in its parameter plane.
    pub carrier: Carrier<'s>,
    /// The signed distance along the normal of the surface, in mm; 0 for the curve on the surface itself.
    pub lift: f64,
}

/// A place of a lifted curve at a distance from a surface.
///
/// Invariant: `position` is the point of the lifted curve at `t`, and its signed distance from the surface, along the
/// normal at `foot`, is the distance asked within [`CORRECTOR_TARGET`]. Established by [`LiftedCurve::reaching`].
///
/// # Cost
/// 48 bytes, `Copy`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LiftedPoint {
    /// The parameter of the curve.
    pub t: f64,
    /// The point of the lifted curve there.
    pub position: Vec3,
    /// (u, v) of its foot on the surface it is measured from.
    pub foot: Vec2,
}

impl LiftedCurve<'_> {
    /// The point of the lifted curve at `t` and its derivative by t: S + lift · n and S′ + lift · n′ along the curve,
    /// n′ by Weingarten's rule. None where the surface has no normal there.
    ///
    /// # Parameters
    /// - `t`: the parameter of the curve in the parameter plane.
    ///
    /// # Returns
    /// The point and its velocity, in mm and mm per unit of the parameter.
    ///
    /// # Preconditions
    /// The curve in the parameter plane is defined at `t`, and the surface where it lies there.
    ///
    /// # Cost
    /// One evaluation of the curve with its first derivative and of the surface with its second ones.
    ///
    /// # Examples
    /// ```
    /// use std::f64::consts::FRAC_PI_2;
    ///
    /// use pm_geometric_algorithms::LiftedCurve;
    /// use pm_geometry::{Carrier, Cylinder, Frame, Line2, PCurve, Surface};
    /// use pm_numerics::{Vec2, Vec3};
    ///
    /// // The circle at the height 3 around a cylinder of radius 5, lifted by 2: the circle of radius 7 at that height,
    /// // run at the speed 7 per radian.
    /// let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    /// let cylinder = Surface::Cylinder(Cylinder::new(frame, 5.0));
    /// let around = PCurve::Line2(Line2::new(Vec2::new(0.0, 3.0), Vec2::new(1.0, 0.0)));
    /// let lifted = LiftedCurve { carrier: Carrier { surface: &cylinder, pcurve: around }, lift: 2.0 };
    /// let (point, velocity) = lifted.point(FRAC_PI_2).expect("a cylinder has a normal everywhere");
    /// assert!(point.coincides(Vec3::new(0.0, 7.0, 3.0), 1e-12));
    /// assert!(velocity.coincides(Vec3::new(-7.0, 0.0, 0.0), 1e-12));
    /// ```
    pub fn point(&self, t: f64) -> Option<(Vec3, Vec3)> {
        let [(foot, run), (normal, turn)] = self.unlifted(t)?;
        Some((foot + normal * self.lift, run + turn * self.lift))
    }

    /// The point of the curve on the surface at `t` with its derivative by t, and the unit normal of the surface there
    /// with its derivative along the curve. None where the surface has no normal there.
    fn unlifted(&self, t: f64) -> Option<[(Vec3, Vec3); 2]> {
        let on = self.carrier.pcurve.derivatives(t, 1);
        let (uv, rate) = (on.at(0), on.at(1));
        let at = self.carrier.surface.derivatives(uv.x, uv.y, 2);
        let normal = at.oriented_normal(at.normal()?)?;
        Some([(at.at(0, 0), at.image(rate)), (normal.n, normal.rate(rate))])
    }

    /// The place nearest `start` where the lifted curve lies at the distance of `side` from its surface, on the side
    /// towards which Newton goes from `start`: the first place the walk of [`LiftedCurve::first_reaching`] finds from
    /// `start` towards the place Newton reaches.
    ///
    /// Newton on the parameter: the signed distance of the point from the surface changes along the curve by the part
    /// of its velocity along the normal at the foot. A step to a parameter whose point has no foot is shortened like
    /// one that does not improve; the parameter stays in the domain of the carrier. Where the
    /// curve has far to go from `start` to the distance, Newton may step over a place on its way and end at a farther
    /// one (a circle reaches the offset of a sphere twice); the walk from `start` gives the nearer one.
    ///
    /// # Parameters
    /// - `side`: the surface, the distance from it, and (u, v) near the foot of the point at `start`.
    /// - `start`: the parameter Newton starts from, near the place sought: e.g. the end of an edge whose image is
    ///   sought where it meets the offset of the face beyond the next edge.
    ///
    /// # Returns
    /// The parameter, the point of the lifted curve there and its foot on the surface of `side`.
    ///
    /// # Preconditions
    /// `start`, the lift and the distance are finite. The carrier has one interval of definition. `near`
    /// lies where the surface of `side` is defined.
    ///
    /// # Errors
    /// [`SolveError::Singular`] where the curve runs along the surface at the distance: with no part of its velocity
    /// along the normal, or with so little that the place Newton reaches lies outside the model space
    /// ([`Box3::model_space`]), where no point of a body lies; [`SolveError::Unheld`] where the carrier does not hold
    /// `start` or the point there has no foot. [`SolveError::NotConverged`] where Newton does not reach
    /// [`CORRECTOR_TARGET`], including when the place lies beyond the carrier. The walk can return the errors of
    /// [`LiftedCurve::first_reaching`].
    ///
    /// # Cost
    /// One [`Carrier::domain`] query, then one point of the lifted curve and one foot per Newton step. The walk
    /// from `start` to the place Newton reached ([`LiftedCurve::first_reaching`]) takes a number of steps logarithmic
    /// in the distance over the accuracy, also at a grazing angle or a touch. The walk does not allocate.
    ///
    /// # Examples
    /// ```
    /// use pm_geometric_algorithms::{AtDistance, LiftedCurve};
    /// use pm_geometry::{Carrier, Frame, Line2, PCurve, Plane, Surface};
    /// use pm_numerics::{Vec2, Vec3};
    ///
    /// // The x axis on the plane z = 0, lifted by 1 to the height 1, and the wall x = 4 with its normal along x: the
    /// // lifted line lies 2 in front of the wall, against its normal, at x = 2.
    /// let floor = Surface::Plane(Plane::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame")));
    /// let wall = Surface::Plane(Plane::new(Frame::new(Vec3::new(4.0, 0.0, 0.0), Vec3::X, Vec3::Y).expect("a frame")));
    /// let along_x = PCurve::Line2(Line2::new(Vec2::ZERO, Vec2::new(1.0, 0.0)));
    /// let lifted = LiftedCurve { carrier: Carrier { surface: &floor, pcurve: along_x }, lift: 1.0 };
    /// let side = AtDistance { surface: &wall, distance: -2.0, near: Vec2::ZERO };
    /// let place = lifted.reaching(side, 0.0).expect("the line runs across the wall");
    /// assert!((place.t - 2.0).abs() < 1e-9);
    /// assert!(place.position.coincides(Vec3::new(2.0, 0.0, 1.0), 1e-9));
    /// ```
    pub fn reaching(&self, side: AtDistance<'_>, start: f64) -> Result<LiftedPoint, SolveError> {
        assert!(
            start.is_finite() && self.lift.is_finite() && side.distance.is_finite(),
            "a place of a lifted curve is sought from a finite start at finite distances, got {start}, {} and {}",
            self.lift,
            side.distance
        );
        reaching(self, side, start)
    }

    /// The place of the lifted curve nearest `point`, sought by Newton from `start`: its parameter and its point, the
    /// foot of `point` on the lifted curve. E.g. the parameter of a point three offsets meet in on the image of an
    /// edge between two of them, which runs through it.
    ///
    /// # Parameters
    /// - `point`: the point whose foot is sought.
    /// - `start`: the parameter Newton starts from.
    ///
    /// # Preconditions
    /// `start` and the lift are finite. The carrier has one interval of definition.
    ///
    /// # Errors
    /// [`SolveError::Unheld`] where the carrier does not hold `start`. The errors of Newton
    /// ([`Newton::solve_held`]) where it does not reach [`CORRECTOR_TARGET`], also because the foot would lie beyond
    /// an end of the curve, the surface has no normal at a place of the search or the lifted curve stands still
    /// there.
    ///
    /// # Cost
    /// One [`Carrier::domain`] query, then one point of the lifted curve per Newton step. The step is the part of
    /// the miss along the curve divided by its speed, exact on the curve and a contraction near a foot off it.
    ///
    /// # Examples
    /// ```
    /// use std::f64::consts::FRAC_PI_2;
    ///
    /// use pm_geometric_algorithms::LiftedCurve;
    /// use pm_geometry::{Carrier, Cylinder, Frame, Line2, PCurve, Surface};
    /// use pm_numerics::{Vec2, Vec3};
    ///
    /// // The circle at the height 3 around a cylinder of radius 5, lifted by 2: the circle of radius 7 at that height.
    /// // The point (0, 7, 3) lies on it at a quarter turn, and a point beside it has its foot there as well.
    /// let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    /// let cylinder = Surface::Cylinder(Cylinder::new(frame, 5.0));
    /// let around = PCurve::Line2(Line2::new(Vec2::new(0.0, 3.0), Vec2::new(1.0, 0.0)));
    /// let lifted = LiftedCurve { carrier: Carrier { surface: &cylinder, pcurve: around }, lift: 2.0 };
    /// for point in [Vec3::new(0.0, 7.0, 3.0), Vec3::new(0.0, 9.0, 4.0)] {
    ///     let (t, foot) = lifted.foot_of(point, 1.0).expect("the circle turns towards the point");
    ///     assert!((t - FRAC_PI_2).abs() < 1e-6);
    ///     assert!(foot.coincides(Vec3::new(0.0, 7.0, 3.0), 1e-6));
    /// }
    /// ```
    pub fn foot_of(&self, point: Vec3, start: f64) -> Result<(f64, Vec3), SolveError> {
        assert!(
            start.is_finite() && self.lift.is_finite(),
            "the foot on a lifted curve is sought from a finite start at a finite lift, got {start} and {}",
            self.lift
        );
        foot_of(self, point, start)
    }

    /// How far the lifted curve at `t` misses the distance of `side` from its surface: the signed distance of its point
    /// along the normal at its foot (sought from `side.near`), less the distance asked. Positive where the point lies
    /// farther along the normal than asked.
    ///
    /// # Preconditions
    /// The curve in the parameter plane is defined at `t`, which is finite; `near` lies where the surface of `side` is
    /// defined.
    ///
    /// # Errors
    /// [`SolveError::Unheld`] where the point has no foot on the surface of `side`, or either surface no normal there.
    ///
    /// # Cost
    /// One point of the lifted curve and one foot.
    ///
    /// # Examples
    /// ```
    /// use pm_geometric_algorithms::{AtDistance, LiftedCurve};
    /// use pm_geometry::{Carrier, Frame, Line2, PCurve, Plane, Surface};
    /// use pm_numerics::{Vec2, Vec3};
    ///
    /// // The x axis on the plane z = 0, lifted by 1, against the wall x = 4 at the distance −2 (in front of it): at
    /// // x = 0 the point lies 4 in front of the wall, 2 more than asked.
    /// let floor = Surface::Plane(Plane::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame")));
    /// let wall = Surface::Plane(Plane::new(Frame::new(Vec3::new(4.0, 0.0, 0.0), Vec3::X, Vec3::Y).expect("a frame")));
    /// let along_x = PCurve::Line2(Line2::new(Vec2::ZERO, Vec2::new(1.0, 0.0)));
    /// let lifted = LiftedCurve { carrier: Carrier { surface: &floor, pcurve: along_x }, lift: 1.0 };
    /// let side = AtDistance { surface: &wall, distance: -2.0, near: Vec2::ZERO };
    /// assert!((lifted.miss(side, 0.0).expect("a foot") + 2.0).abs() < 1e-12);
    /// ```
    pub fn miss(&self, side: AtDistance<'_>, t: f64) -> Result<f64, SolveError> {
        miss(self, side, t)
    }

    /// The first place of the lifted curve from `from` towards `to` where it lies at the distance of `side` from its
    /// surface within `tol`; empty where it stays farther from it or nearer over the whole range. The place where the
    /// ball that rolls on one surface along a curve first touches another: the ball touching the surface of the curve
    /// at its point there, its centre lifted by the radius, and the distance of that centre from the other surface the
    /// radius.
    ///
    /// The curve is walked from `from`. The distance from a surface changes at most as fast as the point moves, so
    /// from a place whose distance misses the one asked by m no place with the distance asked lies within |m| in
    /// space: the step by the speed is the change of the parameter that covers |m| at the speed of the lifted curve
    /// there, and at the speed at its end where that is faster. Where the curve nears the distance at a grazing angle
    /// that is a small part of the way, and the walk takes the step by the rate where it is the longer one: as far as
    /// the miss cannot reach zero while its rate changes per parameter at most [`WALK_CURVATURE_MARGIN`] times as
    /// much as it did over the step before ([`second_order_step`]), and at most [`WALK_STEP_GROWTH`] times as far as
    /// that step. Such a step holds where the change of the rate over the step itself allows it and is shortened
    /// where not. A walk, not a proof, but deterministic: the step by the speed holds as far as the speed between its
    /// ends stays below the faster of the two, the step by the rate as far as the rate changes between its ends as
    /// the two ends show. Within `tol` of the distance the step by the speed is `tol` long in space.
    ///
    /// Where the miss changes its sign between two places, the root search between them ([`Roots::find_in`], to
    /// [`CORRECTOR_TARGET`]) gives the place. Where the curve nears the distance at one end of a step and leaves it at
    /// the other, it turns between them: in a step longer than `tol` in space the place of the turn, the root of the
    /// rate, is a place of the walk, and where the miss has changed its sign there, the root search between the start
    /// of the step and the turn gives the place; in a shorter step the two ends are the turn within `tol`. Where the walk leaves the zone within `tol` again without a change of sign, the curve came to the
    /// distance and turned back, a touch, and the place of the zone nearest the distance is it. A miss of exactly
    /// zero is the place itself, also at `from`.
    ///
    /// # Parameters
    /// - `side`: the surface, the distance from it, and (u, v) near the foot of the point at `from`.
    /// - `from`: the end of the range of the parameter the walk starts from.
    /// - `to`: the other end, before or after `from`.
    /// - `tol`: the miss of the distance that counts as reaching it, in mm.
    ///
    /// # Returns
    /// The parameter, the point of the lifted curve there and its foot on the surface of `side`.
    ///
    /// # Preconditions
    /// The range lies where the curve in the parameter plane is defined; `from`, `to`, the lift and the distance are
    /// finite; `tol` > 0; `near` lies where the surface of `side` is defined.
    ///
    /// # Errors
    /// [`SolveError::Unheld`] where a point of the walk has no foot on the surface of `side` or the surface no normal
    /// there; [`SolveError::Singular`] where the lifted curve stands still at a place of the walk off the distance, or
    /// a step is shorter than the parameter resolves; [`SolveError::NotConverged`] from the root search.
    ///
    /// # Cost
    /// Per step a point of the lifted curve and one foot. Few steps where the curve runs across the distance. Where
    /// it nears the distance at a grazing angle or touches it, a step by the rate covers a share of the way that is
    /// left, (√3 − 1) / 2 of it towards a touch of the second order, so the number of steps grows with the logarithm
    /// of the way over `tol`: some tens for a touch a model space away. Then the root search. No allocation.
    ///
    /// # Examples
    /// ```
    /// use pm_geometric_algorithms::{AtDistance, LiftedCurve};
    /// use pm_geometry::{Carrier, Circle2, Frame, Frame2, PCurve, Plane, Surface};
    /// use pm_numerics::{Vec2, Vec3};
    ///
    /// // A circle of radius 3 about the origin of the plane z = 0, lifted by 1, and the wall x = 2: the lifted circle
    /// // crosses the wall at the angles ±0.841. Walked from the angle 0, which lies beyond the wall, it reaches it
    /// // first at 0.841; walked back from π, at the angle 2π − 0.841 ahead of π on its way down.
    /// let floor = Surface::Plane(Plane::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame")));
    /// let wall = Surface::Plane(Plane::new(Frame::new(Vec3::new(2.0, 0.0, 0.0), Vec3::X, Vec3::Y).expect("a frame")));
    /// let axes = Frame2::new(Vec2::ZERO, Vec2::new(1.0, 0.0), Vec2::new(0.0, 1.0));
    /// let circle = PCurve::Circle2(Circle2::new(axes, 3.0));
    /// let lifted = LiftedCurve { carrier: Carrier { surface: &floor, pcurve: circle }, lift: 1.0 };
    /// let side = AtDistance { surface: &wall, distance: 0.0, near: Vec2::ZERO };
    /// let first = lifted.first_reaching(side, (0.0, 3.0), 1e-9).expect("a foot everywhere").expect("it crosses");
    /// assert!((first.t - (2.0f64 / 3.0).acos()).abs() < 1e-9);
    /// let back = lifted.first_reaching(side, (6.0, 3.0), 1e-9).expect("a foot everywhere").expect("it crosses");
    /// assert!((back.t - (std::f64::consts::TAU - (2.0f64 / 3.0).acos())).abs() < 1e-9);
    /// ```
    pub fn first_reaching(
        &self,
        side: AtDistance<'_>,
        (from, to): (f64, f64),
        tol: f64,
    ) -> Result<Option<LiftedPoint>, SolveError> {
        assert!(
            from.is_finite()
                && to.is_finite()
                && self.lift.is_finite()
                && side.distance.is_finite()
                && compare_exact(tol, 0.0, "a tolerance as given, checked as the precondition") == Ordering::Greater,
            "the first place of a lifted curve is sought over a finite range at finite distances within a positive \
             tolerance, got [{from}, {to}], {}, {} and {tol}",
            self.lift,
            side.distance
        );
        first_reaching(self, side, (from, to), tol)
    }
}

/// A curve in space a place is sought along by Newton or by a walk: its point with its velocity, and where it is
/// defined.
trait Running {
    /// The point at `t` and its derivative by t; none where the curve has none there.
    fn point(&self, t: f64) -> Option<(Vec3, Vec3)>;

    /// The one interval over which the curve is defined; none where that is empty.
    fn defined(&self) -> Option<Range>;
}

impl Running for LiftedCurve<'_> {
    fn point(&self, t: f64) -> Option<(Vec3, Vec3)> {
        LiftedCurve::point(self, t)
    }

    fn defined(&self) -> Option<Range> {
        self.carrier.domain(f64::NEG_INFINITY, f64::INFINITY).range
    }
}

/// The start and bounds of a search along `curve`. Bisection locates a surface limit from within, so a start at that
/// limit may lie one parameter resolution beyond the computed bound.
///
/// # Errors
/// [`SolveError::Unheld`] if the curve does not hold the start.
fn search_range(curve: &impl Running, start: f64) -> Result<(f64, Range), SolveError> {
    let range = curve.defined().ok_or(SolveError::Unheld)?;
    match range.holds(start) {
        Placement::Before | Placement::Beyond => Err(SolveError::Unheld),
        Placement::Within => Ok((
            clamp_exact(
                start,
                range.lo(),
                range.hi(),
                "Newton requires the start inside its computed bounds even at a limit within parameter resolution",
            ),
            range,
        )),
    }
}

/// The place of `curve` at the distance of `side` nearest `start`, as [`LiftedCurve::reaching`] describes it, with its
/// preconditions, errors and cost.
fn reaching(curve: &impl Running, side: AtDistance<'_>, start: f64) -> Result<LiftedPoint, SolveError> {
    let (start, defined) = search_range(curve, start)?;
    let region = side.region();
    let mut foot = side.near;
    let system = |t: &[f64; 1]| {
        let found = curve
            .point(t[0])
            .and_then(|(position, velocity)| Some((side.miss(region, position, foot)?, velocity)));
        match found {
            Some(((miss, at, normal), velocity)) => {
                foot = at;
                ([miss], [[normal.dot(velocity)]], true)
            }
            None => ([0.0], [[0.0]], false),
        }
    };
    let t = Newton::solve_held(
        system,
        [start],
        ([defined.lo()], [defined.hi()]),
        CORRECTOR_TARGET,
        (NEWTON_MAX_STEPS, GN_MAX_SHRINKS),
    )?[0];
    if compare_exact(
        t,
        start,
        "the place Newton reached against its start: the same where it took no step",
    ) == Ordering::Equal
    {
        // The point and its foot at the parameter itself: the last evaluation may have been a step not taken.
        let (position, _) = curve.point(t).ok_or(SolveError::NotConverged)?;
        let (_, foot, _) = side.miss(region, position, foot).ok_or(SolveError::NotConverged)?;
        return Ok(LiftedPoint { t, position, foot });
    }
    // A place outside the model space is none: within the model the curve runs along the surface at the distance.
    let (reached, _) = curve.point(t).ok_or(SolveError::NotConverged)?;
    if !Box3::model_space().contains(reached) {
        return Err(SolveError::Singular);
    }
    // The place Newton reached lies within its target of the distance, where the walk stops at the latest.
    first_reaching(curve, side, (start, t), CORRECTOR_TARGET)?.ok_or(SolveError::NotConverged)
}

/// The place of `curve` nearest `point`, sought from `start`, as [`LiftedCurve::foot_of`] describes it, with its
/// preconditions, errors and cost.
fn foot_of(curve: &impl Running, point: Vec3, start: f64) -> Result<(f64, Vec3), SolveError> {
    let (start, defined) = search_range(curve, start)?;
    let system = |t: &[f64; 1]| {
        let along = curve
            .point(t[0])
            .and_then(|(position, velocity)| Some((position, velocity.normalized()?, velocity.length())));
        match along {
            Some((position, direction, speed)) => ([(position - point).dot(direction)], [[speed]], true),
            None => ([0.0], [[0.0]], false),
        }
    };
    let t = Newton::solve_held(
        system,
        [start],
        ([defined.lo()], [defined.hi()]),
        CORRECTOR_TARGET,
        (NEWTON_MAX_STEPS, GN_MAX_SHRINKS),
    )?[0];
    let (position, _) = curve.point(t).ok_or(SolveError::NotConverged)?;
    Ok((t, position))
}

/// How far `curve` at `t` misses the distance of `side`, as [`LiftedCurve::miss`] describes it, with its preconditions,
/// errors and cost.
fn miss(curve: &impl Running, side: AtDistance<'_>, t: f64) -> Result<f64, SolveError> {
    assert!(t.is_finite(), "a curve is measured at a finite parameter, got {t}");
    let (position, _) = curve.point(t).ok_or(SolveError::Unheld)?;
    let (miss, _, _) = side
        .miss(side.region(), position, side.near)
        .ok_or(SolveError::Unheld)?;
    Ok(miss)
}

/// The first place of `curve` at the distance of `side` on the walk between the two parameters, as
/// [`LiftedCurve::first_reaching`] describes it, with its preconditions, errors and cost.
fn first_reaching(
    curve: &impl Running,
    side: AtDistance<'_>,
    (from, to): (f64, f64),
    tol: f64,
) -> Result<Option<LiftedPoint>, SolveError> {
    let region = side.region();
    let at = |t: f64, foot: &mut Vec2| -> Result<Walked, SolveError> {
        let (position, velocity) = curve.point(t).ok_or(SolveError::Unheld)?;
        let (miss, on, normal) = side.miss(region, position, *foot).ok_or(SolveError::Unheld)?;
        *foot = on;
        Ok(Walked {
            t,
            miss,
            rate: normal.dot(velocity),
            speed: velocity.length(),
            position,
            foot: on,
        })
    };
    Ok(first_place(&at, (from, to), side.near, tol)?.map(Walked::place))
}

/// The curve between two lifted curves of one edge ([`LiftedCurve`]), one on either of its two faces, lifted by one
/// distance d: the point p + d · (n₁ + n₂) / (1 + n₁ · n₂) for the point p of the edge and the unit normals n₁ and n₂
/// of the two faces there, on the side of the lift. It lies at the distance d from both tangent planes: in the plane
/// across the edge it is their crossing, and where the faces are tangent it is the one image both have. So it runs
/// through every place at which the angle θ between the faces passes zero, where the crossing of the two offsets is
/// not determined. From the offsets themselves it lies as far as their curvature bends them over the way d · θ / 2 from
/// the images to it, κ · (d · θ / 2)² / 2, besides how far the edge lies from its faces. p is the middle between the
/// points of the two curves on their surfaces.
///
/// Invariant: the two curves have one parameter and lifts of one amount. Established by [`BisectorCurve::between`].
///
/// # Cost
/// Two lifted curves.
#[derive(Clone, Debug)]
pub struct BisectorCurve<'s> {
    /// The curve of the edge on each of its faces, with its lift.
    sides: [LiftedCurve<'s>; 2],
    /// 1 where both lifts run along the normals of their surfaces or both against them, −1 otherwise.
    sense: f64,
}

impl Running for BisectorCurve<'_> {
    fn point(&self, t: f64) -> Option<(Vec3, Vec3)> {
        BisectorCurve::point(self, t)
    }

    fn defined(&self) -> Option<Range> {
        Some(Range::new(f64::NEG_INFINITY, f64::INFINITY))
    }
}

impl<'s> BisectorCurve<'s> {
    /// The curve between `sides`, the curves of one edge on its two faces, each lifted to the side of the offset.
    ///
    /// # Preconditions
    /// At every parameter the two curves on their surfaces have one point within the tolerance of the edge; the lifts
    /// are finite, not 0 and of one amount within the linear resolution.
    ///
    /// # Cost
    /// O(1).
    ///
    /// # Examples
    /// ```
    /// use pm_geometric_algorithms::{AtDistance, BisectorCurve, LiftedCurve};
    /// use pm_geometry::{Carrier, Frame, Line2, PCurve, Plane, Surface};
    /// use pm_numerics::{Vec2, Vec3};
    ///
    /// // Two planes through the x axis, one with its normal along z, the other along y, both lifted by 2: the line
    /// // y = z = 2, where the two offsets cross. It reaches the wall x = 4 at its own parameter 4.
    /// let plane = |normal| Surface::Plane(Plane::new(Frame::new(Vec3::ZERO, normal, Vec3::X).expect("a frame")));
    /// let (floor, side, wall) = (plane(Vec3::Z), plane(Vec3::Y), {
    ///     let frame = Frame::new(Vec3::new(4.0, 0.0, 0.0), Vec3::X, Vec3::Y).expect("a frame");
    ///     Surface::Plane(Plane::new(frame))
    /// });
    /// let along_x = PCurve::Line2(Line2::new(Vec2::ZERO, Vec2::new(1.0, 0.0)));
    /// let lifted = |surface| LiftedCurve { carrier: Carrier { surface, pcurve: along_x.clone() }, lift: 2.0 };
    /// let between = BisectorCurve::between([lifted(&floor), lifted(&side)]);
    /// let (point, velocity) = between.point(1.0).expect("planes have normals");
    /// assert!(point.coincides(Vec3::new(1.0, 2.0, 2.0), 1e-12) && velocity.coincides(Vec3::X, 1e-12));
    /// let at_wall = AtDistance { surface: &wall, distance: 0.0, near: Vec2::ZERO };
    /// let end = between.reaching(at_wall, 1.0).expect("the line runs across the wall");
    /// assert!((end.t - 4.0).abs() < 1e-9 && end.position.coincides(Vec3::new(4.0, 2.0, 2.0), 1e-9));
    /// ```
    pub fn between(sides: [LiftedCurve<'s>; 2]) -> BisectorCurve<'s> {
        let [a, b] = [sides[0].lift, sides[1].lift];
        assert!(
            a.is_finite()
                && b.is_finite()
                && [a, b]
                    .iter()
                    .all(|lift| classify(lift.abs(), LINEAR_RESOLUTION) == Comparison::Greater)
                && classify(a.abs() - b.abs(), LINEAR_RESOLUTION) == Comparison::Within,
            "the two curves of an edge are lifted by one distance other than 0, got {a} and {b}"
        );
        let sense = match Roots::sign(a * b) {
            Ordering::Less => -1.0,
            Ordering::Equal | Ordering::Greater => 1.0,
        };
        BisectorCurve { sides, sense }
    }

    /// The range over which both curves on the surfaces are defined.
    fn given(&self) -> Option<Range> {
        let [a, b] = [&self.sides[0], &self.sides[1]].map(Running::defined);
        let (a, b) = (a?, b?);
        let lo = larger_exact(
            a.lo(),
            b.lo(),
            "the starts of two intervals: both curves are defined from the later",
        );
        let hi = smaller_exact(
            a.hi(),
            b.hi(),
            "the ends of two intervals: both curves are defined to the earlier",
        );
        (compare_exact(
            lo,
            hi,
            "the ends of the common interval, which is empty where they pass",
        ) != Ordering::Greater)
            .then(|| Range::new(lo, hi))
    }

    /// The parameter nearest `t` at which both curves on the surfaces are defined.
    fn held(&self, t: f64) -> Option<f64> {
        let given = self.given()?;
        Some(clamp_exact(
            t,
            given.lo(),
            given.hi(),
            "a parameter against the ends of what is given, beyond which the curve runs on straight from the end",
        ))
    }

    /// The point at `t` and its derivative by t. Beyond the end of a curve on a surface the point runs on along the
    /// tangent there: how far it leaves the offsets on the way, the caller measures. None where a surface has no normal
    /// there, or the faces fold back onto each other: their tangent planes moved to the sides of their lifts have no
    /// crossing.
    ///
    /// # Preconditions
    /// `t` is finite.
    ///
    /// # Cost
    /// That of two points of a lifted curve ([`LiftedCurve::point`]).
    pub fn point(&self, t: f64) -> Option<(Vec3, Vec3)> {
        assert!(t.is_finite(), "a curve has a point at a finite parameter, got {t}");
        let held = self.held(t)?;
        let (point, velocity) = self.point_within(held)?;
        Some((point + velocity * (t - held), velocity))
    }

    /// [`BisectorCurve::point`] at a parameter at which both curves are defined.
    fn point_within(&self, t: f64) -> Option<(Vec3, Vec3)> {
        let [([(p, dp), (n, dn)], a), ([(q, dq), (m, dm)], b)] = [
            (self.sides[0].unlifted(t)?, self.sides[0].lift),
            (self.sides[1].unlifted(t)?, self.sides[1].lift),
        ];
        let open = 1.0 + self.sense * n.dot(m);
        if classify(open, ANGULAR_RESOLUTION) != Comparison::Greater {
            return None;
        }
        let opens = self.sense * (dn.dot(m) + n.dot(dm));
        let way = (n * a + m * b) * (1.0 / open);
        let rate = (dn * a + dm * b - way * opens) * (1.0 / open);
        Some(((p + q) * 0.5 + way, (dp + dq) * 0.5 + rate))
    }

    /// The point of the crossing of the two offsets in the plane across the curve at `t`, as far as it is determined:
    /// from the point q of the curve ([`BisectorCurve::point`]) by the step δ in that plane that makes
    ///
    /// Σ (mₖ(q + δ))² + (`open` · δ·l)²
    ///
    /// least, mₖ the misses of the distances from the two surfaces and l the direction in the plane along both tangent
    /// planes, across the edge. Where the sine of the angle between the faces is large against `open` it is the
    /// crossing; where it is small the point stays at q, since a miss within the tolerance would move the crossing
    /// farther than is known; between them it passes from the one to the other without a jump.
    ///
    /// # Parameters
    /// - `t`: the parameter of the edge.
    /// - `open`: the sine below which the crossing is not determined: the tolerance to which the faces are known over
    ///   the distance the crossing may lie off.
    ///
    /// # Returns
    /// The point with (u, v) of its feet on the two surfaces. None where the curve has no point there or stands still,
    /// a point on the way has no foot, or the steps do not come to rest.
    ///
    /// # Preconditions
    /// `t` is finite, `open` > 0.
    ///
    /// # Cost
    /// Per step two feet; two or three steps.
    pub fn crossing(&self, t: f64, open: f64) -> Option<(Vec3, [Vec2; 2])> {
        assert!(
            open.is_finite() && Roots::sign(open) == Ordering::Greater,
            "a crossing is determined from a positive sine, got {open}"
        );
        let held = self.held(t)?;
        let (start, velocity) = self.point(t)?;
        let along = velocity.normalized()?;
        let sides = [0, 1].map(|k| {
            let LiftedCurve { carrier, lift } = &self.sides[k];
            AtDistance {
                surface: carrier.surface,
                distance: *lift,
                near: carrier.pcurve.eval(held),
            }
        });
        let regions = [sides[0].region(), sides[1].region()];
        let mut feet = [sides[0].near, sides[1].near];
        let mut across: Option<Vec3> = None;
        let mut step = Vec3::ZERO;
        for _ in 0..NEWTON_MAX_STEPS {
            let mut normals = [Vec3::ZERO; 2];
            let mut misses = [0.0; 2];
            for k in 0..2 {
                (misses[k], feet[k], normals[k]) = sides[k].miss(regions[k], start + step, feet[k])?;
            }
            // Between the two normals, and across that along both faces: the directions of the first step are kept.
            let l = match across {
                Some(l) => l,
                None => *across.insert(along.cross(normals[0] + normals[1] * self.sense).normalized()?),
            };
            let up = l.cross(along);
            let rates = normals.map(|n| (n.dot(up), n.dot(l)));
            let sum = |of: &dyn Fn(usize) -> f64| of(0) + of(1);
            let system = [
                [sum(&|k| rates[k].0 * rates[k].0), sum(&|k| rates[k].0 * rates[k].1)],
                [
                    sum(&|k| rates[k].0 * rates[k].1),
                    sum(&|k| rates[k].1 * rates[k].1) + open * open,
                ],
            ];
            let right = [
                -sum(&|k| rates[k].0 * misses[k]),
                -sum(&|k| rates[k].1 * misses[k]) - open * open * step.dot(l),
            ];
            let [x, y] = solve_small(system, right)?;
            let next = up * x + l * y;
            step = step + next;
            if next.coincides(Vec3::ZERO, CORRECTOR_TARGET) {
                return Some((start + step, feet));
            }
        }
        None
    }

    /// The place nearest `start` where the curve lies at the distance of `side` from its surface: that of
    /// [`LiftedCurve::reaching`] on this curve, with its parameters, preconditions, errors and cost. E.g. the end of
    /// the new edge between two offset faces on the offset of a third.
    pub fn reaching(&self, side: AtDistance<'_>, start: f64) -> Result<LiftedPoint, SolveError> {
        assert!(
            start.is_finite() && side.distance.is_finite(),
            "a place is sought from a finite start at a finite distance, got {start} and {}",
            side.distance
        );
        reaching(self, side, start)
    }

    /// The place of the curve nearest `point`, sought by Newton from `start`: that of [`LiftedCurve::foot_of`] on this
    /// curve, with its parameters, preconditions, errors and cost.
    pub fn foot_of(&self, point: Vec3, start: f64) -> Result<(f64, Vec3), SolveError> {
        assert!(
            start.is_finite() && point.is_finite(),
            "the foot of a finite point is sought from a finite start, got {point:?} and {start}"
        );
        foot_of(self, point, start)
    }

    /// How far the point at `t` misses the distance of `side` from its surface: that of [`LiftedCurve::miss`] on this
    /// curve, with its preconditions, errors and cost.
    pub fn miss(&self, side: AtDistance<'_>, t: f64) -> Result<f64, SolveError> {
        miss(self, side, t)
    }
}

/// The new edge of an offset sheet over one of the sheet, known without the offsets as surfaces: the place on it
/// nearest a point can be sought ([`EdgeImage::common_point`]).
///
/// Invariant: the `open` of a crossing is finite and above 0. Established by whoever makes it.
///
/// # Cost
/// The larger of its variants, no allocation of its own.
#[derive(Clone, Debug)]
pub enum EdgeImage<'s> {
    /// The curve of the edge on one face, lifted off it: where the faces beside it have one image of the edge.
    Lifted(LiftedCurve<'s>),
    /// The crossing of the offsets of the two faces beside the curve between the two images, as far as it is determined
    /// ([`BisectorCurve::crossing`]). It runs along that curve up to the second order, so the velocity of the curve is
    /// taken for its own.
    Crossing {
        /// The curve between the images.
        beside: BisectorCurve<'s>,
        /// The sine of the angle between the faces below which the crossing is not determined.
        open: f64,
    },
}

impl Running for EdgeImage<'_> {
    fn point(&self, t: f64) -> Option<(Vec3, Vec3)> {
        match self {
            EdgeImage::Lifted(curve) => curve.point(t),
            EdgeImage::Crossing { beside, open } => {
                let (_, velocity) = beside.point(t)?;
                Some((beside.crossing(t, *open)?.0, velocity))
            }
        }
    }

    fn defined(&self) -> Option<Range> {
        match self {
            EdgeImage::Lifted(curve) => curve.defined(),
            EdgeImage::Crossing { beside, .. } => beside.defined(),
        }
    }
}

impl EdgeImage<'_> {
    /// The place of the image nearest `point`, sought from `start`: as [`LiftedCurve::foot_of`], with its
    /// preconditions, errors and cost; per step on a crossing that of [`BisectorCurve::crossing`].
    pub fn foot_of(&self, point: Vec3, start: f64) -> Result<(f64, Vec3), SolveError> {
        match self {
            EdgeImage::Lifted(curve) => curve.foot_of(point, start),
            EdgeImage::Crossing { .. } => {
                assert!(
                    start.is_finite() && point.is_finite(),
                    "the foot of a finite point is sought from a finite start, got {point:?} and {start}"
                );
                foot_of(self, point, start)
            }
        }
    }

    /// The point nearest all of `images`, each with the parameter of its end at the vertex they share: the one with the
    /// least sum of the squares of its distances from them. The vertex of an offset sheet at which faces meet that are
    /// all nearly tangent to each other: every point near the images of the vertex lies on all the offsets within the
    /// second order, so the offsets do not tell it; the images of the edges, which run across each other, do.
    ///
    /// Each step replaces every image by its tangent line at its place nearest the point so far, or at its end where
    /// that place lies beyond it, and takes the point nearest those lines: one linear system of three equations.
    ///
    /// # Returns
    /// The point; how far it lies from the images, the caller measures ([`EdgeImage::foot_of`]).
    ///
    /// # Preconditions
    /// At least two images, each defined at its parameter, which is finite.
    ///
    /// # Errors
    /// [`SolveError::Singular`] where the images all run in one direction, which leaves a line of points;
    /// [`SolveError::Unheld`] where an image has no point at its parameter or stands still there;
    /// [`SolveError::NotConverged`] where the steps do not come to rest within [`CORRECTOR_TARGET`].
    ///
    /// # Cost
    /// Per step a foot and a point on each image, no allocation; two or three steps where the point lies near the ends.
    ///
    /// # Examples
    /// ```
    /// use pm_geometric_algorithms::{EdgeImage, LiftedCurve};
    /// use pm_geometry::{Carrier, Frame, Line2, PCurve, Plane, Surface};
    /// use pm_numerics::{Vec2, Vec3};
    ///
    /// // Two edges on the plane z = 0, along x through y = 1 and along y through x = 2, lifted by 3: they cross there.
    /// let floor = Surface::Plane(Plane::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame")));
    /// let image = |from, along| {
    ///     let pcurve = PCurve::Line2(Line2::new(from, along));
    ///     EdgeImage::Lifted(LiftedCurve { carrier: Carrier { surface: &floor, pcurve }, lift: 3.0 })
    /// };
    /// let images = [
    ///     (image(Vec2::new(0.0, 1.0), Vec2::new(1.0, 0.0)), 0.0),
    ///     (image(Vec2::new(2.0, 0.0), Vec2::new(0.0, 1.0)), 0.0),
    /// ];
    /// let point = EdgeImage::common_point(&images).expect("they run across each other");
    /// assert!(point.coincides(Vec3::new(2.0, 1.0, 3.0), 1e-9));
    /// ```
    pub fn common_point(images: &[(EdgeImage<'_>, f64)]) -> Result<Vec3, SolveError> {
        assert!(images.len() >= 2, "a point is common to at least two images");
        let mut point = images[0].0.point(images[0].1).ok_or(SolveError::Unheld)?.0;
        for _ in 0..NEWTON_MAX_STEPS {
            let mut system = [[0.0; 3]; 3];
            let mut right = [0.0; 3];
            for (image, end) in images {
                let near = image.foot_of(point, *end).map_or(*end, |(t, _)| t);
                let (on, velocity) = image.point(near).ok_or(SolveError::Unheld)?;
                let along = velocity.normalized().ok_or(SolveError::Unheld)?;
                // The part of a vector across the line: v − (v · a) a.
                let axes = [Vec3::X, Vec3::Y, Vec3::Z].map(|axis| axis - along * along.dot(axis));
                for ((row, value), axis) in system.iter_mut().zip(&mut right).zip(axes) {
                    row[0] += axis.x;
                    row[1] += axis.y;
                    row[2] += axis.z;
                    *value += axis.dot(on);
                }
            }
            let [x, y, z] = solve_small(system, right).ok_or(SolveError::Singular)?;
            let next = Vec3::new(x, y, z);
            if next.coincides(point, CORRECTOR_TARGET) {
                return Ok(next);
            }
            point = next;
        }
        Err(SolveError::NotConverged)
    }
}

/// The first place of a walk from `from` towards `to` whose miss is zero within `tol`, as
/// [`LiftedCurve::first_reaching`] describes it; empty where the miss stays off zero over the whole range.
///
/// # Parameters
/// - `at`: the place of the walk at a parameter, from the parameters near its foot, which it moves to the foot: (u, v)
///   on a surface, the parameter of a curve.
/// - `near`: the parameters near the foot of the place at `from`.
///
/// # Preconditions
/// `from` and `to` are finite, `tol` > 0, and `at` gives a place at every parameter between them or an error. The
/// speed of a place bounds how fast its miss changes.
///
/// # Errors
/// The errors of `at`; [`SolveError::Singular`] where the speed of a place off zero is zero, or a step is shorter
/// than the parameter resolves; [`SolveError::NotConverged`] from the root search.
///
/// # Cost
/// One call of `at` per step and per step of a root search; the number of steps as [`LiftedCurve::first_reaching`]
/// gives it. No allocation.
pub(crate) fn first_place<F: Copy>(
    at: &impl Fn(f64, &mut F) -> Result<Walked<F>, SolveError>,
    (from, to): (f64, f64),
    near: F,
    tol: f64,
) -> Result<Option<Walked<F>>, SolveError> {
    let ahead = compare_exact(
        to,
        from,
        "the ends of the range as given, whose order is the direction of the walk",
    );
    let mut foot = near;
    let mut here = at(from, &mut foot)?;
    // The sign of the miss along the walk: it ends where the miss would change it.
    let sense = match Roots::sign(here.miss) {
        Ordering::Less => -1.0,
        Ordering::Equal | Ordering::Greater => 1.0,
    };
    // The rate at which a place leaves the distance in the direction of the walk: below zero where it nears it.
    let leaving = |place: &Walked<F>| match ahead {
        Ordering::Greater => sense * place.rate,
        Ordering::Less | Ordering::Equal => -sense * place.rate,
    };
    // The place nearest the distance in the zone within the tolerance the walk is in.
    let mut nearest: Option<Walked<F>> = None;
    // Of the step before: how much the rate of the miss changed per parameter over it, and its length.
    let mut before: Option<(f64, f64)> = None;
    loop {
        if compare_exact(here.miss, 0.0, "a miss of exactly zero is the place itself") == Ordering::Equal {
            return Ok(Some(here));
        }
        let within = match classify(here.miss, tol) {
            Comparison::Within => true,
            Comparison::Less | Comparison::Greater => false,
        };
        match (within, nearest) {
            (true, Some(n)) => nearest = Some(n.nearer(here)),
            (true, None) => nearest = Some(here),
            (false, Some(n)) => return Ok(Some(n)),
            (false, None) => {}
        }
        if compare_exact(
            here.t,
            to,
            "a place of the walk against its end, which it reaches exactly",
        ) == Ordering::Equal
        {
            return Ok(nearest);
        }
        let reach = if within { tol } else { here.miss.abs() };
        let by_rate = |curvature: f64| second_order_step(here.miss.abs(), leaving(&here), curvature);
        let mut change = parameter_step(reach, here.speed).ok_or(SolveError::Singular)?;
        if let Some((curvature, length)) = before {
            let grown = smaller_exact(
                by_rate(WALK_CURVATURE_MARGIN * curvature),
                WALK_STEP_GROWTH * length,
                "the step by the rate against the longest one the step before allows",
            );
            change = larger_exact(change, grown, "the step by the speed against the one by the rate");
        }
        let there = loop {
            let next = walked_on(here.t, change, to);
            let mut beyond = foot;
            let there = at(next, &mut beyond)?;
            let taken = (there.t - here.t).abs();
            if compare_exact(taken, 0.0, "a step the parameter has no room for moves nothing") == Ordering::Equal {
                return Err(SolveError::Singular);
            }
            // The step as asked, or as far as the end of the walk let it go.
            let step = smaller_exact(
                change,
                taken,
                "a step as asked against it as cut at the end of the walk",
            );
            let curvature = (there.rate - here.rate).abs() / taken;
            let by_speed = parameter_step(reach, there.speed);
            let holds = |allowed: f64| {
                compare_exact(step, allowed, "the step taken against one that is allowed") != Ordering::Greater
            };
            // The step holds by the speed at its end, or by the rate with its change over the step itself.
            let Some(slower) = by_speed.filter(|&allowed| !holds(allowed) && !holds(by_rate(curvature))) else {
                foot = beyond;
                before = Some((curvature, taken));
                break there;
            };
            let shorter = smaller_exact(
                by_rate(WALK_CURVATURE_MARGIN * curvature),
                step / WALK_STEP_GROWTH,
                "the step by the rate seen against a part of the step that did not hold",
            );
            change = larger_exact(slower, shorter, "the step by the speed against the one by the rate");
        };
        let (lo, hi) = match ahead {
            Ordering::Greater => (here, there),
            Ordering::Less | Ordering::Equal => (there, here),
        };
        let crossing = |(lo, hi): (Walked<F>, Walked<F>)| -> Result<Walked<F>, SolveError> {
            root_between(at, (lo, hi), foot, |w| (w.miss, w.rate), CORRECTOR_TARGET)
        };
        if Roots::brackets(here.miss, there.miss) {
            return Ok(Some(crossing((lo, hi))?));
        }
        // The curve nears the distance at one end of the step and leaves it at the other: between them it turns,
        // at the place where the rate of the miss is zero. Within a step the tolerance covers, the ends are the turn.
        let speed = larger_exact(
            here.speed,
            there.speed,
            "the faster of the speeds at the ends of a step",
        );
        let known = parameter_step(tol, speed).ok_or(SolveError::Singular)?;
        let turns = Roots::brackets(leaving(&here), leaving(&there)) && Roots::sign(leaving(&here)) == Ordering::Less;
        let wider =
            compare_exact(hi.t - lo.t, known, "a step against the one the tolerance covers") == Ordering::Greater;
        if turns && wider {
            let slope = sense * (hi.rate - lo.rate) / (hi.t - lo.t);
            let target = slope * known;
            let turn = root_between(at, (lo, hi), foot, |w| (sense * w.rate, slope), target)?;
            if Roots::brackets(here.miss, turn.miss) {
                let before_turn = match ahead {
                    Ordering::Greater => (here, turn),
                    Ordering::Less | Ordering::Equal => (turn, here),
                };
                return Ok(Some(crossing(before_turn)?));
            }
            match classify(turn.miss, tol) {
                Comparison::Within => nearest = Some(nearest.map_or(turn, |n| n.nearer(turn))),
                Comparison::Less | Comparison::Greater => {}
            }
        }
        here = there;
    }
}

/// The parameter of the place of a walk towards `to` that lies `step` farther than the one at `t`, at most `to`.
///
/// # Preconditions
/// `step` ≥ 0.
///
/// # Cost
/// O(1).
pub(crate) fn walked_on(t: f64, step: f64, to: f64) -> f64 {
    match compare_exact(to, t, "a place of a walk against its end, whose order is the direction") {
        Ordering::Greater => smaller_exact(t + step, to, "a step against the end of the walk"),
        Ordering::Less | Ordering::Equal => larger_exact(t - step, to, "a step against the end of the walk"),
    }
}

/// The place between the places `lo` and `hi` of a walk where `value` is zero: the root of `value`, which gives a
/// quantity of a place and its rate of change per parameter, by [`Roots::find_in_from`] to `target`.
///
/// # Parameters
/// - `at`: the place of the walk at a parameter, from the parameters near its foot, which it moves to the foot.
/// - `foot`: the parameters near the feet of the places between `lo` and `hi`.
///
/// # Preconditions
/// `lo` lies before `hi` in the parameter, and `value` has strictly opposite signs at them; `target` ≥ 0.
///
/// # Errors
/// [`SolveError::NotConverged`] from the root search, also where a place between the two has no foot; the error of
/// `at` at the root.
///
/// # Cost
/// A place per step of the root search, one more where its last evaluation is not the root. No allocation.
fn root_between<F: Copy>(
    at: &impl Fn(f64, &mut F) -> Result<Walked<F>, SolveError>,
    (lo, hi): (Walked<F>, Walked<F>),
    foot: F,
    value: impl Fn(&Walked<F>) -> (f64, f64),
    target: f64,
) -> Result<Walked<F>, SolveError> {
    let mut inside = foot;
    let mut found = None;
    let f = |t: f64| match at(t, &mut inside) {
        Ok(w) => {
            found = Some(w);
            value(&w)
        }
        Err(_) => (f64::NAN, f64::NAN),
    };
    let t = Roots::find_in_from(f, (lo.t, value(&lo)), (hi.t, value(&hi)), target)?;
    // The solver can return either supplied sample without evaluating f. Reprojecting
    // at its parameter from another foot can change the sign of a miss within tolerance
    // and bracket a crossing between two copies of that same parameter.
    for end in [lo, hi] {
        if compare_exact(t, end.t, "identity of a root returned from the supplied bracket") == Ordering::Equal {
            return Ok(end);
        }
    }
    match found {
        Some(w) if compare_exact(w.t, t, "the last evaluation of the search against its root") == Ordering::Equal => {
            Ok(w)
        }
        _ => {
            let mut near = foot;
            at(t, &mut near)
        }
    }
}

/// A place of a walk ([`first_place`]), of the walk of [`LiftedCurve::first_reaching`] unless the walk says otherwise:
/// the parameter, the miss of the distance there, its rate of change along the curve (the part of the velocity along
/// the normal at the foot), the speed of the lifted curve, which bounds that rate, its point and the foot, (u, v) on
/// the surface the distance is measured from.
///
/// # Cost
/// 72 bytes for a foot on a surface, `Copy`.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Walked<F = Vec2> {
    pub t: f64,
    pub miss: f64,
    pub rate: f64,
    pub speed: f64,
    pub position: Vec3,
    pub foot: F,
}

impl Walked {
    /// The place as the caller gets it.
    fn place(self) -> LiftedPoint {
        LiftedPoint {
            t: self.t,
            position: self.position,
            foot: self.foot,
        }
    }
}

impl<F> Walked<F> {
    /// Of this place and `other`, the one whose miss is the smaller; this one where they miss alike.
    fn nearer(self, other: Walked<F>) -> Walked<F> {
        match compare_exact(other.miss.abs(), self.miss.abs(), "misses in the zone, the least wins") {
            Ordering::Less => other,
            Ordering::Equal | Ordering::Greater => self,
        }
    }
}

#[cfg(test)]
mod tests {
    use std::sync::Arc;

    use std::f64::consts::FRAC_PI_2;

    use pm_geometry::{Curve, CurveEval, Cylinder, Line, Line2, NurbsSurface, PCurve, Sphere, Torus};
    use pm_numerics::sqrt;

    use super::*;
    use crate::prelude::*;
    use crate::surface_test_support::{frame, plane};

    /// How near a point of the tests lies to where it is expected: far above the target of Newton, far below any
    /// length of the fixtures.
    const NEAR: f64 = 1e-7;

    /// The first place of a walk over a miss given as a function of the parameter with its rate, at the speed 1, and
    /// the number of places the walk asked for.
    fn walked(f: impl Fn(f64) -> (f64, f64), range: (f64, f64), tol: f64) -> (Option<f64>, usize) {
        let asked = std::cell::Cell::new(0);
        let at = |t: f64, _: &mut Vec2| {
            asked.set(asked.get() + 1);
            let (miss, rate) = f(t);
            assert!(rate.abs() <= 1.0, "a miss changes no faster than the point moves");
            Ok(Walked {
                t,
                miss,
                rate,
                speed: 1.0,
                position: Vec3::new(t, 0.0, 0.0),
                foot: Vec2::ZERO,
            })
        };
        let found = first_place(&at, range, Vec2::ZERO, tol).expect("a place at every parameter");
        (found.map(|place| place.t), asked.get())
    }

    /// The corner of a cylinder of radius 5 about the z axis with the plane across y, the plane across z and the x axis,
    /// followed from `start` with the plane across y moved by `by` and the cylinder by `out`, the sides in `order`.
    fn corner_on_cylinder(start: Vec3, (by, out): (f64, f64), order: [usize; 3]) -> Result<MeetingPoint, CornerLoss> {
        let round = Surface::Cylinder(Cylinder::new(frame(Vec3::ZERO, Vec3::Z), 5.0));
        let side = plane(Vec3::ZERO, Vec3::Y);
        let floor = plane(Vec3::ZERO, Vec3::Z);
        let sides = [(&round, out), (&side, by), (&floor, 0.0)].map(|(surface, distance)| AtDistance {
            surface,
            distance,
            near: surface.project(start, surface.domain(Box2::unbounded()).range).0,
        });
        MeetingPoint::followed_corner(order.map(|k| sides[k]), start)
    }

    #[test]
    fn a_corner_stays_the_one_it_was_where_its_surfaces_meet_twice() {
        for x in [5.0, -5.0] {
            let start = Vec3::new(x, 0.0, 0.0);
            // Up to a sliver of the way before the two points are one, against x = ±√(r² − by²) in closed form.
            for (by, out) in [(3.0, 0.0), (4.9, 0.0), (-4.9, 0.0), (4.0, 3.0), (4.0, -0.9)] {
                let radius = 5.0 + out;
                let expected = Vec3::new(x.signum() * sqrt(radius * radius - by * by), by, 0.0);
                for order in [[0, 1, 2], [2, 0, 1], [1, 0, 2]] {
                    let found = corner_on_cylinder(start, (by, out), order).expect("the two points lie apart");
                    assert!(
                        found.position.coincides(expected, NEAR),
                        "{:?}, {expected:?}",
                        found.position
                    );
                }
            }
            // The two points are one at 5, a third of the way to 15.
            let Err(CornerLoss::Ends { at }) = corner_on_cylinder(start, (15.0, 0.0), [0, 1, 2]) else {
                panic!("the line of the two planes has left the cylinder");
            };
            assert!((at - 1.0 / 3.0).abs() < 2.0 / f64::from(FOLLOWED_PARTS), "{at}");
        }
    }

    #[test]
    fn a_corner_of_three_planes_moves_by_their_distances() {
        // Two planes across each other and one that leans by 3 to 4: 0.6 · x + 0.8 · z = 5 with x = 1 and y = 2.
        let surfaces = [Vec3::X, Vec3::Y, Vec3::new(0.6, 0.0, 0.8)].map(|normal| plane(Vec3::ZERO, normal));
        let sides = [0, 1, 2].map(|k| AtDistance {
            surface: &surfaces[k],
            distance: [1.0, 2.0, 5.0][k],
            near: Vec2::ZERO,
        });
        let found = MeetingPoint::followed_corner(sides, Vec3::ZERO).expect("three planes across each other");
        assert!(
            found.position.coincides(Vec3::new(1.0, 2.0, 5.5), NEAR),
            "{:?}",
            found.position
        );
    }

    #[test]
    fn a_corner_whose_normals_lie_in_one_plane_tells_no_way() {
        // The plane across y through the top of the cylinder touches it there.
        let top = Vec3::new(0.0, 5.0, 0.0);
        let found = corner_on_cylinder(top, (0.1, 0.0), [0, 1, 2]);
        assert_eq!(found.map(|found| found.position), Err(CornerLoss::Undetermined));
    }

    #[test]
    fn a_turn_at_a_known_station_keeps_the_projection_of_that_station() {
        // The change of sign lies within the stopping distance of one bracket end.
        // Each end carries the foot from which its miss and rate were measured.
        let station = |t, rate, foot| Walked {
            t,
            rate,
            foot,
            miss: -f64::EPSILON,
            speed: 1.0,
            position: Vec3::X * t,
        };
        for near_left in [true, false] {
            let lo = station(0.0, if near_left { -f64::EPSILON } else { -1.0 }, Vec2::X);
            let hi = station(1.0, if near_left { 1.0 } else { f64::EPSILON }, Vec2::Y);
            let turn = root_between(
                &|_, _| panic!("both endpoints already have a projection"),
                (lo, hi),
                Vec2::ZERO,
                |w| (w.rate, 1.0),
                CORRECTOR_TARGET,
            )
            .expect("the nearer bracket end");
            let expected = if near_left { lo } else { hi };
            assert_eq!(turn.t, expected.t);
            assert_eq!(turn.foot, expected.foot);
            assert_eq!(turn.miss, expected.miss);
        }
    }

    #[test]
    fn a_walk_reaches_a_touch_in_a_number_of_steps_that_grows_with_the_logarithm_of_the_way() {
        // A miss c · (t − d)²: the curve touches the distance at d. The place found lies in the zone of the touch,
        // from both sides, and the walk asks for some tens of places whatever the curvature: steps of the miss alone
        // would be 1 / √(c · tol) of them to the zone, 587 000 for the flattest one here, and as many across it.
        let tol = 1e-8;
        for (c, d) in [(2.9e-4, 180.0), (2.9e-2, 15.0), (2.9e-6, 1800.0)] {
            let touch = |t: f64| (c * (t - d) * (t - d), 2.0 * c * (t - d));
            for range in [(0.0, 2.0 * d), (2.0 * d, 0.0)] {
                let (found, asked) = walked(touch, range, tol);
                let t = found.expect("the curve touches the distance");
                assert!(
                    (t - d).abs() <= pm_numerics::second_order_reach(2.0 * c, tol),
                    "{c}: {t} against {d}"
                );
                assert!(asked < 100, "{c}: {asked} places");
            }
        }
        // A touch that stays half the tolerance off is the place nearest the distance: the turn of the curve.
        let (c, d) = (2.9e-4, 180.0);
        let (found, asked) = walked(
            |t| (c * (t - d) * (t - d) + tol / 2.0, 2.0 * c * (t - d)),
            (0.0, 360.0),
            tol,
        );
        let t = found.expect("the curve comes within the tolerance");
        assert!(
            (t - d).abs() <= pm_numerics::second_order_reach(2.0 * c, tol / 2.0),
            "{t}"
        );
        assert!(asked < 100, "{asked} places");
        // From within the tolerance of that turn the steps are as long as the tolerance, and no turn is sought in one:
        // the walk asks for the places of its steps alone until it has left the zone.
        let (found, asked) = walked(
            |t| (c * (t - d) * (t - d) + tol / 2.0, 2.0 * c * (t - d)),
            (d - tol, d + 1.0),
            tol,
        );
        assert!(
            (found.expect("the curve is within the tolerance") - d).abs() <= tol,
            "{found:?}"
        );
        assert!(asked < 40, "{asked} places");
        // One that stays a hundred tolerances off is none, and costs no more.
        let (found, asked) = walked(
            |t| (c * (t - d) * (t - d) + 100.0 * tol, 2.0 * c * (t - d)),
            (0.0, 360.0),
            tol,
        );
        assert_eq!(found, None);
        assert!(asked < 100, "{asked} places");
    }

    #[test]
    fn a_walk_reaches_a_distance_it_nears_at_a_grazing_angle_in_few_steps() {
        // A miss 3 − t / 100: the curve nears the distance at the angle 0.01 and crosses it at t = 300. Steps of the
        // miss alone take a hundredth of the way each, about 2000 of them to the tolerance.
        let (found, asked) = walked(|t| (3.0 - t / 100.0, -0.01), (0.0, 1000.0), 1e-8);
        assert!((found.expect("the curve crosses") - 300.0).abs() < NEAR);
        assert!(asked < 40, "{asked} places");
        // Walked down from beyond the crossing, and with a miss below zero that rises: the same place.
        let (back, _) = walked(|t| (3.0 - t / 100.0, -0.01), (1000.0, 0.0), 1e-8);
        assert!((back.expect("the curve crosses") - 300.0).abs() < NEAR);
        let (below, _) = walked(|t| (t / 100.0 - 3.0, 0.01), (0.0, 1000.0), 1e-8);
        assert!((below.expect("the curve crosses") - 300.0).abs() < NEAR);
        // A walk that ends before the crossing finds none.
        assert_eq!(walked(|t| (3.0 - t / 100.0, -0.01), (0.0, 299.0), 1e-8).0, None);
    }

    #[test]
    fn a_walk_reaches_the_first_of_two_crossings_of_a_dip() {
        // A miss (t − 5)² / 20 − 10⁻³: below zero between 5 ∓ √0.02. The first crossing on the way is the place, from
        // either end.
        let dip = |t: f64| ((t - 5.0) * (t - 5.0) / 20.0 - 1e-3, (t - 5.0) / 10.0);
        let half = sqrt(0.02);
        let (up, asked) = walked(dip, (0.0, 10.0), 1e-8);
        assert!((up.expect("the curve crosses") - (5.0 - half)).abs() < NEAR);
        assert!(asked < 60, "{asked} places");
        let (down, _) = walked(dip, (10.0, 0.0), 1e-8);
        assert!((down.expect("the curve crosses") - (5.0 + half)).abs() < NEAR);
    }

    #[test]
    fn a_walk_whose_step_passes_a_turn_takes_the_place_of_the_turn_and_the_crossing_before_it() {
        // A flat bowl 0.1 + (t − 20)² / 10⁴ with a narrow well of depth 0.15 and half width 0.2 at its bottom: the
        // steps by the rate grow along the bowl and the last one passes the well, from nearing the distance to
        // leaving it. The turn between its ends is the bottom of the well, below zero, and the place is the crossing
        // on the way down into it.
        let (b, depth, width, bottom) = (1e-4, 0.15, 0.2, 20.0);
        let well = |t: f64| {
            let x = (t - bottom) / width;
            let hollow = 1.0 / (1.0 + x * x);
            (
                0.1 + b * (t - bottom) * (t - bottom) - depth * hollow,
                2.0 * b * (t - bottom) + depth * 2.0 * x * hollow * hollow / width,
            )
        };
        // 0.1 + b · x² · width² = depth / (1 + x²), for the x below zero: without the bowl x = −√0.5.
        let (found, asked) = walked(well, (0.0, 40.0), 1e-8);
        let t = found.expect("the curve crosses into the well");
        assert!(t < bottom && (t - (bottom - width * sqrt(0.5))).abs() < 1e-3, "{t}");
        assert!(well(t).0.abs() < 1e-8, "{}", well(t).0);
        // Eight steps and two root searches, for the turn and for the crossing.
        assert!(asked < 100, "{asked} places");
        // The same from the other end, and a well that stays above the distance is passed.
        let (back, _) = walked(well, (40.0, 0.0), 1e-8);
        let t = back.expect("the curve crosses into the well");
        assert!(t > bottom && (t - (bottom + width * sqrt(0.5))).abs() < 1e-3, "{t}");
        let shallow = |t: f64| (well(t).0 + 0.1, well(t).1);
        assert_eq!(walked(shallow, (0.0, 40.0), 1e-8).0, None);
    }

    #[test]
    fn the_miss_of_a_lifted_curve_is_its_distance_from_the_surface_less_the_one_asked_and_zero_where_it_reaches_it() {
        // The x axis on the floor lifted by 1, against the wall x = 4 at the distance −2: the miss rises from −2 at
        // x = 0 to 0 at x = 2, where `reaching` finds the place, and is 1 at x = 3.
        let floor = plane(Vec3::ZERO, Vec3::Z);
        let wall = plane(Vec3::new(4.0, 0.0, 0.0), Vec3::X);
        let lifted = LiftedCurve {
            carrier: Carrier {
                surface: &floor,
                pcurve: PCurve::Line2(Line2::new(Vec2::ZERO, Vec2::new(1.0, 0.0))),
            },
            lift: 1.0,
        };
        let side = at(&wall, -2.0, Vec2::ZERO);
        let miss = |t: f64| lifted.miss(side, t).expect("a foot everywhere");
        assert!((miss(0.0) + 2.0).abs() < NEAR, "{}", miss(0.0));
        let place = lifted.reaching(side, 0.0).expect("it reaches the distance");
        assert!(miss(place.t).abs() < NEAR);
        assert!((miss(3.0) - 1.0).abs() < NEAR, "{}", miss(3.0));
    }

    fn at<'s>(surface: &'s Surface, distance: f64, near: Vec2) -> AtDistance<'s> {
        AtDistance {
            surface,
            distance,
            near,
        }
    }

    /// The signed distance of `p` from `surface` along the normal at its foot near `near`.
    fn signed_distance(surface: &Surface, p: Vec3, near: Vec2) -> f64 {
        let side = at(surface, 0.0, near);
        side.miss(side.region(), p, near).expect("a foot").0
    }

    /// The graph z = f(x, y) over a square of half the width 4, at (u, v) = (x, y).
    fn graph(f: impl Fn(f64, f64) -> f64) -> Surface {
        let breaks = vec![-4.0, 0.5, 4.0];
        let (s, off) = NurbsSurface::fit(breaks.clone(), breaks, [false; 2], |x, y| Ok(Vec3::new(x, y, f(x, y))))
            .expect("a smooth graph");
        assert!(off < 1e-9, "{off}");
        Surface::Nurbs(Arc::new(s))
    }

    #[test]
    fn three_planes_moved_meet_in_the_point_of_their_distances() {
        // Three planes through the origin, none at right angles to another: the point at the distances d from them
        // solves n_i · x = d_i.
        let normals = [
            Vec3::new(0.0, 0.0, 1.0),
            Vec3::new(1.0, 0.0, 1.0),
            Vec3::new(0.3, 1.0, -0.2),
        ];
        let planes = normals.map(|n| plane(Vec3::ZERO, n));
        let distances = [1.5, -0.7, 2.0];
        let sides = [0, 1, 2].map(|k| at(&planes[k], distances[k], Vec2::ZERO));
        let found = MeetingPoint::at_distances(sides, Vec3::ZERO).expect("three planes across each other");
        for k in 0..3 {
            let normal = planes[k].normal(0.0, 0.0);
            assert!((found.position.dot(normal) - distances[k]).abs() < NEAR, "plane {k}");
            let foot = planes[k].eval(found.feet[k].x, found.feet[k].y);
            assert!(
                (found.position - foot - normal * distances[k]).length() < NEAR,
                "foot {k}"
            );
        }
    }

    #[test]
    fn the_point_of_three_surfaces_is_the_point_at_three_distances_of_zero() {
        // A sphere of radius 5 about the origin, the plane z = 3 and the plane y = 0: they meet at (±4, 0, 3), and the
        // start decides which.
        let sphere = Surface::Sphere(Sphere::new(frame(Vec3::ZERO, Vec3::Z), 5.0));
        let lid = plane(Vec3::new(0.0, 0.0, 3.0), Vec3::Z);
        let wall = plane(Vec3::ZERO, Vec3::Y);
        for sign in [1.0, -1.0] {
            let start = Vec3::new(3.0 * sign, 0.5, 2.0);
            let sides = [
                at(&sphere, 0.0, Vec2::new(0.1, 0.5)),
                at(&lid, 0.0, Vec2::ZERO),
                at(&wall, 0.0, Vec2::ZERO),
            ];
            let found = MeetingPoint::at_distances(sides, start).expect("three surfaces across each other");
            assert!(
                found.position.coincides(Vec3::new(4.0 * sign, 0.0, 3.0), NEAR),
                "{found:?}"
            );
            assert!(
                sphere
                    .eval(found.feet[0].x, found.feet[0].y)
                    .coincides(found.position, NEAR)
            );
        }
    }

    #[test]
    fn a_corner_of_curved_faces_moves_to_the_distances_from_each() {
        // A cylinder of radius 3 about z, a sphere beside it and a graph without a closed form, whose normals near
        // (3, 1, 3) point three ways, each moved by its own distance: the point found lies at those distances from
        // all three, measured from the surfaces themselves.
        let cylinder = Surface::Cylinder(Cylinder::new(frame(Vec3::ZERO, Vec3::Z), 3.0));
        let sphere = Surface::Sphere(Sphere::new(frame(Vec3::new(0.0, 4.0, 3.0), Vec3::Z), 4.2));
        let wave = graph(|x, y| 0.01 * x * x - 0.005 * x * y + 3.0);
        let surfaces = [&cylinder, &sphere, &wave];
        let nears = [Vec2::new(0.3, 3.0), Vec2::new(-0.8, 0.0), Vec2::new(3.0, 1.0)];
        let distances = [0.4, -0.3, 0.25];
        let sides = [0, 1, 2].map(|k| at(surfaces[k], distances[k], nears[k]));
        let found = MeetingPoint::at_distances(sides, Vec3::new(3.0, 1.0, 3.0)).expect("a corner of three faces");
        for k in 0..3 {
            let off = signed_distance(surfaces[k], found.position, found.feet[k]);
            assert!((off - distances[k]).abs() < NEAR, "surface {k}: {off}");
        }
    }

    #[test]
    fn surfaces_whose_normals_lie_in_one_plane_meet_in_no_point() {
        // Two parallel planes and a third: the distances leave no point. Three planes that share a line: a line.
        let (low, high) = (plane(Vec3::ZERO, Vec3::Z), plane(Vec3::new(0.0, 0.0, 2.0), Vec3::Z));
        let wall = plane(Vec3::ZERO, Vec3::X);
        let sides = [
            at(&low, 0.0, Vec2::ZERO),
            at(&high, 0.0, Vec2::ZERO),
            at(&wall, 0.0, Vec2::ZERO),
        ];
        assert_eq!(MeetingPoint::at_distances(sides, Vec3::ZERO), Err(SolveError::Singular));
        let fan = [Vec3::X, Vec3::Y, Vec3::new(1.0, 1.0, 0.0)].map(|n| plane(Vec3::ZERO, n));
        let sides = [0, 1, 2].map(|k| at(&fan[k], 1.0, Vec2::ZERO));
        assert_eq!(MeetingPoint::at_distances(sides, Vec3::ZERO), Err(SolveError::Singular));
    }

    /// A torus about z with the radii 10 and 3, the plane that touches it at its inner equator at (7, 0, 0) with the
    /// normal of the torus there, and (u, v) of that point on the torus and its normal.
    fn torus_and_touching_plane() -> (Surface, Surface, Vec2, Vec3) {
        let torus = Surface::Torus(Torus::new(frame(Vec3::ZERO, Vec3::Z), 10.0, 3.0));
        let side = at(&torus, 0.0, Vec2::new(0.0, std::f64::consts::PI));
        let (_, inner, normal) = side
            .miss(side.region(), Vec3::new(7.0, 0.0, 0.0), side.near)
            .expect("a foot");
        let touching = plane(Vec3::new(7.0, 0.0, 0.0), normal);
        (torus, touching, inner, normal)
    }

    #[test]
    fn a_point_of_the_curve_of_two_surfaces_is_followed_on_its_way_to_their_distances() {
        // Two cylinders of radius 3 about the x and the y axis: their mitre in the plane x = y is half an ellipse,
        // whose size goes with the radius. A point of it stays in that plane, at the radius the distance leaves, on
        // its side of the z axis, for a small part of the radius left and outwards as well. It drifts towards z = 0,
        // where the ellipse bends most in space and the mitre ends, and stays above it while a sixth of the radius
        // is left.
        let about = |axis: Vec3| Surface::Cylinder(Cylinder::new(frame(Vec3::ZERO, axis), 3.0));
        let (first, second) = (about(Vec3::X), about(Vec3::Y));
        let at = |surface: &Surface, p: Vec3| surface.project(p, surface.domain(Box2::unbounded()).range).0;
        for (across, up) in [(1.0, sqrt(8.0)), (sqrt(4.5), sqrt(4.5)), (sqrt(8.0), 1.0)] {
            let start = Vec3::new(across, across, up);
            for distance in [-2.99, -2.5, -1.0, 0.0, 4.0] {
                let sides = [&first, &second].map(|surface| AtDistance {
                    surface,
                    distance,
                    near: at(surface, start),
                });
                let (found, feet) = MeetingPoint::followed(sides, start).expect("the mitre keeps its shape");
                assert!((found.x - found.y).abs() < NEAR, "{found:?}");
                assert!((sqrt(found.x * found.x + found.z * found.z) - 3.0 - distance).abs() < NEAR);
                assert!(found.x > 0.0, "{found:?}");
                assert!(found.z > 0.0 || distance < -2.5, "{found:?}");
                for (surface, foot) in [&first, &second].into_iter().zip(feet) {
                    let lifted = surface.eval(foot.x, foot.y) + surface.normal(foot.x, foot.y) * distance;
                    assert!(lifted.coincides(found, NEAR));
                }
            }
        }
    }

    #[test]
    fn a_point_is_not_followed_past_a_centre_nor_from_a_touch() {
        // Past the axes the cylinders have no mitre on this side any more. At its top the two are tangent.
        let about = |axis: Vec3| Surface::Cylinder(Cylinder::new(frame(Vec3::ZERO, axis), 3.0));
        let (first, second) = (about(Vec3::X), about(Vec3::Y));
        let from = |start: Vec3, distance: f64| {
            let sides = [&first, &second].map(|surface| AtDistance {
                surface,
                distance,
                near: surface.project(start, surface.domain(Box2::unbounded()).range).0,
            });
            MeetingPoint::followed(sides, start)
        };
        assert!(from(Vec3::new(sqrt(4.5), sqrt(4.5), sqrt(4.5)), -3.5).is_err());
        assert_eq!(from(Vec3::new(0.0, 0.0, 3.0), -1.0), Err(SolveError::Singular));
    }

    #[test]
    fn the_direction_of_a_branch_tells_the_point_beside_a_touch() {
        // The torus and the plane both moved by 0.5 along their common normal touch at the image of (7, 0, 0): the
        // tube then has the radius 3 ± 0.5 and the plane lies at x = 7 ∓ 0.5, by the side the normal of the torus
        // points to. They cross in two branches that leave the touch along (0, 1, ±√(tube / x)). The plane y = c cuts
        // each of them once near the touch, at z = ±√(tube² − (√(x² + c²) − 10)²).
        let (torus, touching, inner, normal) = torus_and_touching_plane();
        let d = 0.5;
        let touch = Vec3::new(7.0, 0.0, 0.0) + normal * d;
        let x = touch.x;
        let tube = 10.0 - x;
        let slope = sqrt(tube / x);
        for c in [0.4, -0.4] {
            let cut = plane(Vec3::new(0.0, c, 0.0), Vec3::Y);
            let off_axis = sqrt(x * x + c * c) - 10.0;
            let height = sqrt(tube * tube - off_axis * off_axis);
            for sign in [1.0, -1.0] {
                let along = Vec3::new(0.0, 1.0, sign * slope);
                let sides = [at(&torus, d, inner), at(&touching, d, Vec2::ZERO)];
                let found = MeetingPoint::leaving_touch(sides, at(&cut, 0.0, Vec2::ZERO), touch, along, 1e-5)
                    .expect("the branch crosses the plane");
                // The branch along (0, 1, slope) rises with y: beyond the touch it is above, before it below.
                let expected = Vec3::new(x, c, sign * c.signum() * height);
                assert!(found.position.coincides(expected, NEAR), "c {c} sign {sign}: {found:?}");
                // The special case against the general one: the point at the three distances from a start next to it.
                let sides = [
                    at(&torus, d, inner),
                    at(&touching, d, Vec2::ZERO),
                    at(&cut, 0.0, Vec2::ZERO),
                ];
                let general = MeetingPoint::at_distances(sides, expected + Vec3::new(0.01, 0.0, 0.01))
                    .expect("three surfaces across each other beside the touch");
                assert!(
                    found.position.coincides(general.position, NEAR),
                    "{found:?} {general:?}"
                );
            }
        }
    }

    #[test]
    fn a_touch_at_the_third_distance_is_the_point() {
        // The plane y = 0 runs through the touch: the branches reach it there, where Newton has no step.
        let (torus, touching, inner, _) = torus_and_touching_plane();
        let touch = Vec3::new(7.0, 0.0, 0.0);
        let cut = plane(Vec3::ZERO, Vec3::Y);
        let sides = [at(&torus, 0.0, inner), at(&touching, 0.0, Vec2::ZERO)];
        let along = Vec3::new(0.0, 1.0, sqrt(3.0 / 7.0));
        let found = MeetingPoint::leaving_touch(sides, at(&cut, 0.0, Vec2::ZERO), touch, along, 1e-5)
            .expect("the touch lies in the plane");
        assert_eq!(found.position, touch);
        assert!(torus.eval(found.feet[0].x, found.feet[0].y).coincides(touch, NEAR));
        assert!(touching.eval(found.feet[1].x, found.feet[1].y).coincides(touch, NEAR));
        assert!(cut.eval(found.feet[2].x, found.feet[2].y).coincides(touch, NEAR));
        // A plane that passes the touch within the tolerance counts as through it.
        let beside = plane(Vec3::new(0.0, 4e-6, 0.0), Vec3::Y);
        let found = MeetingPoint::leaving_touch(sides, at(&beside, 0.0, Vec2::ZERO), touch, along, 1e-5)
            .expect("the touch lies at the plane within the tolerance");
        assert_eq!(found.position, touch);
    }

    #[test]
    fn a_branch_that_runs_along_the_third_surface_reaches_no_distance() {
        // The plane y = 0.4 and a direction across its normal: the line stays at one distance from it. A direction
        // without a length is none.
        let (torus, touching, inner, _) = torus_and_touching_plane();
        let touch = Vec3::new(7.0, 0.0, 0.0);
        let cut = plane(Vec3::new(0.0, 0.4, 0.0), Vec3::Y);
        for along in [Vec3::Z, Vec3::ZERO] {
            let sides = [at(&torus, 0.0, inner), at(&touching, 0.0, Vec2::ZERO)];
            assert_eq!(
                MeetingPoint::leaving_touch(sides, at(&cut, 0.0, Vec2::ZERO), touch, along, 1e-5),
                Err(SolveError::Singular)
            );
        }
    }

    #[test]
    fn a_plane_across_an_edge_holds_the_point_of_two_faces_in_it() {
        // The edge of a cylinder of radius 5 and its lid z = 0, both moved by 1 outwards, in the plane y = 0 across
        // it: the point (6, 0, 1), where the two offsets meet in that plane.
        let cylinder = Surface::Cylinder(Cylinder::new(frame(Vec3::ZERO, Vec3::Z), 5.0));
        let lid = plane(Vec3::ZERO, Vec3::Z);
        let across = plane(Vec3::ZERO, Vec3::Y);
        let sides = [
            at(&cylinder, 1.0, Vec2::new(0.0, 0.0)),
            at(&lid, 1.0, Vec2::ZERO),
            at(&across, 0.0, Vec2::ZERO),
        ];
        let found = MeetingPoint::at_distances(sides, Vec3::new(5.0, 0.0, 0.0)).expect("a mitre");
        assert!(found.position.coincides(Vec3::new(6.0, 0.0, 1.0), NEAR), "{found:?}");
    }

    #[test]
    fn a_lifted_curve_is_the_curve_on_the_surface_moved_along_its_normal() {
        // A slanted line on a sphere's parameter plane: the lifted point lies the lift from the point of the sphere,
        // along its normal, and its velocity is the difference quotient of its points.
        let sphere = Surface::Sphere(Sphere::new(frame(Vec3::ZERO, Vec3::Z), 4.0));
        let slanted = PCurve::Line2(Line2::new(Vec2::new(0.2, 0.1), Vec2::new(0.6, 0.8)));
        for lift in [0.0, 1.5, -2.0] {
            let lifted = LiftedCurve {
                carrier: Carrier {
                    surface: &sphere,
                    pcurve: slanted.clone(),
                },
                lift,
            };
            let t = 0.3;
            let (point, velocity) = lifted.point(t).expect("off the poles");
            let uv = slanted.eval(t);
            let expected = sphere.eval(uv.x, uv.y) + sphere.normal(uv.x, uv.y) * lift;
            assert!(point.coincides(expected, 1e-12));
            let step = 1e-6;
            let (ahead, _) = lifted.point(t + step).expect("off the poles");
            let (behind, _) = lifted.point(t - step).expect("off the poles");
            assert!(
                (velocity - (ahead - behind) * (0.5 / step)).length() < 1e-7,
                "lift {lift}"
            );
        }
    }

    #[test]
    fn a_lifted_circle_reaches_the_distance_from_a_plane_where_its_offset_does() {
        // The circle at the height 0 around a cylinder of radius 5 about z, lifted by 2 to the radius 7, and the plane
        // x = 3 with its normal along x: the lifted circle lies 0.5 beyond the plane at x = 3.5, at the angle
        // acos(3.5 / 7) = 60°, on the side of the start.
        let cylinder = Surface::Cylinder(Cylinder::new(frame(Vec3::ZERO, Vec3::Z), 5.0));
        let around = PCurve::Line2(Line2::new(Vec2::ZERO, Vec2::new(1.0, 0.0)));
        let lifted = LiftedCurve {
            carrier: Carrier {
                surface: &cylinder,
                pcurve: around,
            },
            lift: 2.0,
        };
        let wall = plane(Vec3::new(3.0, 0.0, 0.0), Vec3::X);
        let side = at(&wall, 0.5, Vec2::ZERO);
        for sign in [1.0, -1.0] {
            let found = lifted.reaching(side, 0.8 * sign).expect("the circle crosses the plane");
            let expected = Vec3::new(3.5, sign * 7.0 * sqrt(0.75), 0.0);
            assert!(found.position.coincides(expected, NEAR), "{found:?}");
            assert!((found.t - sign * std::f64::consts::FRAC_PI_3).abs() < NEAR);
            assert!((signed_distance(&wall, found.position, found.foot) - 0.5).abs() < NEAR);
        }
    }

    #[test]
    fn a_lifted_circle_reaches_the_distance_first_where_it_comes_to_it_on_its_way() {
        // The circle of radius 16.4 about z at the height 0, and a ball about (13.8, 0, −5.1) that it leaves at the
        // angle −φ₀ (the corner of a column's cap whose ball shrinks). Shrunk by 15.2, the ball meets the circle at
        // ±φ₁ < φ₀: the corner moves from −φ₀ to −φ₁, the first place on its way, which Newton from −φ₀ steps over to
        // +φ₁.
        let (r, centre, radius, shrink) = (16.4, Vec3::new(13.8, 0.0, -5.1), 27.06, 15.21);
        let cylinder = Surface::Cylinder(Cylinder::new(frame(Vec3::ZERO, Vec3::Z), r));
        let ball = Surface::Sphere(Sphere::new(frame(centre, Vec3::Z), radius));
        let around = PCurve::Line2(Line2::new(Vec2::ZERO, Vec2::new(1.0, 0.0)));
        let lifted = LiftedCurve {
            carrier: Carrier {
                surface: &cylinder,
                pcurve: around,
            },
            lift: 0.0,
        };
        // The angle at which the circle meets the ball of radius `radius`: |p − centre|² = radius².
        let meets = |radius: f64| {
            let d = centre.x;
            pm_numerics::acos((centre.z * centre.z + r * r + d * d - radius * radius) / (2.0 * r * d))
        };
        let (from, to) = (meets(radius), meets(radius - shrink));
        let start = lifted.point(-from).expect("a point").0;
        let near = crate::GeometricAlgorithmsSurface::project(&ball, start, Box2::unbounded()).0;
        let found = lifted
            .reaching(at(&ball, -shrink, near), -from)
            .expect("the circle meets the ball shrunk");
        assert!((found.t + to).abs() < NEAR, "{found:?} against {}", -to);
        assert!(
            (found.position.dist(centre) - (radius - shrink)).abs() < NEAR,
            "{found:?}"
        );
    }

    #[test]
    fn the_point_beside_the_feet_is_the_common_point_nearest_the_points_the_sides_name() {
        // A cylinder of radius 2 about the line along x through (0, 0, c), the wall x = 0 and the plane y = 0 across
        // both: they meet at the top (0, 0, c + 2) and at the bottom (0, 0, c − 2). Beside the foot of the cylinder
        // at its bottom the point is the bottom one for every c, also where the origin, which the two planes name,
        // lies nearer the top; the general case from a start at the origin gives the nearer one of the two, the
        // bottom only while the origin lies below the axis.
        let wall = plane(Vec3::ZERO, Vec3::X);
        let across = plane(Vec3::ZERO, Vec3::Y);
        for c in [3.0, 1.5, 0.5, -0.5, -1.5, -3.0] {
            let round = Surface::Cylinder(Cylinder::new(frame(Vec3::new(0.0, 0.0, c), Vec3::X), 2.0));
            let everywhere = round.domain(Box2::unbounded()).range;
            let bottom = Vec3::new(0.0, 0.0, c - 2.0);
            let foot = round
                .foot(bottom, Vec2::ZERO, everywhere, PROJECTION_TARGET)
                .expect("a foot");
            let sides = [
                at(&round, 0.0, foot),
                at(&wall, 0.0, Vec2::ZERO),
                at(&across, 0.0, Vec2::ZERO),
            ];
            let found = MeetingPoint::beside_feet(sides).expect("three surfaces across each other");
            assert!(found.position.coincides(bottom, 1e-9), "{c}: {:?}", found.position);
            let general = MeetingPoint::at_distances(sides, Vec3::ZERO).expect("three surfaces across each other");
            let nearer = if c > 0.0 { bottom } else { Vec3::new(0.0, 0.0, c + 2.0) };
            assert!(general.position.coincides(nearer, 1e-9), "{c}: {:?}", general.position);
        }
        // Lifted by a distance, the planes named apart from the origin: the common point of the tangent planes at the
        // feet is the point itself for three planes, the same as the general case finds.
        let floor = plane(Vec3::new(0.0, 0.0, 1.0), Vec3::Z);
        let sides = [
            at(&floor, 2.0, Vec2::new(7.0, -3.0)),
            at(&wall, 1.0, Vec2::new(5.0, 5.0)),
            at(&across, -4.0, Vec2::ZERO),
        ];
        let found = MeetingPoint::beside_feet(sides).expect("three planes across each other");
        assert!(found.position.coincides(Vec3::new(1.0, -4.0, 3.0), 1e-9));
        assert_eq!(
            found,
            MeetingPoint::at_distances(sides, found.position).expect("three planes")
        );
        // Normals in one plane: no common point; and one outside the model space is none.
        let other_wall = plane(Vec3::new(1.0, 0.0, 0.0), Vec3::X);
        let parallel = [
            at(&wall, 0.0, Vec2::ZERO),
            at(&other_wall, 0.0, Vec2::ZERO),
            at(&across, 0.0, Vec2::ZERO),
        ];
        assert_eq!(MeetingPoint::beside_feet(parallel), Err(SolveError::Singular));
        let (s, c) = pm_numerics::sin_cos(1e-9);
        let grazing = plane(Vec3::new(1.0, 0.0, 0.0), Vec3::new(c, 0.0, s));
        let far = [
            at(&wall, 0.0, Vec2::ZERO),
            at(&grazing, 0.0, Vec2::ZERO),
            at(&across, 0.0, Vec2::ZERO),
        ];
        assert_eq!(MeetingPoint::beside_feet(far), Err(SolveError::Singular));
    }

    #[test]
    fn a_lifted_curve_that_runs_along_the_surface_reaches_no_distance() {
        // A line on the plane z = 0, lifted to z = 1, against the plane z = 5: it never comes nearer.
        let floor = plane(Vec3::ZERO, Vec3::Z);
        let ceiling = plane(Vec3::new(0.0, 0.0, 5.0), Vec3::Z);
        let lifted = LiftedCurve {
            carrier: Carrier {
                surface: &floor,
                pcurve: PCurve::Line2(Line2::new(Vec2::ZERO, Vec2::new(1.0, 0.0))),
            },
            lift: 1.0,
        };
        let side = at(&ceiling, 0.0, Vec2::ZERO);
        assert_eq!(lifted.reaching(side, 0.0), Err(SolveError::Singular));
    }

    #[test]
    fn both_searches_on_a_lifted_line_end_with_the_data_of_its_surface() {
        // The middle line of the round runs along x over [0, 10]. Its extension as a line reaches both walls
        // outside that interval, but neither search on the round can evaluate it there.
        let round = Surface::Blend(Arc::new(pm_geometry::test_support::blend_fixtures::box_round()));
        let lifted = LiftedCurve {
            carrier: Carrier {
                surface: &round,
                pcurve: PCurve::Line2(Line2::new(Vec2::ZERO, Vec2::X)),
            },
            lift: 1.0,
        };
        let origin = lifted.point(0.0).expect("a regular round").0;
        let start = 5.0;
        for x in [0.0, start, 10.0, -1.0, 11.0] {
            let point = origin + Vec3::X * x;
            let wall = plane(point, Vec3::X);
            let side = at(&wall, 0.0, Vec2::ZERO);
            let reached = lifted.reaching(side, start);
            let foot = lifted.foot_of(point, start);
            if (0.0..=10.0).contains(&x) {
                assert!(reached.unwrap().position.coincides(point, NEAR));
                assert!(foot.unwrap().1.coincides(point, NEAR));
                assert!(lifted.reaching(side, x).is_ok());
                assert!(lifted.foot_of(point, x).is_ok());
            } else {
                assert_eq!(reached, Err(SolveError::NotConverged));
                assert_eq!(foot, Err(SolveError::NotConverged));
                assert_eq!(lifted.reaching(side, x), Err(SolveError::Unheld));
                assert_eq!(lifted.foot_of(point, x), Err(SolveError::Unheld));
            }
        }
    }

    #[test]
    fn the_foot_on_a_lifted_curve_is_the_foot_on_the_curve_it_is() {
        // The line y = 2 on the floor lifted by 1 is the line y = 2, z = 1 with the parameter x: the general case is
        // the projection onto that line. A point on it is its own foot, a point beside it has the foot below it, from
        // a start near and far; the start itself is found where the point lies there.
        let floor = plane(Vec3::ZERO, Vec3::Z);
        let lifted = LiftedCurve {
            carrier: Carrier {
                surface: &floor,
                pcurve: PCurve::Line2(Line2::new(Vec2::new(0.0, 2.0), Vec2::new(1.0, 0.0))),
            },
            lift: 1.0,
        };
        let line = Curve::Line(Line::new(Vec3::new(0.0, 2.0, 1.0), Vec3::X));
        for point in [
            Vec3::new(7.0, 2.0, 1.0),
            Vec3::new(-3.0, 5.0, 4.0),
            Vec3::new(0.5, 2.0, 1.0),
        ] {
            let (general, _) = line.project(point, -100.0, 100.0);
            for start in [0.5, -40.0] {
                let (t, foot) = lifted.foot_of(point, start).expect("a line has a foot of every point");
                assert!((t - general).abs() < 1e-9, "{point:?} from {start}: {t}");
                assert!(foot.coincides(line.eval(general), 1e-9));
            }
        }
        // On a circle the foot is sought from the start and lies on the same turn: the circle of radius 7 at the
        // height 3 (a cylinder of radius 5 lifted by 2), a point at the angle 2 seen from the axis, started a quarter
        // turn away.
        let round = Surface::Cylinder(Cylinder::new(frame(Vec3::ZERO, Vec3::X), 5.0));
        let around = LiftedCurve {
            carrier: Carrier {
                surface: &round,
                pcurve: PCurve::Line2(Line2::new(Vec2::new(0.0, 3.0), Vec2::new(1.0, 0.0))),
            },
            lift: 2.0,
        };
        let (on_it, _) = around.point(2.0).expect("a cylinder has a normal everywhere");
        let (t, foot) = around
            .foot_of(on_it, 2.0 - FRAC_PI_2)
            .expect("the circle turns towards the point");
        assert!((t - 2.0).abs() < 1e-9, "{t}");
        assert!(foot.coincides(on_it, 1e-9));
    }

    #[test]
    fn a_lifted_curve_that_reaches_the_distance_only_outside_the_model_space_runs_along_the_surface() {
        // The same line against a plane through (0, 0, 5) tilted about y: the line reaches it at x = 4 / tan(tilt).
        // Tilted so that this lies within the model space, the place is found, the same as the general case gives
        // it; tilted by the rounding of a turn, the place lies about 10¹⁶ mm away, and the line runs along
        // the plane, found without walking there.
        let floor = plane(Vec3::ZERO, Vec3::Z);
        let lifted = LiftedCurve {
            carrier: Carrier {
                surface: &floor,
                pcurve: PCurve::Line2(Line2::new(Vec2::ZERO, Vec2::new(1.0, 0.0))),
            },
            lift: 1.0,
        };
        let tilted = |tilt: f64| {
            let (s, c) = pm_numerics::sin_cos(tilt);
            plane(Vec3::new(0.0, 0.0, 5.0), Vec3::new(s, 0.0, c))
        };
        let within = tilted(1e-3);
        let place = lifted
            .reaching(at(&within, 0.0, Vec2::ZERO), 0.0)
            .expect("it reaches the plane");
        assert!((place.t - 4.0 / pm_numerics::tan(1e-3)).abs() < 1e-6);
        assert!(Box3::model_space().contains(place.position));
        let beyond = tilted(f64::EPSILON);
        assert_eq!(
            lifted.reaching(at(&beyond, 0.0, Vec2::ZERO), 0.0),
            Err(SolveError::Singular)
        );
        // The last tilt whose place lies within the model space and the first whose place lies beyond it.
        let edge = 4.0 / pm_numerics::MODEL_EXTENT;
        assert!(lifted.reaching(at(&tilted(2.0 * edge), 0.0, Vec2::ZERO), 0.0).is_ok());
        assert_eq!(
            lifted.reaching(at(&tilted(0.5 * edge), 0.0, Vec2::ZERO), 0.0),
            Err(SolveError::Singular)
        );
    }

    #[test]
    fn the_corner_of_a_lifted_edge_and_a_moved_face_is_the_corner_of_three_moved_faces() {
        // The special case against the general one: an edge between two planes keeps its image on the first where both
        // move by one distance; where that image reaches the distance from a third plane is the point at the three
        // distances.
        let floor = plane(Vec3::ZERO, Vec3::Z);
        let back = plane(Vec3::ZERO, Vec3::Y);
        let tilted = plane(Vec3::new(4.0, 0.0, 0.0), Vec3::new(1.0, 0.2, -0.3));
        let (d, e) = (0.75, -0.4);
        // The edge of floor and back is the x axis; its image on the floor moved by d.
        let frame_of_floor = match &floor {
            Surface::Plane(p) => *p.frame(),
            _ => unreachable!("a plane"),
        };
        let origin = frame_of_floor.local(Vec3::ZERO);
        let along = frame_of_floor.local_vector(Vec3::X);
        let on_floor = PCurve::Line2(Line2::new(Vec2::new(origin.x, origin.y), Vec2::new(along.x, along.y)));
        let lifted = LiftedCurve {
            carrier: Carrier {
                surface: &floor,
                pcurve: on_floor,
            },
            lift: d,
        };
        let special = lifted
            .reaching(at(&tilted, e, Vec2::ZERO), 3.0)
            .expect("the image crosses the tilted plane");
        // The image of the edge on the floor lies at the distance 0 from the back plane, not d: the edge keeps its image
        // on the floor only.
        let sides = [
            at(&floor, d, Vec2::ZERO),
            at(&back, 0.0, Vec2::ZERO),
            at(&tilted, e, Vec2::ZERO),
        ];
        let general = MeetingPoint::at_distances(sides, Vec3::new(4.0, 0.0, 0.0)).expect("three planes");
        assert!(
            special.position.coincides(general.position, NEAR),
            "{special:?} {general:?}"
        );
    }

    /// The x axis on the plane z = 0, lifted by 1 to the height 1.
    fn lifted_x_axis(floor: &Surface) -> LiftedCurve<'_> {
        LiftedCurve {
            carrier: Carrier {
                surface: floor,
                pcurve: PCurve::Line2(Line2::new(Vec2::ZERO, Vec2::new(1.0, 0.0))),
            },
            lift: 1.0,
        }
    }

    #[test]
    fn the_first_place_of_a_walk_across_a_wall_is_the_place_newton_finds_from_near_it() {
        // The special case against the general one: the lifted x axis crosses the wall x = 4 at x = 2 at the distance
        // −2; the walk from either end finds the place Newton finds from a start next to it.
        let floor = plane(Vec3::ZERO, Vec3::Z);
        let wall = plane(Vec3::new(4.0, 0.0, 0.0), Vec3::X);
        let lifted = lifted_x_axis(&floor);
        let side = at(&wall, -2.0, Vec2::ZERO);
        let newton = lifted.reaching(side, 1.5).expect("the line runs across the wall");
        for range in [(-10.0, 10.0), (10.0, -10.0)] {
            let walked = lifted
                .first_reaching(side, range, 1e-9)
                .expect("feet everywhere")
                .expect("it crosses");
            assert!((walked.t - newton.t).abs() < NEAR, "{range:?}: {walked:?} {newton:?}");
            assert!(walked.position.coincides(newton.position, NEAR));
        }
    }

    #[test]
    fn a_walk_finds_the_first_of_two_places_in_its_direction() {
        // The lifted x axis passes through a sphere of radius 2 about (5, 0, 1): at x = 3 and x = 7.
        let floor = plane(Vec3::ZERO, Vec3::Z);
        let ball = Surface::Sphere(Sphere::new(frame(Vec3::new(5.0, 0.0, 1.0), Vec3::Z), 2.0));
        let lifted = lifted_x_axis(&floor);
        let side = at(&ball, 0.0, Vec2::ZERO);
        for (range, expected) in [((0.0, 10.0), 3.0), ((10.0, 0.0), 7.0), ((5.0, 10.0), 7.0)] {
            let walked = lifted
                .first_reaching(side, range, 1e-9)
                .expect("feet everywhere")
                .expect("it crosses");
            assert!((walked.t - expected).abs() < NEAR, "{range:?}: {walked:?}");
        }
    }

    #[test]
    fn a_walk_that_stays_off_the_distance_reaches_nothing_and_one_that_starts_there_is_done() {
        let floor = plane(Vec3::ZERO, Vec3::Z);
        let ceiling = plane(Vec3::new(0.0, 0.0, 5.0), Vec3::Z);
        let lifted = lifted_x_axis(&floor);
        assert_eq!(
            lifted.first_reaching(at(&ceiling, 0.0, Vec2::ZERO), (0.0, 10.0), 1e-9),
            Ok(None)
        );
        // At the distance −4 below the ceiling the whole line lies at the distance: the walk ends at its start.
        let start = lifted
            .first_reaching(at(&ceiling, -4.0, Vec2::ZERO), (2.0, 10.0), 1e-9)
            .expect("feet everywhere")
            .expect("at the distance from the start");
        assert_eq!(start.t, 2.0);
    }

    #[test]
    fn a_walk_that_grazes_the_distance_reaches_it_where_it_comes_within_the_tolerance() {
        // A circle of radius 3 on the floor, lifted by 1, against the wall x = 3: the circle touches the wall at the
        // angle 0 and stays behind it, the miss 3 cos t − 3 of the second order. Walked from 1 towards −1 it enters the
        // zone within the tolerance the reach of a touch of second order before the angle 0 and leaves it as far
        // beyond without crossing: the touch is the place of the zone nearest the wall, within a step of the walk
        // there (the tolerance in space, a third of it in the angle) of the angle 0.
        let floor = plane(Vec3::ZERO, Vec3::Z);
        let wall = plane(Vec3::new(3.0, 0.0, 0.0), Vec3::X);
        let axes = pm_geometry::Frame2::new(Vec2::ZERO, Vec2::new(1.0, 0.0), Vec2::new(0.0, 1.0));
        let lifted = LiftedCurve {
            carrier: Carrier {
                surface: &floor,
                pcurve: PCurve::Circle2(pm_geometry::Circle2::new(axes, 3.0)),
            },
            lift: 1.0,
        };
        let tol = 1e-6;
        let walked = lifted
            .first_reaching(at(&wall, 0.0, Vec2::ZERO), (1.0, -1.0), tol)
            .expect("feet everywhere")
            .expect("it touches");
        assert!(walked.t.abs() <= tol / 3.0, "{walked:?}");
    }

    /// The x axis on the plane z = 0 and on the graph z = a · x · y + b · y, both lifted by `lift`: along the axis the
    /// tangent of the angle between the two is a · x + b.
    fn between_ground_and_graph<'s>(ground: &'s Surface, graph: &'s Surface, lift: f64) -> BisectorCurve<'s> {
        let lifted = |surface| LiftedCurve {
            carrier: Carrier {
                surface,
                pcurve: PCurve::Line2(Line2::new(Vec2::ZERO, Vec2::new(1.0, 0.0))),
            },
            lift,
        };
        BisectorCurve::between([lifted(ground), lifted(graph)])
    }

    #[test]
    fn the_curve_between_two_images_lies_on_both_offsets_also_where_the_faces_are_tangent() {
        // The angle passes zero at x = 0. From the offset of the graph the curve lies by its curvature over half the
        // way between the images, of the second order: here below 1e-6 at the distance 2.
        let ground = plane(Vec3::ZERO, Vec3::Z);
        let twisted = graph(|x, y| 0.001 * x * y);
        for lift in [2.0, -2.0] {
            let curve = between_ground_and_graph(&ground, &twisted, lift);
            for t in [-3.0, -1.0, 0.0, 1.5, 3.0] {
                let (p, velocity) = curve.point(t).expect("both have a normal");
                assert!((p.z - lift).abs() < 1e-9, "{p:?}");
                assert!((signed_distance(&twisted, p, Vec2::new(t, 0.0)) - lift).abs() < 1e-6);
                let h = 1e-4;
                let [before, after] = [t - h, t + h].map(|t| curve.point(t).expect("defined").0);
                assert!(velocity.coincides((after - before) * (0.5 / h), 1e-6));
            }
        }
    }

    #[test]
    fn the_crossing_beside_that_curve_is_the_one_of_the_offsets_where_the_angle_determines_it() {
        // At a slope of 0.5 the offsets of two planes cross in the curve itself; those of a plane and a bent graph
        // beside it, on both offsets. At an angle of zero the point stays on the curve.
        let ground = plane(Vec3::ZERO, Vec3::Z);
        let open = 0.01;
        let bent = graph(|_, y| 0.5 * y + 0.1 * y * y);
        let curve = between_ground_and_graph(&ground, &bent, 1.0);
        let (p, feet) = curve.crossing(1.0, open).expect("they cross");
        let q = curve.point(1.0).expect("defined").0;
        assert!(q.dist(p) > 1e-3, "the graph is bent: {q:?} {p:?}");
        assert!((p.x - 1.0).abs() < NEAR && (p.z - 1.0).abs() < 1e-4, "{p:?}");
        assert!((signed_distance(&bent, p, feet[1]) - 1.0).abs() < 1e-4);
        let touching = graph(|_, y| 0.1 * y * y);
        let curve = between_ground_and_graph(&ground, &touching, 1.0);
        let (p, _) = curve.crossing(1.0, open).expect("it stays");
        assert!(p.coincides(Vec3::new(1.0, 0.0, 1.0), NEAR), "{p:?}");
    }

    #[test]
    fn the_curve_between_two_images_runs_on_straight_beyond_its_data_and_reaches_a_wall_there() {
        // The graph is given up to x = 4, the wall stands at x = 4.5.
        let ground = plane(Vec3::ZERO, Vec3::Z);
        let twisted = graph(|x, y| 0.001 * x * y);
        let curve = between_ground_and_graph(&ground, &twisted, 1.0);
        let on_graph = &curve.sides[1];
        assert!(on_graph.point(4.5).is_none() || curve.point(4.5).is_some());
        let wall = plane(Vec3::new(4.5, 0.0, 0.0), Vec3::X);
        let end = curve.reaching(at(&wall, 0.0, Vec2::ZERO), 4.0).expect("it runs on");
        assert!((end.position.x - 4.5).abs() < NEAR);
        assert!(curve.miss(at(&wall, 0.0, Vec2::ZERO), 4.0).expect("a foot") < 0.0);
        // A point across the curve from there has its foot there.
        let (_, along) = curve.point(end.t).expect("it runs on");
        let across = along.cross(Vec3::Z).normalized().expect("along the ground");
        let (t, foot) = curve.foot_of(end.position + across, 4.0).expect("a foot");
        assert!((t - end.t).abs() < NEAR && foot.dist(end.position) < NEAR);
    }

    #[test]
    fn the_point_common_to_images_that_pass_each_other_lies_between_them() {
        // Along x at the height 1 and along y at the height 1.001: the point halfway between them where they cross.
        let floor = plane(Vec3::ZERO, Vec3::Z);
        let image = |from, along, lift| {
            let pcurve = PCurve::Line2(Line2::new(from, along));
            let carrier = Carrier {
                surface: &floor,
                pcurve,
            };
            EdgeImage::Lifted(LiftedCurve { carrier, lift })
        };
        let along_x = image(Vec2::ZERO, Vec2::new(1.0, 0.0), 1.0);
        let along_y = image(Vec2::ZERO, Vec2::new(0.0, 1.0), 1.001);
        let point = EdgeImage::common_point(&[(along_x.clone(), 0.5), (along_y, -0.5)]).expect("across each other");
        assert!(point.coincides(Vec3::new(0.0, 0.0, 1.0005), 1e-9), "{point:?}");
        assert_eq!(
            EdgeImage::common_point(&[(along_x.clone(), 0.0), (along_x, 1.0)]),
            Err(SolveError::Singular),
            "a line of points"
        );
    }

    #[test]
    fn a_sharp_edge_tells_the_place_along_two_images_that_run_nearly_in_one_line() {
        // The floor z = 0 and the wall y = 0, lifted by 1 each: the crossing of the two runs along x through (0, 1, 1).
        // Two images on the floor run across it nearly along y, at x = 2 and at x = 2.0002.
        let floor = plane(Vec3::ZERO, Vec3::Z);
        let wall = plane(Vec3::ZERO, Vec3::Y);
        let on = |surface: &Surface, from: Vec3, along: Vec3| {
            let Surface::Plane(plane) = surface else {
                unreachable!("two planes")
            };
            let frame = plane.frame();
            let place = |v: Vec3| Vec2::new(v.dot(frame.x()), v.dot(frame.y()));
            PCurve::Line2(Line2::new(place(from), place(along)))
        };
        let lifted = |surface, pcurve| LiftedCurve {
            carrier: Carrier { surface, pcurve },
            lift: 1.0,
        };
        let beside = BisectorCurve::between([&floor, &wall].map(|s| lifted(s, on(s, Vec3::ZERO, Vec3::X))));
        let sharp = EdgeImage::Crossing { beside, open: 1e-2 };
        let (_, foot) = sharp.foot_of(Vec3::new(3.0, 5.0, 7.0), 0.0).expect("a line");
        assert!(foot.coincides(Vec3::new(3.0, 1.0, 1.0), 1e-9), "{foot:?}");

        let image = |x: f64| EdgeImage::Lifted(lifted(&floor, on(&floor, Vec3::new(x, 0.0, 0.0), Vec3::Y)));
        let ends = [(sharp, 0.0), (image(2.0), 0.0), (image(2.0002), 0.0)];
        let point = EdgeImage::common_point(&ends).expect("across each other");
        assert!(point.coincides(Vec3::new(2.0001, 1.0, 1.0), 1e-9), "{point:?}");
        assert_eq!(EdgeImage::common_point(&ends[1..]), Err(SolveError::Singular));
    }
}
