//! Whether a planned sweep runs through itself ([`meeting`]): the runs of its profile along the segments of the path,
//! as [`SweptPath`] asks them. The faces of a sweep that share an edge or a vertex, the only ones the check of a body
//! does not compare, are those of one segment, of two segments that follow each other, and a cap with the sides beside
//! it; these are asked here, as places of a product, before anything is created.

use std::f64::consts::TAU;

use pm_face_algorithms::prelude::*;
use pm_geometric_algorithms::{EnclosedSurface, PathEnd, RunSections, SweptPath, SweptRun};
use pm_geometry::{Curve, CurveEval, Frame, Line, Surface, SurfaceEval, SweepMotion, Twist};
use pm_numerics::{
    ANGULAR_RESOLUTION, Box2, Box3, Comparison, Range, Transform, Vec3, classify, compare_with_tolerance,
};
use pm_oriented_geometry::prelude::*;
use pm_topology::World;

use super::{Mitre, Motion, Plan, across_axis, around, extent_across, helix_of, holds_axis};
use crate::product::Profile;

/// Two segments of the plan `plan` of a sweep of the profile `p` whose sections touch or cross, the same one twice
/// where a segment meets itself, or where an end of the path meets the sides of its own segment; none where the sweep
/// stays clear of itself. Not asked are segments that neither are one nor follow each other, nor two that meet at a
/// corner, whose plane lies between them.
///
/// Along a line or an arc no two sections meet, and along a helix the turns are asked by their own form
/// ([`super::turns_apart`]). Two arcs about one axis, within a whole turn together, are one arc.
///
/// # Cost
/// Nothing for a path of straight segments or a single line, arc or helix; otherwise that of [`SweptPath::meeting`],
/// with the caps enclosed where the sides come near them.
pub(super) fn meeting(world: &World, p: &Profile, plan: &Plan, tol: f64) -> Option<[u32; 2]> {
    let n = plan.motions.len();
    let joints = if plan.closed { n } else { n - 1 };
    let asked: Vec<bool> = (0..joints).map(|k| follow_smoothly(p, plan, k, tol)).collect();
    let known: Vec<RunSections> = (0..n).map(|k| known_of(world, p, plan, k, tol)).collect();
    if !asked.contains(&true) && !known.contains(&RunSections::Asked) {
        return None;
    }
    let runs = known
        .into_iter()
        .enumerate()
        .map(|(k, sections)| run(world, p, plan, k, sections, tol))
        .collect();
    let caps = p.cap.as_ref().map(|cap| {
        let face = world.face(cap.face);
        let at = |place: &Transform| cap.plane.transformed(place);
        let ends = [at(&plan.places[0]), at(&plan.places[n])];
        (face, ends)
    });
    let cap_is_apart = |end, side: &Surface, region: Box2| {
        let Some((face, [start, last])) = &caps else {
            return true;
        };
        let plane = match end {
            PathEnd::Start => start,
            PathEnd::End => last,
        };
        // The plane carried along keeps its parameters, so that the trim of the profile is that of the cap.
        EnclosedSurface::new(plane, face.uv_box()).is_apart_on(
            &mut EnclosedSurface::new(side, region),
            tol,
            |piece| face.lies_beside(piece, tol),
            |_| false,
        )
    };
    SweptPath::new(runs, asked, tol).meeting(cap_is_apart).map(|segments| {
        let mut segments = segments.map(|k| u32::try_from(k).expect("a path has fewer than 2³² segments"));
        segments.sort_unstable();
        segments
    })
}

/// Whether the segment `k` goes on tangentially into the next one and their sections may meet: not at a corner, not
/// between two straight segments, and not between two turns about one axis that together stay within a whole one.
fn follow_smoothly(p: &Profile, plan: &Plan, k: usize, tol: f64) -> bool {
    let next = (k + 1) % plan.motions.len();
    if plan.mitre(plan.end_joint(k)).is_some() {
        return false;
    }
    match (&plan.motions[k], &plan.motions[next]) {
        (Motion::Translation(_), Motion::Translation(_)) => false,
        (Motion::Turn(axis, angle), Motion::Turn(other, further)) => {
            let beside = (other.origin() - axis.origin())
                .perpendicular_to(axis.direction())
                .length();
            let one = axis
                .direction()
                .is_same_direction_within(other.direction(), p.size, tol)
                && classify(beside, tol) != Comparison::Greater
                && holds_axis(p, &plan.places[next], axis, tol);
            !one || compare_with_tolerance(angle + further, TAU, ANGULAR_RESOLUTION) == Comparison::Greater
        }
        (Motion::Translation(_) | Motion::Turn(..) | Motion::Along(..), _) => true,
    }
}

/// What is known of the sections of the segment `k` among themselves: nothing along a curve, but for a helix, whose
/// turns are known to stay apart; those of a turn about an axis in the plane of the profile lie in half planes about
/// it. A turn about another axis moves every point of the profile to one side of its plane; two of its sections would
/// meet where the circle about the axis through a point of the profile came back into the profile elsewhere, and a
/// circle that leaves a plane to one side comes back to it from there, where the turn moves the profile to the other.
fn known_of(world: &World, p: &Profile, plan: &Plan, k: usize, tol: f64) -> RunSections {
    match &plan.motions[k] {
        Motion::Translation(_) => RunSections::Apart,
        Motion::Turn(axis, _) if holds_axis(p, &plan.places[k], axis, tol) => {
            let place = &plan.places[k];
            let (lowest, highest) = extent_across(world, p, place, &across_axis(p, place, axis));
            // The profile lies on one side of the axis, and reaches it where its extent ends there.
            let reached = [lowest, highest]
                .into_iter()
                .any(|end| classify(end, tol) == Comparison::Within);
            RunSections::AboutAxis { reached }
        }
        Motion::Turn(..) => RunSections::Apart,
        Motion::Along(motion, _) if helix_of(motion).is_some() => RunSections::Apart,
        Motion::Along(..) => RunSections::Asked,
    }
}

/// The run of the profile along the segment `k`: the edges that it sweeps, carried along a line or a circle through the
/// middle of the profile, or along the curve of the segment. A straight segment runs on to where the planes of the
/// corners at its ends cut the farthest of its side edges; what of it lies beyond such a plane lies in the segment
/// beside it, or as near to the path as the corner.
fn run(world: &World, p: &Profile, plan: &Plan, k: usize, sections: RunSections, tol: f64) -> SweptRun {
    let place = &plan.places[k];
    let curves: Vec<(Curve, f64, f64)> = plan.swept[k]
        .keys()
        .map(|&e| {
            let edge = world.edge(e);
            (edge.curve().transformed(place), edge.t0(), edge.t1())
        })
        .collect();
    let normal = place.apply_vector(p.normal) * if plan.up { 1.0 } else { -1.0 };
    let whole = curves
        .iter()
        .map(|(curve, t0, t1)| curve.bounding_box(*t0, *t1))
        .fold(Box3::empty(), |a, b| a.union(&b));
    let middle = whole.center();
    let (motion, range) = match &plan.motions[k] {
        Motion::Translation(vector) => {
            let direction = vector.normalized().expect("a translation reaches the minimum size");
            let line = Curve::Line(Line::new(middle, direction));
            let motion = SweepMotion::new(line, direction.any_perpendicular(), 0.0, Twist::Rate(0.0));
            let length = vector.length();
            let reach = |joint: usize, moved: f64| match plan.mitre(joint) {
                Some(mitre) => mitre_reach(world, p, place, mitre, direction, moved),
                None => Range::point(moved),
            };
            let (start, end) = (reach(k, 0.0), reach(plan.end_joint(k), length));
            (motion, (start.lo(), end.hi()))
        }
        Motion::Turn(axis, angle) => {
            // Any circle about the axis turns the profile alike; one through it bounds its places best.
            let out = (middle - axis.origin()).perpendicular_to(axis.direction());
            let (x, radius) = match (classify(out.length(), tol), out.normalized()) {
                (Comparison::Greater, Some(x)) => (x, out.length()),
                _ => (axis.direction().any_perpendicular(), p.size),
            };
            (around(axis, x, radius), (0.0, *angle))
        }
        Motion::Along(motion, to) => {
            // A side face that runs several times around the path holds the whole profile once in each of its rounds.
            let rounds = match motion.twist() {
                Twist::Turns { runs, .. } => f64::from(runs),
                Twist::Rate(_) => 1.0,
            };
            let at = motion.at();
            (motion.as_ref().clone(), (at, at + (to - at) / rounds))
        }
    };
    SweptRun::new(motion, curves, normal, range, sections)
}

/// How far along `direction` from where the profile `p`, moved by `place`, lies the plane of the corner `mitre` cuts
/// the paths of its points: the range over the profile moved on by `moved`, from the exact boxes of its curves.
fn mitre_reach(world: &World, p: &Profile, place: &Transform, mitre: &Mitre, direction: Vec3, moved: f64) -> Range {
    let origin = place.apply_point(p.origin);
    let at_origin = moved + mitre.plane.distance_along(origin + direction * moved, direction);
    let rate = mitre.gradient_along(direction);
    let Some(x) = rate.normalized() else {
        return Range::point(at_origin);
    };
    let frame = Frame::new(origin, x.any_perpendicular(), x).expect("an axis perpendicular to x");
    let (lowest, highest) = extent_across(world, p, place, &frame);
    Range::new(at_origin + rate.length() * lowest, at_origin + rate.length() * highest)
}
