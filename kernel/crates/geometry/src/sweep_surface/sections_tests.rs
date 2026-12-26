use std::f64::consts::{PI, TAU};
use std::sync::Arc;

use pm_numerics::{LINEAR_RESOLUTION, cos, sin};

use super::*;
use crate::circle::Circle;
use crate::frame::Frame;
use crate::line::Line;
use crate::nurbs::NurbsCurve;
use crate::sweep_surface::Twist;

/// A spline through twelve places on a rising spiral of radius 4 that winds a turn and three quarters.
fn spiral() -> Curve {
    let nodes: Vec<f64> = (0..12).map(f64::from).collect();
    let points: Vec<Vec3> = nodes
        .iter()
        .map(|&t| Vec3::new(4.0 * cos(t), 4.0 * sin(t), 0.6 * t + 0.3 * sin(2.0 * t)))
        .collect();
    let ends = crate::CubicEnds::Open([None, None]);
    Curve::Nurbs(Arc::new(
        NurbsCurve::interpolating(&nodes, &points, ends).expect("regular"),
    ))
}

/// Profiles in planes about and beside the start of motions along every kind of spine, with the parameter to which each
/// is run: along a line, around a circle, along a spiral without a direction, with and without twist, forward and
/// backward, in the normal plane and leaning.
fn profiles() -> Vec<(CarriedProfile, f64)> {
    let ground = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame");
    let line = Curve::Line(Line::new(Vec3::new(1.0, 0.0, 2.0), Vec3::Y));
    let circle = Curve::Circle(Circle::new(ground, 5.0));
    let motions = [
        (SweepMotion::new(line, Vec3::Z, 0.0, Twist::Rate(0.1)), 9.0),
        (SweepMotion::new(circle, Vec3::Z, 0.4, Twist::Rate(0.0)), 5.9),
        (
            SweepMotion::minimizing(spiral(), (0.0, 11.0), 0.0, Twist::Rate(0.0)).expect("no cusp"),
            11.0,
        ),
        (
            SweepMotion::minimizing(spiral(), (0.0, 11.0), 11.0, Twist::Rate(0.06)).expect("no cusp"),
            0.0,
        ),
    ];
    let mut out = Vec::new();
    for (motion, to) in motions {
        let start = motion.start();
        let forward = if to > motion.at() { 1.0 } else { -1.0 };
        for lean in [0.0, 0.3] {
            let normal = (start.z() + start.x() * lean).normalized().expect("not zero") * forward;
            let across = start.y();
            let along = normal.cross(across);
            let centre = start.origin() + across * 0.2;
            let ring = Frame::new(centre, normal, across).expect("a frame");
            let curves = [
                (Curve::Circle(Circle::new(ring, 0.5)), 0.0, TAU),
                (Curve::Line(Line::new(centre - along, along)), 0.0, 2.0),
            ];
            out.push((CarriedProfile::new(motion.clone(), &curves, normal, forward), to));
        }
    }
    out
}

/// Points of a profile in the frame at the start.
fn local_points(profile: &CarriedProfile) -> Vec<Vec3> {
    profile
        .curves
        .iter()
        .flat_map(|(curve, t0, t1)| (0..=16).map(move |i| curve.eval(t0 + (t1 - t0) * f64::from(i) / 16.0)))
        .collect()
}

/// The transform that carries the frame at the start to `v`.
fn placed(profile: &CarriedProfile, v: f64, p: Vec3) -> Vec3 {
    let at = profile.motion.moving(v, 0);
    at.point[0] + at.c1 * p.x + at.c2 * p.y + at.tangent * p.z
}

#[test]
fn the_box_and_the_extents_of_the_sections_hold_every_point_of_them() {
    for (profile, to) in profiles() {
        let from = profile.motion.at();
        for (a, b) in [(0.0, 1.0), (0.3, 0.5), (0.41, 0.42)] {
            let part = Range::spanning(from + (to - from) * a, from + (to - from) * b);
            let sections = profile.sections(part);
            assert_eq!(sections.range(), part);
            let [x, y, z] = sections.frame();
            let oblique = Vec3::new(0.3, -0.5, 0.7).normalized().expect("not zero");
            for i in 0..=40 {
                let v = part.lo() + (part.hi() - part.lo()) * f64::from(i) / 40.0;
                for &p in &local_points(&profile) {
                    let q = placed(&profile, v, p);
                    assert!(sections.bounding_box().expanded(1e-9).contains(q), "{q:?} at {v}");
                    for d in [x, y, z, oblique] {
                        let extent = profile.extent_along(&sections, d);
                        let height = d.dot(q);
                        assert!(
                            extent.lo() - 1e-9 <= height && height <= extent.hi() + 1e-9,
                            "{height} outside {extent:?} at {v}"
                        );
                    }
                }
            }
        }
    }
}

#[test]
fn the_extent_along_the_path_shrinks_to_the_profile_with_the_part() {
    for (profile, to) in profiles() {
        let from = profile.motion.at();
        let middle = (from + to) / 2.0;
        let sections = profile.sections(Range::around(middle, 1e-6));
        let [.., tangent] = sections.frame();
        let extent = profile.extent_along(&sections, tangent);
        let heights: Vec<f64> = local_points(&profile).iter().map(|p| p.z).collect();
        let width = heights.iter().copied().fold(f64::NEG_INFINITY, f64::max)
            - heights.iter().copied().fold(f64::INFINITY, f64::min);
        assert!(
            (extent.hi() - extent.lo() - width).abs() < 0.01 + 0.01 * width,
            "{extent:?} for a profile of the height {width}"
        );
    }
}

#[test]
fn sections_that_follow_each_other_lie_one_behind_the_other() {
    /// How many parts each run is cut into: over an eighth of a turn the bound of the bend of the spiral is still
    /// loose, over half of that it is not.
    const PARTS: i32 = 64;
    let mut proven = 0;
    for (profile, to) in profiles() {
        let from = profile.motion.at();
        for k in 0..PARTS {
            let at = |i: f64| from + (to - from) * i / f64::from(PARTS);
            let part = Range::spanning(at(f64::from(k)), at(f64::from(k) + 1.0));
            if !profile.follows(part, LINEAR_RESOLUTION) {
                continue;
            }
            proven += 1;
            // In the direction of the run, every point of an earlier section lies behind the plane of a later one.
            let place = |i: i32| at(f64::from(k) + f64::from(i) / 6.0);
            for (i, j) in (0..=6).flat_map(|j| (0..j).map(move |i| (i, j))) {
                let later = profile.motion.moving(place(j), 0);
                let n = profile.normal;
                let normal = later.c1 * n.x + later.c2 * n.y + later.tangent * n.z;
                let origin = placed(&profile, place(j), local_points(&profile)[0]);
                for &p in &local_points(&profile) {
                    let height = (placed(&profile, place(i), p) - origin).dot(normal);
                    assert!(height < LINEAR_RESOLUTION, "{height} from {} to {}", place(i), place(j));
                }
            }
        }
    }
    assert!(proven > 480, "{proven} of {} parts proven", 8 * PARTS);
}

#[test]
fn sections_proven_to_lie_off_the_plane_of_another_one_lie_there_by_the_gap() {
    /// How many parts each run is cut into; over one of them no direction turns by more than a tenth of a turn.
    const PARTS: i32 = 64;
    let (mut proven, mut asked) = (0, 0);
    for (profile, to) in profiles() {
        let from = profile.motion.at();
        let at = |i: f64| from + (to - from) * i / f64::from(PARTS);
        for k in 2..PARTS - 3 {
            let bounds = [at(f64::from(k)), at(f64::from(k) + 1.0)];
            let sections = profile.sections(Range::spanning(bounds[0], bounds[1]));
            // The planes half a part and two parts beside it, on either side.
            for (beside, side) in [
                (1.5, PlaneSide::Behind),
                (3.0, PlaneSide::Behind),
                (-0.5, PlaneSide::Ahead),
                (-2.0, PlaneSide::Ahead),
            ] {
                let plane = profile.plane_at(at(f64::from(k) + beside));
                for (side, gap) in [
                    (side, 0.0),
                    (side, 0.02),
                    (PlaneSide::Behind, 0.5),
                    (PlaneSide::Ahead, 0.5),
                ] {
                    let is_off = profile.lies_off(&sections, &plane, side, gap);
                    asked += i32::from(gap < 0.01);
                    proven += i32::from(gap < 0.01 && is_off);
                    let sign = if side == PlaneSide::Ahead { 1.0 } else { -1.0 };
                    for i in 0..=6 {
                        let v = bounds[0] + (bounds[1] - bounds[0]) * f64::from(i) / 6.0;
                        for &p in &local_points(&profile) {
                            let height = (placed(&profile, v, p) - plane.point).dot(plane.normal) * sign;
                            assert!(!is_off || height > gap, "{height} at {v}, not beyond {gap}");
                        }
                    }
                }
            }
        }
    }
    assert!(10 * proven > 9 * asked, "{proven} of {asked} proven");
}

#[test]
fn sections_lie_off_the_planes_beside_them_however_near_the_profile_comes_to_the_centre_of_a_bend() {
    let ground = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame");
    let motion = SweepMotion::new(Curve::Circle(Circle::new(ground, 2.0)), Vec3::Z, 0.0, Twist::Rate(0.0));
    for off in [0.1, 1e-3, 1e-6, 1e-9] {
        let segment = Curve::Line(Line::new(Vec3::X * off, Vec3::X));
        let profile = CarriedProfile::new(motion.clone(), &[(segment, 0.0, 2.5)], Vec3::Y, 1.0);
        // Up to nearly half a turn on both sides of a plane, but across a right angle to it, where the points turn
        // back.
        for (from, to) in [(0.01, 0.6), (0.6, 1.5), (1.6, 2.4), (2.4, 3.1)] {
            let (before, after) = (Range::new(3.0 - to, 3.0 - from), Range::new(3.0 + from, 3.0 + to));
            let plane = profile.plane_at(3.0);
            assert!(
                profile.lies_off(&profile.sections(before), &plane, PlaneSide::Behind, 0.0)
                    && profile.lies_off(&profile.sections(after), &plane, PlaneSide::Ahead, 0.0),
                "{from} from the plane, {off} from the centre"
            );
            // But not by a tenth, which the points near the centre never are.
            let gap = off + 0.1;
            assert!(!profile.lies_off(&profile.sections(after), &plane, PlaneSide::Ahead, gap));
        }
    }
}

#[test]
fn sections_around_a_circle_follow_each_other_only_up_to_a_bend() {
    let ground = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame");
    let motion = SweepMotion::new(Curve::Circle(Circle::new(ground, 5.0)), Vec3::Z, 0.0, Twist::Rate(0.0));
    let ring = Frame::new(Vec3::X * 5.0, Vec3::Y, Vec3::X).expect("a frame");
    let curves = [(Curve::Circle(Circle::new(ring, 1.0)), 0.0, TAU)];
    let profile = CarriedProfile::new(motion, &curves, Vec3::Y, 1.0);
    // Beyond a right angle the points move back again seen from the first plane; the bound of the cosine reaches up to
    // √2 radians.
    let follows = |angle: f64| profile.follows(Range::new(0.0, angle), LINEAR_RESOLUTION);
    assert!(follows(1.4) && !follows(1.42));
}

#[test]
fn a_profile_knows_its_reach_and_the_length_of_its_way() {
    let ground = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame");
    let motion = SweepMotion::new(Curve::Circle(Circle::new(ground, 5.0)), Vec3::Z, 0.0, Twist::Rate(0.0));
    let segment = Curve::Line(Line::new(Vec3::new(5.0, 0.0, -3.0), Vec3::Z));
    let profile = CarriedProfile::new(motion, &[(segment, 0.0, 7.0)], Vec3::Y, 1.0);
    assert!((profile.reach() - 4.0).abs() < 1e-9, "{}", profile.reach());
    assert_eq!(profile.motion().at(), 0.0);
    assert!((profile.length_over(Range::new(0.5, 0.5 + PI)) - 5.0 * PI).abs() < 1e-9);
}

#[test]
#[should_panic(expected = "a profile has a curve")]
fn a_profile_without_a_curve_is_a_violated_precondition() {
    let line = Curve::Line(Line::new(Vec3::ZERO, Vec3::Y));
    let motion = SweepMotion::new(line, Vec3::Z, 0.0, Twist::Rate(0.0));
    CarriedProfile::new(motion, &[], Vec3::Y, 1.0);
}
