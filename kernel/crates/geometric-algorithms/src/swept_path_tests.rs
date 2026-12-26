use std::f64::consts::{FRAC_PI_2, TAU};

use pm_geometry::{Circle, CubicEnds, Curve, Frame, Line, NurbsCurve, Twist, centripetal_nodes};
use pm_numerics::{LINEAR_RESOLUTION, SplitMix64, cos, sin};

use super::*;

/// The shape of a profile about the start of a path.
#[derive(Clone, Copy, Debug)]
enum Shape {
    Round,
    Triangle,
    Square,
}

const SHAPES: [Shape; 3] = [Shape::Round, Shape::Triangle, Shape::Square];

/// The curves of the shape in the plane through `centre` across `normal`, its farthest points `r` from there.
fn profile(shape: Shape, r: f64, centre: Vec3, normal: Vec3) -> Vec<(Curve, f64, f64)> {
    let frame = Frame::new(centre, normal, normal.any_perpendicular()).expect("perpendicular");
    let polygon = |n: u32| {
        let corner = |i: u32| {
            let angle = TAU * f64::from(i) / f64::from(n);
            centre + frame.x() * (r * cos(angle)) + frame.y() * (r * sin(angle))
        };
        (0..n)
            .map(|i| {
                let d = corner(i + 1) - corner(i);
                let direction = d.normalized().expect("two corners");
                (Curve::Line(Line::new(corner(i), direction)), 0.0, d.length())
            })
            .collect()
    };
    match shape {
        Shape::Round => vec![(Curve::Circle(Circle::new(frame, r)), 0.0, TAU)],
        Shape::Triangle => polygon(3),
        Shape::Square => polygon(4),
    }
}

/// The spline through `points`, one unit of its parameter between two of them, closed where `closed` says so.
fn spline(points: &[Vec3], closed: bool) -> Curve {
    let n = points.len() + usize::from(closed);
    let nodes: Vec<f64> = (0..n).map(|k| k as f64).collect();
    spline_with(points, &nodes, closed)
}

/// The spline through `points` at the parameters `nodes`.
fn spline_with(points: &[Vec3], nodes: &[f64], closed: bool) -> Curve {
    let ends = match closed {
        true => CubicEnds::Closed,
        false => CubicEnds::Open([None, None]),
    };
    let curve = NurbsCurve::interpolating(nodes, points, ends).expect("regular");
    Curve::Nurbs(Arc::new(curve))
}

/// The run of the shape along a spline from its start to `to`.
fn along(spine: &Curve, to: f64, twist: Twist, shape: Shape, r: f64) -> SweptRun {
    let motion = SweepMotion::minimizing(spine.clone(), (0.0, to), 0.0, twist).expect("no cusp");
    let normal = motion.start().z();
    let curves = profile(shape, r, spine.eval(0.0), normal);
    SweptRun::new(motion, curves, normal, (0.0, to), RunSections::Asked)
}

/// Whether the shape, carried along the open spline through `points`, meets itself, without its caps.
fn meets(points: &[Vec3], shape: Shape, r: f64) -> bool {
    meets_along(&spline(points, false), (points.len() - 1) as f64, shape, r)
}

/// Whether the shape, carried along an open spine up to `to`, meets itself, without its caps.
fn meets_along(spine: &Curve, to: f64, shape: Shape, r: f64) -> bool {
    let run = along(spine, to, Twist::Rate(0.0), shape, r);
    SweptPath::new(vec![run], Vec::new(), LINEAR_RESOLUTION)
        .meeting(|_, _, _| true)
        .is_some()
}

/// Twenty places on a coil of radius 5 that rises by `rise` a turn, ten places a turn.
fn coil(rise: f64) -> Vec<Vec3> {
    (0..20)
        .map(|k| {
            let turn = f64::from(k) / 10.0;
            Vec3::new(5.0 * cos(TAU * turn), 5.0 * sin(TAU * turn), rise * turn)
        })
        .collect()
}

#[test]
fn the_turns_of_a_coil_meet_where_they_rise_by_less_than_the_profile_is_high() {
    // A round profile of radius 1 is 2 high along the axis, over the cosine by which the coil leans, 1.002.
    assert!(!meets(&coil(2.1), Shape::Round, 1.0));
    assert!(meets(&coil(1.95), Shape::Round, 1.0));
    for shape in SHAPES {
        assert!(
            !meets(&coil(2.3), shape, 1.0),
            "{shape:?} on a coil that leaves it room"
        );
        assert!(meets(&coil(0.9), shape, 1.0), "{shape:?} on a coil that does not");
    }
}

#[test]
fn a_loop_whose_legs_cross_meets_itself_and_one_whose_legs_pass_each_other_does_not() {
    // The legs cross at the origin, the second one lifted there.
    let path = |lift: f64| {
        [
            Vec3::new(-8.0, -8.0, 0.0),
            Vec3::new(0.0, 0.0, 0.0),
            Vec3::new(6.0, 8.0, 0.5 * lift),
            Vec3::new(0.0, 14.0, 0.5 * lift),
            Vec3::new(-6.0, 8.0, 0.5 * lift),
            Vec3::new(0.0, 0.0, lift),
            Vec3::new(8.0, -8.0, lift),
        ]
    };
    for shape in SHAPES {
        assert!(meets(&path(0.0), shape, 1.0), "{shape:?} on legs that cross");
        assert!(
            meets(&path(1.0), shape, 1.0),
            "{shape:?} on legs nearer than it is high"
        );
        assert!(!meets(&path(2.6), shape, 1.0), "{shape:?} on legs that pass");
    }
    // The nearer the legs, the smaller the profile that passes.
    assert!(!meets(&path(0.1), Shape::Round, 0.045) && meets(&path(0.1), Shape::Round, 0.055));
}

#[test]
fn a_profile_that_nearly_reaches_the_centre_of_a_bend_does_not_meet_itself() {
    // Half a turn at the radius 5; the bend of a spline through its places varies a little.
    let points: Vec<Vec3> = (0..9)
        .map(|k| {
            let angle = TAU / 16.0 * f64::from(k);
            Vec3::new(5.0 * cos(angle), 5.0 * sin(angle), 0.0)
        })
        .collect();
    let bend = largest_bend(&spline(&points, false), 8.0, 800);
    for (shape, share) in SHAPES.into_iter().flat_map(|shape| [(shape, 0.99), (shape, 0.9999)]) {
        assert!(
            !meets(&points, shape, share / bend),
            "{shape:?} up to {share} of the way"
        );
    }
    // Through a sharp turn in space: tightest at one place, from which the bend falls off and turns out of its plane.
    let points = [
        Vec3::new(0.0, 0.0, 0.0),
        Vec3::new(4.0, 1.0, 0.0),
        Vec3::new(8.0, 0.0, 1.0),
        Vec3::new(8.5, 3.0, 2.0),
        Vec3::new(5.0, 5.0, 1.0),
        Vec3::new(0.0, 7.0, 3.0),
    ];
    let bend = largest_bend(&spline(&points, false), 5.0, 5000);
    for (shape, share) in SHAPES.into_iter().flat_map(|shape| [(shape, 0.99), (shape, 0.9999)]) {
        assert!(
            !meets(&points, shape, share / bend),
            "{shape:?} up to {share} of the way"
        );
    }
}

#[test]
fn a_closed_spline_goes_on_into_itself() {
    let round = |points: &[Vec3], shape, r| {
        let to = points.len() as f64;
        let run = along(&spline(points, true), to, Twist::Turns { turns: 0, runs: 1 }, shape, r);
        SweptPath::new(vec![run], vec![true], LINEAR_RESOLUTION).meeting(|_, _, _| true)
    };
    let ring: Vec<Vec3> = (0..8)
        .map(|k| {
            let angle = TAU / 8.0 * f64::from(k);
            Vec3::new(6.0 * cos(angle), 6.0 * sin(angle), sin(2.0 * angle))
        })
        .collect();
    // A lying eight, whose two branches pass the middle at the heights ±`lift`.
    let eight = |lift: f64| -> Vec<Vec3> {
        (0..12)
            .map(|k| {
                let angle = TAU / 12.0 * f64::from(k);
                Vec3::new(9.0 * cos(angle), 5.0 * sin(2.0 * angle), lift * sin(angle))
            })
            .collect()
    };
    for shape in SHAPES {
        assert_eq!(round(&ring, shape, 1.0), None, "{shape:?} around a ring");
        assert_eq!(
            round(&eight(1.4), shape, 1.0),
            None,
            "{shape:?} around an eight that passes itself"
        );
        assert_eq!(
            round(&eight(0.4), shape, 1.0),
            Some([0, 0]),
            "{shape:?} around an eight that does not"
        );
    }
}

/// What meets on a line along y of the length 8 that goes on into a turn by `angle` at the radius `radius`, or on the
/// turn first and then the line, with a segment of the length `width` across the path in the plane of both.
fn line_and_turn(radius: f64, angle: f64, width: f64, turn_first: bool) -> Option<[usize; 2]> {
    let centre = Vec3::X * (5.0 - radius);
    let frame = Frame::new(centre, Vec3::Z, Vec3::X).expect("perpendicular");
    let circle = Curve::Circle(Circle::new(frame, radius));
    let reached = width / 2.0 >= radius;
    let segment = |at: Vec3, across: Vec3| {
        let line = Line::new(at - across * (width / 2.0), across);
        vec![(Curve::Line(line), 0.0, width)]
    };
    let turn = SweepMotion::new(circle.clone(), Vec3::Z, 0.0, Twist::Rate(0.0));
    let start = circle.eval(0.0);
    let turning = SweptRun::new(
        turn,
        segment(start, Vec3::X),
        Vec3::Y,
        (0.0, angle),
        RunSections::AboutAxis { reached },
    );
    let straight = |from: Vec3, direction: Vec3, across: Vec3| {
        let motion = SweepMotion::new(Curve::Line(Line::new(from, direction)), Vec3::Z, 0.0, Twist::Rate(0.0));
        SweptRun::new(motion, segment(from, across), direction, (0.0, 8.0), RunSections::Apart)
    };
    let runs = if turn_first {
        let end = circle.eval(angle);
        let across = (end - centre).normalized().expect("off the axis");
        vec![turning, straight(end, Vec3::Z.cross(across), across)]
    } else {
        vec![straight(start - Vec3::Y * 8.0, Vec3::Y, Vec3::X), turning]
    };
    SweptPath::new(runs, vec![true], LINEAR_RESOLUTION).meeting(|_, _, _| true)
}

#[test]
fn a_turn_meets_the_line_beside_it_once_it_comes_round_to_it() {
    for turn_first in [false, true] {
        // The last section lies across the line from three quarters of a turn on.
        assert_eq!(line_and_turn(3.0, 3.0 * FRAC_PI_2 - 0.01, 1.0, turn_first), None);
        assert_eq!(line_and_turn(3.0, 6.0, 1.0, turn_first), Some([0, 1]));
        // A segment up to the axis: every section of the turn holds the point there.
        assert_eq!(line_and_turn(0.5, FRAC_PI_2, 1.0, turn_first), None);
        assert_eq!(line_and_turn(0.5, 2.6 * FRAC_PI_2, 1.0, turn_first), None);
        assert_eq!(line_and_turn(0.5, 3.5 * FRAC_PI_2, 1.0, turn_first), Some([0, 1]));
    }
}

#[test]
fn a_joint_that_is_not_asked_is_left_alone() {
    let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("perpendicular");
    let circle = Curve::Circle(Circle::new(frame, 5.0));
    let run = |from: f64, to: f64| {
        let motion = SweepMotion::new(circle.clone(), Vec3::Z, from, Twist::Rate(0.0));
        let (at, normal) = (circle.eval(from), motion.start().z());
        let about = RunSections::AboutAxis { reached: false };
        SweptRun::new(
            motion,
            profile(Shape::Round, 1.0, at, normal),
            normal,
            (from, to),
            about,
        )
    };
    // One and a half turns in two runs overlap.
    let path = |asked| SweptPath::new(vec![run(0.0, 4.7), run(4.7, 9.4)], vec![asked], LINEAR_RESOLUTION);
    assert_eq!(path(true).meeting(|_, _, _| true), Some([0, 1]));
    assert_eq!(path(false).meeting(|_, _, _| true), None);
}

#[test]
fn a_run_that_meets_itself_is_named_before_two_that_meet_each_other() {
    // A line along the axis of y and a loop that crosses itself above its end and then the line below it.
    let (start, joint) = (Vec3::new(0.0, -15.0, 0.0), Vec3::ZERO);
    let line = || SweepMotion::new(Curve::Line(Line::new(start, Vec3::Y)), Vec3::Z, 0.0, Twist::Rate(0.0));
    let asked = |lift: f64| {
        let places = [
            joint,
            Vec3::new(0.0, 10.0, 0.0),
            Vec3::new(8.0, 16.0, 0.0),
            Vec3::new(14.0, 8.0, 0.0),
            Vec3::new(6.0, 5.0, lift),
            Vec3::new(-6.0, 5.0, lift),
            Vec3::new(-11.0, -2.0, 0.0),
            Vec3::new(-4.0, -8.0, 0.0),
            Vec3::new(8.0, -8.0, 0.0),
        ];
        let nodes: Vec<f64> = (0..9).map(f64::from).collect();
        let ends = CubicEnds::Open([Some(Vec3::Y * 10.0), None]);
        let looped = Curve::Nurbs(Arc::new(
            NurbsCurve::interpolating(&nodes, &places, ends).expect("regular"),
        ));
        let shank = profile(Shape::Round, 1.0, start, Vec3::Y);
        let runs = vec![
            SweptRun::new(line(), shank, Vec3::Y, (0.0, 15.0), RunSections::Apart),
            along(&looped, 8.0, Twist::Rate(0.0), Shape::Round, 1.0),
        ];
        SweptPath::new(runs, vec![true], LINEAR_RESOLUTION).meeting(|_, _, _| true)
    };
    assert_eq!(asked(0.0), Some([1, 1]));
    // Lifted over itself it meets the line alone.
    assert_eq!(asked(4.0), Some([0, 1]));
}

#[test]
fn an_end_of_the_path_is_asked_against_the_sides_near_it() {
    // A shank along the axis of y, whose surface lies 1 beside it, and a hook that runs back to it and ends across it.
    let (start, joint) = (Vec3::new(0.0, -12.0, 0.0), Vec3::ZERO);
    let asked = |end: f64, cap_is_apart: bool| {
        let shank = SweepMotion::new(Curve::Line(Line::new(start, Vec3::Y)), Vec3::Z, 0.0, Twist::Rate(0.0));
        let places = [
            joint,
            Vec3::new(4.0, 6.0, 0.0),
            Vec3::new(9.0, 3.0, 0.0),
            Vec3::new(8.0, -4.0, 0.0),
            Vec3::new(end, -6.0, 0.0),
        ];
        let ends = CubicEnds::Open([Some(Vec3::Y * 8.0), Some(-Vec3::X * 6.0)]);
        let hook = NurbsCurve::interpolating(&[0.0, 1.0, 2.0, 3.0, 4.0], &places, ends).expect("regular");
        let runs = vec![
            SweptRun::new(
                shank,
                profile(Shape::Round, 1.0, start, Vec3::Y),
                Vec3::Y,
                (0.0, 12.0),
                RunSections::Apart,
            ),
            along(&Curve::Nurbs(Arc::new(hook)), 4.0, Twist::Rate(0.0), Shape::Round, 1.0),
        ];
        let mut asked = Vec::new();
        let meeting = SweptPath::new(runs, vec![true], LINEAR_RESOLUTION).meeting(|end, _, _| {
            asked.push(end);
            cap_is_apart
        });
        (meeting, asked)
    };
    // The boxes tell a wide gap; for a narrow one the end itself is asked.
    assert_eq!(asked(1.5, false), (None, Vec::new()));
    let (meeting, ends) = asked(1.001, true);
    assert_eq!(meeting, None);
    assert!(
        !ends.is_empty() && ends.iter().all(|&end| end == PathEnd::End),
        "{ends:?}"
    );
    assert_eq!(asked(1.001, false).0, Some([0, 1]));
    assert_eq!(asked(0.999, true).0, Some([0, 1]));
}

/// The largest curvature at `samples` places of a spine from 0 to `to`.
fn largest_bend(spine: &Curve, to: f64, samples: usize) -> f64 {
    let bend = |i: usize| {
        let d = spine.derivatives(to * i as f64 / samples as f64, 2);
        d.at(1).cross(d.at(2)).length() / (d.at(1).length() * d.at(1).length() * d.at(1).length())
    };
    (0..=samples).map(bend).fold(0.0, f64::max)
}

/// The least distances of two points of the spine that are nearest to each other among their neighbours on both sides:
/// of those within the spine, and of those at one of its ends.
fn near_places(spine: &Curve, to: f64, samples: usize) -> (f64, f64) {
    let at: Vec<Vec3> = (0..=samples)
        .map(|i| spine.eval(to * i as f64 / samples as f64))
        .collect();
    let (mut within, mut at_ends) = (f64::INFINITY, f64::INFINITY);
    for i in 0..=samples {
        for j in i + 2..=samples {
            let d = at[i].dist(at[j]);
            let steps = [(-1, 0), (1, 0), (0, -1), (0, 1), (-1, -1), (1, 1), (-1, 1), (1, -1)];
            let nearest = steps.iter().all(|&(di, dj)| {
                let (i, j) = (i.checked_add_signed(di), j.checked_add_signed(dj));
                match (i, j) {
                    (Some(i), Some(j)) if j <= samples => at[i].dist(at[j]) >= d,
                    _ => true,
                }
            });
            if nearest {
                match i > 0 && j < samples {
                    true => within = within.min(d),
                    false => at_ends = at_ends.min(d),
                }
            }
        }
    }
    (within, at_ends)
}

#[test]
fn a_tube_along_a_random_spline_meets_itself_where_its_spine_comes_near_itself() {
    /// Paths tried, places on each, and points at which each is measured.
    const PATHS: usize = 200;
    const PLACES: usize = 14;
    const SAMPLES: usize = 500;
    /// The share by which a distance must differ from the width of the tube to be told by the samples.
    const MARGIN: f64 = 0.02;
    /// The least radius for which the samples lie near enough each other, and the largest.
    const RADII: [f64; 2] = [0.6, 1.5];
    let mut random = SplitMix64::new(20);
    let mut vector = |size: f64| {
        let mut within = || random.between(-size, size);
        Vec3::new(within(), within(), within())
    };
    let (mut met, mut free) = (0, 0);
    for case in 0..PATHS {
        // A walk of steps that turn by less than about 70° each and stay near the origin.
        let mut points = vec![vector(4.0)];
        let mut last = vector(1.0).normalized().expect("not zero");
        while points.len() < PLACES {
            let from = points[points.len() - 1];
            let step = (last * 0.8 + vector(1.0) - from * 0.06).normalized().expect("not zero");
            if step.dot(last) > 0.3 {
                points.push(from + step * 6.0);
                last = step;
            }
        }
        let spine = spline_with(&points, &centripetal_nodes(&points), false);
        // Short of the centre of curvature everywhere.
        let radius = f64::min(0.8 / largest_bend(&spine, 1.0, SAMPLES), RADII[1]);
        if radius < RADII[0] {
            continue;
        }
        let (within, at_ends) = near_places(&spine, 1.0, SAMPLES);
        let meets = meets_along(&spine, 1.0, Shape::Round, radius);
        if within < 2.0 * radius * (1.0 - MARGIN) {
            assert!(meets, "path {case}: {within} at the radius {radius}");
            met += 1;
        } else if within.min(at_ends) > 2.0 * radius * (1.0 + MARGIN) {
            assert!(!meets, "path {case}: {within}, {at_ends} at the radius {radius}");
            free += 1;
        }
    }
    assert!(met > 25 && free > 100, "{met} met, {free} free");
}
