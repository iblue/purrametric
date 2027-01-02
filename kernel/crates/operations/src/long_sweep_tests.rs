//! Tests of the sweep along splines whose tangents turn far, in space and in a plane, open and closed, alone and joined
//! to lines and arcs: the volume and the area against the closed form or a numeric integral, the paths that bring the
//! profile back to itself, and the rounds of the ends.

use std::f64::consts::{FRAC_PI_2, PI, TAU};
use std::sync::Arc;

use pm_analysis::prelude::*;
use pm_face_algorithms::prelude::*;
use pm_geometry::{ChainPiece, CubicEnds, Curve, CurveChain, CurveEval, NurbsCurve, Surface, centripetal_nodes};
use pm_naming::Token;
use pm_numerics::{SplitMix64, Transform, Vec3, cos, part_bounds, sin, sqrt};
use pm_topology::{Direction, FaceRef, World};

use crate::blend_tests::fillet;
use crate::prelude::*;
use crate::sweep_tests::{arc, assert_volume, by_cell, checked, polygon, straight};
use crate::tests::{circle, name, name_edges_and_vertices, sheet};
use crate::{ProfileLoop, SweepError, SweepOrientation, SweepPath};

/// The spline through `points` as a sketch draws it, from its first point to its last one, closed where `closed` says
/// so; it starts along `start` where one is given.
fn spline(points: &[Vec3], closed: bool, start: Option<Vec3>) -> ChainPiece {
    let mut nodes = centripetal_nodes(points);
    let ends = if closed {
        let mut round = points.to_vec();
        round.push(points[0]);
        nodes = centripetal_nodes(&round);
        CubicEnds::Closed
    } else {
        // As fast as the spline leaves its first point for the second one.
        let pace = points[0].dist(points[1]) / (nodes[1] - nodes[0]);
        CubicEnds::Open([start.map(|d| d * pace), None])
    };
    let curve = NurbsCurve::interpolating(&nodes, points, ends).expect("regular");
    ChainPiece::new(Curve::Nurbs(Arc::new(curve)), 0.0, 1.0, false)
}

/// The path of the pieces, none of which has a direction of its own, without twist.
fn path(pieces: Vec<ChainPiece>, closed: bool) -> SweepPath {
    SweepPath {
        directions: vec![None; pieces.len()],
        chain: CurveChain::new(pieces, closed),
        twist: 0.0,
        orientation: SweepOrientation::FollowsPath,
    }
}

/// Three open splines in space from the origin along z whose tangents turn by more than half a turn: a spiral that
/// rises one turn and three quarters, a knot-like loop that passes over itself, and a zigzag that leaves every plane.
fn long_splines() -> [(&'static str, Vec<Vec3>); 3] {
    let spiral = (0..12)
        .map(|k| {
            let t = f64::from(k);
            Vec3::new(8.0 - 8.0 * cos(t), 1.2 * t + 0.4 * sin(2.0 * t), 8.0 * sin(t))
        })
        .collect();
    let loops = vec![
        Vec3::ZERO,
        Vec3::new(0.5, 0.5, 12.0),
        Vec3::new(8.0, 3.0, 18.0),
        Vec3::new(14.0, 6.0, 11.0),
        Vec3::new(6.0, 7.0, 5.0),
        Vec3::new(-6.0, 5.0, 6.0),
        Vec3::new(-10.0, 9.0, 14.0),
    ];
    let zigzag = vec![
        Vec3::ZERO,
        Vec3::new(1.0, 0.0, 10.0),
        Vec3::new(10.0, 4.0, 12.0),
        Vec3::new(12.0, 12.0, 4.0),
        Vec3::new(20.0, 14.0, -4.0),
        Vec3::new(28.0, 6.0, 0.0),
        Vec3::new(26.0, -4.0, 8.0),
    ];
    [("spiral", spiral), ("loops", loops), ("zigzag", zigzag)]
}

/// Profiles in the ground plane about the origin, with their area and the length of their boundary.
fn profiles() -> [(&'static str, ProfileLoop, f64, f64); 3] {
    let corners = |n: u32| -> Vec<Vec3> {
        (0..n)
            .map(|k| {
                let angle = TAU * f64::from(k) / f64::from(n) + 0.3;
                Vec3::new(cos(angle), sin(angle), 0.0)
            })
            .collect()
    };
    [
        ("circle", circle(Vec3::ZERO, 0.7, Direction::Along), 0.49 * PI, 1.4 * PI),
        ("triangle", polygon(&corners(3)), 0.75 * sqrt(3.0), 3.0 * sqrt(3.0)),
        ("square", polygon(&corners(4)), 2.0, 4.0 * sqrt(2.0)),
    ]
}

/// What a sweep gives: the volume, the area of the surface and the surfaces of the faces.
type Swept = (f64, f64, Vec<Surface>);

/// Sweeps `profile` along `path` and checks the result, or gives the failure.
fn sweep(profile: &ProfileLoop, path: &SweepPath) -> Result<Swept, SweepError> {
    let mut world = World::new();
    let sheet = sheet(&mut world, std::slice::from_ref(profile));
    let solid = world.sweep(sheet, path, name(Token::Body, 2), by_cell)?;
    let surfaces = world.body(solid).faces().map(|f| f.surface().clone()).collect();
    let area = world.body(solid).area(1e-10).expect("converges");
    assert!(!world.body(solid).crosses_itself(), "faces without a common edge cross");
    let (volume, _) = checked(&mut world, sheet, solid);
    Ok((volume, area, surfaces))
}

/// The length of the path.
fn length(path: &SweepPath) -> f64 {
    let pieces = path.chain.pieces().iter();
    pieces.map(|s| s.curve.length(s.t0, s.t1).expect("converges")).sum()
}

#[test]
fn a_profile_about_a_long_spline_has_its_area_times_the_length_and_one_side_face_per_edge() {
    for (spline_name, points) in long_splines() {
        let path = path(vec![spline(&points, false, Some(Vec3::Z))], false);
        let length = length(&path);
        for (profile_name, profile, area, boundary) in profiles() {
            let at = format!("a {profile_name} along the {spline_name}");
            let (volume, surface, surfaces) = sweep(&profile, &path).unwrap_or_else(|e| panic!("{at}: {e:?}"));
            assert_volume(volume, area * length);
            // The frame does not turn about the path, so every point of the boundary moves across the section, as fast
            // as the middle of the boundary on average, which lies on the path.
            assert_volume(surface, boundary * length + 2.0 * area);
            assert_eq!(surfaces.len(), profile.segments.len() + 2, "{at}");
        }
    }
}

/// The vector `v` at the place `from` of a path, a point and the unit tangent there, carried on to the place `to` by
/// the frame that does not turn about the path: two reflections, which miss it by the fourth power of the step.
fn carried_on(v: Vec3, from: (Vec3, Vec3), to: (Vec3, Vec3)) -> Vec3 {
    let reflect = |v: Vec3, n: Vec3| v - n * (2.0 * v.dot(n) / n.dot(n));
    let chord = to.0 - from.0;
    reflect(reflect(v, chord), to.1 - reflect(from.1, chord))
}

/// The point and the unit tangent of a piece at the parameter `t`.
fn place(piece: &ChainPiece, t: f64) -> (Vec3, Vec3) {
    let d = piece.curve.derivatives(t, 1);
    (d.at(0), d.at(1).normalized().expect("regular"))
}

/// The integral of the speed of the point `offset` of the ground plane, carried along a path that starts along z by the
/// frame that does not turn about it, over the length of the path.
fn travelled(piece: &ChainPiece, offset: Vec3) -> f64 {
    const STEPS: usize = 40_000;
    let mut carried = offset;
    let mut sum = 0.0;
    for t in part_bounds(piece.t0, piece.t1, STEPS).collect::<Vec<_>>().windows(2) {
        let (from, to) = (place(piece, t[0]), place(piece, t[1]));
        let next = carried_on(carried, from, to);
        let step = (to.0 + next) - (from.0 + carried);
        sum += step.dot((from.1 + to.1).normalized().expect("a short step"));
        carried = next;
    }
    sum
}

#[test]
fn a_profile_beside_a_long_spline_has_the_volume_of_the_way_of_its_centroid() {
    let offset = Vec3::new(0.9, -0.6, 0.0);
    let corners = [(-0.4, -0.3), (0.4, -0.3), (0.4, 0.3), (-0.4, 0.3)];
    let beside = polygon(&corners.map(|(x, y)| offset + Vec3::new(x, y, 0.0)));
    for (spline_name, points) in long_splines() {
        let piece = spline(&points, false, Some(Vec3::Z));
        let exact = 0.48 * travelled(&piece, offset);
        let (volume, ..) = sweep(&beside, &path(vec![piece], false)).expect("clear of itself");
        assert!(
            (volume - exact).abs() < 1e-6 * exact,
            "along the {spline_name}: {volume} against {exact}"
        );
    }
}

#[test]
fn a_long_spline_in_a_plane_is_swept_in_the_frame_of_its_plane() {
    // A hook in the plane y = 0 that turns by more than half a turn, and one that turns by three quarters.
    let hooks = [
        vec![(0.0, 0.0), (0.0, 10.0), (5.0, 15.0), (10.0, 10.0), (10.0, 0.0)],
        vec![
            (0.0, 0.0),
            (0.0, 10.0),
            (6.0, 16.0),
            (12.0, 10.0),
            (8.0, 5.0),
            (3.5, 7.0),
        ],
    ];
    for hook in hooks {
        let points: Vec<Vec3> = hook.iter().map(|&(x, z)| Vec3::new(x, 0.0, z)).collect();
        for direction in [None, Some(Vec3::Y)] {
            let mut path = path(vec![spline(&points, false, Some(Vec3::Z))], false);
            path.directions = vec![direction];
            for (profile_name, profile, area, _) in profiles() {
                let (volume, ..) = sweep(&profile, &path).unwrap_or_else(|e| panic!("{profile_name}: {e:?}"));
                assert_volume(volume, area * length(&path));
            }
        }
    }
}

/// Closed splines through the origin: a wavy ring in space, and an eight that passes over itself.
fn closed_splines() -> [(&'static str, Vec<Vec3>); 2] {
    let round = |n: u32, at: &dyn Fn(f64) -> Vec3| -> Vec<Vec3> {
        let points: Vec<Vec3> = (0..n).map(|k| at(TAU * f64::from(k) / f64::from(n))).collect();
        points.iter().map(|&p| p - points[0]).collect()
    };
    [
        (
            "ring",
            round(8, &|a| Vec3::new(9.0 * cos(a), 2.0 * sin(2.0 * a), 9.0 * sin(a))),
        ),
        (
            "eight",
            round(12, &|a| Vec3::new(14.0 * cos(a), 2.0 * sin(a), 8.0 * sin(2.0 * a))),
        ),
    ]
}

#[test]
fn a_profile_around_a_closed_spline_meets_itself_at_its_start_alone() {
    for (spline_name, points) in closed_splines() {
        // The closed spline by the least twist that brings the profile back, and by a whole turn on top.
        let round = path(vec![spline(&points, true, None)], true);
        let length = length(&round);
        let tangent = round.chain.pieces()[0]
            .curve
            .derivative(0.0)
            .normalized()
            .expect("regular");
        for turns in [0.0, 1.0] {
            let mut path = round.clone();
            path.twist = TAU * turns / length;
            let path = path.frames_closed().expect("a spline has a motion");
            for (profile_name, profile, area, _) in profiles() {
                let (volume, _, surfaces) =
                    sweep(&profile, &path).unwrap_or_else(|e| panic!("{profile_name} around the {spline_name}: {e:?}"));
                assert_volume(volume, area * length * tangent.z.abs());
                assert_eq!(surfaces.len(), profile.segments.len(), "no caps");
            }
        }
    }
}

#[test]
fn a_square_that_comes_back_turned_by_a_quarter_runs_four_times_around_a_closed_spline_as_one_face() {
    let [.., (_, square, area, _)] = profiles();
    for (spline_name, points) in closed_splines() {
        // Turned so that it leaves its start across the plane of the profile, which a quarter turn maps onto itself.
        let leaves = spline(&points, true, None).curve.derivative(0.0).normalized();
        let upright = Transform::from_turn_between(Vec3::ZERO, leaves.expect("regular"), Vec3::Z, None);
        let points: Vec<Vec3> = points.iter().map(|&p| upright.apply_point(p)).collect();
        let mut path = path(vec![spline(&points, true, None)], true);
        let length = length(&path);
        path.twist = FRAC_PI_2 / length;
        // With the least twist on top that brings the frame itself back.
        let path = path.frames_closed().expect("a spline has a motion");
        let (volume, _, surfaces) = sweep(&square, &path).unwrap_or_else(|e| panic!("around the {spline_name}: {e:?}"));
        assert_volume(volume, area * length);
        assert_eq!(surfaces.len(), 1, "around the {spline_name}");
    }
}

#[test]
fn a_spline_joined_to_lines_and_arcs_is_swept_as_one_path() {
    // Up a line, around a quarter of a circle, along a spline that turns far, and on along a line.
    let bend = arc(Vec3::new(4.0, 0.0, 10.0), Vec3::Y, Vec3::new(0.0, 0.0, 10.0), FRAC_PI_2);
    let from = Vec3::new(4.0, 0.0, 14.0);
    let points = [
        from,
        Vec3::new(12.0, 3.0, 13.0),
        Vec3::new(16.0, 8.0, 4.0),
        Vec3::new(8.0, 12.0, -2.0),
        Vec3::new(-2.0, 10.0, 2.0),
        Vec3::new(-6.0, 14.0, 10.0),
    ];
    let middle = spline(&points, false, Some(Vec3::X));
    let end = middle.curve.eval(1.0);
    let ahead = middle.curve.derivative(1.0).normalized().expect("regular");
    let path = path(
        vec![
            straight(Vec3::ZERO, Vec3::new(0.0, 0.0, 10.0)),
            bend,
            middle,
            straight(end, end + ahead * 9.0),
        ],
        false,
    );
    for (profile_name, profile, area, boundary) in profiles() {
        let (volume, surface, surfaces) = sweep(&profile, &path).unwrap_or_else(|e| panic!("{profile_name}: {e:?}"));
        assert_volume(volume, area * length(&path));
        assert_volume(surface, boundary * length(&path) + 2.0 * area);
        assert_eq!(surfaces.len(), 4 * profile.segments.len() + 2);
    }
}

#[test]
fn a_spline_that_crosses_or_nearly_touches_itself_is_refused_for_every_profile() {
    // A loop whose two legs cross where the second one passes at the height `over`.
    let looped = |over: f64| {
        vec![
            Vec3::ZERO,
            Vec3::new(0.0, 0.0, 10.0),
            Vec3::new(4.0, 0.5 * over, 18.0),
            Vec3::new(10.0, 0.7 * over, 14.0),
            Vec3::new(6.0, 0.9 * over, 8.0),
            Vec3::new(-8.0, over, 7.0),
        ]
    };
    for (profile_name, profile, ..) in profiles() {
        for over in [0.0, 0.8] {
            let path = path(vec![spline(&looped(over), false, Some(Vec3::Z))], false);
            assert_eq!(
                sweep(&profile, &path).err(),
                Some(SweepError::MeetsItself(0, 0)),
                "a {profile_name} that passes {over} over itself"
            );
        }
        let path = path(vec![spline(&looped(3.0), false, Some(Vec3::Z))], false);
        assert!(
            sweep(&profile, &path).is_ok(),
            "a {profile_name} that passes 3 over itself"
        );
    }
}

#[test]
fn an_end_that_runs_into_the_side_of_its_own_path_is_refused() {
    // A spline that comes back at its shank from the side and ends `short` of the line its points there lie on, from
    // which it bends away by about 0.4.
    let back = |short: f64| {
        let points = [
            Vec3::ZERO,
            Vec3::new(0.0, 0.0, 14.0),
            Vec3::new(6.0, 0.0, 21.0),
            Vec3::new(13.0, 0.0, 15.0),
            Vec3::new(9.0, 0.0, 9.0),
            Vec3::new(short, 0.0, 8.5),
        ];
        path(vec![spline(&points, false, Some(Vec3::Z))], false)
    };
    for (profile_name, profile, ..) in profiles() {
        assert_eq!(
            sweep(&profile, &back(0.0)).err(),
            Some(SweepError::MeetsItself(0, 0)),
            "a {profile_name}"
        );
        assert!(sweep(&profile, &back(2.0)).is_ok(), "a {profile_name}");
    }
}

#[test]
fn a_segment_that_comes_back_to_the_one_before_it_is_refused_with_both() {
    // Up a line, and by a spline that goes on from it back through it, or past it at the height `over`.
    let back = |over: f64| {
        let from = Vec3::new(0.0, 0.0, 12.0);
        let points = [
            from,
            Vec3::new(4.0, 0.4 * over, 18.0),
            Vec3::new(10.0, 0.6 * over, 13.0),
            Vec3::new(5.0, 0.9 * over, 7.0),
            Vec3::new(-6.0, over, 6.0),
        ];
        let curve = spline(&points, false, Some(Vec3::Z));
        path(vec![straight(Vec3::ZERO, from), curve], false)
    };
    for (profile_name, profile, ..) in profiles() {
        assert_eq!(
            sweep(&profile, &back(0.5)).err(),
            Some(SweepError::MeetsItself(0, 1)),
            "a {profile_name}"
        );
        assert!(sweep(&profile, &back(3.0)).is_ok(), "a {profile_name}");
    }
}

#[test]
fn an_arc_that_comes_round_to_the_line_before_it_is_refused_with_both() {
    let round = |angle: f64| {
        let joint = Vec3::new(0.0, 0.0, 9.0);
        path(
            vec![
                straight(Vec3::ZERO, joint),
                arc(Vec3::new(3.0, 0.0, 9.0), Vec3::Y, joint, angle),
            ],
            false,
        )
    };
    for (profile_name, profile, ..) in profiles() {
        assert_eq!(
            sweep(&profile, &round(1.9 * PI)).err(),
            Some(SweepError::MeetsItself(0, 1)),
            "a {profile_name}"
        );
        assert!(sweep(&profile, &round(1.45 * PI)).is_ok(), "a {profile_name}");
    }
}

#[test]
fn a_profile_that_reaches_the_axis_of_a_bend_goes_on_into_a_spline() {
    // A square with an edge on the axis of the first bend, which all its sections share.
    let side = polygon(&[
        Vec3::new(-1.0, -1.0, 0.0),
        Vec3::new(1.0, -1.0, 0.0),
        Vec3::new(1.0, 1.0, 0.0),
        Vec3::new(-1.0, 1.0, 0.0),
    ]);
    let bend = arc(Vec3::X, Vec3::Y, Vec3::ZERO, FRAC_PI_2);
    let from = Vec3::new(1.0, 0.0, 1.0);
    let points = [
        from,
        Vec3::new(8.0, 1.0, 2.0),
        Vec3::new(13.0, 4.0, 8.0),
        Vec3::new(8.0, 7.0, 15.0),
        Vec3::new(0.0, 5.0, 13.0),
    ];
    let path = path(vec![bend, spline(&points, false, Some(Vec3::X))], false);
    let (volume, ..) = sweep(&side, &path).expect("clear of itself");
    assert_volume(volume, 4.0 * length(&path));
}

#[test]
fn a_spline_on_its_way_to_a_cusp_is_swept_until_the_profile_folds_on_it() {
    let [.., (_, square, area, _)] = profiles();
    let (corner, side) = (1.0, sqrt(0.5));
    // The curve in the plane has a cusp in its middle; the nearer its height brings it to that, the shorter the turn,
    // whose curvature is 800 / (3 · height²).
    let heights = std::iter::successors(Some(100.0), |height| Some(height * 0.6)).take(60);
    let (mut swept, mut folded) = (0, 0);
    for height in heights {
        let bend = 800.0 / (3.0 * height * height);
        let points = [
            Vec3::ZERO,
            Vec3::new(100.0, 100.0, height),
            Vec3::new(0.0, 100.0, -height),
            Vec3::new(100.0, 0.0, 0.0),
        ];
        let leaves = points[1].normalized().expect("not zero");
        let upright = Transform::from_turn_between(Vec3::ZERO, leaves, Vec3::Z, None);
        let curve = NurbsCurve::bezier(points.map(|p| upright.apply_point(p)).to_vec());
        let piece = ChainPiece::new(Curve::Nurbs(Arc::new(curve.expect("regular"))), 0.0, 1.0, false);
        let path = path(vec![piece], false);
        match sweep(&square, &path) {
            Ok((volume, ..)) => {
                assert!(bend * side < 1.0, "height {height}");
                assert_volume(volume, area * length(&path));
                swept += 1;
            }
            Err(SweepError::Folds(0)) => {
                assert!(bend * corner > 1.0, "height {height}");
                folded += 1;
            }
            Err(error) => panic!("height {height}: {error:?}"),
        }
    }
    assert!(swept > 2 && folded > 50, "{swept} swept, {folded} folded");
}

#[test]
fn a_straight_spline_that_runs_back_on_itself_is_refused() {
    let along = |place: [f64; 3], aside: f64| -> Vec<Vec3> {
        let points = place.iter().enumerate();
        points.map(|(k, &z)| Vec3::new(aside * k as f64, 0.0, z)).collect()
    };
    // Exactly on a line there is no such curve: it would have no tangent where it turns.
    assert!(NurbsCurve::bezier(along([0.0, 10.0, -30.0], 0.0)).is_err());
    // As far beside the line as the linear resolution does not tell; back by some of the way, all of it and more.
    for last in [6.0, 0.0, -30.0] {
        for from in [0.0, 6.0] {
            let points = along([from, from + 10.0, from + last], 1e-9);
            let curve = NurbsCurve::interpolating(&centripetal_nodes(&points), &points, CubicEnds::Open([None, None]));
            let curve = Curve::Nurbs(Arc::new(curve.expect("regular")));
            let mut pieces = vec![ChainPiece::new(curve, 0.0, 1.0, false)];
            if from > 0.0 {
                pieces.insert(0, straight(Vec3::ZERO, points[0]));
            }
            let index = u32::try_from(pieces.len()).expect("few") - 1;
            let free = path(pieces, false);
            let mut planar = free.clone();
            planar.directions.fill(Some(Vec3::Y));
            // About the path, and to one side and the other of it, where it could swing round the end.
            for aside in [0.0, 2.0, -2.0] {
                let profile = circle(Vec3::X * aside, 0.5, Direction::Along);
                for path in [&free, &planar] {
                    let result = sweep(&profile, path).map(|(volume, ..)| volume);
                    assert_eq!(
                        result,
                        Err(SweepError::Folds(index)),
                        "back to {last}, {aside} beside it"
                    );
                }
            }
        }
    }
}

/// The sections of a convex polygon `outline` in the ground plane at places along the path `path`, which starts at the
/// origin, so close to each other that it neither goes on by more than `step` nor turns by more than 3° between them:
/// carried by the frame that does not turn about the path, around a closed one with the least twist that brings the
/// frame back.
fn sections(path: &SweepPath, outline: &[Vec3], step: f64) -> Vec<Vec<Vec3>> {
    let mut places = Vec::new();
    for piece in path.chain.pieces() {
        let first = place(piece, piece.t0);
        places.push(first);
        // The places still to reach, the next one last; halves are put in where the way to the next one is too far.
        let mut open: Vec<f64> = part_bounds(piece.t0, piece.t1, 64).skip(1).collect();
        open.reverse();
        let (mut t, mut from) = (piece.t0, first);
        while let Some(&next) = open.last() {
            let to = place(piece, next);
            if from.0.dist(to.0) < step && from.1.dot(to.1) > cos(PI / 60.0) {
                places.push(to);
                open.pop();
                (t, from) = (next, to);
            } else {
                open.push(0.5 * (t + next));
            }
        }
    }
    // Two pieces have the place of their joint in common.
    places.dedup_by(|b, a| a.0.dist(b.0) < 1e-9);
    let mut spokes = vec![(places[0].1.any_perpendicular(), 0.0)];
    for (k, pair) in places.windows(2).enumerate() {
        let (spoke, passed) = spokes[k];
        spokes.push((carried_on(spoke, pair[0], pair[1]), passed + pair[0].0.dist(pair[1].0)));
    }
    let ((first, _), (last, length)) = (spokes[0], spokes[spokes.len() - 1]);
    let tangent = places[0].1;
    let twist = if path.chain.is_closed() {
        last.angle_about(first, tangent) / length
    } else {
        0.0
    };
    let axes = |spoke: Vec3, tangent: Vec3| [spoke, tangent.cross(spoke), tangent];
    let local: Vec<[f64; 3]> = outline
        .iter()
        .map(|&corner| axes(first, tangent).map(|axis| axis.dot(corner)))
        .collect();
    places
        .iter()
        .zip(&spokes)
        .map(|(&(point, tangent), &(spoke, passed))| {
            let [x, y, z] = axes(spoke, tangent);
            let (sin, cos) = (sin(twist * passed), cos(twist * passed));
            let (x, y) = (x * cos + y * sin, y * cos - x * sin);
            let corner = |l: &[f64; 3]| point + x * l[0] + y * l[1] + z * l[2];
            local.iter().map(corner).collect()
        })
        .collect()
}

/// Whether two convex polygons in space cut each other: an edge of one passes through the other.
fn cut(a: &[Vec3], b: &[Vec3]) -> bool {
    let passes = |a: &[Vec3], b: &[Vec3]| {
        let normal = (b[1] - b[0]).cross(b[2] - b[1]);
        (0..a.len()).any(|k| {
            let (p, q) = (a[k], a[(k + 1) % a.len()]);
            let (from, to) = ((p - b[0]).dot(normal), (q - b[0]).dot(normal));
            (from > 0.0) != (to > 0.0) && {
                let x = p + (q - p) * (from / (from - to));
                (0..b.len()).all(|i| (b[(i + 1) % b.len()] - b[i]).cross(x - b[i]).dot(normal) >= 0.0)
            }
        })
    };
    passes(a, b) || passes(b, a)
}

/// Whether the outline, scaled by `scale`, meets itself along the path: two of its sections cut each other, where it
/// comes back to itself as where it folds in a bend.
fn meets(path: &SweepPath, outline: &[Vec3], scale: f64) -> bool {
    let outline: Vec<Vec3> = outline.iter().map(|&p| p * scale).collect();
    let reach = outline.iter().map(|p| p.length()).fold(0.0, f64::max);
    let sections = sections(path, &outline, 0.1 * reach);
    let middles: Vec<Vec3> = sections
        .iter()
        .map(|s| s.iter().fold(Vec3::ZERO, |sum, &p| sum + p) * (1.0 / s.len() as f64))
        .collect();
    // Around a closed path the last section is the first one again.
    let last = sections.len() - usize::from(path.chain.is_closed());
    (0..last).any(|j| (0..j).any(|i| middles[i].dist(middles[j]) < 2.0 * reach && cut(&sections[i], &sections[j])))
}

/// Sweeps a square or a circle about the path along a random one, a spline in space, open, closed or behind a line,
/// that leaves the plane of the profile at up to 50° to its normal. The sweep has the volume of its length if the path
/// keeps clear of itself, and is refused if it does not, both told from sections cut as polygons.
///
/// # Returns
/// Whether there is a sweep.
fn sweep_along_a_random_path(case: u64) -> bool {
    /// The share by which the polygons may miss where the profile meets itself.
    const MARGIN: f64 = 0.03;
    let mut random = SplitMix64::new(case);
    let half = random.between(0.2, 0.5);
    let (profile, outline, area) = if random.below(3) == 0 {
        let corners = (0..24).map(|k| TAU * f64::from(k) / 24.0);
        let outline: Vec<Vec3> = corners.map(|a| Vec3::new(cos(a), sin(a), 0.0) * half).collect();
        (circle(Vec3::ZERO, half, Direction::Along), outline, PI * half * half)
    } else {
        let corners = [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)];
        let corners = corners.map(|(x, y)| Vec3::new(x, y, 0.0) * half);
        (polygon(&corners), corners.to_vec(), 4.0 * half * half)
    };
    let kind = random.below(3);
    let from = if kind == 0 { random.between(2.0, 12.0) } else { 0.0 };
    let count = 4 + random.below(7) as usize;
    let mut points = vec![Vec3::Z * from];
    let mut last = Vec3::Z;
    while points.len() < count {
        // On from the last step, turned by less than a right angle and a half, and drawn back to the start.
        let from = points[points.len() - 1];
        let mut within = || random.between(-1.2, 1.2);
        let turn = Vec3::new(within(), within(), within());
        let step = (last * 0.7 + turn - from * 0.05).normalized().expect("not zero");
        if step.dot(last) > -0.3 {
            points.push(from + step * random.between(3.0, 8.0));
            last = step;
        }
    }
    let closed = kind == 1;
    let start = (!closed).then_some(Vec3::Z);
    let leaves = spline(&points, closed, start).curve.derivative(0.0).normalized();
    let mut lean = || random.between(-0.8, 0.8);
    let lean = Vec3::new(lean(), lean(), 1.0).normalized().expect("not zero");
    let turn = Transform::from_turn_between(Vec3::ZERO, leaves.expect("regular"), lean, None);
    let points: Vec<Vec3> = points.iter().map(|&p| turn.apply_point(p)).collect();
    let curve = spline(&points, closed, start.map(|_| lean));
    let pieces = if kind == 0 {
        vec![straight(Vec3::ZERO, points[0]), curve]
    } else {
        vec![curve]
    };
    let path = path(pieces, closed).frames_closed().expect("a spline has a motion");

    let mut world = World::new();
    let sheet = sheet(&mut world, std::slice::from_ref(&profile));
    match world.sweep(sheet, &path, name(Token::Body, 2), by_cell) {
        Ok(solid) => {
            let solid = world.body(solid);
            let volume = solid.mass_properties(1e-6).expect("converges").volume;
            let expected = area * length(&path) * lean.z;
            assert!(
                (volume - expected).abs() < 1e-6 * expected,
                "{case}: {volume} against {expected}"
            );
            assert!(!meets(&path, &outline, 1.0 - MARGIN), "{case}: swept through itself");
            true
        }
        Err(error @ (SweepError::Folds(_) | SweepError::MeetsItself(..))) => {
            assert!(
                meets(&path, &outline, 1.0 + MARGIN),
                "{case}: {error:?} though it keeps clear"
            );
            false
        }
        Err(error) => panic!("{case}: {error:?}"),
    }
}

#[test]
fn a_sweep_along_a_random_path_has_its_volume_or_the_path_brings_the_profile_back_to_itself() {
    let swept = (0..100).filter(|&case| sweep_along_a_random_path(case)).count();
    assert!((40..90).contains(&swept), "{swept} of 100 swept");
}

/// Sweeps along the paths from `PATHS_FROM` up to `PATHS_TO` and names every one that fails.
#[test]
#[ignore = "a long run after a change of the sweep, not one of every build"]
fn many_random_paths_are_swept_or_refused_rightly() {
    let number = |name: &str| std::env::var(name).ok()?.parse::<u64>().ok();
    let (from, to) = (number("PATHS_FROM").unwrap_or(0), number("PATHS_TO").unwrap_or(1000));
    let (mut swept, mut failed) = (0, Vec::new());
    for case in from..to {
        match std::panic::catch_unwind(|| sweep_along_a_random_path(case)) {
            Ok(there) => swept += usize::from(there),
            Err(_) => failed.push(case),
        }
    }
    println!("{swept} of {} swept, {} failed", to - from, failed.len());
    assert!(failed.is_empty(), "{failed:?}");
}

#[test]
fn the_ends_of_a_square_bar_along_a_spline_are_rounded_with_every_radius() {
    let points = [
        Vec3::ZERO,
        Vec3::new(1.0, -0.5, 10.0),
        Vec3::new(0.0, -2.0, 20.0),
        Vec3::new(3.0, -1.0, 30.0),
    ];
    let path = path(vec![spline(&points, false, Some(Vec3::Z))], false);
    let whole = 4.0 * length(&path);
    let square = polygon(&[
        Vec3::new(-1.0, -1.0, 0.0),
        Vec3::new(1.0, -1.0, 0.0),
        Vec3::new(1.0, 1.0, 0.0),
        Vec3::new(-1.0, 1.0, 0.0),
    ]);
    let mut bar = World::new();
    let profile = sheet(&mut bar, std::slice::from_ref(&square));
    let solid = bar.sweep(profile, &path, name(Token::Body, 2), by_cell).expect("swept");
    bar.remove_body(profile);
    name_edges_and_vertices(&mut bar);
    for r in [0.05, 0.1, 0.15, 0.2, 0.25, 0.3, 0.35, 0.4, 0.45, 0.5] {
        // What the rounds take from the end of a straight bar. The square lies evenly about the path, so a bend
        // changes that only in the second order of half its side over the radius of curvature, at least 16.
        let straight = 2.0 * r * r * (4.0 - PI) - 4.0 * r * r * r * (5.0 / 3.0 - FRAC_PI_2);
        let bent = straight / (16.0 * 16.0);
        for end in [points[0], points[3]] {
            let what = format!("r = {r} at {end:?}");
            let mut world = bar.clone();
            let is_at_the_end = |f: &FaceRef<'_>| f.edges().all(|e| e.vertices().all(|v| v.point().dist(end) < 2.0));
            let cap = world.body(solid).faces().find(is_at_the_end).expect("a cap");
            let rim: Vec<_> = cap.edges().map(|e| e.id()).collect();
            fillet(&mut world, solid, &[(rim, r)]).unwrap_or_else(|why| panic!("{what}: {why:?}"));
            name_edges_and_vertices(&mut world);
            assert_eq!(world.deep_check(None), vec![], "{what}");
            let rounded = world.body(solid);
            let volume = rounded.mass_properties(1e-10).expect("converges").volume;
            let taken = whole - volume;
            assert!((taken - straight).abs() <= bent, "{what}: {taken} against {straight}");
            // At its last point the spline has no curvature. There both rounds cross each long edge less than 10⁻³ mm
            // apart, and one corner holds both crossings.
            if end == points[3] {
                let counts = [
                    rounded.faces().count(),
                    rounded.edges().count(),
                    rounded.vertices().count(),
                ];
                assert_eq!(counts, [10, 20, 12], "{what}");
            }
        }
    }
}
