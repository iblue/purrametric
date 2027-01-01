//! Tests of the meowNURBS solver.

use std::f64::consts::{PI, TAU};
use std::sync::Arc;

use pm_geometry::{Circle, Cylinder, ExtrusionSurface, Frame, KnotVector, Line, Line2, NurbsCurve, Plane};

use super::border::Border;
use super::spanned_tests::filled;
use super::spline_ls::Grid;
use super::support::Loops2;
use super::*;

/// An edge of a line from a to b, without a face beside.
fn segment(a: Vec3, b: Vec3) -> MeowEdge {
    let d = b - a;
    MeowEdge {
        curve: Curve::Line(Line::new(a, d.normalize())),
        t0: 0.0,
        t1: d.len(),
        kind: MeowEdgeKind::Chosen { beside: None },
    }
}

/// The pieces of one chain over the edges in order, each along its curve, all at `continuity`.
fn chain(n: usize, continuity: Continuity) -> Vec<FillEdge> {
    (0..n)
        .map(|edge| FillEdge {
            edge,
            forward: true,
            continuity,
            joins: true,
            joint_tolerance: LINEAR_RESOLUTION,
        })
        .collect()
}

/// One chain of segments, each from the first to the second point of its pair, held in position.
fn segments(pairs: &[(Vec3, Vec3)]) -> (MeowSource, Vec<FillEdge>) {
    let src = MeowSource {
        edges: pairs.iter().map(|&(a, b)| segment(a, b)).collect(),
    };
    (src, chain(pairs.len(), Continuity::G0))
}

/// The closed polygon through `points` as one chain.
fn polygon(points: &[Vec3]) -> (MeowSource, Vec<FillEdge>) {
    let pairs: Vec<(Vec3, Vec3)> = (0..points.len())
        .map(|i| (points[i], points[(i + 1) % points.len()]))
        .collect();
    segments(&pairs)
}

/// The points of a surface on an n × n net over its knot range.
fn net(s: &NurbsSurface, n: usize) -> Vec<Vec3> {
    let r = s.knot_range();
    (0..=n)
        .flat_map(|i| {
            (0..=n).map(move |j| {
                let (u, v) = (i as f64 / n as f64, j as f64 / n as f64);
                s.eval(r.min.x + (r.max.x - r.min.x) * u, r.min.y + (r.max.y - r.min.y) * v)
            })
        })
        .collect()
}

/// The five sides bound either a notch or a roof. Only the notch turns away
/// from the interior. Both directions and both spatial scales give the same rule.
#[test]
fn the_turn_of_a_position_fill_is_relative_to_the_interior() {
    const SCALES: [f64; 2] = [1., 100.];
    for scale in SCALES {
        for (height, reflex) in [(1., true), (3., false)] {
            let mut rim = [
                Vec3::ZERO,
                Vec3::new(2., 0., 0.),
                Vec3::new(2., 2., 0.),
                Vec3::new(1., height, 0.),
                Vec3::new(0., 2., 0.),
            ]
            .map(|p| p * scale);
            for _ in 0..2 {
                let (src, chain) = polygon(&rim);
                let loops = [chain];
                let s = Setup::new(&src, &loops).expect("a planar polygon");
                assert_eq!(s.turns_outward(), reflex);
                let fill = meow_fill(&src, &loops, &Guides::NONE).expect("planar fill");
                assert!(fill.deviation <= fill.tolerance);
                assert!(net(&fill.surface, 8).iter().all(|p| p.z.abs() <= LINEAR_RESOLUTION));
                rim.reverse();
            }
        }
    }
}

/// The first Edge lies on the x axis. The neighbouring plane rises one unit
/// per four along y. Its slope is required in the middle, clear of the two
/// corners where the next Edge leaves that plane.
#[test]
fn the_height_of_a_notched_fill_takes_both_slopes_from_the_held_plane() {
    const WIDTH: f64 = 10.;
    const RISE: f64 = 0.25;
    let (mut src, mut rim) = polygon(&[
        Vec3::ZERO,
        Vec3::X * WIDTH,
        Vec3::new(WIDTH, WIDTH, 0.),
        Vec3::new(WIDTH / 2., WIDTH / 2., 0.),
        Vec3::Y * WIDTH,
    ]);
    let normal = Vec3::new(0., -RISE, 1.).normalize();
    src.edges[0].kind = MeowEdgeKind::Chosen {
        beside: Some(MeowBeside {
            face: 0,
            surface: Surface::Plane(Plane::new(
                Frame::new(Vec3::ZERO, normal, Vec3::X).expect("orthogonal axes"),
            )),
            outward: true,
            pcurve: PCurve::Line2(Line2::new(v2(0., 0.), v2(1., 0.))),
            along: false,
            tol: LINEAR_RESOLUTION,
        }),
    };
    for order in [Continuity::G1, Continuity::G2, Continuity::G3] {
        rim[0].continuity = order;
        let loops = [rim.clone()];
        let setup = Setup::new(&src, &loops).expect("a projected chain");
        assert!(setup.turns_outward());
        let fill = refine(&setup, &Guides::NONE, POSITION_ROUNDS, true).expect("a height graph");
        let p = Vec3::X * (WIDTH / 2.);
        let uv = setup.dm.at(p);
        let d = fill.surface.derivatives(uv.x, uv.y, 2);
        assert!((d.at(0, 0) - p).length() <= fill.tolerance);
        let n = d.at(1, 0).cross(d.at(0, 1)).normalize();
        assert!(n.cross(normal).length() < Policy::DEFAULT.g1_tol, "{order:?}: {n:?}");
    }
}

#[test]
fn a_square_of_lines_held_in_position_is_filled_flat() {
    let p = [
        Vec3::new(0.0, 0.0, 0.0),
        Vec3::new(10.0, 0.0, 0.0),
        Vec3::new(10.0, 10.0, 0.0),
        Vec3::new(0.0, 10.0, 0.0),
    ];
    let src = MeowSource {
        edges: (0..4).map(|k| segment(p[k], p[(k + 1) % 4])).collect(),
    };
    let fill = meow_fill(&src, &[chain(4, Continuity::G0)], &Guides::NONE).expect("a fill");
    assert!(fill.deviation <= fill.tolerance, "off its edges by {}", fill.deviation);
    for q in net(&fill.surface, 8) {
        assert!(q.z.abs() < 1e-6, "the fill leaves the plane at {q:?}");
    }
}

#[test]
fn a_square_of_bounded_curves_is_filled_without_evaluating_them_beyond_their_ends() {
    // Each side a NURBS line over [0, 1], which may not be evaluated beyond its ends: the direction of a piece at
    // its ends comes from inside its range.
    let p = [
        Vec3::new(0.0, 0.0, 0.0),
        Vec3::new(10.0, 0.0, 0.0),
        Vec3::new(10.0, 10.0, 0.0),
        Vec3::new(0.0, 10.0, 0.0),
    ];
    let side = |a: Vec3, b: Vec3| {
        let knots = Arc::new(KnotVector::new(1, vec![0.0, 0.0, 1.0, 1.0], false).expect("knots"));
        MeowEdge {
            curve: Curve::Nurbs(Arc::new(
                NurbsCurve::new(knots, vec![a, b], Vec::new()).expect("a segment"),
            )),
            t0: 0.0,
            t1: 1.0,
            kind: MeowEdgeKind::Chosen { beside: None },
        }
    };
    let src = MeowSource {
        edges: (0..4).map(|k| side(p[k], p[(k + 1) % 4])).collect(),
    };
    let fill = meow_fill(&src, &[chain(4, Continuity::G0)], &Guides::NONE).expect("a fill");
    assert!(fill.deviation <= fill.tolerance, "off its edges by {}", fill.deviation);
    for q in net(&fill.surface, 8) {
        assert!(q.z.abs() < 1e-6, "the fill leaves the plane at {q:?}");
    }
}

#[test]
fn a_circle_held_in_position_is_filled_flat() {
    let frame = Frame::new(Vec3::new(1.0, 2.0, 3.0), Vec3::Z, Vec3::X).expect("not parallel");
    let src = MeowSource {
        edges: vec![MeowEdge {
            curve: Curve::Circle(Circle::new(frame, 10.0)),
            t0: 0.0,
            t1: TAU,
            kind: MeowEdgeKind::Chosen { beside: None },
        }],
    };
    let fill = meow_fill(&src, &[chain(1, Continuity::G0)], &Guides::NONE).expect("a fill");
    assert!(fill.deviation < 1e-3, "off its edge by {}", fill.deviation);
    for q in net(&fill.surface, 8) {
        assert!((q.z - 3.0).abs() < 1e-6, "the fill leaves the plane at {q:?}");
    }
}

/// The open end of a tube, held to its wall in slope: a cylinder of `radius` about z from z = −2 `radius` to its rim at
/// z = 0, facing outward. Its loop runs along the rim against the circle (the face lies below the rim, to the left seen
/// from outside).
pub(super) fn tube_rim(radius: f64) -> (MeowSource, Vec<FillEdge>) {
    let height = 2.0 * radius;
    let frame = Frame::new(Vec3::new(0.0, 0.0, -height), Vec3::Z, Vec3::X).expect("not parallel");
    let rim = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    let src = MeowSource {
        edges: vec![MeowEdge {
            curve: Curve::Circle(Circle::new(rim, radius)),
            t0: 0.0,
            t1: TAU,
            kind: MeowEdgeKind::Chosen {
                beside: Some(MeowBeside {
                    face: 0,
                    surface: Surface::Cylinder(Cylinder::new(frame, radius)),
                    outward: true,
                    pcurve: PCurve::Line2(Line2::new(v2(0.0, height), v2(1.0, 0.0))),
                    along: false,
                    tol: LINEAR_RESOLUTION,
                }),
            },
        }],
    };
    (src, chain(1, Continuity::G1))
}

#[test]
fn the_tangent_cap_of_a_tube_is_a_dome() {
    let radius = 10.0;
    let fill = filled(&tube_rim(radius));
    assert!(fill.deviation < 1e-2, "off its edge by {}", fill.deviation);
    let top = net(&fill.surface, 16)
        .into_iter()
        .filter(|q| q.x * q.x + q.y * q.y < 1.0)
        .fold(0.0, |m: f64, q| m.max(q.z));
    assert!(top > 0.5 * radius && top < 1.5 * radius, "the dome's top at {top}");
}

/// A line from `a` to `b` on the ground, the face beside it a plane of the ground at its left.
fn segment_on_the_ground(a: Vec3, b: Vec3) -> MeowEdge {
    let d = (b - a).normalize();
    MeowEdge {
        kind: MeowEdgeKind::Chosen {
            beside: Some(MeowBeside {
                face: 0,
                surface: Surface::Plane(Plane::new(
                    Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel"),
                )),
                outward: true,
                pcurve: PCurve::Line2(Line2::new(v2(a.x, a.y), v2(d.x, d.y))),
                along: true,
                tol: LINEAR_RESOLUTION,
            }),
        },
        ..segment(a, b)
    }
}

#[test]
fn a_chain_that_lies_on_itself_has_no_domain_at_any_continuity() {
    // A line and the same line back: over every plane it holds, the chain encloses nothing. Without a face beside it
    // is folded by every plane it could be filled over; with a face beside the plane of that face shows it as a flat
    // polygon that touches itself and crosses nothing, which holds no fill either.
    let (a, b) = (Vec3::new(0.0, 0.0, 0.0), Vec3::new(30.0, 0.0, 0.0));
    let held = |continuity| {
        let src = MeowSource {
            edges: vec![segment_on_the_ground(a, b), segment_on_the_ground(b, a)],
        };
        meow_fill(&src, &[chain(2, continuity)], &Guides::NONE).err()
    };
    for continuity in [Continuity::G0, Continuity::G1, Continuity::G2, Continuity::G3] {
        assert_eq!(held(continuity), Some(MeowFailure::NoDomain), "{continuity:?}");
    }
}

#[test]
fn a_fill_turned_over_is_seen_to_fold() {
    let p = 3;
    let grid = Grid::new(p, (0.0, 1.0), (0.0, 1.0), 8, 6);
    let poly = Loops2::new(vec![vec![v2(0.0, 0.0), v2(1.0, 0.0), v2(1.0, 1.0), v2(0.0, 1.0)]]);
    // (a spline's coefficients of u and of u², from its knots: the mean of each coefficient's p inner knots, and of
    // their products in pairs)
    let lin = |k: &[f64], i: usize| (1..=p).map(|m| k[i + m]).sum::<f64>() / p as f64;
    let sq = |k: &[f64], i: usize| {
        (1..=p)
            .flat_map(|a| (a + 1..=p).map(move |b| (a, b)))
            .map(|(a, b)| k[i + a] * k[i + b])
            .sum::<f64>()
            / (p * (p - 1) / 2) as f64
    };
    // x = u − t u², y = v over the unit square: over itself from u = 1 / 2t on
    let sheet = |t: f64| {
        let mut x = vec![0.0; grid.unknowns()];
        for iu in 0..grid.cu {
            for iv in 0..grid.cv {
                x[grid.idx(iu, iv, 0)] = lin(&grid.ku, iu) - t * sq(&grid.ku, iu);
                x[grid.idx(iu, iv, 1)] = lin(&grid.kv, iv);
            }
        }
        x
    };
    assert!(!folds(&grid, &sheet(0.0), &poly));
    assert!(!folds(&grid, &sheet(0.45), &poly));
    assert!(folds(&grid, &sheet(1.0), &poly));
    assert!(folds(&grid, &sheet(4.0), &poly));
}

/// The highest point of the fill of a flat square of side `size` held in position, with a guide `h` above its
/// middle from one side to the other, drawn by `strength`.
fn guided_square(size: f64, h: f64, strength: f64) -> f64 {
    let a = 0.5 * size;
    let p = [
        Vec3::new(-a, -a, 0.0),
        Vec3::new(a, -a, 0.0),
        Vec3::new(a, a, 0.0),
        Vec3::new(-a, a, 0.0),
    ];
    let src = MeowSource {
        edges: (0..4).map(|k| segment(p[k], p[(k + 1) % 4])).collect(),
    };
    let guide = segment(Vec3::new(-a, 0.0, h), Vec3::new(a, 0.0, h));
    let curves = [GuideCurve {
        curve: guide.curve,
        t0: guide.t0,
        t1: guide.t1,
    }];
    let guides = Guides {
        curves: &curves,
        strength,
    };
    let fill = meow_fill(&src, &[chain(4, Continuity::G0)], &guides).expect("a fill");
    net(&fill.surface, 32).iter().fold(0.0, |m: f64, q| m.max(q.z))
}

#[test]
fn a_fill_is_drawn_toward_its_guides_loosely() {
    // at one half: about half of the way up, at any size (the weight goes with the fill's size)
    let h = guided_square(60.0, 6.0, 0.5);
    assert!(h > 2.6 && h < 3.5, "half way to {h}");
    let big = guided_square(200.0, 20.0, 0.5);
    assert!((big / 20.0 - h / 6.0).abs() < 0.02, "{big} of 20 against {h} of 6");
    // more strength, nearer
    let (low, high) = (guided_square(60.0, 6.0, 0.25), guided_square(60.0, 6.0, 0.75));
    assert!(low > 1.0 && low < 1.8 && high > 4.5 && high < 5.5, "{low} {high}");
    // no strength: flat
    assert!(guided_square(60.0, 6.0, 0.0).abs() < 1e-6);
}

#[test]
fn a_knot_line_takes_the_place_of_the_nearest_uniform_knot() {
    let (p, mult) = (5, 3);
    let grid = Grid::new(p, (0.0, 10.0), (0.0, 4.0), 10, 4).with_lines(&[3.2], &[], mult);
    // u: the uniform knot 3 gives way to three knots at 3.2, the spans about it stay about as long
    let inner: Vec<f64> = grid.ku[p + 1..grid.ku.len() - p - 1].to_vec();
    assert_eq!(inner, vec![1.0, 2.0, 3.2, 3.2, 3.2, 4.0, 5.0, 6.0, 7.0, 8.0, 9.0]);
    assert_eq!((grid.cu, grid.cv), (10 + p + mult - 1, 4 + p));
    // v: no line, as `new` made it
    assert_eq!(grid.kv, Grid::new(p, (0.0, 10.0), (0.0, 4.0), 10, 4).kv);
    // a NURBS of the kernel takes the knots: the curvature stays continuous across the line
    assert!(KnotVector::new(p, grid.ku.clone(), false).is_ok());
}

#[test]
fn knot_lines_closer_than_the_spans_come_in_addition_and_leave_the_knots_farther_away() {
    let inner = |grid: &Grid| grid.ku[6..grid.ku.len() - 6].to_vec();
    let with = |spans: usize, lines: &[f64]| {
        inner(&Grid::new(5, (0.0, spans as f64), (0.0, 4.0), spans, 4).with_lines(lines, &[], 1))
    };
    // three lines in one span: the knots at its two ends give way, the next ones stay
    assert_eq!(with(6, &[2.25, 2.5, 2.75]), vec![1.0, 2.25, 2.5, 2.75, 4.0, 5.0]);
    // more lines than knots
    assert_eq!(with(2, &[0.5, 1.25, 1.75]), vec![0.5, 1.25, 1.75]);
    // round a closed axis too
    let grid = Grid::closed_u(5, (0.0, 6.0), (0.0, 4.0), 6, 4).with_lines(&[2.25, 2.5, 2.75], &[], 1);
    assert_eq!(grid.range_knots(0), [0.0, 1.0, 2.25, 2.5, 2.75, 4.0, 5.0, 6.0]);
}

/// A sheet between a straight side and one that waves up and down in `arcs` arcs of 60 degrees and 4 mm radius, each
/// tangent to the next: the curvature jumps at every joint, which lie closer together than the spans of the first grid.
fn waved_sheet(arcs: usize) -> (MeowSource, Vec<FillEdge>) {
    const RADIUS: f64 = 4.0;
    let sixth = std::f64::consts::FRAC_PI_3;
    // (an arc of 60 degrees spans its radius)
    let length = arcs as f64 * RADIUS;
    let corner = |x: f64, y: f64, z: f64| Vec3::new(x, y, z);
    let mut edges = Vec::new();
    for k in 0..arcs {
        let up = if k % 2 == 0 { 1.0 } else { -1.0 };
        let middle = Vec3::new(
            (k as f64 + 0.5) * RADIUS,
            -up * RADIUS * pm_numerics::cos(sixth / 2.0),
            0.0,
        );
        // (from the end of the arc to its start as the curve runs, so that an arc bent up is run against it)
        let frame = Frame::new(
            middle,
            Vec3::Z * up,
            Vec3::new(0.5, up * pm_numerics::cos(sixth / 2.0), 0.0),
        );
        edges.push(MeowEdge {
            curve: Curve::Circle(Circle::new(frame.expect("a frame"), RADIUS)),
            t0: 0.0,
            t1: sixth,
            kind: MeowEdgeKind::Chosen { beside: None },
        });
    }
    edges.push(segment(corner(length, 0.0, 0.0), corner(length, 30.0, 10.0)));
    edges.push(segment(corner(length, 30.0, 10.0), corner(0.0, 30.0, 10.0)));
    edges.push(segment(corner(0.0, 30.0, 10.0), corner(0.0, 0.0, 0.0)));
    let mut fills = chain(edges.len(), Continuity::G0);
    fills[..arcs].iter_mut().for_each(|piece| piece.forward = false);
    (MeowSource { edges }, fills)
}

#[test]
fn a_side_with_more_joints_than_the_grid_has_knots_is_filled() {
    let (src, fills) = waved_sheet(24);
    for (a, b) in fills.iter().zip(&fills[1..]) {
        let gap = src
            .curve(a.edge)
            .eval(range(&src, a).1)
            .dist(src.curve(b.edge).eval(range(&src, b).0));
        assert!(gap < LINEAR_RESOLUTION, "the chain is closed, {gap}");
    }
    let fill = meow_fill(&src, &[fills], &Guides::NONE).expect("a fill");
    assert!(
        fill.deviation <= fill.tolerance,
        "{} of {}",
        fill.deviation,
        fill.tolerance
    );
}

#[test]
fn a_grid_takes_the_middle_of_a_halved_interval_as_a_knot() {
    let grid = Grid::new(5, (0.0, 4.0), (0.0, 1.0), 4, 2);
    assert_eq!(grid.within_intervals(1, 2), vec![0.125, 0.375, 0.625, 0.875]);
    let work = grid.solve_work();
    let finer = grid.with_knots(&[1.5], &[]);
    assert_eq!((finer.cu, finer.cv), (10, 7));
    assert_eq!(finer.range_knots(0), [0.0, 1.0, 1.5, 2.0, 3.0, 4.0]);
    // One control point more along u, with the band still across v: more work by as much.
    assert!((finer.solve_work() - work * 10.0 / 9.0).abs() < 1e-9 * work);
}

/// Ends of a grid that ask for nothing.
const NO_ENDS: [Ends; 2] = [[None; 2]; 2];
/// A grid without a joint.
const NO_LINES: [Vec<JointLine>; 2] = [Vec::new(), Vec::new()];

#[test]
fn the_intervals_beside_a_joint_are_as_narrow_as_its_jump_asks_for() {
    let widths = |jump: f64, closed: bool| {
        let grid = if closed {
            Grid::closed_u(5, (0.0, 48.0), (0.0, 16.0), 6, 2)
        } else {
            Grid::new(5, (0.0, 32.0), (0.0, 16.0), 4, 2)
        };
        let line = JointLine { at: 8.0, jump };
        let spans = Spans::new([8.0; 2], &grid, &[vec![line], Vec::new()], NO_ENDS, 1e-4);
        assert_eq!(spans.ends[1], [0.0, 8.0, 16.0], "the other axis stays");
        spans.ends[0].windows(2).map(|w| w[1] - w[0]).collect::<Vec<f64>>()
    };
    // (a jump whose widest interval is `wide`)
    let jump = |wide: f64| 1e-4 / (JOINT_MISS * wide * wide);
    assert!(
        (JointLine {
            at: 0.0,
            jump: jump(3.0)
        }
        .widest(1e-4)
            - 3.0)
            .abs()
            < 1e-12
    );
    assert_eq!(widths(jump(9.0), false), [8.0, 8.0, 8.0, 8.0]);
    assert_eq!(widths(jump(5.0), false), [4.0, 4.0, 4.0, 4.0, 8.0, 8.0]);
    assert_eq!(widths(jump(3.0), false), [4.0, 2.0, 2.0, 2.0, 2.0, 4.0, 8.0, 8.0]);
    assert_eq!(widths(jump(5.0), true), [4.0, 4.0, 4.0, 4.0, 8.0, 8.0, 8.0, 8.0]);
}

#[test]
fn a_span_is_halved_once_for_every_halving_of_an_interval_that_holds_the_place() {
    // three intervals of 8 along u, two of 8 along v
    let first = || Grid::new(5, (0.0, 24.0), (0.0, 16.0), 3, 2);
    let mut spans = Spans::new([8.0; 2], &first(), &NO_LINES, NO_ENDS, 1e-4);
    let interval = |x: f64| spans.interval(0, spans.holding(0, x));
    assert_eq!(
        [0.0, 8.0, 15.0, 24.0].map(interval),
        [(0.0, 8.0), (8.0, 16.0), (8.0, 16.0), (16.0, 24.0)]
    );
    let holds = |x: f64, axis: usize| Miss {
        at: v2(x, x),
        axis,
        by: 2.0,
    };
    assert!(!spans.halve(&[], |_, _| true) && !spans.halve(&[holds(1.0, 0)], |_, _| false));
    assert!(
        spans.halve(&[holds(1.0, 0), holds(3.0, 0)], |axis, interval| (axis, interval)
            == (0, (0.0, 8.0)))
    );
    let at = |spans: &Spans, x: f64, axis: usize| spans.at(v2(x, x), axis);
    assert_eq!([1.0, 5.0, 9.0, 24.0].map(|x| at(&spans, x, 0)), [4.0, 4.0, 8.0, 8.0]);
    // a quarter beside a whole one: that is halved with it
    assert!(spans.halve(&[holds(5.0, 0)], |_, _| true));
    assert_eq!(
        [1.0, 5.0, 9.0, 13.0, 17.0].map(|x| at(&spans, x, 0)),
        [4.0, 2.0, 4.0, 4.0, 8.0]
    );
    assert_eq!(at(&spans, 1.0, 1), 8.0);
    let grid = spans.grid(first());
    assert_eq!(grid.range_knots(0), [0.0, 4.0, 6.0, 8.0, 12.0, 16.0, 24.0]);
    assert_eq!(grid.range_knots(1), [0.0, 8.0, 16.0]);
}

#[test]
fn at_a_bend_the_spans_of_one_axis_are_no_more_than_twice_as_wide_as_those_of_the_other() {
    let first = || Grid::new(5, (0.0, 24.0), (0.0, 16.0), 3, 2);
    let narrowed = |at: Vec2, slight: f64| {
        let bend = BentAt { at, slight };
        let mut spans = Spans::new([8.0; 2], &first(), &NO_LINES, NO_ENDS, 1e-4).with_bends(vec![bend]);
        for _ in 0..3 {
            let miss = Miss { at, axis: 0, by: 2.0 };
            assert!(spans.halve(&[miss], |_, _| true));
        }
        spans
    };
    let widths = |spans: &Spans, at: Vec2| [0, 1].map(|axis| spans.at(at, axis));
    // inside an interval of each axis: spans of 1 along u beside one of 8 along v
    let at = v2(9.5, 5.5);
    let mut spans = narrowed(at, 0.0);
    assert_eq!((widths(&spans, at), spans.uneven()), ([1.0, 8.0], 4.0));
    spans.even();
    assert_eq!((widths(&spans, at), spans.uneven()), ([1.0, 2.0], 0.0));
    // on a knot of an axis the spans on both sides of it count
    let at = v2(9.5, 8.0);
    let mut spans = narrowed(at, 0.0);
    spans.even();
    assert_eq!([7.9, 8.1].map(|v| spans.at(v2(at.x, v), 1)), [2.0; 2]);
    // a bend that stays within the tolerance over a span of 4 need not have a narrower one, and one over 8 none at all
    let at = v2(9.5, 5.5);
    let mut spans = narrowed(at, 4.0);
    assert_eq!(spans.uneven(), 2.0);
    spans.even();
    assert_eq!(widths(&spans, at), [1.0, 4.0]);
    assert_eq!(narrowed(at, 8.0).uneven(), 0.0);
}

#[test]
fn round_a_closed_grid_the_first_and_the_last_interval_are_neighbours() {
    let first = || Grid::closed_u(5, (0.0, 80.0), (0.0, 16.0), 10, 2);
    let mut spans = Spans::new([8.0; 2], &first(), &NO_LINES, NO_ENDS, 1e-4);
    for x in [1.0, 81.0] {
        assert!(spans.halve(
            &[Miss {
                at: v2(x, 0.0),
                axis: 0,
                by: 2.0
            }],
            |_, _| true
        ));
    }
    let widths = [1.0, 3.0, 5.0, 9.0, 73.0, -1.0].map(|x| spans.at(v2(x, 0.0), 0));
    assert_eq!(widths, [2.0, 2.0, 4.0, 8.0, 4.0, 4.0]);
}

#[test]
fn a_curve_is_told_apart_by_the_axis_it_mainly_runs_along() {
    assert_eq!(
        (axis_of(v2(2.0, 1.0)), axis_of(v2(-1.0, 2.0)), axis_of(v2(1.0, 1.0))),
        (0, 1, 1)
    );
}

/// Whether the square of side 10 whose bottom side runs through (5, y) is filled over a rectangle.
fn rectangle_with_a_joint_at(y: f64) -> bool {
    let (src, fills) = polygon(&[
        Vec3::ZERO,
        Vec3::new(5.0, y, 0.0),
        Vec3::new(10.0, 0.0, 0.0),
        Vec3::new(10.0, 10.0, 0.0),
        Vec3::new(0.0, 10.0, 0.0),
    ]);
    let (all, prev, _) = domain::chain_order(&[fills]);
    domain::four_sides(&src, &all, &prev, 1).is_some()
}

#[test]
fn the_sides_of_a_rectangle_run_on_smoothly_through_their_joints() {
    // Straight on, and bent by less than the tolerance of the joint: four corners.
    assert!(rectangle_with_a_joint_at(0.0));
    assert!(rectangle_with_a_joint_at(-1e-10));
    // A bend of 10 degrees is a fifth corner.
    assert!(!rectangle_with_a_joint_at(-0.44));
}

/// The kinks of the chain seen on the plane z = 0.
fn kinks_on_the_ground((src, fills): (MeowSource, Vec<FillEdge>)) -> Vec<Vec2> {
    let (all, prev, _) = domain::chain_order(&[fills]);
    let plane = Domain {
        o: Vec3::ZERO,
        e1: Vec3::X,
        e2: Vec3::Y,
    };
    domain::kinks_of(&src, &all, &prev, &|_, t| plane.direction(t), &|_, v| plane.at(v))
}

#[test]
fn a_kink_is_a_turn_in_space_that_the_plane_does_not_show() {
    // The chain rises by 45 degrees at (10, 0, 0) and runs straight on over the ground there; its other corners show.
    let found = kinks_on_the_ground(polygon(&[
        Vec3::ZERO,
        Vec3::new(10.0, 0.0, 0.0),
        Vec3::new(20.0, 0.0, 10.0),
        Vec3::new(20.0, 10.0, 10.0),
        Vec3::new(0.0, 10.0, 0.0),
    ]));
    assert_eq!(found.len(), 1, "{found:?}");
    assert!((found[0] - Vec2::new(10.0, 0.0)).len() < 1e-9, "{found:?}");
}

#[test]
fn a_gap_between_two_pieces_within_their_tolerance_is_no_kink() {
    // The second piece starts 1e-5 above the end of the first and runs on in its direction.
    let gap = Vec3::new(0.0, 0.0, 1e-5);
    let (a, b, c) = (
        Vec3::new(10.0, 0.0, 0.0),
        Vec3::new(20.0, 0.0, 0.0) + gap,
        Vec3::new(20.0, 10.0, 0.0),
    );
    let d = Vec3::new(0.0, 10.0, 0.0);
    let found = kinks_on_the_ground(segments(&[
        (Vec3::ZERO, a),
        (a + gap, b),
        (b, c),
        (c, d),
        (d, Vec3::ZERO),
    ]));
    assert!(found.is_empty(), "{found:?}");
}

/// The banded system of the tests: size n, half bandwidth b, entries from a fixed sequence, the diagonal dominant so
/// that it is positive definite; as a banded matrix and as dense rows.
fn banded_system(n: usize, b: usize) -> (super::support::Banded, Vec<Vec<f64>>) {
    let mut k = super::support::Banded::new(n, b);
    let mut dense = vec![vec![0.0; n]; n];
    let entry = |i: usize, j: usize| ((i * 7 + j * 13) % 11) as f64 / 11.0 - 0.45;
    for i in 0..n {
        for j in i.saturating_sub(b)..i {
            let v = entry(i, j);
            k.add(i, j, v);
            dense[i][j] += v;
            dense[j][i] += v;
        }
        let d = 2.0 * b as f64 + 1.0 + (i % 3) as f64;
        k.add(i, i, d);
        dense[i][i] += d;
    }
    (k, dense)
}

#[test]
fn a_banded_system_is_solved_for_every_size_and_band() {
    for (n, b) in [(1, 0), (2, 1), (9, 3), (9, 8), (20, 5), (37, 6), (50, 11), (64, 1)] {
        let (mut k, dense) = banded_system(n, b);
        let x: Vec<f64> = (0..n).map(|i| 1.0 + 0.5 * pm_numerics::sin(i as f64)).collect();
        let mut y: Vec<f64> = dense
            .iter()
            .map(|row| row.iter().zip(&x).map(|(a, x)| a * x).sum())
            .collect();
        k.factor().expect("positive definite");
        k.solve(&mut y);
        for (got, want) in y.iter().zip(&x) {
            assert!((got - want).abs() < 1e-12, "n = {n}, b = {b}: {got} against {want}");
        }
    }
}

#[test]
fn a_banded_system_gives_the_entries_it_was_given_and_zero_beyond_the_band() {
    let (k, dense) = banded_system(12, 3);
    for i in 0..12 {
        for j in 0..12 {
            assert_eq!(k.get(i, j), dense[i][j], "({i}, {j})");
        }
    }
}

#[test]
fn a_banded_system_that_is_not_positive_definite_does_not_factor() {
    let mut k = super::support::Banded::new(4, 1);
    for i in 0..4 {
        k.add(i, i, 1.0);
    }
    k.add(1, 0, 2.0);
    assert_eq!(k.factor(), Err(pm_numerics::SolveError::Singular));
}

#[test]
fn a_banded_system_is_solved_as_the_envelope_of_the_numerics_solves_it() {
    let (n, b) = (40, 7);
    let (mut k, dense) = banded_system(n, b);
    let mut envelope = pm_numerics::SymmetricEnvelope::zeros((0..n).map(|i| i.saturating_sub(b)).collect());
    for i in 0..n {
        for j in i.saturating_sub(b)..=i {
            envelope.add(i, j, dense[i][j]);
        }
    }
    let rhs: Vec<f64> = (0..n).map(|i| pm_numerics::cos(i as f64 * 0.3)).collect();
    let reference = envelope
        .cholesky()
        .expect("positive definite")
        .solve(&pm_numerics::Vector::from_values(rhs.clone()));
    let mut y = rhs;
    k.factor().expect("positive definite");
    k.solve(&mut y);
    for (got, want) in y.iter().zip(reference.values()) {
        assert!((got - want).abs() < 1e-13, "{got} against {want}");
    }
}

#[test]
fn a_banded_system_with_entries_of_very_different_size_is_solved() {
    // Two parts that do not touch each other, one 10²⁰ times as stiff as the other: both are determined.
    let mut k = support::Banded::new(4, 1);
    for (i, stiff) in [(0, 1.0), (2, 1e20)] {
        k.add(i, i, 2.0 * stiff);
        k.add(i + 1, i + 1, 2.0 * stiff);
        k.add(i + 1, i, stiff);
    }
    let mut y: Vec<f64> = vec![3.0, 3.0, 3e20, 3e20];
    k.factor().expect("positive definite");
    k.solve(&mut y);
    assert!(y.iter().all(|y| (y - 1.0).abs() < 1e-14), "{y:?}");
    // A pivot that is nothing but the rounding of its entry is none: here the second row is the first one.
    let mut k = support::Banded::new(2, 1);
    k.add(0, 0, 0.1);
    k.add(1, 1, 0.1);
    k.add(1, 0, 0.1);
    assert_eq!(k.factor(), Err(pm_numerics::SolveError::Singular));
}

#[test]
fn the_spans_along_a_strip_do_not_grow_with_how_narrow_it_is() {
    // squares and rectangles not much longer than wide keep square spans
    assert_eq!(side_dims(10.0, 10.0, 16), (16, 16));
    assert_eq!(side_dims(10.0, 6.0, 16), (16, 10));
    assert_eq!(side_dims(6.0, 10.0, 16), (10, 16));
    // from there on as many across as the policy asks for, and always the same along
    for narrow in [3.0, 1.0, 0.1, 1e-3] {
        assert_eq!(side_dims(10.0, narrow, 16), (16, 6));
        assert_eq!(side_dims(narrow, 10.0, 16), (6, 16));
    }
    // a finer first grid is finer both ways
    assert_eq!(side_dims(10.0, 0.1, 32), (32, 12));
}

#[test]
fn the_interval_at_an_end_is_as_narrow_as_that_end_asks_for() {
    let grid = || Grid::new(5, (0.0, 64.0), (0.0, 1.0), 8, 2);
    let widths = |ends: Ends| -> Vec<f64> {
        let spans = Spans::new([8.0, 0.5], &grid(), &NO_LINES, [ends, [None; 2]], 1e-4);
        spans.ends[0].windows(2).map(|w| w[1] - w[0]).collect()
    };
    let even = vec![8.0; 8];
    assert_eq!(widths([None, None]), even);
    assert_eq!(widths([Some(8.0), Some(100.0)]), even, "wide enough as they are");
    assert_eq!(widths([Some(3.0), None])[..4], [2.0, 2.0, 4.0, 8.0]);
    let both = widths([Some(4.0), Some(1.0)]);
    assert_eq!(both[..3], [4.0, 4.0, 8.0]);
    assert_eq!(both[both.len() - 5..], [8.0, 4.0, 2.0, 1.0, 1.0]);
}

/// A strip `length` long and 2 wide between the plane z = 0 and one that stands at 8° to it, held to both beyond
/// position along its long sides and closed by straight ends, which contradict the second plane at both corners. Each
/// end is divided into two Edges `parted` before the second plane.
pub(super) fn strip_between_planes(
    length: f64,
    continuity: Continuity,
    parted: Option<f64>,
) -> (MeowSource, Vec<FillEdge>) {
    let tilt = 8.0_f64.to_radians();
    let beside = |face: usize, origin: Vec3, normal: Vec3, along: bool| {
        let frame = Frame::new(origin, normal, Vec3::X).expect("not parallel");
        Some(MeowBeside {
            face,
            surface: Surface::Plane(Plane::new(frame)),
            outward: true,
            pcurve: PCurve::Line2(Line2::new(v2(0.0, 0.0), v2(1.0, 0.0))),
            along,
            tol: LINEAR_RESOLUTION,
        })
    };
    let far = Vec3::Y * 2.0;
    let mut near_side = segment(Vec3::ZERO, Vec3::X * length);
    near_side.kind = MeowEdgeKind::Chosen {
        beside: beside(0, Vec3::ZERO, Vec3::Z, false),
    };
    let mut far_side = segment(far, far + Vec3::X * length);
    let normal = Vec3::new(0.0, -pm_numerics::sin(tilt), pm_numerics::cos(tilt));
    far_side.kind = MeowEdgeKind::Chosen {
        beside: beside(1, far, normal, true),
    };
    let piece = |edge: usize, forward: bool, continuity: Continuity| FillEdge {
        edge,
        forward,
        continuity,
        joins: true,
        joint_tolerance: LINEAR_RESOLUTION,
    };
    let mut edges = vec![near_side, far_side];
    let mut chain = vec![piece(0, true, continuity)];
    let stops: Vec<f64> = [Some(0.0), parted.map(|gap| 2.0 - gap), Some(2.0)]
        .into_iter()
        .flatten()
        .collect();
    for w in stops.windows(2) {
        edges.push(segment(Vec3::new(length, w[0], 0.0), Vec3::new(length, w[1], 0.0)));
        chain.push(piece(edges.len() - 1, true, Continuity::G0));
    }
    chain.push(piece(1, false, continuity));
    for w in stops.windows(2).rev() {
        edges.push(segment(Vec3::new(0.0, w[0], 0.0), Vec3::new(0.0, w[1], 0.0)));
        chain.push(piece(edges.len() - 1, false, Continuity::G0));
    }
    (MeowSource { edges }, chain)
}

#[test]
fn a_strip_has_few_points_and_does_not_swing_beside_its_ends() {
    for (length, continuity) in [50.0, 200.0, 800.0]
        .into_iter()
        .flat_map(|length| [(length, Continuity::G1), (length, Continuity::G2)])
    {
        let fill = filled(&strip_between_planes(length, continuity, None));
        let s = &fill.surface;
        let along = s.points().len() / 11;
        assert!((21..=29).contains(&along), "{length} long: {along} points along it");
        // the curvature along the strip goes from its value at the end to 0 and does not come back
        let r = s.knot_range();
        let curvature = |x: f64| {
            let d = s.derivatives(r.min.x + x, r.min.y + 0.95 * (r.max.y - r.min.y), 2);
            let f = d.fundamental_forms().expect("regular");
            f.l / f.e
        };
        let values: Vec<f64> = (0..=400)
            .map(|i| curvature(40.0_f64.min(0.5 * length) * i as f64 / 400.0))
            .collect();
        let largest = values.iter().fold(0.0_f64, |m, k| m.max(k.abs()));
        let mut turns = 0;
        for w in values.windows(3) {
            let (rise, fall) = (w[1] - w[0], w[2] - w[1]);
            turns += usize::from(rise * fall < 0.0 && rise.abs().max(fall.abs()) > 1e-3 * largest);
        }
        assert!(turns <= 2, "{length} long: the curvature along it turns {turns} times");
        // across it the curvature near the end keeps to the values it has far from it, but for a hundredth
        let across = |x: f64, y: f64| {
            let d = s.derivatives(r.min.x + x, r.min.y + y * (r.max.y - r.min.y), 2);
            let f = d.fundamental_forms().expect("regular");
            f.n / f.g
        };
        let far = (0..=20).map(|j| across(0.5 * length, f64::from(j) / 20.0));
        let (least, most) = far.fold((f64::MAX, f64::MIN), |(a, b), k| (a.min(k), b.max(k)));
        // and the sides give way over no more than two widths, however long the strip is
        for i in 1..=200 {
            let x = 0.1 * f64::from(i);
            for j in 0..=20 {
                let k = across(x, f64::from(j) / 20.0);
                let over = (least - k).max(k - most);
                assert!(
                    over < 0.01 * (most - least),
                    "{length} long, {continuity:?}: {k} at {x}, {j}"
                );
            }
            let normal = s.derivatives(r.min.x + x, r.max.y, 1);
            let normal = normal.at(1, 0).cross(normal.at(0, 1)).normalize();
            let tilt = 8.0_f64.to_radians();
            let off = normal.cross(Vec3::new(0.0, -pm_numerics::sin(tilt), pm_numerics::cos(tilt)));
            assert!(
                x < 4.0 || off.len() < 0.1_f64.to_radians(),
                "{length} long, {continuity:?}: {} off the plane at {x}",
                off.len()
            );
        }
    }
}

#[test]
fn a_strip_gives_way_alike_where_a_vertex_divides_its_short_sides() {
    for continuity in [Continuity::G1, Continuity::G2] {
        let whole = filled(&strip_between_planes(50.0, continuity, None)).surface;
        let r = whole.knot_range();
        for gap in [1.0, 0.5, 0.2, 0.017] {
            let parted = filled(&strip_between_planes(50.0, continuity, Some(gap))).surface;
            for i in 0..=100 {
                let x = r.min.x + 0.1 * f64::from(i);
                let [a, b] = [&whole, &parted].map(|s| {
                    let d = s.derivatives(x, r.max.y, 1);
                    d.at(1, 0).cross(d.at(0, 1)).normalize()
                });
                let turned = a.cross(b).len();
                assert!(
                    turned < 0.1_f64.to_radians(),
                    "{continuity:?}, a vertex {gap} before the corner: turned by {turned} at {x}"
                );
            }
        }
    }
}

/// A flat strip 2 wide between straight lines, whose far side bends out by `by` within a length of 2 about its middle.
fn strip_with_a_bend(length: f64, by: f64) -> MeowFill {
    let bend = |x: f64| {
        let t = 1.0 - (x - 0.5 * length) * (x - 0.5 * length);
        if t > 0.0 { by * t * t * t * t } else { 0.0 }
    };
    // (a cubic through its own values at its Greville points, far narrower than the bend)
    let (degree, n) = (3, 40 * length as usize);
    let mut knots = vec![0.0; degree + 1];
    knots.extend((1..n).map(|i| length * i as f64 / n as f64));
    knots.extend(vec![length; degree + 1]);
    let points = (0..n + degree)
        .map(|i| {
            let x = knots[i + 1..=i + degree].iter().sum::<f64>() / degree as f64;
            Vec3::new(x, 2.0 + bend(x), 0.0)
        })
        .collect();
    let knots = Arc::new(KnotVector::new(degree, knots, false).expect("rising knots"));
    let far = pm_geometry::NurbsCurve::new(knots, points, Vec::new()).expect("a curve");
    let end = Vec3::X * length;
    let mut far_side = segment(Vec3::ZERO, end);
    (far_side.curve, far_side.t0, far_side.t1) = (Curve::Nurbs(Arc::new(far)), 0.0, length);
    let src = MeowSource {
        edges: vec![
            segment(Vec3::ZERO, end),
            segment(end, end + Vec3::Y * 2.0),
            far_side,
            segment(Vec3::ZERO, Vec3::Y * 2.0),
        ],
    };
    let chain = [(0, true), (1, true), (2, false), (3, false)].map(|(edge, forward)| FillEdge {
        edge,
        forward,
        continuity: Continuity::G0,
        joins: true,
        joint_tolerance: LINEAR_RESOLUTION,
    });
    meow_fill(&src, &[chain.to_vec()], &Guides::NONE).expect("a strip")
}

#[test]
fn a_strip_is_refined_where_its_side_bends_and_only_there() {
    // the narrowest interval of the bend, 2 long, and the intervals of the first grid beside it
    for (length, by, first) in [
        (50.0, 0.3, 3.125),
        (50.0, 0.05, 3.125),
        (200.0, 0.3, 12.5),
        (200.0, 0.05, 12.5),
    ] {
        let fill = strip_with_a_bend(length, by);
        assert!(fill.deviation <= fill.tolerance);
        let s = &fill.surface;
        let r = s.knot_range();
        let mut ends: Vec<f64> = s.u_knots().knots().to_vec();
        ends.retain(|x| (r.min.x..=r.max.x).contains(x));
        ends.dedup();
        assert!(
            ends.len() <= 60,
            "{length} long, bent by {by}: {} intervals",
            ends.len() - 1
        );
        for w in ends.windows(2) {
            let (width, middle) = (w[1] - w[0], 0.5 * (w[0] + w[1]) - r.min.x);
            // (graded away from the bend an interval is no wider than its distance from it, nor much narrower)
            let away = (middle - 0.5 * length).abs() - 1.0;
            let beside_an_end = middle.min(length - middle) < 2.0 * first;
            assert!(
                beside_an_end || width >= 0.99 * first.min(away / 8.0),
                "{length} long, bent by {by}: {width} wide, {away} from the bend"
            );
        }
    }
}

/// A side held with the curvature of the extrusion that ends there, whose profile is a cubic with a knot in its middle:
/// the rate of its curvature jumps there, which no spline with its knots elsewhere follows. The two sides beside it
/// leave it along the extrusion, so nothing at the corners contradicts; all three others are segments.
fn beside_an_extrusion() -> (MeowSource, Vec<FillEdge>) {
    const LENGTH: f64 = 24.0;
    let knots = [vec![0.0; 4], vec![0.5], vec![1.0; 4]].concat();
    let knots = Arc::new(KnotVector::new(3, knots, false).expect("knots"));
    let points =
        [(20.0, 0.0), (20.0, 8.0), (19.5, 18.0), (14.0, 26.0), (12.0, 32.0)].map(|(y, z)| Vec3::new(0.0, y, z));
    let profile = Curve::Nurbs(Arc::new(
        NurbsCurve::new(knots, points.to_vec(), Vec::new()).expect("a profile"),
    ));
    let [from, .., to] = points;
    let out = Vec3::X * LENGTH;
    let held = MeowEdge {
        curve: profile.clone(),
        t0: 0.0,
        t1: 1.0,
        kind: MeowEdgeKind::Chosen {
            beside: Some(MeowBeside {
                face: 0,
                surface: Surface::Extrusion(Arc::new(ExtrusionSurface::new(profile, -Vec3::X))),
                outward: true,
                pcurve: PCurve::Line2(Line2::new(v2(0.0, 0.0), v2(1.0, 0.0))),
                along: false,
                tol: LINEAR_RESOLUTION,
            }),
        },
    };
    let src = MeowSource {
        edges: vec![
            held,
            segment(to, to + out),
            segment(to + out, from + out),
            segment(from + out, from),
        ],
    };
    let mut pieces = chain(4, Continuity::G0);
    pieces[0].continuity = Continuity::G2;
    (src, pieces)
}

#[test]
fn narrow_intervals_at_a_corner_do_not_turn_the_fill_out_of_the_plane_of_its_sides() {
    const HALVINGS: usize = 8;
    let (src, pieces) = beside_an_extrusion();
    let loops = [pieces];
    let s = Setup::new(&src, &loops).expect("a rectangle");
    assert!(matches!(s.over, Over::Rectangle(_)));
    let (nu, nv) = s.dims(s.first_spans());
    let base = s.base((nu, nv));
    let first = || s.first_grid(nu, nv, &[], &[], None);
    let mut spans = Spans::new(base, &first(), &s.joint_lines(base), s.ends(base), s.tol);
    // at the start of the held side it and the side beside it span the plane across Y
    let start = src.edges[0].curve.eval(0.0);
    let mut turned = Vec::new();
    for _ in 0..=HALVINGS {
        let grid = spans.grid(first());
        let out = s
            .solve(&grid, &spans, &Guides::NONE, POSITION_ROUNDS, false)
            .expect("a fill");
        let [(u0, u1), (v0, v1)] = grid.rectangle();
        let off = |q: &Vec2| (grid.point(&out.x, &grid.at(*q, 0), 0, 0) + s.dm.o - start).len();
        let corner = [v2(u0, v0), v2(u1, v0), v2(u1, v1), v2(u0, v1)]
            .into_iter()
            .min_by(|a, b| off(a).total_cmp(&off(b)))
            .expect("four corners");
        let at = grid.at(corner, 1);
        let normal = grid
            .point(&out.x, &at, 1, 0)
            .cross(grid.point(&out.x, &at, 0, 1))
            .normalize();
        turned.push(normal.cross(Vec3::Y).len().to_degrees());
        let missed = [0, 1].map(|axis| Miss {
            at: corner,
            axis,
            by: 2.0,
        });
        assert!(spans.halve(&missed, |_, _| true));
    }
    assert!(
        turned.windows(2).all(|angles| angles[1] < angles[0]),
        "degrees out of the plane, by halvings: {turned:?}"
    );
}

#[test]
fn an_interval_misses_by_itself_unless_a_worse_one_spreads_to_it() {
    // a miss of 100 spreads 80, 64, 51.2 ... to either side
    assert_eq!(
        own_misses(&[52.0, 20.0, 70.0, 100.0, 81.0, 0.0, 2.0], false),
        [true, false, false, true, true, false, false]
    );
    // equal ones do not hold each other back, none where nothing misses
    assert_eq!(own_misses(&[5.0, 5.0], false), [true, true]);
    assert_eq!(own_misses(&[0.0, 0.0], true), [false, false]);
    assert!(own_misses(&[], false).is_empty());
    // round a closed row the first one spreads to the last one, not along a row with ends
    let row = [100.0, 0.0, 0.0, 0.0, 0.0, 0.0, 50.0];
    assert!(own_misses(&row, false)[6] && !own_misses(&row, true)[6]);
}

#[test]
fn every_interval_along_an_edge_has_its_samples() {
    // three intervals of 8, the first and the last quartered beside their ends
    let first = Grid::new(5, (0.0, 24.0), (0.0, 16.0), 3, 2);
    let ends = [[Some(2.0); 2], [None; 2]];
    let spans = Spans::new([8.0; 2], &first, &NO_LINES, ends, 1e-4);
    assert_eq!(spans.ends[0], [0.0, 2.0, 4.0, 8.0, 16.0, 20.0, 22.0, 24.0]);
    let src = MeowSource {
        edges: vec![segment(Vec3::ZERO, Vec3::X * 24.0)],
    };
    // (there and back, so that the chain is closed)
    let chain = [true, false].map(|forward| FillEdge {
        edge: 0,
        forward,
        continuity: Continuity::G0,
        joins: true,
        joint_tolerance: LINEAR_RESOLUTION,
    });
    let closed = Closed::new(&src, &chain, &[1, 0]);
    let (samples, _, _, shares) = samples_of(&src, &chain[..1], &closed, &|_, t| v2(t, 0.0), &spans);
    let held = |from: f64, to: f64| samples.iter().filter(|s| from <= s.uv.x && s.uv.x < to).count();
    let per_interval: Vec<usize> = spans.ends[0].windows(2).map(|w| held(w[0], w[1])).collect();
    assert!(per_interval.iter().all(|&count| count >= 3), "{per_interval:?}");
    // the shares are the lengths the samples stand for
    let even = 24.0 / shares.iter().sum::<f64>();
    for (i, w) in samples.windows(2).enumerate() {
        assert!((w[1].uv.x - w[0].uv.x - even * shares[i]).abs() < 1e-9, "sample {i}");
    }
}

/// A field of control points on `grid` whose coordinates differ from point to point (each distinct control point once).
fn uneven_field(grid: &Grid) -> Vec<f64> {
    (0..grid.unknowns())
        .map(|i| pm_numerics::sin(1.7 * i as f64) + 0.01 * i as f64)
        .collect()
}

#[test]
fn a_band_grid_sums_to_one_and_runs_on_across_its_seam() {
    let (p, period) = (5, 2.0);
    let grid = Grid::closed_u(p, (0.3, 0.3 + period), (0.0, 1.0), 8, 4);
    assert_eq!((grid.functions_u(), grid.cu, grid.cv), (8, 8 + p, 4 + p));
    assert_eq!(grid.rectangle(), [(0.3, 2.3), (0.0, 1.0)]);
    let ones = vec![1.0; grid.unknowns()];
    let x = uneven_field(&grid);
    for u in [0.3, 0.31, 1.0, 2.29, 2.3, 5.0, -1.4] {
        let at = grid.at(v2(u, 0.4), 2);
        assert!(
            (grid.point(&ones, &at, 0, 0) - Vec3::new(1.0, 1.0, 1.0)).len() < 1e-12,
            "at {u}"
        );
        // one period on, the same point and derivatives
        let on = grid.at(v2(u + period, 0.4), 2);
        for (a, b) in [(0, 0), (1, 0), (2, 0), (1, 1)] {
            let (here, there) = (grid.point(&x, &at, a, b), grid.point(&x, &on, a, b));
            assert!((here - there).len() < 1e-9 * (1.0 + here.len()), "at {u}: {a}, {b}");
        }
    }
    // either side of the start of the period the field and its derivatives agree
    let (before, after) = (grid.at(v2(0.3 - 1e-9, 0.6), 3), grid.at(v2(0.3 + 1e-9, 0.6), 3));
    for a in 0..=3 {
        let (l, r) = (grid.point(&x, &before, a, 0), grid.point(&x, &after, a, 0));
        assert!(
            (l - r).len() < 1e-5 * (1.0 + l.len()),
            "the derivative {a} across the seam: {l:?} and {r:?}"
        );
    }
}

#[test]
fn the_unknowns_of_a_band_keep_its_neighbours_within_the_band_of_its_system() {
    let (p, n) = (5, 9);
    let grid = Grid::closed_u(p, (0.0, 1.0), (0.0, 1.0), n, 3);
    // every distinct control point once
    let mut seen: Vec<usize> = (0..n)
        .flat_map(|i| (0..grid.cv).map(move |j| (i, j)))
        .map(|(i, j)| grid.at_scalar(i, j))
        .collect();
    seen.sort_unstable();
    assert_eq!(seen, (0..grid.scalar_count()).collect::<Vec<_>>());
    // the functions of a cell, round the seam as well, within the half bandwidth
    for cell in 0..n {
        for i in 0..=p {
            for k in 0..=p {
                for (j, l) in [(0, grid.cv - 1), (grid.cv - 1, 0), (1, 2)] {
                    let (a, b) = (grid.at_scalar(cell + i, j), grid.at_scalar(cell + k, l));
                    assert!(a.abs_diff(b) <= grid.scalar_band(), "cell {cell}: {i}, {k}");
                }
            }
        }
    }
    // the function n is the function 0 again
    assert_eq!(grid.at_scalar(n, 1), grid.at_scalar(0, 1));
}

#[test]
fn knot_lines_and_halvings_of_a_band_keep_its_knots_periodic() {
    let p = 5;
    let grid = Grid::closed_u(p, (1.0, 11.0), (0.0, 2.0), 10, 4)
        .with_lines(&[13.2, 4.5], &[], p - 2)
        .with_knots(&[17.25], &[]);
    let l = 10.0;
    let n = grid.functions_u();
    for j in 0..grid.ku.len() - n {
        assert!(
            (grid.ku[j + n] - grid.ku[j] - l).abs() < 1e-12,
            "the knot {j} and the one a period on"
        );
    }
    let base = grid.range_knots(0);
    assert_eq!((base[0], base[base.len() - 1]), (1.0, 11.0));
    // the lines at 3.2 and 4.5 of the period, the halving at 7.25
    for x in [3.2, 4.5, 7.25] {
        assert!(base.iter().any(|&k| (k - x).abs() < 1e-12), "{x} in {base:?}");
    }
    assert!(KnotVector::new(p, base.to_vec(), true).is_ok());
}

/// The edges of a ring between a circle of `ra` at the height 0 and one of `rb` at `height`, both about z, and its
/// two chains, each with the fill on its left about the outward side of the ring's wall.
pub(super) fn ring_of_circles(ra: f64, rb: f64, height: f64) -> (MeowSource, Vec<Vec<FillEdge>>) {
    let circle = |r: f64, z: f64| MeowEdge {
        curve: Curve::Circle(Circle::new(
            Frame::new(Vec3::new(0.0, 0.0, z), Vec3::Z, Vec3::X).expect("not parallel"),
            r,
        )),
        t0: 0.0,
        t1: TAU,
        kind: MeowEdgeKind::Chosen { beside: None },
    };
    let src = MeowSource {
        edges: vec![circle(ra, 0.0), circle(rb, height)],
    };
    let piece = |edge: usize, forward: bool| FillEdge {
        edge,
        forward,
        continuity: Continuity::G0,
        joins: true,
        joint_tolerance: LINEAR_RESOLUTION,
    };
    (src, vec![vec![piece(0, true)], vec![piece(1, false)]])
}

#[test]
fn a_place_on_a_side_of_the_domain_is_the_point_of_the_boundary_there() {
    // four corners, one side of two pieces and one of an arc; and a ring, whose sides close over a period. The sides of
    // the rectangle and of the ring each piece lies on: the axis, and at which end of the other one
    let corners = [(0.0, 0.0), (30.0, 0.0), (30.0, 20.0), (0.0, 20.0)].map(|(x, y)| Vec3::new(x, y, 0.0));
    let half = Vec3::new(12.0, 0.0, 0.0);
    let (mut src, chain) = segments(&[
        (corners[0], half),
        (half, corners[1]),
        (corners[1], corners[2]),
        (corners[2], corners[3]),
        (corners[3], corners[0]),
    ]);
    src.edges[2] = MeowEdge {
        curve: Curve::Circle(Circle::new(
            Frame::new(Vec3::new(30.0, 10.0, 0.0), Vec3::X, -Vec3::Y).expect("not parallel"),
            10.0,
        )),
        t0: 0.0,
        t1: PI,
        kind: MeowEdgeKind::Chosen { beside: None },
    };
    let (ring, loops) = ring_of_circles(10.0, 7.0, 20.0);
    for (name, src, loops, pieces) in [
        (
            "a rectangle",
            &src,
            vec![chain],
            [(0, 0), (0, 0), (1, 1), (0, 1), (1, 0)].to_vec(),
        ),
        ("a band", &ring, loops, vec![(0, 0), (0, 1)]),
    ] {
        let setup = Setup::new(src, &loops).expect("a domain");
        let border = Border::new(&setup).expect("sides");
        let period = match &setup.over {
            Over::Band(band) => band.l,
            Over::Rectangle(_) | Over::Plane => 0.0,
        };
        for (piece, (axis, end)) in pieces.into_iter().enumerate() {
            let edge = setup.chain[piece].edge;
            let (t0, t1) = (src.edges[edge].t0, src.edges[edge].t1);
            for k in 1..20 {
                let t = t0 + (t1 - t0) * f64::from(k) / 20.0;
                let q = setup.uv_at(piece, t);
                let at = if axis == 0 { q.x } else { q.y };
                let point = src.edges[edge].curve.eval(t);
                // (round a ring also a period before)
                for at in [at, at - period] {
                    let off = border.point(axis, end, at).dist(point);
                    assert!(off < 1e-9, "{name}, piece {piece} at {t}, the place {at}: {off}");
                }
            }
        }
    }
}

#[test]
fn a_kink_refines_both_sides_of_the_periodic_seam_once_beyond_the_smooth_band_floor() {
    let (src, loops) = ring_of_circles(10.0, 10.0, 20.0);
    let mut setup = Setup::new(&src, &loops).expect("a band");
    let Over::Band(band) = &setup.over else {
        panic!("a tube stands on its plane");
    };
    let span = 1.5 * band.w / BAND_SPANS_FINEST;
    let grid = setup.first_grid(SPANS_START, SPANS_START, &[], &[], Some(0.0));
    let end = (band.l - span, band.l);
    let start = (0.0, span);
    assert!(!setup.halves(&grid, 0, start));
    setup.kinks.push(v2(0.5 * span, band.w));
    assert!(setup.halves(&grid, 0, start));
    assert!(setup.halves(&grid, 0, end));
    assert!(!setup.halves(&grid, 0, (0.0, 0.5 * span)));
    assert!(!setup.halves(&grid, 0, (2.0 * span, 3.0 * span)));
    assert!(setup.halves(&grid, 1, (0.0, 0.5 * span)));
}

#[test]
fn a_tube_between_two_circles_is_filled_by_its_band() {
    let (src, loops) = ring_of_circles(10.0, 10.0, 20.0);
    let fill = meow_fill(&src, &loops, &Guides::NONE).expect("a band");
    assert!(fill.deviation <= fill.tolerance, "off its edges by {}", fill.deviation);
    assert!(fill.surface.periods().0.is_some(), "the band is closed round the ring");
    assert!(
        fill.outward,
        "the chains run with the band on their left about its normal"
    );
    // its wall about the axis, between the rims, facing outward
    let r = fill.surface.knot_range();
    for (u, v) in [(0.1, 0.5), (0.6, 0.3), (0.95, 0.9)] {
        let (u, v) = (r.min.x + (r.max.x - r.min.x) * u, r.min.y + (r.max.y - r.min.y) * v);
        let d = fill.surface.derivatives(u, v, 1);
        let q = d.at(0, 0);
        let radial = Vec3::new(q.x, q.y, 0.0);
        assert!(
            radial.len() > 5.0 && radial.len() < 10.5 && q.z > -0.1 && q.z < 20.1,
            "{q:?}"
        );
        assert!(
            d.at(1, 0).cross(d.at(0, 1)).dot(radial) > 0.0,
            "the normal at {q:?} points inward"
        );
    }
}

#[test]
fn a_ring_that_stands_on_its_plane_is_filled_by_its_band_and_a_flat_one_over_its_plane() {
    // A cone's wall from a circle of 10 to one of 8 twenty above it: the ring stands on its plane.
    let (src, loops) = ring_of_circles(10.0, 8.0, 20.0);
    let standing = meow_fill(&src, &loops, &Guides::NONE).expect("a band");
    assert!(standing.surface.periods().0.is_some() && standing.outward);
    assert!(
        standing.deviation <= standing.tolerance,
        "off its edges by {}",
        standing.deviation
    );
    // The flat ring between a circle of 10 and one of 5 in one plane, its outer chain first.
    let (src, loops) = ring_of_circles(10.0, 5.0, 0.0);
    let flat = meow_fill(&src, &loops, &Guides::NONE).expect("a fill over the plane");
    assert!(flat.surface.periods().0.is_none(), "trimmed over the plane");
    assert!(flat.deviation <= flat.tolerance, "off its edges by {}", flat.deviation);
}

/// A ring between a circle of `radius` about z at the height 0 and, `height` above it, a square of the half sides
/// `(a, b)` whose corners are rounded with `round`; the circle is chain a, the square chain b, run the other way.
fn ring_of_circle_and_rounded_square(radius: f64, (a, b, round): (f64, f64, f64), height: f64) -> MeowSource {
    let line = |from: Vec3, to: Vec3| {
        let d = to - from;
        MeowEdge {
            curve: Curve::Line(Line::new(from, d * (1.0 / d.len()))),
            t0: 0.0,
            t1: d.len(),
            kind: MeowEdgeKind::Chosen { beside: None },
        }
    };
    let arc = |centre: Vec3, from: f64| MeowEdge {
        curve: Curve::Circle(Circle::new(
            Frame::new(centre, Vec3::Z, Vec3::X).expect("not parallel"),
            round,
        )),
        t0: from,
        t1: from + 0.25 * TAU,
        kind: MeowEdgeKind::Chosen { beside: None },
    };
    let (x, y, z) = (a - round, b - round, height);
    let mut edges = vec![MeowEdge {
        curve: Curve::Circle(Circle::new(
            Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel"),
            radius,
        )),
        t0: 0.0,
        t1: TAU,
        kind: MeowEdgeKind::Chosen { beside: None },
    }];
    edges.extend([
        line(Vec3::new(-x, -b, z), Vec3::new(x, -b, z)),
        arc(Vec3::new(x, -y, z), 0.75 * TAU),
        line(Vec3::new(a, -y, z), Vec3::new(a, y, z)),
        arc(Vec3::new(x, y, z), 0.0),
        line(Vec3::new(x, b, z), Vec3::new(-x, b, z)),
        arc(Vec3::new(-x, y, z), 0.25 * TAU),
        line(Vec3::new(-a, y, z), Vec3::new(-a, -y, z)),
        arc(Vec3::new(-x, -y, z), 0.5 * TAU),
    ]);
    MeowSource { edges }
}

#[test]
fn a_band_keeps_its_spans_round_the_ring_no_shorter_than_its_finest_and_does_not_run_off() {
    // Following the rounds of 3 to the tolerance would take spans round the ring far shorter than the band's width
    // over BAND_SPANS_FINEST; with them the band ran off along the rounds' lines and held a sixth less volume.
    let src = ring_of_circle_and_rounded_square(30.0, (31.0, 30.0, 3.0), 60.0);
    let piece = |edge: usize, forward: bool| FillEdge {
        edge,
        forward,
        continuity: Continuity::G0,
        joins: true,
        joint_tolerance: LINEAR_RESOLUTION,
    };
    let square: Vec<FillEdge> = (1..=8).rev().map(|edge| piece(edge, false)).collect();
    let fill = meow_fill(&src, &[vec![piece(0, true)], square], &Guides::NONE).expect("a band");
    assert!(fill.surface.periods().0.is_some(), "closed round the ring");
    let knots = fill.surface.u_knots().knots();
    let width = 60.0;
    let finest = knots
        .windows(2)
        .map(|k| k[1] - k[0])
        .filter(|&d| d > 1e-9)
        .fold(f64::INFINITY, f64::min);
    assert!(
        finest >= 0.99 * width / BAND_SPANS_FINEST,
        "a span round the ring of {finest}"
    );
    // every point of the band lies between the circle and the square's corners about the axis, and between the two
    let r = fill.surface.knot_range();
    for i in 0..64 {
        for j in 0..=8 {
            let u = r.min.x + (r.max.x - r.min.x) * i as f64 / 64.0;
            let v = r.min.y + (r.max.y - r.min.y) * j as f64 / 8.0;
            let q = fill.surface.derivatives(u, v, 0).at(0, 0);
            let off_axis = Vec3::new(q.x, q.y, 0.0).len();
            assert!(
                off_axis > 25.0 && off_axis < 44.0 && q.z > -0.01 && q.z < 60.01,
                "{q:?}"
            );
        }
    }
}

/// The height z = y³/500 + y²/100 of a sheet along x: at y = 0 the slope is 0, the curvature 1/50 and its rate 3/250.
/// As the control points of a cubic over y in [a, b] at x: the polar form of the height at the ends.
fn cubic_sheet_points(x: f64, a: f64, b: f64) -> Vec<Vec3> {
    let polar = |p: f64, q: f64, r: f64| {
        let z = p * q * r / 500.0 + (p * q + q * r + r * p) / 300.0;
        Vec3::new(x, (p + q + r) / 3.0, z)
    };
    vec![polar(a, a, a), polar(a, a, b), polar(a, b, b), polar(b, b, b)]
}

/// The clamped knots of one span of a degree over [a, b].
fn one_span(degree: usize, a: f64, b: f64) -> Arc<KnotVector> {
    let knots = [vec![a; degree + 1], vec![b; degree + 1]].concat();
    Arc::new(KnotVector::new(degree, knots, false).expect("knots"))
}

/// A face that ends on the end of the knots of its surface: the sheet of [`cubic_sheet_points`] over x in [0, 20] and
/// y in [−10, 0], met at y = 0 with G3 by a fill of the 12 mm beyond, whose other three edges lie on the same sheet
/// continued. The curve of the edge in the parameter plane wanders forty times to and fro across that end, within the
/// tolerance of the edge. The fill continues the sheet and does not ring: its curvature across is that of the sheet.
#[test]
fn a_g3_fill_does_not_ring_beside_a_curve_that_wanders_across_the_end_of_a_surface() {
    const WIDTH: f64 = 20.0;
    const DEPTH: f64 = 12.0;
    const WANDER: f64 = 1e-4;
    let points = [
        cubic_sheet_points(0.0, -10.0, 0.0),
        cubic_sheet_points(WIDTH, -10.0, 0.0),
    ]
    .concat();
    let sheet = NurbsSurface::new(one_span(1, 0.0, WIDTH), one_span(3, -10.0, 0.0), points, Vec::new());
    let spans = 80;
    // Of controls to either side in turn a cubic keeps a third at its knots, at its ends the whole.
    let height = |k: usize| if (2..=spans).contains(&k) { 2.0 } else { 0.5 } * WANDER;
    let breaks: Vec<f64> = (0..=spans).map(|k| WIDTH * k as f64 / spans as f64).collect();
    let knots = [vec![0.0; 3], breaks, vec![WIDTH; 3]].concat();
    let feet = (0..spans + 3)
        .map(|k| {
            let x = (knots[k + 1] + knots[k + 2] + knots[k + 3]) / 3.0;
            Vec2::new(x, if k % 2 == 0 { height(k) } else { -height(k) })
        })
        .collect();
    let knots = Arc::new(KnotVector::new(3, knots, false).expect("knots"));
    let wandering = pm_geometry::Nurbs::new(knots, feet, Vec::new()).expect("a curve");
    let side = |x: f64| MeowEdge {
        curve: Curve::Nurbs(Arc::new(
            NurbsCurve::new(one_span(3, 0.0, DEPTH), cubic_sheet_points(x, 0.0, DEPTH), Vec::new()).expect("a curve"),
        )),
        t0: 0.0,
        t1: DEPTH,
        kind: MeowEdgeKind::Chosen { beside: None },
    };
    let top = cubic_sheet_points(0.0, 0.0, DEPTH)[3];
    let mut held = segment(Vec3::ZERO, Vec3::X * WIDTH);
    held.kind = MeowEdgeKind::Chosen {
        beside: Some(MeowBeside {
            face: 0,
            surface: Surface::Nurbs(Arc::new(sheet.expect("a sheet"))),
            outward: true,
            pcurve: PCurve::Nurbs2(Arc::new(wandering)),
            along: false,
            tol: WANDER,
        }),
    };
    let src = MeowSource {
        edges: vec![held, side(WIDTH), segment(top, top + Vec3::X * WIDTH), side(0.0)],
    };
    let mut rim = chain(4, Continuity::G0);
    rim[0].continuity = Continuity::G3;
    rim[2].forward = false;
    rim[3].forward = false;
    let fill = meow_fill(&src, &[rim], &Guides::NONE).expect("a fill");
    assert!(fill.deviation <= fill.tolerance, "off its edges by {}", fill.deviation);
    let surface = Surface::Nurbs(Arc::new(fill.surface.clone()));
    for y in [0.5, 1.0, 3.0] {
        let slope = 3.0 * y * y / 500.0 + 2.0 * y / 100.0;
        let steep = sqrt(1.0 + slope * slope);
        let curvature = (6.0 * y / 500.0 + 2.0 / 100.0) / (steep * steep * steep);
        for k in 0..=200 {
            let p = Vec3::new(WIDTH * k as f64 / 200.0, y, y * y * y / 500.0 + y * y / 100.0);
            let (near, _) = crate::surface_distance::project(&surface, p, fill.surface.knot_range());
            let d = fill.surface.derivatives(near.x, near.y, 2);
            let across = d
                .parameters_of(Vec3::new(0.0, 1.0, slope).normalize())
                .expect("regular");
            let bend = d.fundamental_forms().expect("regular").normal_curvature(across);
            assert!(
                (bend.abs() - curvature).abs() < 1e-3 * curvature,
                "at {p:?} the curvature is {bend}, that of the sheet {curvature}"
            );
        }
    }
}

/// A side of 30 held with the rate of the curvature of the extrusion that ends there, whose profile has the curvature
/// `bend` and its `rate` at the end. The sides beside it run on with both and then flatten out over 24, so that nothing
/// contradicts; the fourth side is a segment.
fn beside_a_rate(bend: f64, rate: f64) -> (MeowSource, Vec<FillEdge>) {
    const LENGTH: f64 = 24.0;
    const WIDTH: f64 = 30.0;
    let along = Vec3::Y * WIDTH;
    // the profile z = bend x² / 2 + rate x³ / 6 over [−LENGTH, 0] as a cubic, by its polar form
    let polar = |a: f64, b: f64, c: f64| {
        let z = bend * (a * b + b * c + c * a) / 6.0 + rate * a * b * c / 6.0;
        Vec3::new((a + b + c) / 3.0, 0.0, z)
    };
    let end = -LENGTH;
    let profile = [
        polar(end, end, end),
        polar(end, end, 0.0),
        polar(end, 0.0, 0.0),
        polar(0.0, 0.0, 0.0),
    ];
    let profile = Curve::Nurbs(Arc::new(
        NurbsCurve::new(one_span(3, 0.0, 1.0), profile.to_vec(), Vec::new()).expect("a profile"),
    ));
    // of degree 6 over [0, LENGTH]: the first four points have the profile's derivatives, the last three stay level
    let step = LENGTH / 6.0;
    let (second, third) = (
        bend * step * step * 6.0 / 5.0,
        rate * step * step * step * 6.0 * 6.0 / 20.0,
    );
    let level = 3.0 * second + third;
    let heights = [0.0, 0.0, second, level, level, level, level];
    let points = heights
        .into_iter()
        .enumerate()
        .map(|(k, z)| Vec3::new(step * k as f64, 0.0, z));
    let points: Vec<Vec3> = points.collect();
    let side = |by: Vec3| MeowEdge {
        curve: Curve::Nurbs(Arc::new(
            NurbsCurve::new(
                one_span(6, 0.0, 1.0),
                points.iter().map(|p| *p + by).collect(),
                Vec::new(),
            )
            .expect("a side"),
        )),
        t0: 0.0,
        t1: 1.0,
        kind: MeowEdgeKind::Chosen { beside: None },
    };
    let far = points[6];
    let held = MeowEdge {
        kind: MeowEdgeKind::Chosen {
            beside: Some(MeowBeside {
                face: 0,
                surface: Surface::Extrusion(Arc::new(ExtrusionSurface::new(profile, Vec3::Y))),
                outward: true,
                pcurve: PCurve::Line2(Line2::new(v2(1.0, 0.0), v2(0.0, 1.0))),
                along: true,
                tol: LINEAR_RESOLUTION,
            }),
        },
        ..segment(Vec3::ZERO, along)
    };
    let src = MeowSource {
        edges: vec![held, side(along), segment(far + along, far), side(Vec3::ZERO)],
    };
    let mut pieces = chain(4, Continuity::G0);
    pieces[0].continuity = Continuity::G3;
    pieces[3].forward = false;
    (src, pieces)
}

#[test]
fn the_interval_beside_a_side_is_as_narrow_as_its_rate_of_curvature_asks_for_and_no_narrower_than_it_can_tell() {
    // the intervals from the held side to the one opposite, for a curvature of the side and its rate, and the tolerance
    let across = |bend: f64, rate: f64| {
        let (src, pieces) = beside_a_rate(bend, rate);
        let loops = [pieces];
        let s = Setup::new(&src, &loops).expect("a rectangle");
        let fill = refine(&s, &Guides::NONE, POSITION_ROUNDS, false).expect("a fill");
        let mut knots = fill.surface.v_knots().knots().to_vec();
        knots.dedup();
        let widths: Vec<f64> = knots.windows(2).map(|w| w[1] - w[0]).collect();
        (widths, s.tol)
    };
    // the sides beside it run on with the rate, and the fill has it without being asked: even intervals
    for rate in [0.0, 0.001, 0.02] {
        let (widths, _) = across(0.03, rate);
        assert!(
            widths.iter().all(|w| (w - widths[0]).abs() < 1e-9 * widths[0]),
            "rate {rate}: {widths:?}"
        );
    }
    // the curvature would change by its own size within 0.3 mm, and within 0.03 mm
    for rate in [0.1, 1.0] {
        let (widths, tol) = across(0.03, rate);
        let told = pm_numerics::cbrt(6.0 * tol / rate);
        assert!(widths[0] < 0.1 * widths[widths.len() / 2], "rate {rate}: {widths:?}");
        assert!(
            widths[0] > 0.5 * told,
            "rate {rate}: narrower than {told} tells: {widths:?}"
        );
    }
}

#[test]
fn only_what_closes_a_gap_is_an_added_edge() {
    assert!(!MeowEdgeKind::Chosen { beside: None }.is_added());
    assert!(MeowEdgeKind::Rim { beside: None }.is_added());
    assert!(MeowEdgeKind::Line.is_added());
    assert!(MeowEdgeKind::Line.beside().is_none(), "a line runs beside no face");
}

/// A side of 30 held with the rate of the curvature of the plane that ends there: a curvature and a rate of zero. The
/// side beside it runs on along a line and turns into an arc 2 mm from the corner, where its curvature jumps; the other
/// two are segments.
fn beside_no_rate_with_a_jump_at_the_corner() -> (MeowSource, Vec<FillEdge>) {
    const LINE: f64 = 2.0;
    const ARC: f64 = 22.0;
    const TURN: f64 = 1.0;
    let along = Vec3::Y * 30.0;
    let joint = Vec3::X * LINE;
    let arc = Frame::new(joint + Vec3::Z * ARC, -Vec3::Y, -Vec3::Z).expect("orthogonal axes");
    let bend = MeowEdge {
        curve: Curve::Circle(Circle::new(arc, ARC)),
        t0: 0.0,
        t1: TURN,
        kind: MeowEdgeKind::Chosen { beside: None },
    };
    let end = bend.curve.eval(TURN);
    let held = MeowEdge {
        kind: MeowEdgeKind::Chosen {
            beside: Some(MeowBeside {
                face: 0,
                surface: Surface::Plane(Plane::new(Frame::WORLD)),
                outward: true,
                pcurve: PCurve::Line2(Line2::new(v2(0.0, 0.0), v2(0.0, 1.0))),
                along: true,
                tol: LINEAR_RESOLUTION,
            }),
        },
        ..segment(Vec3::ZERO, along)
    };
    let src = MeowSource {
        edges: vec![
            held,
            segment(along, end + along),
            segment(end + along, end),
            bend,
            segment(Vec3::ZERO, joint),
        ],
    };
    let mut pieces = chain(5, Continuity::G0);
    pieces[0].continuity = Continuity::G3;
    pieces[3].forward = false;
    pieces[4].forward = false;
    (src, pieces)
}

#[test]
fn a_side_that_asks_for_no_rate_of_curvature_narrows_no_interval_beside_a_corner_with_a_jump() {
    let (src, pieces) = beside_no_rate_with_a_jump_at_the_corner();
    let loops = [pieces];
    let s = Setup::new(&src, &loops).expect("a rectangle");
    let (nu, nv) = s.dims(s.first_spans());
    let base = s.base((nu, nv));
    let lines = s.joint_lines(base);
    assert_eq!(
        lines.iter().map(Vec::len).sum::<usize>(),
        1,
        "the jump where the line runs into the arc"
    );
    let [us, vs] = lines
        .each_ref()
        .map(|lines| lines.iter().map(|line| line.at).collect::<Vec<f64>>());
    let first = s.first_grid(nu, nv, &us, &vs, None);
    let spans = Spans::new(base, &first, &lines, s.ends(base), s.tol);
    let out = s
        .solve(&spans.grid(first), &spans, &Guides::NONE, POSITION_ROUNDS, false)
        .expect("a fill");
    assert_eq!(out.widest, 0.0);
    assert!(out.missed.is_empty(), "the first grid follows the boundary");
}

#[test]
fn a_grid_whose_fill_is_accepted_comes_before_one_with_narrower_intervals() {
    let accepted_but_wide = rank(0.9, 3.0);
    assert!(accepted_but_wide < rank(1.5, 0.0), "what is accepted comes first");
    assert!(
        rank(0.95, 1.5) < accepted_but_wide,
        "of two accepted ones the narrower interval"
    );
    assert!(rank(0.4, 1.5) < rank(0.95, 1.5), "of two as wide the smaller miss");
    assert!(
        rank(1.2, 5.0) < rank(1.5, 0.0),
        "of two that are not accepted the smaller miss"
    );
}
