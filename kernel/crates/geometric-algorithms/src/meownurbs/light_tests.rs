//! Tests of the light net: the outlines it is taken for, each reason it is refused for, and how far it lies from the
//! refined fill it stands for.

use std::f64::consts::FRAC_PI_2;
use std::sync::Arc;

use pm_geometry::{Circle, Frame, KnotVector, Line, Line2, NurbsCurve};
use pm_numerics::{cos, sin};
use pm_trace::{Counter, Trace, TraceLevel, monotonic_clock};

use super::light::{LIGHT_NODES, is_within};
use super::spanned_tests::{
    at_shares, cubic, edge, in_position, line_arc_line, outline_between, segment, turned_patch,
};
use super::*;

type Outline = (MeowSource, Vec<FillEdge>);

/// The steps each way of the places two fills are compared at.
const STEPS: usize = 12;

/// The largest distance of the points of `one` from `other`, each from its foot there.
fn apart(one: &NurbsSurface, other: &NurbsSurface) -> f64 {
    let r = other.knot_range();
    let places = (0..=STEPS).flat_map(|i| (0..=STEPS).map(move |j| (i, j)));
    let off = |(i, j): (usize, usize)| {
        let point = at_shares(one, i as f64 / STEPS as f64, j as f64 / STEPS as f64);
        let starts = (0..=STEPS).flat_map(|i| (0..=STEPS).map(move |j| (i, j)));
        let from = |(i, j): (usize, usize)| {
            let shares = v2(i as f64 / STEPS as f64, j as f64 / STEPS as f64);
            v2(
                r.min.x + (r.max.x - r.min.x) * shares.x,
                r.min.y + (r.max.y - r.min.y) * shares.y,
            )
        };
        let far = |q: &Vec2| other.eval(q.x, q.y).dist(point);
        let mut q = starts
            .map(from)
            .min_by(|a, b| far(a).total_cmp(&far(b)))
            .expect("places");
        for _ in 0..10 {
            let d = other.derivatives(q.x, q.y, 1);
            let (a, b, rest) = (d.at(1, 0), d.at(0, 1), point - d.at(0, 0));
            let (e, f, g) = (a.dot(a), a.dot(b), b.dot(b));
            let (x, y) = (a.dot(rest), b.dot(rest));
            let step = v2(g * x - f * y, e * y - f * x) * (1.0 / (e * g - f * f));
            q = v2(
                (q.x + step.x).clamp(r.min.x, r.max.x),
                (q.y + step.y).clamp(r.min.y, r.max.y),
            );
        }
        far(&q)
    };
    places.map(off).fold(0.0, f64::max)
}

/// The largest distance of a point of `one` from that of `other` at the same shares of U and V.
fn moved(one: &NurbsSurface, other: &NurbsSurface) -> f64 {
    let steps = 4 * STEPS;
    let shares = move |i: usize| i as f64 / steps as f64;
    let places = (0..=steps).flat_map(|i| (0..=steps).map(move |j| (shares(i), shares(j))));
    let off = |(u, v): (f64, f64)| at_shares(one, u, v).dist(at_shares(other, u, v));
    places.map(off).fold(0.0, f64::max)
}

/// The refined fill of an outline and the light net that takes its place, where one does.
fn both((src, chain): &Outline) -> (MeowFill, Option<MeowFill>) {
    let loops = std::slice::from_ref(chain);
    let s = Setup::new(src, loops).expect("a setup");
    let refined = refined_fill(&s, &Guides::NONE).expect("a fill");
    let light = s.light_net(&refined);
    (refined, light)
}

fn count(fill: &MeowFill) -> usize {
    fill.surface.points().len()
}

/// The profile of [`cut_out`], a curve of degree 5 whose curvature changes all along it.
const PROFILE: [(f64, f64); 6] = [
    (0.0, 0.0),
    (9.0, 1.0),
    (18.0, 0.0),
    (26.0, 7.0),
    (30.0, 16.0),
    (31.0, 30.0),
];

/// How far the profile is carried.
const CARRIED: f64 = 40.0;

/// The middle part of the surface that carries [`PROFILE`] along a line, cut out of it: its sides run along lines of
/// the surface, which goes on beyond each and is what lies beside, held in `continuity`. The space is moved by `moved`.
fn cut_out(continuity: Continuity, moved: &dyn Fn(Vec3) -> Vec3) -> Vec<(MeowEdge, bool, Continuity)> {
    let at = |x: f64, (y, z): (f64, f64)| moved(Vec3::new(x, y, z));
    let along = Arc::new(KnotVector::new(1, vec![0.0, 0.0, 3.0 * CARRIED, 3.0 * CARRIED], false).expect("knots"));
    let profile = Arc::new(KnotVector::clamped_uniform(5, 1).expect("one span"));
    let points = [-CARRIED, 2.0 * CARRIED]
        .iter()
        .flat_map(|&x| PROFILE.map(|p| at(x, p)))
        .collect();
    let whole = NurbsSurface::new(along, profile.clone(), points, Vec::new()).expect("a surface");
    let whole = Surface::Nurbs(Arc::new(whole));
    let (low, high) = (0.3, 0.7);
    let held = |curve: Curve, (t0, t1): (f64, f64), pcurve: Line2, along: bool| MeowEdge {
        kind: MeowEdgeKind::Chosen {
            beside: Some(MeowBeside {
                face: 0,
                surface: whole.clone(),
                outward: true,
                pcurve: PCurve::Line2(pcurve),
                along,
                tol: LINEAR_RESOLUTION,
            }),
        },
        ..edge(curve, t0, t1)
    };
    let line = |v: f64, along: bool| {
        let (from, to) = (whole.eval(CARRIED, v), whole.eval(2.0 * CARRIED, v));
        let curve = Curve::Line(Line::new(from, (to - from).normalize()));
        held(curve, (0.0, CARRIED), Line2::new(v2(CARRIED, v), v2(1.0, 0.0)), along)
    };
    let section = |x: f64, along: bool| {
        let points = PROFILE.map(|p| at(x, p)).to_vec();
        let curve = NurbsCurve::new(profile.clone(), points, Vec::new()).expect("a curve");
        let pcurve = Line2::new(v2(CARRIED + x, 0.0), v2(0.0, 1.0));
        held(Curve::Nurbs(Arc::new(curve)), (low, high), pcurve, along)
    };
    vec![
        (line(low, false), true, continuity),
        (section(CARRIED, false), true, continuity),
        (line(high, true), false, continuity),
        (section(0.0, true), false, continuity),
    ]
}

fn stay(p: Vec3) -> Vec3 {
    p
}

#[test]
fn a_curve_carried_along_a_line_is_filled_by_two_rows_in_every_continuity() {
    for continuity in Continuity::ALL {
        let outline = spanned_tests::chain_of(cut_out(continuity, &stay));
        let fill = spanned_tests::filled(&outline);
        assert!(count(&fill) <= 26, "{continuity:?}: {} points", count(&fill));
        let MeowEdgeKind::Chosen { beside: Some(beside) } = &outline.0.edges[0].kind else {
            unreachable!("held");
        };
        let Surface::Nurbs(whole) = &beside.surface else {
            unreachable!("a net");
        };
        let off = apart(&fill.surface, whole);
        assert!(
            off < fill.tolerance,
            "{continuity:?}: {off} off the surface it is cut out of"
        );
        assert!(fill.deviation <= fill.tolerance && fill.outward);
    }
}

/// A warped rectangle whose sides bend up and down in turn: a net with inner control points.
fn warped(moved: &dyn Fn(Vec3) -> Vec3) -> Vec<(MeowEdge, bool, Continuity)> {
    let p =
        [(0.0, 0.0, 0.0), (30.0, 0.0, 2.0), (33.0, 24.0, 0.0), (-2.0, 20.0, 3.0)].map(|(x, y, z)| Vec3::new(x, y, z));
    let bent = [0.6, -0.5, 0.8, -0.4].map(|up| Vec3::Z * up);
    let side = |k: usize| {
        let (a, b) = (p[k], p[(k + 1) % 4]);
        let points = [
            a,
            a + (b - a) * (1.0 / 3.0) + bent[k],
            b - (b - a) * (1.0 / 3.0) + bent[k],
            b,
        ];
        (cubic(points.map(moved)), true, Continuity::G0)
    };
    (0..4).map(side).collect()
}

#[test]
fn a_light_net_does_not_depend_on_where_the_chain_starts_which_way_it_runs_or_where_it_lies() {
    let turned = |p: Vec3| {
        let (c, s) = (cos(0.7), sin(0.7));
        let q = Vec3::new(p.x * c - p.y * s, p.x * s + p.y * c, p.z);
        Vec3::new(q.x, q.y * c - q.z * s, q.y * s + q.z * c)
    };
    let shifted = |p: Vec3| p + Vec3::new(310.0, -270.0, 150.0);
    let mirrored = |p: Vec3| Vec3::new(-p.x, p.y, p.z);
    let moves: [&dyn Fn(Vec3) -> Vec3; 4] = [&stay, &turned, &shifted, &mirrored];
    for held in [false, true] {
        let mut counts = Vec::new();
        for moved in moves {
            let edges = || {
                if held {
                    cut_out(Continuity::G2, moved)
                } else {
                    warped(moved)
                }
            };
            let refer = both(&spanned_tests::chain_of(edges()));
            let first = refer.1.expect("a light net").surface;
            counts.push(first.points().len());
            for start in 0..4 {
                for back in [false, true] {
                    let mut edges = edges();
                    edges.rotate_left(start);
                    if back {
                        edges = edges.into_iter().rev().map(|(e, way, c)| (e, !way, c)).collect();
                    }
                    let light = both(&spanned_tests::chain_of(edges)).1.expect("a light net").surface;
                    assert_eq!(
                        light.points().len(),
                        first.points().len(),
                        "from side {start}, back {back}"
                    );
                    let off = apart(&light, &first);
                    assert!(off < 1e-6, "from side {start}, back {back}: {off} apart");
                }
            }
        }
        assert!(counts.iter().all(|&n| n == counts[0]), "{counts:?}");
    }
}

/// A flat rectangle of 30 × 20 whose first side is held in `continuity` by a face that leaves it with the slope `tilt`,
/// the curvature `bend` and the rate of it `rate`.
fn beside_a_face(continuity: Continuity, tilt: f64, bend: f64, rate: f64) -> Outline {
    const REACH: f64 = 10.0;
    let across = Arc::new(KnotVector::new(3, [[0.0; 4], [2.0 * REACH; 4]].concat(), false).expect("knots"));
    let along = Arc::new(KnotVector::new(1, vec![0.0, 0.0, 30.0, 30.0], false).expect("knots"));
    // The control points of the cubic over y from -10 to 10, by its polar form.
    let points = [0.0, 30.0].iter().flat_map(|&x| {
        (0..4).map(move |i| {
            let [a, b, c] = std::array::from_fn(|k| if k < i { REACH } else { -REACH });
            let y = (a + b + c) / 3.0;
            let height = tilt * y + bend / 2.0 * (a * b + b * c + c * a) / 3.0 + rate / 6.0 * a * b * c;
            Vec3::new(x, y, height)
        })
    });
    let face = NurbsSurface::new(along, across, points.collect(), Vec::new()).expect("a graph");
    let corners = [(0.0, 0.0), (30.0, 0.0), (30.0, 20.0), (0.0, 20.0)].map(|(x, y)| Vec3::new(x, y, 0.0));
    let mut edges: Vec<(MeowEdge, bool, Continuity)> = (0..4)
        .map(|k| (segment(corners[k], corners[(k + 1) % 4]), true, Continuity::G0))
        .collect();
    edges[0].2 = continuity;
    edges[0].0.kind = MeowEdgeKind::Chosen {
        beside: Some(MeowBeside {
            face: 0,
            surface: Surface::Nurbs(Arc::new(face)),
            outward: true,
            pcurve: PCurve::Line2(Line2::new(v2(0.0, REACH), v2(1.0, 0.0))),
            along: false,
            tol: LINEAR_RESOLUTION,
        }),
    };
    spanned_tests::chain_of(edges)
}

/// Whether the net of the degrees `ways` with one interval each is one the outline takes, its calm aside.
fn holds((src, chain): &Outline, ways: [usize; 2]) -> bool {
    let loops = std::slice::from_ref(chain);
    let s = Setup::new(src, loops).expect("a setup");
    let Over::Rectangle(sides) = &s.over else {
        unreachable!("four corners");
    };
    let rows = [(0, sides.w), (1, sides.h)].map(|(axis, length)| s.rows(axis, length, ways[axis], 1));
    match &rows {
        [Some(u), Some(v)] => s.light_fill(u, v, s.tol).is_some(),
        _ => false,
    }
}

#[test]
fn a_net_that_misses_one_order_by_more_than_its_limit_is_refused_and_one_right_on_it_too() {
    use Continuity::{G0, G1, G2, G3};
    // What the limits allow beside a plane: 0.01° of tilt, and shares of the floors of the curvature and of its rate.
    let tilt = pm_geometry::JOINT_LIMITS.angle;
    let bend = pm_geometry::JOINT_LIMITS.curvature * CONTINUITY_CURVATURE_FLOOR;
    let rate = pm_geometry::JOINT_LIMITS.rate * pm_geometry::CONTINUITY_RATE_FLOOR;
    let is_held = |order, [a, b, c]: [f64; 3]| holds(&beside_a_face(order, a * tilt, b * bend, c * rate), [1, 1]);
    for (order, below) in [(G1, G0), (G2, G1), (G3, G2)] {
        let missed = |by: f64| std::array::from_fn(|k| if k + 1 == order.order() { by } else { 0.0 });
        assert!(is_held(order, missed(0.98)), "{order:?} within its limit");
        assert!(!is_held(order, missed(1.02)), "{order:?} beyond its limit");
        assert!(!is_held(order, missed(1.0)), "{order:?} on its limit");
        assert!(is_held(below, missed(1.02)), "{order:?} is not asked for");
    }
}

#[test]
fn a_net_that_leaves_a_side_is_refused() {
    // A side that bulges by the sagitta h: a line along it misses it by that.
    let outline = |h: f64| {
        let mut edges: Vec<(MeowEdge, bool)> = vec![(
            cubic([
                Vec3::ZERO,
                Vec3::new(10.0, -h * 4.0 / 3.0, 0.0),
                Vec3::new(20.0, -h * 4.0 / 3.0, 0.0),
                Vec3::X * 30.0,
            ]),
            true,
        )];
        let corners = [(30.0, 0.0), (30.0, 20.0), (0.0, 20.0), (0.0, 0.0)].map(|(x, y)| Vec3::new(x, y, 0.0));
        edges.extend((0..3).map(|k| (segment(corners[k], corners[k + 1]), true)));
        in_position(edges)
    };
    let (src, chain) = outline(0.0);
    let tol = Setup::new(&src, std::slice::from_ref(&chain)).expect("a setup").tol;
    assert!(holds(&outline(0.9 * tol), [1, 1]));
    assert!(!holds(&outline(1.1 * tol), [1, 1]));
    assert!(holds(&outline(1.1 * tol), [3, 1]), "a cubic follows it");
}

#[test]
fn a_net_that_folds_is_refused() {
    // The corner at (4, 4) lies inside the triangle of the others, so the bilinear net folds over it.
    let corners = |x: f64| [(0.0, 0.0), (20.0, 0.0), (x, x), (0.0, 20.0)].map(|(x, y)| Vec3::new(x, y, 0.0));
    let outline = |x: f64| {
        let p = corners(x);
        in_position((0..4).map(|k| (segment(p[k], p[(k + 1) % 4]), true)).collect())
    };
    assert!(holds(&outline(14.0), [1, 1]));
    assert!(!holds(&outline(4.0), [1, 1]));
}

#[test]
fn a_net_whose_curvature_changes_more_than_that_of_the_refined_fill_is_refused() {
    let (src, chain) = spanned_tests::chain_of(cut_out(Continuity::G0, &stay));
    let loops = std::slice::from_ref(&chain);
    let s = Setup::new(&src, loops).expect("a setup");
    let refined = refined_fill(&s, &Guides::NONE).expect("a fill");
    let light = s.light_net(&refined).expect("two rows").surface;
    let change = light.curvature_variation(LIGHT_NODES).expect("smooth");
    // A calmer fill to be measured against: the same one scaled up, the integral falls with the square of the size.
    let is_calm_beside = |by: f64| {
        let points = refined.surface.points().iter().map(|&p| p * by).collect();
        let (u, v) = (refined.surface.u_knots().clone(), refined.surface.v_knots().clone());
        let calmer = MeowFill {
            surface: NurbsSurface::new(u, v, points, Vec::new()).expect("regular"),
            ..refined.clone()
        };
        is_within(change, s.calm_limit(&calmer).expect("smooth"))
    };
    let own = s.calm_limit(&refined).expect("smooth");
    let on_the_limit = pm_numerics::sqrt(own / change);
    assert!(on_the_limit > 1.0);
    assert!(is_calm_beside(1.0 + 0.9 * (on_the_limit - 1.0)), "within the allowance");
    assert!(!is_calm_beside(on_the_limit), "on the limit");
    assert!(!is_calm_beside(1.0 + 1.1 * (on_the_limit - 1.0)), "beyond it");
}

#[test]
fn a_net_that_lies_off_the_refined_fill_is_refused() {
    let (src, chain) = spanned_tests::chain_of(cut_out(Continuity::G0, &stay));
    let loops = std::slice::from_ref(&chain);
    let s = Setup::new(&src, loops).expect("a setup");
    let refined = refined_fill(&s, &Guides::NONE).expect("a fill");
    let light = s.light_net(&refined).expect("two rows").surface;
    let Over::Rectangle(sides) = &s.over else {
        unreachable!("four corners");
    };
    let allowed = TURNS * sides.w.min(sides.h);
    // One inner point of the net between two of the places looked at would move it there alone: here a whole bump, whose
    // height is what its control points are raised by times their weight in the middle.
    let raised = |by: f64| {
        let (u, v) = (refined.surface.u_knots().clone(), refined.surface.v_knots().clone());
        let (nu, nv) = (u.count(), v.count());
        let mut points = refined.surface.points().to_vec();
        let up = (points[nv + 1] - points[0]).cross(points[nv] - points[0]).normalize();
        for (i, j) in (4..nu - 4).flat_map(|i| (4..nv - 4).map(move |j| (i, j))) {
            points[i * nv + j] = points[i * nv + j] + up * by;
        }
        NurbsSurface::new(u, v, points, Vec::new()).expect("regular")
    };
    let by = allowed / moved(&raised(1.0), &refined.surface);
    assert!(s.is_same_fill(&light, &raised(0.9 * by)), "within what a turn may move");
    assert!(!s.is_same_fill(&light, &raised(1.1 * by)), "beyond");
    assert!(!s.is_same_fill(&light, &raised(-1.1 * by)), "on the other side");
}

#[test]
fn a_net_on_the_same_surface_whose_lines_run_elsewhere_is_refused() {
    let (src, chain) = beside_a_face(Continuity::G0, 0.0, 0.0, 0.0);
    let s = Setup::new(&src, std::slice::from_ref(&chain)).expect("a setup");
    let refined = refined_fill(&s, &Guides::NONE).expect("a fill").surface;
    let Over::Rectangle(sides) = &s.over else {
        unreachable!("four corners");
    };
    // The flat rectangle again, its middle row of control points slid along it: the middle line moves by half of that.
    let slid = |by: f64| {
        let [a, b, c, d] = [(0.0, 0.0), (1.0, 0.0), (0.0, 1.0), (1.0, 1.0)].map(|(u, v)| at_shares(&refined, u, v));
        let along = (b - a).normalize() * (2.0 * by);
        let points = vec![a, c, (a + b) * 0.5 + along, (c + d) * 0.5 + along, b, d];
        let knots = |degree: usize| Arc::new(KnotVector::clamped_uniform(degree, 1).expect("one span"));
        NurbsSurface::new(knots(2), knots(1), points, Vec::new()).expect("regular")
    };
    let allowed = TURNS * sides.w.min(sides.h);
    assert!(apart(&slid(allowed), &refined) < 1e-6, "one surface");
    assert!(s.is_same_fill(&slid(0.9 * allowed), &refined));
    assert!(!s.is_same_fill(&slid(1.1 * allowed), &refined));
}

#[test]
fn a_curve_of_several_pieces_carried_along_a_line_keeps_its_parameters_in_a_light_net() {
    for continuity in Continuity::ALL {
        // each curved side in three pieces of uneven length
        let pieces = |(whole, way, continuity): (MeowEdge, bool, Continuity)| {
            let cuts = [0.3, 0.38, 0.55, 0.7];
            let mut pieces: Vec<(MeowEdge, bool, Continuity)> = cuts
                .windows(2)
                .map(|ends| {
                    let piece = MeowEdge {
                        t0: ends[0],
                        t1: ends[1],
                        ..whole.clone()
                    };
                    (piece, way, continuity)
                })
                .collect();
            if !way {
                pieces.reverse();
            }
            pieces
        };
        let edges = cut_out(continuity, &stay).into_iter().enumerate();
        let edges = edges.flat_map(|(k, edge)| if k % 2 == 1 { pieces(edge) } else { vec![edge] });
        let (refined, light) = both(&spanned_tests::chain_of(edges.collect()));
        let light = light.expect("two rows");
        assert!(count(&light) <= 26, "{continuity:?}: {} points", count(&light));
        let off = moved(&light.surface, &refined.surface);
        assert!(
            off < 0.1 * CARRIED * TURNS,
            "{continuity:?}: {off} apart at the same U and V"
        );
    }
}

#[test]
fn a_side_whose_curvature_jumps_keeps_the_refined_fill() {
    // a line, an arc and a line: no curve without a knot at the joints runs along them within the tolerance
    let end = |x: f64| line_arc_line(x, 12.0, (20.0, 0.6), 16.0);
    assert!(both(&outline_between(end(0.0), end(40.0), 40.0)).1.is_none());
}

#[test]
fn guides_and_outlines_without_four_corners_keep_the_refined_fill() {
    let (src, chain) = spanned_tests::chain_of(cut_out(Continuity::G0, &stay));
    let guide = segment(Vec3::new(0.0, 16.0, 3.0), Vec3::new(CARRIED, 16.0, 3.0));
    let curves = [GuideCurve {
        curve: guide.curve,
        t0: guide.t0,
        t1: guide.t1,
    }];
    let guides = Guides {
        curves: &curves,
        strength: 0.5,
    };
    let looked_at = |src: &MeowSource, chain: &Vec<FillEdge>, guides: &Guides| {
        let (fill, record) = Trace::record(TraceLevel::Spans, "Test".to_string(), monotonic_clock, || {
            meow_fill(src, std::slice::from_ref(chain), guides)
        });
        fill.expect("a fill");
        let counters = record.expect("recorded").counters;
        (counters.get(Counter::LightNets), counters.get(Counter::LightNetSolves))
    };
    assert_eq!(looked_at(&src, &chain, &guides), (0, 0));
    assert_eq!(
        looked_at(&src, &chain, &Guides::NONE).1,
        0,
        "two rows have no inner points"
    );
    let corners: Vec<Vec3> = (0..5)
        .map(|k| {
            let angle = k as f64 * std::f64::consts::TAU / 5.0;
            Vec3::new(20.0 * cos(angle), 20.0 * sin(angle), if k == 0 { 3.0 } else { 0.0 })
        })
        .collect();
    let (src, chain) = in_position(
        (0..5)
            .map(|k| (segment(corners[k], corners[(k + 1) % 5]), true))
            .collect(),
    );
    assert_eq!(looked_at(&src, &chain, &Guides::NONE), (0, 0));
}

/// The share of the shorter side by which a fill may move where the choice between two nets turns.
const TURNS: f64 = 2e-3;

#[test]
fn where_the_choice_turns_the_two_fills_lie_together() {
    let mut outlines: Vec<(String, f64, Outline)> = Vec::new();
    for i in 0..=20 {
        let apart = 0.7 * f64::from(i) / 20.0;
        let two = line_arc_line(40.0, 12.0 + apart, (20.0, 0.6), 16.0 - apart);
        outlines.push((
            format!("joints {apart:.3} apart"),
            40.0,
            outline_between(line_arc_line(0.0, 12.0, (20.0, 0.6), 16.0), two, 40.0),
        ));
    }
    // An arc between straight rails that shrinks, and one that turns about an axis.
    for i in 0..=10 {
        let r1 = 10.0 - 0.5 * f64::from(i);
        let end = |x: f64, r: f64| {
            let frame = Frame::new(Vec3::X * x, Vec3::X, Vec3::Y).expect("a frame");
            edge(Curve::Circle(Circle::new(frame, r)), 0.0, FRAC_PI_2)
        };
        let cone = in_position(vec![
            (segment(Vec3::Y * 10.0, Vec3::new(40.0, r1, 0.0)), true),
            (end(40.0, r1), true),
            (segment(Vec3::Z * 10.0, Vec3::new(40.0, 0.0, r1)), false),
            (end(0.0, 10.0), false),
        ]);
        outlines.push((format!("cone to {r1}"), r1 * FRAC_PI_2, cone));
    }
    for i in 1..=12 {
        let turn = 0.1 * f64::from(i);
        for continuity in Continuity::ALL {
            let patch = turned_patch(30.0, turn, (0.3, 0.3 + turn), continuity);
            outlines.push((format!("torus by {turn:.1} {continuity:?}"), 10.0 * turn, patch));
        }
    }
    // Four sides that arch up, from flat to high.
    for i in 1..=12 {
        let arch = 1.2 * f64::from(i);
        let p = [(-41.0, -63.8), (41.0, -63.8), (41.0, 63.8), (-41.0, 63.8)].map(|(x, y)| Vec3::new(x, y, 0.0));
        let side = |k: usize| {
            let (a, b) = (p[k], p[(k + 1) % 4]);
            let (third, up) = ((b - a) * (1.0 / 3.0), Vec3::Z * (arch * 4.0 / 3.0));
            (cubic([a, a + third + up, b - third + up, b]), true)
        };
        outlines.push((
            format!("arched by {arch:.1}"),
            82.0,
            in_position((0..4).map(side).collect()),
        ));
    }
    // The carried curve whose far end leaves its place step by step.
    for i in 0..=16 {
        let by = 0.05 * pm_numerics::exp(f64::from(i) * 0.4);
        let moved = move |p: Vec3| {
            if p.x > 1.0 {
                p + Vec3::new(0.0, 0.0, by * p.y * p.y / 900.0)
            } else {
                p
            }
        };
        let edges = cut_out(Continuity::G0, &stay);
        let far = PROFILE.map(|(y, z)| moved(Vec3::new(CARRIED, y, z))).to_vec();
        let knots = Arc::new(KnotVector::clamped_uniform(5, 1).expect("one span"));
        let far = edge(
            Curve::Nurbs(Arc::new(NurbsCurve::new(knots, far, Vec::new()).expect("a curve"))),
            0.3,
            0.7,
        );
        let near = edges[3].0.clone();
        let line = |t: f64| segment(near.curve.eval(t), far.curve.eval(t));
        let outline = vec![
            (line(0.3), true),
            (far.clone(), true),
            (line(0.7), false),
            (near.clone(), false),
        ];
        outlines.push((format!("far end off by {by:.3}"), 18.0, in_position(outline)));
    }
    let mut worst: (f64, String) = (0.0, String::new());
    for (name, width, outline) in &outlines {
        let (refined, Some(light)) = both(outline) else {
            continue;
        };
        let off = moved(&light.surface, &refined.surface) / width;
        if off > worst.0 {
            worst = (off, name.clone());
        }
    }
    assert!(worst.0 < TURNS, "{worst:?}");
}
