//! Tests of what the energy of a fill counts from: the surface its sides span ([`Grid::spanned`]), the fills that are
//! that surface, and the largest share of it where it folds.

use std::f64::consts::{FRAC_PI_2, TAU};
use std::sync::Arc;

use pm_geometry::{Circle, Cylinder, Frame, KnotVector, Line, Line2, NurbsCurve, Plane};
use pm_numerics::{atan2, cos, sin, sqrt};

use super::spline_ls::Grid;
use super::support::Loops2;
use super::*;

/// How far a fill may lie from the surface it is to be: ten times the tolerance it meets its edges within, for a
/// boundary of `size`.
fn near(size: f64) -> f64 {
    10.0 * tol_of(size)
}

fn segment(a: Vec3, b: Vec3) -> MeowEdge {
    let d = b - a;
    edge(Curve::Line(Line::new(a, d.normalize())), 0.0, d.len())
}

fn edge(curve: Curve, t0: f64, t1: f64) -> MeowEdge {
    MeowEdge {
        curve,
        t0,
        t1,
        beside: None,
    }
}

/// The distance of p from the x axis.
fn from_axis(p: Vec3) -> f64 {
    v2(p.y, p.z).length()
}

/// The arc about `centre` in the plane of y and z, from the angle `t0` to `t1` from y toward z.
fn arc(centre: Vec3, radius: f64, t0: f64, t1: f64) -> MeowEdge {
    let frame = Frame::new(centre, Vec3::X, Vec3::Y).expect("a frame");
    edge(Curve::Circle(Circle::new(frame, radius)), t0, t1)
}

/// The cubic with the four control points, over 0 to 1.
fn cubic(points: [Vec3; 4]) -> MeowEdge {
    let knots = KnotVector::new(3, [[0.0; 4], [1.0; 4]].concat(), false).expect("knots");
    let curve = NurbsCurve::new(Arc::new(knots), points.to_vec(), Vec::new()).expect("a curve");
    edge(Curve::Nurbs(Arc::new(curve)), 0.0, 1.0)
}

/// One closed chain of the edges, each with whether the chain runs along its curve, and its continuity.
fn chain_of(edges: Vec<(MeowEdge, bool, Continuity)>) -> (MeowSource, Vec<FillEdge>) {
    let chain = edges
        .iter()
        .enumerate()
        .map(|(edge, &(_, forward, continuity))| FillEdge {
            edge,
            forward,
            continuity,
            joins: true,
            joint_tolerance: LINEAR_RESOLUTION,
        })
        .collect();
    let edges = edges.into_iter().map(|(edge, ..)| edge).collect();
    (MeowSource { edges }, chain)
}

/// A chain of edges held in position.
fn in_position(edges: Vec<(MeowEdge, bool)>) -> (MeowSource, Vec<FillEdge>) {
    chain_of(edges.into_iter().map(|(e, way)| (e, way, Continuity::G0)).collect())
}

fn filled((src, chain): &(MeowSource, Vec<FillEdge>)) -> MeowFill {
    meow_fill(src, std::slice::from_ref(chain), &Guides::NONE).expect("a fill")
}

/// The point of the surface at the shares (a, b) of its ranges.
fn at_shares(s: &NurbsSurface, a: f64, b: f64) -> Vec3 {
    let r = s.knot_range();
    s.eval(r.min.x + (r.max.x - r.min.x) * a, r.min.y + (r.max.y - r.min.y) * b)
}

/// Steps each way of the net two surfaces are compared at.
const NET: usize = 20;

/// The shares of the net's points.
fn net() -> impl Iterator<Item = (f64, f64)> {
    (0..=NET).flat_map(|i| (0..=NET).map(move |j| (i as f64 / NET as f64, j as f64 / NET as f64)))
}

/// The largest of `off` over a net of the fill's points.
fn worst(fill: &MeowFill, off: impl Fn(Vec3) -> f64) -> f64 {
    net()
        .map(|(a, b)| off(at_shares(&fill.surface, a, b)))
        .fold(0.0, f64::max)
}

/// A clamped grid with uneven knots along both axes, and a net of it without any order.
fn uneven() -> (Grid, Vec<f64>) {
    let grid = Grid::new(5, (0.0, 3.0), (-1.0, 4.0), 6, 7).with_lines(&[0.4, 2.2], &[1.1], 1);
    let x = (0..grid.unknowns())
        .map(|i| sin(1.7 * i as f64) + 0.01 * i as f64)
        .collect();
    (grid, x)
}

/// The control point (iu, iv) of a net of `grid`.
fn control(grid: &Grid, x: &[f64], iu: usize, iv: usize) -> Vec3 {
    let i = grid.idx(iu, iv, 0);
    Vec3::new(x[i], x[i + 1], x[i + 2])
}

#[test]
fn a_spanned_surface_keeps_its_border_and_is_its_own() {
    let (grid, x) = uneven();
    let spanned = grid.spanned(&x);
    for iu in 0..grid.cu {
        for iv in 0..grid.cv {
            if iu == 0 || iv == 0 || iu == grid.cu - 1 || iv == grid.cv - 1 {
                let (got, want) = (control(&grid, &spanned, iu, iv), control(&grid, &x, iu, iv));
                assert!(got.dist(want) < 1e-12, "({iu}, {iv}) moved from {want:?} to {got:?}");
            }
        }
    }
    for (a, b) in grid.spanned(&spanned).iter().zip(&spanned) {
        assert!((a - b).abs() < 1e-12, "{b} became {a}");
    }
}

#[test]
fn a_spanned_surface_is_the_bilinear_blend_of_its_border() {
    let (grid, x) = uneven();
    let spanned = grid.spanned(&x);
    let [(u0, u1), (v0, v1)] = grid.rectangle();
    let point = |net: &[f64], a: f64, b: f64| {
        let q = v2(u0 + (u1 - u0) * a, v0 + (v1 - v0) * b);
        grid.point(net, &grid.at(q, 0), 0, 0)
    };
    let mix = |p: Vec3, q: Vec3, s: f64| p * (1.0 - s) + q * s;
    for (a, b) in net() {
        let across_u = mix(point(&x, 0.0, b), point(&x, 1.0, b), a);
        let across_v = mix(point(&x, a, 0.0), point(&x, a, 1.0), b);
        let corners = mix(
            mix(point(&x, 0.0, 0.0), point(&x, 1.0, 0.0), a),
            mix(point(&x, 0.0, 1.0), point(&x, 1.0, 1.0), a),
            b,
        );
        let want = across_u + across_v - corners;
        assert!(point(&spanned, a, b).dist(want) < 1e-12, "at the shares {a}, {b}");
    }
}

#[test]
fn a_band_is_spanned_straight_from_rim_to_rim() {
    let (width, turn) = (2.0, 6.0);
    let grid = Grid::closed_u(5, (0.0, turn), (0.0, width), 8, 5);
    let x: Vec<f64> = (0..grid.unknowns())
        .map(|i| {
            let (iu, rest) = (i / (3 * grid.cv), i % (3 * grid.cv));
            // (the control points that repeat round the ring are the same)
            sin(1.3 * (iu % grid.functions_u()) as f64 + 0.7 * rest as f64)
        })
        .collect();
    let spanned = grid.spanned(&x);
    let at = |net: &[f64], u: f64, v: f64| grid.point(net, &grid.at(v2(u, v), 0), 0, 0);
    for i in 0..NET {
        let u = turn * i as f64 / NET as f64;
        for share in [0.0, 0.3, 1.0] {
            let want = at(&x, u, 0.0) * (1.0 - share) + at(&x, u, width) * share;
            assert!(at(&spanned, u, width * share).dist(want) < 1e-12, "at {u}, {share}");
        }
    }
}

#[test]
fn a_spanned_surface_does_not_depend_on_which_way_the_grid_runs() {
    let (grid, x) = uneven();
    let mirrored = |s: f64| 3.0 - s;
    let turned = Grid::new(5, (-1.0, 4.0), (0.0, 3.0), 7, 6).with_lines(&[1.1], &[0.4, 2.2].map(mirrored), 1);
    assert_eq!(
        (turned.cu, turned.cv),
        (grid.cv, grid.cu),
        "the grid turned by a quarter"
    );
    // (iu, iv) of the grid lies at (iv, last − iu) of the turned one
    let mut y = vec![0.0; x.len()];
    for iu in 0..grid.cu {
        for iv in 0..grid.cv {
            let (from, to) = (grid.idx(iu, iv, 0), turned.idx(iv, grid.cu - 1 - iu, 0));
            y[to..to + 3].copy_from_slice(&x[from..from + 3]);
        }
    }
    let (a, b) = (grid.spanned(&x), turned.spanned(&y));
    for iu in 0..grid.cu {
        for iv in 0..grid.cv {
            let (p, q) = (control(&grid, &a, iu, iv), control(&turned, &b, iv, grid.cu - 1 - iu));
            assert!(p.dist(q) < 1e-12, "({iu}, {iv}): {p:?} against {q:?}");
        }
    }
}

/// A quarter arc of radius `r0` at x = 0 and one of `r1` at x = `length`, both about the x axis, with the lines
/// between their ends.
fn strip(r0: f64, r1: f64, length: f64) -> (MeowSource, Vec<FillEdge>) {
    let end = |x: f64, r: f64| arc(Vec3::X * x, r, 0.0, FRAC_PI_2);
    in_position(vec![
        (segment(Vec3::Y * r0, Vec3::new(length, r1, 0.0)), true),
        (end(length, r1), true),
        (segment(Vec3::Z * r0, Vec3::new(length, 0.0, r1)), false),
        (end(0.0, r0), false),
    ])
}

#[test]
fn an_arc_two_straight_rails_carry_along_is_a_cylinder_and_a_shrinking_one_a_cone() {
    for length in [5.0, 40.0, 200.0] {
        let off = worst(&filled(&strip(10.0, 10.0, length)), |p| (from_axis(p) - 10.0).abs());
        assert!(off < near(length), "a strip {length} long lies {off} off its cylinder");
    }
    let off = worst(&filled(&strip(10.0, 5.0, 40.0)), |p| {
        (from_axis(p) - (10.0 - 5.0 * p.x / 40.0)).abs()
    });
    assert!(off < near(40.0), "{off} off the cone");
}

/// A cubic section carried along a cubic rail.
fn carried() -> [[Vec3; 4]; 2] {
    let rail = [(0.0, 0.0, 0.0), (15.0, 9.0, 2.0), (30.0, -6.0, 5.0), (50.0, 3.0, 0.0)];
    let section = [(0.0, 0.0, 0.0), (0.0, 4.0, 12.0), (1.0, 16.0, 14.0), (0.0, 24.0, 1.0)];
    [rail, section].map(|points| points.map(|(x, y, z)| Vec3::new(x, y, z)))
}

#[test]
fn a_section_carried_along_a_curved_rail_is_the_sweep() {
    let [rail, section] = carried();
    let moved = |curve: [Vec3; 4], by: Vec3| cubic(curve.map(|p| p + by));
    let fill = filled(&in_position(vec![
        (cubic(rail), true),
        (moved(section, rail[3]), true),
        (moved(rail, section[3]), false),
        (cubic(section), false),
    ]));
    let (along, across) = (cubic(rail).curve, cubic(section).curve);
    // The parameters of the fill are the lengths along the sides: the places of its points on the two curves are
    // those of the points on its own border.
    let foot = |curve: &Curve, p: Vec3| {
        (0..=10_000)
            .map(|i| curve.eval(i as f64 / 10_000.0))
            .min_by(|a, b| a.dist(p).total_cmp(&b.dist(p)))
            .expect("points")
    };
    for (a, b) in net() {
        let s = &fill.surface;
        let want = foot(&along, at_shares(s, a, 0.0)) + foot(&across, at_shares(s, 0.0, b));
        let off = at_shares(s, a, b).dist(want);
        // (the feet are points 0.005 apart: a place between two of them is that far from both at most)
        assert!(off < 0.01, "at the shares {a}, {b} {off} off the sweep");
    }
}

/// The boundary of a round of radius `rb` between two cylinders along x of the radii 10 and 8, 30 apart, held in
/// `continuity` along both, with the axis of the round over y and z.
fn round_between_tubes(continuity: Continuity) -> (MeowSource, Vec<FillEdge>, Vec2, f64) {
    let (r0, r1, apart, rb, length) = (10.0, 8.0, 30.0, 15.0, 40.0);
    let (s0, s1) = (r0 + rb, r1 + rb);
    let y = (s0 * s0 - s1 * s1 + apart * apart) / (2.0 * apart);
    let z = sqrt(s0 * s0 - y * y);
    let rail = |axis: f64, radius: f64, face: usize| {
        let angle = atan2(z, y - axis);
        let from = Vec3::new(0.0, axis + radius * cos(angle), radius * sin(angle));
        let frame = Frame::new(Vec3::Y * axis, Vec3::X, Vec3::Y).expect("a frame");
        MeowEdge {
            beside: Some(MeowBeside {
                face,
                surface: Surface::Cylinder(Cylinder::new(frame, radius)),
                outward: true,
                pcurve: PCurve::Line2(Line2::new(v2(angle, 0.0), v2(0.0, 1.0))),
                along: face == 1,
                tol: LINEAR_RESOLUTION,
            }),
            ..segment(from, from + Vec3::X * length)
        }
    };
    let from = |axis: f64| atan2(-z, axis - y).rem_euclid(TAU);
    let end = |x: f64| arc(Vec3::new(x, y, z), rb, from(0.0), from(apart));
    let (src, chain) = chain_of(vec![
        (rail(0.0, r0, 0), true, continuity),
        (end(length), true, Continuity::G0),
        (rail(apart, r1, 1), false, continuity),
        (end(0.0), false, Continuity::G0),
    ]);
    (src, chain, v2(y, z), rb)
}

#[test]
fn a_fill_tangent_to_two_tubes_is_the_round_its_ends_are_of() {
    let (src, chain, axis, radius) = round_between_tubes(Continuity::G1);
    let fill = filled(&(src, chain));
    let off = worst(&fill, |p| ((v2(p.y, p.z) - axis).length() - radius).abs());
    assert!(off < near(40.0), "{off} off the round");
}

/// A flat strip 3 wide and `length` long between straight sides, held at one short end by a face that leaves it at a
/// slope of nothing at both corners and of about ten degrees between them.
fn held_at_a_short_end(length: f64, continuity: Continuity) -> (MeowSource, Vec<FillEdge>) {
    let width = 3.0;
    let reach = 10.0;
    let end = [0.0, 1.0, 2.0, 3.0].map(|i| Vec3::Y * (width * i / 3.0));
    let lifted = [0.0, 2.4, 2.4, 0.0];
    let points: Vec<Vec3> = end
        .iter()
        .zip(lifted)
        .flat_map(|(&p, z)| [p, p + Vec3::new(-reach, 0.0, z)])
        .collect();
    let knots = |degree: usize| {
        let knots = [vec![0.0; degree + 1], vec![1.0; degree + 1]].concat();
        Arc::new(KnotVector::new(degree, knots, false).expect("the knots of one span"))
    };
    let face = NurbsSurface::new(knots(3), knots(1), points, Vec::new()).expect("a ruled face");
    let held = MeowEdge {
        beside: Some(MeowBeside {
            face: 0,
            surface: Surface::Nurbs(Arc::new(face)),
            outward: true,
            pcurve: PCurve::Line2(Line2::new(v2(0.0, 0.0), v2(1.0, 0.0))),
            along: true,
            tol: LINEAR_RESOLUTION,
        }),
        ..cubic(end)
    };
    let (far, across) = (Vec3::X * length, Vec3::Y * width);
    chain_of(vec![
        (segment(Vec3::ZERO, far), true, Continuity::G0),
        (segment(far, far + across), true, Continuity::G0),
        (segment(across, far + across), false, Continuity::G0),
        (held, false, continuity),
    ])
}

/// The largest principal curvature of the fill over a net.
fn sharpest(fill: &MeowFill) -> f64 {
    let r = fill.surface.knot_range();
    net()
        .map(|(a, b)| {
            let q = v2(r.min.x + (r.max.x - r.min.x) * a, r.min.y + (r.max.y - r.min.y) * b);
            let forms = fill.surface.derivatives(q.x, q.y, 2).fundamental_forms();
            let principal = forms.expect("a regular fill").principal();
            principal.k1.abs().max(principal.k2.abs())
        })
        .fold(0.0, f64::max)
}

#[test]
fn what_a_short_end_asks_for_does_not_bend_the_fill_more_the_longer_it_is() {
    // The slope of the end changes along it. That reaches into the fill about as far as the end is wide, however long
    // the fill goes on.
    for continuity in [Continuity::G1, Continuity::G2] {
        let bends = [3.0, 10.0, 50.0].map(|length| sharpest(&filled(&held_at_a_short_end(length, continuity))));
        assert!(bends[0] > 0.05, "{continuity:?}: the end bends the fill, {bends:?}");
        assert!(
            bends.iter().all(|&bend| bend < 1.1 * bends[0]),
            "{continuity:?}: {bends:?}"
        );
    }
}

#[test]
fn a_ring_between_two_circles_is_the_cone_between_them() {
    let circle = |r: f64, x: f64| arc(Vec3::X * x, r, 0.0, TAU);
    let (src, chain) = in_position(vec![(circle(20.0, 0.0), true), (circle(10.0, 30.0), false)]);
    let loops: Vec<Vec<FillEdge>> = chain.into_iter().map(|fe| vec![fe]).collect();
    let fill = meow_fill(&src, &loops, &Guides::NONE).expect("a band");
    let off = worst(&fill, |p| (from_axis(p) - (20.0 - p.x / 3.0)).abs());
    assert!(off < near(50.0), "{off} off the cone");
}

#[test]
fn a_guide_on_the_spanned_surface_leaves_it_there() {
    let length = 40.0;
    let (src, chain) = strip(10.0, 10.0, length);
    let turn = FRAC_PI_2 / 2.0;
    let on = Vec3::new(0.0, 10.0 * cos(turn), 10.0 * sin(turn));
    let guide = [GuideCurve {
        curve: Curve::Line(Line::new(on, Vec3::X)),
        t0: 0.0,
        t1: length,
    }];
    let guides = Guides {
        curves: &guide,
        strength: 0.8,
    };
    let fill = meow_fill(&src, &[chain], &guides).expect("a fill");
    let off = worst(&fill, |p| (from_axis(p) - 10.0).abs());
    assert!(off < near(length), "{off} off the cylinder");
}

/// The corners of a square of 20, each side bulging by its vector along half a wave of a cubic through its thirds.
fn bulging(bulges: [Vec3; 4]) -> Vec<(MeowEdge, bool)> {
    let corners = [(0.0, 0.0), (20.0, 0.0), (20.0, 20.0), (0.0, 20.0)].map(|(x, y)| Vec3::new(x, y, 0.0));
    (0..4)
        .map(|k| {
            let (a, b) = (corners[k], corners[(k + 1) % 4]);
            // (the middle of the cubic lies three quarters of the way to its inner control points)
            let bulge = bulges[k] * (4.0 / 3.0);
            let third = (b - a) * (1.0 / 3.0);
            (cubic([a, a + third + bulge, b - third + bulge, b]), true)
        })
        .collect()
}

/// The largest distance of two fills of the same corners over a net, the second turned and mirrored so that its
/// corners lie where those of the first do.
fn apart(one: &MeowFill, two: &MeowFill) -> f64 {
    let ways: [fn(f64, f64) -> (f64, f64); 8] = [
        |a, b| (a, b),
        |a, b| (1.0 - a, b),
        |a, b| (a, 1.0 - b),
        |a, b| (1.0 - a, 1.0 - b),
        |a, b| (b, a),
        |a, b| (1.0 - b, a),
        |a, b| (b, 1.0 - a),
        |a, b| (1.0 - b, 1.0 - a),
    ];
    let off = |way: fn(f64, f64) -> (f64, f64), a: f64, b: f64| {
        let (c, d) = way(a, b);
        at_shares(&one.surface, a, b).dist(at_shares(&two.surface, c, d))
    };
    let corners = |way: fn(f64, f64) -> (f64, f64)| {
        [(0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0)]
            .iter()
            .map(|&(a, b)| off(way, a, b))
            .fold(0.0, f64::max)
    };
    let way = ways
        .into_iter()
        .min_by(|&a, &b| corners(a).total_cmp(&corners(b)))
        .expect("eight ways");
    net().map(|(a, b)| off(way, a, b)).fold(0.0, f64::max)
}

#[test]
fn a_fill_does_not_depend_on_where_its_chain_starts_which_way_it_runs_or_how_its_sides_are_split() {
    let bulges =
        [(0.0, 5.0, 4.0), (3.0, 0.0, -2.0), (0.0, 0.0, 6.0), (-4.0, 1.0, 0.0)].map(|(x, y, z)| Vec3::new(x, y, z));
    let one = filled(&in_position(bulging(bulges)));
    let same = near(30.0);
    for start in 1..4 {
        let mut edges = bulging(bulges);
        edges.rotate_left(start);
        let off = apart(&one, &filled(&in_position(edges)));
        assert!(off < same, "started at side {start}: {off} apart");
    }
    let back = bulging(bulges).into_iter().rev().map(|(e, way)| (e, !way)).collect();
    let off = apart(&one, &filled(&in_position(back)));
    assert!(off < same, "run the other way: {off} apart");
    // the first side in three pieces, the third in two
    let mut split = Vec::new();
    for (k, (e, way)) in bulging(bulges).into_iter().enumerate() {
        let ends: &[f64] = match k {
            0 => &[0.0, 0.2, 0.7, 1.0],
            2 => &[0.0, 0.45, 1.0],
            _ => &[0.0, 1.0],
        };
        for w in ends.windows(2) {
            split.push((edge(e.curve.clone(), w[0], w[1]), way));
        }
    }
    let off = apart(&one, &filled(&in_position(split)));
    assert!(off < same, "with its sides split: {off} apart");
}

/// A boundary whose spanned surface folds for `size` = 1 while the fairest fill of its own does not.
fn folding(size: f64) -> (MeowSource, Vec<FillEdge>) {
    let bulges = [(0.0, 0.0, 8.0), (-4.0, 0.0, 4.0), (-8.0, -8.0, -8.0), (0.0, 0.0, 0.0)];
    in_position(bulging(bulges.map(|(x, y, z)| Vec3::new(x, y, z) * size)))
}

/// The regularity of a net of the grid of a fill over a rectangle, in the plane or in space.
fn regular_over(grid: &Grid, x: &[f64]) -> f64 {
    let [(u0, u1), (v0, v1)] = grid.rectangle();
    let rectangle = Loops2::new(vec![vec![v2(u0, v0), v2(u1, v0), v2(u1, v1), v2(u0, v1)]]);
    regularity(grid, x, &rectangle)
}

#[test]
fn a_boundary_whose_spanned_surface_folds_is_filled_and_the_fill_follows_it_without_a_jump() {
    let (steps, from) = (20, 0.8);
    let mut before: Option<MeowFill> = None;
    let mut folded = false;
    for i in 0..=steps {
        let fill = filled(&folding(from + (1.0 - from) * i as f64 / steps as f64));
        // the surface its own sides span: of the net of the fill
        let s = &fill.surface;
        let r = s.knot_range();
        let spans = |knots: &KnotVector| knots.count() - knots.degree();
        let (nu, nv) = (spans(s.u_knots()), spans(s.v_knots()));
        let grid = Grid::new(5, (r.min.x, r.max.x), (r.min.y, r.max.y), nu, nv);
        let mut border = vec![0.0; grid.unknowns()];
        for iu in 0..grid.cu {
            for iv in 0..grid.cv {
                let (a, b) = (iu as f64 / (grid.cu - 1) as f64, iv as f64 / (grid.cv - 1) as f64);
                let p = at_shares(s, a, b);
                let at = grid.idx(iu, iv, 0);
                border[at..at + 3].copy_from_slice(&[p.x, p.y, p.z]);
            }
        }
        folded |= regular_over(&grid, &grid.spanned(&border)) < 0.1;
        if let Some(before) = &before {
            // A step moves the boundary by a hundredth of its bulges of 14 at most.
            let moved = net()
                .map(|(a, b)| at_shares(&before.surface, a, b).dist(at_shares(s, a, b)))
                .fold(0.0, f64::max);
            assert!(moved < 0.5, "step {i} moves the fill by {moved}");
        }
        before = Some(fill);
    }
    assert!(folded, "the spanned surface folds or nearly does");
}

#[test]
fn the_regularity_of_an_even_flat_net_is_one_and_falls_through_zero_into_a_fold() {
    let grid = Grid::new(5, (0.0, 1.0), (0.0, 1.0), 6, 6);
    // the parameters themselves, the second row's v drawn back by `back` of a fold
    let flat = |back: f64| {
        let mut x = vec![0.0; grid.unknowns()];
        for iu in 0..grid.cu {
            for iv in 0..grid.cv {
                let i = grid.idx(iu, iv, 0);
                let (u, v) = (domain::greville(&grid.ku, 5, iu), domain::greville(&grid.kv, 5, iv));
                (x[i], x[i + 1]) = (u, v - back * v * (1.0 - v) * 4.0);
            }
        }
        regular_over(&grid, &x)
    };
    assert!((flat(0.0) - 1.0).abs() < 1e-9);
    let falling: Vec<f64> = [0.0, 0.1, 0.2, 0.24, 0.3].map(flat).to_vec();
    assert!(falling.windows(2).all(|w| w[1] < w[0]), "{falling:?}");
    assert!(falling[3] > 0.0 && falling[4] < 0.0, "{falling:?}");
}

/// The net over the unit square whose first coordinate is the polynomial Σ c_k u^k and whose second is v.
fn drawn_along_u(grid: &Grid, c: [f64; 4]) -> Vec<f64> {
    let mut x = vec![0.0; grid.unknowns()];
    for iu in 0..grid.cu {
        // the elementary symmetric functions of the knots inside the support, over their number of terms
        let mut symmetric = [1.0, 0.0, 0.0, 0.0];
        for knot in &grid.ku[iu + 1..=iu + 5] {
            for q in (1..4).rev() {
                symmetric[q] += knot * symmetric[q - 1];
            }
        }
        let along = c[0] + c[1] * symmetric[1] / 5.0 + c[2] * symmetric[2] / 10.0 + c[3] * symmetric[3] / 10.0;
        for iv in 0..grid.cv {
            let i = grid.idx(iu, iv, 0);
            (x[i], x[i + 1]) = (along, domain::greville(&grid.kv, 5, iv));
        }
    }
    x
}

#[test]
fn a_fold_between_two_points_looked_at_is_refused() {
    let grid = Grid::new(5, (0.0, 1.0), (0.0, 1.0), 6, 6);
    let builds = |x: &[f64]| {
        let points = x.chunks(3).map(|p| Vec3::new(p[0], p[1], p[2])).collect();
        let knots = |knots: &[f64]| Arc::new(KnotVector::new(5, knots.to_vec(), false).expect("knots"));
        NurbsSurface::new(knots(&grid.ku), knots(&grid.kv), points, Vec::new()).is_ok()
    };
    let looked_at = grid.within_intervals(0, FOLD_SAMPLES);
    let (a, b) = (looked_at[8], looked_at[9]);
    // one line: S_u = u − c turns over at c, the points on both sides of it disagree
    for share in [0.1, 0.5, 0.9] {
        let c = a + (b - a) * share;
        assert!(regular_over(&grid, &drawn_along_u(&grid, [0.0, -c, 0.5, 0.0])) < 0.0);
    }
    // two lines within the step: S_u = (u − m)² − d² is negative between the two points only, which both look sound;
    // the surface itself is not built, as no regular normal can be proven for it
    let (m, d) = (0.5 * (a + b), 0.3 * (b - a));
    let pocket = drawn_along_u(&grid, [0.0, m * m - d * d, -m, 1.0 / 3.0]);
    let regularity = regular_over(&grid, &pocket);
    assert!(regularity > 0.0 && regularity < 0.1, "{regularity}");
    assert!(!builds(&pocket));
    assert!(builds(&drawn_along_u(&grid, [0.0, 1.0, 0.0, 0.0])));
}

#[test]
fn a_fill_asked_to_leave_two_planes_from_behind_is_refused_as_a_continuity_it_cannot_meet() {
    // The round of a quarter between two planes, the faces said to lie on its own side of the rails: tangent to both
    // it would turn over at each.
    let length = 40.0;
    let rail = |from: Vec3, normal: Vec3, face: usize| MeowEdge {
        beside: Some(MeowBeside {
            face,
            surface: Surface::Plane(Plane::new(Frame::new(from, normal, Vec3::X).expect("a frame"))),
            outward: true,
            pcurve: PCurve::Line2(Line2::new(v2(0.0, 0.0), v2(1.0, 0.0))),
            along: face == 1,
            tol: LINEAR_RESOLUTION,
        }),
        ..segment(from, from + Vec3::X * length)
    };
    let end = |x: f64| arc(Vec3::X * x, 10.0, 0.0, FRAC_PI_2);
    for continuity in [Continuity::G1, Continuity::G2] {
        let (src, chain) = chain_of(vec![
            (rail(Vec3::Y * 10.0, Vec3::Y, 0), true, continuity),
            (end(length), true, Continuity::G0),
            (rail(Vec3::Z * 10.0, Vec3::Z, 1), false, continuity),
            (end(0.0), false, Continuity::G0),
        ]);
        let refused = meow_fill(&src, &[chain], &Guides::NONE).err();
        assert_eq!(refused, Some(MeowFailure::ContinuityNotMet), "{continuity:?}");
    }
}

#[test]
fn a_side_that_meets_the_next_at_a_shallow_corner_needs_no_knot_line_there() {
    // The second side leaves the first by 2 degrees and bends: a corner, where the chain turns by less than a joint
    // may, and its curvature jumps.
    let turn = TAU / 180.0;
    let on = Vec3::new(20.0, 0.0, 0.0);
    let away = |along: f64, side: f64| on + Vec3::new(cos(turn), sin(turn), 0.0) * along + Vec3::Y * side;
    let end = away(10.0, 6.0);
    let fill = filled(&in_position(vec![
        (segment(Vec3::ZERO, on), true),
        (cubic([on, away(4.0, 0.0), away(8.0, 1.0), end]), true),
        (segment(end, Vec3::new(5.0, 20.0, 0.0)), true),
        (segment(Vec3::new(5.0, 20.0, 0.0), Vec3::ZERO), true),
    ]));
    assert!(worst(&fill, |p| p.z.abs()) < near(30.0));
}

/// The side of a rectangle in the plane of y and z at `x`: a line of the length `first` along y, an arc of `radius` that
/// turns by `turn` toward z, and a line of the length `last`; and its end.
fn line_arc_line(x: f64, first: f64, (radius, turn): (f64, f64), last: f64) -> (Vec<MeowEdge>, Vec3) {
    let corner = Vec3::new(x, first, 0.0);
    let round = arc(corner + Vec3::Z * radius, radius, -FRAC_PI_2, turn - FRAC_PI_2);
    let from = round.curve.eval(round.t1);
    let end = from + Vec3::new(0.0, cos(turn), sin(turn)) * last;
    let start = Vec3::new(x, 0.0, 0.0);
    (vec![segment(start, corner), round, segment(from, end)], end)
}

/// The fill between two sides that run from y = 0 to their ends, and the two lines between these; the first side lies at
/// x = 0.
fn between_sides(one: (Vec<MeowEdge>, Vec3), two: (Vec<MeowEdge>, Vec3), x: f64) -> MeowFill {
    let mut edges: Vec<(MeowEdge, bool)> = one.0.into_iter().map(|edge| (edge, true)).collect();
    edges.push((segment(one.1, two.1), true));
    edges.extend(two.0.into_iter().rev().map(|edge| (edge, false)));
    edges.push((segment(Vec3::ZERO, Vec3::new(x, 0.0, 0.0)), false));
    filled(&in_position(edges))
}

/// The normal curvature of the surface at the shares `q` of its ranges along u (`way` 0) or v (1), by differences.
fn bent(s: &NurbsSurface, q: [f64; 2], way: usize) -> f64 {
    const H: f64 = 1.5e-3;
    let q = q.map(|share| share.clamp(H, 1.0 - H));
    let at = |du: f64, dv: f64| at_shares(s, q[0] + du * H, q[1] + dv * H);
    let ([left, right], [down, up]) = ([at(-1.0, 0.0), at(1.0, 0.0)], [at(0.0, -1.0), at(0.0, 1.0)]);
    let normal = (right - left).cross(up - down).normalize();
    let (from, to) = if way == 0 { (left, right) } else { (down, up) };
    4.0 * (from + to - at(0.0, 0.0) * 2.0).dot(normal) / (to - from).len2()
}

/// The largest change of the normal curvature within a hundredth of the way along the isolines at a quarter, a half and
/// three quarters.
fn steepest_inside(s: &NurbsSurface) -> f64 {
    const STEPS: usize = 300;
    let along = |way: usize, across: f64| {
        let at = |i: usize| i as f64 / STEPS as f64;
        let bends: Vec<f64> = (0..=STEPS)
            .map(|i| bent(s, if way == 0 { [at(i), across] } else { [across, at(i)] }, way))
            .collect();
        bends
            .windows(4)
            .map(|four| (four[3] - four[0]).abs())
            .fold(0.0, f64::max)
    };
    [0.25, 0.5, 0.75]
        .into_iter()
        .flat_map(|across| [along(0, across), along(1, across)])
        .fold(0.0, f64::max)
}

#[test]
fn a_jump_of_curvature_both_sides_have_lies_across_the_fill() {
    const LONG: f64 = 40.0;
    let profile = |x: f64| line_arc_line(x, 12.0, (20.0, 0.6), 16.0);
    let fill = between_sides(profile(0.0), profile(LONG), LONG);
    // every section across is the profile again
    let (nu, nv) = (fill.surface.u_knots().count(), fill.surface.v_knots().count());
    let along_u = nu > nv;
    for (a, b) in net() {
        let point = |t: f64| {
            if along_u {
                at_shares(&fill.surface, a, t)
            } else {
                at_shares(&fill.surface, t, a)
            }
        };
        let (p, first) = (point(b), point(0.0));
        assert!(
            v2(p.y - first.y, p.z - first.z).length() < near(LONG),
            "{p:?} beside the profile at {a}"
        );
    }
    assert!(
        steepest_inside(&fill.surface) > 0.9 / 20.0,
        "the profile's jump is kept"
    );
}

#[test]
fn a_jump_of_curvature_only_one_side_has_fades_into_the_fill() {
    const LONG: f64 = 40.0;
    let profile = |first: f64| line_arc_line(0.0, first, (20.0, 0.6), 28.0 - first);
    let line = |to: Vec3| (vec![segment(Vec3::new(LONG, 0.0, 0.0), to)], to);
    for (name, first, other) in [
        ("a line", 12.0, line(Vec3::new(LONG, 38.0, 5.0))),
        ("a jump beside a corner", 1.4, line(Vec3::new(LONG, 38.0, 5.0))),
        ("a jump farther from it", 4.0, line(Vec3::new(LONG, 38.0, 5.0))),
        (
            "the profile moved by a twentieth",
            12.0,
            line_arc_line(LONG, 14.0, (20.0, 0.6), 14.0),
        ),
        (
            "the profile moved by a tenth",
            12.0,
            line_arc_line(LONG, 16.0, (20.0, 0.6), 12.0),
        ),
    ] {
        let fill = between_sides(profile(first), other, LONG);
        let steepest = steepest_inside(&fill.surface);
        assert!(
            steepest < 0.15 / 20.0,
            "{name}: the curvature changes by {steepest}, the side's by {}",
            1.0 / 20.0
        );
        // and the side itself is met
        assert!(fill.deviation < near(LONG), "{name}: {} off its sides", fill.deviation);
    }
}

/// The setup of a fill.
fn setup<'a>(source: &'a MeowSource, loops: &'a [Vec<FillEdge>]) -> Setup<'a> {
    Setup::new(source, loops).expect("a domain")
}

#[test]
fn the_jumps_of_a_side_are_those_of_its_derivatives_by_its_share() {
    // the profile and, farther along, the same one: 12 + 12 + 16 long, the arc of radius 20
    let profile = |x: f64| line_arc_line(x, 12.0, (20.0, 0.6), 16.0);
    let (one, two) = (profile(0.0), profile(40.0));
    let mut edges: Vec<(MeowEdge, bool)> = one.0.into_iter().map(|edge| (edge, true)).collect();
    edges.push((segment(one.1, two.1), true));
    edges.extend(two.0.into_iter().rev().map(|edge| (edge, false)));
    edges.push((segment(Vec3::ZERO, Vec3::X * 40.0), false));
    let (source, chain) = in_position(edges);
    let loops = [chain];
    let jumps = setup(&source, &loops).side_jumps();
    assert_eq!(jumps.len(), 4, "two on each of the two sides: {jumps:?}");
    for jump in &jumps {
        let (at, from_first) = (jump.at, (jump.at - 0.3).abs() < 1e-6 || (jump.at - 0.4).abs() < 1e-6);
        assert!(
            from_first || (at - 0.6).abs() < 1e-6 || (at - 0.7).abs() < 1e-6,
            "at {at}"
        );
        assert!(jump.by[0].length() < 1e-6, "no corner");
        assert!(
            (jump.by[1].length() - 40.0 * 40.0 / 20.0).abs() < 1e-3,
            "{:?}",
            jump.by[1]
        );
        // the opposite side has the same one
        assert!(jumps.iter().any(|other| {
            other.side == (jump.side + 2) % 4
                && (other.at - at).abs() < 1e-9
                && (other.by[1] - jump.by[1]).length() < 1e-6
        }));
    }
}

/// A circle of radius 6.6 in two pieces and, 14 above it, so that a band is laid between them, a rim: a circle of radius
/// 14 in two pieces, or its longer arc and the chord of that, which turns sharply at both ends.
fn ring(with_corners: bool) -> (MeowSource, Vec<Vec<FillEdge>>) {
    const HALF: f64 = 0.85;
    let circle = |radius: f64, z: f64, (t0, t1): (f64, f64)| {
        let frame = Frame::new(Vec3::Z * z, Vec3::Z, Vec3::X).expect("a frame");
        edge(Curve::Circle(Circle::new(frame, radius)), t0, t1)
    };
    let long = circle(14.0, 14.0, (HALF, TAU - HALF));
    let short = if with_corners {
        segment(long.curve.eval(long.t1), long.curve.eval(long.t0))
    } else {
        circle(14.0, 14.0, (TAU - HALF, TAU + HALF))
    };
    let below = [(0.7, TAU - 0.7), (TAU - 0.7, TAU + 0.7)].map(|range| circle(6.6, 0.0, range));
    let held = |edge: usize, forward: bool| FillEdge {
        edge,
        forward,
        continuity: Continuity::G0,
        joins: true,
        joint_tolerance: LINEAR_RESOLUTION,
    };
    let [first, second] = below;
    let edges = vec![first, second, long, short];
    let loops = vec![vec![held(0, true), held(1, true)], vec![held(3, false), held(2, false)]];
    (MeowSource { edges }, loops)
}

#[test]
fn a_corner_only_one_rim_has_fades_across_the_band() {
    // the largest turn of the normal within a hundredth of the way round, half way between the rims
    let turn = |with_corners: bool| {
        let (source, loops) = ring(with_corners);
        let fill = meow_fill(&source, &loops, &Guides::NONE).expect("a band");
        let range = fill.surface.knot_range();
        let normal = |i: usize| {
            let u = range.min.x + (range.max.x - range.min.x) * (i % 300) as f64 / 300.0;
            let d = fill.surface.derivatives(u, 0.5 * (range.min.y + range.max.y), 1);
            d.at(1, 0).cross(d.at(0, 1)).normalize()
        };
        (0..300).map(|i| normal(i).angle_to(normal(i + 3))).fold(0.0, f64::max)
    };
    let (round, cornered) = (turn(false), turn(true));
    assert!(
        cornered < 4.0 * round,
        "the normal turns by {cornered}, between two circles by {round}"
    );
}

#[test]
fn rims_without_corners_have_no_jumps() {
    let (source, loops) = ring(false);
    let setup = setup(&source, &loops);
    let jumps = setup.side_jumps();
    assert_eq!(
        jumps.len(),
        4,
        "a vertex between two pieces of a circle, twice on each rim"
    );
    assert!(LoneJumps::of(&jumps, true, setup.tol).is_empty(), "{jumps:?}");
    let (source, loops) = ring(true);
    let cornered = Setup::new(&source, &loops).expect("a band");
    let sharp = cornered
        .side_jumps()
        .iter()
        .filter(|jump| jump.by[0].length() > 10.0)
        .count();
    assert_eq!(sharp, 2, "the two ends of the chord");
}
