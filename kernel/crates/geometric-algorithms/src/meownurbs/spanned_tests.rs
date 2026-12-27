//! Tests of what the energy of a fill counts from: the blend of its sides ([`Grid::blended`]) and the surface they span
//! ([`spanned`]), the fills that are that surface, and the largest share of it where it folds.

use std::f64::consts::{FRAC_PI_2, PI, TAU};
use std::sync::Arc;

use pm_geometry::{Circle, Cylinder, Frame, GRADED_RATIO, KnotVector, Line, Line2, NurbsCurve, Plane, Sphere, Torus};
use pm_numerics::{asin, atan2, cos, sin, sqrt};

use super::meow::widest_along;
use super::spanned::spanned;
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

/// The net of `grid` whose control values on the border are the points of `patch` at their places, as shares of the
/// ranges, and nothing inside.
fn bordered(grid: &Grid, patch: &dyn Fn(f64, f64) -> Vec3) -> Vec<f64> {
    let [(u0, u1), (v0, v1)] = grid.rectangle();
    let mut x = vec![0.0; grid.unknowns()];
    for iu in 0..grid.cu {
        for iv in 0..grid.cv {
            if iu == 0 || iv == 0 || iu == grid.cu - 1 || iv == grid.cv - 1 {
                let a = (domain::greville(&grid.ku, grid.p, iu) - u0) / (u1 - u0);
                let b = (domain::greville(&grid.kv, grid.p, iv) - v0) / (v1 - v0);
                let p = patch(a, b);
                x[grid.idx(iu, iv, 0)..][..3].copy_from_slice(&[p.x, p.y, p.z]);
            }
        }
    }
    x
}

/// The uneven grid with the border of a patch of a torus that turns by 100 degrees.
fn turning() -> (Grid, Vec<f64>) {
    let (grid, _) = uneven();
    let x = bordered(&grid, &|a, b| {
        let (turn, tilt) = (1.75 * a, 0.2 + 1.3 * b);
        let from_axis = 30.0 + 10.0 * cos(tilt);
        Vec3::new(from_axis * cos(turn), from_axis * sin(turn), 10.0 * sin(tilt))
    });
    (grid, x)
}

#[test]
fn a_spanned_surface_keeps_its_border_and_is_its_own() {
    let ways: [&dyn Fn(&Grid, &[f64]) -> Vec<f64>; 2] = [&|grid, x| grid.blended(x), &|grid, x| spanned(grid, x)];
    for (grid, x) in [uneven(), turning()] {
        for way in ways {
            let net = way(&grid, &x);
            for iu in 0..grid.cu {
                for iv in 0..grid.cv {
                    if iu == 0 || iv == 0 || iu == grid.cu - 1 || iv == grid.cv - 1 {
                        let (got, want) = (control(&grid, &net, iu, iv), control(&grid, &x, iu, iv));
                        assert!(got.dist(want) < 1e-11, "({iu}, {iv}) moved from {want:?} to {got:?}");
                    }
                }
            }
            for (a, b) in way(&grid, &net).iter().zip(&net) {
                assert!((a - b).abs() < 1e-11, "{b} became {a}");
            }
        }
    }
}

#[test]
fn the_blend_is_the_bilinear_one_of_its_border() {
    let (grid, x) = uneven();
    let blend = grid.blended(&x);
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
        assert!(point(&blend, a, b).dist(want) < 1e-12, "at the shares {a}, {b}");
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
    let net = spanned(&grid, &x);
    let at = |net: &[f64], u: f64, v: f64| grid.point(net, &grid.at(v2(u, v), 0), 0, 0);
    for i in 0..NET {
        let u = turn * i as f64 / NET as f64;
        for share in [0.0, 0.3, 1.0] {
            let want = at(&x, u, 0.0) * (1.0 - share) + at(&x, u, width) * share;
            assert!(at(&net, u, width * share).dist(want) < 1e-12, "at {u}, {share}");
        }
    }
}

#[test]
fn a_spanned_surface_does_not_depend_on_which_way_the_grid_runs() {
    let mirrored = |s: f64| 3.0 - s;
    let turned = Grid::new(5, (-1.0, 4.0), (0.0, 3.0), 7, 6).with_lines(&[1.1], &[0.4, 2.2].map(mirrored), 1);
    for (grid, x) in [uneven(), turning()] {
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
        for (a, b) in [
            (grid.blended(&x), turned.blended(&y)),
            (spanned(&grid, &x), spanned(&turned, &y)),
        ] {
            for iu in 0..grid.cu {
                for iv in 0..grid.cv {
                    let (p, q) = (control(&grid, &a, iu, iv), control(&turned, &b, iv, grid.cu - 1 - iu));
                    assert!(p.dist(q) < 1e-11, "({iu}, {iv}): {p:?} against {q:?}");
                }
            }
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

/// The radius of the section of [`turned_patch`].
const SECTION: f64 = 10.0;

/// The patch of a torus about the z axis whose section, of the radius [`SECTION`], runs from the angle `v0` to `v1`
/// at `major` from the axis and turns by `turn`; of a sphere for `major` 0. All sides held in `continuity`.
fn turned_patch(major: f64, turn: f64, (v0, v1): (f64, f64), continuity: Continuity) -> (MeowSource, Vec<FillEdge>) {
    let frame = || Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame");
    let held = |curve: Circle, (t0, t1): (f64, f64), pcurve: Line2, along: bool| MeowEdge {
        beside: Some(MeowBeside {
            face: 0,
            surface: if major > 0.0 {
                Surface::Torus(Torus::new(frame(), major, SECTION))
            } else {
                Surface::Sphere(Sphere::new(frame(), SECTION))
            },
            outward: true,
            pcurve: PCurve::Line2(pcurve),
            along,
            tol: LINEAR_RESOLUTION,
        }),
        ..edge(Curve::Circle(curve), t0, t1)
    };
    let parallel = |v: f64, along: bool| {
        let frame = Frame::new(Vec3::Z * (SECTION * sin(v)), Vec3::Z, Vec3::X).expect("a frame");
        let circle = Circle::new(frame, major + SECTION * cos(v));
        held(circle, (0.0, turn), Line2::new(v2(0.0, v), v2(1.0, 0.0)), along)
    };
    let meridian = |u: f64, along: bool| {
        let out = Vec3::new(cos(u), sin(u), 0.0);
        let frame = Frame::new(out * major, out.cross(Vec3::Z), out).expect("a frame");
        held(
            Circle::new(frame, SECTION),
            (v0, v1),
            Line2::new(v2(u, 0.0), v2(0.0, 1.0)),
            along,
        )
    };
    chain_of(vec![
        (parallel(v0, false), true, continuity),
        (meridian(turn, false), true, continuity),
        (parallel(v1, true), false, continuity),
        (meridian(0.0, true), false, continuity),
    ])
}

#[test]
fn a_section_that_turns_with_its_rails_is_the_surface_of_revolution() {
    // A ten-thousandth of the section's radius: what the conditions of the higher orders leave at their samples.
    let least = 1e-4 * SECTION;
    let held = [Continuity::G0, Continuity::G1, Continuity::G2];
    for (major, turn, section, continuities) in [
        (30.0, PI, (0.0, FRAC_PI_2), &held[..]),
        (30.0, PI, (-0.8, 0.8), &held[..]),
        (0.0, PI, (-0.7, 0.7), &held[..]),
        (30.0, 1.5 * PI, (-0.8, 0.8), &held[..1]),
    ] {
        for &continuity in continuities {
            let off = worst(&filled(&turned_patch(major, turn, section, continuity)), |p| {
                (v2(v2(p.x, p.y).length() - major, p.z).length() - SECTION).abs()
            });
            assert!(off < least, "{major}, turned by {turn}, {continuity:?}: {off} off");
        }
    }
}

#[test]
fn between_a_side_and_its_copy_moved_or_tapered_the_fill_is_ruled() {
    let bulge = [(0.0, 0.0), (7.0, 8.0), (13.0, 8.0), (20.0, 0.0)].map(|(y, z)| Vec3::new(0.0, y, z));
    for (scale, to) in [
        (1.0, Vec3::new(40.0, 0.0, 0.0)),
        (1.0, Vec3::new(40.0, 9.0, -5.0)),
        (0.6, Vec3::new(40.0, 4.0, 0.0)),
        (0.2, Vec3::new(40.0, 8.0, 3.0)),
    ] {
        // a cubic, and a line, an arc and a line with their two joints
        let copy = |p: Vec3| p * scale + to;
        let smooth = |points: [Vec3; 4]| (vec![cubic(points)], points[3]);
        let jointed = |start: Vec3, scale: f64| {
            let (first, radius, last) = (12.0 * scale, 20.0 * scale, 16.0 * scale);
            let corner = start + Vec3::Y * first;
            let round = arc(corner + Vec3::Z * radius, radius, -FRAC_PI_2, 0.6 - FRAC_PI_2);
            let from = round.curve.eval(round.t1);
            let end = from + Vec3::new(0.0, cos(0.6), sin(0.6)) * last;
            (vec![segment(start, corner), round, segment(from, end)], end)
        };
        for (name, one, two) in [
            ("a cubic", smooth(bulge), smooth(bulge.map(copy))),
            (
                "a line, an arc and a line",
                jointed(Vec3::ZERO, 1.0),
                jointed(to, scale),
            ),
        ] {
            let mut edges: Vec<(MeowEdge, bool)> = one.0.into_iter().map(|edge| (edge, true)).collect();
            edges.push((segment(one.1, two.1), true));
            edges.extend(two.0.into_iter().rev().map(|edge| (edge, false)));
            edges.push((segment(Vec3::ZERO, to), false));
            let fill = filled(&in_position(edges));
            // (the lines from side to side run along one of the two parameters)
            let off = |along_u: bool| {
                let away = |(share, fixed): (f64, f64)| {
                    let at = |t: f64| {
                        if along_u {
                            at_shares(&fill.surface, t, fixed)
                        } else {
                            at_shares(&fill.surface, fixed, t)
                        }
                    };
                    at(share).dist(at(0.0) * (1.0 - share) + at(1.0) * share)
                };
                net().map(away).fold(0.0, f64::max)
            };
            let off = f64::min(off(true), off(false));
            assert!(off < near(40.0), "{name}, {scale} times as large: {off} off the lines");
        }
    }
}

#[test]
fn two_different_sides_are_nearly_ruled_between_however_the_rails_turn_their_chord() {
    // The surface is ruled between what the sides do over the width of the fill, so that it comes the nearer to the
    // ruled one between the sides themselves the narrower it is: within a share of the 8 that their points lie high.
    const HIGH: f64 = 8.0;
    let bulge = [(0.0, 0.0), (7.0, HIGH), (13.0, HIGH), (20.0, 0.0)].map(|(y, z)| Vec3::new(0.0, y, z));
    let wave = [(0.0, 0.0), (7.0, HIGH), (13.0, -HIGH), (20.0, 0.0)];
    let widths = [(10.0, 0.02), (40.0, 0.11)];
    for ((width, share), turn) in widths.into_iter().flat_map(|w| [0.0, 0.35, 1.05].map(|turn| (w, turn))) {
        let far = wave.map(|(y, z)| Vec3::new(width, y * cos(turn) - z * sin(turn), y * sin(turn) + z * cos(turn)));
        let fill = filled(&in_position(vec![
            (segment(bulge[0], far[0]), true),
            (cubic(far), true),
            (segment(bulge[3], far[3]), false),
            (cubic(bulge), false),
        ]));
        for (a, b) in net() {
            let (from, to) = (at_shares(&fill.surface, 0.0, b), at_shares(&fill.surface, 1.0, b));
            let off = at_shares(&fill.surface, a, b).dist(from * (1.0 - a) + to * a);
            assert!(
                off < share * HIGH,
                "{width} wide, turned by {turn}, at {a}, {b}: {off} off the line"
            );
        }
    }
    // (turned further, the ruled surface folds; the sides span it all the same)
    let grid = Grid::new(5, (0.0, 1.0), (0.0, 1.0), 12, 8);
    for turn in [0.0, 1.05, 2.1, 3.0] {
        let sides = bordered(&grid, &|a, b| {
            let (one, two) = (sin(PI * b), sin(TAU * b));
            let (y, z) = (20.0 * b, 6.0 * two);
            let far = Vec3::new(40.0, y * cos(turn) - z * sin(turn), y * sin(turn) + z * cos(turn));
            Vec3::new(0.0, 20.0 * b, 6.0 * one) * (1.0 - a) + far * a
        });
        let off = moved(&spanned(&grid, &sides), &grid.blended(&sides));
        assert!(off < 1e-9, "turned by {turn}: {off} from the blend");
    }
}

/// The largest distance between the control points of two nets.
fn moved(one: &[f64], two: &[f64]) -> f64 {
    one.chunks(3)
        .zip(two.chunks(3))
        .map(|(a, b)| Vec3::new(a[0] - b[0], a[1] - b[1], a[2] - b[2]).length())
        .fold(0.0, f64::max)
}

/// How often the steps of a sweep are made finer by four: down to a two hundred thousandth of the whole way.
const FINER: usize = 6;

#[test]
fn a_spanned_surface_follows_its_sides_without_a_jump() {
    type Patch = Box<dyn Fn(f64, f64) -> Vec3>;
    // the end of a bulged strip turned about its chord by a whole turn, on rails that turn by `turn`: half way the
    // twist of the sections is half a turn from that of the rails
    let end_turned = |turn: f64| {
        move |s: f64| -> Patch {
            Box::new(move |a, b| {
                let (bulge, about) = (5.0 * sin(PI * b), TAU * s * a);
                let from_axis = 40.0 + bulge * cos(about);
                let z = 20.0 * b + bulge * sin(about);
                Vec3::new(from_axis * sin(turn * a), from_axis * cos(turn * a), z)
            })
        }
    };
    // rails along the path (t² − c, d·t) in t from −1 to 1: a cusp for c = 0 or d = 0, a loop for c > 0, where they
    // turn by a whole turn, the one way or the other with the sign of d
    let looped = |c: f64, d: f64| -> Patch {
        Box::new(move |a, b| {
            let t = 2.0 * a - 1.0;
            let bend = sin(PI * a) * b;
            Vec3::new(
                60.0 * ((t * t * t + 1.0) / 3.0 - c * (t + 1.0)) + 5.0 * sin(PI * b),
                30.0 * d * (t * t - 1.0) + 4.0 * bend,
                20.0 * b + 6.0 * bend,
            )
        })
    };
    // rails of which one bends away while the other one stays
    let apart = |s: f64| -> Patch {
        Box::new(move |a, b| {
            let bulge = 4.0 * sin(PI * b);
            Vec3::new(
                40.0 * a,
                20.0 * b + b * s * 30.0 * a * a,
                b * s * 60.0 * a * (1.0 - a) + bulge,
            )
        })
    };
    // rails that nearly meet half way
    let closing = |s: f64| -> Patch {
        Box::new(move |a, b| {
            let (turn, from_axis) = (FRAC_PI_2 * a, 30.0 + 6.0 * sin(PI * b));
            let height = 20.0 * (b - 0.5) * (1.0 - s * 0.98 * 4.0 * a * (1.0 - a));
            Vec3::new(from_axis * cos(turn), from_axis * sin(turn), height)
        })
    };
    // bowed rails that pass each other between two places at which their chord is taken, the one moving round the other by a
    // whole turn at a hundredth: the chord turns back in a step, about an axis that turns with it, and so does the section
    let passing = |s: f64| -> Patch {
        const PASS: f64 = 0.5 + 1.0 / 96.0;
        Box::new(move |a, b| {
            let chord = Vec3::new(0.01 * cos(TAU * s), 60.0 * (a - PASS), 0.01 * sin(TAU * s));
            let section = Vec3::Z * (0.5 * cos(PI * a) * sin(PI * b));
            Vec3::new(40.0 * a, 8.0 * sin(PI * a), 0.0) + chord * b + section
        })
    };
    let cases: [(&str, &dyn Fn(f64) -> Patch, f64); 8] = [
        ("an end turned, rails straight", &end_turned(0.0), 2.0),
        ("an end turned, rails turning by 150 degrees", &end_turned(2.62), 6.0),
        ("an end turned, rails turning by 200 degrees", &end_turned(3.49), 8.0),
        ("a cusp that opens to a loop", &|s| looped(0.8 * (s - 0.5), 1.0), 2.0),
        ("a loop that turns over", &|s| looped(0.3, 2.0 * (s - 0.5)), 6.0),
        ("rails that turn differently", &apart, 2.0),
        ("rails that nearly meet", &closing, 2.0),
        ("rails that pass each other", &passing, 2.0),
    ];
    let grid = Grid::new(5, (0.0, 1.0), (0.0, 1.0), 12, 8);
    for (name, patch, most) in cases {
        // the largest way of the surface over that of its sides, for `steps` from s0 to s1, and where
        let steepest = |s0: f64, s1: f64, steps: usize| {
            let mut last: Option<[Vec<f64>; 2]> = None;
            let mut worst = (0.0, s0);
            for i in 0..=steps {
                let s = s0 + (s1 - s0) * i as f64 / steps as f64;
                let sides = bordered(&grid, &*patch(s));
                let net = spanned(&grid, &sides);
                if let Some([before, from]) = &last {
                    let by = moved(before, &sides);
                    if by > 0.0 && moved(from, &net) / by > worst.0 {
                        worst = (moved(from, &net) / by, s);
                    }
                }
                last = Some([sides, net]);
            }
            worst
        };
        // round the steepest place with steps finer by four each time: a jump would grow with them, a steep way settles
        const STEPS: usize = 200;
        let (mut s0, mut s1) = (0.0, 1.0);
        let mut steep = Vec::new();
        for _ in 0..FINER {
            let (by, at) = steepest(s0, s1, STEPS);
            let reach = (s1 - s0) / 8.0;
            (s0, s1) = (f64::max(at - reach, 0.0), f64::min(at + reach, 1.0));
            steep.push(by);
        }
        let (last, before) = (steep[FINER - 1], steep[FINER - 2]);
        assert!(last < most, "{name}: {steep:?} times as far as the sides");
        assert!(last < 1.02 * before, "{name} settles: {steep:?}");
    }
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

/// A fill 82 wide and 127.6 long whose four sides arch up by 14.3, with a guide across it halfway between the short sides,
/// from the top of one long side to that of the other, its middle at the height `middle`. The surface its sides span has
/// its middle at 28.6.
fn arched_over_a_guide(middle: f64, strength: f64) -> MeowFill {
    let arch = 14.3;
    // (the middle of the cubic lies three quarters of the way to its inner control points)
    let arched = |a: Vec3, b: Vec3, by: f64| {
        let (third, up) = ((b - a) * (1.0 / 3.0), Vec3::Z * (by * 4.0 / 3.0));
        cubic([a, a + third + up, b - third + up, b])
    };
    let corners = [(-41.0, -63.8), (41.0, -63.8), (41.0, 63.8), (-41.0, 63.8)].map(|(x, y)| Vec3::new(x, y, 0.0));
    let sides = (0..4).map(|k| (arched(corners[k], corners[(k + 1) % 4], arch), true));
    let (src, chain) = in_position(sides.collect());
    let guide = arched(Vec3::new(-41.0, 0.0, arch), Vec3::new(41.0, 0.0, arch), middle - arch);
    let guide = [GuideCurve {
        curve: guide.curve,
        t0: guide.t0,
        t1: guide.t1,
    }];
    let guides = Guides {
        curves: &guide,
        strength,
    };
    meow_fill(&src, &[chain], &guides).expect("a fill")
}

#[test]
fn a_fill_whose_guide_leaves_the_spanned_surface_bends_evenly_to_it() {
    for (middle, most) in [(18.0, 0.002), (14.3, 0.004), (10.0, 0.007)] {
        let fill = arched_over_a_guide(middle, 1.0);
        let bends: Vec<f64> = (1..20)
            .map(|i| bent(&fill.surface, [0.5, i as f64 / 20.0], 1))
            .collect();
        let swing = bends.iter().copied().fold(f64::MIN, f64::max) - bends.iter().copied().fold(f64::MAX, f64::min);
        assert!(
            swing < most,
            "a guide at {middle}: the curvature along the fill changes by {swing}"
        );
    }
}

#[test]
fn a_fill_follows_its_guide_and_its_strength_without_a_jump() {
    // from below the fill of least energy to above the surface its sides span, and from no guide to a strong one
    let by_height = |t: f64| arched_over_a_guide(5.0 + 30.0 * t, 0.8);
    let by_strength = |t: f64| arched_over_a_guide(12.0, 0.9 * t);
    let ways: [(&str, &dyn Fn(f64) -> MeowFill, f64); 2] =
        [("height", &by_height, 30.0), ("strength", &by_strength, 16.6)];
    for (name, at, whole) in ways {
        let steepest = |steps: usize| {
            let fills: Vec<MeowFill> = (0..=steps).map(|i| at(i as f64 / steps as f64)).collect();
            let step = |w: &[MeowFill]| {
                let moved = net().map(|(a, b)| at_shares(&w[0].surface, a, b).dist(at_shares(&w[1].surface, a, b)));
                moved.fold(0.0, f64::max) * steps as f64 / whole
            };
            fills.windows(2).map(step).fold(0.0, f64::max)
        };
        let (coarse, fine) = (steepest(10), steepest(40));
        assert!(
            fine < 3.0 && fine < 1.5 * coarse,
            "by {name}: the fill moves by {coarse} and with finer steps by {fine} of what the guide does"
        );
    }
}

#[test]
fn a_guide_with_one_sample_more_draws_the_fill_as_before() {
    // The length of a guide changes the number of its samples, an even one leaves the middle of the fill between two of
    // them: over both heights the number changes from 21 to 20 and back.
    for from in [10.9, 17.5] {
        let steps = 40;
        let height = |i: usize| from + 0.3 * i as f64 / steps as f64;
        let middle: Vec<f64> = (0..=steps)
            .map(|i| at_shares(&arched_over_a_guide(height(i), 0.8).surface, 0.5, 0.5).z)
            .collect();
        for (i, w) in middle.windows(2).enumerate() {
            let rate = (w[1] - w[0]) / (height(i + 1) - height(i));
            assert!(
                (0.5..1.0).contains(&rate),
                "at the height {}: the fill moves by {rate} of what its guide does",
                height(i)
            );
        }
    }
}

#[test]
fn the_widest_place_along_a_way_lies_between_its_points_too() {
    // a rectangle 8 wide and 6 high: its middle is 3 from the nearest edge
    let corners = [(0.0, 0.0), (8.0, 0.0), (8.0, 6.0), (0.0, 6.0)].map(|(x, y)| v2(x, y));
    let poly = Loops2::new(vec![corners.to_vec()]);
    let across = |n: usize| {
        (0..n)
            .map(|i| v2(4.0, 6.0 * (i as f64 + 0.5) / n as f64))
            .collect::<Vec<Vec2>>()
    };
    for n in [2, 3, 8, 9, 20, 21] {
        let widest = widest_along(&poly, &across(n));
        assert!((widest - 3.0).abs() < 1e-5, "with {n} points: {widest}");
    }
    // a way that only rises to its end, one point, one beside the rectangle, and none
    let ends: [(&[Vec2], f64); 4] = [
        (&[v2(4.0, 0.5), v2(4.0, 1.0), v2(4.0, 2.0)], 2.0),
        (&[v2(4.0, 1.5)], 1.5),
        (&[v2(4.0, 1.0), v2(4.0, -5.0)], 1.0),
        (&[], 0.0),
    ];
    for (way, expected) in ends {
        let widest = widest_along(&poly, way);
        assert!((widest - expected).abs() < 1e-5, "{way:?}: {widest}");
    }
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
        folded |= regular_over(&grid, &spanned(&grid, &border)) < 0.1;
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

#[test]
fn a_fill_follows_two_sides_whose_joints_drift_apart_without_a_jump() {
    // two equal sides at first; at the end the joints of the second lie 0.7 along it, and of the detail the two have 0.8
    // in common
    const ACROSS: f64 = 40.0;
    let largest_step = |steps: usize| {
        let fill = |i: usize| {
            let apart = 0.7 * i as f64 / steps as f64;
            let two = line_arc_line(ACROSS, 12.0 + apart, (20.0, 0.6), 16.0 - apart);
            between_sides(line_arc_line(0.0, 12.0, (20.0, 0.6), 16.0), two, ACROSS).surface
        };
        let fills: Vec<NurbsSurface> = (0..=steps).map(fill).collect();
        let moved = |pair: &[NurbsSurface]| {
            net()
                .map(|(u, v)| at_shares(&pair[0], u, v).dist(at_shares(&pair[1], u, v)))
                .fold(0.0, f64::max)
        };
        fills.windows(2).map(moved).fold(0.0, f64::max)
    };
    let (five, twenty) = (largest_step(5), largest_step(20));
    assert!(
        twenty < five / 2.5,
        "a jump would stay as large: {five} in five steps, {twenty} in twenty"
    );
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

/// How many times as wide a knot interval of a fill is as the one beside it at most, over both directions.
fn most_uneven(fill: &MeowFill) -> f64 {
    let ratio = |knots: &KnotVector| {
        let mut ends = knots.knots().to_vec();
        ends.dedup_by(|a, b| (*a - *b).abs() < 1e-12);
        let widths: Vec<f64> = ends.windows(2).map(|w| w[1] - w[0]).collect();
        let ratios = widths.windows(2).map(|w| f64::max(w[0] / w[1], w[1] / w[0]));
        ratios.fold(1.0, f64::max)
    };
    f64::max(ratio(fill.surface.u_knots()), ratio(fill.surface.v_knots()))
}

#[test]
fn no_knot_interval_of_a_fill_is_much_wider_than_the_one_beside_it() {
    // a line, an arc and a line against a line; the first one down to a fiftieth of the side
    for (first, last) in [(12.0, 16.0), (4.0, 24.0), (2.0, 26.0), (0.8, 27.2)] {
        let side = line_arc_line(0.0, first, (20.0, 0.6), last);
        let along = Vec3::X * 40.0;
        let opposite = (vec![segment(along, side.1 + along)], side.1 + along);
        let uneven = most_uneven(&between_sides(side, opposite, 40.0));
        assert!(
            uneven <= GRADED_RATIO * (1.0 + 1e-9),
            "{uneven} beside a line of {first}"
        );
    }
}

#[test]
fn a_joint_is_met_by_narrow_intervals_beside_it_alone() {
    // a line of 2, an arc of radius 22 and a line against a line: the widths grow from the joints on
    let side = line_arc_line(0.0, 2.0, (22.0, 1.0), 6.0);
    let along = Vec3::X * 45.0;
    let opposite = (vec![segment(along, side.1 + along)], side.1 + along);
    let fill = between_sides(side, opposite, 45.0);
    let mut ends = fill.surface.u_knots().knots().to_vec();
    ends.dedup();
    let widths: Vec<f64> = ends.windows(2).map(|w| w[1] - w[0]).collect();
    let narrow = widths.iter().filter(|&&width| width < 0.6).count();
    assert!(narrow <= 8, "two on either side of each of the two joints: {widths:?}");
    assert!(
        widths[0] > 0.9,
        "the first interval is not halved with the one beside the joint: {widths:?}"
    );
    assert!(fill.deviation < fill.tolerance, "{} off its sides", fill.deviation);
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
fn a_jump_of_curvature_turns_with_the_sides_that_have_it() {
    const INNER: f64 = 30.0;
    // a line outward, an arc upward and a line, in the half plane through the z axis at the angle `at`
    let profile = |at: f64| {
        let out = Vec3::new(cos(at), sin(at), 0.0);
        let (from, corner) = (out * INNER, out * (INNER + 12.0));
        let frame = Frame::new(corner + Vec3::Z * 20.0, out.cross(Vec3::Z), out).expect("a frame");
        let round = edge(Curve::Circle(Circle::new(frame, 20.0)), -FRAC_PI_2, 0.6 - FRAC_PI_2);
        let raised = round.curve.eval(round.t1);
        let end = raised + (out * cos(0.6) + Vec3::Z * sin(0.6)) * 16.0;
        ([segment(from, corner), round, segment(raised, end)], end)
    };
    let rail = |end: Vec3, turn: f64| {
        let frame = Frame::new(Vec3::Z * end.z, Vec3::Z, Vec3::X).expect("a frame");
        edge(Curve::Circle(Circle::new(frame, v2(end.x, end.y).length())), 0.0, turn)
    };
    for turn in [FRAC_PI_2, PI] {
        let ((first, end), (second, _)) = (profile(0.0), profile(turn));
        let mut edges: Vec<(MeowEdge, bool)> = first.into_iter().map(|piece| (piece, true)).collect();
        edges.push((rail(end, turn), true));
        edges.extend(second.into_iter().rev().map(|piece| (piece, false)));
        edges.push((rail(Vec3::X * INNER, turn), false));
        let fill = filled(&in_position(edges));
        // every section is the first one, turned about the axis
        let flat = |p: Vec3| v2(v2(p.x, p.y).length(), p.z);
        for (a, b) in net() {
            let off = (flat(at_shares(&fill.surface, a, b)) - flat(at_shares(&fill.surface, a, 0.0))).length();
            assert!(
                off < 1e-3,
                "turned by {turn}: {off} off the surface of revolution at {a}, {b}"
            );
        }
    }
}

/// How often `values` turn from rising to falling or back, by more than a fiftieth of their range each time.
fn turning_points(values: &[f64]) -> usize {
    let (low, high) = values
        .iter()
        .fold((f64::INFINITY, f64::NEG_INFINITY), |(low, high), &v| {
            (low.min(v), high.max(v))
        });
    let least = 0.02 * (high - low);
    // the lowest and the highest value since the last turn, and the way the values go
    let (mut least_since, mut most_since, mut way, mut turns) = (values[0], values[0], 0, 0);
    for &value in values {
        (least_since, most_since) = (least_since.min(value), most_since.max(value));
        if way <= 0 && value > least_since + least {
            turns += usize::from(way < 0);
            (way, most_since) = (1, value);
        } else if way >= 0 && value < most_since - least {
            turns += usize::from(way > 0);
            (way, least_since) = (-1, value);
        }
    }
    turns
}

#[test]
fn turning_points_are_counted_without_the_noise() {
    let wave = |periods: f64| {
        (0..=200)
            .map(|i| sin(TAU * periods * f64::from(i) / 200.0))
            .collect::<Vec<f64>>()
    };
    assert_eq!(turning_points(&wave(1.0)), 2);
    assert_eq!(turning_points(&wave(3.0)), 6);
    let rising: Vec<f64> = (0..=200).map(|i| f64::from(i) + f64::from(i % 2)).collect();
    assert_eq!(turning_points(&rising), 0);
}

/// The turning points of the mean curvature on the isoline at the share `fixed` of the other parameter, away from its
/// ends.
fn turns_of_curvature(s: &NurbsSurface, along_u: bool, fixed: f64) -> usize {
    let range = s.knot_range();
    let curvature = |i: i32| {
        let share = 0.02 + 0.96 * f64::from(i) / 400.0;
        let (u, v) = if along_u { (share, fixed) } else { (fixed, share) };
        let at = |(low, high): (f64, f64), share: f64| low + (high - low) * share;
        let d = s.derivatives(at((range.min.x, range.max.x), u), at((range.min.y, range.max.y), v), 2);
        d.fundamental_forms().expect("a regular fill").mean_curvature()
    };
    turning_points(&(0..=400).map(curvature).collect::<Vec<f64>>())
}

#[test]
fn a_joint_on_one_side_adds_no_waves_to_the_curvature_of_a_fill() {
    // a line, an arc and a line against a line and against a wide arc: four sides as long as wide, and a strip
    let side = || line_arc_line(0.0, 12.0, (20.0, 0.6), 16.0);
    let wide_arc = |x: f64, end: Vec3| {
        let chord = v2(end.y, end.z);
        let (radius, along) = (60.0, chord.length());
        let half = asin(0.5 * along / radius);
        let to = chord * (1.0 / along);
        let centre = chord * 0.5 + v2(-to.y, to.x) * (radius * cos(half));
        let start = atan2(-centre.y, -centre.x);
        arc(Vec3::new(x, centre.x, centre.y), radius, start, start + 2.0 * half)
    };
    for across in [40.0, 12.0] {
        let end = Vec3::new(across, side().1.y, side().1.z);
        let far = Vec3::X * across;
        for (name, other) in [("a line", segment(far, end)), ("an arc", wide_arc(across, end))] {
            let fill = between_sides(side(), (vec![other], end), across);
            let along_u = fill.surface.u_knots().count() > fill.surface.v_knots().count();
            for share in [0.25, 0.5, 0.75] {
                let turns = turns_of_curvature(&fill.surface, along_u, share);
                assert!(
                    turns <= 1,
                    "{name} {across} apart, at {share}: {turns}, on the side 1 for its arc"
                );
            }
            let turns = turns_of_curvature(&fill.surface, !along_u, 0.5);
            assert_eq!(turns, 0, "{name} {across} apart, in the middle across");
        }
    }
}
