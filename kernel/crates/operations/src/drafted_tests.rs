//! Tests of the drafted extrusion: for every kind of corner (two lines, a line and an arc, two arcs, a tangential
//! join) and for holes, outward and inward, up and down, the result checked, tessellated and measured against the
//! volume of its cross sections, which the rule of the draft gives in closed form; an ellipse and splines joined
//! tangentially and a periodic spline alone, whose side faces are their swept rulings, against the parallel curves of
//! the profile; and the failures: an edge or a corner that the draft moves to nothing, moved edges that meet, a swept
//! ruling that folds, a sharp corner beside a spline.

use std::f64::consts::{FRAC_PI_2, PI, TAU};

use std::sync::Arc;

use pm_geometry::{Circle, Curve, CurveEval, Ellipse, FIT_TRUE_ACCURACY, Frame, KnotVector, NurbsCurve, Surface};
use pm_naming::Token;
use pm_numerics::{Vec3, acos, sin_cos, sqrt, tan};
use pm_topology::{Direction, World};

use crate::prelude::*;
use crate::sweep_tests::{assert_volume, checked, half_disc, polygon};
use crate::tests::{circle, entity, faces_only, name, rectangle, segment, sheet};
use crate::{ProfileLoop, ProfileSegment, SweepError};

/// The intervals of Simpson's rule over the height: the areas of the cross sections are smooth in the height, so the
/// rule is exact to the last digits that [`assert_volume`] compares.
const SIMPSON_INTERVALS: usize = 2000;

/// The integral of `area` over [0, h] by Simpson's rule with [`SIMPSON_INTERVALS`] intervals.
fn integrated(area: impl Fn(f64) -> f64, h: f64) -> f64 {
    let n = SIMPSON_INTERVALS;
    let step = h / n as f64;
    let inner: f64 = (1..n)
        .map(|i| {
            let weight = if i % 2 == 1 { 4.0 } else { 2.0 };
            weight * area(i as f64 * step)
        })
        .sum();
    (area(0.0) + inner + area(h)) * step / 3.0
}

/// Extrudes `loops` by `height` along z with `taper`; the volume and the number of faces of the checked result, and
/// the kinds of its side faces and side edges.
fn drafted(loops: &[ProfileLoop], height: f64, taper: f64) -> Result<(f64, usize, World), SweepError> {
    let mut world = World::new();
    let sheet = sheet(&mut world, loops);
    let solid = world.extrude_drafted(
        sheet,
        Vec3::new(0.0, 0.0, height),
        taper,
        name(Token::Body, 2),
        faces_only,
    )?;
    let (volume, faces) = checked(&mut world, sheet, solid);
    Ok((volume, faces, world))
}

/// The number of faces of `world` on cones and of edges on NURBS curves (the conics of the corners beside arcs).
fn cones_and_conics(world: &World) -> (usize, usize) {
    let cones = world
        .faces()
        .iter()
        .filter(|(_, f)| matches!(f.surface(), Surface::Cone(_)))
        .count();
    let conics = world
        .edges()
        .iter()
        .filter(|(_, e)| matches!(e.curve(), Curve::Nurbs(_)))
        .count();
    (cones, conics)
}

#[test]
fn a_square_drafted_outward_or_inward_is_a_frustum_of_a_pyramid() {
    // A side 4, 3 high, each side moving by 1: from 4 × 4 to 6 × 6 or to 2 × 2, h/3 · (A₁ + A₂ + √(A₁ A₂)).
    for height in [3.0, -3.0] {
        let (outward, faces, world) = drafted(&[rectangle(4.0, 4.0)], height, 1.0 / 3.0).expect("a frustum");
        assert_volume(outward, 16.0 + 36.0 + 24.0);
        assert_eq!((faces, cones_and_conics(&world)), (6, (0, 0)), "planes, lines");
        let (inward, _, _) = drafted(&[rectangle(4.0, 4.0)], height, -1.0 / 3.0).expect("a frustum");
        assert_volume(inward, 16.0 + 4.0 + 8.0);
    }
}

#[test]
fn a_circle_drafted_is_a_frustum_of_a_cone() {
    let k = tan(10.0_f64.to_radians());
    for taper in [k, -k] {
        let (volume, faces, world) =
            drafted(&[circle(Vec3::ZERO, 2.0, Direction::Along)], 3.0, taper).expect("a frustum");
        let r = 2.0 + 3.0 * taper;
        assert_volume(volume, PI * 3.0 / 3.0 * (4.0 + 2.0 * r + r * r));
        assert_eq!((faces, cones_and_conics(&world).0), (3, 1));
    }
}

#[test]
fn a_hole_moves_against_its_face_and_narrows_where_the_face_grows() {
    let outer = circle(Vec3::ZERO, 3.0, Direction::Along);
    let hole = circle(Vec3::ZERO, 1.0, Direction::Against);
    for taper in [0.2, -0.2] {
        let (volume, faces, _) = drafted(&[outer.clone(), hole.clone()], 2.0, taper).expect("a ring");
        let area = |s: f64| {
            let (outer, inner) = (3.0 + taper * s, 1.0 - taper * s);
            PI * (outer * outer - inner * inner)
        };
        assert_volume(volume, integrated(area, 2.0));
        assert_eq!(faces, 4);
    }
}

/// The stadium of two half circles of radius `r` about (0, 0) and (`l`, 0) joined tangentially by two lines.
fn stadium(l: f64, r: f64) -> ProfileLoop {
    let arc = |centre: Vec3, from: f64, n: u32| {
        let frame = Frame::new(centre, Vec3::Z, Vec3::X).expect("not parallel");
        ProfileSegment {
            curve: Curve::Circle(Circle::new(frame, r)),
            t0: from,
            t1: from + PI,
            direction: Direction::Along,
            name: entity(n),
        }
    };
    let corners = vec![
        Vec3::new(0.0, -r, 0.0),
        Vec3::new(l, -r, 0.0),
        Vec3::new(l, r, 0.0),
        Vec3::new(0.0, r, 0.0),
    ];
    ProfileLoop {
        segments: vec![
            segment(corners[0], corners[1], 1),
            arc(Vec3::new(l, 0.0, 0.0), -FRAC_PI_2, 2),
            segment(corners[2], corners[3], 3),
            arc(Vec3::ZERO, FRAC_PI_2, 4),
        ],
        corners,
    }
}

#[test]
fn a_stadium_keeps_its_tangential_joins_as_generators() {
    // Convex without corners: the moved boundary is the parallel curve, of the area A + P·δ + π·δ² (Steiner).
    let (l, r) = (4.0, 1.0);
    let (area, perimeter) = (2.0 * r * l + PI * r * r, 2.0 * l + TAU * r);
    for taper in [0.25, -0.25] {
        let (volume, faces, world) = drafted(&[stadium(l, r)], 2.0, taper).expect("a drafted stadium");
        let at = |s: f64| {
            let d = taper * s;
            area + perimeter * d + PI * d * d
        };
        assert_volume(volume, integrated(at, 2.0));
        assert_eq!(
            (faces, cones_and_conics(&world)),
            (6, (2, 0)),
            "two cones, the joins along generators"
        );
        let smooth = world.edges().iter().filter(|(_, e)| e.is_smooth()).count();
        assert_eq!(smooth, 4, "the side edges at the tangential joins");
    }
}

#[test]
fn a_half_disc_meets_its_diameter_in_parabolas() {
    // The half disc x ≥ 0 of radius 2: at a distance δ moved outward, the disc of radius 2 + δ beyond the line x = −δ,
    // R²·acos(−δ/R) + δ·√(R² − δ²); the same formula holds inward with δ < 0.
    for taper in [0.3, -0.3] {
        let (volume, faces, world) = drafted(&[half_disc(2.0)], 2.0, taper).expect("a drafted half disc");
        let at = |s: f64| {
            let d = taper * s;
            let r = 2.0 + d;
            r * r * acos(-d / r) + d * sqrt(r * r - d * d)
        };
        assert_volume(volume, integrated(at, 2.0));
        assert_eq!(
            (faces, cones_and_conics(&world)),
            (4, (1, 2)),
            "a cone and a plane meet in conics"
        );
    }
}

/// The lens where the discs of radius `r` about (−a, 0) and (a, 0) overlap: the arc of the first disc on the right,
/// that of the second on the left, meeting at (0, ±√(r² − a²)).
fn lens(a: f64, r: f64) -> ProfileLoop {
    let y = sqrt(r * r - a * a);
    let half = acos(a / r);
    let arc = |centre: Vec3, middle: f64, n: u32| {
        let frame = Frame::new(centre, Vec3::Z, Vec3::X).expect("not parallel");
        ProfileSegment {
            curve: Curve::Circle(Circle::new(frame, r)),
            t0: middle - half,
            t1: middle + half,
            direction: Direction::Along,
            name: entity(n),
        }
    };
    ProfileLoop {
        segments: vec![arc(Vec3::new(-a, 0.0, 0.0), 0.0, 1), arc(Vec3::new(a, 0.0, 0.0), PI, 2)],
        corners: vec![Vec3::new(0.0, -y, 0.0), Vec3::new(0.0, y, 0.0)],
    }
}

#[test]
fn two_arcs_meet_in_conics_of_the_plane_where_their_cones_meet() {
    // The moved lens is the overlap of the moved discs of radius R at the distance 2a: 2R²·acos(a/R) − 2a·√(R² − a²).
    let (a, r) = (1.0, 3.0);
    for taper in [0.4, -0.4] {
        let (volume, faces, world) = drafted(&[lens(a, r)], 2.0, taper).expect("a drafted lens");
        let at = |s: f64| {
            let big = r + taper * s;
            2.0 * big * big * acos(a / big) - 2.0 * a * sqrt(big * big - a * a)
        };
        assert_volume(volume, integrated(at, 2.0));
        assert_eq!((faces, cones_and_conics(&world)), (4, (2, 2)));
    }
}

#[test]
fn a_loop_that_closes_in_a_point_ends_at_its_apex() {
    // Moved inward by 1 per unit of height, 3 high: the square of side 4 closes at the height 2 in a pyramid, the
    // circle of radius 2 there in a cone, the triangle of side 6 at its inradius √3 in a pyramid of 9√3 · √3 / 3.
    let (pyramid, faces, _) = drafted(&[rectangle(4.0, 4.0)], 3.0, -1.0).expect("a pyramid");
    assert_volume(pyramid, 16.0 * 2.0 / 3.0);
    assert_eq!(faces, 5, "the base and four triangles, no cap at the end");
    let (cone, faces, _) = drafted(&[circle(Vec3::ZERO, 2.0, Direction::Along)], 3.0, -1.0).expect("a cone");
    assert_volume(cone, PI * 4.0 * 2.0 / 3.0);
    assert_eq!(faces, 2);
    let triangle = polygon(&[
        Vec3::ZERO,
        Vec3::new(6.0, 0.0, 0.0),
        Vec3::new(3.0, 3.0 * sqrt(3.0), 0.0),
    ]);
    let (pyramid, faces, _) = drafted(&[triangle], 3.0, -1.0).expect("a pyramid");
    assert_volume(pyramid, 9.0);
    assert_eq!(faces, 4);
    // Moved outward by 1, the hole of radius 1 in the disc of radius 3 closes at the height 1 in the apex of its cone,
    // and the cap at the height 2 has no hole: ∫ π(3 + s)² over [0, 2] less ∫ π(1 − s)² over [0, 1].
    let outer = circle(Vec3::ZERO, 3.0, Direction::Along);
    let hole = circle(Vec3::ZERO, 1.0, Direction::Against);
    let (volume, faces, _) = drafted(&[outer, hole], 2.0, 1.0).expect("a disc whose hole closes");
    assert_volume(volume, PI * 97.0 / 3.0);
    assert_eq!(faces, 4);
}

#[test]
fn a_draft_that_moves_an_edge_or_a_corner_to_nothing_fails_with_the_edge() {
    // A rectangle 2 × 4 moved inward by 1 at the height 2: its short sides vanish where a ridge remains.
    let ridge = drafted(&[rectangle(2.0, 4.0)], 2.0, -0.5).map(|(v, ..)| v);
    assert!(matches!(ridge, Err(SweepError::DraftCollapses(_))), "{ridge:?}");
    // The diameter of a half disc of radius 2 moved inward by 2: the moved line misses the moved circle, and the arc
    // shrinks to its centre.
    let half = drafted(&[half_disc(2.0)], 2.0, -1.0).map(|(v, ..)| v);
    assert!(matches!(half, Err(SweepError::DraftCollapses(_))), "{half:?}");
    // A square that closes before the end around a hole, which grows into it.
    let square = rectangle(4.0, 4.0);
    let hole = circle(Vec3::new(2.0, 2.0, 0.0), 0.5, Direction::Against);
    let around = drafted(&[square, hole], 3.0, -1.0).map(|(v, ..)| v);
    assert!(matches!(around, Err(SweepError::DraftCrosses(..))), "{around:?}");
}

#[test]
fn a_hole_that_grows_past_the_outer_loop_on_every_side_fails() {
    // A ring one wide: moved by less than half its width it stays, by half its width its loops lie on each other, and
    // by more they have passed each other and meet nowhere at the end.
    let ring = || {
        [
            circle(Vec3::ZERO, 10.0, Direction::Along),
            circle(Vec3::ZERO, 9.0, Direction::Against),
        ]
    };
    let (volume, ..) = drafted(&ring(), 4.0, -0.1).expect("the ring stays 0.2 wide");
    // ∫ π((10 − s/10)² − (9 + s/10)²) over [0, 4] = 19 π ∫ (1 − s/5).
    assert_volume(volume, 19.0 * PI * 2.4);
    for height in [5.0, 10.0, 40.0] {
        let crossed = drafted(&ring(), height, -0.1).map(|(v, ..)| v);
        assert!(
            matches!(crossed, Err(SweepError::DraftCrosses(..))),
            "{height}: {crossed:?}"
        );
    }
    // The same with corners, and with a hole in a corner that leaves the outer loop.
    let square = |low: f64, high: f64, back: bool| {
        let mut points = [(low, low), (high, low), (high, high), (low, high)].map(|(x, y)| Vec3::new(x, y, 0.0));
        if back {
            points.reverse();
        }
        polygon(&points)
    };
    let walls = [square(0.0, 20.0, false), square(1.0, 19.0, true)];
    for (height, holds) in [(4.0, true), (10.0, false), (40.0, false)] {
        let wall = drafted(&walls, height, -0.1).map(|(v, ..)| v);
        assert_eq!(wall.is_ok(), holds, "{height}: {wall:?}");
        if !holds {
            assert!(matches!(wall, Err(SweepError::DraftCrosses(..))), "{height}: {wall:?}");
        }
    }
}

#[test]
fn moved_edges_that_meet_fail_with_both() {
    // A ring of side 10 around a cavity of 6 × 6, open through a neck 1 wide at the top: moved outward by 1, the walls of
    // the neck pass each other, while every edge keeps a length.
    let c = polygon(&[
        Vec3::ZERO,
        Vec3::new(10.0, 0.0, 0.0),
        Vec3::new(10.0, 10.0, 0.0),
        Vec3::new(5.5, 10.0, 0.0),
        Vec3::new(5.5, 8.0, 0.0),
        Vec3::new(8.0, 8.0, 0.0),
        Vec3::new(8.0, 2.0, 0.0),
        Vec3::new(2.0, 2.0, 0.0),
        Vec3::new(2.0, 8.0, 0.0),
        Vec3::new(4.5, 8.0, 0.0),
        Vec3::new(4.5, 10.0, 0.0),
        Vec3::new(0.0, 10.0, 0.0),
    ]);
    let crossing = drafted(std::slice::from_ref(&c), 2.0, 0.5).map(|(v, ..)| v);
    assert!(matches!(crossing, Err(SweepError::DraftCrosses(..))), "{crossing:?}");
    // Moved by 1/4, the neck stays half as wide: the area grows by the perimeter 66 times δ, less δ² at each of the four
    // concave and more δ² at each of the eight convex corners of the mitred boundary.
    let (volume, faces, _) = drafted(&[c], 2.0, 0.125).expect("the neck stays open");
    let at = |s: f64| {
        let d = 0.125 * s;
        (100.0 - 36.0 - 2.0) + 66.0 * d + 4.0 * d * d
    };
    assert_volume(volume, integrated(at, 2.0));
    assert_eq!(faces, 14);
}

/// The number of faces of `world` on sweep surfaces: the swept rulings of ellipses and splines.
fn swept_rulings(world: &World) -> usize {
    world
        .faces()
        .iter()
        .filter(|(_, f)| matches!(f.surface(), Surface::Sweep(_)))
        .count()
}

/// Asserts that `volume` is that of the cross sections, `exact`, within what the fit of the moved copies of ellipses
/// and splines in the plane of the cap at the end, of the length `rim` at the height `height`, may move the cap: the
/// band between the fit and the moved copy, [`FIT_TRUE_ACCURACY`] wide, times the height.
fn assert_volume_with_fitted_cap(volume: f64, exact: f64, rim: f64, height: f64) {
    let band = FIT_TRUE_ACCURACY * rim * height;
    assert!(
        (volume - exact).abs() <= band + 1e-8 * exact,
        "volume {volume} against {exact}, beyond the band {band}"
    );
}

/// The length of the curve over [t0, t1] by the composite Simpson rule over [`SIMPSON_INTERVALS`] intervals of the
/// speed `speed`, smooth over the range.
fn length_of(speed: impl Fn(f64) -> f64, t0: f64, t1: f64) -> f64 {
    integrated(|s| speed(t0 + s), t1 - t0)
}

/// The ellipse of the semi-axes `a` along x and `b` along y about the origin, the one edge of a loop.
fn ellipse(a: f64, b: f64) -> ProfileLoop {
    let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    ProfileLoop {
        segments: vec![ProfileSegment {
            curve: Curve::Ellipse(Ellipse::new(frame, a, b)),
            t0: 0.0,
            t1: TAU,
            direction: Direction::Along,
            name: entity(1),
        }],
        corners: vec![],
    }
}

#[test]
fn an_ellipse_drafted_is_its_parallel_curve_swept_up_to_the_end() {
    // Convex without corners: the moved boundary at the height s is the parallel curve at the distance δ = k·s, of the
    // area A + P·δ + π·δ² (Steiner); inward as long as |δ| stays short of the smallest radius of curvature b²/a = 4/3.
    let (a, b) = (3.0, 2.0);
    let perimeter = length_of(
        |t| {
            let (s, c) = sin_cos(t);
            sqrt(a * a * s * s + b * b * c * c)
        },
        0.0,
        TAU,
    );
    for height in [2.0, -2.0] {
        for taper in [0.25, -0.25] {
            let (volume, faces, world) = drafted(&[ellipse(a, b)], height, taper).expect("a drafted ellipse");
            let at = |s: f64| {
                let d = taper * s;
                PI * a * b + perimeter * d + PI * d * d
            };
            let top = perimeter + TAU * taper * height.abs();
            assert_volume_with_fitted_cap(volume, integrated(at, height.abs()), top, height.abs());
            assert_eq!((faces, swept_rulings(&world)), (3, 1), "two caps and the swept ruling");
        }
    }
}

/// The cubic Bézier curve through the control points `points`, a segment of a loop named by the entity `n`.
fn bezier(points: [Vec3; 4], n: u32) -> ProfileSegment {
    let knots =
        Arc::new(KnotVector::new(3, vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0], false).expect("a Bézier piece"));
    let curve = NurbsCurve::new(knots, points.to_vec(), vec![1.0; 4]).expect("four control points");
    ProfileSegment {
        curve: Curve::Nurbs(Arc::new(curve)),
        t0: 0.0,
        t1: 1.0,
        direction: Direction::Along,
        name: entity(n),
    }
}

/// The stadium of the lines from (0, −r) to (l, −r) and from (l, r) to (0, r), joined tangentially at both ends by the
/// cubic Bézier lobes through (l, ∓r), (l + c, ∓r), (l + c, ±r), (l, ±r) and back: each lobe is x = l + 3c·t(1 − t),
/// y = r·(6t² − 4t³ − 1), convex, of the area 6cr/5 beside its chord.
fn spline_stadium(l: f64, r: f64, c: f64) -> ProfileLoop {
    let corners = vec![
        Vec3::new(0.0, -r, 0.0),
        Vec3::new(l, -r, 0.0),
        Vec3::new(l, r, 0.0),
        Vec3::new(0.0, r, 0.0),
    ];
    let right = [
        corners[1],
        Vec3::new(l + c, -r, 0.0),
        Vec3::new(l + c, r, 0.0),
        corners[2],
    ];
    let left = [corners[3], Vec3::new(-c, r, 0.0), Vec3::new(-c, -r, 0.0), corners[0]];
    ProfileLoop {
        segments: vec![
            segment(corners[0], corners[1], 1),
            bezier(right, 2),
            segment(corners[2], corners[3], 3),
            bezier(left, 4),
        ],
        corners,
    }
}

#[test]
fn splines_joined_tangentially_keep_their_joins_as_rulings() {
    // Convex and C1: the moved boundary is the parallel curve, of the area A + P·δ + π·δ² (Steiner), inward as long as
    // |δ| stays short of the smallest radius of curvature of a lobe, 3c²/(4r) = 0.75 at its ends.
    let (l, r, c) = (4.0, 1.0, 1.0);
    let lobe = length_of(
        |t| {
            let (dx, dy) = (3.0 * c * (1.0 - 2.0 * t), 12.0 * r * t * (1.0 - t));
            sqrt(dx * dx + dy * dy)
        },
        0.0,
        1.0,
    );
    let (area, perimeter) = (2.0 * r * l + 2.0 * 1.2 * c * r, 2.0 * l + 2.0 * lobe);
    for taper in [0.25, -0.25] {
        let (volume, faces, world) = drafted(&[spline_stadium(l, r, c)], 2.0, taper).expect("a drafted stadium");
        let at = |s: f64| {
            let d = taper * s;
            area + perimeter * d + PI * d * d
        };
        let rims = 2.0 * lobe + TAU * taper * 2.0;
        assert_volume_with_fitted_cap(volume, integrated(at, 2.0), rims, 2.0);
        assert_eq!(
            (faces, swept_rulings(&world)),
            (6, 2),
            "two caps, two planes and two swept rulings"
        );
        let smooth = world.edges().iter().filter(|(_, e)| e.is_smooth()).count();
        assert_eq!(smooth, 4, "the side edges at the tangential joins, the rulings there");
    }
}

/// The intervals of the composite Simpson rule per span of the periodic spline of [`spline_ring`]: its speed is smooth
/// within a span, so the rule is exact there to the last digits that [`assert_volume_with_fitted_cap`] compares.
const SIMPSON_PER_SPAN: usize = 400;

/// The periodic cubic B-spline over the six control points (3 cos φ, 2 sin φ) at φ = k · 60°, its knots at the sixths
/// of [0, 1]: a convex ring, the one edge of a loop.
fn spline_ring() -> (Curve, ProfileLoop) {
    let points: Vec<Vec3> = (0..6)
        .map(|k| {
            let (s, c) = sin_cos(f64::from(k) * TAU / 6.0);
            Vec3::new(3.0 * c, 2.0 * s, 0.0)
        })
        .collect();
    let knots = (0..=6).map(|k| f64::from(k) / 6.0).collect();
    let knots = Arc::new(KnotVector::new(3, knots, true).expect("a periodic cubic"));
    let curve = Curve::Nurbs(Arc::new(
        NurbsCurve::new(knots, points, vec![1.0; 6]).expect("six control points"),
    ));
    let ring = ProfileLoop {
        segments: vec![ProfileSegment {
            curve: curve.clone(),
            t0: 0.0,
            t1: 1.0,
            direction: Direction::Along,
            name: entity(1),
        }],
        corners: vec![],
    };
    (curve, ring)
}

#[test]
fn a_periodic_spline_drafted_is_its_parallel_curve_swept_up_to_the_end() {
    // A convex ring of one periodic spline: the moved boundary at the height s is its parallel curve at δ = k·s, of the
    // area A + P·δ + π·δ² (Steiner), A and P of the spline by the composite Simpson rule per span.
    let (curve, ring) = spline_ring();
    let simpson = |f: &dyn Fn(f64) -> f64| -> f64 {
        (0..6)
            .map(|span| {
                let t0 = f64::from(span) / 6.0;
                integrated_over(f, t0, t0 + 1.0 / 6.0, SIMPSON_PER_SPAN)
            })
            .sum()
    };
    let area = simpson(&|t| {
        let (p, d) = (curve.eval(t), curve.derivative(t));
        0.5 * (p.x * d.y - p.y * d.x)
    });
    let perimeter = simpson(&|t| curve.derivative(t).length());
    for taper in [0.1, -0.1] {
        let (volume, faces, world) = drafted(std::slice::from_ref(&ring), 2.0, taper).expect("a drafted ring");
        let at = |s: f64| {
            let d = taper * s;
            area + perimeter * d + PI * d * d
        };
        let top = perimeter + TAU * taper * 2.0;
        assert_volume_with_fitted_cap(volume, integrated(at, 2.0), top, 2.0);
        assert_eq!((faces, swept_rulings(&world)), (3, 1), "two caps and the swept ruling");
    }
}

/// The integral of `f` over [t0, t1] by the composite Simpson rule with `n` intervals, `n` even.
fn integrated_over(f: &dyn Fn(f64) -> f64, t0: f64, t1: f64, n: usize) -> f64 {
    let step = (t1 - t0) / n as f64;
    let inner: f64 = (1..n)
        .map(|i| {
            let weight = if i % 2 == 1 { 4.0 } else { 2.0 };
            weight * f(t0 + i as f64 * step)
        })
        .sum();
    (f(t0) + inner + f(t1)) * step / 3.0
}

#[test]
fn a_swept_ruling_that_folds_or_a_sharp_corner_beside_a_spline_fails() {
    // The ellipse 3 × 1 has the radius of curvature b²/a = 1/3 at the ends of its long axis: moved inward by 0.5 its
    // parallel curve turns back there, the swept ruling folds.
    let folded = drafted(&[ellipse(3.0, 1.0)], 2.0, -0.25).map(|(v, ..)| v);
    assert!(matches!(folded, Err(SweepError::DraftCollapses(_))), "{folded:?}");
    // A spline that meets the lines beside it at corners: the side edge there has no construction.
    let corners = vec![
        Vec3::new(0.0, 0.0, 0.0),
        Vec3::new(4.0, 0.0, 0.0),
        Vec3::new(4.0, 3.0, 0.0),
    ];
    let spline = [
        corners[2],
        Vec3::new(3.0, 4.0, 0.0),
        Vec3::new(0.0, 2.0, 0.0),
        corners[0],
    ];
    let sharp = ProfileLoop {
        segments: vec![
            segment(corners[0], corners[1], 1),
            segment(corners[1], corners[2], 2),
            bezier(spline, 3),
        ],
        corners,
    };
    let refused = drafted(&[sharp], 2.0, 0.1).map(|(v, ..)| v);
    assert!(matches!(refused, Err(SweepError::Unsupported(_, 0))), "{refused:?}");
}
