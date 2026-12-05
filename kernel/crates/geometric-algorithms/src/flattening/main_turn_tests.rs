//! Tests of the main turn: centred on the origin, its ends straight in the flat, wherever a patch closes around its
//! surface or a ring of patches meets itself.

use std::f64::consts::{PI, TAU};

use pm_geometry::{Cylinder, Frame, PCurveEval, Surface, SurfaceEval};
use pm_numerics::{Vec2, Vec3, sin_cos};

use super::tests::{band, beside, cone, quad};
use super::*;

/// The cylinder of radius 2 about z, its seam turned by `seam` about z.
fn turned_cylinder(seam: f64) -> Surface {
    let (s, c) = sin_cos(seam);
    Surface::Cylinder(Cylinder::new(
        Frame::new(Vec3::ZERO, Vec3::Z, Vec3::new(c, s, 0.0)).expect("a frame"),
        2.0,
    ))
}

/// The parameter u of the point at the angle `angle` about z on a surface whose seam is turned by `seam`, in [0, 2π).
fn u_of(angle: f64, seam: f64) -> f64 {
    (angle - seam).rem_euclid(TAU)
}

/// A ring of two halves of `surface` (u over [0, π] and [π, 2π], 2 high), joined along both their sides, laid out from
/// the parameters `origin` on the half that holds them.
fn halves(surface: Surface, origin: Vec2) -> Flattening {
    Flattening::new(
        vec![
            quad(surface.clone(), 0.0, PI, 2.0, [None, Some(0), None, Some(1)]),
            quad(surface, PI, TAU, 2.0, [None, Some(1), None, Some(0)]),
        ],
        vec![beside(0, 1), beside(1, 0)],
        FlatOrigin {
            patch: usize::from(origin.x >= PI),
            uv: origin,
        },
    )
    .expect("a flattening")
}

/// The place on `flat` of the point at the angle `angle` about z and the height parameter `v`, on a ring of halves
/// ([`halves`]) or a band of one patch, whose surfaces have their seams turned by `seam`.
fn place_on(flat: &Flattening, angle: f64, v: f64, seam: f64) -> (usize, Vec2) {
    let u = u_of(angle, seam);
    let f = if flat.patches().len() == 1 {
        0
    } else {
        usize::from(u >= PI)
    };
    (f, Vec2::new(u, v))
}

/// Asserts that the flattenings `flats` (each with the turn of the seam of its surfaces) lay every point of their
/// surface at the same point of the main turn, and give every point of the flat within the reach the same point of
/// space and the same turn.
fn assert_same_main_turn(flats: &[(Flattening, f64)]) {
    let (reference, seam) = &flats[0];
    let samples: Vec<(f64, f64)> = (0..36)
        .flat_map(|i| [0.3, 1.1, 1.7].map(move |v| (0.05 + TAU * f64::from(i) / 36.0, v)))
        .collect();
    for (flat, other_seam) in &flats[1..] {
        for &(angle, v) in &samples {
            let (f, uv) = place_on(reference, angle, v, *seam);
            let (g, other) = place_on(flat, angle, v, *other_seam);
            let (p, q) = (reference.point_on_main_turn(f, uv), flat.point_on_main_turn(g, other));
            assert!(
                p.coincides(q, 1e-9),
                "{angle} {v}: {p:?} against {q:?} for the seam {other_seam}"
            );
        }
        // Points of the flat over three turns, as far as they reach: on the same point of space, on the same turn.
        let r = reference.turns().motion().expect("a band");
        for &(angle, v) in &samples {
            let (f, uv) = place_on(reference, angle, v, *seam);
            for k in -1..=1 {
                let m = reference.point_on_main_turn(f, uv);
                // A copy carried beyond the reach lies over another turn.
                if !reference.turns().copy_reaches(m, k) {
                    continue;
                }
                let p = r.power(k).apply(m);
                let (a, b) = (
                    reference.place_of(p, None).expect("a place"),
                    flat.place_of(p, None).expect("a place"),
                );
                assert_eq!(
                    a.turn,
                    b.turn,
                    "{angle} {v} on turn {k}, seam {other_seam}, {:?}: {a:?} against {b:?}",
                    flat.turns()
                );
                assert_eq!(a.turn, k);
                let at = |flat: &Flattening, place: &FlatPlace| {
                    flat.patches()[place.patch].surface.eval(place.uv.x, place.uv.y)
                };
                assert!(at(reference, &a).dist(at(flat, &b)) < 1e-9, "{angle} {v} on turn {k}");
            }
        }
    }
}

#[test]
fn moving_the_seam_of_a_band_changes_no_point_of_the_main_turn() {
    // A cylinder and two cones, one turning by more than half a revolution, their seams turned about the axis; the
    // origin stays at the angle 0.4 about it.
    for surface in [
        &(|seam: f64| turned_cylinder(seam)) as &dyn Fn(f64) -> Surface,
        &|seam: f64| cone(1.0, 0.4, seam),
        &|seam: f64| cone(1.0, 0.8, seam),
    ] {
        let flats: Vec<(Flattening, f64)> = [0.0, 0.7, 2.0, 4.0]
            .into_iter()
            .map(|seam| {
                let flat = Flattening::new(
                    vec![band(surface(seam), 2.0)],
                    Vec::new(),
                    FlatOrigin {
                        patch: 0,
                        uv: Vec2::new(u_of(0.4, seam), 1.0),
                    },
                )
                .expect("a flattening");
                (flat, seam)
            })
            .collect();
        assert_same_main_turn(&flats);
    }
}

#[test]
fn moving_the_join_where_a_ring_closes_changes_no_point_of_the_main_turn() {
    // Two halves of a cylinder and of two cones, joined at angles turned about the axis, against the band of one
    // patch; the origin stays at the angle 0.4 about the axis.
    for surface in [
        &(|seam: f64| turned_cylinder(seam)) as &dyn Fn(f64) -> Surface,
        &|seam: f64| cone(1.0, 0.4, seam),
        &|seam: f64| cone(1.0, 0.8, seam),
    ] {
        let mut flats = vec![(
            Flattening::new(
                vec![band(surface(0.0), 2.0)],
                Vec::new(),
                FlatOrigin {
                    patch: 0,
                    uv: Vec2::new(0.4, 1.0),
                },
            )
            .expect("a flattening"),
            0.0,
        )];
        for seam in [0.0, 0.7, 2.0, 4.0] {
            flats.push((halves(surface(seam), Vec2::new(u_of(0.4, seam), 1.0)), seam));
        }
        assert_same_main_turn(&flats);
    }
}

#[test]
fn the_meshes_of_a_ring_lie_on_the_main_turn_once() {
    // The halves of a cone turning by more than half a revolution, joined at 2 and 2 + π, the origin at 0.4: the main
    // turn ends at 0.4 ± π about the axis, inside the second half, whose mesh is cut there. Together the laid meshes
    // cover the band once.
    let alpha = 0.8;
    let flat = halves(cone(1.0, alpha, 2.0), Vec2::new(u_of(0.4, 2.0), 1.0));
    // The band of one patch whose seam lies at the first join, its mesh with the corners of both halves.
    let whole = Flattening::new(
        vec![band(cone(1.0, alpha, 0.0), 2.0)],
        Vec::new(),
        FlatOrigin {
            patch: 0,
            uv: Vec2::new(0.4, 1.0),
        },
    )
    .expect("a flattening");
    let area = |laid: &LaidMesh| -> f64 {
        laid.triangles
            .as_chunks::<3>()
            .0
            .iter()
            .map(|t| {
                let [a, b, c] = [0, 1, 2].map(|k| laid.flat[t[k] as usize]);
                (b - a).cross(c - a) / 2.0
            })
            .sum()
    };
    let grid = |u0: f64, u1: f64, columns: u32| {
        let rows = 3;
        let corners: Vec<Vec2> = (0..=rows)
            .flat_map(|j| {
                (0..=columns).map(move |i| {
                    Vec2::new(
                        u0 + (u1 - u0) * f64::from(i) / f64::from(columns),
                        2.0 * f64::from(j) / f64::from(rows),
                    )
                })
            })
            .collect();
        let at = |i: u32, j: u32| j * (columns + 1) + i;
        let triangles: Vec<u32> = (0..rows)
            .flat_map(|j| {
                (0..columns).flat_map(move |i| {
                    [
                        at(i, j),
                        at(i + 1, j),
                        at(i + 1, j + 1),
                        at(i, j),
                        at(i + 1, j + 1),
                        at(i, j + 1),
                    ]
                })
            })
            .collect();
        (corners, triangles)
    };
    let mut total = 0.0;
    let mut cut = 0;
    for (f, (u0, u1)) in [(0, (0.0, PI)), (1, (PI, TAU))] {
        let (corners, triangles) = grid(u0, u1, 12);
        let laid = flat.laid_mesh(f, &corners, &triangles);
        for t in laid.triangles.as_chunks::<3>().0 {
            let middle = (laid.flat[t[0] as usize] + laid.flat[t[1] as usize] + laid.flat[t[2] as usize]) * (1.0 / 3.0);
            assert!(flat.turns().coordinate(middle).abs() < 0.5, "{f}: {middle:?}");
        }
        total += area(&laid);
        cut += laid.cuts.len();
    }
    let (corners, triangles) = grid(2.0, 2.0 + TAU, 24);
    let expected = area(&whole.laid_mesh(0, &corners, &triangles));
    assert!((total - expected).abs() < 1e-6 * expected, "{total} against {expected}");
    assert_eq!(
        cut, 2,
        "the end on either side of the main turn, both in the second half"
    );
}

#[test]
fn a_turn_of_the_flat_is_that_of_its_coordinate() {
    // Turns about a point, by less and by more than half a revolution: the coordinate is the angle from the origin over
    // that of R, within the reach; a copy that reaches lies a turn on in it.
    let mut copies = 0;
    for alpha in [0.4, 0.8] {
        let flat = whole_cone(alpha, 0.4);
        let turns = flat.turns();
        let Turns::About { angle, .. } = turns else {
            panic!("turns about a point")
        };
        let r = turns.motion().expect("a band");
        assert!(turns.coordinate(Vec2::ZERO).abs() < 1e-12, "the origin is at 0");
        for du in [-2.0, -0.3, 0.3, 2.0] {
            let uv = Vec2::new(0.4 + du, 1.0);
            let p = flat.point_on_main_turn(0, uv);
            let c = turns.coordinate(p);
            // The point du about the axis from the origin turns du · sin α about the image of the apex, in the
            // direction of R where a period on along u is a turn on.
            let along = f64::from(flat.turn_at(0, uv + Vec2::new(TAU, 0.0)) - flat.turn_at(0, uv));
            assert_eq!(along.abs(), 1.0);
            assert!(
                (c - along * du * sin_cos(alpha).0 / angle.abs()).abs() < 1e-9,
                "α {alpha}, {du}: {c}"
            );
            assert_eq!(turns.turn_of(p), 0);
            for k in [-1, 1] {
                if turns.copy_reaches(p, k) {
                    let copy = r.power(k).apply(p);
                    assert!(
                        (turns.coordinate(copy) - (c + f64::from(k))).abs() < 1e-9,
                        "α {alpha}, {du}, {k}"
                    );
                    assert_eq!(turns.turn_of(copy), k);
                    copies += 1;
                }
            }
        }
    }
    assert!(copies > 0, "some copy reaches");
    // Without R every point is on turn 0.
    assert_eq!(Turns::None.turn_of(Vec2::new(1e6, -3.0)), 0);
    assert_eq!(Turns::None.coordinate(Vec2::new(1e6, -3.0)), 0.0);
}

/// The band of the cone of half angle `alpha`, laid out from u = `origin`.
fn whole_cone(alpha: f64, origin: f64) -> Flattening {
    Flattening::new(
        vec![band(cone(1.0, alpha, 0.0), 2.0)],
        Vec::new(),
        FlatOrigin {
            patch: 0,
            uv: Vec2::new(origin, 1.0),
        },
    )
    .expect("a flattening")
}

#[test]
fn a_curve_that_ends_on_the_cut_is_not_cut_again_at_its_end() {
    // A turn of 1.4π about the origin, the main turn about +y, the cut along −y; an arc about the centre from the
    // origin's direction to the cut, half a revolution, ending on the cut within the rounding of its parameter.
    let turns = Turns::About {
        motion: pm_numerics::Motion2::rotation_about(Vec2::ZERO, 1.4 * PI),
        center: Vec2::ZERO,
        angle: 1.4 * PI,
        middle: PI / 2.0,
    };
    let arc = pm_geometry::PCurve::Circle2(pm_geometry::Circle2::new(
        pm_geometry::Frame2::new(Vec2::ZERO, Vec2::X, Vec2::Y),
        2.0,
    ));
    let range = (PI / 2.0, 1.5 * PI);
    // It meets the cut only at its end, which is no crossing; one that crosses it is.
    assert!(
        ray_crossings(&arc, range, Vec2::ZERO, &[cut_direction(PI / 2.0)])
            .expect("meets")
            .is_empty()
    );
    let crossing = ray_crossings(&arc, (PI / 2.0, 1.6 * PI), Vec2::ZERO, &[cut_direction(PI / 2.0)]).expect("meets");
    assert_eq!(crossing.len(), 1);
    assert!((crossing[0] - 1.5 * PI).abs() < 1e-12);
    // Within the reach as it lies, in one part.
    assert_eq!(
        turns.parts_in_reach(&arc, range, PI / 2.0).expect("meets"),
        vec![(range, 0)]
    );
    // Its copies within the reach: no part of a copy is a sliver at the end; on turn 0 the whole arc, on turn −1 the
    // part whose copy lies within half a revolution of the middle, from 0.9π on, against copy_reaches at its middle.
    for k in -2..=2 {
        let parts = turns.copy_ranges(&arc, range, k).expect("meets");
        for &(lo, hi) in &parts {
            assert!(!pm_numerics::same_parameter(lo, hi), "turn {k}: a sliver {lo} {hi}");
            assert!(turns.copy_reaches(arc.eval((lo + hi) / 2.0), k));
        }
        match k {
            0 => assert_eq!(parts, vec![range]),
            -1 => {
                assert_eq!(parts.len(), 1);
                assert!(
                    (parts[0].0 - 0.9 * PI).abs() < 1e-12 && parts[0].1 == range.1,
                    "{parts:?}"
                );
            }
            _ => assert!(parts.is_empty(), "turn {k}: {parts:?}"),
        }
    }
}
