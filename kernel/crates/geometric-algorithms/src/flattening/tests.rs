//! Tests of the flattening: the cases of the tables of the Surface Sketch for developable patches, given as data.

use std::f64::consts::{FRAC_PI_2, FRAC_PI_4, PI, TAU};

use pm_geometry::{
    Circle2, Cone, Cylinder, Frame, Frame2, KnotVector, Line2, Nurbs, PCurve, PCurveEval, Plane, Surface, SurfaceEval,
};
use pm_numerics::{FIT_ACCURACY, LINEAR_RESOLUTION, Vec2, Vec3, same_parameter, sin_cos};

use super::strain::STRAIN_ACCURACY_SHARE;
use super::*;

/// A lane over [0, `length`] of the line from `from` in the direction `direction` (unit), run forward or backwards.
pub(super) fn lane(from: Vec2, direction: Vec2, length: f64, backwards: bool, join: Option<usize>) -> FlatLane {
    FlatLane {
        pcurve: PCurve::Line2(Line2::new(from, direction)),
        range: (0.0, length),
        backwards,
        join,
        ring: false,
    }
}

/// The lane of a ring, an edge without vertices: from `from` along `direction` over a period of 2π, alone in its loop.
pub(super) fn around(from: Vec2, direction: Vec2, backwards: bool) -> FlatLane {
    FlatLane {
        ring: true,
        ..lane(from, direction, TAU, backwards, None)
    }
}

/// The lane from `a` to `b` over [0, 1], forward.
pub(super) fn segment(a: Vec2, b: Vec2, join: Option<usize>) -> FlatLane {
    FlatLane {
        pcurve: PCurve::Line2(Line2::new(a, b - a)),
        range: (0.0, 1.0),
        backwards: false,
        join,
        ring: false,
    }
}

/// The lane from `b` to `a`, given as the line from `a` to `b` run backwards: the other side of a join made with
/// [`segment`] from `a` to `b`.
pub(super) fn back(a: Vec2, b: Vec2, join: Option<usize>) -> FlatLane {
    FlatLane {
        backwards: true,
        ..segment(a, b, join)
    }
}

/// The plane z = 0 with u along x and v along y.
pub(super) fn ground() -> Surface {
    Surface::Plane(Plane::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame")))
}

/// A patch of `surface` along it, with one loop.
pub(super) fn patch(surface: Surface, lanes: Vec<FlatLane>) -> FlatPatch {
    FlatPatch {
        surface,
        against: false,
        loops: vec![lanes],
        winds: None,
    }
}

/// The rectangle [x0, x1] × [y0, y1] of the plane z = 0, counterclockwise from (x0, y0), with the joins of its sides
/// bottom, right, top and left.
pub(super) fn rectangle(x0: f64, y0: f64, x1: f64, y1: f64, joins: [Option<usize>; 4]) -> FlatPatch {
    let (a, b, c, d) = (
        Vec2::new(x0, y0),
        Vec2::new(x1, y0),
        Vec2::new(x1, y1),
        Vec2::new(x0, y1),
    );
    patch(
        ground(),
        vec![
            segment(a, b, joins[0]),
            segment(b, c, joins[1]),
            segment(c, d, joins[2]),
            segment(d, a, joins[3]),
        ],
    )
}

/// The cylinder of radius `r` about z through the origin, u = 0 along x.
pub(super) fn cylinder(r: f64) -> Surface {
    Surface::Cylinder(Cylinder::new(
        Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame"),
        r,
    ))
}

/// The band of `surface` around its period in u over v ∈ [0, `height`]: the ring at v = 0 forward, the one at
/// v = `height` backwards.
pub(super) fn band(surface: Surface, height: f64) -> FlatPatch {
    FlatPatch {
        surface,
        against: false,
        loops: vec![
            vec![around(Vec2::ZERO, Vec2::X, false)],
            vec![around(Vec2::new(0.0, height), Vec2::X, true)],
        ],
        winds: Some(0),
    }
}

/// The cone about z with the radius `r` at v = 0 and the half angle `alpha`, its seam turned by `seam` about z.
pub(super) fn cone(r: f64, alpha: f64, seam: f64) -> Surface {
    let (s, c) = sin_cos(seam);
    let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::new(c, s, 0.0)).expect("a frame");
    Surface::Cone(Cone::new(frame, r, alpha))
}

/// The length of the image on its surface of the segment from `p` to `q` of the flat, summed over `n` parts.
fn length_on_surface(flat: &Flattening, p: Vec2, q: Vec2, n: usize) -> f64 {
    let mut length = 0.0;
    let mut before: Option<Vec3> = None;
    let mut near = None;
    for i in 0..=n {
        let at = p + (q - p) * (i as f64 / n as f64);
        let place = flat.place_of(at, near.as_ref()).expect("a place");
        let point = flat.patches()[place.patch].surface.eval(place.uv.x, place.uv.y);
        if let Some(b) = before {
            length += (point - b).length();
        }
        before = Some(point);
        near = Some(place);
    }
    length
}

#[test]
fn a_rectangle_of_a_plane_lies_flat_as_it_is() {
    let flat = Flattening::new(
        vec![rectangle(0.0, 0.0, 4.0, 2.0, [None; 4])],
        Vec::new(),
        FlatOrigin {
            patch: 0,
            uv: Vec2::new(1.0, 0.5),
        },
    )
    .expect("a flattening");
    assert_eq!(flat.turns(), Turns::None);
    assert!(flat.point(0, Vec2::new(1.0, 0.5)).coincides(Vec2::ZERO, 1e-12));
    assert!(flat.point(0, Vec2::new(3.0, 1.5)).coincides(Vec2::new(2.0, 1.0), 1e-12));
    assert_eq!(flat.boundary().len(), 4);
    for curve in flat.boundary() {
        assert!(curve.exact && matches!(curve.curve, PCurve::Line2(_)));
        let PCurve::Line2(line) = &curve.curve else {
            unreachable!()
        };
        assert!(
            (line.direction().length() - 1.0).abs() < 1e-14,
            "a line of the flat has a unit direction"
        );
    }
    assert!((flat.extent().diagonal() - pm_numerics::sqrt(20.0)).abs() < 1e-12);
    assert_eq!(
        flat.largest_change(),
        None,
        "an unrolled patch keeps every length and angle"
    );
}

#[test]
fn the_flat_looks_at_a_patch_against_its_surface_from_its_side() {
    // The same rectangle seen from below: its loop runs clockwise in the parameter plane, and the flat mirrors it.
    let (a, b, c, d) = (
        Vec2::new(0.0, 0.0),
        Vec2::new(0.0, 2.0),
        Vec2::new(4.0, 2.0),
        Vec2::new(4.0, 0.0),
    );
    let mut below = patch(
        ground(),
        vec![
            segment(a, b, None),
            segment(b, c, None),
            segment(c, d, None),
            segment(d, a, None),
        ],
    );
    below.against = true;
    let flat = Flattening::new(
        vec![below],
        Vec::new(),
        FlatOrigin {
            patch: 0,
            uv: Vec2::new(1.0, 0.5),
        },
    )
    .expect("a flattening");
    assert!(flat.is_mirrored(0));
    // S_u goes to +x; +v, which lies to the left of S_u seen from above, lies to the right seen from below.
    assert!(flat.point(0, Vec2::new(2.0, 0.5)).coincides(Vec2::new(1.0, 0.0), 1e-12));
    assert!(
        flat.point(0, Vec2::new(1.0, 1.5))
            .coincides(Vec2::new(0.0, -1.0), 1e-12)
    );
}

#[test]
fn a_plate_around_a_drilled_hole_lies_flat_in_one_piece() {
    let mut plate = rectangle(0.0, 0.0, 4.0, 2.0, [None; 4]);
    let hole = Circle2::new(Frame2::new(Vec2::new(2.0, 1.0), Vec2::X, Vec2::Y), 0.5);
    plate.loops.push(vec![FlatLane {
        pcurve: PCurve::Circle2(hole),
        range: (0.0, TAU),
        backwards: true,
        join: None,
        ring: true,
    }]);
    let flat = Flattening::new(
        vec![plate],
        Vec::new(),
        FlatOrigin {
            patch: 0,
            uv: Vec2::new(1.0, 0.5),
        },
    )
    .expect("a flattening");
    assert_eq!(flat.turns(), Turns::None);
    let circles: Vec<&FlatCurve> = flat
        .boundary()
        .iter()
        .filter(|c| matches!(c.curve, PCurve::Circle2(_)))
        .collect();
    assert_eq!(circles.len(), 1, "the hole stays a circle");
    assert!(circles[0].exact);
    // The middle of the hole lies beyond the patch, a point of the plate on it.
    let middle = flat.place_of(Vec2::new(1.0, 0.5), None).expect("a place");
    assert!(!middle.on_patch && middle.uv.coincides(Vec2::new(2.0, 1.0), 1e-12));
    let beside = flat.place_of(Vec2::new(1.7, 0.5), None).expect("a place");
    assert!(beside.on_patch && beside.turn == 0);
}

/// The plane z = 0 for x <= 0, a quarter cylinder of radius 1 about the line x = 0, z = -1 along y, and the plane
/// x = 1 below it, each 1 wide along y: a strip bent down by a right angle, flattened from (−1, 0.5) on the plane.
pub(super) fn strip() -> Flattening {
    let top = Surface::Plane(Plane::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame")));
    let fillet = Surface::Cylinder(Cylinder::new(
        Frame::new(Vec3::new(0.0, 0.0, -1.0), Vec3::Y, Vec3::Z).expect("a frame"),
        1.0,
    ));
    let side = Surface::Plane(Plane::new(
        Frame::new(Vec3::new(1.0, 0.0, -1.0), Vec3::X, -Vec3::Z).expect("a frame"),
    ));
    let o = Vec2::ZERO;
    let patches = vec![
        patch(
            top,
            vec![
                segment(Vec2::new(-2.0, 0.0), o, None),
                segment(o, Vec2::Y, Some(0)),
                segment(Vec2::Y, Vec2::new(-2.0, 1.0), None),
                segment(Vec2::new(-2.0, 1.0), Vec2::new(-2.0, 0.0), None),
            ],
        ),
        patch(
            fillet,
            vec![
                segment(o, Vec2::new(FRAC_PI_2, 0.0), None),
                segment(Vec2::new(FRAC_PI_2, 0.0), Vec2::new(FRAC_PI_2, 1.0), Some(1)),
                segment(Vec2::new(FRAC_PI_2, 1.0), Vec2::Y, None),
                back(o, Vec2::Y, Some(0)),
            ],
        ),
        patch(
            side,
            vec![
                segment(o, Vec2::new(2.0, 0.0), None),
                segment(Vec2::new(2.0, 0.0), Vec2::new(2.0, 1.0), None),
                segment(Vec2::new(2.0, 1.0), Vec2::Y, None),
                back(o, Vec2::Y, Some(1)),
            ],
        ),
    ];
    let joins = vec![
        FlatJoin {
            sides: [(0, 0, 1), (1, 0, 3)],
        },
        FlatJoin {
            sides: [(1, 0, 1), (2, 0, 3)],
        },
    ];
    let origin = FlatOrigin {
        patch: 0,
        uv: Vec2::new(-1.0, 0.5),
    };
    Flattening::new(patches, joins, origin).expect("a flattening")
}

#[test]
fn a_plane_a_fillet_and_a_plane_unroll_into_one_straight_strip() {
    let flat = strip();
    assert_eq!(flat.turns(), Turns::None);
    let far = flat.point(2, Vec2::new(1.0, 0.5));
    assert!(
        far.coincides(Vec2::new(2.0 + FRAC_PI_2, 0.0), 2.0 * LINEAR_RESOLUTION),
        "{far:?}"
    );
    // A straight line across the fillet keeps its length on the patches.
    let (p, q) = (Vec2::new(0.0, 0.3), Vec2::new(2.0 + FRAC_PI_2, -0.2));
    let on = length_on_surface(&flat, p, q, 4000);
    assert!(
        (on - (q - p).length()).abs() < 1e-5,
        "{on} against {}",
        (q - p).length()
    );
    // Every boundary curve is exact: lines on the planes, lines across the fillet.
    assert!(flat.boundary().iter().all(|c| c.exact));
}

/// The band of a cylinder of radius 2, one patch winding around it.
pub(super) fn cylinder_band(origin_u: f64) -> Flattening {
    Flattening::new(
        vec![band(cylinder(2.0), 3.0)],
        Vec::new(),
        FlatOrigin {
            patch: 0,
            uv: Vec2::new(origin_u, 1.0),
        },
    )
    .expect("a flattening")
}

#[test]
fn a_band_around_a_cylinder_lies_in_turns_side_by_side() {
    let flat = cylinder_band(0.3);
    let Turns::Beside(r) = flat.turns() else {
        panic!("turns side by side, got {:?}", flat.turns())
    };
    assert!(r.shift().coincides(Vec2::new(TAU * 2.0, 0.0), 1e-9), "{:?}", r.shift());
    assert!(r.angle().abs() < 1e-12);
    // One turn on: the same place, on turn 1.
    let p = Vec2::new(TAU * 2.0 + 0.5, 0.25);
    let place = flat.place_of(p, None).expect("a place");
    assert_eq!(place.turn, 1);
    assert!(place.on_patch);
    assert!(flat.point_of(&place).coincides(p, 1e-9));
    let back = flat.place_of(Vec2::new(0.5, 0.25), None).expect("a place");
    assert_eq!(back.turn, 0);
    assert!((back.uv.x - place.uv.x).abs() < 1e-9 && (back.uv.y - place.uv.y).abs() < 1e-9);
    // Above the band, beyond the patch.
    assert!(!flat.place_of(Vec2::new(0.0, 2.5), None).expect("a place").on_patch);
    // The rings are lines along x, exact.
    assert!(
        flat.boundary()
            .iter()
            .all(|c| c.exact && matches!(c.curve, PCurve::Line2(_)))
    );
}

#[test]
fn every_point_of_an_edge_has_a_place_and_what_lies_beside_the_boundary_has_none() {
    // Three times the linear resolution beyond an edge is no longer on it.
    let beside = 3.0 * LINEAR_RESOLUTION;
    let flats = [
        strip(),
        cylinder_band(0.3),
        cylinder_halves(),
        cone_band(0.0),
        cone_halves(0.4, 1.0),
    ];
    for (n, flat) in flats.iter().enumerate() {
        // The same on the turn beside, as far as the flat reaches.
        for (k, edge) in [0, 1]
            .into_iter()
            .flat_map(|k| flat.lanes_in_reach().iter().map(move |e| (k, e)))
        {
            let turned = flat.turns().power(k);
            let bounds = flat.boundary_in_reach().contains(edge);
            let (t0, t1) = edge.range;
            let at = |share: f64| turned.apply(edge.point(t0 + (t1 - t0) * share));
            for share in [0.0, 0.1, 0.25, 0.37, 0.5, 0.61, 0.75, 0.93, 1.0] {
                let p = at(share);
                if !flat.reaches(p) {
                    continue;
                }
                let place = flat
                    .place_with_edges(p)
                    .unwrap_or_else(|| panic!("no place on {:?} of flat {n}", edge.lane));
                assert!(
                    place.on_patch && flat.point_of(&place).coincides(p, LINEAR_RESOLUTION),
                    "{place:?}"
                );
                let along = (at(share + 1e-3) - at(share - 1e-3)).normalized().expect("a direction");
                // The patch lies left of its edges.
                let out = if edge.backwards {
                    along.perpendicular()
                } else {
                    -along.perpendicular()
                };
                if bounds && share > 0.0 && share < 1.0 {
                    assert!(
                        flat.place_with_edges(p + out * beside).is_none(),
                        "beyond {:?} of {n}",
                        edge.lane
                    );
                }
            }
        }
    }
}

/// Two halves of a band around a cylinder of radius 2, 3 high, joined along their sides: the second join closes the
/// way around. Flattened from (0.3, 1) on the first.
pub(super) fn cylinder_halves() -> Flattening {
    let (h, s) = (3.0, PI);
    let half = |from: f64, joins: [usize; 2]| {
        patch(
            cylinder(2.0),
            vec![
                lane(Vec2::new(from, 0.0), Vec2::X, s, false, None),
                lane(Vec2::new(from + s, 0.0), Vec2::Y, h, false, Some(joins[0])),
                lane(Vec2::new(from, h), Vec2::X, s, true, None),
                lane(Vec2::new(from, 0.0), Vec2::Y, h, true, Some(joins[1])),
            ],
        )
    };
    let patches = vec![half(0.0, [0, 1]), half(PI, [1, 0])];
    let joins = vec![
        FlatJoin {
            sides: [(0, 0, 1), (1, 0, 3)],
        },
        FlatJoin {
            sides: [(1, 0, 1), (0, 0, 3)],
        },
    ];
    Flattening::new(
        patches,
        joins,
        FlatOrigin {
            patch: 0,
            uv: Vec2::new(0.3, 1.0),
        },
    )
    .expect("a flattening")
}

#[test]
fn two_halves_of_a_cylinder_go_around_by_the_same_motion_as_the_whole() {
    let flat = cylinder_halves();
    let whole = cylinder_band(0.3);
    let (Turns::Beside(r), Turns::Beside(w)) = (flat.turns(), whole.turns()) else {
        panic!("turns side by side")
    };
    assert!(
        r.shift().coincides(w.shift(), 1e-9),
        "{:?} against {:?}",
        r.shift(),
        w.shift()
    );
}

#[test]
fn the_turns_of_a_band_do_not_depend_on_where_its_seam_lies() {
    // The same band with its loops starting half a turn later: every point of the flat lies on the same place.
    let a = cylinder_band(0.3);
    let mut shifted = band(cylinder(2.0), 3.0);
    for l in &mut shifted.loops {
        l[0].pcurve = PCurve::Line2(Line2::new(l[0].pcurve.eval(0.0) + Vec2::new(PI, 0.0), Vec2::X));
    }
    let b = Flattening::new(
        vec![shifted],
        Vec::new(),
        FlatOrigin {
            patch: 0,
            uv: Vec2::new(0.3, 1.0),
        },
    )
    .expect("a flattening");
    for p in [
        Vec2::new(-10.0, 0.5),
        Vec2::new(5.0, -0.5),
        Vec2::new(30.0, 1.0),
        Vec2::new(-40.0, 0.0),
    ] {
        let (pa, pb) = (
            a.place_of(p, None).expect("a place"),
            b.place_of(p, None).expect("a place"),
        );
        assert_eq!(pa.turn, pb.turn, "at {p:?}");
        let surface = cylinder(2.0);
        assert!(surface.eval(pa.uv.x, pa.uv.y).dist(surface.eval(pb.uv.x, pb.uv.y)) < 1e-9);
    }
}

/// The band of a cone frustum (radius 1 at v = 0, half angle 0.4, height 2 along the generator), seam turned by
/// `seam`, the origin at the same point of space for every seam.
pub(super) fn cone_band(seam: f64) -> Flattening {
    Flattening::new(
        vec![band(cone(1.0, 0.4, seam), 2.0)],
        Vec::new(),
        FlatOrigin {
            patch: 0,
            uv: Vec2::new(0.5 - seam, 1.0),
        },
    )
    .expect("a flattening")
}

#[test]
fn a_band_around_a_cone_lies_in_turns_about_the_image_of_its_apex() {
    let flat = cone_band(0.0);
    let Turns::About {
        motion, center, angle, ..
    } = flat.turns()
    else {
        panic!("turns about a point, got {:?}", flat.turns())
    };
    let sin = sin_cos(0.4).0;
    assert!((angle.abs() - TAU * sin).abs() < 1e-9, "{angle}");
    assert!((motion.angle() - angle).abs() < 1e-9);
    // The apex lies 1 / sin α + 1 along the generator from the origin, to its side (the origin's S_u is +x).
    assert!((center.length() - (1.0 / sin + 1.0)).abs() < 1e-9, "{center:?}");
    assert!(center.x.abs() < 1e-9);
    // The rings are arcs about the apex, exact.
    assert!(
        flat.boundary()
            .iter()
            .all(|c| c.exact && matches!(c.curve, PCurve::Circle2(_)))
    );
    // A point one turn on lies on the same place.
    let p = flat.point(0, Vec2::new(0.9, 0.5));
    let q = motion.apply(p);
    let (a, b) = (
        flat.place_of(p, None).expect("a place"),
        flat.place_of(q, None).expect("a place"),
    );
    assert!(a.on_patch && b.on_patch);
    assert_eq!(b.turn - a.turn, 1);
    assert!((a.uv.x - b.uv.x).abs() < 1e-9 && (a.uv.y - b.uv.y).abs() < 1e-9);
}

/// The band of the cone of [`cone`] with the half angle `alpha` (radius 1 at v = 0, height 2 along the generator) in
/// two halves, u ∈ [0, π] and [π, 2π], joined at both ends; flattened from the place at u = `origin` halfway up the
/// first.
fn cone_halves(alpha: f64, origin: f64) -> Flattening {
    let surface = || cone(1.0, alpha, 0.0);
    Flattening::new(
        vec![
            quad(surface(), 0.0, PI, 2.0, [None, Some(0), None, Some(1)]),
            quad(surface(), PI, TAU, 2.0, [None, Some(1), None, Some(0)]),
        ],
        vec![beside(0, 1), beside(1, 0)],
        FlatOrigin {
            patch: 0,
            uv: Vec2::new(origin, 1.0),
        },
    )
    .expect("a flattening")
}

#[test]
fn the_main_turn_and_the_reach_of_turns_about_a_point_are_centred_on_the_origin() {
    // A narrow cone and one whose turn is wider than half a revolution (2π · sin 0.8 ≈ 1.43π), as one Face laid out
    // from near the start of its parameters and as two halves laid out from near either end of the first half and from
    // its middle: wherever the origin is, the main turn lies within half the angle of R of it, the reach within half a
    // revolution.
    for alpha in [0.4, 0.8] {
        let mut flats = vec![(
            Flattening::new(
                vec![band(cone(1.0, alpha, 0.0), 2.0)],
                Vec::new(),
                FlatOrigin {
                    patch: 0,
                    uv: Vec2::new(0.1, 1.0),
                },
            )
            .expect("a flattening"),
            vec![(0, 0.0, TAU)],
        )];
        for origin in [0.1, FRAC_PI_2, PI - 0.1] {
            flats.push((cone_halves(alpha, origin), vec![(0, 0.0, PI), (1, PI, TAU)]));
        }
        for (flat, patches) in &flats {
            let Turns::About {
                motion,
                center,
                angle,
                middle,
            } = flat.turns()
            else {
                panic!("turns about a point")
            };
            // The middle is the angle of the origin about the centre.
            let (sin, cos) = sin_cos(middle);
            assert!(
                (-center)
                    .normalized()
                    .expect("off the centre")
                    .coincides(Vec2::new(cos, sin), 1e-12)
            );
            // Every point of the patches lies on the main turn once, within half the angle of R of the origin, where
            // its place is that of its parameters on turn 0; as laid out it lies on the turn of its parameters.
            for &(f, from, to) in patches {
                for i in 0..=24 {
                    let uv = Vec2::new(from + (to - from) * f64::from(i) / 24.0, 0.25 + 0.75 * f64::from(i % 3));
                    let p = flat.point_on_main_turn(f, uv);
                    assert!(flat.reaches(p), "α {alpha}: {uv:?} on {f}");
                    let off = unroll(atan2((p - center).y, (p - center).x), middle, TAU) - middle;
                    assert!(
                        off.abs() <= angle.abs() / 2.0 + 1e-9,
                        "α {alpha}: {uv:?} {off} off the origin"
                    );
                    let coordinate = flat.turns().coordinate(p);
                    assert!(coordinate.abs() <= 0.5 + 1e-9, "α {alpha}: {uv:?} at {coordinate}");
                    // On a join or a seam the place may lie on the patch or period beside, on an end of the main turn
                    // on the turn beside: the same point of space.
                    let place = flat.place_of(p, None).expect("a place");
                    let on_end = (coordinate.abs() - 0.5).abs() < 1e-9;
                    assert!(
                        place.on_patch && (place.turn == 0 || on_end),
                        "α {alpha}: {uv:?} at {place:?}"
                    );
                    assert!(
                        flat.point_of(&place).coincides(p, 1e-9),
                        "α {alpha}: {uv:?} at {place:?}"
                    );
                    let surface = |f: usize, uv: Vec2| flat.patches()[f].surface.eval(uv.x, uv.y);
                    assert!(
                        surface(place.patch, place.uv).dist(surface(f, uv)) < 1e-9,
                        "α {alpha}: {uv:?} at {place:?}"
                    );
                    let laid_out = motion.power(flat.turn_at(f, uv)).apply(p);
                    assert!(laid_out.coincides(flat.point(f, uv), 1e-9), "α {alpha}: {uv:?}");
                }
            }
            // The cut lies opposite the origin, and what lies on it has a place on the patches.
            let (from, direction) = flat.turns().cut().expect("turns about a point have a cut");
            assert!(from.coincides(center, 0.0));
            assert!(direction.coincides(Vec2::new(-cos, -sin), 1e-15));
            let on_cut = center + direction * center.length();
            assert!(flat.reaches(on_cut), "α {alpha}: {on_cut:?}");
            let place = flat.place_of(on_cut, None).expect("a place");
            assert!(
                place.on_patch && flat.point_of(&place).coincides(on_cut, 1e-9),
                "α {alpha}: {on_cut:?} at {place:?}"
            );
        }
    }
}

#[test]
fn a_piece_along_the_cut_ends_on_the_edges_of_the_side_it_lies_on() {
    // A line along the cut from the centre out beyond the far ring, on it and up to rounding on either side: both rings
    // cross it twice at one point of the flat, on the turns on both sides of the cut. The line passes both rings at the
    // places its own curve in the parameter plane passes them.
    let flat = cone_band(0.0);
    let (center, out) = flat.turns().cut().expect("a cone turns about its apex");
    let surface = &flat.patches()[0].surface;
    let mut sides = Vec::new();
    for off in [-1e-9, 0.0, 1e-9] {
        let start = center + out.perpendicular() * off;
        let pieces = flat
            .pieces(&PCurve::Line2(Line2::new(start, out)), (0.1, 10.0))
            .expect("pieces");
        let [piece] = &pieces[..] else {
            panic!("{off}: one piece between the rings: {pieces:?}")
        };
        for (crossing, s) in piece.ends.iter().zip([piece.range.0, piece.range.1]) {
            let crossing = crossing.expect("the line crosses the ring");
            let (_, l, k) = crossing.lane;
            let on_ring = flat.patches()[0].loops[l][k].pcurve.eval(crossing.t);
            let on_line = piece.pcurve.eval(piece.scale * s + piece.shift);
            let (ring, line) = (surface.eval(on_ring.x, on_ring.y), surface.eval(on_line.x, on_line.y));
            assert!(ring.coincides(line, CUT_TOLERANCE), "{off}: {ring:?} and {line:?}");
        }
        let middle = piece
            .pcurve
            .eval(piece.scale * (piece.range.0 + piece.range.1) / 2.0 + piece.shift);
        sides.push(surface.eval(middle.x, middle.y));
    }
    assert!(
        sides[0].dist(sides[2]) > 0.1,
        "the two sides of the cut are two places: {sides:?}"
    );
}

/// A piece of the cone of [`cone`] bounded by the parallel v = 0 from u = 0 to 1 and two lines in (u, v) that are no
/// parameter lines, meeting at (0.5, 1.5); flattened from (0.5, 0.5).
pub(super) fn oblique_cone() -> Flattening {
    let (a, b, c) = (Vec2::new(0.0, 0.0), Vec2::new(1.0, 0.0), Vec2::new(0.5, 1.5));
    let surface = cone(1.0, 0.4, 0.0);
    Flattening::new(
        vec![patch(
            surface,
            vec![segment(a, b, None), segment(b, c, None), segment(c, a, None)],
        )],
        Vec::new(),
        FlatOrigin {
            patch: 0,
            uv: Vec2::new(0.5, 0.5),
        },
    )
    .expect("a flattening")
}

#[test]
fn an_oblique_boundary_on_a_cone_is_fitted_within_the_accuracy() {
    let flat = oblique_cone();
    let fitted: Vec<&FlatCurve> = flat.boundary().iter().filter(|c| !c.exact).collect();
    assert_eq!(
        fitted.len(),
        2,
        "the two oblique sides are fitted, the parallel is exact"
    );
    for curve in fitted {
        let lane = &flat.patches()[0].loops[0][curve.lane.2];
        for i in 0..=50 {
            let t = i as f64 / 50.0;
            let exact = flat.point(0, lane.pcurve.eval(t));
            assert!((curve.point(t) - exact).length() <= FIT_ACCURACY);
        }
    }
}

#[test]
fn edges_whose_developments_differ_do_not_fit() {
    // Two bands of cylinders of radius 1 and 2 joined along their rings: the rings have different lengths.
    let mut thin = band(cylinder(1.0), 1.0);
    thin.loops[1][0].join = Some(0);
    let mut thick = band(cylinder(2.0), 1.0);
    thick.loops[0][0].join = Some(0);
    let error = Flattening::new(
        vec![thin, thick],
        vec![FlatJoin {
            sides: [(0, 1, 0), (1, 0, 0)],
        }],
        FlatOrigin {
            patch: 0,
            uv: Vec2::new(0.0, 0.5),
        },
    )
    .expect_err("the developments do not fit");
    assert_eq!(
        error,
        FlatteningError::DevelopmentsDoNotFit(vec![FlatPath {
            joins: vec![0],
            patches: vec![0, 1],
        }])
    );
}

#[test]
fn a_strip_closed_with_a_twist_has_no_two_sides() {
    // Two strips joined at both ends, the second end turned over: a band without two sides.
    let strip = |joins: [usize; 2]| {
        patch(
            ground(),
            vec![
                segment(Vec2::ZERO, Vec2::new(2.0, 0.0), None),
                segment(Vec2::new(2.0, 0.0), Vec2::new(2.0, 1.0), Some(joins[0])),
                segment(Vec2::new(2.0, 1.0), Vec2::Y, None),
                segment(Vec2::Y, Vec2::ZERO, Some(joins[1])),
            ],
        )
    };
    let mut patches = vec![strip([0, 1]), strip([1, 0])];
    // The end at x = 0 of the first runs down; the other side of the twisted join runs down as well.
    patches[0].loops[0][3] = back(Vec2::ZERO, Vec2::Y, Some(1));
    patches[1].loops[0][1] = back(Vec2::new(2.0, 1.0), Vec2::new(2.0, 0.0), Some(1));
    patches[1].loops[0][3] = back(Vec2::ZERO, Vec2::Y, Some(0));
    let joins = vec![
        FlatJoin {
            sides: [(0, 0, 1), (1, 0, 3)],
        },
        FlatJoin {
            sides: [(0, 0, 3), (1, 0, 1)],
        },
    ];
    let error = Flattening::new(
        patches,
        joins,
        FlatOrigin {
            patch: 0,
            uv: Vec2::new(1.0, 0.5),
        },
    )
    .expect_err("no two sides");
    assert_eq!(error, FlatteningError::Reflects(1));
}

/// Unit squares of the plane joined around the point (1, 1): (0, 0), (1, 0), (1, 1), and `last` as the fourth, joined
/// to the third; the first and the fourth joined if `closed`.
pub(super) fn squares(last: FlatPatch, closed: bool) -> (Vec<FlatPatch>, Vec<FlatJoin>) {
    let first = rectangle(
        0.0,
        0.0,
        1.0,
        1.0,
        [None, Some(0), if closed { Some(3) } else { None }, None],
    );
    let mut second = rectangle(1.0, 0.0, 2.0, 1.0, [None, None, Some(1), None]);
    second.loops[0][3] = back(Vec2::new(1.0, 0.0), Vec2::new(1.0, 1.0), Some(0));
    let mut third = rectangle(1.0, 1.0, 2.0, 2.0, [None, None, None, Some(2)]);
    third.loops[0][0] = back(Vec2::new(2.0, 1.0), Vec2::new(1.0, 1.0), Some(1));
    let mut patches = vec![first, second, third, last];
    patches[1].loops[0][2] = segment(Vec2::new(2.0, 1.0), Vec2::new(1.0, 1.0), Some(1));
    patches[2].loops[0][3] = segment(Vec2::new(1.0, 2.0), Vec2::new(1.0, 1.0), Some(2));
    let mut joins = vec![
        FlatJoin {
            sides: [(0, 0, 1), (1, 0, 3)],
        },
        FlatJoin {
            sides: [(1, 0, 2), (2, 0, 0)],
        },
        FlatJoin {
            sides: [(2, 0, 3), (3, 0, 1)],
        },
    ];
    if closed {
        joins.push(FlatJoin {
            sides: [(0, 0, 2), (3, 0, 0)],
        });
    }
    (patches, joins)
}

/// The fourth square: [0, 1] × [1, 2], its right side joined to the third square, its bottom joined to the first if
/// `closed`.
pub(super) fn fourth_square(closed: bool) -> FlatPatch {
    let mut fourth = rectangle(0.0, 1.0, 1.0, 2.0, [None; 4]);
    fourth.loops[0][1] = back(Vec2::new(1.0, 2.0), Vec2::new(1.0, 1.0), Some(2));
    if closed {
        fourth.loops[0][0] = back(Vec2::new(1.0, 1.0), Vec2::new(0.0, 1.0), Some(3));
    }
    fourth
}

pub(super) fn origin_in_first() -> FlatOrigin {
    FlatOrigin {
        patch: 0,
        uv: Vec2::new(0.5, 0.5),
    }
}

#[test]
fn squares_around_a_point_lie_flat_with_a_slit_or_closed() {
    let (patches, joins) = squares(fourth_square(false), false);
    let flat = Flattening::new(patches, joins, origin_in_first()).expect("the two sides of the slit only touch");
    assert_eq!(flat.turns(), Turns::None);
    let (patches, joins) = squares(fourth_square(true), true);
    let flat = Flattening::new(patches, joins, origin_in_first()).expect("a ring around an inner vertex comes back");
    assert_eq!(flat.turns(), Turns::None);
}

#[test]
fn a_patch_whose_side_crosses_another_overlaps() {
    // The fourth patch reaches down over the first: its bottom side crosses the left side of the first.
    let (a, b, c, d) = (
        Vec2::new(1.0, 1.0),
        Vec2::new(1.0, 2.0),
        Vec2::new(-0.5, 2.0),
        Vec2::new(-0.5, 0.5),
    );
    let fourth = patch(
        ground(),
        vec![
            segment(d, a, None),
            back(b, a, Some(2)),
            segment(b, c, None),
            segment(c, d, None),
        ],
    );
    let (patches, joins) = squares(fourth, false);
    let error = Flattening::new(patches, joins, origin_in_first()).expect_err("the flat lies over itself");
    assert_eq!(error, FlatteningError::Overlaps(vec![0, 3]));
}

/// A plane patch with a side that loops and crosses itself, as the image of a strip curling by more than a turn does:
/// on one side of the crossing the flat lies twice; and an origin on it.
fn curled() -> (Vec<FlatPatch>, FlatOrigin) {
    let knots =
        std::sync::Arc::new(KnotVector::new(3, vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0], false).expect("knots"));
    let points = vec![
        Vec2::ZERO,
        Vec2::new(4.0, 2.0),
        Vec2::new(-1.0, 2.0),
        Vec2::new(3.0, 0.0),
    ];
    let curl = FlatLane {
        pcurve: PCurve::Nurbs2(std::sync::Arc::new(
            Nurbs::new(knots, points, vec![1.0; 4]).expect("a curve"),
        )),
        range: (0.0, 1.0),
        backwards: true,
        join: None,
        ring: false,
    };
    let patches = vec![patch(
        ground(),
        vec![segment(Vec2::ZERO, Vec2::new(3.0, 0.0), None), curl],
    )];
    let origin = FlatOrigin {
        patch: 0,
        uv: Vec2::new(1.5, 0.2),
    };
    (patches, origin)
}

#[test]
fn a_boundary_image_that_crosses_itself_overlaps() {
    let (patches, origin) = curled();
    let error = Flattening::new(patches, Vec::new(), origin).expect_err("the flat lies over itself");
    assert_eq!(error, FlatteningError::Overlaps(vec![0]));
}

#[test]
fn a_patch_that_comes_to_lie_on_another_overlaps() {
    // A fifth square joined below the fourth lies exactly on the first.
    let mut fourth = fourth_square(false);
    fourth.loops[0][0] = back(Vec2::new(1.0, 1.0), Vec2::new(0.0, 1.0), Some(3));
    let (mut patches, mut joins) = squares(fourth, false);
    let mut fifth = rectangle(0.0, 0.0, 1.0, 1.0, [None; 4]);
    fifth.loops[0][2] = segment(Vec2::new(1.0, 1.0), Vec2::new(0.0, 1.0), Some(3));
    patches.push(fifth);
    joins.push(FlatJoin {
        sides: [(3, 0, 0), (4, 0, 2)],
    });
    let error = Flattening::new(patches, joins, origin_in_first()).expect_err("the flat lies over itself");
    let FlatteningError::Overlaps(on) = error else {
        panic!("an overlap, got {error:?}")
    };
    assert!(on.contains(&0) && on.contains(&4), "{on:?}");
}

/// The unit squares of a frame around the square [1, 2]², counterclockwise from [0, 1]²: two per quarter of the way
/// around it.
const FRAME: [(f64, f64); 8] = [
    (0.0, 0.0),
    (1.0, 0.0),
    (2.0, 0.0),
    (2.0, 1.0),
    (2.0, 2.0),
    (1.0, 2.0),
    (0.0, 2.0),
    (0.0, 1.0),
];

/// A ring of `count` unit squares of the plane around the square [1, 2]², each joined to the next along the side
/// between them and the last to the first: the squares of [`FRAME`] in order, beyond the eighth again from the first,
/// as further patches. With eight the ring closes in the plane; with two fewer or two more its last square meets its
/// first a quarter turn about the middle of the frame away, as around a corner where three or five right angles
/// meet.
///
/// # Preconditions
/// `count` is 6, 8 or 10.
fn ring_of_squares(count: usize) -> (Vec<FlatPatch>, Vec<FlatJoin>) {
    // The index of the side of the square at `from` toward the one at `to`: bottom, right, top, left.
    let side_toward = |from: (f64, f64), to: (f64, f64)| -> usize {
        match (to.0 - from.0, to.1 - from.1) {
            (dx, _) if dx > 0.5 => 1,
            (dx, _) if dx < -0.5 => 3,
            (_, dy) if dy > 0.5 => 2,
            _ => 0,
        }
    };
    let cell = |k: usize| FRAME[k % FRAME.len()];
    let corners = |(x, y): (f64, f64)| {
        [
            Vec2::new(x, y),
            Vec2::new(x + 1.0, y),
            Vec2::new(x + 1.0, y + 1.0),
            Vec2::new(x, y + 1.0),
        ]
    };
    let mut patches: Vec<FlatPatch> = (0..count)
        .map(|k| {
            let (x, y) = cell(k);
            rectangle(x, y, x + 1.0, y + 1.0, [None; 4])
        })
        .collect();
    let mut joins = Vec::new();
    for k in 0..count {
        let next = (k + 1) % count;
        // The side of square k toward the next place of the frame, from a to b, and the side of the next square
        // toward the place before it, which is that side run back: of the first square the top, onto which the
        // quarter turn about the middle of the frame takes the side of the last.
        let out = side_toward(cell(k), cell(k + 1));
        let (a, b) = (corners(cell(k))[out], corners(cell(k))[(out + 1) % 4]);
        let into = side_toward(cell(next), cell(next + FRAME.len() - 1));
        let (onto_a, onto_b) = (corners(cell(next))[(into + 1) % 4], corners(cell(next))[into]);
        patches[k].loops[0][out] = segment(a, b, Some(k));
        patches[next].loops[0][into] = back(onto_a, onto_b, Some(k));
        joins.push(FlatJoin {
            sides: [(k, 0, out), (next, 0, into)],
        });
    }
    (patches, joins)
}

#[test]
fn a_ring_about_a_point_lies_flat_short_of_a_revolution_and_overlaps_beyond_one() {
    // Eight squares around the frame close in the plane: one turn.
    let (patches, joins) = ring_of_squares(8);
    let flat = Flattening::new(patches, joins, origin_in_first()).expect("the frame lies flat");
    assert_eq!(flat.turns(), Turns::None);
    // Six come back turned by a quarter turn about the middle of the frame, which lies (1, 1) from the origin in the
    // middle of the first square: the main turn spans three quarters of a revolution about it.
    let (patches, joins) = ring_of_squares(6);
    let flat = Flattening::new(patches, joins, origin_in_first()).expect("three quarters of a revolution lie flat");
    let Turns::About { center, angle, .. } = flat.turns() else {
        panic!("a ring about a point, got {:?}", flat.turns())
    };
    assert!((center - Vec2::new(1.0, 1.0)).length() < 1e-9, "{center:?}");
    assert!((angle.abs() - 1.5 * PI).abs() < 1e-9, "{angle}");
    // Ten span a revolution and a quarter about it: the ninth square lies on the first and the tenth on the second.
    let (patches, joins) = ring_of_squares(10);
    let error = Flattening::new(patches, joins, origin_in_first()).expect_err("the flat lies over itself");
    let FlatteningError::Overlaps(on) = error else {
        panic!("an overlap, got {error:?}")
    };
    assert!(on.contains(&0) && on.contains(&8), "{on:?}");
}

/// A band of the plane that comes back moved by 1 along x: the rectangle [0, 1] × [0, 2] with the lower halves of its
/// left and right sides joined, and above them a shoulder that reaches to x = 1 + `reach`.
fn band_with_a_shoulder(reach: f64) -> Vec<FlatPatch> {
    let (a, b, c, d, e, f, g) = (
        Vec2::ZERO,
        Vec2::new(1.0, 0.0),
        Vec2::new(1.0, 1.0),
        Vec2::new(1.0 + reach, 1.0),
        Vec2::new(1.0 + reach, 2.0),
        Vec2::new(0.0, 2.0),
        Vec2::new(0.0, 1.0),
    );
    let mut lanes = vec![segment(a, b, None), segment(b, c, Some(0))];
    if reach > 0.0 {
        lanes.push(segment(c, d, None));
    }
    lanes.extend([
        segment(d, e, None),
        segment(e, f, None),
        segment(f, g, None),
        back(a, g, Some(0)),
    ]);
    vec![patch(ground(), lanes)]
}

#[test]
fn a_band_whose_copies_reach_into_each_other_overlaps_and_one_whose_copies_touch_lies_flat() {
    let origin = FlatOrigin {
        patch: 0,
        uv: Vec2::new(0.5, 0.5),
    };
    let joined = |patches: &[FlatPatch]| {
        let last = patches[0].loops[0].len() - 1;
        vec![FlatJoin {
            sides: [(0, 0, 1), (0, 0, last)],
        }]
    };
    // Without a shoulder the copies touch along the free halves of their sides: the band lies beside itself.
    let straight = band_with_a_shoulder(0.0);
    let flat = Flattening::new(straight.clone(), joined(&straight), origin).expect("the copies only touch");
    assert!(matches!(flat.turns(), Turns::Beside(_)), "{:?}", flat.turns());
    // A shoulder wider than nothing reaches into the next copy, which lies 1 further along x.
    let wide = band_with_a_shoulder(0.6);
    let error = Flattening::new(wide.clone(), joined(&wide), origin).expect_err("the copies lie over each other");
    assert_eq!(error, FlatteningError::Overlaps(vec![0]));
}

#[test]
fn the_inverse_of_the_map_gives_the_parameters_back() {
    for flat in [cylinder_band(0.3), cone_band(0.7)] {
        for uv in [Vec2::new(0.2, 0.5), Vec2::new(3.0, 1.5), Vec2::new(5.5, 0.1)] {
            let p = flat.point(0, uv);
            let back = flat.parameters(0, p, uv).expect("parameters");
            assert!(back.coincides(uv, 1e-9), "{back:?} against {uv:?}");
            let [du, dv] = flat.jacobian(0, uv);
            let h = 1e-6;
            let numeric_u = (flat.point(0, uv + Vec2::new(h, 0.0)) - flat.point(0, uv - Vec2::new(h, 0.0))) * (0.5 / h);
            let numeric_v = (flat.point(0, uv + Vec2::new(0.0, h)) - flat.point(0, uv - Vec2::new(0.0, h))) * (0.5 / h);
            assert!(du.coincides(numeric_u, 1e-6) && dv.coincides(numeric_v, 1e-6));
        }
    }
}

/// The patch of `surface` over [u0, u1] × [0, `height`], counterclockwise; its right side (u = u1) a forward lane and
/// its left side (u = u0) a lane run backwards, with the joins of the bottom, right, top and left sides.
pub(super) fn quad(surface: Surface, u0: f64, u1: f64, height: f64, joins: [Option<usize>; 4]) -> FlatPatch {
    let (a, b, c, d) = (
        Vec2::new(u0, 0.0),
        Vec2::new(u1, 0.0),
        Vec2::new(u1, height),
        Vec2::new(u0, height),
    );
    patch(
        surface,
        vec![
            segment(a, b, joins[0]),
            segment(b, c, joins[1]),
            segment(c, d, joins[2]),
            back(a, d, joins[3]),
        ],
    )
}

/// The join of the right side of patch `a` and the left side of patch `b`, both made with [`quad`].
pub(super) fn beside(a: usize, b: usize) -> FlatJoin {
    FlatJoin {
        sides: [(a, 0, 1), (b, 0, 3)],
    }
}

/// A quarter of the extrusion of a circle of radius 2 along z, and the plane y = 2 tangent to it at its end, each 1
/// high: the extrusion's development is computed. Flattened from (1, 0.5) on the plane.
pub(super) fn extrusion_and_plane() -> Flattening {
    let circle = pm_geometry::Circle::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame"), 2.0);
    let extrusion = Surface::Extrusion(std::sync::Arc::new(pm_geometry::ExtrusionSurface::new(
        pm_geometry::Curve::Circle(circle),
        Vec3::Z,
    )));
    let plane = Surface::Plane(Plane::new(
        Frame::new(Vec3::new(0.0, 2.0, 0.0), Vec3::Y, -Vec3::X).expect("a frame"),
    ));
    let patches = vec![
        quad(extrusion, 0.0, FRAC_PI_2, 1.0, [None, Some(0), None, None]),
        quad(plane, 0.0, 2.0, 1.0, [None, None, None, Some(0)]),
    ];
    Flattening::new(
        patches,
        vec![beside(0, 1)],
        FlatOrigin {
            patch: 1,
            uv: Vec2::new(1.0, 0.5),
        },
    )
    .expect("a flattening")
}

#[test]
fn a_computed_development_joins_a_plane_within_the_resolution() {
    let flat = extrusion_and_plane();
    assert!(flat.development(0).grid().is_some());
    // The two images of the join agree within the sum of the resolutions of its sides.
    for i in 0..=10 {
        let t = i as f64 / 10.0;
        let (on_extrusion, on_plane) = (flat.point(0, Vec2::new(FRAC_PI_2, t)), flat.point(1, Vec2::new(0.0, t)));
        assert!(
            on_extrusion.coincides(on_plane, 2.0 * LINEAR_RESOLUTION),
            "{on_extrusion:?} {on_plane:?}"
        );
    }
    // The far end of the quarter lies the length of its arc, π, beyond the join.
    let end = flat.point(0, Vec2::new(0.0, 0.5));
    assert!((end.length() - (1.0 + PI)).abs() < LINEAR_RESOLUTION, "{end:?}");
    let on = length_on_surface(&flat, Vec2::new(0.5, 0.2), Vec2::new(-1.0 - PI + 0.1, -0.3), 4000);
    assert!((on - (Vec2::new(0.5, 0.2) - Vec2::new(-1.0 - PI + 0.1, -0.3)).length()).abs() < 1e-5);
}

/// The sides of a stadium about z, 1 high: half cylinders of radius 1 about x = ±1 and the planes y = ±1 between them,
/// a ring of four patches; flattened from the middle of the plane y = 1.
pub(super) fn stadium() -> Flattening {
    let axis = |x: f64| {
        Surface::Cylinder(Cylinder::new(
            Frame::new(Vec3::new(x, 0.0, 0.0), Vec3::Z, Vec3::X).expect("a frame"),
            1.0,
        ))
    };
    let side = |origin: Vec3, normal: Vec3, along: Vec3| {
        Surface::Plane(Plane::new(Frame::new(origin, normal, along).expect("a frame")))
    };
    let patches = vec![
        quad(axis(1.0), -FRAC_PI_2, FRAC_PI_2, 1.0, [None, Some(0), None, Some(3)]),
        quad(
            side(Vec3::new(1.0, 1.0, 0.0), Vec3::Y, -Vec3::X),
            0.0,
            2.0,
            1.0,
            [None, Some(1), None, Some(0)],
        ),
        quad(
            axis(-1.0),
            FRAC_PI_2,
            3.0 * FRAC_PI_2,
            1.0,
            [None, Some(2), None, Some(1)],
        ),
        quad(
            side(Vec3::new(-1.0, -1.0, 0.0), -Vec3::Y, Vec3::X),
            0.0,
            2.0,
            1.0,
            [None, Some(3), None, Some(2)],
        ),
    ];
    let joins = vec![beside(0, 1), beside(1, 2), beside(2, 3), beside(3, 0)];
    Flattening::new(
        patches,
        joins,
        FlatOrigin {
            patch: 1,
            uv: Vec2::new(1.0, 0.5),
        },
    )
    .expect("a flattening")
}

#[test]
fn a_ring_of_planes_and_half_cylinders_unrolls_into_a_strip_of_turns() {
    let flat = stadium();
    let Turns::Beside(r) = flat.turns() else {
        panic!("turns side by side, got {:?}", flat.turns())
    };
    // Once around: the two planes and the two half circles.
    assert!(
        r.shift().coincides(Vec2::new(4.0 + TAU, 0.0), 4.0 * LINEAR_RESOLUTION),
        "{:?}",
        r.shift()
    );
}

#[test]
fn two_halves_of_a_cone_go_around_by_the_same_motion_as_the_whole() {
    // Cones whose flats turn by less than a half revolution (2π · sin 0.4 ≈ 0.78π), by more than a half and less than
    // two thirds (2π · sin 0.6 ≈ 1.13π), where a rotation brings a point near itself from both sides, and by more
    // (2π · sin 0.8 ≈ 1.43π): the boundary of the halves closes its rings across the joins on the turn R takes them to,
    // and the halves lie flat as the whole band does.
    for alpha in [0.4, 0.6, 0.8] {
        let halves = cone_halves(alpha, 0.5);
        let whole = Flattening::new(
            vec![band(cone(1.0, alpha, 0.0), 2.0)],
            Vec::new(),
            FlatOrigin {
                patch: 0,
                uv: Vec2::new(0.5, 1.0),
            },
        )
        .expect("a flattening");
        let (
            Turns::About {
                motion, center, angle, ..
            },
            Turns::About {
                motion: m2,
                center: c2,
                angle: a2,
                ..
            },
        ) = (halves.turns(), whole.turns())
        else {
            panic!("turns about a point")
        };
        assert!(
            (angle.abs() - TAU * sin_cos(alpha).0).abs() < 1e-9,
            "α {alpha}: {angle}"
        );
        assert!(
            center.coincides(c2, 1e-9) && (angle - a2).abs() < 1e-9 && (motion.angle() - m2.angle()).abs() < 1e-9,
            "α {alpha}: {center:?} {angle} against {c2:?} {a2}"
        );
    }
}

/// A piece of the torus about z with R = 5 and r = 1 over u ∈ [0, `width`], around its tube: its loops wind around v,
/// the lane at u = `width` towards +v and the one at u = 0 towards −v, the patch on their left.
pub(super) fn torus_band(width: f64) -> FlatPatch {
    let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame");
    FlatPatch {
        surface: Surface::Torus(pm_geometry::Torus::new(frame, 5.0, 1.0)),
        against: false,
        loops: vec![
            vec![around(Vec2::new(width, 0.0), Vec2::Y, false)],
            vec![around(Vec2::ZERO, Vec2::Y, true)],
        ],
        winds: Some(1),
    }
}

#[test]
fn a_patch_whose_loops_wind_around_v_holds_the_points_between_them_in_every_period() {
    let region = super::region::PatchRegion::new(&torus_band(FRAC_PI_2));
    for v in [0.5, 3.0, 0.5 + TAU, 3.0 - 2.0 * TAU] {
        assert!(region.holds(Vec2::new(1.0, v)), "between the loops at v = {v}");
        assert!(!region.holds(Vec2::new(2.0, v)), "beyond the loop at u = π/2, v = {v}");
        assert!(!region.holds(Vec2::new(-0.5, v)), "before the loop at u = 0, v = {v}");
    }
    // The same band laid along u holds the same points with u and v swapped.
    let along_u = band(cylinder(1.0), FRAC_PI_2);
    let region = super::region::PatchRegion::new(&along_u);
    assert!(region.holds(Vec2::new(3.0, 1.0)) && !region.holds(Vec2::new(3.0, 2.0)));
}

#[test]
fn a_band_around_the_tube_of_a_torus_lies_flat_beside_itself_strained() {
    // A quarter of a torus (R = 5, r = 1) all the way around its tube: its tube circles are geodesics and as long as
    // each other, so the flat repeats beside itself; along the axis it is 1.5 π wide inside and 3 π outside, which the
    // flat evens out by about a fifth either way.
    let origin = FlatOrigin {
        patch: 0,
        uv: Vec2::new(FRAC_PI_4, PI),
    };
    let flat = Flattening::new(vec![torus_band(FRAC_PI_2)], Vec::new(), origin).expect("a band lies flat");
    let Turns::Beside(r) = flat.turns() else {
        panic!(
            "the turns of a band of tube circles of one length lie beside each other: {:?}",
            flat.turns()
        );
    };
    assert!((r.shift().length() - TAU).abs() < 0.5, "once around the tube: {r:?}");
    let largest = flat.largest_change().expect("strained").length;
    assert!(largest > 0.1 && largest < 0.3, "largest strain {largest}");
    // The origin lies at (0, 0), and a period on the flat is moved by R.
    assert!(flat.point(0, origin.uv).length() < LINEAR_RESOLUTION);
    for u in [0.2, 1.0] {
        let (p, q) = (flat.point(0, Vec2::new(u, 1.0)), flat.point(0, Vec2::new(u, 1.0 + TAU)));
        assert!(q.coincides(r.apply(p), 1e-9), "at u = {u}");
    }
}

/// The band or patch of `patch` flattened from `uv`.
fn from_place(patch: FlatPatch, uv: Vec2) -> Result<Flattening, FlatteningError> {
    Flattening::new(vec![patch], Vec::new(), FlatOrigin { patch: 0, uv })
}

#[test]
fn an_origin_beyond_its_patch_moves_the_flat_and_keeps_its_shape() {
    // A development in closed form goes on beyond its patch, a computed and a strained one are continued from the
    // nearest place by their derivatives there: the flat from an origin beyond the patch is the one from an origin on
    // it, moved rigidly, with the nearest place where those derivatives put it.
    let circle = pm_geometry::Circle::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame"), 2.0);
    let extrusion = Surface::Extrusion(std::sync::Arc::new(pm_geometry::ExtrusionSurface::new(
        pm_geometry::Curve::Circle(circle),
        Vec3::Z,
    )));
    // The patch, a place on it, a place beyond it, the place of the patch nearest to that, and their distance in the
    // flat where it is known: that on the surface.
    let cases = [
        (
            band(cylinder(2.0), 3.0),
            Vec2::new(0.3, 1.0),
            Vec2::new(0.3, 5.0),
            Vec2::new(0.3, 3.0),
            Some(2.0),
        ),
        (
            quad(extrusion, 0.0, FRAC_PI_2, 1.0, [None; 4]),
            Vec2::new(0.5, 0.5),
            Vec2::new(-0.25, 0.5),
            Vec2::new(0.0, 0.5),
            Some(0.5),
        ),
        (
            torus_band(FRAC_PI_4),
            Vec2::new(0.4, PI),
            Vec2::new(FRAC_PI_2, PI),
            Vec2::new(FRAC_PI_4, PI),
            None,
        ),
    ];
    for (patch, on, beyond, nearest, distance) in cases {
        let of = patch.surface.clone();
        let (at, from) = (
            from_place(patch.clone(), on).expect("a flat"),
            from_place(patch, beyond).expect("a flat from beyond the patch"),
        );
        let samples = [on, nearest, on + (nearest - on) * 0.3 + Vec2::new(0.0, 0.2)];
        for a in samples {
            for b in samples {
                let [one, other] = [&at, &from].map(|flat| (flat.point(0, a) - flat.point(0, b)).length());
                assert!((one - other).abs() < LINEAR_RESOLUTION, "{of:?}: {one} against {other}");
            }
        }
        let [du, dv] = from.jacobian(0, nearest);
        let way = beyond - nearest;
        let there = from.point(0, nearest) + du * way.x + dv * way.y;
        assert!(there.length() < LINEAR_RESOLUTION, "{of:?}: the origin at {there:?}");
        assert!(
            du.y.abs() < LINEAR_RESOLUTION && du.x > 0.0,
            "{of:?}: x along u, {du:?}"
        );
        if let Some(distance) = distance {
            let measured = from.point(0, nearest).length();
            assert!((measured - distance).abs() < LINEAR_RESOLUTION, "{of:?}: {measured}");
        }
    }
}

#[test]
fn an_origin_at_the_apex_of_a_cone_or_beyond_it_has_no_place() {
    // The band of a cone of radius 1 at v = 0 that widens along v: its apex lies at v = −1 / sin α.
    let apex = -1.0 / sin_cos(0.4).0;
    let band = band(cone(1.0, 0.4, 0.0), 2.0);
    let flat = from_place(band.clone(), Vec2::new(0.5, 0.5 * apex)).expect("between the apex and the band");
    assert!((flat.point(0, Vec2::new(0.5, 0.0)).length() + 0.5 * apex).abs() < 1e-9);
    for v in [apex, 1.5 * apex] {
        let error = from_place(band.clone(), Vec2::new(0.5, v)).expect_err("no place");
        assert!(
            matches!(error, FlatteningError::OriginBeyondApex),
            "at v = {v}: {error:?}"
        );
    }
}

/// The turns about `center` by `angle` whose main turn has its middle where the origin lies.
fn about(center: Vec2, angle: f64) -> Turns {
    Turns::About {
        motion: Motion2::rotation_about(center, angle),
        center,
        angle,
        middle: atan2(-center.y, -center.x),
    }
}

/// The turns k whose copies of sampled points of `b`, within the reach and unrolled with the turn, land in `a`: what
/// [`Turns::reaching`] must hold, by sampling `b` on a grid.
fn sampled_meetings(turns: Turns, a: &Box2, b: &Box2) -> Vec<i32> {
    // The grid of samples per side and the turns tried each way.
    let (grid, tried) = (24, 40);
    let mut found = Vec::new();
    for i in 0..=grid {
        for j in 0..=grid {
            let (s, t) = (i as f64 / grid as f64, j as f64 / grid as f64);
            let x = Vec2::new(b.min.x + s * (b.max.x - b.min.x), b.min.y + t * (b.max.y - b.min.y));
            for k in -tried..=tried {
                let y = turns.power(k).apply(x);
                let lands = match turns {
                    Turns::None | Turns::Beside(_) => true,
                    Turns::About {
                        center,
                        angle,
                        middle: reach,
                        ..
                    } => {
                        let unrolled = |p: Vec2| unroll(atan2(p.y - center.y, p.x - center.x), reach, TAU);
                        let moved = unrolled(x) + k as f64 * angle;
                        (moved - reach).abs() < PI && (unrolled(y) - moved).abs() < 1e-9
                    }
                };
                if lands && a.contains(y) && !found.contains(&k) {
                    found.push(k);
                }
            }
        }
    }
    found.sort_unstable();
    found
}

#[test]
fn along_a_translation_the_turns_reaching_are_those_whose_copies_meet() {
    let turns = Turns::Beside(Motion2::translation(Vec2::new(3.0, 4.0)));
    let a = Box2::new(Vec2::new(-1.0, -1.0), Vec2::new(9.0, 2.0));
    for b in [
        Box2::new(Vec2::new(0.0, 0.0), Vec2::new(1.0, 1.0)),
        Box2::new(Vec2::new(-20.0, -20.0), Vec2::new(-19.0, -18.0)),
        Box2::new(Vec2::new(40.0, -3.0), Vec2::new(41.0, -2.0)),
    ] {
        let range = turns.reaching(&a, &b);
        let exact: Vec<i32> = (-40..=40)
            .filter(|&k| a.intersects(&b.translated(Vec2::new(3.0, 4.0) * k as f64)))
            .collect();
        for k in &exact {
            assert!(range.contains(k), "{k} in {range:?}");
        }
        for k in sampled_meetings(turns, &a, &b) {
            assert!(range.contains(&k), "{k} in {range:?}");
        }
        // The extents along and across the translation bound the copies to within a turn on either side.
        match exact.first() {
            None => assert!(range.is_empty(), "{range:?}"),
            Some(&first) => assert!(
                first - 1 <= *range.start() && *range.end() <= exact[exact.len() - 1] + 1,
                "{range:?} against {exact:?}"
            ),
        }
    }
    assert!(Turns::None.reaching(&a, &a).is_empty());
}

#[test]
fn a_copy_that_touches_the_box_reaches_it_on_both_sides_whichever_way_the_rounding_goes() {
    // The main turn of a band 2π · 5 around, and a box spanning it from end to end as the rings of its boundary do,
    // computed a hair short on one side and a hair long on the other: the turns on both sides touch it.
    let width = TAU * 5.0;
    let turns = Turns::Beside(Motion2::translation(Vec2::new(width, 0.0)));
    let main = Box2::new(Vec2::new(-width / 2.0, -2.0), Vec2::new(width / 2.0, 2.0));
    let hair = 4.0 * f64::EPSILON * width;
    let content = Box2::new(Vec2::new(-width / 2.0 + hair, -2.0), Vec2::new(width / 2.0 + hair, 2.0));
    assert_eq!(turns.reaching(&content, &main), -1..=1);
    assert_eq!(turns.reaching(&main, &content), -1..=1);
    assert_eq!(turns.shown(&content, &main), -2..=2);
    // A copy farther away than the linear resolution does not reach it.
    let apart = Box2::new(Vec2::new(-width / 2.0 + 0.1, -2.0), Vec2::new(width / 2.0 - 0.1, 2.0));
    assert_eq!(turns.reaching(&apart, &apart), 0..=0);
}

#[test]
fn about_a_rotation_the_turns_reaching_hold_every_meeting_within_the_reach() {
    let center = Vec2::new(1.0, 2.0);
    // Turns of a narrow cone, of one wider than half a revolution, and backwards.
    for angle in [0.8, 4.4, -1.3] {
        let turns = about(center, angle);
        let boxes = [
            Box2::new(Vec2::new(2.0, 2.5), Vec2::new(3.0, 3.5)),
            Box2::new(Vec2::new(-2.0, 0.0), Vec2::new(-1.0, 1.5)),
            Box2::new(Vec2::new(0.5, 1.5), Vec2::new(4.0, 2.5)),
            Box2::new(Vec2::new(-3.0, 1.0), Vec2::new(-1.5, 3.0)),
        ];
        for a in &boxes {
            for b in &boxes {
                let range = turns.reaching(a, b);
                for k in sampled_meetings(turns, a, b) {
                    assert!(range.contains(&k), "angle {angle}: {k} in {range:?} for {a:?}, {b:?}");
                }
            }
        }
        // Boxes at distances from the centre that do not overlap never meet.
        let near = Box2::new(Vec2::new(1.5, 2.0), Vec2::new(2.0, 2.5));
        let far = Box2::new(Vec2::new(10.0, 2.0), Vec2::new(11.0, 3.0));
        assert!(turns.reaching(&near, &far).is_empty());
    }
}

#[test]
fn the_copy_ranges_of_a_curve_hold_exactly_its_points_whose_copies_reach() {
    let center = Vec2::new(0.0, 5.0);
    let curves = [
        // A line across the cut of the reach, below the centre, one beside it, and a circle around the centre.
        (PCurve::Line2(Line2::new(Vec2::new(-6.0, 7.0), Vec2::X)), (0.0, 12.0)),
        (
            PCurve::Line2(Line2::new(Vec2::new(-3.0, -2.0), Vec2::new(0.6, 0.8))),
            (0.0, 9.0),
        ),
        (
            PCurve::Circle2(Circle2::new(Frame2::new(Vec2::new(1.0, 4.0), Vec2::X, Vec2::Y), 2.5)),
            (0.0, TAU),
        ),
    ];
    for angle in [0.75 * PI, 1.4 * PI, -0.6 * PI] {
        let turns = about(center, angle);
        for (curve, range) in &curves {
            for k in [-2, -1, 1, 2] {
                let parts = turns.copy_ranges(curve, *range, k).expect("intersects");
                // The samples and the distance from a cut within which a sample is not decided.
                let (samples, margin) = (200, 1e-6);
                for i in 0..=samples {
                    let t = range.0 + (range.1 - range.0) * i as f64 / samples as f64;
                    let held = parts.iter().any(|&(lo, hi)| lo + margin < t && t < hi - margin);
                    let near_cut = parts
                        .iter()
                        .any(|&(lo, hi)| (t - lo).abs() <= margin || (t - hi).abs() <= margin);
                    let reaches = turns.copy_reaches(curve.eval(t), k);
                    assert!(
                        near_cut || held == reaches,
                        "angle {angle}, turn {k}, t {t}: {held} against {reaches}"
                    );
                }
            }
        }
    }
    // Without a rotation the whole range.
    let (curve, range) = &curves[0];
    let beside = Turns::Beside(Motion2::translation(Vec2::new(4.0, 0.0)));
    assert_eq!(
        beside.copy_ranges(curve, *range, 3).expect("no intersection"),
        vec![*range]
    );
}

/// A grid mesh of `rows` × `columns` cells over [u0, u1] × [v0, v1]: its corners and its triangles, counterclockwise.
fn grid_mesh(u: (f64, f64), v: (f64, f64), columns: usize, rows: usize) -> (Vec<Vec2>, Vec<u32>) {
    let mut corners = Vec::new();
    for j in 0..=rows {
        for i in 0..=columns {
            corners.push(Vec2::new(
                u.0 + (u.1 - u.0) * i as f64 / columns as f64,
                v.0 + (v.1 - v.0) * j as f64 / rows as f64,
            ));
        }
    }
    let at = |i: usize, j: usize| (j * (columns + 1) + i) as u32;
    let mut triangles = Vec::new();
    for j in 0..rows {
        for i in 0..columns {
            triangles.extend([at(i, j), at(i + 1, j), at(i + 1, j + 1)]);
            triangles.extend([at(i, j), at(i + 1, j + 1), at(i, j + 1)]);
        }
    }
    (corners, triangles)
}

/// The signed area of the triangles of `corners`.
fn mesh_area(corners: &[Vec2], triangles: &[u32]) -> f64 {
    triangles
        .as_chunks::<3>()
        .0
        .iter()
        .map(|t| {
            let [a, b, c] = [0, 1, 2].map(|k| corners[t[k] as usize]);
            (b - a).cross(c - a) / 2.0
        })
        .sum()
}

#[test]
fn the_mesh_of_a_band_is_laid_onto_the_main_turn_cut_at_its_ends() {
    // The mesh closes at u = 0; the main turn is centred on the origin at u = 0.3, so it ends at 0.3 ± π, and the mesh
    // is cut at 0.3 + π.
    let flat = cylinder_band(0.3);
    let r = flat.turns().motion().expect("a band");
    let (uvs, triangles) = grid_mesh((0.0, TAU), (0.0, 3.0), 13, 2);
    let laid = flat.laid_mesh(0, &uvs, &triangles);
    // Every corner where its sources say, on the main turn, its point that of its parameters moved by its turn.
    for (k, uv) in laid.uvs.iter().enumerate() {
        let (a, b, w) = laid.sources[k];
        assert!(uv.coincides(uvs[a as usize] * (1.0 - w) + uvs[b as usize] * w, 1e-12));
        assert!(laid.flat[k].coincides(r.power(laid.turns[k]).apply(flat.point(0, *uv)), 1e-9));
        assert!(flat.turns().coordinate(laid.flat[k]).abs() <= 0.5 + 1e-12, "{uv:?}");
    }
    // Every triangle lies on the main turn; the pieces cover the band: the area in the flat is 2 · 2π · 3.
    for t in laid.triangles.as_chunks::<3>().0 {
        let middle = (laid.flat[t[0] as usize] + laid.flat[t[1] as usize] + laid.flat[t[2] as usize]) * (1.0 / 3.0);
        assert_eq!(flat.place_of(middle, None).expect("a place").turn, 0);
        assert!(t.iter().all(|&c| laid.turns[c as usize] == laid.turns[t[0] as usize]));
    }
    let area = mesh_area(&laid.flat, &laid.triangles);
    assert!((area - 2.0 * TAU * 3.0).abs() < 1e-9, "{area}");
    // The ends of the main turn run along both sides of the window, each over the height of the band, at u = 0.3 + π.
    assert_eq!(laid.ends.len(), 2, "one chain along each end");
    let mut lengths: [f64; 2] = [0.0, 0.0];
    for chain in &laid.ends {
        for w in chain.windows(2) {
            let (p, q) = (laid.flat[w[0] as usize], laid.flat[w[1] as usize]);
            let coordinate = flat.turns().coordinate(p);
            assert!((coordinate.abs() - 0.5).abs() < 1e-12, "{p:?}");
            assert!((flat.turns().coordinate(q) - coordinate).abs() < 1e-12);
            assert!((laid.uvs[w[0] as usize].x - (0.3 + PI)).abs() < 1e-9);
            lengths[usize::from(coordinate > 0.0)] += (q - p).length();
        }
    }
    assert!(
        (lengths[0] - 3.0).abs() < 1e-9 && (lengths[1] - 3.0).abs() < 1e-9,
        "{lengths:?}"
    );
    // The outline closes, and filled even-odd it holds the area of the band.
    let outline_area: f64 = laid
        .outline
        .iter()
        .map(|chain| {
            assert_eq!(chain.first(), chain.last());
            chain
                .windows(2)
                .map(|w| laid.flat[w[0] as usize].cross(laid.flat[w[1] as usize]) / 2.0)
                .sum::<f64>()
        })
        .sum();
    assert!((outline_area - area).abs() < 1e-9, "{outline_area} against {area}");
}

#[test]
fn a_mesh_whose_seam_lies_on_the_ends_of_the_main_turn_is_laid_as_it_is_given() {
    // The origin at u = π: the main turn ends at u = 0 and 2π, where the mesh closes. It is laid as it is, its sides
    // along its seam the cuts.
    let flat = cylinder_band(PI);
    let (uvs, triangles) = grid_mesh((0.0, TAU), (0.0, 3.0), 8, 1);
    let laid = flat.laid_mesh(0, &uvs, &triangles);
    assert_eq!(laid.triangles, triangles);
    assert_eq!(laid.uvs, uvs);
    assert!(laid.turns.iter().all(|&k| k == 0));
    assert_eq!(laid.ends.len(), 2);
    assert!(
        laid.ends.iter().all(|chain| chain.len() == 2),
        "one side of the grid along each end"
    );
    let area = mesh_area(&laid.flat, &laid.triangles);
    assert!((area - 2.0 * TAU * 3.0).abs() < 1e-9, "{area}");
}

#[test]
fn a_patch_that_does_not_wind_is_laid_as_it_is() {
    let flat = Flattening::new(
        vec![rectangle(0.0, 0.0, 4.0, 3.0, [None; 4])],
        Vec::new(),
        FlatOrigin {
            patch: 0,
            uv: Vec2::new(1.0, 1.0),
        },
    )
    .expect("a flattening");
    let (uvs, triangles) = grid_mesh((0.0, 4.0), (0.0, 3.0), 3, 2);
    let laid = flat.laid_mesh(0, &uvs, &triangles);
    assert_eq!(laid.triangles, triangles);
    assert!(laid.ends.is_empty());
    // The outline is the rectangle, once around: 2 · (3 + 2) sides of the grid.
    assert_eq!(laid.outline.len(), 1);
    assert_eq!(laid.outline[0].len(), 11);
    for (k, uv) in uvs.iter().enumerate() {
        assert!(laid.flat[k].coincides(*uv - Vec2::new(1.0, 1.0), 1e-12));
    }
    assert_eq!(flat.laid_polyline(0, &uvs[..2]).len(), 1);
}

#[test]
fn the_region_of_a_mesh_of_a_band_is_bounded_by_the_ends_of_the_main_turn_and_not_by_the_line_it_closes_on() {
    // The mesh closes at u = 0, inside the main turn centred on u = 0.3: its region is the band on the main turn, one
    // polygon, whether the mesh is fine or only two triangles over the whole turn.
    let flat = cylinder_band(0.3);
    for (columns, rows) in [(1, 1), (13, 2)] {
        let (uvs, triangles) = grid_mesh((0.0, TAU), (0.0, 3.0), columns, rows);
        let region = flat.laid_region(0, &uvs, &triangles);
        let [band] = &region[..] else {
            panic!("one polygon, not {}", region.len())
        };
        let n = band.points.len();
        assert_eq!(band.splittable, vec![false; n]);
        let area: f64 = (0..n)
            .map(|k| band.points[k].cross(band.points[(k + 1) % n]) / 2.0)
            .sum();
        assert!((area - 2.0 * TAU * 3.0).abs() < 1e-9, "{area}");
        // No side runs across the band where the mesh closes.
        let seam = flat.point_on_main_turn(0, Vec2::new(0.0, 1.0)).x;
        for k in 0..n {
            let (p, q) = (band.points[k], band.points[(k + 1) % n]);
            assert!(
                (p.x - seam).abs() > 1e-9 || (q.x - seam).abs() > 1e-9,
                "a side along the line where the mesh closes: {p:?} to {q:?}"
            );
        }
    }
}

#[test]
fn the_region_of_a_mesh_with_a_hole_is_bounded_by_both_its_loops() {
    // The grid of 3 by 3 cells over a rectangle without its middle cell: 12 sides around it, 4 around the hole, which
    // runs the other way.
    let flat = Flattening::new(
        vec![rectangle(0.0, 0.0, 3.0, 3.0, [None; 4])],
        Vec::new(),
        FlatOrigin {
            patch: 0,
            uv: Vec2::new(1.0, 1.0),
        },
    )
    .expect("a flattening");
    let (uvs, mut triangles) = grid_mesh((0.0, 3.0), (0.0, 3.0), 3, 3);
    triangles.drain(4 * 6..5 * 6);
    let region = flat.laid_region(0, &uvs, &triangles);
    let mut corners: Vec<usize> = region.iter().map(|p| p.points.len()).collect();
    corners.sort_unstable();
    assert_eq!(corners, [4, 12]);
    let parity = |x: f64, y: f64| {
        region
            .iter()
            .map(|p| p.winding(Vec2::new(x - 1.0, y - 1.0)))
            .sum::<i32>()
            % 2
    };
    assert_eq!((parity(0.5, 1.4), parity(1.5, 1.4), parity(-0.5, 1.4)), (1, 0, 0));
}

#[test]
fn a_polyline_around_a_band_is_laid_in_parts_that_end_at_the_window() {
    let flat = cylinder_band(0.3);
    let ring: Vec<Vec2> = (0..=16).map(|i| Vec2::new(TAU * i as f64 / 16.0, 1.5)).collect();
    let parts = flat.laid_polyline(0, &ring);
    assert_eq!(parts.len(), 2);
    let length: f64 = parts
        .iter()
        .flat_map(|part| part.windows(2).map(|w| (w[1] - w[0]).length()))
        .sum();
    assert!((length - 2.0 * TAU).abs() < 1e-9, "{length}");
    for p in parts.iter().flatten() {
        let place = flat.place_of(*p, None).expect("a place");
        assert!(
            place.turn == 0 || (place.uv.x - 0.3).abs() > PI - 1e-9,
            "{p:?} on turn {}",
            place.turn
        );
    }
}

#[test]
fn the_turn_across_a_join_is_zero_inside_the_main_turn_and_one_where_it_ends() {
    let (h, s) = (3.0, PI);
    let half = |from: f64, joins: [usize; 2]| {
        patch(
            cylinder(2.0),
            vec![
                lane(Vec2::new(from, 0.0), Vec2::X, s, false, None),
                lane(Vec2::new(from + s, 0.0), Vec2::Y, h, false, Some(joins[0])),
                lane(Vec2::new(from, h), Vec2::X, s, true, None),
                lane(Vec2::new(from, 0.0), Vec2::Y, h, true, Some(joins[1])),
            ],
        )
    };
    let joins = vec![
        FlatJoin {
            sides: [(0, 0, 1), (1, 0, 3)],
        },
        FlatJoin {
            sides: [(1, 0, 1), (0, 0, 3)],
        },
    ];
    let flat = Flattening::new(
        vec![half(0.0, [0, 1]), half(PI, [1, 0])],
        joins,
        FlatOrigin {
            patch: 0,
            uv: Vec2::new(0.3, 1.0),
        },
    )
    .expect("a flattening");
    let turns = [flat.join_turns[0], flat.join_turns[1]];
    assert_eq!(turns.iter().filter(|&&k| k == 0).count(), 1, "{turns:?}");
    let closing = turns.iter().position(|&k| k != 0).expect("one join closes the band");
    let k = turns[closing];
    assert_eq!(k.abs(), 1);
    // The second side moved by Rᵏ lies on the first.
    let [first, second] = flat.joins()[closing].sides;
    let image = |side: (usize, usize, usize)| {
        let lane = &flat.patches()[side.0].loops[side.1][side.2];
        flat.point(side.0, lane.pcurve.eval(lane.range.0 + 0.5))
    };
    assert!(flat.turns().power(k).apply(image(second)).coincides(image(first), 1e-9));
    // Around a point the ring of squares comes back: no join ends the main turn.
    let (patches, joins) = squares(fourth_square(true), true);
    let around = Flattening::new(patches, joins, origin_in_first()).expect("a ring around an inner vertex");
    assert!((0..around.joins().len()).all(|j| around.join_turns[j] == 0));
}

#[test]
fn about_a_rotation_the_shown_turns_fill_the_reach_and_each_shows_its_sector() {
    let center = Vec2::new(0.0, 5.0);
    let main = Box2::new(Vec2::new(-1.0, -1.0), Vec2::new(1.0, 1.0));
    for angle in [0.75 * PI, 0.3, -0.45] {
        let turns = about(center, angle);
        let shown = turns.shown(&main, &main);
        assert!(shown.contains(&0));
        // A sample of the main turn copied k turns on reaches for a shown k only, and lies in its sector.
        let samples: Vec<Vec2> = (0..=4)
            .flat_map(|i| (0..=4).map(move |j| Vec2::new(-1.0 + 0.5 * i as f64, -1.0 + 0.5 * j as f64)))
            .collect();
        for k in (shown.start() - 3)..=(shown.end() + 3) {
            for &q in &samples {
                if turns.copy_reaches(q, k) {
                    assert!(
                        shown.contains(&k),
                        "angle {angle}: turn {k} reaches at {q:?} but is not shown"
                    );
                    let (from, to) = turns.sector(k).expect("a turn that reaches has a sector");
                    let p = turns.power(k).apply(q) - center;
                    let at = unroll(atan2(p.y, p.x), (from + to) / 2.0, TAU);
                    assert!(
                        at > from - 1e-9 && at < to + 1e-9,
                        "turn {k}: {at} not in ({from}, {to})"
                    );
                }
            }
        }
        // The label of a shadow lies on it, within its sector, and the outline of the sector holds every copy that
        // reaches: out to the radius of the farthest sample.
        let radius = samples.iter().map(|q| (*q - center).length()).fold(0.0, f64::max);
        for k in shown.clone() {
            let outline = turns.sector_outline(k, radius).expect("a rotation outlines its turns");
            let label = turns.label(k, &main);
            assert!(
                turns.copy_reaches(turns.power(-k).apply(label), k),
                "turn {k}: label {label:?}"
            );
            assert!(inside(&outline, label), "turn {k}: label {label:?}");
            for &q in &samples {
                if turns.copy_reaches(q, k) {
                    assert!(inside(&outline, turns.power(k).apply(q)), "turn {k}: copy of {q:?}");
                }
            }
        }
        // The cut lies at the angle of the reach turned by half a revolution, away from the origin.
        let (at, direction) = turns.cut().expect("a rotation has a cut");
        assert!(at.coincides(center, 0.0) && direction.coincides(Vec2::new(0.0, 1.0), 1e-12));
    }
    // Without a rotation nothing is cut.
    let beside = Turns::Beside(Motion2::translation(Vec2::new(3.0, 0.0)));
    assert_eq!(beside.sector(2), None);
    assert_eq!(beside.cut(), None);
    assert_eq!(beside.sector_outline(2, 1.0), None);
    // Beside, the label of a turn is the middle of the main turn moved there.
    assert_eq!(beside.label(2, &main), Vec2::new(6.0, 0.0));
}

/// Whether `p` lies inside the polygon `outline` (crossings of a ray to +x).
fn inside(outline: &[Vec2], p: Vec2) -> bool {
    let mut crossings = 0;
    for (k, &a) in outline.iter().enumerate() {
        let b = outline[(k + 1) % outline.len()];
        if (a.y > p.y) != (b.y > p.y) && p.x < a.x + (p.y - a.y) / (b.y - a.y) * (b.x - a.x) {
            crossings += 1;
        }
    }
    crossings % 2 == 1
}

#[test]
fn the_images_of_the_lanes_and_the_box_lie_on_the_main_turn_whichever_period_the_lanes_are_given_in() {
    // The same band, its upper ring given one and two periods on.
    let shifted = |periods: f64| {
        let mut patch = band(cylinder(2.0), 3.0);
        patch.loops[1][0] = around(Vec2::new(periods * TAU, 3.0), Vec2::X, true);
        Flattening::new(
            vec![patch],
            Vec::new(),
            FlatOrigin {
                patch: 0,
                uv: Vec2::new(0.3, 1.0),
            },
        )
        .expect("a flattening")
    };
    let plain = cylinder_band(0.3);
    // The window is one turn about the origin: half the circumference on either side of x = 0.
    let half = TAU * 2.0 / 2.0;
    for flat in [shifted(1.0), shifted(2.0)] {
        for (image, expected) in flat.boundary().iter().zip(plain.boundary()) {
            let (start, end) = image.ends();
            let middle = image.point((image.range.0 + image.range.1) / 2.0);
            assert!(middle.x > -half - 1e-9 && middle.x < half + 1e-9, "{middle:?}");
            assert!(start.coincides(expected.ends().0, 1e-9) && end.coincides(expected.ends().1, 1e-9));
        }
        let extent = flat.extent();
        assert!(extent.min.x > -half - 1e-9 && extent.max.x < half + 1e-9, "{extent:?}");
        assert!(extent.center().x.abs() < 0.5, "{extent:?}");
    }
}

#[test]
fn the_image_of_a_curve_of_a_patch_lies_on_the_main_turn_where_it_starts() {
    let flat = cylinder_band(0.3);
    let r = flat.turns().motion().expect("a band goes around");
    // A slanted line of the parameter plane, in the period after the window of the main turn (u from −π to π about the
    // origin) and on into the next: a line in the flat, exact, brought back by one turn.
    let line = PCurve::Line2(Line2::new(Vec2::new(TAU + 2.0, 0.5), Vec2::new(1.0, 0.5)));
    let image = flat.image_of(0, &line, (0.0, 2.0), 0.0, false).expect("an exact image");
    assert!(image.exact && matches!(image.curve, PCurve::Line2(_)));
    for t in [0.0, 0.7, 2.0] {
        let on_its_turn = flat.point(0, line.eval(t));
        assert!(
            r.inverse().apply(on_its_turn).coincides(image.point(t), 1e-9),
            "{t}: {on_its_turn:?} against {:?}",
            image.point(t)
        );
    }
    let start = flat.place_of(image.point(0.0), None).expect("a place");
    assert_eq!(start.turn, 0, "the start lies on the main turn");
    // Laid by its end, which lies one period on again: one turn further back than the copy laid by its start.
    let by_end = flat.image_of(0, &line, (0.0, 2.0), 2.0, false).expect("an exact image");
    let end = flat.place_of(by_end.point(2.0), None).expect("a place");
    assert_eq!(end.turn, 0, "the end lies on the main turn");
    assert!(by_end.point(0.0).coincides(r.inverse().apply(image.point(0.0)), 1e-9));
    // The curve of a lane has the image of the lane.
    let ring = &flat.patches()[0].loops[0][0];
    let own = flat
        .image_of(0, &ring.pcurve, ring.range, ring.range.0, true)
        .expect("exact");
    let lane = &flat.lanes()[0];
    for t in [ring.range.0, 1.0, ring.range.1] {
        assert!(own.point(t).coincides(lane.point(t), 1e-12));
    }
    // An oblique segment of a cone has no exact image: fitted within the accuracy.
    let cone = oblique_cone();
    let chord = PCurve::Line2(Line2::new(Vec2::new(0.2, 0.1), Vec2::new(0.5, 0.8)));
    let fitted = cone.image_of(0, &chord, (0.0, 1.0), 0.0, false).expect("fitted");
    assert!(!fitted.exact);
    for i in 0..=50 {
        let t = f64::from(i) / 50.0;
        let exact = cone.point(0, chord.eval(t));
        assert!((fitted.point(t) - exact).length() <= FIT_ACCURACY, "{t}");
    }
}

#[test]
fn the_image_of_a_curve_that_closes_goes_on_over_its_start() {
    // A circle on an oblique cone, whose image is fitted: a part of it that runs past the end of the range lies on it
    // as well. Taken as a curve that only ends where it starts, its image ends there.
    let cone = oblique_cone();
    let circle = PCurve::Circle2(Circle2::new(Frame2::new(Vec2::new(0.4, 0.5), Vec2::X, Vec2::Y), 0.2));
    let of = |closes: bool| {
        let image = cone.image_of(0, &circle, (0.0, TAU), 0.0, closes);
        image.expect("fitted")
    };
    let closed = of(true);
    assert!(!closed.exact);
    assert_eq!(closed.curve.period(), Some(TAU));
    for i in 0..=100 {
        let t = TAU * f64::from(i) / 50.0;
        let exact = cone.point(0, circle.eval(t));
        assert!((closed.point(t) - exact).length() <= FIT_ACCURACY, "{t}");
    }
    assert_eq!(of(false).curve.period(), None);
}

#[test]
fn the_turn_onto_a_point_is_the_one_whose_copy_lies_there() {
    // Side by side: the copy one turn on, and none off the row of copies.
    let band = cylinder_band(0.3);
    let r = band.turns().motion().expect("a band");
    let p = Vec2::new(0.5, 0.25);
    for k in [-2, 0, 1, 3] {
        let q = r.power(k).apply(p);
        assert_eq!(band.turns().turn_onto(p, q, LINEAR_RESOLUTION), Some(k));
    }
    assert_eq!(
        band.turns().turn_onto(p, p + Vec2::new(0.0, 0.5), LINEAR_RESOLUTION),
        None
    );
    // About a point: within the reach on either side of the origin.
    let cone = cone_band(0.0);
    let r = cone.turns().motion().expect("a band");
    let p = cone.point(0, Vec2::new(0.4, 0.5));
    for k in [-1, 1] {
        let q = r.power(k).apply(p);
        assert_eq!(cone.turns().turn_onto(p, q, LINEAR_RESOLUTION), Some(k), "{k}");
    }
    // Without turns only the point itself.
    let plane = Turns::None;
    assert_eq!(plane.turn_onto(p, p, LINEAR_RESOLUTION), Some(0));
    assert_eq!(plane.turn_onto(p, p + Vec2::X, LINEAR_RESOLUTION), None);
}

#[test]
fn a_point_on_the_main_turn_is_its_parameters_brought_into_the_window() {
    let flat = cylinder_band(0.3);
    let r = flat.turns().motion().expect("a band");
    let uv = Vec2::new(0.5, 1.0);
    let main = flat.point_on_main_turn(0, uv);
    assert!(main.coincides(flat.point(0, uv), 1e-12));
    // One period on along u: on the next turn by the map, on the main turn brought back.
    let on = uv + Vec2::new(TAU, 0.0);
    assert!(flat.point(0, on).coincides(r.apply(main), 1e-9));
    assert!(flat.point_on_main_turn(0, on).coincides(main, 1e-9));
    assert_eq!(flat.place_of(main, None).expect("a place").turn, 0);
}

#[test]
fn a_curve_is_laid_within_the_reach_cut_at_the_cut_and_laid_back_where_it_runs_beyond() {
    // Turns of 1.4π about the origin, the middle of the main turn along +y: the cut runs along −y.
    let angle = 1.4 * PI;
    let turns = Turns::About {
        motion: Motion2::rotation_about(Vec2::ZERO, angle),
        center: Vec2::ZERO,
        angle,
        middle: FRAC_PI_2,
    };
    // A circle about the centre, whose parameter is its angle. The arc from 0.2π to 1.6π, followed from its start,
    // crosses the cut forwards at 1.5π; the arc from −0.6π to π, followed from 0.5π, crosses it backwards at −0.5π.
    let circle = PCurve::Circle2(Circle2::new(Frame2::new(Vec2::ZERO, Vec2::X, Vec2::Y), 2.0));
    for (range, from, expected) in [
        ((0.2 * PI, 1.6 * PI), 0.2 * PI, [((0.2, 1.5), 0), ((1.5, 1.6), -1)]),
        ((-0.6 * PI, PI), 0.5 * PI, [((-0.6, -0.5), 1), ((-0.5, 1.0), 0)]),
    ] {
        let parts = turns.parts_in_reach(&circle, range, from).expect("intersects");
        assert_eq!(parts.len(), 2, "{parts:?}");
        for (&((a, b), k), ((ea, eb), ek)) in parts.iter().zip(expected) {
            assert!(
                (a - ea * PI).abs() < 1e-12 && (b - eb * PI).abs() < 1e-12 && k == ek,
                "{parts:?}"
            );
            // The part laid back lies within the reach, half a revolution about the middle on either side.
            for i in 1..8 {
                let continued = a + (b - a) * f64::from(i) / 8.0 + f64::from(k) * angle;
                assert!((continued - FRAC_PI_2).abs() < PI, "{continued} on turn {k}");
            }
        }
    }
    // A curve that touches the cut stays on its side, and without a rotation every curve stays as it is.
    let touching = PCurve::Circle2(Circle2::new(Frame2::new(Vec2::new(1.0, -2.0), Vec2::X, Vec2::Y), 1.0));
    let parts = turns
        .parts_in_reach(&touching, (0.0, TAU - 0.1), 0.0)
        .expect("intersects");
    assert!(parts.iter().all(|p| p.1 == 0), "{parts:?}");
    let beside = Turns::Beside(Motion2::translation(Vec2::X));
    let parts = beside.parts_in_reach(&circle, (0.0, 3.0), 1.0).expect("nothing to cut");
    assert_eq!(parts, vec![((0.0, 3.0), 0)]);
}

#[test]
fn the_lanes_within_the_reach_of_a_cone_wider_than_half_a_turn_cover_each_lane_once_within_it() {
    // The band of a cone whose turn is 2π · sin 0.8 ≈ 1.43π, laid out from near the start of the parameters of its
    // rims: laid at their middles, they run on beyond the cut.
    let flat = Flattening::new(
        vec![band(cone(1.0, 0.8, 0.0), 2.0)],
        Vec::new(),
        FlatOrigin {
            patch: 0,
            uv: Vec2::new(0.1, 1.0),
        },
    )
    .expect("a flattening");
    let turns = flat.turns();
    let Turns::About { center, middle, .. } = turns else {
        panic!("turns about a point")
    };
    for lane in flat.lanes() {
        let parts: Vec<&FlatCurve> = flat.lanes_in_reach().iter().filter(|c| c.lane == lane.lane).collect();
        assert_eq!(parts.len(), 2, "a rim crosses the cut once: {:?}", lane.lane);
        // The parts cover the range of the lane once, in its order.
        assert!(same_parameter(parts[0].range.0, lane.range.0) && same_parameter(parts[1].range.1, lane.range.1));
        assert!(same_parameter(parts[0].range.1, parts[1].range.0));
        // Every point of a part lies within the reach, at the place of the lane: on a copy of the lane as laid.
        for part in &parts {
            for i in 1..8 {
                let t = part.range.0 + (part.range.1 - part.range.0) * f64::from(i) / 8.0;
                let p = part.point(t);
                let d = p - center;
                assert!((unroll(atan2(d.y, d.x), middle, TAU) - middle).abs() < PI);
                let on_copy = (-2..=2).any(|k| turns.power(k).apply(lane.point(t)).coincides(p, 1e-9));
                assert!(on_copy, "{t} on {:?}", lane.lane);
            }
        }
    }
    assert_eq!(
        flat.boundary_in_reach(),
        flat.lanes_in_reach(),
        "a band has its rims alone"
    );
    // Where no lane runs on beyond the cut, the lanes within the reach are the lanes: a narrow cone.
    let narrow = cone_band(0.0);
    assert_eq!(narrow.lanes_in_reach(), narrow.lanes());
    assert_eq!(narrow.boundary_in_reach(), narrow.boundary());
}

/// A patch of the sphere of radius 10 about z over u ∈ [0, 0.5] and v ∈ [−0.25, 0.25], about the equator.
fn sphere_square() -> FlatPatch {
    let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame");
    let (a, b, c, d) = (
        Vec2::new(0.0, -0.25),
        Vec2::new(0.5, -0.25),
        Vec2::new(0.5, 0.25),
        Vec2::new(0.0, 0.25),
    );
    patch(
        Surface::Sphere(pm_geometry::Sphere::new(frame, 10.0)),
        vec![
            segment(a, b, None),
            segment(b, c, None),
            segment(c, d, None),
            segment(d, a, None),
        ],
    )
}

#[test]
fn every_step_of_the_least_strain_is_counted() {
    let origin = FlatOrigin {
        patch: 0,
        uv: Vec2::new(0.25, 0.0),
    };
    let (flat, record) = pm_trace::Trace::record(
        pm_trace::TraceLevel::Spans,
        "Test".to_string(),
        pm_trace::monotonic_clock,
        || Flattening::new(vec![sphere_square()], Vec::new(), origin),
    );
    assert!(
        flat.expect("strained").largest_change().is_some(),
        "the patch is solved for least strain"
    );
    assert!(
        record
            .expect("recorded")
            .counters
            .get(pm_trace::Counter::FlatteningSteps)
            > 0
    );
}

#[test]
fn a_patch_of_a_sphere_lies_flat_with_the_least_strain_and_its_places_and_pieces_hold() {
    let origin = FlatOrigin {
        patch: 0,
        uv: Vec2::new(0.25, 0.0),
    };
    let flat = Flattening::new(vec![sphere_square()], Vec::new(), origin).expect("strained");
    let largest = flat.largest_change().expect("a patch of a sphere is strained");
    let strain = largest.length;
    assert!(strain > 1e-4 && strain < 2e-2, "{strain}");
    // The stretches at a place give changes no larger than the largest, and some of them reach it; a sphere's flat
    // changes angles as it changes lengths.
    let mut most = LargestChange::NONE;
    for k in 0..=10 {
        for j in 0..=10 {
            let uv = Vec2::new(0.5 * f64::from(k) / 10.0, -0.25 + 0.5 * f64::from(j) / 10.0);
            let change = LargestChange::of_stretches(flat.stretches(0, uv));
            assert!(
                change.length <= largest.length * 1.01 + 1e-6,
                "{change:?} beyond {largest:?} at {uv:?}"
            );
            most = most.with(change);
        }
    }
    assert!(most.length > 0.5 * largest.length, "{most:?} against {largest:?}");
    assert!(
        largest.angle > 0.0 && most.angle > 0.5 * largest.angle,
        "{most:?} against {largest:?}"
    );
    assert_eq!(flat.turns(), Turns::None);
    // The origin at (0, 0), S_u there along +x.
    assert!(flat.point(0, origin.uv).coincides(Vec2::ZERO, 1e-9));
    let along = flat.patches()[0].surface.derivatives(0.25, 0.0, 1).at(1, 0);
    let image = flat.point(0, Vec2::new(0.25 + 1e-6, 0.0));
    assert!(image.y.abs() < 1e-9 * along.length(), "{image:?}");
    // A point of the patch is found again at its parameters.
    for uv in [Vec2::new(0.1, -0.2), Vec2::new(0.45, 0.15)] {
        let place = flat.place_of(flat.point(0, uv), None).expect("a place");
        assert!(place.on_patch && place.uv.coincides(uv, 1e-9), "{place:?}");
    }
    // A line across the flat lies on the patch in one piece, its image on the sphere within the fit.
    let line = PCurve::Line2(Line2::new(
        Vec2::new(-1.5, -0.5),
        Vec2::new(1.0, 0.3).normalized().expect("a direction"),
    ));
    let pieces = flat.pieces(&line, (0.0, 3.0)).expect("cut");
    assert_eq!(pieces.len(), 1);
    let piece = &pieces[0];
    for k in 0..=8 {
        let s = piece.range.0 + (piece.range.1 - piece.range.0) * f64::from(k) / 8.0;
        let uv = piece.pcurve.eval(piece.scale * s + piece.shift);
        assert!(flat.point(0, uv).coincides(line.eval(s), FIT_ACCURACY), "at {s}");
    }
}

#[test]
fn flattenings_of_equal_inputs_are_shared_and_of_others_computed() {
    let origin = |u: f64| FlatOrigin {
        patch: 0,
        uv: Vec2::new(u, 0.0),
    };
    let a = Flattening::shared(vec![sphere_square()], Vec::new(), origin(0.25)).expect("strained");
    let b = Flattening::shared(vec![sphere_square()], Vec::new(), origin(0.25)).expect("strained");
    assert!(
        std::sync::Arc::ptr_eq(&a, &b),
        "the same inputs give the flattening kept"
    );
    let c = Flattening::shared(vec![sphere_square()], Vec::new(), origin(0.2)).expect("strained");
    assert!(!std::sync::Arc::ptr_eq(&a, &c));
    assert_eq!(
        *c,
        Flattening::new(vec![sphere_square()], Vec::new(), origin(0.2)).expect("strained")
    );
    // An outcome that is an error is shared too.
    let (patches, origin) = curled();
    let error = Flattening::shared(patches.clone(), Vec::new(), origin).expect_err("the flat lies over itself");
    assert_eq!(error, FlatteningError::Overlaps(vec![0]));
    assert_eq!(
        Flattening::shared(patches, Vec::new(), origin).expect_err("shared"),
        error
    );
}

#[test]
fn flattenings_of_a_body_with_its_own_are_shared_inside_it_and_with_no_other() {
    let origin = FlatOrigin {
        patch: 0,
        uv: Vec2::new(0.3, 0.0),
    };
    let outside = Flattening::shared(vec![sphere_square()], Vec::new(), origin).expect("strained");
    let (first, second) = Flattening::with_own_shared(|| {
        let first = Flattening::shared(vec![sphere_square()], Vec::new(), origin).expect("strained");
        let second = Flattening::shared(vec![sphere_square()], Vec::new(), origin).expect("strained");
        (first, second)
    });
    assert!(
        std::sync::Arc::ptr_eq(&first, &second),
        "inside the body the same inputs give the flattening kept"
    );
    assert!(
        !std::sync::Arc::ptr_eq(&first, &outside),
        "what was laid flat outside is not taken inside"
    );
    assert_eq!(*first, *outside, "the outcome is the same either way");
    let again = Flattening::shared(vec![sphere_square()], Vec::new(), origin).expect("strained");
    assert!(
        std::sync::Arc::ptr_eq(&again, &outside),
        "after the body the list of the process is back, without what the body laid flat"
    );
    // A body that unwinds gives the list of the process back as well.
    let unwound = std::panic::catch_unwind(|| Flattening::with_own_shared(|| panic!("a bug in the body")));
    assert!(unwound.is_err());
    let after = Flattening::shared(vec![sphere_square()], Vec::new(), origin).expect("strained");
    assert!(std::sync::Arc::ptr_eq(&after, &outside));
}

/// The radius of the spheres of the tests of poles.
const SPHERE_RADIUS: f64 = 10.0;

/// The angle of a cap of the tests of poles, from its middle to its boundary.
const CAP_ANGLE: f64 = 0.5;

/// The sphere of [`SPHERE_RADIUS`] about the origin with its poles on `axis`, u = 0 along `x`.
fn sphere(axis: Vec3, x: Vec3) -> Surface {
    Surface::Sphere(pm_geometry::Sphere::new(
        Frame::new(Vec3::ZERO, axis, x).expect("a frame"),
        SPHERE_RADIUS,
    ))
}

/// The point of the sphere of [`SPHERE_RADIUS`] at the angle `from` from +z, in the direction `around` about z from +x.
fn on_sphere(from: f64, around: f64) -> Vec3 {
    let ((sin_from, cos_from), (sin_around, cos_around)) = (sin_cos(from), sin_cos(around));
    Vec3::new(sin_from * cos_around, sin_from * sin_around, cos_from) * SPHERE_RADIUS
}

/// The lane of `surface` along the curve `point` of space over [0, `length`], its parameters fitted from their closed
/// form near `near` ([`Surface::fit_pcurve`]).
fn fitted(surface: &Surface, point: impl Fn(f64) -> Vec3, length: f64, near: Vec2) -> FlatLane {
    let breaks = (0..=8).map(|k| length * f64::from(k) / 8.0).collect();
    let (pcurve, _) = surface
        .fit_pcurve(breaks, None, |t| {
            surface
                .uv_of(point(t), near)
                .ok_or(pm_numerics::SolveError::NotConverged)
        })
        .expect("a curve of the sphere off its poles is fitted");
    FlatLane {
        pcurve,
        range: (0.0, length),
        backwards: false,
        join: None,
        ring: false,
    }
}

/// The distances in the flat `flat` of one patch between the images of every two of `points`, a point of space taken
/// to the parameters of `surface` near `near`.
fn flat_distances(flat: &Flattening, surface: &Surface, points: &[Vec3], near: Vec2) -> Vec<f64> {
    let images: Vec<Vec2> = points
        .iter()
        .map(|&p| flat.point(0, surface.uv_of(p, near).expect("on the sphere")))
        .collect();
    let mut distances = Vec::new();
    for (k, a) in images.iter().enumerate() {
        for b in &images[k + 1..] {
            distances.push((*a - *b).length());
        }
    }
    distances
}

/// How far a distance measured on one solved flat of a patch may differ from that on another of the same patch: each map
/// is refined until it changes by less than its accuracy, [`STRAIN_ACCURACY_SHARE`] of the size of the flat, so a
/// distance between two of its points is within twice that, and two of them within four times.
fn same_within(flat: &Flattening) -> f64 {
    4.0 * (STRAIN_ACCURACY_SHARE * flat.extent().diagonal()).max(LINEAR_RESOLUTION)
}

/// The distances `special` and `general` of two flats of one patch compared within `tolerance` ([`same_within`]).
fn assert_same_distances(special: &[f64], general: &[f64], tolerance: f64) {
    for (k, (a, b)) in special.iter().zip(general).enumerate() {
        assert!((a - b).abs() < tolerance, "distance {k}: {a} against {b}");
    }
}

/// The cap of the angle `angle` about the north pole of the sphere whose poles lie on z, winding around its pole, laid
/// flat from the middle of its height: the flattening, or why there is none, and that middle.
fn cap_about_its_pole(angle: f64) -> (Result<Flattening, FlatteningError>, Vec2) {
    let cap = FlatPatch {
        surface: sphere(Vec3::Z, Vec3::X),
        against: false,
        loops: vec![vec![around(Vec2::new(0.0, FRAC_PI_2 - angle), Vec2::X, false)]],
        winds: Some(0),
    };
    let middle = Vec2::new(1.0, FRAC_PI_2 - angle / 2.0);
    let flat = Flattening::new(vec![cap], Vec::new(), FlatOrigin { patch: 0, uv: middle });
    (flat, middle)
}

/// The cap of [`CAP_ANGLE`] about the north pole of the sphere whose poles lie on z ([`cap_about_its_pole`]): the
/// flattening and the middle of its height.
pub(super) fn cap_over_its_pole() -> (Flattening, Vec2) {
    let (flat, middle) = cap_about_its_pole(CAP_ANGLE);
    (flat.expect("the cap lies flat"), middle)
}

#[test]
fn a_cap_far_beyond_the_hemisphere_folds_and_one_beyond_it_lies_flat_strained() {
    // A cap down to 115 degrees from its pole: its rim is shorter than the parallels above it, and the flat stretches
    // it by more than half, but it lies flat.
    let (flat, _) = cap_about_its_pole(2.0);
    let largest = flat.expect("the cap lies flat").largest_change().expect("strained");
    assert!(largest.length > 0.5 && largest.length < 0.6, "{largest:?}");
    // Down to 126, 137 and 160 degrees, turning over toward the rim strains the cap less than lying flat: the least
    // strain has a crease there, which no grid resolves, and the first grid that folds refuses the cap.
    for angle in [2.2, 2.4, 2.8] {
        let (flat, _) = cap_about_its_pole(angle);
        assert_eq!(
            flat.expect_err("it folds"),
            FlatteningError::Folds(vec![0]),
            "a cap of {angle}"
        );
    }
}

#[test]
fn a_cap_of_a_sphere_over_its_pole_lies_flat_as_the_same_cap_away_from_the_poles() {
    // The cap around +z, once on the sphere with its north pole there, around which it winds, and once on the sphere
    // with its poles on the x axis, where it is an ordinary patch about (π/2, 0).
    let (flat, middle) = cap_over_its_pole();
    let over = flat.patches()[0].surface.clone();
    let region = super::region::PatchRegion::new(&flat.patches()[0]);
    assert!(region.holds(middle), "the cap holds what lies above its rim");
    assert!(!region.holds(Vec2::new(1.0, 0.0)), "and not what lies below");
    assert_eq!(flat.turns(), Turns::None, "a cap closed by its pole does not go around");
    // The pole line is one point in the flat, and the place of that point is on the pole.
    let pole = flat.point(0, Vec2::new(0.0, FRAC_PI_2));
    for u in [1.0, 2.5, 4.0] {
        assert!(
            flat.point(0, Vec2::new(u, FRAC_PI_2))
                .coincides(pole, LINEAR_RESOLUTION),
            "at u = {u}"
        );
    }
    let place = flat.place_of(pole, None).expect("a place");
    assert!(place.on_patch && same_parameter(place.uv.y, FRAC_PI_2), "{place:?}");
    // The image of the rim closes around the pole: a closed curve, repeating with its range.
    let rim = &flat.lanes()[0];
    let (r0, r1) = rim.curve_range();
    assert!(
        rim.curve.period().is_some_and(|p| same_parameter(p, (r1 - r0).abs())),
        "{:?}",
        rim.curve.period()
    );

    let points: Vec<Vec3> = [
        (0.0, 0.0),
        (CAP_ANGLE, 0.0),
        (CAP_ANGLE, 2.0),
        (CAP_ANGLE, 4.0),
        (CAP_ANGLE / 2.0, 1.0),
    ]
    .iter()
    .map(|&(from, around)| on_sphere(from, around))
    .collect();
    let expected = flat_distances(&flat, &over, &points, middle);
    // On the sphere whose poles lie on the x axis the cap is a patch about (π/2, 0) bounded by an oval in the
    // parameters; on one whose poles lie on the diagonal of x and z its rim runs obliquely through the parameters.
    for (axis, x) in [
        (Vec3::X, Vec3::Y),
        (Vec3::new(1.0, 0.0, 1.0).normalized().expect("a direction"), Vec3::Y),
    ] {
        let away = sphere(axis, x);
        let center = away.uv_of(Vec3::Z * SPHERE_RADIUS, Vec2::ZERO).expect("on the sphere");
        let general = Flattening::new(
            vec![patch(
                away.clone(),
                vec![fitted(&away, |t| on_sphere(CAP_ANGLE, t), TAU, center)],
            )],
            Vec::new(),
            FlatOrigin { patch: 0, uv: center },
        )
        .expect("the cap lies flat away from the poles");
        assert_same_distances(
            &expected,
            &flat_distances(&general, &away, &points, center),
            same_within(&flat),
        );
    }
}

/// The intervals of the meridian a NURBS dome of the tests of poles is turned from: its cubic spline through the
/// meridian at their ends misses it by about 5/384 · h⁴ · r, below 10⁻⁸ for h = 0.5 / 32 and r = 10, far within the
/// linear resolution.
const DOME_MERIDIAN_INTERVALS: usize = 32;

/// The cap of [`CAP_ANGLE`] about the north pole of the sphere as a NURBS of revolution: a cubic spline through its
/// meridian from the pole, tangent to it at both ends, turned once about z. Its row at v = 0 is the pole, along which
/// S_u is only the rounding of a sum that cancels; it lies within a tenth of the linear resolution of the sphere, at u
/// the angle about z and v the angle from the pole on the nodes of the meridian. The patch winds around its pole.
fn nurbs_dome() -> FlatPatch {
    let nodes: Vec<f64> = (0..=DOME_MERIDIAN_INTERVALS)
        .map(|k| CAP_ANGLE * k as f64 / DOME_MERIDIAN_INTERVALS as f64)
        .collect();
    let meridian: Vec<Vec3> = nodes.iter().map(|&t| on_sphere(t, 0.0)).collect();
    let tangent = |t: f64| {
        let (s, c) = sin_cos(t);
        Vec3::new(c, 0.0, -s) * SPHERE_RADIUS
    };
    let profile = pm_geometry::NurbsCurve::interpolating(
        &nodes,
        &meridian,
        pm_geometry::CubicEnds::Open([Some(tangent(0.0)), Some(tangent(CAP_ANGLE))]),
    )
    .expect("a regular meridian");
    let axis = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame");
    let accuracy = LINEAR_RESOLUTION / pm_numerics::TENTH;
    let dome = pm_geometry::NurbsSurface::revolution(&profile, &axis, TAU, accuracy, LINEAR_RESOLUTION)
        .expect("a regular dome");
    let surface = Surface::Nurbs(std::sync::Arc::new(dome));
    assert!(
        surface.is_pole(Vec2::new(1.0, 0.0), LINEAR_RESOLUTION),
        "the row v = 0 is the pole"
    );
    FlatPatch {
        surface,
        against: false,
        loops: vec![vec![around(Vec2::new(0.0, CAP_ANGLE), Vec2::X, true)]],
        winds: Some(0),
    }
}

/// The places of the tests of the NURBS dome, as (angle from the pole, angle about z): the pole, three points of the
/// rim and one between.
const DOME_PLACES: [(f64, f64); 5] = [
    (0.0, 0.0),
    (CAP_ANGLE, 0.0),
    (CAP_ANGLE, 2.0),
    (CAP_ANGLE, 4.0),
    (CAP_ANGLE / 2.0, 1.0),
];

/// The distances between the images under `flat` of the places [`DOME_PLACES`], each at the parameters `at` gives it.
fn dome_distances(flat: &Flattening, at: &dyn Fn(f64, f64) -> Vec2) -> Vec<f64> {
    let images: Vec<Vec2> = DOME_PLACES
        .iter()
        .map(|&(from, around)| flat.point(0, at(from, around)))
        .collect();
    let mut found = Vec::new();
    for (k, a) in images.iter().enumerate() {
        for b in &images[k + 1..] {
            found.push((*a - *b).length());
        }
    }
    found
}

#[test]
fn a_nurbs_dome_turned_from_a_meridian_lies_flat_as_the_cap_of_the_sphere() {
    // The dome winds around its pole and closes there, and lies flat as the cap of the sphere: the distances between
    // the images of the same points agree.
    let middle = Vec2::new(1.0, CAP_ANGLE / 2.0);
    let flat = Flattening::new(vec![nurbs_dome()], Vec::new(), FlatOrigin { patch: 0, uv: middle })
        .expect("the dome lies flat");
    assert_eq!(
        flat.turns(),
        Turns::None,
        "a dome closed by its pole does not go around"
    );
    let pole = flat.point(0, Vec2::ZERO);
    for u in [1.0, 2.5, 4.0] {
        assert!(
            flat.point(0, Vec2::new(u, 0.0)).coincides(pole, LINEAR_RESOLUTION),
            "at u = {u}"
        );
    }
    let (sphere_cap, _) = cap_over_its_pole();
    assert_same_distances(
        &dome_distances(&sphere_cap, &|from, around| Vec2::new(around, FRAC_PI_2 - from)),
        &dome_distances(&flat, &|from, around| Vec2::new(around, from)),
        same_within(&flat),
    );
}

#[test]
fn a_nurbs_dome_laid_flat_from_its_pole_takes_x_along_its_meridian_and_lies_as_from_its_middle() {
    // The origin at the pole of the NURBS of revolution, where S_u vanishes: it goes to (0, 0), and +x is the limit of
    // S_u along the u of the origin, from the side of the Face, which on a dome closed by its pole is the direction of
    // the meridian at that u leaving the pole. The flat is the one laid from the middle of the dome, moved.
    const ORIGIN_U: f64 = 1.0;
    // A step from the pole along the meridian, as an angle from the pole: its image leaves the origin along +x, turned
    // by less than the step (the chord of the image turns from its tangent by about half the step times the curvature
    // of the image over that of the meridian, which is below one).
    const STEP: f64 = 1e-3;
    let pole = Vec2::new(ORIGIN_U, 0.0);
    let flat =
        Flattening::new(vec![nurbs_dome()], Vec::new(), FlatOrigin { patch: 0, uv: pole }).expect("the dome lies flat");
    assert!(flat.point(0, pole).coincides(Vec2::ZERO, LINEAR_RESOLUTION));
    let step = flat.point(0, Vec2::new(ORIGIN_U, STEP));
    let direction = step.normalized().expect("a step off the pole");
    assert!(direction.angle(Vec2::X) < STEP, "{direction:?}");
    let middle = Vec2::new(ORIGIN_U, CAP_ANGLE / 2.0);
    let from_middle = Flattening::new(vec![nurbs_dome()], Vec::new(), FlatOrigin { patch: 0, uv: middle })
        .expect("the dome lies flat");
    let at = |from: f64, around: f64| Vec2::new(around, from);
    assert_same_distances(
        &dome_distances(&from_middle, &at),
        &dome_distances(&flat, &at),
        same_within(&flat),
    );
}

#[test]
fn a_hemisphere_below_its_equator_lies_flat_as_the_one_above_mirrored() {
    // Below the equator the loop runs back in u to have the hemisphere on its left, and the region closes at the south
    // pole; the flat is that of the hemisphere above, mirrored.
    let surface = sphere(Vec3::Z, Vec3::X);
    let hemisphere = |below: bool| FlatPatch {
        surface: surface.clone(),
        against: false,
        loops: vec![vec![around(Vec2::ZERO, Vec2::X, below)]],
        winds: Some(0),
    };
    let flats = [false, true].map(|below| {
        let side = if below { -1.0 } else { 1.0 };
        let region = super::region::PatchRegion::new(&hemisphere(below));
        assert!(
            region.holds(Vec2::new(1.0, side)) && !region.holds(Vec2::new(1.0, -side)),
            "below: {below}"
        );
        let origin = FlatOrigin {
            patch: 0,
            uv: Vec2::new(1.0, 0.7 * side),
        };
        Flattening::new(vec![hemisphere(below)], Vec::new(), origin).expect("a hemisphere lies flat")
    });
    let points = |side: f64| -> Vec<Vec3> {
        [
            (0.0, 0.0),
            (FRAC_PI_2, 0.0),
            (FRAC_PI_2, 2.0),
            (FRAC_PI_2, 4.0),
            (1.0, 1.0),
        ]
        .iter()
        .map(|&(from, around)| {
            let p = on_sphere(from, around);
            Vec3::new(p.x, p.y, p.z * side)
        })
        .collect()
    };
    assert_same_distances(
        &flat_distances(&flats[1], &surface, &points(-1.0), Vec2::new(1.0, -0.7)),
        &flat_distances(&flats[0], &surface, &points(1.0), Vec2::new(1.0, 0.7)),
        same_within(&flats[0]),
    );
}

#[test]
fn a_quarter_cap_with_a_corner_on_the_pole_lies_flat_as_the_same_quarter_away_from_the_poles() {
    // The quarter of the cap between u = 0 and u = π/2: its meridians meet at the pole, where the loop runs back along
    // the pole line from u = π/2 to u = 0; once between two lanes, once where the loop closes.
    let over = sphere(Vec3::Z, Vec3::X);
    let rim = FRAC_PI_2 - CAP_ANGLE;
    let (top0, low0, low1, top1) = (
        Vec2::new(0.0, FRAC_PI_2),
        Vec2::new(0.0, rim),
        Vec2::new(FRAC_PI_2, rim),
        Vec2::new(FRAC_PI_2, FRAC_PI_2),
    );
    let down = segment(top0, low0, None);
    let along = segment(low0, low1, None);
    let up = segment(low1, top1, None);
    let middle = Vec2::new(FRAC_PI_4, FRAC_PI_2 - CAP_ANGLE / 2.0);
    let points: Vec<Vec3> = [
        (0.0, 0.0),
        (CAP_ANGLE, 0.0),
        (CAP_ANGLE, FRAC_PI_4),
        (CAP_ANGLE, FRAC_PI_2),
    ]
    .iter()
    .chain(&[
        (CAP_ANGLE / 2.0, 0.0),
        (CAP_ANGLE / 2.0, FRAC_PI_2),
        (CAP_ANGLE / 2.0, FRAC_PI_4),
    ])
    .map(|&(from, around)| on_sphere(from, around))
    .collect();

    let away = sphere(Vec3::X, Vec3::Y);
    let center = away.uv_of(Vec3::Z * SPHERE_RADIUS, Vec2::ZERO).expect("on the sphere");
    let general = Flattening::new(
        vec![patch(
            away.clone(),
            vec![
                fitted(&away, |t| on_sphere(t, 0.0), CAP_ANGLE, center),
                fitted(&away, |t| on_sphere(CAP_ANGLE, t), FRAC_PI_2, center),
                fitted(&away, |t| on_sphere(CAP_ANGLE - t, FRAC_PI_2), CAP_ANGLE, center),
            ],
        )],
        Vec::new(),
        FlatOrigin { patch: 0, uv: center },
    )
    .expect("the quarter lies flat away from the poles");
    let expected = flat_distances(&general, &away, &points, center);

    for lanes in [vec![down.clone(), along.clone(), up.clone()], vec![along, up, down]] {
        let quarter = patch(over.clone(), lanes);
        let region = super::region::PatchRegion::new(&quarter);
        for (uv, holds) in [
            (Vec2::new(FRAC_PI_4, 1.5), true),
            (Vec2::new(PI, 1.5), false),
            (Vec2::new(-FRAC_PI_4, 1.5), false),
        ] {
            assert_eq!(region.holds(uv), holds, "{uv:?}");
        }
        let flat = Flattening::new(vec![quarter], Vec::new(), FlatOrigin { patch: 0, uv: middle })
            .expect("the quarter lies flat over the pole");
        assert_same_distances(
            &flat_distances(&flat, &over, &points, middle),
            &expected,
            same_within(&flat),
        );
    }
}

#[test]
fn a_curve_through_the_image_of_a_pole_is_cut_there_into_pieces_that_end_on_the_pole() {
    let over = sphere(Vec3::Z, Vec3::X);
    let cap = FlatPatch {
        surface: over.clone(),
        against: false,
        loops: vec![vec![lane(
            Vec2::new(0.0, FRAC_PI_2 - CAP_ANGLE),
            Vec2::X,
            TAU,
            false,
            None,
        )]],
        winds: Some(0),
    };
    let middle = Vec2::new(1.0, FRAC_PI_2 - CAP_ANGLE / 2.0);
    let flat = Flattening::new(vec![cap], Vec::new(), FlatOrigin { patch: 0, uv: middle }).expect("the cap lies flat");
    let pole = flat.point(0, Vec2::new(0.0, FRAC_PI_2));
    // A line through the image of the pole, from one side of the cap to the other, and one beside it.
    let reach = SPHERE_RADIUS * CAP_ANGLE / 2.0;
    let through = PCurve::Line2(Line2::new(pole - Vec2::new(reach, 0.3), Vec2::new(reach, 0.3) * 2.0));
    let pieces = flat.pieces(&through, (0.0, 1.0)).expect("cut");
    assert_eq!(pieces.len(), 2, "{pieces:?}");
    let ends = [(&pieces[0], pieces[0].range.1), (&pieces[1], pieces[1].range.0)];
    for (piece, t) in ends {
        let uv = piece.pcurve.eval(piece.scale * t + piece.shift);
        // Its fitted end lies on the pole within the accuracy of the fit, on the sphere.
        assert!(
            over.eval(uv.x, uv.y).coincides(Vec3::Z * SPHERE_RADIUS, FIT_ACCURACY),
            "the piece ends on the pole: {uv:?}"
        );
    }
    let beside = PCurve::Line2(Line2::new(pole - Vec2::new(reach, 1.0), Vec2::new(reach, 0.0) * 2.0));
    assert_eq!(
        flat.pieces(&beside, (0.0, 1.0)).expect("cut").len(),
        1,
        "a line beside the pole is one piece"
    );
}

/// The biquadratic NURBS surface over [0, 1]² with the control points `points`, row by row in u.
pub(super) fn biquadratic(points: [[Vec3; 3]; 3]) -> Surface {
    let quadratic = std::sync::Arc::new(KnotVector::new(2, vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0], false).expect("knots"));
    let surface = pm_geometry::NurbsSurface::new(quadratic.clone(), quadratic, points.concat(), Vec::new())
        .expect("a regular patch");
    Surface::Nurbs(std::sync::Arc::new(surface))
}

#[test]
fn a_nurbs_triangle_whose_side_is_one_point_lies_flat_as_the_same_triangle_without_it() {
    // The triangle 0 <= x <= 1, |y| <= x on z = 0.3 (x² + y²): once as (x, y) = (u, u (2v − 1)), whose side u = 0 is
    // the corner at the origin, a pole where the loop runs straight along the pole line from its last lane back to its
    // first; once as a patch of (x, y) = (u, 2v − 1) over the square, where that corner is an ordinary one.
    let point = |x: f64, y: f64, z: f64| Vec3::new(x, y, 0.3 * z);
    let pointed = biquadratic([
        [Vec3::ZERO; 3],
        [point(0.5, -0.5, 0.0), point(0.5, 0.0, 0.0), point(0.5, 0.5, 0.0)],
        [point(1.0, -1.0, 2.0), point(1.0, 0.0, 0.0), point(1.0, 1.0, 2.0)],
    ]);
    assert!(
        pointed.is_pole(Vec2::new(0.0, 0.3), LINEAR_RESOLUTION),
        "the side u = 0 is one point"
    );
    let square = biquadratic([
        [point(0.0, -1.0, 1.0), point(0.0, 0.0, -1.0), point(0.0, 1.0, 1.0)],
        [point(0.5, -1.0, 1.0), point(0.5, 0.0, -1.0), point(0.5, 1.0, 1.0)],
        [point(1.0, -1.0, 2.0), point(1.0, 0.0, 0.0), point(1.0, 1.0, 2.0)],
    ]);
    // The points of the triangle by (x, y), with their parameters on either surface.
    let places = [
        (0.0, 0.0),
        (1.0, -1.0),
        (1.0, 1.0),
        (1.0, 0.0),
        (0.5, 0.2),
        (0.7, -0.3),
        (0.3, 0.25),
    ];
    let on_pointed = |(x, y): (f64, f64)| {
        if x == 0.0 {
            Vec2::new(0.0, 0.5)
        } else {
            Vec2::new(x, (y / x + 1.0) / 2.0)
        }
    };
    let on_square = |(x, y): (f64, f64)| Vec2::new(x, (y + 1.0) / 2.0);
    for &(x, y) in &places {
        let expected = Vec3::new(x, y, 0.3 * (x * x + y * y));
        for (surface, uv) in [(&pointed, on_pointed((x, y))), (&square, on_square((x, y)))] {
            assert!(surface.eval(uv.x, uv.y).coincides(expected, 1e-12), "({x}, {y})");
        }
    }
    let distances = |flat: &Flattening, at: &dyn Fn((f64, f64)) -> Vec2| -> Vec<f64> {
        let images: Vec<Vec2> = places.iter().map(|&p| flat.point(0, at(p))).collect();
        let mut d = Vec::new();
        for (k, a) in images.iter().enumerate() {
            for b in &images[k + 1..] {
                d.push((*a - *b).length());
            }
        }
        d
    };
    let corners = [Vec2::new(0.0, 0.5), Vec2::new(1.0, 0.0), Vec2::new(1.0, 1.0)];
    let general = Flattening::new(
        vec![patch(
            square.clone(),
            vec![
                segment(corners[0], corners[1], None),
                segment(corners[1], corners[2], None),
                segment(corners[2], corners[0], None),
            ],
        )],
        Vec::new(),
        FlatOrigin {
            patch: 0,
            uv: Vec2::new(0.6, 0.5),
        },
    )
    .expect("the triangle lies flat");
    let expected = distances(&general, &on_square);
    // The pointed patch, and the same with u and v swapped, whose pole is then a line of u, where S_u vanishes and
    // the frame of the development takes its limit. Each loop runs along the square with the patch on its left.
    for swapped in [false, true] {
        let at = |p: Vec2| if swapped { Vec2::new(p.y, p.x) } else { p };
        let surface = if swapped {
            let Surface::Nurbs(n) = &pointed else {
                unreachable!("built as a NURBS surface")
            };
            let column = |j: usize| [0, 1, 2].map(|i| n.points()[3 * i + j]);
            biquadratic([column(0), column(1), column(2)])
        } else {
            pointed.clone()
        };
        let mut corners = [
            Vec2::new(0.0, 0.0),
            Vec2::new(1.0, 0.0),
            Vec2::new(1.0, 1.0),
            Vec2::new(0.0, 1.0),
        ]
        .map(at);
        if swapped {
            corners.reverse();
        }
        let lanes = vec![
            segment(corners[0], corners[1], None),
            segment(corners[1], corners[2], None),
            segment(corners[2], corners[3], None),
        ];
        let region = super::region::PatchRegion::new(&patch(surface.clone(), lanes.clone()));
        assert!(
            region.holds(Vec2::new(0.5, 0.5)) && region.holds(at(Vec2::new(0.1, 0.9))),
            "the whole square, swapped: {swapped}"
        );
        let special = Flattening::new(
            vec![patch(surface, lanes)],
            Vec::new(),
            FlatOrigin {
                patch: 0,
                uv: at(Vec2::new(0.6, 0.5)),
            },
        )
        .expect("the triangle lies flat with its corner on the pole");
        // The pole line is one point in the flat.
        let pole = special.point(0, Vec2::ZERO);
        assert!(
            special
                .point(0, at(Vec2::new(0.0, 0.7)))
                .coincides(pole, LINEAR_RESOLUTION),
            "swapped: {swapped}"
        );
        assert_same_distances(
            &distances(&special, &|p| at(on_pointed(p))),
            &expected,
            same_within(&special),
        );
    }
}

#[test]
fn a_band_of_a_sphere_and_a_dome_with_a_vent_go_around_as_their_least_strain_lays_them() {
    // R comes from the energy where no pole closes the region: the band about the equator, whose rims are equally long,
    // lies flat as a strip beside itself (an annulus would strain it by about a fifth); a band beside the equator and a
    // dome with a vent as sectors about a point. A cap that reaches its pole closes there instead (tested with it).
    for (lo, hi, strip, at_most) in [
        (-0.1745, 0.1745, true, 0.02),
        (0.698, 1.047, false, 0.02),
        (0.3, FRAC_PI_2 - 0.5, false, 0.1),
    ] {
        let origin = FlatOrigin {
            patch: 0,
            uv: Vec2::new(1.0, (lo + hi) / 2.0),
        };
        let flat = Flattening::new(vec![sphere_band(lo, hi)], Vec::new(), origin).expect("the band lies flat");
        let r = flat.turns().motion().expect("the band goes around");
        assert_eq!(
            matches!(flat.turns(), Turns::Beside(_)),
            strip,
            "[{lo}, {hi}]: {:?}",
            flat.turns()
        );
        let largest = flat.largest_change().expect("strained").length;
        assert!(largest < at_most, "[{lo}, {hi}]: {largest}");
        // Once around the band lies beside itself, not on itself: R is no whole turn.
        assert!(
            r.deviation_over(&Motion2::IDENTITY, &Box2::new(Vec2::ZERO, Vec2::new(1.0, 1.0))) > 1.0,
            "{r:?}"
        );
    }
}

/// The band of the sphere of [`SPHERE_RADIUS`] with its poles on z between the latitudes `lo` and `hi`, as one patch
/// that winds, bounded by its two parallels.
pub(super) fn sphere_band(lo: f64, hi: f64) -> FlatPatch {
    FlatPatch {
        surface: sphere(Vec3::Z, Vec3::X),
        against: false,
        loops: vec![
            vec![around(Vec2::new(0.0, lo), Vec2::X, false)],
            vec![around(Vec2::new(0.0, hi), Vec2::X, true)],
        ],
        winds: Some(0),
    }
}

/// The band of a sphere of radius 10 from the equator to 20° north, flattened from (1, 10°): as one patch that winds,
/// and as two halves joined along the meridians u = π and u = 0, a ring of two bent pieces whose R the energy decides.
pub(super) fn sphere_band_whole_and_halves() -> (Flattening, Flattening) {
    let height = 20f64.to_radians();
    let surface = sphere(Vec3::Z, Vec3::X);
    let whole = sphere_band(0.0, height);
    let origin = FlatOrigin {
        patch: 0,
        uv: Vec2::new(1.0, height / 2.0),
    };
    let one = Flattening::new(vec![whole], Vec::new(), origin).expect("the band lies flat");
    let halves = vec![
        quad(surface.clone(), 0.0, PI, height, [None, Some(0), None, Some(1)]),
        quad(surface, PI, TAU, height, [None, Some(1), None, Some(0)]),
    ];
    let two = Flattening::new(halves, vec![beside(0, 1), beside(1, 0)], origin).expect("the halves lie flat");
    (one, two)
}

#[test]
fn a_band_of_a_sphere_in_two_halves_goes_around_as_the_band_in_one_piece() {
    // The same flat.
    let (one, two) = sphere_band_whole_and_halves();
    let (r1, r2) = (
        one.turns().motion().expect("around"),
        two.turns().motion().expect("around"),
    );
    let within = same_within(&one);
    assert!(
        (r1.shift().length() - r2.shift().length()).abs() < within,
        "{r1:?} {r2:?}"
    );
    assert!(
        (r1.angle() - r2.angle()).abs() < within / r1.shift().length(),
        "{r1:?} {r2:?}"
    );
    let largest = |f: &Flattening| f.largest_change().expect("strained").length;
    assert!(
        (largest(&one) - largest(&two)).abs() < 1e-3,
        "{} {}",
        largest(&one),
        largest(&two)
    );
    // The flat continued along u from the origin: the main turn of the band begins half a period before the origin,
    // that of the halves at u = 0, so a place beyond u = 1 + π lies on the next turn of the band and on the main turn
    // of the halves.
    let places = [
        (0, Vec2::new(0.5, 0.1)),
        (0, Vec2::new(2.5, 0.3)),
        (1, Vec2::new(3.5, 0.05)),
        (1, Vec2::new(5.5, 0.2)),
    ];
    let images = |f: &Flattening, split: bool| -> Vec<Vec2> {
        places
            .iter()
            .map(|&(patch, uv)| f.point(if split { patch } else { 0 }, uv))
            .collect()
    };
    let (a, b) = (images(&one, false), images(&two, true));
    for i in 0..a.len() {
        for j in i + 1..a.len() {
            let (da, db) = ((a[i] - a[j]).length(), (b[i] - b[j]).length());
            assert!((da - db).abs() < within, "{i} {j}: {da} against {db}");
        }
    }
}

/// The torus about z through `center` with the radii `major` and `minor`: u around z from x, v around the tube from
/// outside, towards +z.
fn torus(center: Vec3, major: f64, minor: f64) -> Surface {
    Surface::Torus(pm_geometry::Torus::new(
        Frame::new(center, Vec3::Z, Vec3::X).expect("a frame"),
        major,
        minor,
    ))
}

#[test]
fn a_curved_patch_joined_to_developable_ones_is_refused_at_every_such_join() {
    // A quarter disc of radius 4 on z = 0, the quarter torus that rounds its rim down to radius 5, and the quarter of
    // the cylinder of radius 5 below it: the disc and the wall are developable, the round is not, and each of its two
    // joins is named as a way that does not fit, before anything is solved.
    let (rho, r) = (4.0, 1.0);
    let disc = patch(
        ground(),
        vec![
            segment(Vec2::ZERO, Vec2::new(rho, 0.0), None),
            FlatLane {
                pcurve: PCurve::Circle2(Circle2::new(Frame2::new(Vec2::ZERO, Vec2::X, Vec2::Y), rho)),
                range: (0.0, FRAC_PI_2),
                backwards: false,
                join: Some(0),
                ring: false,
            },
            segment(Vec2::new(0.0, rho), Vec2::ZERO, None),
        ],
    );
    let round = patch(
        torus(Vec3::new(0.0, 0.0, -r), rho, r),
        vec![
            lane(Vec2::ZERO, Vec2::X, FRAC_PI_2, false, Some(1)),
            lane(Vec2::new(FRAC_PI_2, 0.0), Vec2::Y, FRAC_PI_2, false, None),
            lane(Vec2::new(0.0, FRAC_PI_2), Vec2::X, FRAC_PI_2, true, Some(0)),
            lane(Vec2::ZERO, Vec2::Y, FRAC_PI_2, true, None),
        ],
    );
    let wall = patch(
        cylinder(rho + r),
        vec![
            lane(Vec2::new(0.0, -3.0), Vec2::X, FRAC_PI_2, false, None),
            lane(Vec2::new(FRAC_PI_2, -3.0), Vec2::Y, 3.0 - r, false, None),
            lane(Vec2::new(0.0, -r), Vec2::X, FRAC_PI_2, true, Some(1)),
            lane(Vec2::new(0.0, -3.0), Vec2::Y, 3.0 - r, true, None),
        ],
    );
    let joins = vec![
        FlatJoin {
            sides: [(0, 0, 1), (1, 0, 2)],
        },
        FlatJoin {
            sides: [(1, 0, 0), (2, 0, 2)],
        },
    ];
    let origin = FlatOrigin {
        patch: 0,
        uv: Vec2::new(1.0, 1.0),
    };
    let error = Flattening::new(vec![disc, round, wall], joins, origin).expect_err("a round between developables");
    assert_eq!(
        error,
        FlatteningError::DevelopmentsDoNotFit(vec![
            FlatPath {
                joins: vec![0],
                patches: vec![0, 1],
            },
            FlatPath {
                joins: vec![1],
                patches: vec![1, 2],
            },
        ])
    );
}

#[test]
fn a_curved_patch_joined_to_a_plane_along_a_straight_line_is_refused_as_well() {
    // The plane z = 0 over [−1, 0] × [0, 1] and the patch z = x² y over [0, 1]², tangent to it along x = 0, where z_x
    // and z_y vanish, but curved beyond (K = −4 x² / (1 + z_x² + z_y²)²): along a straight join a cubic map follows
    // the plane's side exactly, and the join is refused all the same, by the rule and not as a solve happens to fail.
    let saddle = biquadratic([
        [
            Vec3::new(0.0, 0.0, 0.0),
            Vec3::new(0.0, 0.5, 0.0),
            Vec3::new(0.0, 1.0, 0.0),
        ],
        [
            Vec3::new(0.5, 0.0, 0.0),
            Vec3::new(0.5, 0.5, 0.0),
            Vec3::new(0.5, 1.0, 0.0),
        ],
        [
            Vec3::new(1.0, 0.0, 0.0),
            Vec3::new(1.0, 0.5, 0.5),
            Vec3::new(1.0, 1.0, 1.0),
        ],
    ]);
    assert!(
        saddle.eval(0.6, 0.7).coincides(Vec3::new(0.6, 0.7, 0.36 * 0.7), 1e-12),
        "the patch is z = x² y"
    );
    assert!(
        saddle.normal(0.0, 0.4).coincides(Vec3::Z, 1e-12),
        "tangent to the plane along x = 0"
    );
    let plane = rectangle(-1.0, 0.0, 0.0, 1.0, [None, Some(0), None, None]);
    let curved = patch(
        saddle,
        vec![
            segment(Vec2::ZERO, Vec2::new(1.0, 0.0), None),
            segment(Vec2::new(1.0, 0.0), Vec2::new(1.0, 1.0), None),
            segment(Vec2::new(1.0, 1.0), Vec2::new(0.0, 1.0), None),
            back(Vec2::ZERO, Vec2::new(0.0, 1.0), Some(0)),
        ],
    );
    let joins = vec![FlatJoin {
        sides: [(0, 0, 1), (1, 0, 3)],
    }];
    let origin = FlatOrigin {
        patch: 0,
        uv: Vec2::new(-0.5, 0.5),
    };
    let error = Flattening::new(vec![plane, curved], joins, origin).expect_err("a curved patch beside a plane");
    assert_eq!(
        error,
        FlatteningError::DevelopmentsDoNotFit(vec![FlatPath {
            joins: vec![0],
            patches: vec![0, 1],
        }])
    );
}

/// The pitch of the screw flight of [`screw_flight`]: the height it rises per revolution.
pub(super) const FLIGHT_PITCH: f64 = 2.0;

/// The radii between which the flight of [`screw_flight`] lies: from its shaft to its outer edge.
pub(super) const FLIGHT_RADII: (f64, f64) = (1.0, 2.0);

/// The surface of the flight of a screw conveyor about the z axis: a segment out from the axis swept up along it with
/// a whole turn per [`FLIGHT_PITCH`], a helicoid; u the distance from the axis, v the height.
pub(super) fn screw_flight() -> Surface {
    Surface::Sweep(std::sync::Arc::new(pm_geometry::SweepSurface::new(
        pm_geometry::Curve::Line(pm_geometry::Line::new(Vec3::ZERO, Vec3::X)),
        pm_geometry::Curve::Line(pm_geometry::Line::new(Vec3::ZERO, Vec3::Z)),
        Vec3::Y,
        0.0,
        pm_geometry::Twist::Rate(TAU / FLIGHT_PITCH),
    )))
}

/// The box in the parameters of [`screw_flight`] of the flight between [`FLIGHT_RADII`] over `revolutions`.
pub(super) fn flight_box(revolutions: f64) -> Box2 {
    Box2::new(
        Vec2::new(FLIGHT_RADII.0, 0.0),
        Vec2::new(FLIGHT_RADII.1, revolutions * FLIGHT_PITCH),
    )
}

/// The flattening of the flight of [`screw_flight`] over `revolutions`, laid from its middle. Its outer edge is longer
/// than its inner one, so laid flat it curls: by nearly a revolution per revolution.
fn flight_laid_flat(revolutions: f64) -> Result<Flattening, FlatteningError> {
    let area = flight_box(revolutions);
    let (a, b, c, d) = (
        area.min,
        Vec2::new(area.max.x, area.min.y),
        area.max,
        Vec2::new(area.min.x, area.max.y),
    );
    let lanes = vec![
        segment(a, b, None),
        segment(b, c, None),
        segment(c, d, None),
        segment(d, a, None),
    ];
    let origin = FlatOrigin {
        patch: 0,
        uv: area.center(),
    };
    Flattening::new(vec![patch(screw_flight(), lanes)], Vec::new(), origin)
}

#[test]
fn a_screw_flight_over_more_than_a_revolution_overlaps() {
    // Over one and a half revolutions, over nearly two and over three: the flat curls around once per revolution,
    // about, and comes to lie over itself, however often it goes around.
    for revolutions in [1.5, 1.8, 3.0] {
        let error = flight_laid_flat(revolutions).expect_err("it curls over itself");
        assert_eq!(error, FlatteningError::Overlaps(vec![0]), "{revolutions} revolutions");
    }
}

#[test]
fn a_screw_flight_short_of_a_revolution_lies_flat_nearly_unstrained() {
    // Nine tenths of a revolution curl by less than a whole turn in the flat: the flight lies beside itself, and a
    // helicoid this narrow against its pitch is strained by less than a hundredth.
    let flat = flight_laid_flat(0.9).expect("it lies flat");
    let largest = flat.largest_change().expect("a strained patch");
    assert!(largest.length > 1e-4 && largest.length < 1e-2, "{largest:?}");
    // The outer edge keeps its length in the flat within that strain: the helix of radius 2 over 0.9 revolutions.
    let area = flight_box(0.9);
    let on_edge = |k: usize| Vec2::new(area.max.x, area.max.y * k as f64 / 64.0);
    let length: f64 = (0..64)
        .map(|k| (flat.point(0, on_edge(k + 1)) - flat.point(0, on_edge(k))).length())
        .sum();
    let rise = FLIGHT_PITCH / TAU;
    let helix = 0.9 * TAU * pm_numerics::sqrt(FLIGHT_RADII.1 * FLIGHT_RADII.1 + rise * rise);
    assert!((length / helix - 1.0).abs() < 1e-2, "{length} against {helix}");
}

#[test]
fn a_way_around_sets_out_the_same_way_however_wide_a_turn_is() {
    // Cones whose flats turn by less than half a revolution (2π · sin 0.52 ≈ 0.99π) and by more: one turn on is the
    // same way around the cone, that in which its angle grows, which sets out to +x at the origin.
    for alpha in [0.4, 0.52, 0.53, 0.6, 0.8] {
        let flat = cone_halves(alpha, 0.5);
        let turns = flat.turns();
        assert!(matches!(turns, Turns::About { .. }), "α {alpha}: {turns:?}");
        assert!(turns.coordinate(Vec2::new(0.1, 0.0)) > 0.0, "α {alpha}: {turns:?}");
        let coordinate = |u: f64| turns.coordinate(flat.point(usize::from(u > PI), Vec2::new(u, 1.0)));
        assert!(coordinate(1.0) > coordinate(0.5), "α {alpha}");
    }
}

#[test]
fn the_turns_of_a_motion_alone_are_those_of_the_flat() {
    for alpha in [0.4, 0.6, 0.8] {
        let turns = cone_halves(alpha, 0.5).turns();
        let Turns::About { motion, angle, .. } = turns else {
            panic!("turns about a point, got {turns:?}")
        };
        let restored = Turns::about(motion, angle).expect("a rotation");
        for p in [Vec2::ZERO, Vec2::new(0.7, 0.2), Vec2::new(-1.5, 0.4)] {
            assert!(
                (restored.coordinate(p) - turns.coordinate(p)).abs() < 1e-9,
                "α {alpha}: {p:?}"
            );
        }
    }
    assert_eq!(Turns::about(Motion2::translation(Vec2::X), 0.0), None);
}

#[test]
fn the_nearest_turn_is_counted_in_turns_and_not_in_lengths() {
    let beside = |width: f64| Turns::Beside(Motion2::translation(Vec2::new(width, 0.0)));
    let about = |angle: f64| Turns::about(Motion2::rotation_about(Vec2::new(0.0, 9.0), angle), angle);
    // A place a share of a turn from the origin goes on there whatever the width of the turn was and is.
    let flats = [
        beside(80.0),
        beside(9.0),
        about(0.5).expect("a rotation"),
        about(2.9).expect("a rotation"),
    ];
    for was in &flats {
        for is in &flats {
            for share in [-0.45, -0.1, 0.0, 0.3, 0.49] {
                let at = |turns: &Turns, share: f64| match turns {
                    Turns::About { angle, .. } => Motion2::rotation_about(Vec2::new(0.0, 9.0), angle * share),
                    _ => Motion2::translation(turns.power(1).shift() * share),
                };
                let coordinate = was.coordinate(at(was, share).apply(Vec2::ZERO));
                for k in [-1, 0, 1] {
                    let copy = share + f64::from(k);
                    // Beyond half a revolution from the origin lies the cut.
                    if matches!(is, Turns::About { angle, .. } if (angle * copy).abs() > PI) {
                        continue;
                    }
                    let p = at(is, copy).apply(Vec2::ZERO);
                    assert_eq!(
                        is.turn_nearest(p, coordinate),
                        -k,
                        "{was:?} to {is:?}: {share}, copy {k}"
                    );
                }
            }
        }
    }
    assert_eq!(Turns::None.turn_nearest(Vec2::new(5.0, 1.0), 3.0), 0);
}

#[test]
fn halfway_between_two_copies_the_nearest_turn_is_the_one_farther_along_whatever_the_rounding() {
    let center = Vec2::new(0.0, 9.0);
    let beside = Turns::Beside(Motion2::translation(Vec2::new(12.0, 5.0)));
    let about = |angle: f64| Turns::about(Motion2::rotation_about(center, angle), angle).expect("a rotation");
    for turns in [beside, about(0.5), about(-1.9)] {
        let along = |share: f64| match turns {
            Turns::About { angle, .. } => Motion2::rotation_about(center, angle * share),
            _ => Motion2::translation(turns.power(1).shift() * share),
        };
        for off in [0.0, 1e-13, -1e-13, 1e-9, -1e-9] {
            // Half a turn before the place and half a turn after it: both go to the end of the turn.
            let p = |share: f64| along(share + off).apply(Vec2::ZERO);
            assert_eq!(turns.turn_nearest(p(-0.5), 0.0), 1, "{turns:?}, {off}");
            assert_eq!(turns.turn_nearest(p(0.5), 0.0), 0, "{turns:?}, {off}");
        }
        // Farther from the middle than the resolution of a place the nearer one, on either side.
        for (share, turn) in [(-0.501, 1), (-0.499, 0), (0.499, 0), (0.501, -1)] {
            let p = along(share).apply(Vec2::ZERO);
            assert_eq!(turns.turn_nearest(p, 0.0), turn, "{turns:?}, {share}");
        }
    }
    // At the centre every copy is the same point.
    let at_center = center + Vec2::new(1e-12, -3e-13);
    assert_eq!(about(0.5).turn_nearest(at_center, 2.0), 0);
}
