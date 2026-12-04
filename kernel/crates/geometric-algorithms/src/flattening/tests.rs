//! Tests of the flattening: the cases of the tables of the Surface Sketch for developable patches, given as data.

use std::f64::consts::{FRAC_PI_2, FRAC_PI_4, PI, TAU};

use pm_geometry::{
    Circle2, Cone, Cylinder, Frame, Frame2, KnotVector, Line2, Nurbs, PCurve, PCurveEval, Plane, Surface, SurfaceEval,
};
use pm_numerics::{FIT_ACCURACY, LINEAR_RESOLUTION, Vec2, Vec3, sin_cos};

use super::*;

/// A lane over [0, `length`] of the line from `from` in the direction `direction` (unit), run forward or backwards.
pub(super) fn lane(from: Vec2, direction: Vec2, length: f64, backwards: bool, join: Option<usize>) -> FlatLane {
    FlatLane {
        pcurve: PCurve::Line2(Line2::new(from, direction)),
        range: (0.0, length),
        backwards,
        join,
    }
}

/// The lane from `a` to `b` over [0, 1], forward.
pub(super) fn segment(a: Vec2, b: Vec2, join: Option<usize>) -> FlatLane {
    FlatLane {
        pcurve: PCurve::Line2(Line2::new(a, b - a)),
        range: (0.0, 1.0),
        backwards: false,
        join,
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
            vec![lane(Vec2::ZERO, Vec2::X, TAU, false, None)],
            vec![lane(Vec2::new(0.0, height), Vec2::X, TAU, true, None)],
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
    assert_eq!(flat.largest_strain(), 0.0);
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
fn two_halves_of_a_cylinder_go_around_by_the_same_motion_as_the_whole() {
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
    let flat = Flattening::new(
        patches,
        joins,
        FlatOrigin {
            patch: 0,
            uv: Vec2::new(0.3, 1.0),
        },
    )
    .expect("a flattening");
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
    let Turns::About { motion, center, angle } = flat.turns() else {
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

#[test]
fn the_reach_of_turns_about_a_point_is_centred_on_the_origin_not_the_seam() {
    // Moving the seam of the cone keeps every place of the flat.
    let (a, b) = (cone_band(0.0), cone_band(2.0));
    let surface = cone(1.0, 0.4, 0.0);
    let Turns::About { center, .. } = a.turns() else {
        panic!("turns about a point")
    };
    for k in 0..12 {
        let (s, c) = sin_cos(TAU * k as f64 / 12.0 + 0.1);
        let p = center + Vec2::new(c, s) * (center.length() + 0.3);
        let (pa, pb) = (
            a.place_of(p, None).expect("a place"),
            b.place_of(p, None).expect("a place"),
        );
        assert_eq!(pa.turn, pb.turn, "at {p:?}");
        let seam_shifted = cone(1.0, 0.4, 2.0);
        assert!(
            surface.eval(pa.uv.x, pa.uv.y).dist(seam_shifted.eval(pb.uv.x, pb.uv.y)) < 1e-9,
            "at {p:?}"
        );
        assert_eq!(a.reaches(p), b.reaches(p));
    }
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
fn squares(last: FlatPatch, closed: bool) -> (Vec<FlatPatch>, Vec<FlatJoin>) {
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
fn fourth_square(closed: bool) -> FlatPatch {
    let mut fourth = rectangle(0.0, 1.0, 1.0, 2.0, [None; 4]);
    fourth.loops[0][1] = back(Vec2::new(1.0, 2.0), Vec2::new(1.0, 1.0), Some(2));
    if closed {
        fourth.loops[0][0] = back(Vec2::new(1.0, 1.0), Vec2::new(0.0, 1.0), Some(3));
    }
    fourth
}

fn origin_in_first() -> FlatOrigin {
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

#[test]
fn a_boundary_image_that_crosses_itself_overlaps() {
    // A side that loops and crosses itself, as the image of a strip curling by more than a turn does: on one side of
    // the crossing the flat lies twice.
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
    };
    let patches = vec![patch(
        ground(),
        vec![segment(Vec2::ZERO, Vec2::new(3.0, 0.0), None), curl],
    )];
    let origin = FlatOrigin {
        patch: 0,
        uv: Vec2::new(1.5, 0.2),
    };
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
    assert!(!flat.development(0).is_closed_form());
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

#[test]
fn a_ring_of_planes_and_half_cylinders_unrolls_into_a_strip_of_turns() {
    // The sides of a stadium about z: half cylinders of radius 1 about x = ±1, planes y = ±1 between them.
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
    let flat = Flattening::new(
        patches,
        joins,
        FlatOrigin {
            patch: 1,
            uv: Vec2::new(1.0, 0.5),
        },
    )
    .expect("a flattening");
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
    let surface = || cone(1.0, 0.4, 0.0);
    let patches = vec![
        quad(surface(), 0.0, PI, 2.0, [None, Some(0), None, Some(1)]),
        quad(surface(), PI, TAU, 2.0, [None, Some(1), None, Some(0)]),
    ];
    let flat = Flattening::new(
        patches,
        vec![beside(0, 1), beside(1, 0)],
        FlatOrigin {
            patch: 0,
            uv: Vec2::new(0.5, 1.0),
        },
    )
    .expect("a flattening");
    let whole = cone_band(0.0);
    let (
        Turns::About { motion, center, angle },
        Turns::About {
            motion: m2,
            center: c2,
            angle: a2,
        },
    ) = (flat.turns(), whole.turns())
    else {
        panic!("turns about a point")
    };
    assert!(center.coincides(c2, 1e-9) && (angle - a2).abs() < 1e-9 && (motion.angle() - m2.angle()).abs() < 1e-9);
}

/// A piece of the torus about z with R = 5 and r = 1 over u ∈ [0, `width`], around its tube: its loops wind around v,
/// the lane at u = `width` towards +v and the one at u = 0 towards −v, the patch on their left.
fn torus_band(width: f64) -> FlatPatch {
    let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame");
    FlatPatch {
        surface: Surface::Torus(pm_geometry::Torus::new(frame, 5.0, 1.0)),
        against: false,
        loops: vec![
            vec![lane(Vec2::new(width, 0.0), Vec2::Y, TAU, false, None)],
            vec![lane(Vec2::ZERO, Vec2::Y, TAU, true, None)],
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
fn a_band_around_the_tube_of_a_torus_is_not_developable() {
    let origin = FlatOrigin {
        patch: 0,
        uv: Vec2::new(FRAC_PI_4, PI),
    };
    let error = Flattening::new(vec![torus_band(FRAC_PI_2)], Vec::new(), origin).expect_err("curved");
    assert_eq!(error, FlatteningError::NotDevelopable(vec![0]));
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
                    Turns::About { center, angle, .. } => {
                        let reach = atan2(-center.y, -center.x);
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
fn about_a_rotation_the_turns_reaching_hold_every_meeting_within_the_reach() {
    let center = Vec2::new(1.0, 2.0);
    // Turns of a narrow cone, of one wider than half a revolution, and backwards.
    for angle in [0.8, 4.4, -1.3] {
        let turns = Turns::About {
            motion: Motion2::rotation_about(center, angle),
            center,
            angle,
        };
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
        let turns = Turns::About {
            motion: Motion2::rotation_about(center, angle),
            center,
            angle,
        };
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
