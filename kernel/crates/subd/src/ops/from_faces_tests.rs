//! Tests of the tool From Faces: a plane, a cylinder patch, a NURBS patch and Faces side by side.

use std::f64::consts::{FRAC_PI_2, PI};
use std::sync::Arc;

use pm_geometry::{Cylinder, Frame, KnotVector, Line2, NurbsSurface, PCurve, Plane, Surface, SurfaceEval};
use pm_numerics::{LINEAR_RESOLUTION, Vec2, Vec3};

use super::{FaceSource, FromFacesParameters, SidePiece, side_of};
use crate::curve_test_support::{built, farthest_from, limits, radius_of, sharp_edge_points};
use crate::error::{CageError, Parameter};
use crate::ops_test_support::{fails, snapshot};
use crate::{Cage, CageOp, SymmetryClass};

/// The side of a face from `from` to `to` in the parameter plane, a line of one piece.
fn side(from: (f64, f64), to: (f64, f64)) -> Vec<SidePiece> {
    let (from, to) = (Vec2::new(from.0, from.1), Vec2::new(to.0, to.1));
    let length = (to - from).length();
    vec![SidePiece {
        curve: PCurve::Line2(Line2::new(from, (to - from) * (1.0 / length))),
        t0: 0.0,
        t1: length,
        reversed: false,
    }]
}

/// The rectangle [u0, u1] × [v0, v1] of the parameter plane as the four sides of a Face on `surface`, counter-clockwise.
fn rectangle(surface: &Surface, (u0, u1): (f64, f64), (v0, v1): (f64, f64)) -> FaceSource {
    FaceSource {
        surface: surface.clone(),
        sides: vec![
            side((u0, v0), (u1, v0)),
            side((u1, v0), (u1, v1)),
            side((u1, v1), (u0, v1)),
            side((u0, v1), (u0, v0)),
        ],
        reversed: false,
        tolerance: LINEAR_RESOLUTION,
    }
}

fn plane() -> Surface {
    Surface::Plane(Plane::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame")))
}

fn cylinder(radius: f64) -> Surface {
    Surface::Cylinder(Cylinder::new(
        Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame"),
        radius,
    ))
}

/// A bicubic Bézier patch over [0, 1]²: a graph over [0, 4]² with the heights of the control points.
fn patch() -> Surface {
    let knots = Arc::new(KnotVector::new(3, vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0], false).expect("knots"));
    let height = |i: usize, j: usize| {
        [
            [0.0, 0.4, 0.2, 0.0],
            [0.3, 1.2, 0.9, 0.2],
            [0.1, 0.8, 1.4, 0.3],
            [0.0, 0.1, 0.3, 0.0],
        ][i][j]
    };
    let mut points = Vec::new();
    for i in 0..4 {
        for j in 0..4 {
            points.push(Vec3::new(4.0 * i as f64 / 3.0, 4.0 * j as f64 / 3.0, height(i, j)));
        }
    }
    Surface::Nurbs(Arc::new(
        NurbsSurface::new(knots.clone(), knots, points, Vec::new()).expect("a patch"),
    ))
}

fn from_faces(faces: Vec<FaceSource>, counts: [u32; 2]) -> CageOp {
    CageOp::FromFaces(FromFacesParameters { faces, counts })
}

#[test]
fn a_face_of_a_plane_is_a_grid_of_its_points() {
    let face = rectangle(&plane(), (0.0, 3.0), (0.0, 2.0));
    let applied = built(&Cage::new(), from_faces(vec![face], [3, 2]));
    let cage = &applied.cage;
    assert_eq!((cage.vertex_count(), cage.face_count()), (4 * 3, 3 * 2));
    assert_eq!(applied.selection.faces.len(), 6);
    let limit = limits(cage);
    for r in 0..3 {
        for c in 0..4 {
            assert!(
                limit[r * 4 + c].dist(Vec3::new(c as f64, r as f64, 0.0)) < LINEAR_RESOLUTION,
                "{r} {c}"
            );
        }
    }
    // The faces face along the normal of the plane: the sides run counter-clockwise.
    for (_, face) in cage.faces() {
        let corners: Vec<Vec3> = face.corners().iter().map(|&v| cage.vertex(v).position()).collect();
        assert!(Vec3::area_vector(corners).dot(Vec3::Z) > 0.0);
    }
}

#[test]
fn a_face_faces_along_its_surface_or_against_it_whichever_way_its_sides_run() {
    let faces_up = |face: FaceSource| {
        let cage = built(&Cage::new(), from_faces(vec![face], [2, 2])).cage;
        let (_, first) = cage.faces().next().expect("a face");
        let corners: Vec<Vec3> = first.corners().iter().map(|&v| cage.vertex(v).position()).collect();
        Vec3::area_vector(corners).dot(Vec3::Z) > 0.0
    };
    let counter_clockwise = rectangle(&plane(), (0.0, 2.0), (0.0, 2.0));
    assert!(faces_up(counter_clockwise.clone()));
    assert!(!faces_up(FaceSource {
        reversed: true,
        ..counter_clockwise.clone()
    }));
    // The same loop run the other way, clockwise: the Face faces as before.
    let sides: Vec<Vec<SidePiece>> = vec![
        side((0.0, 0.0), (0.0, 2.0)),
        side((0.0, 2.0), (2.0, 2.0)),
        side((2.0, 2.0), (2.0, 0.0)),
        side((2.0, 0.0), (0.0, 0.0)),
    ];
    let clockwise = FaceSource {
        sides,
        ..counter_clockwise
    };
    assert!(faces_up(clockwise.clone()));
    assert!(!faces_up(FaceSource {
        reversed: true,
        ..clockwise
    }));
}

#[test]
fn a_cylinder_patch_has_every_limit_point_on_the_cylinder_and_equal_steps_along_its_sides() {
    let surface = cylinder(5.0);
    let face = rectangle(&surface, (0.0, FRAC_PI_2), (0.0, 4.0));
    let applied = built(&Cage::new(), from_faces(vec![face.clone()], [6, 4]));
    let cage = &applied.cage;
    assert_eq!((cage.vertex_count(), cage.face_count()), (7 * 5, 6 * 4));
    let limit = limits(cage);
    for (k, point) in limit.iter().enumerate() {
        assert!((radius_of(*point) - 5.0).abs() < LINEAR_RESOLUTION, "{k}");
        // The rows are at equal heights, the columns at equal angles: the rectangle is a rectangle on the surface.
        assert!((point.z - (k / 7) as f64).abs() < LINEAR_RESOLUTION);
    }
    // The boundary curves of the surface pass close to the sides: the arcs and lines of the cylinder.
    let chains: Vec<_> = face
        .sides
        .iter()
        .map(|pieces| side_of(0, &face, pieces, false).expect("a side").chain)
        .collect();
    let deviation = farthest_from(&sharp_edge_points(cage), &chains);
    // A quarter of a circle of radius 5 in 6 faces: the corners of the boundary have the curvature 0, and the cubic spline
    // departs from the arc by a few thousandths of the radius there.
    assert!(deviation < 3.0e-2, "{deviation}");
}

#[test]
fn a_nurbs_patch_has_every_limit_point_on_it() {
    let surface = patch();
    let face = rectangle(&surface, (0.1, 0.9), (0.2, 0.8));
    let cage = built(&Cage::new(), from_faces(vec![face], [5, 4])).cage;
    assert_eq!((cage.vertex_count(), cage.face_count()), (6 * 5, 5 * 4));
    for point in limits(&cage) {
        // The patch is the graph of its height over [0, 4]²: the parameter of a point is its place over the square.
        let on = surface.eval(point.x / 4.0, point.y / 4.0);
        assert!(point.dist(on) < LINEAR_RESOLUTION, "{point:?} against {on:?}");
    }
}

#[test]
fn faces_side_by_side_share_the_vertices_of_their_common_side_when_the_counts_agree() {
    let (left, right) = (
        rectangle(&plane(), (0.0, 2.0), (0.0, 3.0)),
        rectangle(&plane(), (2.0, 5.0), (0.0, 3.0)),
    );
    let applied = built(&Cage::new(), from_faces(vec![left, right], [2, 3]));
    let cage = &applied.cage;
    // Two grids of 3 × 4 vertices share the 4 of their common side.
    assert_eq!(cage.vertex_count(), 12 + 12 - 4);
    assert_eq!(cage.face_count(), 12);
    assert_eq!(cage.topology().component_count(), 1);
    // The side the two Faces share has counts that agree only in the direction they were given: a Face turned the other
    // way round has a common side of another count and stays apart.
    let (tall, wide) = (
        rectangle(&plane(), (0.0, 2.0), (0.0, 3.0)),
        rectangle(&plane(), (2.0, 5.0), (0.0, 2.0)),
    );
    let apart = built(&Cage::new(), from_faces(vec![tall, wide], [2, 3])).cage;
    assert_eq!(apart.vertex_count(), 12 + 12, "the sides of 3 and 2 faces do not agree");
    assert_eq!(apart.topology().component_count(), 2);
}

#[test]
fn the_sides_of_two_faces_agree_whichever_way_they_run() {
    // The second Face is listed with its first side running the other way round the same square.
    let first = rectangle(&plane(), (0.0, 2.0), (0.0, 2.0));
    let second = FaceSource {
        surface: plane(),
        sides: vec![
            side((2.0, 2.0), (2.0, 0.0)),
            side((2.0, 0.0), (4.0, 0.0)),
            side((4.0, 0.0), (4.0, 2.0)),
            side((4.0, 2.0), (2.0, 2.0)),
        ],
        reversed: false,
        tolerance: LINEAR_RESOLUTION,
    };
    let cage = built(&Cage::new(), from_faces(vec![first, second], [2, 2])).cage;
    assert_eq!(cage.vertex_count(), 9 + 9 - 3, "the common side of 3 points");
    assert_eq!(cage.topology().component_count(), 1);
}

#[test]
fn neighbours_take_the_counts_so_that_a_common_side_has_one() {
    // Three squares in a row; the sides of the middle one begin a quarter turn further, so that the sides it shares are
    // its first and third, and those of the others their second and fourth.
    let squares = [(0.0, 2.0), (2.0, 4.0), (4.0, 6.0)].map(|u| rectangle(&plane(), u, (0.0, 2.0)));
    let [first, mut middle, last] = squares;
    middle.sides.rotate_left(1);
    let counts = [3, 2];
    let row = built(
        &Cage::new(),
        from_faces(vec![first.clone(), middle.clone(), last.clone()], counts),
    )
    .cage;
    assert_eq!((row.vertex_count(), row.face_count()), ((3 * 3 + 1) * 3, 3 * 3 * 2));
    assert_eq!(row.topology().component_count(), 1);
    // The first Face of the list decides: with the middle one first, two faces run along the row on each.
    let turned = built(&Cage::new(), from_faces(vec![middle, last, first], counts)).cage;
    assert_eq!(
        (turned.vertex_count(), turned.face_count()),
        ((3 * 2 + 1) * 4, 3 * 3 * 2)
    );
    assert_eq!(turned.topology().component_count(), 1);
}

#[test]
fn faces_that_make_no_manifold_are_refused() {
    let base = rectangle(&plane(), (0.0, 2.0), (0.0, 2.0));
    let beside = rectangle(&plane(), (2.0, 4.0), (0.0, 2.0));
    // A vertical Face over the same side: the common side then has three Faces. Two of the three run through it the same
    // way, so the topology of the cage names the edge as no manifold or as against its neighbour.
    let wall = Surface::Plane(Plane::new(
        Frame::new(Vec3::new(2.0, 0.0, 0.0), Vec3::X, Vec3::Y).expect("a frame"),
    ));
    let across = rectangle(&wall, (0.0, 2.0), (0.0, 2.0));
    assert!(matches!(
        fails(
            &Cage::new(),
            from_faces(vec![base.clone(), beside.clone(), across], [2, 2])
        ),
        CageError::NotManifold(_) | CageError::Orientation(_)
    ));
    // A Face against its neighbour.
    let against = FaceSource {
        reversed: true,
        ..beside
    };
    assert!(matches!(
        fails(&Cage::new(), from_faces(vec![base, against], [2, 2])),
        CageError::Orientation(_)
    ));
}

#[test]
fn it_adds_components_and_names_no_element_for_a_symmetry() {
    let op = from_faces(vec![rectangle(&plane(), (0.0, 1.0), (0.0, 1.0))], [1, 1]);
    assert_eq!(op.symmetry_class(), SymmetryClass::Carried);
    assert!(op.elements().is_empty());
    let (a, b) = (built(&Cage::new(), op.clone()), built(&Cage::new(), op));
    assert_eq!(snapshot(&a.cage), snapshot(&b.cage), "deterministic");
}

/// What From Faces refuses a Face with, given as the second of two.
fn refused(face: FaceSource) -> CageError {
    let good = rectangle(&plane(), (0.0, 2.0), (0.0, 2.0));
    fails(&Cage::new(), from_faces(vec![good, face], [2, 2]))
}

#[test]
fn a_boundary_that_makes_no_closed_ring_is_refused_with_the_position_of_the_face() {
    let good = rectangle(&plane(), (0.0, 2.0), (0.0, 2.0));
    let with = |change: &dyn Fn(&mut Vec<Vec<SidePiece>>)| {
        let mut face = good.clone();
        change(&mut face.sides);
        refused(face)
    };
    let broken = CageError::FaceNotClosed(1);
    // The last side ends away from the start of the first; two pieces of one side do not meet; a side without a piece;
    // a piece whose range does not ascend.
    assert_eq!(with(&|sides| sides[3] = side((0.0, 2.0), (0.0, 0.5))), broken);
    assert_eq!(
        with(&|sides| sides[0] = [side((0.0, 0.0), (0.9, 0.0)), side((1.0, 0.0), (2.0, 0.0))].concat()),
        broken
    );
    assert_eq!(with(&|sides| sides[1].clear()), broken);
    assert_eq!(with(&|sides| sides[0][0].t1 = -1.0), broken);
}

#[test]
fn four_corners_on_one_line_and_a_side_at_a_pole_are_refused_by_their_cause() {
    let line = FaceSource {
        sides: vec![
            side((0.0, 0.0), (1.0, 0.0)),
            side((1.0, 0.0), (2.0, 0.0)),
            side((2.0, 0.0), (3.0, 0.0)),
            side((3.0, 0.0), (0.0, 0.0)),
        ],
        ..rectangle(&plane(), (0.0, 1.0), (0.0, 1.0))
    };
    assert_eq!(refused(line), CageError::CornersInLine(1));
    // The line of latitude at the pole of a sphere is one point.
    let sphere = Surface::Sphere(pm_geometry::Sphere::new(
        Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame"),
        2.0,
    ));
    assert_eq!(
        refused(rectangle(&sphere, (0.0, 1.0), (0.5, FRAC_PI_2))),
        CageError::SideCollapses(1)
    );
}

#[test]
#[should_panic(expected = "a Face has four sides or two rims")]
fn a_source_with_three_sides_is_a_bug_of_its_maker() {
    let mut face = rectangle(&plane(), (0.0, 2.0), (0.0, 2.0));
    face.sides.pop();
    let _ = refused(face);
}

#[test]
fn a_side_with_a_kink_is_one_side_and_the_surface_passes_through_its_samples() {
    // The first side runs up and down again by a tenth over its length of two: a turn of 11 degrees in its middle.
    let mut face = rectangle(&plane(), (0.0, 2.0), (0.0, 2.0));
    face.sides[0] = [side((0.0, 0.0), (1.0, 0.1)), side((1.0, 0.1), (2.0, 0.0))].concat();
    let applied = built(&Cage::new(), from_faces(vec![face], [4, 2]));
    assert_eq!((applied.cage.vertex_count(), applied.cage.face_count()), (5 * 3, 4 * 2));
    for (point, expected) in limits(&applied.cage)
        .iter()
        .zip([(0.0, 0.0), (0.5, 0.05), (1.0, 0.1), (1.5, 0.05)])
    {
        assert!(
            point.coincides(Vec3::new(expected.0, expected.1, 0.0), LINEAR_RESOLUTION),
            "{point:?} at {expected:?}"
        );
    }
}

#[test]
fn gaps_and_common_sides_are_judged_by_the_tolerance_of_the_boundary() {
    // Half a tolerance beside its place, a piece of the first side still follows the one before it; two and a half
    // tolerances beside it no longer.
    const TOLERANCE: f64 = 1e-3;
    let shifted = |by: f64| {
        let mut face = rectangle(&plane(), (0.0, 2.0), (0.0, 2.0));
        face.sides[0] = [side((0.0, 0.0), (1.0, 0.0)), side((1.0, by), (2.0, by))].concat();
        face.tolerance = TOLERANCE;
        face
    };
    let one = built(&Cage::new(), from_faces(vec![shifted(0.5 * TOLERANCE)], [2, 2])).cage;
    assert_eq!(one.vertex_count(), 9);
    assert_eq!(
        fails(&Cage::new(), from_faces(vec![shifted(2.5 * TOLERANCE)], [2, 2])),
        CageError::FaceNotClosed(0)
    );
    // Two Faces whose common side differs by less than the sum of their tolerances share its vertices, by more not.
    let beside = |gap: f64| {
        let [first, mut second] = [(0.0, 2.0), (2.0 + gap, 4.0)].map(|u| rectangle(&plane(), u, (0.0, 2.0)));
        second.tolerance = TOLERANCE;
        let cage = built(&Cage::new(), from_faces(vec![first, second], [2, 2])).cage;
        (cage.vertex_count(), cage.topology().component_count())
    };
    assert_eq!(beside(0.9 * TOLERANCE), (9 + 9 - 3, 1));
    assert_eq!(beside(1.5 * TOLERANCE), (9 + 9, 2));
}

/// A circular rim split into quadrants, with its seam at the requested quarter turn.
fn rim(radius: f64, start: usize, reversed: bool) -> Vec<SidePiece> {
    use pm_geometry::{Circle2, Frame2};

    let frame = Frame2::new(Vec2::ZERO, Vec2::X, Vec2::Y);
    let quadrants = 4;
    (0..quadrants)
        .map(|i| {
            let k = if reversed { quadrants - 1 - i } else { i };
            let t0 = ((start + k) % quadrants) as f64 * FRAC_PI_2;
            SidePiece {
                curve: PCurve::Circle2(Circle2::new(frame, radius)),
                t0,
                t1: t0 + FRAC_PI_2,
                reversed,
            }
        })
        .collect()
}

#[test]
fn the_two_smooth_rims_of_a_sheet_give_a_periodic_cage_without_a_seam() {
    // Two radial steps between radii three and five, three faces per quarter turn.
    const COLUMNS: usize = 12;
    const ROWS: usize = 3;
    for reversed in [false, true] {
        let face = FaceSource {
            surface: plane(),
            sides: vec![rim(5.0, 0, false), rim(3.0, 1, true)],
            reversed,
            tolerance: LINEAR_RESOLUTION,
        };
        let applied = built(&Cage::new(), from_faces(vec![face], [3, 2]));
        let cage = &applied.cage;
        assert_eq!(
            (cage.vertex_count(), cage.face_count()),
            (COLUMNS * ROWS, COLUMNS * (ROWS - 1))
        );
        for (row, points) in limits(cage).as_chunks::<COLUMNS>().0.iter().enumerate() {
            for p in points {
                assert!((radius_of(*p) - (5.0 - row as f64)).abs() < LINEAR_RESOLUTION);
            }
        }
        for (_, f) in cage.faces() {
            let corners = f.corners().iter().map(|&v| cage.vertex(v).position());
            assert_eq!(Vec3::area_vector(corners).dot(Vec3::Z) < 0.0, reversed);
        }
    }
}

/// The largest distance of the outer boundary of the cage of a band from its rim, as a share of the distance of its
/// columns: a rim of two arcs of radius 5 that meet at two kinks of `turn` radians, each half way between two columns.
fn rounding_of_kinks(turn: f64) -> f64 {
    use pm_geometry::{Circle2, Frame2};
    use pm_numerics::{cos, sin};

    const RADIUS: f64 = 5.0;
    const PER_QUARTER: u32 = 6;
    const COLUMNS: usize = 24;
    const PLACES: usize = 20;
    // Each arc spans the half angle on both sides of its middle; its centre lies on the other side of the axis.
    let half = 0.5 * (PI - turn);
    let centre = RADIUS * sin(0.5 * turn);
    let arc = |x: f64, t0: f64, t1: f64| SidePiece {
        curve: PCurve::Circle2(Circle2::new(Frame2::new(Vec2::new(x, 0.0), Vec2::X, Vec2::Y), RADIUS)),
        t0,
        t1,
        reversed: false,
    };
    let column = 4.0 * half / COLUMNS as f64;
    let start = -half + 0.5 * column;
    let outer = vec![
        arc(-centre, start, half),
        arc(centre, PI - half, PI + half),
        arc(-centre, -half, start),
    ];
    let face = FaceSource {
        surface: plane(),
        sides: vec![outer, rim(3.0, 1, true)],
        reversed: false,
        tolerance: LINEAR_RESOLUTION,
    };
    let cage = built(&Cage::new(), from_faces(vec![face], [PER_QUARTER, 2])).cage;
    let ring: Vec<Vec3> = cage.vertices().take(COLUMNS).map(|(_, v)| v.position()).collect();
    // The boundary of the surface is the uniform cubic B-spline of the outer ring.
    let mut largest = 0.0;
    for i in 0..COLUMNS {
        for place in 0..PLACES {
            let u = place as f64 / PLACES as f64;
            let weights = [
                (1.0 - u) * (1.0 - u) * (1.0 - u),
                3.0 * u * u * u - 6.0 * u * u + 4.0,
                -3.0 * u * u * u + 3.0 * u * u + 3.0 * u + 1.0,
                u * u * u,
            ];
            let p = (0..weights.len()).fold(Vec3::ZERO, |sum, k| sum + ring[(i + k) % COLUMNS] * (weights[k] / 6.0));
            let own = if p.x < 0.0 { centre } else { -centre };
            let off = ((p - Vec3::new(own, 0.0, 0.0)).length() - RADIUS).abs();
            largest = f64::max(largest, off);
        }
    }
    // The angles at the ends are what the lens is made from.
    assert!((RADIUS * cos(half) - centre).abs() < LINEAR_RESOLUTION);
    largest / (RADIUS * column)
}

#[test]
fn the_cage_rounds_the_kinks_of_a_rim_in_proportion_to_their_angle_without_a_jump_at_the_bound() {
    let bound = pm_geometry::WIDE_KINK;
    let share = |degrees: f64| rounding_of_kinks(degrees.to_radians());
    let [slight, below, above] = [3.0, bound.to_degrees() - 0.1, bound.to_degrees() + 0.1].map(share);
    // 1.5 % of the distance of the columns at the bound; the arcs themselves add less than a thousandth.
    assert!((0.013..0.0155).contains(&below), "{below}");
    assert!((above - below).abs() < 1e-3, "{below} below, {above} above");
    assert!(
        (slight / below - 3.0 / 4.9).abs() < 0.05,
        "{slight} at 3 degrees, {below} at 4.9"
    );
}

#[test]
fn the_rims_of_a_periodic_grid_must_close_and_bound_an_unfolded_band() {
    let mut open = rim(3.0, 0, true);
    open.pop();
    // A rim with a gap; two rims on the same circle; two that run the same way round.
    for (inner, expected) in [
        (open, CageError::FaceNotClosed(0)),
        (rim(5.0, 0, true), CageError::RimsFold(0)),
        (rim(3.0, 0, false), CageError::RimsFold(0)),
    ] {
        let source = FaceSource {
            surface: plane(),
            sides: vec![rim(5.0, 0, false), inner],
            reversed: false,
            tolerance: LINEAR_RESOLUTION,
        };
        assert_eq!(fails(&Cage::new(), from_faces(vec![source], [2, 2])), expected);
    }
}

#[test]
fn the_counts_are_checked() {
    let face = rectangle(&plane(), (0.0, 2.0), (0.0, 2.0));
    let base = Cage::new();
    assert_eq!(fails(&base, from_faces(Vec::new(), [2, 2])), CageError::EmptySelection);
    assert_eq!(
        fails(&base, from_faces(vec![face.clone()], [0, 2])),
        CageError::CountOutOfRange(Parameter::LengthFaces)
    );
    assert_eq!(
        fails(&base, from_faces(vec![face.clone()], [2, 257])),
        CageError::CountOutOfRange(Parameter::WidthFaces)
    );
    let short = rectangle(&plane(), (0.0, 1.0e-5), (0.0, 2.0));
    assert_eq!(
        fails(&base, from_faces(vec![short], [4, 2])),
        CageError::CurveTooShort(Parameter::Sides)
    );
}
