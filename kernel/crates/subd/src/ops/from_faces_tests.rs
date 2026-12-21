//! Tests of the tool From Faces: a plane, a cylinder patch, a NURBS patch and Faces side by side.

use std::f64::consts::FRAC_PI_2;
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
        .map(|pieces| side_of(0, &face.surface, pieces, false).expect("a side").chain)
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
    };
    let cage = built(&Cage::new(), from_faces(vec![first, second], [2, 2])).cage;
    assert_eq!(cage.vertex_count(), 9 + 9 - 3, "the common side of 3 points");
    assert_eq!(cage.topology().component_count(), 1);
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

#[test]
fn what_is_no_four_sided_face_is_refused_with_its_position() {
    let base = Cage::new();
    let good = rectangle(&plane(), (0.0, 2.0), (0.0, 2.0));
    let op = |face: FaceSource| from_faces(vec![good.clone(), face], [2, 2]);
    let broken = CageError::NotFourSided(1);
    // Three sides, and five.
    let triangle = FaceSource {
        sides: good.sides[..3].to_vec(),
        ..good.clone()
    };
    assert_eq!(fails(&base, op(triangle)), broken);
    let mut five = good.sides.clone();
    five.push(side((0.0, 0.0), (0.0, 0.0 + 1.0)));
    assert_eq!(
        fails(
            &base,
            op(FaceSource {
                sides: five,
                ..good.clone()
            })
        ),
        broken
    );
    // A loop that does not close.
    let mut open = good.sides.clone();
    open[3] = side((0.0, 2.0), (0.0, 0.5));
    assert_eq!(
        fails(
            &base,
            op(FaceSource {
                sides: open,
                ..good.clone()
            })
        ),
        broken
    );
    // A side with a corner in it: two lines at an angle in one side.
    let mut bent = good.sides.clone();
    bent[0] = [side((0.0, 0.0), (1.0, 0.5)), side((1.0, 0.5), (2.0, 0.0))].concat();
    assert_eq!(
        fails(
            &base,
            op(FaceSource {
                sides: bent,
                ..good.clone()
            })
        ),
        broken
    );
    // A side without a piece, and a piece whose range does not ascend.
    let mut empty = good.sides.clone();
    empty[1] = Vec::new();
    assert_eq!(
        fails(
            &base,
            op(FaceSource {
                sides: empty,
                ..good.clone()
            })
        ),
        broken
    );
    let mut backwards = good.sides.clone();
    backwards[0][0].t1 = -1.0;
    assert_eq!(
        fails(
            &base,
            op(FaceSource {
                sides: backwards,
                ..good.clone()
            })
        ),
        broken
    );
    // A loop without area: the first and the third side lie on one line.
    let flat = FaceSource {
        sides: vec![
            side((0.0, 0.0), (2.0, 0.0)),
            side((2.0, 0.0), (2.0, 0.0 + 1e-3)),
            side((2.0, 1e-3), (0.0, 0.0)),
            side((0.0, 0.0), (0.0, 0.0 + 1e-3)),
        ],
        ..good.clone()
    };
    assert!(matches!(fails(&base, op(flat)), CageError::NotFourSided(_)));
    // A side that collapses to a point on its Surface: the line of latitude at the pole of a sphere is one point.
    let sphere = Surface::Sphere(pm_geometry::Sphere::new(
        Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame"),
        2.0,
    ));
    let apex = rectangle(&sphere, (0.0, 1.0), (0.5, FRAC_PI_2));
    assert_eq!(fails(&base, from_faces(vec![apex], [2, 2])), CageError::NotFourSided(0));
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

#[test]
fn the_rims_of_a_periodic_grid_must_close_and_bound_an_unfolded_band() {
    let mut open = rim(3.0, 0, true);
    open.pop();
    for inner in [open, rim(5.0, 0, true), rim(3.0, 0, false)] {
        let source = FaceSource {
            surface: plane(),
            sides: vec![rim(5.0, 0, false), inner],
            reversed: false,
        };
        assert_eq!(
            fails(&Cage::new(), from_faces(vec![source], [2, 2])),
            CageError::NotFourSided(0)
        );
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
