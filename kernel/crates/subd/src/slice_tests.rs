//! Tests of the tool Slice.

use pm_geometry::{Frame, Plane};
use pm_numerics::Vec3;

use crate::ops_test_support::{apply, counts, fails, plane_through, snapshot};
use crate::test_support::{cube, grid, tagged};
use crate::{CageBuilder, CageError, CageOp, Parameter, Sharpness, SliceKeep, SliceParameters};

fn slice(plane: Plane, keep: SliceKeep) -> CageOp {
    CageOp::Slice(SliceParameters { plane, keep })
}

#[test]
fn a_plane_through_the_middle_of_faces_cuts_each_of_them_in_two() {
    // 4 × 2 quads; the plane x = 1.5 crosses the three rows of horizontal edges in the middle of the column x ∈ [1, 2].
    let cage = grid(4, 2, |_, _| 0.0);
    let plane = plane_through(Vec3::new(1.5, 0.0, 0.0), Vec3::X);
    let applied = apply(&cage, slice(plane, SliceKeep::Both));
    assert_eq!(counts(&applied.cage), (15 + 3, 22 + 3 + 2, 8 + 2));
    // The crossing vertices lie where the plane meets the edges, and they are what the tool selected, with the two
    // edges that cut the faces.
    let selected = &applied.selection;
    assert_eq!(selected.vertices.len(), 3);
    assert_eq!(selected.edges.len(), 2);
    assert!(selected.faces.is_empty());
    for &vertex in &selected.vertices {
        assert!((applied.cage.vertex(vertex).position().x - 1.5).abs() < 1e-12);
    }
    assert_eq!(applied.created.vertices.len(), 3);
    assert_eq!(applied.created.faces.len(), 2);
}

#[test]
fn keeping_the_front_deletes_the_faces_strictly_behind_the_plane() {
    let cage = grid(4, 2, |_, _| 0.0);
    let plane = plane_through(Vec3::new(1.5, 0.0, 0.0), Vec3::X);
    let front = apply(&cage, slice(plane, SliceKeep::Front)).cage;
    // The right halves of the cut column and the two columns beyond it.
    assert_eq!(front.face_count(), 6);
    assert!(front.vertices().all(|(_, v)| v.position().x > 1.5 - 1e-9));
    let back = apply(&cage, slice(plane, SliceKeep::Back)).cage;
    assert_eq!(back.face_count(), 4);
    assert!(back.vertices().all(|(_, v)| v.position().x < 1.5 + 1e-9));
}

#[test]
fn a_vertex_within_the_linear_resolution_of_the_plane_is_on_it_and_nothing_is_cut() {
    let cage = grid(4, 2, |_, _| 0.0);
    // The plane passes 2 · 10⁻⁶ before the column x = 2: within the linear resolution of its vertices.
    let plane = plane_through(Vec3::new(2.0 - 2e-6, 0.0, 0.0), Vec3::X);
    let applied = apply(&cage, slice(plane, SliceKeep::Both));
    assert_eq!(counts(&applied.cage), counts(&cage));
    assert_eq!(applied.selection.vertices.len(), 3);
    assert_eq!(
        applied.selection.edges.len(),
        2,
        "the two edges of the column lie on the plane"
    );
    assert_eq!(
        snapshot(&applied.cage),
        snapshot(&cage),
        "no vertex moved, nothing was cut"
    );
}

#[test]
fn the_halves_of_a_cut_edge_keep_its_tag() {
    let cage = tagged(&grid(4, 2, |_, _| 0.0), 4, &[((1, 0), (2, 0))], Sharpness::Semi(2.0));
    let plane = plane_through(Vec3::new(1.5, 0.0, 0.0), Vec3::X);
    let sliced = apply(&cage, slice(plane, SliceKeep::Both)).cage;
    let halves = sliced
        .edges()
        .filter(|(_, e)| e.sharpness() == Sharpness::Semi(2.0))
        .count();
    assert_eq!(halves, 2);
}

#[test]
fn a_cube_cut_at_its_middle_and_kept_above_is_an_open_box() {
    let plane = plane_through(Vec3::ZERO, Vec3::Z);
    let applied = apply(&cube(), slice(plane, SliceKeep::Front));
    // The top and the upper halves of the four sides.
    assert_eq!(applied.cage.face_count(), 5);
    assert_eq!(applied.cage.vertex_count(), 8);
    assert_eq!(applied.selection.vertices.len(), 4);
    assert_eq!(
        applied.selection.edges.len(),
        4,
        "the four edges of the rim lie on the plane"
    );
}

#[test]
fn a_plane_through_two_opposite_corners_cuts_the_face_along_its_diagonal() {
    let cage = grid(2, 2, |_, _| 0.0);
    // The plane x = y through the diagonal of the grid; its normal points to x < y.
    let plane = plane_through(Vec3::ZERO, Vec3::new(-1.0, 1.0, 0.0));
    let applied = apply(&cage, slice(plane, SliceKeep::Both));
    // The two faces on the diagonal are cut into triangles, the other two stay.
    assert_eq!(applied.cage.face_count(), 6);
    assert_eq!(applied.selection.vertices.len(), 3);
    assert_eq!(applied.selection.edges.len(), 2);
    // Keeping the side x < y leaves the upper triangles and the face above the diagonal.
    let kept = apply(&cage, slice(plane, SliceKeep::Front)).cage;
    assert_eq!(kept.face_count(), 3);
    assert_eq!(kept.check(), Ok(()));
}

#[test]
fn the_faces_around_a_vertex_on_the_plane_stay_one_fan_after_the_deletion() {
    let cage = grid(2, 2, |_, _| 0.0);
    let plane = plane_through(Vec3::ZERO, Vec3::new(-1.0, 1.0, 0.0));
    let kept = apply(&cage, slice(plane, SliceKeep::Back)).cage;
    // The lower triangle of each diagonal face and the face between them: six vertices, one fan at the middle one.
    assert_eq!(kept.face_count(), 3);
    assert_eq!(kept.vertex_count(), 6);
    assert_eq!(kept.check(), Ok(()));
}

#[test]
fn untouched_elements_keep_their_numbers_and_the_result_is_deterministic() {
    let cage = grid(4, 2, |_, _| 0.0);
    let plane = plane_through(Vec3::new(1.5, 0.0, 0.0), Vec3::X);
    let first = apply(&cage, slice(plane, SliceKeep::Both)).cage;
    let second = apply(&cage, slice(plane, SliceKeep::Both)).cage;
    assert_eq!(snapshot(&first), snapshot(&second));
    let before = snapshot(&cage);
    let after = snapshot(&first);
    for vertex in &before.vertices {
        assert!(after.vertices.contains(vertex), "the vertex {} is unchanged", vertex.0);
    }
    // The faces of the columns that are not cut keep their numbers and corners.
    let untouched = before.faces.iter().filter(|face| after.faces.contains(face)).count();
    assert_eq!(untouched, 6);
}

#[test]
fn a_plane_without_a_finite_origin_is_refused_and_the_cage_is_untouched() {
    let frame = Frame::new(Vec3::new(f64::NAN, 0.0, 0.0), Vec3::X, Vec3::Y).expect("a frame");
    let error = fails(&cube(), slice(Plane::new(frame), SliceKeep::Both));
    assert_eq!(error, CageError::NotFinite(Parameter::Plane));
}

#[test]
fn two_cuts_along_one_line_make_an_edge_with_too_many_faces_and_are_refused() {
    // Two quads that fold back over each other and both have the corners a and c, which no edge joins: the plane
    // through a and c cuts each of them along a c, and the edge that results has four faces.
    let mut builder = CageBuilder::new(&crate::Cage::new());
    let [a, o, c, d, e] = [
        Vec3::new(-1.0, 0.0, 0.0),
        Vec3::new(0.0, 0.5, 0.0),
        Vec3::new(1.0, 0.0, 0.0),
        Vec3::new(0.0, -1.0, 0.0),
        Vec3::new(0.0, 1.5, 0.0),
    ]
    .map(|p| builder.add_vertex(p));
    builder.add_face(&[a, d, c, o]);
    builder.add_face(&[a, o, c, e]);
    let cage = builder.finish().cage;
    assert_eq!(cage.check(), Ok(()));
    let plane = plane_through(Vec3::ZERO, Vec3::Y);
    let error = fails(&cage, slice(plane, SliceKeep::Both));
    assert!(
        matches!(error, CageError::NotManifold(_) | CageError::Orientation(_)),
        "{error:?}"
    );
}
