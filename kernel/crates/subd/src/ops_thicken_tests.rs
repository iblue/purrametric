//! The tool Thicken: a copy of components along the normal of the surface, joined to the original.

use pm_geometry::SurfaceEval;
use pm_numerics::{LINEAR_RESOLUTION, Vec3};

use crate::cage::Cage;
use crate::complex::SubdFaces;
use crate::error::{CageError, Parameter};
use crate::ids::CageFaceId;
use crate::ops_round_tests::assert_pinned;
use crate::ops_surface_tests::limit_points;
use crate::ops_test_support::{fails, insert_vertex_on_edge, sheet, snapshot};
use crate::sharpness::Sharpness;
use crate::surface_support::{jittered, sphere};
use crate::test_support::{grid, grid_edge, tagged};
use crate::{CageBuilder, CageOp, Element, NoGeometry, ThickenParameters};

fn thicken(faces: Vec<CageFaceId>, distance: f64, both_sides: bool, with_sides: bool) -> CageOp {
    CageOp::Thicken(ThickenParameters {
        faces,
        distance,
        both_sides,
        with_sides,
    })
}

fn first_face(cage: &Cage) -> CageFaceId {
    cage.faces().next().map(|(id, _)| id).expect("a face")
}

/// The cage after the tool, checked, with the elements it reports.
fn run(cage: &Cage, op: CageOp) -> crate::Applied {
    let applied = cage.apply(&op, &NoGeometry).expect("the tool runs");
    assert_eq!(applied.cage.check(), Ok(()));
    applied
}

/// The z component of the unit normal of a face.
fn face_normal_z(cage: &Cage, face: CageFaceId) -> f64 {
    let topology = cage.topology();
    cage.face_normal(topology.face_index(face).expect("a face of the cage"))
        .expect("a face with an area")
        .z
}

fn characteristic(cage: &Cage) -> i64 {
    cage.vertex_count() as i64 - cage.edge_count() as i64 + cage.face_count() as i64
}

#[test]
fn a_flat_sheet_thickened_with_sides_is_one_closed_slab_that_faces_outward() {
    let cage = sheet(4.0, 4.0, [4, 4]);
    let applied = run(&cage, thicken(vec![first_face(&cage)], 2.0, false, true));
    let result = &applied.cage;
    // 25 vertices and 16 faces twice, and a quad per boundary edge: 16 of them.
    assert_eq!(result.vertex_count(), 50);
    assert_eq!(result.face_count(), 16 + 16 + 16);
    assert_eq!(characteristic(result), 2, "a closed slab is a sphere");
    let topology = result.topology();
    assert_eq!(topology.component_count(), 1);
    assert!(topology.is_component_closed(0), "the sheet with its sides is closed");
    // The original stays, the copy lies 2 above and faces as the surface did; the original is the inner sheet and faces
    // the other way: the slab faces outward.
    for (id, vertex) in cage.vertices() {
        assert_eq!(result.vertex(id).position(), vertex.position());
    }
    let copy: Vec<Vec3> = result
        .vertices()
        .filter(|(id, _)| cage.try_vertex(*id).is_none())
        .map(|(_, v)| v.position())
        .collect();
    assert_eq!(copy.len(), 25);
    assert!(copy.iter().all(|p| (p.z - 2.0).abs() < 1e-12));
    assert!(
        (result.signed_volume() - 32.0).abs() < 1e-9,
        "the volume is {}",
        result.signed_volume()
    );
    for (id, _) in cage.faces() {
        assert!(
            face_normal_z(result, id) < -0.5,
            "the original sheet faces against the thickness"
        );
    }
    for &id in &applied.selection.faces {
        assert!(
            face_normal_z(result, id) > 0.5,
            "the copy keeps the orientation of the surface"
        );
    }
    assert_eq!(
        applied.selection.faces.len(),
        16,
        "the faces of the copy are left selected"
    );
    assert_eq!(applied.created.faces.len(), 32, "the copy and the walls are new");
    for face in &applied.selection.faces {
        assert!(cage.try_face(*face).is_none());
    }
}

#[test]
fn a_negative_distance_goes_against_the_normal_and_gives_faces_that_point_outward() {
    let cage = sheet(4.0, 4.0, [4, 4]);
    let applied = run(&cage, thicken(vec![first_face(&cage)], -2.0, false, true));
    assert!((applied.cage.signed_volume() - 32.0).abs() < 1e-9);
    // The original is the outer sheet and keeps its orientation; the copy below it is reversed.
    for (id, _) in cage.faces() {
        assert!(face_normal_z(&applied.cage, id) > 0.5);
    }
    for &id in &applied.selection.faces {
        assert!(face_normal_z(&applied.cage, id) < -0.5);
    }
    let lowest = applied
        .cage
        .positions()
        .iter()
        .map(|p| p.z)
        .fold(f64::INFINITY, f64::min);
    assert!((lowest + 2.0).abs() < 1e-12);
}

#[test]
fn on_both_sides_each_sheet_is_half_the_distance_from_the_middle_surface() {
    let cage = sheet(4.0, 4.0, [4, 4]);
    let applied = run(&cage, thicken(vec![first_face(&cage)], 2.0, true, true));
    let zs: Vec<f64> = applied.cage.positions().iter().map(|p| p.z).collect();
    assert_eq!(zs.iter().filter(|&&z| (z + 1.0).abs() < 1e-12).count(), 25);
    assert_eq!(zs.iter().filter(|&&z| (z - 1.0).abs() < 1e-12).count(), 25);
    assert!((applied.cage.signed_volume() - 32.0).abs() < 1e-9);
}

#[test]
fn without_sides_the_copy_is_an_open_component_of_its_own() {
    let cage = sheet(4.0, 4.0, [4, 4]);
    let applied = run(&cage, thicken(vec![first_face(&cage)], 1.0, false, false));
    let result = &applied.cage;
    assert_eq!(result.vertex_count(), 50);
    assert_eq!(result.face_count(), 32);
    let topology = result.topology();
    assert_eq!(topology.component_count(), 2);
    assert!(!topology.is_component_closed(0) && !topology.is_component_closed(1));
    assert!(applied.created.faces.len() == 16 && applied.selection.faces == applied.created.faces);
    // The rim keeps its tags: no crease was made.
    assert!(result.edges().all(|(_, e)| e.sharpness() == Sharpness::Smooth));
}

#[test]
fn the_rim_edges_on_both_sheets_become_creases_when_sides_are_made() {
    let cage = sheet(4.0, 4.0, [4, 4]);
    let result = run(&cage, thicken(vec![first_face(&cage)], 1.0, false, true)).cage;
    let creases: Vec<_> = result
        .edges()
        .filter(|(_, e)| e.sharpness() == Sharpness::Crease)
        .map(|(id, _)| id)
        .collect();
    assert_eq!(creases.len(), 32, "16 rim edges on each sheet");
    // The edges between a vertex and its copy are smooth: the wall is one smooth strip.
    let upright = result
        .edges()
        .filter(|(_, e)| {
            let [a, b] = e.vertices().map(|v| result.vertex(v).position());
            (a.x - b.x).abs() < 1e-12 && (a.y - b.y).abs() < 1e-12 && (a.z - b.z).abs() > 0.5
        })
        .count();
    assert_eq!(upright, 16, "one edge between a rim vertex and its copy");
    assert!(
        result
            .edges()
            .filter(|(_, e)| {
                let [a, b] = e.vertices().map(|v| result.vertex(v).position());
                (a.x - b.x).abs() < 1e-12 && (a.y - b.y).abs() < 1e-12 && (a.z - b.z).abs() > 0.5
            })
            .all(|(_, e)| e.sharpness() == Sharpness::Smooth)
    );
}

#[test]
fn the_copy_keeps_the_tags_of_the_original() {
    let base = grid(4, 4, |i, j| 0.1 * ((i + 2 * j) % 3) as f64);
    let tagged_cage = tagged(&base, 4, &[((1, 1), (2, 1)), ((2, 1), (3, 1))], Sharpness::Crease);
    let semi = {
        let mut builder = CageBuilder::new(&tagged_cage);
        builder.set_sharpness(grid_edge(&tagged_cage, 4, (1, 2), (2, 2)), Sharpness::Semi(1.5));
        builder.set_corner(tagged_cage.vertex_by_number(13).expect("a vertex"), true);
        builder.finish().cage
    };
    let applied = run(&semi, thicken(vec![first_face(&semi)], 0.5, false, false));
    let result = applied.cage;
    // Edges and vertices of the copy by the numbers of their originals: the copy is a new cage part in the same order.
    let originals: Vec<_> = semi.edges().collect();
    let copies: Vec<_> = result.edges().filter(|(id, _)| semi.try_edge(*id).is_none()).collect();
    assert_eq!(originals.len(), copies.len());
    let tag_count = |edges: &[(crate::CageEdgeId, &crate::CageEdge)], tag: Sharpness| {
        edges.iter().filter(|(_, e)| e.sharpness() == tag).count()
    };
    for tag in [Sharpness::Crease, Sharpness::Semi(1.5)] {
        assert_eq!(tag_count(&originals, tag), tag_count(&copies, tag), "{tag:?}");
        assert!(tag_count(&copies, tag) > 0);
    }
    let corner_copies = result
        .vertices()
        .filter(|(id, v)| semi.try_vertex(*id).is_none() && v.is_corner())
        .count();
    assert_eq!(corner_copies, 1);
    assert!(
        result
            .vertices()
            .filter(|(id, _)| semi.try_vertex(*id).is_none())
            .all(|(_, v)| !v.is_frozen())
    );
}

#[test]
fn a_closed_component_is_copied_without_walls_into_two_closed_components() {
    let cage = jittered(&sphere(8, 4, 4.0), 0.05, 3);
    let applied = run(&cage, thicken(vec![first_face(&cage)], 1.0, false, true));
    let result = &applied.cage;
    assert_eq!(result.vertex_count(), 2 * cage.vertex_count());
    assert_eq!(result.face_count(), 2 * cage.face_count());
    let topology = result.topology();
    assert_eq!(topology.component_count(), 2);
    assert!(topology.is_component_closed(0) && topology.is_component_closed(1));
}

#[test]
fn only_the_components_of_the_given_faces_are_thickened() {
    let first = sheet(2.0, 2.0, [2, 2]);
    let both = first
        .apply(
            &crate::ops_test_support::plane_op(Vec3::new(10.0, 0.0, 0.0), 2.0, 2.0, [2, 2]),
            &NoGeometry,
        )
        .expect("a second plane")
        .cage;
    let target = both
        .faces()
        .last()
        .map(|(id, _)| id)
        .expect("a face of the second sheet");
    let result = run(&both, thicken(vec![target], 1.0, false, true)).cage;
    assert_eq!(result.vertex_count(), 9 + 18);
    for (id, vertex) in first.vertices() {
        assert_eq!(
            result.vertex(id).position(),
            vertex.position(),
            "the first sheet is untouched"
        );
    }
    assert_eq!(result.topology().component_count(), 2);
}

/// The distance of a point from the surface of a complex, from a dense sample.
fn distance_from_surface(complex: &crate::Complex, p: Vec3) -> f64 {
    let mut best = f64::INFINITY;
    for face in complex.faces() {
        let range = face.surface.knot_range();
        let steps = 120;
        for i in 0..=steps {
            for j in 0..=steps {
                let u = range.min.x + (range.max.x - range.min.x) * f64::from(i) / f64::from(steps);
                let v = range.min.y + (range.max.y - range.min.y) * f64::from(j) / f64::from(steps);
                best = best.min(face.surface.eval(u, v).dist(p));
            }
        }
    }
    best
}

/// How far the distance of the limit point of a copy vertex of the dome from the surface lies from the distance asked, as
/// measured over every vertex: the limit point of a vertex moved along the normal of the surface is the average of the
/// moves of its neighbours, whose normals differ from its own by the curvature times the spacing, so the deviation is of
/// the second order in that angle (here 0.24 per millimetre of spacing, at the distance 0.5).
const DOME_DEVIATION: f64 = 9.1e-3;

#[test]
fn on_a_curved_cage_the_limit_points_of_the_copy_are_the_distance_from_the_surface() {
    // A dome of curvature 0.24 over a grid of spacing 1, thickened by 0.5.
    let cage = grid(6, 6, |i, j| {
        let (x, y) = (i as f64 - 3.0, j as f64 - 3.0);
        2.0 - 0.12 * (x * x + y * y)
    });
    let distance = 0.5;
    let result = run(&cage, thicken(vec![first_face(&cage)], distance, false, false)).cage;
    let original = {
        let layout = cage.layout(SubdFaces::Merged).expect("a layout");
        layout.surface(&cage.positions()).expect("a surface")
    };
    let limits = limit_points(&result);
    let topology = result.topology();
    let mut worst: f64 = 0.0;
    for (id, _) in result.vertices().filter(|(id, _)| cage.try_vertex(*id).is_none()) {
        let at = topology.vertex_index(id).expect("a vertex").at();
        worst = worst.max((distance_from_surface(&original, limits[at]) - distance).abs());
    }
    assert_pinned(worst, DOME_DEVIATION);
}

#[test]
fn at_a_corner_without_a_normal_the_mean_of_the_normals_of_its_cells_is_used() {
    // A flat sheet with a corner tag at an inner vertex: four cells without a cap, no limit normal.
    let cage = sheet(4.0, 4.0, [4, 4]);
    let inner = cage.vertex_by_number(13).expect("the middle vertex");
    let mut builder = CageBuilder::new(&cage);
    builder.set_corner(inner, true);
    let cornered = builder.finish().cage;
    let result = run(&cornered, thicken(vec![first_face(&cornered)], 1.0, false, true)).cage;
    assert!(
        result
            .positions()
            .iter()
            .all(|p| p.z.abs() < 1e-12 || (p.z - 1.0).abs() < 1e-12)
    );
}

#[test]
fn at_a_crease_the_normals_of_its_two_sectors_are_averaged() {
    // A tent: a ridge along the middle row of vertices, whose vertices have two sectors with the normals (±s, 0, c).
    let cage = grid(4, 4, |i, _| 1.0 - 0.5 * (i as f64 - 2.0).abs());
    let ridge: Vec<_> = (0..4).map(|j| grid_edge(&cage, 4, (2, j), (2, j + 1))).collect();
    let mut builder = CageBuilder::new(&cage);
    for edge in ridge {
        builder.set_sharpness(edge, Sharpness::Crease);
    }
    let creased = builder.finish().cage;
    let result = run(&creased, thicken(vec![first_face(&creased)], 1.0, false, false)).cage;
    // The ridge vertex (2, 2) is number 13; its copy is straight above it.
    let ridge_vertex = creased
        .vertex(creased.vertex_by_number(13).expect("a vertex"))
        .position();
    let copy = result
        .vertices()
        .filter(|(id, _)| creased.try_vertex(*id).is_none())
        .map(|(_, v)| v.position())
        .find(|p| (p.x - ridge_vertex.x).abs() < 1e-12 && (p.y - ridge_vertex.y).abs() < 1e-12)
        .expect("the copy of the ridge vertex");
    assert!(
        (copy.z - ridge_vertex.z - 1.0).abs() < 1e-9,
        "the copy is straight above: {copy:?}"
    );
}

#[test]
fn a_vertex_whose_sectors_face_against_each_other_has_no_normal() {
    // A sheet folded flat onto itself along a crease: the two sectors of the crease vertices face +z and −z.
    let mut cage = grid(4, 4, |_, _| 0.0);
    let crease: Vec<_> = (0..4).map(|j| grid_edge(&cage, 4, (2, j), (2, j + 1))).collect();
    let mut builder = CageBuilder::new(&cage);
    for edge in crease {
        builder.set_sharpness(edge, Sharpness::Crease);
    }
    for j in 0..=4usize {
        for i in 3..=4usize {
            let id = cage.vertex_by_number((j * 5 + i + 1) as u32).expect("a vertex");
            builder.set_position(id, Vec3::new(4.0 - i as f64 + 0.01 * j as f64, j as f64, 0.0));
        }
    }
    cage = builder.finish().cage;
    let error = fails(&cage, thicken(vec![first_face(&cage)], 1.0, false, false));
    assert!(matches!(error, CageError::NoNormal(_)), "{error:?}");
}

#[test]
fn thicken_names_what_it_cannot_do() {
    let cage = sheet(4.0, 4.0, [2, 2]);
    let face = first_face(&cage);
    assert_eq!(
        fails(&cage, thicken(vec![], 1.0, false, true)),
        CageError::EmptySelection
    );
    assert_eq!(
        fails(&cage, thicken(vec![face], f64::NAN, false, true)),
        CageError::NotFinite(Parameter::Offset)
    );
    assert_eq!(
        fails(&cage, thicken(vec![face], f64::INFINITY, false, true)),
        CageError::NotFinite(Parameter::Offset)
    );
    assert_eq!(
        fails(&cage, thicken(vec![face], LINEAR_RESOLUTION / 2.0, false, true)),
        CageError::ValueOutOfRange(Parameter::Offset)
    );
    assert_eq!(
        fails(&cage, thicken(vec![face], 0.0, true, true)),
        CageError::ValueOutOfRange(Parameter::Offset)
    );
    // A vertex of two edges inside the surface has no fan: the cage has no surface there.
    let topology = cage.topology();
    let inner = (0..topology.edge_count())
        .map(crate::EdgeIndex::from_at)
        .find(|&edge| !topology.is_boundary_edge(edge))
        .map(|edge| topology.edge_id(edge))
        .expect("an inner edge");
    let (broken, middle) = insert_vertex_on_edge(&cage, inner);
    assert_eq!(
        fails(&broken, thicken(vec![first_face(&broken)], 1.0, false, true)),
        CageError::NoSurface(Element::Vertex(middle))
    );
}

#[test]
fn thicken_leaves_frozen_vertices_and_is_deterministic() {
    let cage = sheet(4.0, 4.0, [2, 2]);
    let frozen = cage.vertex_by_number(5).expect("a vertex");
    let mut builder = CageBuilder::new(&cage);
    builder.set_frozen(frozen, true);
    let cage = builder.finish().cage;
    let op = thicken(vec![first_face(&cage)], 2.0, true, true);
    let first = run(&cage, op.clone());
    assert_eq!(first.cage.vertex(frozen).position(), cage.vertex(frozen).position());
    let second = run(&cage, op);
    assert_eq!(snapshot(&first.cage), snapshot(&second.cage));
}

#[test]
fn a_thickened_sheet_with_sides_converts_into_one_closed_component() {
    for both_sides in [false, true] {
        let cage = grid(6, 6, |i, j| {
            let (x, y) = (i as f64 - 3.0, j as f64 - 3.0);
            2.0 - 0.12 * (x * x + y * y)
        });
        let result = run(&cage, thicken(vec![first_face(&cage)], 0.5, both_sides, true)).cage;
        let layout = result.layout(SubdFaces::Merged).expect("the slab has a layout");
        let complex = layout.surface(&result.positions()).expect("the slab has a surface");
        assert_eq!(complex.components().len(), 1, "both sides: {both_sides}");
        assert!(complex.components()[0].closed);
        assert_eq!(complex.euler_characteristic(), 2, "a slab is a sphere");
    }
}

#[test]
fn thicken_on_a_symmetric_cage_is_thicken_on_the_expanded_cage() {
    use crate::symmetry_tests::{centred_box, expanded, first_face, mirrored, signature};

    for planes in [1usize, 2] {
        let domain = mirrored(&centred_box([4.0, 4.0, 2.0], [4, 4, 2]), planes);
        let on_domain = run(&domain, thicken(vec![first_face(&domain)], -0.5, false, true)).cage;
        let whole = domain.expansion().expect("expandable").cage().clone();
        let on_whole = run(&whole, thicken(vec![first_face(&whole)], -0.5, false, true)).cage;
        assert_eq!(
            signature(&expanded(&on_domain)),
            signature(&on_whole),
            "{planes} planes"
        );
        assert_eq!(on_whole.vertex_count(), 2 * whole.vertex_count());
    }
}

#[test]
fn a_closed_result_faces_outward_for_either_sign_of_the_distance_and_every_option() {
    let flat = sheet(4.0, 4.0, [3, 3]);
    let dome = grid(4, 4, |i, j| {
        let (x, y) = (i as f64 - 2.0, j as f64 - 2.0);
        1.0 - 0.1 * (x * x + y * y)
    });
    for (name, cage) in [("flat", &flat), ("dome", &dome)] {
        for distance in [1.5, -1.5] {
            for both_sides in [false, true] {
                let result = run(cage, thicken(vec![first_face(cage)], distance, both_sides, true)).cage;
                assert!(result.topology().is_component_closed(0), "{name}");
                assert!(
                    result.signed_volume() > 0.0,
                    "{name}, distance {distance}, both sides {both_sides}: the volume is {}",
                    result.signed_volume()
                );
            }
        }
    }
    // A closed component copied outward is a shell: the outer sheet faces outward, the inner one inward.
    let ball = jittered(&sphere(8, 4, 4.0), 0.05, 3);
    for distance in [1.0, -1.0] {
        let shell = run(&ball, thicken(vec![first_face(&ball)], distance, false, true)).cage;
        assert!(
            shell.signed_volume() > 0.0,
            "the shell has material: {}",
            shell.signed_volume()
        );
    }
}

#[test]
fn without_sides_the_copy_faces_as_its_original_and_the_original_is_untouched_for_either_sign() {
    let cage = sheet(4.0, 4.0, [3, 3]);
    for distance in [1.5, -1.5] {
        let result = run(&cage, thicken(vec![first_face(&cage)], distance, false, false)).cage;
        for (id, face) in cage.faces() {
            assert_eq!(result.face(id).corners(), face.corners(), "the original is untouched");
            assert!(face_normal_z(&result, id) > 0.5);
        }
        let copies: Vec<_> = result.faces().filter(|(id, _)| cage.try_face(*id).is_none()).collect();
        assert_eq!(copies.len(), 9);
        for (id, _) in copies {
            assert!(face_normal_z(&result, id) > 0.5, "the copy faces as its original");
        }
    }
}
