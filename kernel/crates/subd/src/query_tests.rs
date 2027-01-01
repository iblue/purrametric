//! The queries on the surface: limit points and normals of the vertices, and the places of the faces of the cage.

use pm_numerics::{SplitMix64, Vec3};

use crate::cage::Cage;
use crate::complex::{Complex, SubdFaces};
use crate::ids::{FaceIndex, HalfEdgeIndex, VertexIndex};
use crate::layout::Layout;
use crate::sharpness::Sharpness;
use crate::surface_support::{cage_of, jittered, prism, sphere, torus};
use crate::test_support::{cube, grid, tagged};

/// How far a limit point from the surface may lie from its closed form: rounding of the surface.
const CLOSED_FORM: f64 = 1e-12;

fn converted(cage: &Cage) -> (std::sync::Arc<Layout>, Complex) {
    let layout = cage.layout(SubdFaces::Merged).expect("a layout");
    let complex = layout.surface(&cage.positions()).expect("a surface");
    (layout, complex)
}

/// The closed form of the limit point of a vertex whose faces are all quads and which has no sharp edge: (n² V + 4 Σ a +
/// Σ d) / (n (n + 5)), with the ends a of its edges and the vertices d across its faces.
fn smooth_limit(cage: &Cage, vertex: VertexIndex) -> Vec3 {
    let topology = cage.topology();
    let position = |v: VertexIndex| cage.vertex(topology.vertex_id(v)).position();
    let n = topology.valence(vertex) as f64;
    let mut sum = position(vertex) * (n * n);
    for h in topology.fan(vertex) {
        sum = sum + position(topology.target(h)) * 4.0;
        let corners: Vec<VertexIndex> = topology.face_vertices(topology.face(h)).collect();
        assert_eq!(corners.len(), 4, "a face of quads");
        let at = corners.iter().position(|&c| c == vertex).expect("a corner of its face");
        sum = sum + position(corners[(at + 2) % 4]);
    }
    sum * (1.0 / (n * (n + 5.0)))
}

#[test]
fn the_limit_point_of_a_vertex_is_the_point_of_its_closed_form_for_every_valence() {
    // Valence 3 at the corners of a cube, 4 on a torus, 5 and 3 at the poles and the face points of a refined sphere.
    for (name, cage) in [
        ("cube", jittered(&cube(), 0.1, 1)),
        ("torus", jittered(&torus(6, 5, 3.0, 1.0), 0.05, 2)),
        (
            "refined sphere",
            cage_of(&{
                let source = jittered(&sphere(5, 4, 1.0), 0.03, 3);
                crate::refine::Mesh::from_cage(&source, |id, _| source.vertex(id).position())
                    .refine()
                    .mesh
            }),
        ),
    ] {
        let (layout, complex) = converted(&cage);
        for v in 0..cage.topology().vertex_count() {
            let vertex = VertexIndex::from_at(v);
            let expected = smooth_limit(&cage, vertex);
            let got = layout.limit_point(&complex, vertex);
            assert!(
                got.dist(expected) < CLOSED_FORM,
                "{name} vertex {v} of valence {}: {}",
                cage.topology().valence(vertex),
                got.dist(expected)
            );
        }
    }
}

#[test]
fn the_limit_point_of_a_boundary_vertex_is_a_cubic_spline_point_and_that_of_a_corner_is_the_vertex() {
    let cage = jittered(&grid(4, 4, |i, j| 0.1 * ((i + j) % 2) as f64), 0.05, 4);
    let (layout, complex) = converted(&cage);
    let topology = cage.topology();
    let position = |v: VertexIndex| cage.vertex(topology.vertex_id(v)).position();
    let mut corners = 0;
    let mut boundary = 0;
    for v in 0..topology.vertex_count() {
        let vertex = VertexIndex::from_at(v);
        if !topology.is_boundary_vertex(vertex) {
            continue;
        }
        let got = layout.limit_point(&complex, vertex);
        // The neighbours along the boundary: the ends of the two boundary edges at the vertex.
        let ends: Vec<VertexIndex> = topology
            .ring(vertex)
            .spokes
            .iter()
            .filter(|&&e| topology.is_boundary_edge(e))
            .map(|&e| {
                let [a, b] = topology.edge_ends(e);
                if a == vertex { b } else { a }
            })
            .collect();
        assert_eq!(ends.len(), 2);
        if topology.ring(vertex).faces.len() == 1 {
            corners += 1;
            assert!(got.dist(position(vertex)) < CLOSED_FORM);
        } else {
            boundary += 1;
            let expected = (position(ends[0]) + position(vertex) * 4.0 + position(ends[1])) * (1.0 / 6.0);
            assert!(got.dist(expected) < CLOSED_FORM, "{}", got.dist(expected));
        }
    }
    assert_eq!((corners, boundary), (4, 12));
}

#[test]
fn the_normal_of_the_surface_at_a_vertex_follows_its_faces() {
    // A flat sheet: the normal is +z everywhere, also at its boundary and corners.
    let flat = grid(3, 3, |_, _| 0.0);
    let (layout, complex) = converted(&flat);
    for v in 0..flat.topology().vertex_count() {
        let normal = layout
            .limit_normal(&complex, VertexIndex::from_at(v))
            .expect("a flat sheet has a normal");
        assert!(normal.dist(Vec3::Z) < 1e-12, "vertex {v}: {normal:?}");
    }
    // The corners of a cube: along the diagonal, outward.
    let cube = cube();
    let (layout, complex) = converted(&cube);
    for (k, (id, vertex)) in cube.vertices().enumerate() {
        let _ = id;
        let normal = layout
            .limit_normal(&complex, VertexIndex::from_at(k))
            .expect("a cube corner has a normal");
        let outward = vertex.position().normalized().expect("a corner is not the origin");
        assert!(
            normal.dist(outward) < 1e-9,
            "corner {k}: {normal:?} against {outward:?}"
        );
    }
    // A vertex in the middle of a crease has two sectors: the normal is not defined.
    let crease = tagged(
        &grid(4, 4, |_, _| 0.0),
        4,
        &(0..4).map(|i| ((i, 2), (i + 1, 2))).collect::<Vec<_>>(),
        Sharpness::Crease,
    );
    let (layout, complex) = converted(&crease);
    let middle = crate::test_support::grid_vertex(&crease, 4, 2, 2);
    let index = crease.topology().vertex_index(middle).expect("a vertex");
    assert_eq!(layout.limit_normal(&complex, index), None);
}

#[test]
fn a_place_of_a_cell_has_the_same_point_from_the_two_cells_that_share_its_side() {
    let cage = jittered(&prism(5, 1.0, 1.0), 0.05, 5);
    let (layout, complex) = converted(&cage);
    let topology = cage.topology();
    let mut random = SplitMix64::new(6);
    for f in 0..topology.face_count() {
        let face = FaceIndex::from_at(f);
        let sides = topology.face_sides(face);
        for corner in 0..sides {
            let next = (corner + 1) % sides;
            for _ in 0..4 {
                let t = random.unit();
                // The side from the edge point to the face point is the side s = 1 of the cell at `corner`, and the side
                // t = 1 of the cell at the next corner.
                let a = layout.evaluate(&complex, face, corner, 1.0, t).point;
                let b = layout.evaluate(&complex, face, next, t, 1.0).point;
                assert!(a.dist(b) < 1e-9, "face {f} corner {corner}: {}", a.dist(b));
            }
        }
    }
}

#[test]
fn the_places_of_a_face_of_four_sides_run_from_corner_to_corner() {
    let cage = jittered(&torus(5, 4, 3.0, 1.0), 0.05, 7);
    let (layout, complex) = converted(&cage);
    let topology = cage.topology();
    for f in 0..topology.face_count() {
        let face = FaceIndex::from_at(f);
        let corners: Vec<VertexIndex> = topology.face_vertices(face).collect();
        for (s, t, corner) in [(0.0, 0.0, 0), (1.0, 0.0, 1), (1.0, 1.0, 2), (0.0, 1.0, 3)] {
            let place = layout.locate_in_face(face, s, t);
            let surface = &complex.faces()[place.face].surface;
            let got = pm_geometry::SurfaceEval::eval(surface.as_ref(), place.u, place.v);
            let expected = layout.limit_point(&complex, corners[corner]);
            assert!(
                got.dist(expected) < 1e-9,
                "face {f} corner {corner}: {}",
                got.dist(expected)
            );
        }
    }
    let _ = HalfEdgeIndex::from_at(0);
}
