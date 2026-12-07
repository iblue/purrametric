//! Tests of the selection queries.

use pm_numerics::Vec3;

use crate::test_support::{box_parameters, cube, grid, grid_edge, grid_vertex, tagged};
use crate::{
    Cage, CageBuilder, CageEdgeId, CageFaceId, CageOp, CageVertexId, Element, ElementKinds, Elements, NoGeometry,
    SelectQuery, Sharpness, SimilarKind,
};

fn vertex(cage: &Cage, nx: usize, i: usize, j: usize) -> CageVertexId {
    grid_vertex(cage, nx, i, j)
}

fn edge(cage: &Cage, nx: usize, a: (usize, usize), b: (usize, usize)) -> CageEdgeId {
    grid_edge(cage, nx, a, b)
}

fn face(cage: &Cage, nx: usize, i: usize, j: usize) -> CageFaceId {
    cage.face_by_number((j * nx + i + 1) as u32).expect("a face")
}

fn numbers(cage: &Cage, elements: &Elements) -> (Vec<u32>, Vec<u32>, Vec<u32>) {
    (
        elements.vertices.iter().map(|&v| cage.vertex(v).number()).collect(),
        elements.edges.iter().map(|&e| cage.edge(e).number()).collect(),
        elements.faces.iter().map(|&f| cage.face(f).number()).collect(),
    )
}

fn only_vertices(vertices: &[CageVertexId]) -> Elements {
    Elements {
        vertices: vertices.to_vec(),
        ..Elements::default()
    }
}

fn only_faces(faces: &[CageFaceId]) -> Elements {
    Elements {
        faces: faces.to_vec(),
        ..Elements::default()
    }
}

fn only_edges(edges: &[CageEdgeId]) -> Elements {
    Elements {
        edges: edges.to_vec(),
        ..Elements::default()
    }
}

#[test]
fn the_answers_list_each_kind_in_ascending_order_of_the_numbers() {
    let cage = grid(4, 4, |_, _| 0.0);
    for query in [
        SelectQuery::All(ElementKinds::ALL),
        SelectQuery::Loop(edge(&cage, 4, (1, 2), (2, 2))),
        SelectQuery::Ring(edge(&cage, 4, (1, 2), (2, 2))),
        SelectQuery::Similar(SimilarKind::BoundaryEdges),
    ] {
        let answer = cage.select(&query);
        let (vertices, edges, faces) = numbers(&cage, &answer);
        for list in [vertices, edges, faces] {
            assert!(list.windows(2).all(|pair| pair[0] < pair[1]), "{query:?}");
        }
        assert_eq!(answer, cage.select(&query), "the same query gives the same answer");
    }
}

#[test]
fn a_loop_selects_its_edges_and_vertices_and_a_ring_its_edges() {
    let cage = grid(4, 4, |_, _| 0.0);
    let loop_ = cage.select(&SelectQuery::Loop(edge(&cage, 4, (1, 2), (2, 2))));
    assert_eq!((loop_.vertices.len(), loop_.edges.len(), loop_.faces.len()), (5, 4, 0));
    let expected: Vec<_> = (0..5).map(|i| vertex(&cage, 4, i, 2)).collect();
    for v in expected {
        assert!(loop_.vertices.contains(&v));
    }
    let ring = cage.select(&SelectQuery::Ring(edge(&cage, 4, (1, 2), (2, 2))));
    assert_eq!((ring.vertices.len(), ring.edges.len(), ring.faces.len()), (0, 5, 0));
    assert!(ring.edges.contains(&edge(&cage, 4, (1, 0), (2, 0))));
    assert!(ring.edges.contains(&edge(&cage, 4, (1, 4), (2, 4))));
}

#[test]
fn a_face_loop_selects_the_quads_through_two_faces() {
    let cage = grid(3, 3, |_, _| 0.0);
    let lane = cage.select(&SelectQuery::FaceLoop([face(&cage, 3, 0, 1), face(&cage, 3, 1, 1)]));
    assert_eq!(
        lane.faces,
        vec![face(&cage, 3, 0, 1), face(&cage, 3, 1, 1), face(&cage, 3, 2, 1)]
    );
    assert!(lane.vertices.is_empty() && lane.edges.is_empty());
    // Faces that are no neighbours select nothing.
    let none = cage.select(&SelectQuery::FaceLoop([face(&cage, 3, 0, 0), face(&cage, 3, 2, 2)]));
    assert!(none.is_empty());
}

#[test]
fn handles_that_name_nothing_select_nothing() {
    let cage = grid(2, 2, |_, _| 0.0);
    let other = grid(5, 5, |_, _| 0.0);
    let stranger_edge = other.edges().last().expect("an edge").0;
    let stranger_face = other.faces().last().expect("a face").0;
    let stranger_vertex = other.vertices().last().expect("a vertex").0;
    assert!(cage.select(&SelectQuery::Loop(stranger_edge)).is_empty());
    assert!(cage.select(&SelectQuery::Ring(stranger_edge)).is_empty());
    assert!(
        cage.select(&SelectQuery::FaceLoop([stranger_face, face(&cage, 2, 0, 0)]))
            .is_empty()
    );
    assert!(
        cage.select(&SelectQuery::Between([
            Element::Vertex(stranger_vertex),
            Element::Vertex(vertex(&cage, 2, 0, 0))
        ]))
        .is_empty()
    );
    assert!(
        cage.select(&SelectQuery::Grow(only_vertices(&[stranger_vertex])))
            .is_empty()
    );
}

#[test]
fn grow_widens_each_kind_by_one_ring_and_shrink_undoes_it() {
    let cage = grid(4, 4, |_, _| 0.0);
    // A vertex grows to itself and its four neighbours.
    let centre = vertex(&cage, 4, 2, 2);
    let grown = cage.select(&SelectQuery::Grow(only_vertices(&[centre])));
    assert_eq!(grown.vertices.len(), 5);
    assert!(
        grown.edges.is_empty() && grown.faces.is_empty(),
        "only the kinds in the selection grow"
    );
    // A face grows to the nine faces that share a vertex with it.
    let grown = cage.select(&SelectQuery::Grow(only_faces(&[face(&cage, 4, 1, 1)])));
    assert_eq!(grown.faces.len(), 9);
    // An edge grows to itself and the six edges that share a vertex with it, in a grid: 3 + 3 + itself.
    let grown = cage.select(&SelectQuery::Grow(only_edges(&[edge(&cage, 4, (1, 1), (2, 1))])));
    assert_eq!(grown.edges.len(), 7);
    // At the border of the cage the ring is cut off.
    let grown = cage.select(&SelectQuery::Grow(only_faces(&[face(&cage, 4, 0, 0)])));
    assert_eq!(grown.faces.len(), 4);

    // Shrink gives back at least what was grown from, and grow of a shrunk selection stays inside it.
    let cage = grid(5, 5, |_, _| 0.0);
    let selection = only_faces(&[face(&cage, 5, 2, 2)]);
    let big = cage.select(&SelectQuery::Grow(selection.clone()));
    let back = cage.select(&SelectQuery::Shrink(big.clone()));
    assert_eq!(back, selection);
    let smaller = cage.select(&SelectQuery::Shrink(selection.clone()));
    assert!(smaller.is_empty(), "one face touches faces that are not selected");
    let regrown = cage.select(&SelectQuery::Grow(back));
    assert!(regrown.faces.iter().all(|f| big.faces.contains(f)));
}

#[test]
fn shrink_keeps_what_touches_only_selected_elements_of_its_kind() {
    let cage = grid(4, 4, |_, _| 0.0);
    let all_vertices = cage.select(&SelectQuery::All(ElementKinds::VERTICES));
    assert_eq!(cage.select(&SelectQuery::Shrink(all_vertices.clone())), all_vertices);
    // Without one corner the vertices that touch it go too.
    let corner = vertex(&cage, 4, 0, 0);
    let without: Vec<_> = all_vertices.vertices.iter().copied().filter(|&v| v != corner).collect();
    let shrunk = cage.select(&SelectQuery::Shrink(only_vertices(&without)));
    assert_eq!(shrunk.vertices.len(), 25 - 1 - 2);
    assert!(!shrunk.vertices.contains(&vertex(&cage, 4, 1, 0)));
    // Edges and faces: a row of faces keeps the faces whose neighbours are all in the row.
    let row: Vec<_> = (0..4).map(|i| face(&cage, 4, i, 1)).collect();
    let none = cage.select(&SelectQuery::Shrink(only_faces(&row)));
    assert!(
        none.faces.is_empty(),
        "every face of a row touches a face above or below that is not selected"
    );
    let block: Vec<_> = (0..4)
        .flat_map(|i| (0..3).map(move |j| (i, j)))
        .map(|(i, j)| face(&cage, 4, i, j))
        .collect();
    let kept = cage.select(&SelectQuery::Shrink(only_faces(&block)));
    // Of three rows of four, the faces of the top row touch the fourth row, which is not selected; the border of the
    // cage has nothing beyond it.
    assert_eq!(kept.faces.len(), 8);
    let edges = cage.select(&SelectQuery::All(ElementKinds::EDGES));
    assert_eq!(cage.select(&SelectQuery::Shrink(edges.clone())), edges);
}

#[test]
fn between_two_vertices_is_the_shortest_path_with_the_smallest_numbers() {
    let cage = grid(3, 3, |_, _| 0.0);
    let (a, b) = (vertex(&cage, 3, 0, 0), vertex(&cage, 3, 2, 2));
    let path = cage.select(&SelectQuery::Between([Element::Vertex(a), Element::Vertex(b)]));
    // Four edges between opposite corners of a grid of 3 × 3 vertices ... of 2 + 2 steps.
    assert_eq!((path.vertices.len(), path.edges.len(), path.faces.len()), (5, 4, 0));
    // Among the six paths the one through the vertices of the smallest numbers: along the bottom row, then up.
    let expected = [(0, 0), (1, 0), (2, 0), (2, 1), (2, 2)].map(|(i, j)| vertex(&cage, 3, i, j));
    let mut want: Vec<_> = expected.to_vec();
    want.sort_by_key(|&v| cage.vertex(v).number());
    assert_eq!(path.vertices, want);
    // The same two the other way round give the same chain.
    let back = cage.select(&SelectQuery::Between([Element::Vertex(b), Element::Vertex(a)]));
    assert_eq!(back.vertices.len(), 5);
    // The same vertex twice is that vertex.
    let one = cage.select(&SelectQuery::Between([Element::Vertex(a), Element::Vertex(a)]));
    assert_eq!((one.vertices.len(), one.edges.len()), (1, 0));
}

#[test]
fn between_faces_goes_through_shared_edges_and_between_edges_through_the_nearest_ends() {
    let cage = grid(3, 3, |_, _| 0.0);
    let (a, b) = (face(&cage, 3, 0, 0), face(&cage, 3, 2, 2));
    let path = cage.select(&SelectQuery::Between([Element::Face(a), Element::Face(b)]));
    // Through four faces' edges: five faces, and the smallest numbers: along the bottom row then up.
    assert_eq!(path.faces.len(), 5);
    assert_eq!(
        path.faces,
        vec![
            face(&cage, 3, 0, 0),
            face(&cage, 3, 1, 0),
            face(&cage, 3, 2, 0),
            face(&cage, 3, 2, 1),
            face(&cage, 3, 2, 2)
        ]
    );
    assert!(path.vertices.is_empty() && path.edges.is_empty());

    let first = edge(&cage, 3, (0, 0), (1, 0));
    let second = edge(&cage, 3, (2, 3), (3, 3));
    let chain = cage.select(&SelectQuery::Between([Element::Edge(first), Element::Edge(second)]));
    assert!(chain.edges.contains(&first) && chain.edges.contains(&second));
    // From the end (1, 0) to the end (2, 3): one step right, three up.
    assert_eq!(chain.edges.len(), 2 + 4);
    // A face and a vertex: the vertex path from the face's corners.
    let mixed = cage.select(&SelectQuery::Between([
        Element::Face(a),
        Element::Vertex(vertex(&cage, 3, 3, 3)),
    ]));
    assert!(mixed.faces.contains(&a));
    assert_eq!(
        mixed.edges.len(),
        4,
        "from the corner (1, 1) of the face to (3, 3): four steps"
    );
}

#[test]
fn between_elements_of_different_components_is_the_two_elements() {
    let plane = CageOp::Plane(crate::PlaneParameters {
        placement: crate::Placement {
            frame: pm_geometry::Frame::WORLD,
            anchor: crate::Anchor::Corner,
        },
        length: 1.0,
        width: 1.0,
        faces: [1, 1],
    });
    let cage = Cage::new()
        .apply(&plane, &NoGeometry)
        .expect("a plane")
        .cage
        .apply(&plane, &NoGeometry)
        .expect("a plane")
        .cage;
    let a = cage.vertex_by_number(1).expect("a vertex");
    let b = cage.vertex_by_number(5).expect("a vertex");
    let answer = cage.select(&SelectQuery::Between([Element::Vertex(a), Element::Vertex(b)]));
    assert_eq!((answer.vertices.len(), answer.edges.len()), (2, 0));
    let faces = cage.select(&SelectQuery::Between([
        Element::Face(cage.face_by_number(1).expect("a face")),
        Element::Face(cage.face_by_number(2).expect("a face")),
    ]));
    assert_eq!(faces.faces.len(), 2);
}

#[test]
fn linked_selects_whole_components() {
    let cage = Cage::new()
        .apply(&CageOp::Box(box_parameters([1.0, 1.0, 1.0], [1, 1, 1])), &NoGeometry)
        .expect("a box")
        .cage
        .apply(&CageOp::Box(box_parameters([1.0, 1.0, 1.0], [2, 1, 1])), &NoGeometry)
        .expect("a box")
        .cage;
    let first = cage.vertex_by_number(1).expect("a vertex");
    let linked = cage.select(&SelectQuery::Linked(only_vertices(&[first])));
    assert_eq!(
        (linked.vertices.len(), linked.edges.len(), linked.faces.len()),
        (8, 12, 6)
    );
    let second = cage.face_by_number(7).expect("a face");
    let linked = cage.select(&SelectQuery::Linked(only_faces(&[second])));
    assert_eq!(
        (linked.vertices.len(), linked.edges.len(), linked.faces.len()),
        (12, 20, 10)
    );
    // One element of each: both components.
    let both = cage.select(&SelectQuery::Linked(Elements {
        vertices: vec![first],
        edges: vec![],
        faces: vec![second],
    }));
    assert_eq!(both.faces.len(), 16);
    // An edge selects its component too.
    let edge = cage.edges().next().expect("an edge").0;
    assert_eq!(cage.select(&SelectQuery::Linked(only_edges(&[edge]))).faces.len(), 6);
    assert!(cage.select(&SelectQuery::Linked(Elements::default())).is_empty());
}

#[test]
fn similar_selects_creased_semi_sharp_boundary_edges_irregular_vertices_and_other_faces() {
    let cage = grid(3, 3, |_, _| 0.0);
    let creased = tagged(&cage, 3, &[((1, 1), (2, 1)), ((1, 2), (2, 2))], Sharpness::Crease);
    let tags = tagged(&creased, 3, &[((0, 1), (1, 1))], Sharpness::Semi(1.5));
    let creases = tags.select(&SelectQuery::Similar(SimilarKind::CreasedEdges));
    assert_eq!(creases.edges.len(), 2);
    let semi = tags.select(&SelectQuery::Similar(SimilarKind::SemiSharpEdges));
    assert_eq!(semi.edges, vec![edge(&tags, 3, (0, 1), (1, 1))]);
    let boundary = tags.select(&SelectQuery::Similar(SimilarKind::BoundaryEdges));
    assert_eq!(boundary.edges.len(), 12);
    assert!(boundary.vertices.is_empty() && boundary.faces.is_empty());

    // A grid without tags has no irregular vertex and only quads.
    assert!(
        cage.select(&SelectQuery::Similar(SimilarKind::IrregularVertices))
            .is_empty()
    );
    assert!(cage.select(&SelectQuery::Similar(SimilarKind::NonQuadFaces)).is_empty());
    // The semi-sharp edge makes its two ends irregular, with the tags as they are; the creased ones make darts or
    // creases: the crease (1,1)-(2,1) ends inside the sheet at both ends: two darts, and so does the other: four darts.
    let irregular = tags.select(&SelectQuery::Similar(SimilarKind::IrregularVertices));
    let expected: Vec<_> = [(0, 1), (1, 1), (2, 1), (1, 2), (2, 2)]
        .iter()
        .map(|&(i, j)| vertex(&tags, 3, i, j))
        .collect();
    for v in &expected {
        assert!(irregular.vertices.contains(v), "{v:?}");
    }
    // The ends at the boundary of a crease reaching the boundary are creases, not darts.
    let through = tagged(
        &cage,
        3,
        &[((1, 0), (1, 1)), ((1, 1), (1, 2)), ((1, 2), (1, 3))],
        Sharpness::Crease,
    );
    let irregular = through.select(&SelectQuery::Similar(SimilarKind::IrregularVertices));
    assert!(
        irregular.is_empty(),
        "a crease through the sheet from side to side has regular vertices: {irregular:?}"
    );
}

#[test]
fn a_cube_has_eight_irregular_vertices_and_a_triangle_is_not_a_quad() {
    let cube = cube();
    let irregular = cube.select(&SelectQuery::Similar(SimilarKind::IrregularVertices));
    assert_eq!(irregular.vertices.len(), 8, "three faces around a smooth vertex");
    // A corner tag on a vertex with four faces is irregular; on a vertex of the boundary with one face regular.
    let grid = grid(2, 2, |_, _| 0.0);
    let mut builder = CageBuilder::new(&grid);
    builder.set_corner(vertex(&grid, 2, 1, 1), true);
    builder.set_corner(vertex(&grid, 2, 0, 0), true);
    let tagged = builder.finish().cage;
    let irregular = tagged.select(&SelectQuery::Similar(SimilarKind::IrregularVertices));
    assert_eq!(irregular.vertices, vec![vertex(&tagged, 2, 1, 1)]);

    let mut builder = CageBuilder::new(&Cage::new());
    let corners = [Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::new(1.0, 1.0, 0.0)].map(|p| builder.add_vertex(p));
    let triangle = builder.add_face(&[corners[0], corners[1], corners[2]]);
    let quad = builder.add_face(&[corners[2], corners[1], corners[3]]);
    let cage = builder.finish().cage;
    let _ = quad;
    let faces = cage.select(&SelectQuery::Similar(SimilarKind::NonQuadFaces));
    assert_eq!(faces.faces.len(), 2);
    assert!(faces.faces.contains(&triangle));
}

#[test]
fn all_and_invert_select_the_chosen_kinds() {
    let cage = grid(2, 2, |_, _| 0.0);
    let faces = cage.select(&SelectQuery::All(ElementKinds::FACES));
    assert_eq!((faces.vertices.len(), faces.edges.len(), faces.faces.len()), (0, 0, 4));
    let edges = cage.select(&SelectQuery::All(ElementKinds::EDGES));
    assert_eq!(edges.edges.len(), 12);
    let none = cage.select(&SelectQuery::All(ElementKinds {
        vertices: false,
        edges: false,
        faces: false,
    }));
    assert!(none.is_empty());

    let selection = only_faces(&[face(&cage, 2, 0, 0), face(&cage, 2, 1, 1)]);
    let inverted = cage.select(&SelectQuery::Invert {
        selection: selection.clone(),
        kinds: ElementKinds::FACES,
    });
    assert_eq!(inverted.faces, vec![face(&cage, 2, 1, 0), face(&cage, 2, 0, 1)]);
    // Inverting twice is the identity within the kinds.
    let again = cage.select(&SelectQuery::Invert {
        selection: inverted,
        kinds: ElementKinds::FACES,
    });
    assert_eq!(again, selection);
    // The kinds are the only ones inverted: the vertices of the selection are not touched.
    let mixed = Elements {
        vertices: vec![vertex(&cage, 2, 0, 0)],
        edges: vec![],
        faces: vec![face(&cage, 2, 0, 0)],
    };
    let inverted = cage.select(&SelectQuery::Invert {
        selection: mixed,
        kinds: ElementKinds::ALL,
    });
    assert_eq!(
        (inverted.vertices.len(), inverted.edges.len(), inverted.faces.len()),
        (8, 12, 3)
    );
}
