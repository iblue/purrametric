//! Tests of the exchange of cages as OBJ.

use pm_numerics::Vec3;

use crate::ops_test_support::{apply, counts, snapshot};
use crate::test_support::{cube, grid};
use crate::{Cage, CageOp, ObjError, ObjMesh, ObjOptions, Sharpness};

fn parse(text: &str) -> Result<Cage, ObjError> {
    Cage::from_obj(text, &ObjOptions::default())
}

const SQUARE: &str = "v 0 0 0\nv 1 0 0\nv 1 1 0\nv 0 1 0\n";

#[test]
fn a_quad_a_triangle_and_a_pentagon_are_faces_of_their_sizes() {
    let text = "v 0 0 0\nv 1 0 0\nv 2 0 0\nv 2 1 0\nv 1 1 0\nv 0 1 0\nv 1 2 0\nf 1 2 5 6\nf 2 3 4 5\nf 6 5 4 7 7\n";
    // The third face repeats a vertex.
    assert_eq!(parse(text).err(), Some(ObjError::FaceRepeatsVertex { line: 10 }));
    let text = "v 0 0 0\nv 1 0 0\nv 2 0 0\nv 2 1 0\nv 1 1 0\nv 0 1 0\nv 1 2 0\nf 1 2 5 6\nf 2 3 4 5\nf 6 5 4 7\n";
    let cage = parse(text).expect("three faces");
    assert_eq!(counts(&cage), (7, 9, 3));
    let triangle = "v 0 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 3\n";
    assert_eq!(parse(triangle).expect("a triangle").face_count(), 1);
    let pentagon = "v 2 0 0\nv 0.6 1.9 0\nv -1.6 1.2 0\nv -1.6 -1.2 0\nv 0.6 -1.9 0\nf 1 2 3 4 5\n";
    let cage = parse(pentagon).expect("a pentagon");
    assert_eq!(cage.faces().next().expect("a face").1.corners().len(), 5);
}

#[test]
fn the_forms_of_a_corner_negative_indices_and_other_lines_are_read_as_the_standard_has_them() {
    let text = format!(
        "# a square\nmtllib none.mtl\no square\n{SQUARE}vt 0 0\nvn 0 0 1\ns off\nusemtl none\nf 1/1/1 2//1 3/1 -1\nl 1 2\n"
    );
    let cage = parse(&text).expect("a square");
    assert_eq!(counts(&cage), (4, 4, 1));
    // A negative index counts back from the last vertex defined so far.
    let face = cage.faces().next().expect("a face").1;
    let numbers: Vec<u32> = face.corners().iter().map(|&c| cage.vertex(c).number()).collect();
    assert_eq!(numbers, vec![1, 2, 3, 4]);
    // Windows line ends, a comment after data, a vertex with a weight and colours.
    let text = "v 0 0 0 1\r\nv 1 0 0 # the right one\r\nv 1 1 0 0.5 0.5 0.5\r\nv 0 1 0\r\nf 1 2 \\\r\n 3 4\r\n";
    assert_eq!(counts(&parse(text).expect("a square")), (4, 4, 1));
}

#[test]
fn a_vertex_no_face_uses_is_dropped_and_the_others_keep_the_order_of_the_file() {
    let text = "v 9 9 9\nv 0 0 0\nv 1 0 0\nv 0 1 0\nv 5 5 5\nf 2 3 4\n";
    let cage = parse(text).expect("a triangle");
    assert_eq!(cage.vertex_count(), 3);
    let positions: Vec<Vec3> = {
        let mut vertices: Vec<_> = cage.vertices().map(|(_, v)| (v.number(), v.position())).collect();
        vertices.sort_by_key(|v| v.0);
        vertices.into_iter().map(|v| v.1).collect()
    };
    assert_eq!(positions, vec![Vec3::ZERO, Vec3::X, Vec3::Y]);
}

#[test]
fn a_malformed_line_is_reported_with_its_line_number() {
    let cases: [(&str, ObjError); 8] = [
        ("v 0 0\nf 1 1 1\n", ObjError::BadVertex { line: 1 }),
        ("v 0 0 zero\n", ObjError::BadVertex { line: 1 }),
        ("v 0 0 NaN\n", ObjError::BadVertex { line: 1 }),
        ("v 0 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 x\n", ObjError::BadFace { line: 4 }),
        ("v 0 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 0\n", ObjError::BadFace { line: 4 }),
        ("v 0 0 0\nv 1 0 0\nv 0 1 0\nf 1 2\n", ObjError::FaceTooSmall { line: 4 }),
        (
            "v 0 0 0\nv 1 0 0\nv 0 1 0\n\nf 1 2 4\n",
            ObjError::IndexOutOfRange { line: 5, index: 4 },
        ),
        (
            "v 0 0 0\nv 1 0 0\nf 1 2 -3\n",
            ObjError::IndexOutOfRange { line: 3, index: -3 },
        ),
    ];
    for (text, expected) in cases {
        assert_eq!(parse(text).err(), Some(expected), "{text:?}");
    }
    let mut big = String::new();
    for k in 0..40 {
        big.push_str(&format!(
            "v {} {} 0\n",
            pm_numerics::cos(f64::from(k)),
            pm_numerics::sin(f64::from(k))
        ));
    }
    big.push('f');
    for k in 1..=33 {
        big.push_str(&format!(" {k}"));
    }
    assert_eq!(parse(&big).err(), Some(ObjError::FaceTooLarge { line: 41 }));
}

#[test]
fn an_edge_of_three_faces_and_a_vertex_of_two_fans_are_not_manifold_and_name_their_faces() {
    // Three triangles on the edge 1 2.
    let text = "v 0 0 0\nv 1 0 0\nv 0 1 0\nv 0 -1 0\nv 0 0 1\nf 1 2 3\nf 2 1 4\nf 1 2 5\n";
    assert_eq!(parse(text).err(), Some(ObjError::NotManifold { lines: vec![6, 7, 8] }));
    // Two triangles that meet at a vertex only.
    let text = "v 0 0 0\nv 1 0 0\nv 0 1 0\nv -1 0 0\nv 0 -1 0\nf 1 2 3\nf 1 4 5\n";
    assert_eq!(parse(text).err(), Some(ObjError::NotManifold { lines: vec![6, 7] }));
}

#[test]
fn a_mobius_strip_is_not_orientable_and_names_two_faces() {
    // The five triangles of the smallest Möbius strip.
    let text = "v 0 0 0\nv 1 0 0\nv 1 1 0\nv 0 1 0\nv 0.5 0.5 1\nf 1 2 3\nf 2 3 4\nf 3 4 5\nf 4 5 1\nf 5 1 2\n";
    match parse(text).err() {
        Some(ObjError::NotOrientable { lines }) => {
            assert!(lines.iter().all(|line| (6..=10).contains(line)), "{lines:?}");
            assert_ne!(lines[0], lines[1]);
        }
        other => panic!("not orientable expected, got {other:?}"),
    }
}

#[test]
fn the_faces_of_a_component_are_turned_to_run_as_its_first_face() {
    // A strip of two quads, the second written the other way round; and a separate triangle written clockwise.
    let text = "v 0 0 0\nv 1 0 0\nv 2 0 0\nv 2 1 0\nv 1 1 0\nv 0 1 0\nf 1 2 5 6\nf 2 5 4 3\n\
                v 5 0 0\nv 6 0 0\nv 5 1 0\nf 7 9 8\n";
    let cage = parse(text).expect("two components");
    assert_eq!(cage.check(), Ok(()));
    let snap = snapshot(&cage);
    // The first face is as written and the second was turned to run through the shared edge the other way.
    assert_eq!(snap.faces[0].1, vec![1, 2, 5, 6]);
    assert_eq!(snap.faces[1].1, vec![3, 4, 5, 2]);
    // The triangle is the first face of its component: as written.
    assert_eq!(snap.faces[2].1, vec![7, 9, 8]);
}

#[test]
fn unwelded_edges_become_creases_when_asked() {
    // Two quads with their own vertices that meet along the line x = 1.
    let text = "v 0 0 0\nv 1 0 0\nv 1 1 0\nv 0 1 0\nv 1 0 0\nv 2 0 0\nv 2 1 0\nv 1 1 0\nf 1 2 3 4\nf 5 6 7 8\n";
    let plain = parse(text).expect("two faces");
    assert_eq!((plain.vertex_count(), plain.face_count()), (8, 2));
    let welded = Cage::from_obj(
        text,
        &ObjOptions {
            creases_at_unwelded_edges: true,
        },
    )
    .expect("welded");
    assert_eq!(counts(&welded), (6, 7, 2));
    let creases: Vec<_> = welded
        .edges()
        .filter(|(_, e)| e.sharpness() == Sharpness::Crease)
        .collect();
    assert_eq!(creases.len(), 1);
    // The edges two faces share by index stay smooth.
    let shared = "v 0 0 0\nv 1 0 0\nv 1 1 0\nv 0 1 0\nv 2 0 0\nv 2 1 0\nf 1 2 3 4\nf 2 5 6 3\n";
    let cage = Cage::from_obj(
        shared,
        &ObjOptions {
            creases_at_unwelded_edges: true,
        },
    )
    .expect("shared");
    assert!(cage.edges().all(|(_, e)| e.sharpness() == Sharpness::Smooth));
}

#[test]
fn the_export_is_deterministic_and_reads_back_to_the_same_cage() {
    let cage = cube();
    let text = cage.to_obj();
    assert_eq!(text, cage.to_obj());
    assert!(text.starts_with("# purrametric cage\n# vertex 1\nv "));
    assert!(text.contains("# face 6\nf "));
    let back = Cage::from_obj(&text, &ObjOptions::default()).expect("the export reads back");
    assert_eq!(
        snapshot(&back).vertices,
        snapshot(&cage)
            .vertices
            .iter()
            .map(|v| (v.0, v.1, false, false))
            .collect::<Vec<_>>()
    );
    assert_eq!(snapshot(&back).faces, snapshot(&cage).faces);
    // The text of the cage read back is the same text.
    assert_eq!(back.to_obj(), text);
}

#[test]
fn the_export_lists_the_numbers_in_order_and_the_tags_of_the_edges() {
    let mut builder = crate::CageBuilder::new(&grid(2, 1, |_, _| 0.0));
    let (edge, _) = grid(2, 1, |_, _| 0.0)
        .edges()
        .find(|(_, e)| e.number() == 1)
        .map(|(id, e)| (id, e.number()))
        .expect("an edge");
    builder.set_sharpness(edge, Sharpness::Crease);
    let cage = builder.finish().cage;
    let text = cage.to_obj();
    assert!(text.contains("# edge 1 crease 1 2\n"), "{text}");
    let vertex_comments: Vec<&str> = text.lines().filter(|l| l.starts_with("# vertex ")).collect();
    assert_eq!(vertex_comments.len(), 6);
    assert_eq!(vertex_comments[0], "# vertex 1");
    assert_eq!(vertex_comments[5], "# vertex 6");
}

#[test]
fn import_mesh_adds_the_components_to_the_cage() {
    let mesh = ObjMesh::parse(&format!("{SQUARE}f 1 2 3 4\n"), &ObjOptions::default()).expect("a square");
    assert_eq!(mesh.faces().len(), 1);
    assert_eq!(mesh.positions().len(), 4);
    let base = cube();
    let applied = apply(&base, CageOp::ImportMesh(mesh.clone()));
    assert_eq!(counts(&applied.cage), (12, 16, 7));
    assert_eq!(applied.created.faces.len(), 1);
    assert_eq!(applied.created.vertices.len(), 4);
    assert_eq!(applied.selection.faces, applied.created.faces);
    // The cage that was there keeps its numbers, and the new elements continue them.
    for vertex in snapshot(&base).vertices {
        assert!(snapshot(&applied.cage).vertices.contains(&vertex));
    }
    assert_eq!(
        applied.cage.vertex(applied.created.vertices[0]).number(),
        base.next_number(crate::ElementKind::Vertex)
    );
    // Twice the same mesh is two components.
    let twice = apply(&applied.cage, CageOp::ImportMesh(mesh));
    assert_eq!(twice.cage.face_count(), 8);
    assert_eq!(twice.cage.check(), Ok(()));
}

#[test]
fn creases_of_a_mesh_are_tagged_on_the_cage() {
    let text = "v 0 0 0\nv 1 0 0\nv 1 1 0\nv 0 1 0\nv 1 0 0\nv 2 0 0\nv 2 1 0\nv 1 1 0\nf 1 2 3 4\nf 5 6 7 8\n";
    let mesh = ObjMesh::parse(
        text,
        &ObjOptions {
            creases_at_unwelded_edges: true,
        },
    )
    .expect("a mesh");
    assert_eq!(mesh.creases().len(), 1);
    let cage = mesh.to_cage();
    assert_eq!(
        cage.edges().filter(|(_, e)| e.sharpness() == Sharpness::Crease).count(),
        1
    );
}
