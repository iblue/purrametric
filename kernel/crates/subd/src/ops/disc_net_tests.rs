//! The net of a disc: its counts, its orientation, and the triangle of an odd ring.

use std::collections::BTreeSet;

use super::DiscNet;
use crate::ops::centre::Centre;

/// The counts of faces around the tests run: every one of the smallest, and larger ones.
fn counts() -> Vec<usize> {
    (3..=24).chain([63, 64, 255, 256]).collect()
}

/// The edges of the faces, each once, as pairs with the smaller vertex first.
fn edges(net: &DiscNet) -> BTreeSet<[usize; 2]> {
    let mut edges = BTreeSet::new();
    for face in &net.faces {
        for (k, &a) in face.iter().enumerate() {
            let b = face[(k + 1) % face.len()];
            edges.insert([a.min(b), a.max(b)]);
        }
    }
    edges
}

#[test]
fn a_disc_with_a_middle_has_the_vertices_and_faces_of_its_middle_and_of_its_rings() {
    for around in counts() {
        let centre = Centre::of(around);
        let middle = centre.net();
        for rings in [1, 2, 4] {
            let net = DiscNet::new(around, rings, Some(centre));
            assert_eq!(net.vertices, middle.vertices + rings * around, "{around} × {rings}");
            assert_eq!(
                net.faces.len(),
                middle.faces.len() + rings * around,
                "{around} × {rings}"
            );
            // A disc: V − E + F = 1.
            let characteristic = net.vertices as i64 - edges(&net).len() as i64 + net.faces.len() as i64;
            assert_eq!(characteristic, 1, "{around} × {rings}");
            assert_eq!(net.rings.len(), rings + 1, "{around} × {rings}");
            assert_eq!(net.rings[0], middle.outline, "{around} × {rings}: the outline");
            assert_eq!(
                net.outer(),
                (net.vertices - around..net.vertices).collect::<Vec<_>>(),
                "{around} × {rings}: the outer ring is the last numbers"
            );
            let mut used = vec![false; net.vertices];
            for &v in net.faces.iter().flatten() {
                used[v] = true;
            }
            assert!(used.iter().all(|&u| u), "{around} × {rings}: every vertex is in a face");
        }
    }
}

#[test]
fn a_disc_with_a_hole_is_rings_of_quads_between_circles() {
    for around in counts() {
        for rings in [1, 3] {
            let net = DiscNet::new(around, rings, None);
            assert_eq!(net.vertices, (rings + 1) * around, "{around} × {rings}");
            assert_eq!(net.faces.len(), rings * around, "{around} × {rings}");
            assert!(net.faces.iter().all(|face| face.len() == 4), "{around} × {rings}");
            // An annulus: V − E + F = 0.
            let characteristic = net.vertices as i64 - edges(&net).len() as i64 + net.faces.len() as i64;
            assert_eq!(characteristic, 0, "{around} × {rings}");
        }
    }
}

#[test]
fn the_faces_are_consistently_oriented_and_no_side_has_more_than_two_faces() {
    for around in counts() {
        for centre in [Some(Centre::of(around)), None] {
            let net = DiscNet::new(around, 2, centre);
            let mut directed = BTreeSet::new();
            for face in &net.faces {
                for (k, &a) in face.iter().enumerate() {
                    let b = face[(k + 1) % face.len()];
                    assert!(
                        directed.insert([a, b]),
                        "{around}: the side {a} → {b} is in two faces the same way"
                    );
                }
            }
        }
    }
}

#[test]
fn the_first_ring_of_an_odd_count_has_one_triangle_on_the_apex_and_every_other_face_is_a_quad() {
    for around in counts() {
        let centre = Centre::of(around);
        let net = DiscNet::new(around, 3, Some(centre));
        let middle_faces = centre.net().faces.len();
        let triangles: Vec<usize> = (0..net.faces.len()).filter(|&f| net.faces[f].len() == 3).collect();
        match (around % 2, around) {
            (_, 3) => assert_eq!(triangles, vec![0], "the middle of 3 is a triangle"),
            (1, _) => {
                assert_eq!(triangles.len(), 1, "{around}");
                let face = &net.faces[triangles[0]];
                assert!(
                    triangles[0] >= middle_faces && triangles[0] < middle_faces + around,
                    "{around}: first ring"
                );
                let Centre::Grid { apex: Some(apex), .. } = centre else {
                    panic!("{around}: an odd count has an apex");
                };
                assert_eq!(
                    face[0], net.rings[0][apex],
                    "{around}: the apex is the vertex of the outline"
                );
            }
            _ => assert!(triangles.is_empty(), "{around}: no triangle"),
        }
    }
}

#[test]
#[should_panic(expected = "at least 3 faces around")]
fn a_disc_of_two_faces_around_is_refused() {
    let _ = DiscNet::new(2, 1, None);
}
