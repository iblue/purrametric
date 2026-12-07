//! Tests of operations on symmetric cages: each is compared with the same operation on the expanded cage, which has no
//! symmetry, applied to all images of what it names.

use std::collections::BTreeSet;

use pm_numerics::Vec3;

use crate::ops_test_support::apply;
use crate::symmetry_tests::{centred_box, expanded, mirrored, signature, tube, turned};
use crate::{
    Cage, CageEdgeId, CageFaceId, CageOp, CreaseParameters, DeleteParameters, Element, Elements, ExtrudeDirection,
    ExtrudeFacesParameters, Grouping, InsertLoopParameters, LoopSpacing, Sharpness, Site,
};

/// The symmetric cages the operations are tried on: one, two and three mirror planes, three and six sectors.
fn fixtures() -> Vec<(&'static str, Cage)> {
    let whole = centred_box([4.0, 4.0, 2.0], [4, 4, 2]);
    let wheel = tube(12, 3);
    vec![
        ("one plane", mirrored(&whole, 1)),
        ("two planes", mirrored(&whole, 2)),
        ("three planes", mirrored(&whole, 3)),
        ("three sectors", turned(&wheel, 3)),
        ("six sectors", turned(&wheel, 6)),
    ]
}

/// The sites of the corners of a face of a symmetric cage.
fn sites_of(cage: &Cage, face: CageFaceId) -> Vec<Site> {
    let group = cage.symmetries()[0].kind().group();
    cage.face(face)
        .corners()
        .iter()
        .map(|&corner| group.site(cage.vertex(corner).position()))
        .collect()
}

/// A face of the domain with an edge on a bounding plane: it is one of a pair of faces across the seam.
fn face_at_the_seam(cage: &Cage) -> CageFaceId {
    cage.faces()
        .map(|(id, _)| id)
        .find(|&face| {
            let sites = sites_of(cage, face);
            sites.iter().filter(|site| !matches!(site, Site::Interior)).count() == 2
        })
        .expect("a face with an edge on a bounding plane")
}

/// The images of a source face in the expansion.
fn orbit_faces(expansion: &crate::Expansion, face: CageFaceId) -> Vec<CageFaceId> {
    expansion
        .orbit(Element::Face(face))
        .into_iter()
        .map(|element| match element {
            Element::Face(id) => id,
            other => panic!("a face has faces as images, got {other:?}"),
        })
        .collect()
}

#[test]
fn an_extrude_across_the_seam_is_one_extrude_without_a_wall_at_the_plane() {
    for (name, domain) in fixtures() {
        let face = face_at_the_seam(&domain);
        let expansion = domain.expansion().expect("expandable");
        let parameters = |faces: Vec<CageFaceId>| {
            CageOp::ExtrudeFaces(ExtrudeFacesParameters {
                faces,
                grouping: Grouping::Region,
                direction: ExtrudeDirection::Normal,
                distance: 0.5,
            })
        };
        let result = apply(&domain, parameters(vec![face])).cage;
        let plain = apply(expansion.cage(), parameters(orbit_faces(&expansion, face))).cage;
        assert_eq!(signature(&expanded(&result)), signature(&plain), "{name}");
        assert_eq!(expanded(&result).check(), Ok(()), "{name}");
    }
}

#[test]
fn a_delete_on_a_symmetric_cage_deletes_the_face_and_its_images() {
    for (name, domain) in fixtures() {
        let face = face_at_the_seam(&domain);
        let expansion = domain.expansion().expect("expandable");
        let delete = |faces: Vec<CageFaceId>| {
            CageOp::Delete(DeleteParameters {
                elements: Elements {
                    faces,
                    ..Elements::default()
                },
            })
        };
        let result = apply(&domain, delete(vec![face])).cage;
        let plain = apply(expansion.cage(), delete(orbit_faces(&expansion, face))).cage;
        assert_eq!(signature(&expanded(&result)), signature(&plain), "{name}");
        assert!(result.face_count() < domain.face_count(), "{name}");
    }
}

#[test]
fn a_crease_on_a_symmetric_cage_creases_the_edge_and_its_images() {
    for (name, domain) in fixtures() {
        let group = domain.symmetries()[0].kind().group();
        let (edge, _) = domain
            .edges()
            .find(|(_, e)| {
                e.vertices()
                    .iter()
                    .all(|&v| matches!(group.site(domain.vertex(v).position()), Site::Interior))
            })
            .expect("an edge inside the domain");
        let creased = apply(
            &domain,
            CageOp::Crease(CreaseParameters {
                edges: vec![edge],
                vertices: Vec::new(),
            }),
        )
        .cage;
        assert_eq!(creased.edge(edge).sharpness(), Sharpness::Crease, "{name}");
        let expansion = creased.expansion().expect("expandable");
        let images = expansion.orbit(Element::Edge(edge));
        assert!(images.len() > 1, "{name}");
        for image in &images {
            let Element::Edge(id) = *image else { panic!("an edge") };
            assert_eq!(expansion.cage().edge(id).sharpness(), Sharpness::Crease, "{name}");
        }
        let tagged = expansion
            .cage()
            .edges()
            .filter(|(_, e)| e.sharpness() == Sharpness::Crease)
            .count();
        assert_eq!(tagged, images.len(), "{name}");
    }
}

#[test]
fn an_insert_loop_on_a_symmetric_cage_is_made_in_every_ring_of_its_orbit() {
    for (name, domain) in fixtures() {
        // An edge inside the domain, parallel to the z axis for the tubes and to the y axis for the boxes.
        let expansion = domain.expansion().expect("expandable");
        let group = domain.symmetries()[0].kind().group();
        let wanted = if name.contains("sectors") { Vec3::Z } else { Vec3::Y };
        let (edge, _) = domain
            .edges()
            .find(|(_, e)| {
                let [a, b] = e.vertices().map(|v| domain.vertex(v).position());
                let direction = (b - a).normalized().expect("an edge has a direction");
                let inside = e
                    .vertices()
                    .iter()
                    .all(|&v| matches!(group.site(domain.vertex(v).position()), Site::Interior));
                direction.cross(wanted).length() < 1e-9 && inside
            })
            .expect("an edge of that direction inside the domain");
        let op = |edge: CageEdgeId| {
            CageOp::InsertLoop(InsertLoopParameters {
                edge,
                count: 1,
                spacing: LoopSpacing::Equal,
            })
        };
        let result = apply(&domain, op(edge)).cage;
        // The plain cage gets one loop in each ring of the orbit of the edge; rings that have their loop are skipped.
        let mut plain = expansion.cage().clone();
        let mut done: BTreeSet<CageEdgeId> = BTreeSet::new();
        for image in expansion.orbit(Element::Edge(edge)) {
            let Element::Edge(id) = image else { panic!("an edge") };
            if done.contains(&id) {
                continue;
            }
            let ring: Vec<CageEdgeId> = {
                let topology = plain.topology();
                let index = topology.edge_index(id).expect("an edge");
                let from = topology.edge_ends(index)[0];
                topology
                    .edge_ring(index, from)
                    .edges
                    .iter()
                    .map(|&e| topology.edge_id(e))
                    .collect()
            };
            plain = apply(&plain, op(id)).cage;
            done.extend(ring);
        }
        assert_eq!(signature(&expanded(&result)), signature(&plain), "{name}");
    }
}
