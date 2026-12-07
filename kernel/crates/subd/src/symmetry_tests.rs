//! Tests of the symmetry of components: establishing it, the expansion, the operations on symmetric cages, and the cases
//! of the fold.

use std::f64::consts::TAU;

use pm_geometry::{Frame, Plane};
use pm_numerics::Vec3;

use crate::ops_test_support::{apply, counts, fails, snapshot};
use crate::test_support::box_parameters;
use crate::{Anchor, Placement};
use crate::{
    Cage, CageBuilder, CageError, CageFaceId, CageOp, CageVertexId, ClearSymmetryParameters, Element, Elements,
    MirrorSymmetryParameters, Motion, NoGeometry, RadialSymmetryParameters, TransformParameters, TransformSpace,
};

/// The plane through `origin` with the normal `normal`.
pub(crate) fn plane(origin: Vec3, normal: Vec3) -> Plane {
    crate::ops_test_support::plane_through(origin, normal)
}

/// A box of the given size, centred on the origin in x and y and standing on z = 0.
pub(crate) fn centred_box(size: [f64; 3], faces: [u32; 3]) -> Cage {
    let mut parameters = box_parameters(size, faces);
    parameters.placement = Placement {
        frame: Frame::WORLD,
        anchor: Anchor::Centre,
    };
    apply(&Cage::new(), CageOp::Box(parameters)).cage
}

/// The face of the cage with the smallest number.
pub(crate) fn first_face(cage: &Cage) -> CageFaceId {
    cage.faces().map(|(id, _)| id).next().expect("a face")
}

/// The planes x = 0, y = 0 and z = 1, the normals pointing to the positive side.
pub(crate) fn planes(count: usize) -> Vec<Plane> {
    [
        plane(Vec3::ZERO, Vec3::X),
        plane(Vec3::ZERO, Vec3::Y),
        plane(Vec3::new(0.0, 0.0, 1.0), Vec3::Z),
    ][..count]
        .to_vec()
}

/// The cage made symmetric at the first `count` of the planes.
pub(crate) fn mirrored(cage: &Cage, count: usize) -> Cage {
    let op = CageOp::MirrorSymmetry(MirrorSymmetryParameters {
        faces: vec![first_face(cage)],
        planes: planes(count),
    });
    apply(cage, op).cage
}

/// A tube of `n` vertices around the z axis and `rings` + 1 rings from z = 0 to z = `rings`, radius 2, open at both
/// ends, faces outward.
pub(crate) fn tube(n: usize, rings: usize) -> Cage {
    let mut builder = CageBuilder::new(&Cage::new());
    let mut ids = Vec::new();
    for j in 0..=rings {
        for k in 0..n {
            let angle = TAU * k as f64 / n as f64;
            ids.push(builder.add_vertex(Vec3::new(
                2.0 * pm_numerics::cos(angle),
                2.0 * pm_numerics::sin(angle),
                j as f64,
            )));
        }
    }
    for j in 0..rings {
        for k in 0..n {
            let at = |ring: usize, column: usize| ids[ring * n + column % n];
            builder.add_face(&[at(j, k), at(j, k + 1), at(j + 1, k + 1), at(j + 1, k)]);
        }
    }
    let cage = builder.finish().cage;
    assert_eq!(cage.check(), Ok(()));
    cage
}

/// The tube made symmetric about the z axis with `count` sectors.
pub(crate) fn turned(cage: &Cage, count: u32) -> Cage {
    let op = CageOp::RadialSymmetry(RadialSymmetryParameters {
        faces: vec![first_face(cage)],
        axis: Frame::WORLD,
        count,
    });
    apply(cage, op).cage
}

/// The counts and the sorted positions (to a nanometre) of a cage: what two cages that are the same shape share.
pub(crate) fn signature(cage: &Cage) -> ((usize, usize, usize), Vec<[i64; 3]>) {
    let round = |x: f64| (x * 1e9).round() as i64;
    let mut positions: Vec<[i64; 3]> = cage
        .vertices()
        .map(|(_, v)| [round(v.position().x), round(v.position().y), round(v.position().z)])
        .collect();
    positions.sort_unstable();
    (counts(cage), positions)
}

/// The cage with the symmetries expanded.
pub(crate) fn expanded(cage: &Cage) -> Cage {
    cage.expansion().expect("the cage is expandable").into_cage()
}

pub(crate) fn transform_of(cage: &Cage, vertices: &[CageVertexId], motion: Motion) -> CageOp {
    let _ = cage;
    CageOp::Transform(TransformParameters {
        elements: Elements {
            vertices: vertices.to_vec(),
            ..Elements::default()
        },
        motion,
        soft: None,
        space: TransformSpace::World,
    })
}

/// A vertex of the domain strictly inside it with the given coordinate ranges: the first in the order of the vertices.
pub(crate) fn vertex_where(cage: &Cage, test: impl Fn(Vec3) -> bool) -> CageVertexId {
    cage.vertices()
        .find(|(_, v)| test(v.position()))
        .map(|(id, _)| id)
        .expect("a vertex of that kind")
}

#[test]
fn a_mirror_symmetry_keeps_one_side_and_expands_to_the_whole() {
    let whole = centred_box([4.0, 2.0, 2.0], [4, 2, 2]);
    let half = mirrored(&whole, 1);
    assert_eq!(half.symmetries().len(), 1);
    assert!(half.face_count() < whole.face_count());
    assert!(half.vertices().all(|(_, v)| v.position().x >= 0.0));
    let again = expanded(&half);
    assert_eq!(again.check(), Ok(()));
    assert_eq!(signature(&again), signature(&whole));
    assert!(again.symmetries().is_empty());
}

#[test]
fn a_face_that_straddles_the_plane_is_cut_when_the_symmetry_is_established() {
    let whole = centred_box([4.0, 2.0, 2.0], [3, 2, 2]);
    let half = mirrored(&whole, 1);
    let again = expanded(&half);
    // Eight edges along x cross the plane in the middle column (the rim of the section) and eight faces are cut: each
    // crossing edge becomes two, and each cut adds an edge.
    assert_eq!(
        counts(&again),
        (
            whole.vertex_count() + 8,
            whole.edge_count() + 8 + 8,
            whole.face_count() + 8
        )
    );
    assert!(half.vertices().all(|(_, v)| v.position().x >= 0.0));
}

#[test]
fn the_symmetries_of_one_two_and_three_planes_expand_to_the_whole_cage() {
    let whole = centred_box([4.0, 4.0, 2.0], [4, 4, 2]);
    for planes in 1..=3 {
        let domain = mirrored(&whole, planes);
        let again = expanded(&domain);
        assert_eq!(again.check(), Ok(()), "{planes} planes");
        assert_eq!(signature(&again), signature(&whole), "{planes} planes");
        assert!(domain.face_count() * (1 << planes) >= whole.face_count());
    }
}

#[test]
fn a_radial_symmetry_keeps_a_sector_and_a_vertex_on_the_axis_is_one_vertex() {
    // A 2 × 2 sheet centred on the origin: its middle vertex is on the axis and belongs to the four sectors.
    let sheet = {
        let mut builder = CageBuilder::new(&Cage::new());
        let mut ids = Vec::new();
        for j in 0..3 {
            for i in 0..3 {
                ids.push(builder.add_vertex(Vec3::new(f64::from(i) - 1.0, f64::from(j) - 1.0, 0.0)));
            }
        }
        for j in 0..2 {
            for i in 0..2 {
                let at = |a: usize, b: usize| ids[b * 3 + a];
                builder.add_face(&[at(i, j), at(i + 1, j), at(i + 1, j + 1), at(i, j + 1)]);
            }
        }
        builder.finish().cage
    };
    let domain = turned(&sheet, 4);
    assert_eq!(domain.face_count(), 1);
    assert_eq!(domain.vertex_count(), 4);
    let again = expanded(&domain);
    assert_eq!(again.check(), Ok(()));
    assert_eq!(signature(&again), signature(&sheet));
    assert_eq!(again.vertices().filter(|(_, v)| v.position() == Vec3::ZERO).count(), 1);
}

#[test]
fn a_tube_is_a_radial_symmetry_of_three_and_of_six_sectors() {
    let whole = tube(12, 3);
    for count in [3, 6] {
        let domain = turned(&whole, count);
        assert_eq!(domain.face_count(), 36 / count as usize, "{count} sectors");
        let again = expanded(&domain);
        assert_eq!(again.check(), Ok(()));
        assert_eq!(signature(&again), signature(&whole));
    }
}

#[test]
fn fold_after_expand_is_the_identity() {
    use crate::symmetry::fold::fold;
    let whole = centred_box([4.0, 4.0, 2.0], [4, 4, 2]);
    let tubes = tube(12, 2);
    for domain in [
        mirrored(&whole, 1),
        mirrored(&whole, 3),
        turned(&tubes, 3),
        turned(&tubes, 6),
    ] {
        let expansion = domain.expansion().expect("expandable");
        let mut x = expansion.cage().clone();
        x.symmetries = Vec::new();
        let folded = fold(
            x,
            expansion.face_labels(),
            domain.symmetries(),
            &domain.numbers.counters,
            crate::symmetry::expand::Pairing::Fold,
        )
        .expect("the fold of an expansion");
        assert_eq!(snapshot(&folded), snapshot(&domain));
        assert_eq!(folded.symmetries(), domain.symmetries());
    }
}

#[test]
fn clear_symmetry_turns_the_images_into_cage_of_their_own() {
    let whole = centred_box([4.0, 2.0, 2.0], [4, 2, 2]);
    let half = mirrored(&whole, 1);
    let cleared = apply(
        &half,
        CageOp::ClearSymmetry(ClearSymmetryParameters {
            faces: vec![first_face(&half)],
        }),
    );
    assert!(cleared.cage.symmetries().is_empty());
    assert_eq!(signature(&cleared.cage), signature(&whole));
    assert_eq!(cleared.created.faces.len(), whole.face_count() - half.face_count());
    // The numbers of the domain stay.
    for vertex in snapshot(&half).vertices {
        assert!(snapshot(&cleared.cage).vertices.contains(&vertex));
    }
    // A component without symmetry has nothing to clear.
    let face = first_face(&whole);
    assert_eq!(
        fails(
            &whole,
            CageOp::ClearSymmetry(ClearSymmetryParameters { faces: vec![face] })
        ),
        CageError::NoSymmetry(face)
    );
}

#[test]
fn a_vertex_moved_in_the_domain_moves_its_images_exactly_mirrored() {
    let whole = centred_box([4.0, 4.0, 2.0], [4, 4, 2]);
    for planes in 1..=3 {
        let domain = mirrored(&whole, planes);
        let vertex = vertex_where(&domain, |p| {
            p.x > 0.5 && p.y > 0.5 && p.z > 1.0 || (planes < 3 && p.x > 0.5 && p.y > 0.5)
        });
        let before = domain.vertex(vertex).position();
        let motion = Motion::Translation {
            offset: Vec3::new(0.25, 0.125, 0.0625),
        };
        let moved = apply(&domain, transform_of(&domain, &[vertex], motion)).cage;
        let after = moved.vertex(vertex).position();
        assert_eq!(after, before + Vec3::new(0.25, 0.125, 0.0625));
        let expansion = moved.expansion().expect("expandable");
        let image = |image: u32| match expansion.image(Element::Vertex(vertex), image) {
            Some(Element::Vertex(v)) => expansion.cage().vertex(v).position(),
            other => panic!("no image {image}: {other:?}"),
        };
        // The image under the reflection at x = 0 is the exact mirror image.
        assert_eq!(image(1), Vec3::new(-after.x, after.y, after.z));
        if planes >= 2 {
            assert_eq!(image(2), Vec3::new(after.x, -after.y, after.z));
            assert_eq!(image(3), Vec3::new(-after.x, -after.y, after.z));
        }
        if planes == 3 {
            assert_eq!(image(4), Vec3::new(after.x, after.y, 2.0 - after.z));
        }
    }
}

#[test]
fn an_operation_given_on_an_image_equals_the_mirrored_operation_on_the_source() {
    let whole = centred_box([4.0, 4.0, 2.0], [4, 4, 2]);
    let domain = mirrored(&whole, 1);
    let vertex = vertex_where(&domain, |p| p.x > 0.5 && p.y > 0.5 && p.z > 1.0);
    let t = Vec3::new(0.25, 0.5, 0.125);
    let mirror_t = Vec3::new(-t.x, t.y, t.z);
    // The user drags the image of the vertex by t: the source moves by the mirror image of t.
    let on_image = domain
        .apply_images(
            &transform_of(&domain, &[vertex], Motion::Translation { offset: t }),
            &[1],
            &NoGeometry,
        )
        .expect("a move");
    let on_source = apply(
        &domain,
        transform_of(&domain, &[vertex], Motion::Translation { offset: mirror_t }),
    );
    assert_eq!(snapshot(&on_image.cage), snapshot(&on_source.cage));
    // The same for a rotation, whose sense a reflection reverses.
    let turn = |pivot: Vec3, angle: f64| Motion::Rotation {
        pivot,
        axis: Vec3::Z,
        angle,
    };
    let on_image = domain
        .apply_images(
            &transform_of(&domain, &[vertex], turn(Vec3::new(1.0, 1.0, 1.0), 0.1)),
            &[1],
            &NoGeometry,
        )
        .expect("a turn");
    let on_source = apply(
        &domain,
        transform_of(&domain, &[vertex], turn(Vec3::new(-1.0, 1.0, 1.0), -0.1)),
    );
    assert_eq!(snapshot(&on_image.cage), snapshot(&on_source.cage));
}

#[test]
fn a_vertex_dragged_across_the_plane_cuts_the_faces_it_drags_across() {
    let whole = centred_box([4.0, 4.0, 2.0], [4, 4, 2]);
    let domain = mirrored(&whole, 1);
    let vertex = vertex_where(&domain, |p| {
        p.x > 0.9 && p.x < 1.1 && p.y > 0.9 && p.y < 1.1 && p.z > 1.9
    });
    let moved = apply(
        &domain,
        transform_of(
            &domain,
            &[vertex],
            Motion::Translation {
                offset: Vec3::new(-1.5, 0.0, 0.0),
            },
        ),
    )
    .cage;
    assert!(moved.vertices().all(|(_, v)| v.position().x >= 0.0));
    // The faces around the vertex are cut at the plane: there are vertices on it that the domain did not have.
    let on_plane = |cage: &Cage| cage.vertices().filter(|(_, v)| v.position().x == 0.0).count();
    assert!(on_plane(&moved) > on_plane(&domain));
    assert_eq!(expanded(&moved).check(), Ok(()));
}

#[test]
fn the_seam_returns_where_the_edges_on_the_plane_are_dissolved() {
    let whole = centred_box([4.0, 2.0, 2.0], [4, 2, 2]);
    let domain = mirrored(&whole, 1);
    // An edge of the top on the plane: one face of the domain on one side, its image on the other.
    let edge = domain
        .edges()
        .find(|(_, e)| {
            e.vertices().iter().all(|&v| {
                let p = domain.vertex(v).position();
                p.x == 0.0 && p.z == 2.0
            })
        })
        .map(|(id, _)| id)
        .expect("an edge of the top on the plane");
    let dissolved = apply(
        &domain,
        CageOp::Dissolve(crate::DissolveParameters {
            edges: vec![edge],
            vertices: Vec::new(),
        }),
    )
    .cage;
    // The fold cuts the face that now straddles the plane: the seam is back, and the cage is what it was.
    assert_eq!(counts(&dissolved), counts(&domain));
    assert_eq!(signature(&expanded(&dissolved)), signature(&whole));
}
