//! Tests of the tool Bridge.

use pm_arena::Id;
use pm_geometry::Frame;
use pm_numerics::Vec3;

use crate::topology_test_support::{apply, counts, euler, fingerprint, position};
use crate::{
    Anchor, BridgeParameters, BridgeSide, Cage, CageError, CageOp, CageVertexId, Element, FaceIndex, NoGeometry,
    Parameter, Placement, PlaneParameters,
};

fn plane(frame: Frame, size: [f64; 2], faces: [u32; 2]) -> CageOp {
    CageOp::Plane(PlaneParameters {
        placement: Placement {
            frame,
            anchor: Anchor::Corner,
        },
        length: size[0],
        width: size[1],
        faces,
    })
}

/// A plane of 2 × 2 faces at z = 0 facing up, and one at z = 1 facing down above it: the two ends of a box.
fn two_plates(faces: [u32; 2]) -> Cage {
    let below = plane(Frame::WORLD, [2.0, 2.0], faces);
    let above_frame = Frame::new(Vec3::new(0.0, 2.0, 1.0), -Vec3::Z, Vec3::X).expect("a frame");
    let above = plane(above_frame, [2.0, 2.0], faces);
    Cage::new()
        .apply(&below, &NoGeometry)
        .expect("a plane")
        .cage
        .apply(&above, &NoGeometry)
        .expect("a plane")
        .cage
}

/// The boundary loops of a cage as lists of vertex handles, in the order of the loops.
fn loops(cage: &Cage) -> Vec<Vec<CageVertexId>> {
    let topology = cage.topology();
    topology
        .boundary_chains()
        .iter()
        .map(|chain| chain.vertices.iter().map(|&v| topology.vertex_id(v)).collect())
        .collect()
}

fn bridge(first: BridgeSide, second: BridgeSide, segments: u32, twist: i32) -> CageOp {
    CageOp::Bridge(BridgeParameters {
        first,
        second,
        segments,
        twist,
    })
}

fn near(a: Vec3, b: Vec3) -> bool {
    (a - b).length() < 1e-12
}

#[test]
fn two_loops_one_above_the_other_are_joined_by_a_wall_of_quads() {
    let plates = two_plates([2, 2]);
    let chains = loops(&plates);
    assert_eq!(chains.len(), 2);
    let out = apply(
        &plates,
        &bridge(
            BridgeSide::Chain(chains[0].clone()),
            BridgeSide::Chain(chains[1].clone()),
            1,
            0,
        ),
    )
    .expect("a bridge");
    let cage = &out.cage;
    assert_eq!(counts(cage), (18, 32, 16));
    assert_eq!(euler(cage), 2);
    assert!(
        cage.topology().is_component_closed(0),
        "the plates and the wall make a closed box"
    );
    // Both plates face into the box, so the box is inside out: its volume is negative.
    assert!((cage.signed_volume() + 4.0).abs() < 1e-12);
    assert_eq!(out.created.faces.len(), 8);
    assert_eq!(out.selection.faces, out.created.faces);
    // The nearest pairs lie one above the other, so the wall is vertical.
    for &quad in &out.created.faces {
        let positions: Vec<Vec3> = cage
            .face(quad)
            .corners()
            .iter()
            .map(|&v| cage.vertex(v).position())
            .collect();
        assert_eq!(positions.iter().filter(|p| p.z == 0.0).count(), 2);
        let (low, high): (Vec<Vec3>, Vec<Vec3>) = positions.iter().partition(|p| p.z == 0.0);
        for p in &low {
            assert!(high.iter().any(|q| q.x == p.x && q.y == p.y));
        }
    }
}

#[test]
fn segments_make_rows_of_quads_at_equal_fractions() {
    let plates = two_plates([2, 2]);
    let chains = loops(&plates);
    let out = apply(
        &plates,
        &bridge(
            BridgeSide::Chain(chains[0].clone()),
            BridgeSide::Chain(chains[1].clone()),
            3,
            0,
        ),
    )
    .expect("a bridge");
    assert_eq!(counts(&out.cage), (18 + 16, 32 + 16 + 16, 8 + 24));
    assert_eq!(euler(&out.cage), 2);
    assert!(out.cage.topology().is_component_closed(0));
    let mut heights: Vec<f64> = out
        .created
        .vertices
        .iter()
        .map(|&v| out.cage.vertex(v).position().z)
        .collect();
    heights.sort_by(|a, b| a.total_cmp(b));
    assert_eq!(heights.len(), 16);
    for (found, want) in heights
        .iter()
        .zip((0..16).map(|k| if k < 8 { 1.0 / 3.0 } else { 2.0 / 3.0 }))
    {
        assert!((found - want).abs() < 1e-12);
    }
    assert!((out.cage.signed_volume() + 4.0).abs() < 1e-12);
}

#[test]
fn a_twist_pairs_the_vertices_further_along_and_wraps_around_the_loop() {
    let plates = two_plates([2, 2]);
    let chains = loops(&plates);
    let op = |twist| {
        bridge(
            BridgeSide::Chain(chains[0].clone()),
            BridgeSide::Chain(chains[1].clone()),
            1,
            twist,
        )
    };
    let straight = apply(&plates, &op(0)).expect("a bridge");
    let twisted = apply(&plates, &op(1)).expect("a bridge");
    assert_ne!(fingerprint(&straight.cage), fingerprint(&twisted.cage));
    assert_eq!(twisted.cage.check(), Ok(()));
    assert!(twisted.cage.topology().is_component_closed(0));
    // The loops have eight vertices: a twist of eight or minus eight is none.
    for wrapped in [8, -8, 16] {
        assert_eq!(
            fingerprint(&apply(&plates, &op(wrapped)).expect("a bridge").cage),
            fingerprint(&straight.cage)
        );
    }
    // One place back is the same as seven forward.
    assert_eq!(
        fingerprint(&apply(&plates, &op(-1)).expect("a bridge").cage),
        fingerprint(&apply(&plates, &op(7)).expect("a bridge").cage)
    );
    // With a twist of one every wall quad is slanted: its two lower vertices are not under its upper ones.
    for &quad in &twisted.created.faces {
        let positions: Vec<Vec3> = twisted
            .cage
            .face(quad)
            .corners()
            .iter()
            .map(|&v| twisted.cage.vertex(v).position())
            .collect();
        let (low, high): (Vec<Vec3>, Vec<Vec3>) = positions.iter().partition(|p| p.z == 0.0);
        assert!(low.iter().any(|p| !high.iter().any(|q| q.x == p.x && q.y == p.y)));
    }
}

#[test]
fn two_sets_of_faces_are_removed_and_their_boundaries_bridged() {
    let plates = two_plates([2, 2]);
    let below: Vec<_> = (1..=4).map(|n| plates.face_by_number(n).expect("a face")).collect();
    let above: Vec<_> = (5..=8).map(|n| plates.face_by_number(n).expect("a face")).collect();
    let out = apply(
        &plates,
        &bridge(BridgeSide::Faces(below), BridgeSide::Faces(above), 1, 0),
    )
    .expect("a bridge");
    let cage = &out.cage;
    // The plates and their middle vertices are gone; eight quads join the two rims into a band.
    assert_eq!(counts(cage), (16, 24, 8));
    assert_eq!(euler(cage), 0, "a band");
    assert_eq!(cage.topology().boundary_chains().len(), 2);
    // Every face of the band points out of the tube or every one into it.
    let sides: Vec<f64> = (0..cage.face_count())
        .map(|k| {
            let face = FaceIndex::from_at(k);
            let normal = cage.face_normal(face).expect("a normal");
            let middle = cage
                .topology()
                .face_vertices(face)
                .fold(Vec3::ZERO, |sum, v| sum + cage.position_at(v))
                * 0.25;
            assert!(normal.z.abs() < 1e-12);
            normal.dot(Vec3::new(middle.x - 1.0, middle.y - 1.0, 0.0))
        })
        .collect();
    assert!(
        sides.iter().all(|&d| d > 0.0) || sides.iter().all(|&d| d < 0.0),
        "{sides:?}"
    );
}

#[test]
fn two_open_chains_are_paired_end_to_end_and_keep_the_orientation_of_the_sheets() {
    // Two strips of two faces one beside the other, both facing up.
    let near_strip = plane(Frame::WORLD, [2.0, 1.0], [2, 1]);
    let far_strip = plane(
        Frame::new(Vec3::new(0.0, 2.0, 0.0), Vec3::Z, Vec3::X).expect("a frame"),
        [2.0, 1.0],
        [2, 1],
    );
    let strips = Cage::new()
        .apply(&near_strip, &NoGeometry)
        .expect("a plane")
        .cage
        .apply(&far_strip, &NoGeometry)
        .expect("a plane")
        .cage;
    let id = |number: u32| strips.vertex_by_number(number).expect("a vertex");
    // The top of the first strip (3, 4, 5 → numbers of the vertices at y = 1) and the bottom of the second.
    let top: Vec<_> = [4, 5, 6].map(id).to_vec();
    let bottom: Vec<_> = [7, 8, 9].map(id).to_vec();
    let out = apply(
        &strips,
        &bridge(BridgeSide::Chain(top.clone()), BridgeSide::Chain(bottom.clone()), 1, 0),
    )
    .expect("a bridge");
    assert_eq!(counts(&out.cage), (12, 7 + 7 + 3, 6));
    assert_eq!(euler(&out.cage), 1);
    for &quad in &out.created.faces {
        let normal = out
            .cage
            .face_normal(out.cage.topology().face_index(quad).expect("a face"))
            .expect("a normal");
        assert!(near(normal, Vec3::Z), "the strip continues the sheets: {normal:?}");
    }
    // The ends are paired: each vertex of the top with the one straight above it, whichever way the lists run.
    for &quad in &out.created.faces {
        let positions: Vec<Vec3> = out
            .cage
            .face(quad)
            .corners()
            .iter()
            .map(|&v| out.cage.vertex(v).position())
            .collect();
        let area = out
            .cage
            .face_area_vector(out.cage.topology().face_index(quad).expect("a face"))
            .z;
        assert!((area - 1.0).abs() < 1e-12, "{positions:?}");
    }
    let reversed = apply(
        &strips,
        &bridge(
            BridgeSide::Chain(bottom.iter().rev().copied().collect()),
            BridgeSide::Chain(top.iter().rev().copied().collect()),
            1,
            0,
        ),
    );
    // The same chains in the other roles and directions make the same strip, with its quads in another order.
    let reversed = reversed.expect("a bridge");
    assert_eq!(counts(&reversed.cage), counts(&out.cage));
    assert!((reversed.cage.signed_volume() - out.cage.signed_volume()).abs() < 1e-9);
    let flipped = apply(
        &strips,
        &bridge(
            BridgeSide::Chain(top.iter().rev().copied().collect()),
            BridgeSide::Chain(bottom.clone()),
            1,
            0,
        ),
    )
    .expect("a bridge");
    assert_eq!(
        fingerprint(&flipped.cage),
        fingerprint(&out.cage),
        "the direction of a list does not matter"
    );

    let two_rows = apply(
        &strips,
        &bridge(BridgeSide::Chain(top), BridgeSide::Chain(bottom), 2, 0),
    )
    .expect("a bridge");
    assert_eq!(counts(&two_rows.cage).0, 12 + 3);
    assert_eq!(counts(&two_rows.cage).2, 4 + 4);
    assert!(near(position(&two_rows.cage, 13), Vec3::new(2.0, 1.5, 0.0)));
}

#[test]
fn sides_of_different_kinds_or_counts_are_refused() {
    let plates = two_plates([2, 2]);
    let chains = loops(&plates);
    let (a, b) = (chains[0].clone(), chains[1].clone());
    let anchors = [Element::Vertex(a[0]), Element::Vertex(b[0])];
    // A loop and an open chain of the same number of vertices.
    let open: Vec<_> = b.iter().copied().take(7).collect();
    let longer: Vec<_> = a.iter().copied().take(7).collect();
    assert_eq!(
        apply(
            &plates,
            &bridge(BridgeSide::Chain(longer.clone()), BridgeSide::Chain(b.clone()), 1, 0)
        )
        .err(),
        Some(CageError::BridgeKinds(anchors))
    );
    // Open chains of different lengths.
    assert_eq!(
        apply(
            &plates,
            &bridge(BridgeSide::Chain(longer), BridgeSide::Chain(open[..5].to_vec()), 1, 0)
        )
        .err(),
        Some(CageError::BridgeCounts { first: 7, second: 5 })
    );
    // A twist of an open chain.
    assert_eq!(
        apply(
            &plates,
            &bridge(
                BridgeSide::Chain(a[..4].to_vec()),
                BridgeSide::Chain(b[..4].to_vec()),
                1,
                1
            )
        )
        .err(),
        Some(CageError::CountOutOfRange(Parameter::Twist))
    );
    // Loops of different lengths: a loop of eight and one of four.
    let small = Cage::new()
        .apply(&plane(Frame::WORLD, [2.0, 2.0], [2, 2]), &NoGeometry)
        .expect("a plane")
        .cage
        .apply(
            &plane(
                Frame::new(Vec3::new(0.0, 2.0, 1.0), -Vec3::Z, Vec3::X).expect("a frame"),
                [2.0, 2.0],
                [1, 1],
            ),
            &NoGeometry,
        )
        .expect("a plane")
        .cage;
    let chains = loops(&small);
    assert_eq!(
        apply(
            &small,
            &bridge(
                BridgeSide::Chain(chains[0].clone()),
                BridgeSide::Chain(chains[1].clone()),
                1,
                0
            )
        )
        .err(),
        Some(CageError::BridgeCounts { first: 8, second: 4 })
    );
}

#[test]
fn a_chain_must_run_along_the_boundary_and_a_set_of_faces_must_have_one_loop() {
    let plates = two_plates([2, 2]);
    let chains = loops(&plates);
    let (a, b) = (chains[0].clone(), chains[1].clone());
    let anchors = [Element::Vertex(a[0]), Element::Vertex(b[0])];
    let kinds = Some(CageError::BridgeKinds(anchors));
    // Two vertices of the loop that no boundary edge joins.
    assert_eq!(
        apply(
            &plates,
            &bridge(
                BridgeSide::Chain(vec![a[0], a[2]]),
                BridgeSide::Chain(vec![b[0], b[1]]),
                1,
                0
            )
        )
        .err(),
        kinds
    );
    // A vertex twice, and a single vertex.
    assert_eq!(
        apply(
            &plates,
            &bridge(
                BridgeSide::Chain(vec![a[0], a[1], a[0]]),
                BridgeSide::Chain(b[..3].to_vec()),
                1,
                0
            )
        )
        .err(),
        kinds
    );
    assert_eq!(
        apply(
            &plates,
            &bridge(BridgeSide::Chain(vec![a[0]]), BridgeSide::Chain(vec![b[0]]), 1, 0)
        )
        .err(),
        kinds
    );
    // A chain through the inside of the plate: the middle vertex has no boundary edge.
    let middle = plates.vertex_by_number(5).expect("a vertex");
    assert_eq!(
        apply(
            &plates,
            &bridge(
                BridgeSide::Chain(vec![a[0], middle]),
                BridgeSide::Chain(vec![b[0], b[1]]),
                1,
                0
            )
        )
        .err(),
        kinds
    );
    // The two sides share a vertex.
    assert_eq!(
        apply(
            &plates,
            &bridge(
                BridgeSide::Chain(a[..3].to_vec()),
                BridgeSide::Chain(a[2..5].to_vec()),
                1,
                0
            )
        )
        .err(),
        Some(CageError::BridgeKinds([Element::Vertex(a[0]), Element::Vertex(a[2])]))
    );
    // The faces of a ring of faces have two loops.
    let sheet = Cage::new()
        .apply(&plane(Frame::WORLD, [3.0, 3.0], [3, 3]), &NoGeometry)
        .expect("a plane")
        .cage;
    let ring: Vec<_> = (1..=9)
        .filter(|&n| n != 5)
        .map(|n| sheet.face_by_number(n).expect("a face"))
        .collect();
    let rest = vec![sheet.face_by_number(5).expect("a face")];
    let error = apply(
        &sheet,
        &bridge(BridgeSide::Faces(ring.clone()), BridgeSide::Faces(rest.clone()), 1, 0),
    )
    .err();
    assert_eq!(
        error,
        Some(CageError::BridgeKinds([Element::Face(ring[0]), Element::Face(rest[0])]))
    );
}

#[test]
fn the_parameters_are_checked() {
    let plates = two_plates([2, 2]);
    let chains = loops(&plates);
    let sides = || {
        (
            BridgeSide::Chain(chains[0].clone()),
            BridgeSide::Chain(chains[1].clone()),
        )
    };
    for segments in [0, crate::FACES_PER_DIRECTION_MAX + 1] {
        let (a, b) = sides();
        assert_eq!(
            apply(&plates, &bridge(a, b, segments, 0)).err(),
            Some(CageError::CountOutOfRange(Parameter::Segments))
        );
    }
    let (a, _) = sides();
    assert_eq!(
        apply(&plates, &bridge(a.clone(), BridgeSide::Chain(vec![]), 1, 0)).err(),
        Some(CageError::EmptySelection)
    );
    assert_eq!(
        apply(&plates, &bridge(BridgeSide::Faces(vec![]), a, 1, 0)).err(),
        Some(CageError::EmptySelection)
    );
    let stranger = CageVertexId::from_index(900);
    let (a, _) = sides();
    assert_eq!(
        apply(&plates, &bridge(a, BridgeSide::Chain(vec![stranger, stranger]), 1, 0)).err(),
        Some(CageError::UnknownElement(Element::Vertex(stranger)))
    );
}

#[test]
fn the_same_bridge_gives_the_same_cage_and_the_input_stays() {
    let plates = two_plates([2, 2]);
    let before = fingerprint(&plates);
    let chains = loops(&plates);
    let op = bridge(
        BridgeSide::Chain(chains[0].clone()),
        BridgeSide::Chain(chains[1].clone()),
        2,
        3,
    );
    let (a, b) = (
        apply(&plates, &op).expect("a bridge"),
        apply(&plates, &op).expect("a bridge"),
    );
    assert_eq!(fingerprint(&a.cage), fingerprint(&b.cage));
    assert_eq!(fingerprint(&plates), before);
}
