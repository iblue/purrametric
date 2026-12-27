//! Tests of the recognition of blends on a body without their record: a body blended by the kernel, its record
//! erased, must be recognized with the record the blend wrote (the general case), and faces that are no blend of an
//! edge must record nothing. And of what the record is to a local operation, a reading: it is taken out and built
//! again like a blend built for its edge, and where that fails or the face is chosen, the operation gives what it
//! gives on the body without records.

use std::collections::BTreeMap;
use std::sync::Arc;

use pm_analysis::prelude::*;
use pm_face_algorithms::prelude::*;
use pm_geometry::{BlendSection, Frame, Law, Surface};
use pm_naming::{Name, Token};
use pm_numerics::Vec3;
use pm_oriented_geometry::prelude::*;
use pm_topology::{BlendKind, BlendSide, BodyId, FaceId, World};

use crate::blend::unblend;
use crate::blend_tests::{blend_sections, edge_between, fillet, tilted_hole};
use crate::boolean_tests::{column, column_on, cube, name_all, prism_at};
use crate::recognize::recognize_blends;
use crate::{BlendOptions, BoolOp, FaceImage, LocalOperationError, OperationsWorld, RebuildError, SkinCell};

/// How far a measured size may lie from the size the blend was built with: the radius and the offsets come from the
/// normals of the supports at the contact points, exact for planes and analytic supports up to rounding.
const SIZE_TOLERANCE: f64 = 1e-9;

/// The blend a face records, as what recognition is compared by: the cross section by the supports it is measured
/// from, the size per support face (a radius on both for a round, the offset from each for a chamfer), and whether
/// it is a round.
#[derive(Debug)]
struct Record {
    round: bool,
    sizes: BTreeMap<FaceId, f64>,
}

/// The records of the faces of `body` that record a cross section, by face.
fn records(world: &World, body: BodyId) -> BTreeMap<FaceId, Record> {
    world
        .body(body)
        .faces()
        .filter_map(|face| {
            let Some(BlendKind::Section(section, _)) = face.blend() else {
                return None;
            };
            let across = |side: BlendSide| {
                face.lanes()
                    .find(|l| l.blend_side() == Some(side))
                    .and_then(|l| l.partner())
                    .map(|p| p.face().id())
            };
            let (left, right) = (across(BlendSide::Left)?, across(BlendSide::Right)?);
            let (round, sizes) = match section.as_ref() {
                BlendSection::Chamfer(..) | BlendSection::EdgeChord(_) => {
                    let [l, r] = section.constant_offsets()?;
                    (false, [(left, l), (right, r)])
                }
                BlendSection::Ball { .. } => {
                    let r = section.constant_size()?;
                    (true, [(left, r), (right, r)])
                }
            };
            Some((
                face.id(),
                Record {
                    round,
                    sizes: sizes.into_iter().collect(),
                },
            ))
        })
        .collect()
}

/// Erases everything the blend recorded on `body`: the kind of every face, the sides of every lane, the smoothness of
/// every edge, as a body read from a file has none of them.
fn erase(world: &mut World, body: BodyId) {
    let faces: Vec<(FaceId, usize)> = world.body(body).faces().map(|f| (f.id(), f.lanes().count())).collect();
    for (face, lanes) in faces {
        world.face_mut(face).set_blend(None);
        world.face_mut(face).set_blend_sides(&vec![None; lanes]);
    }
    let edges: Vec<_> = world.body(body).edges().map(|e| e.id()).collect();
    for edge in edges {
        world.edge_mut(edge).set_smooth(false);
    }
}

/// Asserts that recognition on `body` with its record erased finds the record the blend wrote, on the faces it wrote it
/// on, and returns the faces.
fn assert_recognized_as_built(world: &mut World, body: BodyId) -> Vec<FaceId> {
    let built = records(world, body);
    assert!(!built.is_empty(), "the blend records its faces");
    erase(world, body);
    assert!(records(world, body).is_empty());
    recognize_blends(world, body);
    let found = records(world, body);
    assert_eq!(
        found.keys().collect::<Vec<_>>(),
        built.keys().collect::<Vec<_>>(),
        "the faces recorded"
    );
    for (face, record) in &built {
        let again = &found[face];
        assert_eq!(again.round, record.round, "the kind of {face:?}");
        assert_eq!(
            again.sizes.keys().collect::<Vec<_>>(),
            record.sizes.keys().collect::<Vec<_>>()
        );
        for (support, size) in &record.sizes {
            let measured = again.sizes[support];
            assert!(
                (measured - size).abs() < SIZE_TOLERANCE,
                "{face:?} at {support:?}: {measured} against {size}"
            );
        }
    }
    built.into_keys().collect()
}

/// The polygon of `n` corners on the circle of radius `r` about the origin, starting on the x axis.
fn polygon(n: usize, r: f64) -> Vec<(f64, f64)> {
    (0..n)
        .map(|i| {
            let angle = std::f64::consts::TAU * i as f64 / n as f64;
            (r * pm_numerics::cos(angle), r * pm_numerics::sin(angle))
        })
        .collect()
}

#[test]
fn a_round_of_a_convex_edge_is_recognized_with_its_radius_and_taken_out_again() {
    let mut world = World::new();
    let body = cube(&mut world);
    name_all(&mut world);
    let edge = edge_between(&world, body, Vec3::new(0.0, 0.0, 10.0), Vec3::new(10.0, 0.0, 10.0));
    fillet(&mut world, body, &[(vec![edge], 2.0)]).expect("the blend succeeds");
    let faces = assert_recognized_as_built(&mut world, body);
    // What the operations read from the record: the round comes out, and the cube is whole again.
    unblend(&mut world, &faces).expect("the recognized round is taken out");
    assert_eq!(world.body(body).faces().count(), 6);
    let volume = world.body(body).mass_properties(1e-9).expect("converges").volume;
    assert!((volume - 1000.0).abs() < 1e-6, "volume {volume}");
}

#[test]
fn a_round_of_a_concave_edge_is_recognized() {
    let mut world = World::new();
    let body = prism_at(
        &mut world,
        1,
        &[
            (0.0, 0.0),
            (10.0, 0.0),
            (10.0, 4.0),
            (4.0, 4.0),
            (4.0, 10.0),
            (0.0, 10.0),
        ],
        0.0,
        10.0,
    );
    name_all(&mut world);
    let edge = edge_between(&world, body, Vec3::new(4.0, 4.0, 0.0), Vec3::new(4.0, 4.0, 10.0));
    fillet(&mut world, body, &[(vec![edge], 1.5)]).expect("the blend succeeds");
    assert_recognized_as_built(&mut world, body);
}

#[test]
fn the_round_of_the_rim_of_a_cylinder_is_recognized_on_its_torus() {
    let mut world = World::new();
    let body = column(&mut world, 1, 0.0, 0.0, 10.0, 0.0, 10.0);
    name_all(&mut world);
    let rim = world
        .body(body)
        .edges()
        .find(|e| e.is_ring() && e.vertices().count() <= 1 && e.middle().z > 5.0)
        .map(|e| e.id())
        .expect("the top rim");
    fillet(&mut world, body, &[(vec![rim], 2.0)]).expect("the blend succeeds");
    assert_recognized_as_built(&mut world, body);
}

#[test]
fn a_chamfer_of_unequal_offsets_is_recognized_with_each_offset_at_its_support() {
    let mut world = World::new();
    let body = cube(&mut world);
    name_all(&mut world);
    let edge = edge_between(&world, body, Vec3::new(0.0, 0.0, 10.0), Vec3::new(10.0, 0.0, 10.0));
    let chamfer = Arc::new(BlendSection::Chamfer(Law::Constant(1.0), Law::Constant(2.5)));
    blend_sections(&mut world, body, &[(vec![edge], chamfer)], BlendOptions::default()).expect("the chamfer fits");
    assert_recognized_as_built(&mut world, body);
}

/// The cube with the three edges at its corner (0, 0, 10) rounded by 2: three rounds and the corner face between
/// them.
fn cube_with_a_rounded_corner(world: &mut World) -> BodyId {
    let body = cube(world);
    name_all(world);
    let corner = Vec3::new(0.0, 0.0, 10.0);
    let edges = vec![
        edge_between(world, body, corner, Vec3::new(10.0, 0.0, 10.0)),
        edge_between(world, body, corner, Vec3::new(0.0, 10.0, 10.0)),
        edge_between(world, body, corner, Vec3::new(0.0, 0.0, 0.0)),
    ];
    fillet(world, body, &[(edges, 2.0)]).expect("the blend succeeds");
    body
}

/// The face of `body` that is no blend and faces along `normal`.
fn facing(world: &World, body: BodyId, normal: Vec3) -> FaceId {
    world
        .body(body)
        .faces()
        .find(|f| f.blend().is_none() && f.normal(f.inner_point()).dist(normal) < 1e-9)
        .expect("a face that faces so")
        .id()
}

/// The local operation that offsets the faces `faces` of `body` by `distance`, every face keeping its name: the
/// volume of its result, or its failure.
fn offset_faces(world: &mut World, body: BodyId, faces: &[FaceId], distance: f64) -> Result<f64, LocalOperationError> {
    let body_name = world.body(body).name().clone();
    let step = Name::numbered(None, Token::Face, 1);
    let name = |cell: SkinCell<'_>| match cell {
        SkinCell::Body => body_name.clone(),
        SkinCell::Face(_, source) => source.clone(),
        SkinCell::Step(..) => step.clone(),
    };
    let result = world.local_operation(body, faces, |_| FaceImage::offset(distance), name)?;
    Ok(result
        .iter()
        .map(|&made| world.body(made).mass_properties(1e-9).expect("converges").volume)
        .sum())
}

#[test]
fn three_rounds_at_a_corner_are_recognized_and_their_corner_is_not() {
    let mut world = World::new();
    let body = cube_with_a_rounded_corner(&mut world);
    let corner_faces = world
        .body(body)
        .faces()
        .filter(|f| f.blend() == Some(&BlendKind::Corner))
        .count();
    assert_eq!(corner_faces, 1);
    assert_recognized_as_built(&mut world, body);
    assert!(world.body(body).faces().all(|f| f.blend() != Some(&BlendKind::Corner)));
}

#[test]
fn a_face_moved_beside_a_reading_takes_it_out_and_builds_it_again_as_beside_a_blend_built_for_its_edge() {
    // The cube with one edge of its top rounded by 2, the top moved up by 3: the round follows the top with its
    // radius, and the solid is 13 high less what the round takes.
    let mut built = World::new();
    let body = cube(&mut built);
    name_all(&mut built);
    let edge = edge_between(&built, body, Vec3::new(0.0, 0.0, 10.0), Vec3::new(10.0, 0.0, 10.0));
    fillet(&mut built, body, &[(vec![edge], 2.0)]).expect("the blend succeeds");
    let top = facing(&built, body, Vec3::Z);
    let expected = 1300.0 - (4.0 - std::f64::consts::PI) * 10.0;
    // The general case: the round as the blend built it.
    let volume = offset_faces(&mut built.clone(), body, &[top], 3.0).expect("the round is built again");
    assert!((volume - expected).abs() < 1e-6, "{volume}");
    // The round as a reading: the same solid, and the round built again is a blend built for its edge.
    let mut read = built.clone();
    erase(&mut read, body);
    recognize_blends(&mut read, body);
    let before: Vec<BodyId> = read.bodies().iter().map(|(b, _)| b).collect();
    let again = offset_faces(&mut read, body, &[top], 3.0).expect("the reading is built again");
    assert!((again - volume).abs() < 1e-6, "{again} against {volume}");
    let rounds: Vec<bool> = read
        .bodies()
        .iter()
        .map(|(b, _)| b)
        .filter(|b| !before.contains(b))
        .flat_map(|b| read.body(b).faces().collect::<Vec<_>>())
        .filter_map(|f| match f.blend() {
            Some(BlendKind::Section(_, edge)) => Some(edge.is_some()),
            _ => None,
        })
        .collect();
    assert_eq!(rounds, [true], "one round, with the faces of its edge");
}

#[test]
fn a_blend_that_cannot_be_taken_out_stays_a_face_at_a_moved_cap_and_only_a_reading_does_beside_a_moved_support() {
    // The bottom of the cube moved down by 1 caps the vertical round, whose other end lies at the corner face. Without
    // the record of the corner face no operation takes that round out.
    let mut built = World::new();
    let body = cube_with_a_rounded_corner(&mut built);
    let corner_face = built
        .body(body)
        .faces()
        .find(|f| f.blend() == Some(&BlendKind::Corner))
        .expect("the corner face")
        .id();
    built.face_mut(corner_face).set_blend(None);
    let bottom = facing(&built, body, -Vec3::Z);
    // The general case, the solid without any record: the round is a face like the walls, and grows with them.
    let mut plain = built.clone();
    erase(&mut plain, body);
    let volume = offset_faces(&mut plain, body, &[bottom], 1.0).expect("the solid without records has an image");
    // The rounds as the blend built them, each with the faces of its edge. No support of the round in the way moves, and
    // it could not be read as the blend of its edge before either: it is the face it was, up to the moved bottom.
    let of_edges = offset_faces(&mut built.clone(), body, &[bottom], 1.0).expect("the round stays a face");
    assert!((of_edges - volume).abs() < 1e-6, "{of_edges} against {volume}");
    // A wall it touches moved by 1: the ball would have to roll elsewhere, and the operation refuses. The same round as
    // a reading is the face it is there, as in the solid without records.
    let wall = facing(&built, body, -Vec3::X);
    let refused = offset_faces(&mut built.clone(), body, &[wall], 1.0);
    assert!(
        matches!(refused, Err(LocalOperationError::Rebuild(RebuildError::InTheWay(_)))),
        "{refused:?}"
    );
    let mut plain = built.clone();
    erase(&mut plain, body);
    let general = offset_faces(&mut plain, body, &[wall], 1.0).expect("the solid without records has an image");
    let mut read = built.clone();
    erase(&mut read, body);
    recognize_blends(&mut read, body);
    let again = offset_faces(&mut read, body, &[wall], 1.0).expect("the reading in the way is read as a face");
    assert!((again - general).abs() < 1e-6, "{again} against {general}");
    // The rounds as readings, at the moved bottom: the solid of the general case, and all three stay the rounds they
    // are, as no support of theirs moved.
    let mut read = built.clone();
    erase(&mut read, body);
    recognize_blends(&mut read, body);
    assert_eq!(records(&read, body).len(), 3);
    let before: Vec<BodyId> = read.bodies().iter().map(|(b, _)| b).collect();
    let again = offset_faces(&mut read, body, &[bottom], 1.0).expect("the round stays a face");
    assert!((again - volume).abs() < 1e-6, "{again} against {volume}");
    let made: Vec<BodyId> = read
        .bodies()
        .iter()
        .map(|(b, _)| b)
        .filter(|b| !before.contains(b))
        .collect();
    let [made] = made[..] else {
        panic!("one solid, got {made:?}")
    };
    assert_eq!(records(&read, made).len(), 3);
    // The solid given keeps what it recorded.
    assert_eq!(records(&read, body).len(), 3);
}

#[test]
fn a_face_chosen_that_records_a_reading_moves_as_the_face_it_is() {
    // The cube with one edge of its top chamfered by 2 / 2; the chamfer face chosen and offset inwards by 0.5.
    let mut built = World::new();
    let body = cube(&mut built);
    name_all(&mut built);
    let edge = edge_between(&built, body, Vec3::new(0.0, 0.0, 10.0), Vec3::new(10.0, 0.0, 10.0));
    let chamfer = Arc::new(BlendSection::Chamfer(Law::Constant(2.0), Law::Constant(2.0)));
    blend_sections(&mut built, body, &[(vec![edge], chamfer)], BlendOptions::default()).expect("the chamfer fits");
    let face = *records(&built, body).keys().next().expect("the chamfer");
    // A blend built for an edge has no shape of its own to move.
    assert_eq!(
        offset_faces(&mut built.clone(), body, &[face], -0.5),
        Err(LocalOperationError::OnlyBlends)
    );
    // The general case, the face without a record.
    let mut plain = built.clone();
    erase(&mut plain, body);
    let volume = offset_faces(&mut plain, body, &[face], -0.5).expect("the plane moves inwards");
    // The reading: the same solid.
    let mut read = built.clone();
    erase(&mut read, body);
    recognize_blends(&mut read, body);
    assert_eq!(records(&read, body).len(), 1);
    let again = offset_faces(&mut read, body, &[face], -0.5).expect("the face chosen moves as a face");
    assert!((again - volume).abs() < 1e-6, "{again} against {volume}");
}

#[test]
fn the_sides_of_regular_polygonal_prisms_are_no_chamfers() {
    for n in [5, 6, 8] {
        let mut world = World::new();
        let body = prism_at(&mut world, 1, &polygon(n, 10.0), 0.0, 10.0);
        recognize_blends(&mut world, body);
        assert!(
            records(&world, body).is_empty(),
            "the prism of {n} sides: {:?}",
            records(&world, body)
        );
    }
}

#[test]
fn a_square_bar_with_chamfered_edges_records_its_chamfers_and_not_its_sides() {
    // The square of 10 with its four corners cut 1 along each side: the narrow faces are chamfers of 1 / 1 between
    // the sides, the sides stand on narrower faces.
    let corners = [
        (1.0, 0.0),
        (9.0, 0.0),
        (10.0, 1.0),
        (10.0, 9.0),
        (9.0, 10.0),
        (1.0, 10.0),
        (0.0, 9.0),
        (0.0, 1.0),
    ];
    let mut world = World::new();
    let body = prism_at(&mut world, 1, &corners, 0.0, 20.0);
    recognize_blends(&mut world, body);
    let found = records(&world, body);
    assert_eq!(found.len(), 4);
    for record in found.values() {
        assert!(!record.round);
        assert!(
            record
                .sizes
                .values()
                .all(|&offset| (offset - 1.0).abs() < SIZE_TOLERANCE)
        );
    }
}

/// The plate of 20 by 20 and 6 high with both its rims chamfered by 2.5, which leaves walls 1 high between chamfers
/// 3.5 wide; with `rounded` its four upright edges are rounded by 5 before.
fn plate_with_chamfered_rims(world: &mut World, rounded: bool) -> BodyId {
    let body = prism_at(
        world,
        1,
        &[(0.0, 0.0), (20.0, 0.0), (20.0, 20.0), (0.0, 20.0)],
        0.0,
        6.0,
    );
    name_all(world);
    let inset = if rounded { 5.0 } else { 0.0 };
    if rounded {
        let upright: Vec<(Vec<_>, f64)> = [(0.0, 0.0), (20.0, 0.0), (20.0, 20.0), (0.0, 20.0)]
            .iter()
            .map(|&(x, y)| {
                let edge = edge_between(world, body, Vec3::new(x, y, 0.0), Vec3::new(x, y, 6.0));
                (vec![edge], 5.0)
            })
            .collect();
        fillet(world, body, &upright).expect("the rounds fit");
        name_all(world);
    }
    let chamfer = Arc::new(BlendSection::Chamfer(Law::Constant(2.5), Law::Constant(2.5)));
    for z in [6.0, 0.0] {
        // The rim: its four straight edges, and with the rounds the arcs between them, which the chain goes on over.
        let rim: Vec<_> = [
            [(inset, 0.0), (20.0 - inset, 0.0)],
            [(20.0, inset), (20.0, 20.0 - inset)],
            [(20.0 - inset, 20.0), (inset, 20.0)],
            [(0.0, 20.0 - inset), (0.0, inset)],
        ]
        .iter()
        .map(|[a, b]| edge_between(world, body, Vec3::new(a.0, a.1, z), Vec3::new(b.0, b.1, z)))
        .collect();
        blend_sections(world, body, &[(rim, chamfer.clone())], BlendOptions::default()).expect("the chamfer fits");
        name_all(world);
    }
    body
}

#[test]
fn walls_narrower_than_the_chamfers_beside_them_are_no_chamfers_where_they_run_around_rounded_corners() {
    // Each wall is the chord between the chamfers above and below it, narrower than they are, and goes on into the
    // round of its corner, which is that chord between the cones of the two chamfers as well: one chain with a round
    // in it, a row of walls with rounded corners. So the chamfers are read as the blend built them.
    let mut world = World::new();
    let body = plate_with_chamfered_rims(&mut world, true);
    let recorded = assert_recognized_as_built(&mut world, body);
    assert_eq!(
        recorded.len(),
        20,
        "four rounds, and four flats and four cones of each chamfer"
    );
}

#[test]
fn walls_narrower_than_the_chamfers_beside_them_are_the_chamfers_where_they_meet_in_sharp_corners() {
    // The general case of the test before, without a round in the chain: the four walls are one chain of chords
    // that meet in mitres, and of each wall and the chamfers beside it, which stand on each other, the narrower one
    // is the chamfer: the walls, 1 high between slopes of 45 degrees, with offsets of 1 / √2.
    let mut world = World::new();
    let body = plate_with_chamfered_rims(&mut world, false);
    erase(&mut world, body);
    recognize_blends(&mut world, body);
    let found = records(&world, body);
    assert_eq!(found.len(), 4);
    for (face, record) in &found {
        assert!(!record.round);
        assert!(
            world.face(*face).normal(world.face(*face).uv_box().center()).z.abs() < 1e-12,
            "a wall"
        );
        assert!(
            record
                .sizes
                .values()
                .all(|&offset| (offset - std::f64::consts::FRAC_1_SQRT_2).abs() < SIZE_TOLERANCE)
        );
    }
}

#[test]
fn a_slope_between_parallel_walls_is_no_chamfer() {
    // A step in the profile: the wall x = 10 below, the wall x = 8 above, and a slope of 45 degrees between them. Their
    // surfaces never meet, so no edge is under the slope.
    let corners = [
        (0.0, 0.0),
        (10.0, 0.0),
        (10.0, 5.0),
        (8.0, 7.0),
        (8.0, 10.0),
        (0.0, 10.0),
    ];
    let mut world = World::new();
    let body = prism_at(&mut world, 1, &corners, 0.0, 10.0);
    recognize_blends(&mut world, body);
    assert!(records(&world, body).is_empty());
}

#[test]
fn a_body_built_with_its_records_keeps_them() {
    let mut world = World::new();
    let body = cube(&mut world);
    name_all(&mut world);
    let edge = edge_between(&world, body, Vec3::new(0.0, 0.0, 10.0), Vec3::new(10.0, 0.0, 10.0));
    fillet(&mut world, body, &[(vec![edge], 2.0)]).expect("the blend succeeds");
    let before: Vec<_> = world.body(body).faces().map(|f| f.blend().cloned()).collect();
    recognize_blends(&mut world, body);
    let after: Vec<_> = world.body(body).faces().map(|f| f.blend().cloned()).collect();
    assert_eq!(
        after, before,
        "the record of the blend, with the faces of its edge, stays"
    );
}

#[test]
fn the_round_of_an_elliptic_rim_is_recognized_on_its_procedural_surface() {
    // A hole tilted by atan(1/4) meets the top of the cube in an ellipse, which keeps no shape along itself: its round
    // is a procedural blend surface, a ring between two closed contact curves, and no closed form tells that the
    // rebuild is that surface. The points of the face and of the cross sections of the rebuild do.
    let mut world = World::new();
    let (body, rim) = tilted_hole(&mut world, Vec3::new(0.0, 0.25, 1.0), 5.0);
    let result = fillet(&mut world, body, &[(vec![rim], 1.0)]).expect("the procedural blend");
    assert!(matches!(world.face(result.faces[0]).surface(), Surface::Blend(_)));
    assert_eq!(assert_recognized_as_built(&mut world, body), result.faces);
}

#[test]
fn the_contact_edges_of_a_recognized_round_are_smooth_and_those_of_a_chamfer_sharp() {
    // The rebuild of a round proves that the face touches both supports: the edges along its contact curves are
    // stored as smooth, as the blend stores them. A chamfer crosses its supports.
    let mut world = World::new();
    let body = cube(&mut world);
    name_all(&mut world);
    let round = edge_between(&world, body, Vec3::new(0.0, 0.0, 10.0), Vec3::new(10.0, 0.0, 10.0));
    let chamfer = edge_between(&world, body, Vec3::new(0.0, 10.0, 0.0), Vec3::new(10.0, 10.0, 0.0));
    let sections = [
        (vec![round], Arc::new(BlendSection::circular(Law::Constant(2.0)))),
        (
            vec![chamfer],
            Arc::new(BlendSection::Chamfer(Law::Constant(1.0), Law::Constant(2.0))),
        ),
    ];
    blend_sections(&mut world, body, &sections, BlendOptions::default()).expect("both fit");
    let faces = assert_recognized_as_built(&mut world, body);
    assert_eq!(faces.len(), 2);
    for face in faces {
        let face = world.face(face);
        let touches = match face.blend() {
            Some(BlendKind::Section(section, _)) => section.contacts_tangential(),
            other => panic!("a cross section: {other:?}"),
        };
        let contacts: Vec<bool> = face
            .lanes()
            .filter(|l| l.blend_side().is_some())
            .map(|l| l.edge().is_smooth())
            .collect();
        assert_eq!(contacts, vec![touches; 2], "the two contact edges of {:?}", face.id());
        let ends = face.lanes().filter(|l| l.blend_side().is_none());
        assert!(ends.into_iter().all(|l| !l.edge().is_smooth()), "the ends are caps");
    }
}

#[test]
fn a_flat_that_touches_a_round_and_crosses_a_slope_is_no_chamfer() {
    // A floor between a wall and a slope that falls away from it by 1 in 5 to a lower floor; the corner of the wall
    // and the floor is rounded by 100, which leaves 10 of the floor. The cylinder of that round, grown beyond its
    // contact with the floor, rises 0.36 above it before it meets the plane of the slope, 1.8 beyond the edge of the
    // floor and the slope: an edge the two faces grow to, which opens convex, and the kernel's chamfer of that edge by
    // the offsets 50 and 51 is the floor exactly. But the floor lies in the tangent plane of the round: the tangent
    // planes of the two supports meet on its edge with the slope, and it sits in no wedge. A chamfer crosses both of
    // its supports. The slope lies between two parallel floors and is none either.
    let corners = [
        (140.0, -2.0),
        (120.0, -2.0),
        (110.0, 0.0),
        (0.0, 0.0),
        (0.0, 150.0),
        (-20.0, 150.0),
        (-20.0, -20.0),
        (140.0, -20.0),
    ];
    let mut world = World::new();
    let body = prism_at(&mut world, 1, &corners, 0.0, 10.0);
    name_all(&mut world);
    let corner = edge_between(&world, body, Vec3::new(0.0, 0.0, 0.0), Vec3::new(0.0, 0.0, 10.0));
    fillet(&mut world, body, &[(vec![corner], 100.0)]).expect("the blend succeeds");
    let rounds = assert_recognized_as_built(&mut world, body);
    assert_eq!(rounds.len(), 1, "the round, and nothing beside it");
}

#[test]
fn a_chamfer_with_a_hole_through_it_reads_as_no_band_and_is_not_recorded() {
    // What is recorded is what reads back as a band: two runs in the one loop of the face, or the two loops of a ring.
    // A hole through a chamfer gives its face a second loop beside the one with its two contact curves and its ends.
    let mut world = World::new();
    let body = cube(&mut world);
    name_all(&mut world);
    let edge = edge_between(&world, body, Vec3::new(0.0, 0.0, 10.0), Vec3::new(10.0, 0.0, 10.0));
    let chamfer = Arc::new(BlendSection::Chamfer(Law::Constant(3.0), Law::Constant(3.0)));
    blend_sections(&mut world, body, &[(vec![edge], chamfer)], BlendOptions::default()).expect("the chamfer fits");
    // The chamfer runs from (x, 0, 7) to (x, 3, 10); the hole enters at its middle, along its normal.
    let outward = Vec3::new(0.0, -1.0, 1.0).normalized().expect("not zero");
    let frame = Frame::new(Vec3::new(5.0, 1.5, 8.5) + outward * 5.0, -outward, Vec3::X).expect("not parallel");
    let tool = column_on(&mut world, 2, frame, 0.5, 8.0);
    world.boolean(body, &[tool], BoolOp::Subtract).expect("the hole");
    erase(&mut world, body);
    recognize_blends(&mut world, body);
    assert!(records(&world, body).is_empty(), "{:?}", records(&world, body));
}
