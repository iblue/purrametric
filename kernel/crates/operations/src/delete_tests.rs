//! Tests of deleting faces: the body that remains is a sheet of its other faces, the pieces that share no edge are
//! sheets of their own, a body without faces is gone, and what the removed faces alone used goes with them.

use pm_geometry::{Curve, Surface};
use pm_naming::{Name, Token};
use pm_numerics::Vec3;
use pm_topology::{BodyId, BodyKind, CheckScope, Closedness, FaceId, World};

use crate::prelude::*;
use crate::tests::{faces_only, name, rectangle, sheet, slot};

/// A box of 4 by 2 by 3 from the origin; its faces named `Start`, `End` and `Side(line)` after the four lines of its
/// rectangle.
pub(crate) fn block(world: &mut World) -> BodyId {
    let profile = sheet(world, &[rectangle(4.0, 2.0)]);
    let solid = world
        .extrude(profile, Vec3::new(0.0, 0.0, 3.0), name(Token::Body, 2), faces_only)
        .expect("a box");
    world.remove_body(profile);
    solid
}

/// The faces of `body` whose name has the role `role`.
pub(crate) fn faces_with_role(world: &World, body: BodyId, role: Token) -> Vec<FaceId> {
    let faces = world.body(body).faces();
    faces
        .filter(|f| matches!(f.name().body(), pm_naming::NameBody::Created { role: r, .. } if *r == role))
        .map(|f| f.id())
        .collect()
}

/// The faces, edges, vertices and boundary edges (those with one lane) of `body`.
pub(crate) fn counts(world: &World, body: BodyId) -> (usize, usize, usize, usize) {
    let b = world.body(body);
    let boundary = b.edges().filter(|e| e.data().lane_count() == 1).count();
    (b.faces().count(), b.edges().count(), b.vertices().count(), boundary)
}

/// Asserts that the world is valid and `body` an open sheet of one shell.
pub(crate) fn assert_open_sheet(world: &World, body: BodyId) {
    assert_eq!(world.check_topology(CheckScope::Operation), vec![]);
    let b = world.body(body);
    assert_eq!((b.kind(), b.data().shells().len()), (BodyKind::Sheet, 1));
    assert_eq!(b.outer_shell().expect("a shell").closedness(), Closedness::Open);
}

#[test]
fn a_solid_without_a_face_is_the_sheet_of_its_other_faces() {
    let mut world = World::new();
    let solid = block(&mut world);
    let edges: Vec<Option<Name>> = world.body(solid).edges().map(|e| e.name().cloned()).collect();
    let top = faces_with_role(&world, solid, Token::End);
    assert_eq!(world.delete_faces(&top), vec![solid]);
    assert_open_sheet(&world, solid);
    // The five other faces on all twelve edges: the four of the top are the boundary now, with the names they had.
    assert_eq!(counts(&world, solid), (5, 12, 8, 4));
    let kept: Vec<Option<Name>> = world.body(solid).edges().map(|e| e.name().cloned()).collect();
    assert_eq!(kept, edges);
}

#[test]
fn faces_that_share_no_edge_any_more_are_sheets_of_their_own() {
    // Without its four sides the box is its floor and its top, two sheets of one face each.
    let mut world = World::new();
    let solid = block(&mut world);
    let sides = faces_with_role(&world, solid, Token::Side);
    assert_eq!(sides.len(), 4);
    let remaining = world.delete_faces(&sides);
    assert_eq!(remaining.len(), 2);
    assert_eq!(remaining[0], solid, "the first piece stays the body");
    for &piece in &remaining {
        assert_open_sheet(&world, piece);
        // The side edges went with the sides: a face on its four edges alone.
        assert_eq!(counts(&world, piece), (1, 4, 4, 4));
        assert_eq!(world.body(piece).name(), world.body(solid).name());
    }
    assert_eq!((world.edges().live(), world.vertices().live()), (8, 8));

    // Without floor and top the four sides stay one sheet, around.
    let mut world = World::new();
    let solid = block(&mut world);
    let caps: Vec<FaceId> = [Token::Start, Token::End]
        .into_iter()
        .flat_map(|role| faces_with_role(&world, solid, role))
        .collect();
    assert_eq!(world.delete_faces(&caps), vec![solid]);
    assert_open_sheet(&world, solid);
    assert_eq!(counts(&world, solid), (4, 12, 8, 8));
}

#[test]
fn a_body_without_faces_is_removed_and_faces_of_several_bodies_go_at_once() {
    let mut world = World::new();
    let (first, second) = (block(&mut world), block(&mut world));
    let all: Vec<FaceId> = world.body(first).faces().map(|f| f.id()).collect();
    let top = faces_with_role(&world, second, Token::End);
    let faces: Vec<FaceId> = all.into_iter().chain(top).collect();
    assert_eq!(world.delete_faces(&faces), vec![second]);
    assert_eq!(world.bodies().live(), 1, "the first body is gone with its last face");
    assert_open_sheet(&world, second);
    assert_eq!(counts(&world, second), (5, 12, 8, 4));
    assert_eq!((world.edges().live(), world.vertices().live()), (12, 8));
}

#[test]
fn a_face_of_a_sheet_goes_as_one_of_a_solid() {
    let mut world = World::new();
    let solid = block(&mut world);
    let top = faces_with_role(&world, solid, Token::End);
    world.delete_faces(&top);
    let floor = faces_with_role(&world, solid, Token::Start);
    assert_eq!(world.delete_faces(&floor), vec![solid]);
    assert_open_sheet(&world, solid);
    assert_eq!(counts(&world, solid), (4, 12, 8, 8));
}

#[test]
fn an_edge_that_loses_a_face_is_smooth_no_more() {
    // A slot of height 1: its four rails join a flat side and a half cylinder tangentially. Without one half
    // cylinder, the two rails it shared with the flat sides are boundary edges that join nothing; the two rails of
    // the other half cylinder join their faces as before.
    let mut world = World::new();
    let profile = sheet(&mut world, &[slot()]);
    let solid = world
        .extrude(profile, Vec3::new(0.0, 0.0, 1.0), name(Token::Body, 2), faces_only)
        .expect("a slot");
    world.remove_body(profile);
    let rails = |world: &World| -> Vec<(usize, bool)> {
        let edges = world.body(solid).edges();
        edges
            .filter(|e| matches!(e.curve(), Curve::Line(l) if l.direction() == Vec3::Z))
            .map(|e| (e.lanes().count(), e.is_smooth()))
            .collect()
    };
    assert_eq!(rails(&world), vec![(2, true); 4]);
    let round = world
        .body(solid)
        .faces()
        .find(|f| matches!(f.surface(), Surface::Cylinder(_)))
        .expect("a half cylinder")
        .id();
    assert_eq!(world.delete_faces(&[round]), vec![solid]);
    assert_open_sheet(&world, solid);
    let mut after = rails(&world);
    after.sort_unstable();
    assert_eq!(after, vec![(1, false), (1, false), (2, true), (2, true)]);
}

#[test]
fn deleting_opposite_sides_of_a_pyramid_gives_each_remaining_triangle_its_own_tip() {
    for closed in [false, true] {
        let mut world = World::new();
        let body = if closed {
            crate::skin_tests::closed_pyramid(&mut world)
        } else {
            crate::skin_tests::pyramid(&mut world, [(10.0, 0.0), (0.0, 10.0), (-6.0, 0.0), (0.0, -4.0)])
        };
        let opposite = [1, 3].map(|side| {
            world
                .body(body)
                .faces()
                .find(|f| f.name() == &name(Token::Face, side))
                .expect("a side")
                .id()
        });
        let sheets = world.delete_faces(&opposite);
        assert_eq!(sheets.len(), if closed { 1 } else { 2 });
        for sheet in sheets {
            assert_open_sheet(&world, sheet);
            assert!(world.body(sheet).vertices().all(|v| v.fans() == 1));
            assert_eq!(counts(&world, sheet), if closed { (3, 8, 6, 6) } else { (1, 3, 3, 3) });
        }
    }
}
