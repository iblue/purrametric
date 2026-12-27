//! Tests of taking Faces off their Bodies: which Faces stay together, what is left of the Body, which names the pieces
//! carry, and that knitting the sheets gives the Body back.

use pm_analysis::prelude::*;
use pm_face_algorithms::prelude::*;
use pm_geometry::Surface;
use pm_naming::{Name, Token};
use pm_numerics::Vec3;
use pm_topology::{BodyId, BodyKind, CheckScope, Closedness, FaceId, World};

use crate::CONVEXITY_SAMPLES;
use crate::boolean_tests::name_all;
use crate::delete_tests::{assert_open_sheet, block, counts, faces_with_role};
use crate::prelude::*;
use crate::tests::{circle, faces_only, name, rectangle, sheet, slot};

/// The Faces of `body`.
fn faces_of(world: &World, body: BodyId) -> Vec<FaceId> {
    world.body(body).faces().map(|f| f.id()).collect()
}

/// The names of the Faces of `bodies`, sorted.
fn names_of(world: &World, bodies: &[BodyId]) -> Vec<Name> {
    let mut names: Vec<Name> = bodies
        .iter()
        .flat_map(|&b| world.body(b).faces().map(|f| f.name().clone()))
        .collect();
    names.sort();
    names
}

/// The solid of `profile` extruded by `height`.
fn prism(world: &mut World, profile: &[crate::ProfileLoop], height: f64) -> BodyId {
    let flat = sheet(world, profile);
    let solid = world
        .extrude(flat, Vec3::new(0.0, 0.0, height), name(Token::Body, 2), faces_only)
        .expect("a prism");
    world.remove_body(flat);
    solid
}

/// The number of Edges of `body` along which its Faces join tangentially.
fn smooth_edges(world: &World, body: BodyId) -> usize {
    let edges = world.body(body).edges();
    edges.filter(|e| e.joins_smoothly_along(CONVEXITY_SAMPLES)).count()
}

/// Takes every Face of the solid `body` off as a sheet of its own, knits the sheets and asserts that the result is the
/// solid again: its volume, its Faces by name, the numbers of its Edges and Vertices, and as many Edges along which its
/// Faces join tangentially, all of them stored as smooth.
fn comes_back(world: &mut World, body: BodyId) {
    let volume = world.body(body).mass_properties(1e-9).expect("converges").volume;
    let names = names_of(world, &[body]);
    let before = counts(world, body);
    let smooth = smooth_edges(world, body);
    let faces = faces_of(world, body);
    let sheets = world.unknit(&faces, false, Name::clone);
    assert_eq!(sheets.len(), faces.len());
    assert_eq!(names_of(world, &sheets), names);
    assert_eq!(world.check_topology(CheckScope::Operation), vec![]);
    let knitted = world.knit(&sheets, true, None).expect("the Faces close").body;
    assert_eq!(world.body(knitted).kind(), BodyKind::Solid);
    assert_eq!(names_of(world, &[knitted]), names);
    assert_eq!(counts(world, knitted), before);
    assert_eq!(smooth_edges(world, knitted), smooth);
    let stored = world.body(knitted).edges().filter(|e| e.is_smooth()).count();
    assert_eq!(stored, smooth, "the Edges stored as smooth");
    let again = world.body(knitted).mass_properties(1e-9).expect("converges").volume;
    assert!((again - volume).abs() < 1e-6, "{again} against {volume}");
    name_all(world);
    assert_eq!(world.deep_check(Some(knitted)), vec![], "the full check");
}

#[test]
fn a_face_comes_off_a_solid_and_what_is_left_is_the_body_as_a_sheet() {
    let mut world = World::new();
    let solid = block(&mut world);
    let own = world.body(solid).name().clone();
    let top = faces_with_role(&world, solid, Token::End);
    let sheets = world.unknit(&top, true, |_| name(Token::Body, 9));
    let [lid] = sheets[..] else {
        panic!("one sheet, got {sheets:?}")
    };
    assert_open_sheet(&world, lid);
    assert_open_sheet(&world, solid);
    assert_eq!(counts(&world, lid), (1, 4, 4, 4));
    assert_eq!(counts(&world, solid), (5, 12, 8, 4));
    assert_eq!(faces_of(&world, lid), top, "the Face itself moved, it is no copy");
    assert_eq!(
        (world.body(solid).name(), world.body(lid).name()),
        (&own, &name(Token::Body, 9))
    );
    // Each Edge of the rim is there twice, on one Curve and under one name.
    let rim = |body: BodyId| {
        let mut names: Vec<Option<Name>> = world
            .body(body)
            .edges()
            .filter(|e| e.lanes().count() == 1)
            .map(|e| e.name().cloned())
            .collect();
        names.sort();
        names
    };
    assert_eq!(rim(lid), rim(solid));
}

#[test]
fn chosen_neighbours_stay_one_sheet_or_come_apart() {
    for (together, expected) in [(true, vec![(2, 7)]), (false, vec![(1, 4), (1, 4)])] {
        let mut world = World::new();
        let solid = block(&mut world);
        let top = faces_with_role(&world, solid, Token::End);
        let side = faces_with_role(&world, solid, Token::Side)[0];
        let sheets = world.unknit(&[top[0], side], together, Name::clone);
        let sizes: Vec<(usize, usize)> = sheets
            .iter()
            .map(|&s| (counts(&world, s).0, counts(&world, s).1))
            .collect();
        assert_eq!(sizes, expected);
        sheets.iter().for_each(|&s| assert_open_sheet(&world, s));
        assert_eq!(world.body(solid).faces().count(), 4);
        assert_open_sheet(&world, solid);
    }
}

#[test]
fn chosen_faces_without_a_common_edge_are_sheets_of_their_own_and_so_are_the_pieces_left() {
    // Without its four sides the box is its floor and its top; the sides hang together all around.
    let mut world = World::new();
    let solid = block(&mut world);
    let sides = faces_with_role(&world, solid, Token::Side);
    let around = world.unknit(&sides, true, |_| name(Token::Body, 9));
    assert_eq!(around.len(), 1);
    assert_eq!(counts(&world, around[0]), (4, 12, 8, 8));
    assert_eq!(world.bodies().live(), 3);
    let own = world.body(solid).name().clone();
    let left = world.bodies().iter().filter(|(_, b)| *b.name() == own).count();
    assert_eq!(left, 2, "both pieces left carry the name of the Body");
    assert_eq!(world.check_topology(CheckScope::Operation), vec![]);
}

#[test]
fn a_solid_whose_faces_all_stay_together_is_its_skin_as_a_sheet() {
    let mut world = World::new();
    let solid = block(&mut world);
    let faces = faces_of(&world, solid);
    let sheets = world.unknit(&faces, true, Name::clone);
    assert_eq!((sheets.len(), world.bodies().live()), (1, 1));
    let skin = world.body(sheets[0]);
    assert_eq!(skin.kind(), BodyKind::Sheet);
    assert_eq!(skin.outer_shell().expect("a shell").closedness(), Closedness::Closed);
    assert_eq!(counts(&world, sheets[0]), (6, 12, 8, 0));
}

#[test]
fn a_sheet_from_which_nothing_comes_off_stays_as_it_is() {
    let mut world = World::new();
    let one = sheet(&mut world, &[rectangle(4.0, 2.0)]);
    let solid = block(&mut world);
    let top = faces_with_role(&world, solid, Token::End);
    world.delete_faces(&top);
    let before = world.clone();
    let single = faces_of(&world, one);
    assert_eq!(world.unknit(&single, false, |_| name(Token::Body, 9)), vec![]);
    let whole = faces_of(&world, solid);
    assert_eq!(world.unknit(&whole, true, |_| name(Token::Body, 9)), vec![]);
    let bodies = |world: &World| -> Vec<(BodyId, Name)> {
        world.bodies().iter().map(|(id, b)| (id, b.name().clone())).collect()
    };
    assert_eq!(bodies(&world), bodies(&before));
    // Beside one that comes apart, the single Face keeps its Body and its name.
    let both: Vec<FaceId> = single.iter().chain(&whole).copied().collect();
    assert_eq!(world.unknit(&both, false, |_| name(Token::Body, 9)).len(), 5);
    assert_eq!(world.body(one).name(), before.body(one).name());
}

#[test]
fn the_faces_of_a_prism_knit_give_the_solid_again() {
    let mut world = World::new();
    let solid = block(&mut world);
    comes_back(&mut world, solid);
    // Tangent Faces, which join tangentially again afterwards.
    let mut world = World::new();
    let solid = prism(&mut world, &[slot()], 1.0);
    assert_eq!(smooth_edges(&world, solid), 4);
    comes_back(&mut world, solid);
}

#[test]
fn a_closed_edge_without_a_vertex_and_the_seam_of_a_cylinder_do_not_hinder() {
    // A plate with a round hole: the cylinder of the hole meets floor and top in closed Edges.
    let hole = circle(Vec3::new(2.0, 1.0, 0.0), 0.5, pm_topology::Direction::Against);
    let mut world = World::new();
    let solid = prism(&mut world, &[rectangle(4.0, 2.0), hole], 1.0);
    let bore = world
        .body(solid)
        .faces()
        .find(|f| matches!(f.surface(), Surface::Cylinder(_)))
        .expect("the bore")
        .id();
    let mut taken = world.clone();
    let sheets = taken.unknit(&[bore], true, Name::clone);
    assert_eq!(sheets.len(), 1);
    assert_open_sheet(&taken, sheets[0]);
    assert_eq!(taken.body(solid).faces().count(), 6);
    comes_back(&mut world, solid);
}

#[test]
fn the_sides_of_a_pyramid_get_a_tip_each() {
    let mut world = World::new();
    let solid = crate::skin_tests::closed_pyramid(&mut world);
    let faces = faces_of(&world, solid);
    let sheets = world.unknit(&faces, false, Name::clone);
    for &one in &sheets {
        assert!(world.body(one).vertices().all(|v| v.fans() == 1));
    }
    let count: usize = sheets.iter().map(|&s| counts(&world, s).2).sum();
    assert_eq!(count, world.vertices().iter().count(), "no Vertex is shared");
}
