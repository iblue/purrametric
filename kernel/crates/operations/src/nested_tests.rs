//! Tests of the difference of nested solids: against the boolean on the cases it is for, and the cases it leaves to the
//! boolean, with the world unchanged.

use std::sync::Arc;

use pm_analysis::prelude::*;
use pm_face_algorithms::prelude::*;
use pm_geometry::{ChainPiece, Curve, CurveChain, Frame, KnotVector, NurbsCurve, Plane, Surface};
use pm_naming::{Name, Token};
use pm_numerics::Vec3;
use pm_oriented_geometry::prelude::*;
use pm_topology::{BodyId, CheckScope, FaceId, World};

use crate::boolean_tests::{block, column, name_all, prism};
use crate::prelude::*;
use crate::sweep_tests::{by_cell, polygon};
use crate::tests::sheet;
use crate::{BoolOp, FaceImage, SkinCell, SweepPath};

/// The relative target of the volumes and the areas, below the [`MATCH`] they are compared with.
const TARGET: f64 = 1e-7;

/// The relative difference up to which the sizes of two bodies agree: a thousandth of a cube of a millimetre on one
/// of a thousand, far below the size of a wall too much or too few.
const MATCH: f64 = 1e-6;

fn name(token: Token, n: u32) -> Name {
    Name::numbered(None, token, n)
}

fn volume(world: &World, body: BodyId) -> f64 {
    world.body(body).mass_properties(TARGET).expect("converges").volume
}

/// The faces of `body` whose normals at an inner point are among `normals`.
fn facing(world: &World, body: BodyId, normals: &[Vec3]) -> Vec<FaceId> {
    world
        .body(body)
        .faces()
        .filter(|f| {
            let n = f.normal(f.inner_point());
            normals.iter().any(|m| n.coincides(*m, 1e-9))
        })
        .map(|f| f.id())
        .collect()
}

/// The offset of `body` by `distance`, the faces `open` at 0: one solid.
fn offset(world: &mut World, body: BodyId, open: &[FaceId], distance: f64) -> BodyId {
    name_all(world);
    let offset = world
        .offset_solid(
            body,
            |face| {
                if open.contains(&face) {
                    FaceImage::identity()
                } else {
                    FaceImage::offset(distance)
                }
            },
            |cell| match cell {
                SkinCell::Body => name(Token::Body, 9),
                SkinCell::Face(_, source) => Name::created(name(Token::Hollow, 9), Token::Offset, vec![source.clone()]),
                SkinCell::Step(..) => name(Token::Side, 9),
            },
        )
        .expect("the solid has an offset");
    let [offset] = offset.as_slice() else {
        panic!("one solid, got {offset:?}");
    };
    *offset
}

/// What of a body the boolean and the difference of nested solids have to agree in: the numbers of its shells, faces,
/// edges and vertices, the names of its faces in order, its volume and its area.
fn measures(world: &World, body: BodyId) -> ([usize; 4], Vec<Name>, [f64; 2]) {
    let b = world.body(body);
    let mut names: Vec<Name> = b.faces().map(|f| f.name().clone()).collect();
    names.sort();
    (
        [
            b.shells().count(),
            b.faces().count(),
            b.edges().count(),
            b.vertices().count(),
        ],
        names,
        [volume(world, body), b.area(TARGET).expect("converges")],
    )
}

/// The difference of the nested solids `outer` and `inner`, checked: valid, the inner solid gone, and the same body as
/// the boolean gives on a copy of the world.
fn check_nested(world: &mut World, outer: BodyId, inner: BodyId) {
    let mut general = world.clone();
    let done = general
        .boolean(outer, &[inner], BoolOp::Subtract)
        .expect("the boolean gives the difference");
    general.merge_faces_along(&done.edges);
    assert_eq!(done.bodies, vec![outer], "one solid");
    assert!(world.subtract_nested(outer, inner), "the solids are nested");
    assert!(world.bodies().try_get(inner).is_none(), "the inner solid is gone");
    assert_eq!(world.check_topology(CheckScope::Operation), vec![]);
    name_all(world);
    assert_eq!(world.deep_check(Some(outer)), vec![], "the full check");
    let (counts, names, sizes) = measures(world, outer);
    let (expected_counts, expected_names, expected_sizes) = measures(&general, outer);
    assert_eq!((counts, names), (expected_counts, expected_names));
    for (size, expected) in sizes.into_iter().zip(expected_sizes) {
        assert!((size - expected).abs() < MATCH * expected, "{size} against {expected}");
    }
}

/// `subtract_nested` refuses, with the world as it was.
fn check_left_to_the_boolean(world: &mut World, outer: BodyId, inner: BodyId) {
    let sizes = |w: &World| {
        (
            w.bodies().iter().count(),
            w.faces().iter().count(),
            w.edges().iter().count(),
            w.vertices().iter().count(),
        )
    };
    let before = (sizes(world), measures(world, outer), measures(world, inner));
    assert!(!world.subtract_nested(outer, inner));
    assert_eq!(
        (sizes(world), measures(world, outer), measures(world, inner)),
        before,
        "the world as it was"
    );
}

#[test]
fn a_block_open_at_its_top_has_walls_inside_and_outside() {
    let mut world = World::new();
    let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(20.0, 10.0, 5.0));
    let top = facing(&world, body, &[Vec3::Z]);
    let inner = offset(&mut world, body, &top, -1.0);
    check_nested(&mut world, body, inner);
    assert_eq!(world.body(body).faces().count(), 11);

    let mut world = World::new();
    let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(20.0, 10.0, 5.0));
    let top = facing(&world, body, &[Vec3::Z]);
    let outer = offset(&mut world, body, &top, 1.0);
    check_nested(&mut world, outer, body);
}

#[test]
fn a_tube_open_at_both_ends_and_a_prism_with_a_concave_edge() {
    let mut world = World::new();
    let body = column(&mut world, 1, 0.0, 0.0, 5.0, 0.0, 10.0);
    let ends = facing(&world, body, &[Vec3::Z, -Vec3::Z]);
    assert_eq!(ends.len(), 2);
    let inner = offset(&mut world, body, &ends, -1.0);
    check_nested(&mut world, body, inner);

    let mut world = World::new();
    let corners = [
        (0.0, 0.0),
        (20.0, 0.0),
        (20.0, 8.0),
        (8.0, 8.0),
        (8.0, 20.0),
        (0.0, 20.0),
    ];
    let body = prism(&mut world, 1, &corners);
    let top = facing(&world, body, &[Vec3::Z]);
    let inner = offset(&mut world, body, &top, -0.2);
    check_nested(&mut world, body, inner);
}

#[test]
fn a_sweep_open_at_its_ends_has_walls_on_the_offsets_of_its_sides() {
    // Without twist the offsets of the sides end in the planes of the ends along the ends of their parameter ranges,
    // with it they cross them beside those.
    for twist in [0.0, 0.5 / 33.0] {
        let mut world = World::new();
        let body = bent_sweep(&mut world, twist);
        let planes: Vec<FaceId> = world
            .body(body)
            .faces()
            .filter(|f| matches!(f.surface(), Surface::Plane(_)))
            .map(|f| f.id())
            .collect();
        assert_eq!(planes.len(), 2, "the ends");
        let inner = offset(&mut world, body, &planes, -0.5);
        check_nested(&mut world, body, inner);
    }
}

/// A square of side 6 about the z axis swept from the plane z = 0 along a planar cubic about 33 long that starts along
/// z, turned by `twist` radians per mm on the way.
fn bent_sweep(world: &mut World, twist: f64) -> BodyId {
    let knots = KnotVector::new(3, vec![0.0, 0.0, 0.0, 0.0, 0.5, 1.0, 1.0, 1.0, 1.0], false).expect("valid knots");
    let points = [(0.0, 0.0), (0.0, 8.0), (3.0, 16.0), (2.0, 24.0), (0.0, 32.0)].map(|(x, z)| Vec3::new(x, 0.0, z));
    let spine = Curve::Nurbs(Arc::new(
        NurbsCurve::new(Arc::new(knots), points.to_vec(), Vec::new()).expect("regular"),
    ));
    let path = SweepPath::planar(
        CurveChain::new(vec![ChainPiece::new(spine, 0.0, 1.0, false)], false),
        Vec3::Y,
        twist,
    )
    .expect("a path of curves with their spines");
    let corners = [(-3.0, -3.0), (3.0, -3.0), (3.0, 3.0), (-3.0, 3.0)].map(|(x, y)| Vec3::new(x, y, 0.0));
    let profile = sheet(world, &[polygon(&corners)]);
    let solid = world
        .sweep(profile, &path, name(Token::Body, 1), by_cell)
        .expect("a sweep");
    world.remove_body(profile);
    solid
}

#[test]
fn a_block_hollowed_closed_gets_a_second_shell() {
    let mut world = World::new();
    let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(20.0, 10.0, 5.0));
    let inner = offset(&mut world, body, &[], -1.0);
    check_nested(&mut world, body, inner);
    assert_eq!(world.body(body).shells().count(), 2);
}

#[test]
fn open_faces_side_by_side_are_left_to_the_boolean() {
    let mut world = World::new();
    let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(20.0, 10.0, 5.0));
    let open = facing(&world, body, &[Vec3::Z, Vec3::X]);
    let inner = offset(&mut world, body, &open, -1.0);
    check_left_to_the_boolean(&mut world, body, inner);
}

#[test]
fn an_open_face_with_a_hole_is_left_to_the_boolean() {
    // A plate with a hole, open at its top: the face of the offset on the top has two loops, and taken from the top it
    // leaves two rings.
    let mut world = World::new();
    let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(20.0, 20.0, 5.0));
    let drill = column(&mut world, 2, 10.0, 10.0, 3.0, -1.0, 7.0);
    world.boolean(body, &[drill], BoolOp::Subtract).expect("a hole");
    let top = facing(&world, body, &[Vec3::Z]);
    let inner = offset(&mut world, body, &top, -1.0);
    check_left_to_the_boolean(&mut world, body, inner);
}

#[test]
fn a_wall_that_leans_over_the_open_face_is_left_to_the_boolean() {
    // A pocket with its bottom open: the walls of the pocket move into the material, over the rim of the bottom.
    let mut world = World::new();
    let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(20.0, 20.0, 10.0));
    let tool = block(&mut world, 2, Vec3::new(6.0, 6.0, 4.0), Vec3::new(14.0, 14.0, 11.0));
    world.boolean(body, &[tool], BoolOp::Subtract).expect("a pocket");
    let bottom: Vec<FaceId> = facing(&world, body, &[Vec3::Z])
        .into_iter()
        .filter(|&f| world.face(f).space_box().max.z < 5.0)
        .collect();
    assert_eq!(bottom.len(), 1);
    let inner = offset(&mut world, body, &bottom, -1.0);
    check_left_to_the_boolean(&mut world, body, inner);
}

#[test]
fn solids_that_are_not_nested_are_left_to_the_boolean() {
    let pair = |min: Vec3, max: Vec3| {
        let mut world = World::new();
        let outer = block(&mut world, 1, Vec3::ZERO, Vec3::new(10.0, 10.0, 10.0));
        let inner = block(&mut world, 2, min, max);
        check_left_to_the_boolean(&mut world, outer, inner);
    };
    // Apart.
    pair(Vec3::new(20.0, 0.0, 0.0), Vec3::new(25.0, 5.0, 5.0));
    // Around the other.
    pair(Vec3::new(-1.0, -1.0, -1.0), Vec3::new(11.0, 11.0, 11.0));
    // Crossing it.
    pair(Vec3::new(5.0, 5.0, 5.0), Vec3::new(15.0, 8.0, 8.0));
    // On its top with the face of either facing the other.
    pair(Vec3::new(2.0, 2.0, 10.0), Vec3::new(8.0, 8.0, 14.0));
    // In its top up to its rim.
    pair(Vec3::new(0.0, 2.0, 5.0), Vec3::new(8.0, 8.0, 10.0));
}

#[test]
fn a_solid_of_several_shells_is_left_to_the_boolean() {
    let mut world = World::new();
    let outer = block(&mut world, 1, Vec3::ZERO, Vec3::new(20.0, 20.0, 20.0));
    let cavity = block(&mut world, 2, Vec3::new(12.0, 12.0, 12.0), Vec3::new(18.0, 18.0, 18.0));
    world.boolean(outer, &[cavity], BoolOp::Subtract).expect("a cavity");
    let inner = block(&mut world, 3, Vec3::new(2.0, 2.0, 2.0), Vec3::new(8.0, 8.0, 8.0));
    check_left_to_the_boolean(&mut world, outer, inner);
}

#[test]
fn a_shared_face_on_a_plane_of_its_own_frame_is_not_taken_for_one_surface() {
    // The planes of the tops are the same set of points with other parameters: the curves of the one in the parameter
    // plane would not hold on the other, and the boolean decides.
    let mut world = World::new();
    let outer = block(&mut world, 1, Vec3::ZERO, Vec3::new(10.0, 10.0, 10.0));
    let frame = Frame::new(Vec3::new(5.0, 5.0, 10.0), -Vec3::Z, Vec3::new(1.0, 1.0, 0.0)).expect("not parallel");
    let inner = crate::boolean_tests::column_on(&mut world, 2, frame, 2.0, 4.0);
    let planes = |w: &World, b: BodyId| -> Vec<Plane> {
        w.body(b)
            .faces()
            .filter_map(|f| match f.surface() {
                Surface::Plane(p) => Some(*p),
                _ => None,
            })
            .collect()
    };
    assert!(planes(&world, inner).iter().all(|p| !planes(&world, outer).contains(p)));
    check_left_to_the_boolean(&mut world, outer, inner);
}
