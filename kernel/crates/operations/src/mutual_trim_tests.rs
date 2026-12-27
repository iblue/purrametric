//! Tests of mutual trimming: the pieces sheets cut each other into and what bounds them, the pieces that stay joined
//! and apart, a solid that cuts, three sheets that meet in a point, and the choices that cannot be joined.

use std::f64::consts::PI;

use pm_analysis::prelude::*;
use pm_topology::{BodyId, BodyKind, EdgeId, FaceId, World};

use crate::boolean_tests::{block, tube};
use crate::knit_tests::{checked, counts, p, polygon};
use crate::prelude::*;
use crate::{FaceSide, KnitError, SheetDivision, SheetPiece};

/// A floor of side 10 in z = 0 facing up, and a wall across its middle at x = 5 from z = −5 to 5 facing along x.
fn floor_and_wall(world: &mut World) -> [BodyId; 2] {
    let floor = polygon(
        world,
        &[
            p(0.0, 0.0, 0.0),
            p(10.0, 0.0, 0.0),
            p(10.0, 10.0, 0.0),
            p(0.0, 10.0, 0.0),
        ],
        1,
    );
    let wall = polygon(
        world,
        &[
            p(5.0, 0.0, -5.0),
            p(5.0, 10.0, -5.0),
            p(5.0, 10.0, 5.0),
            p(5.0, 0.0, 5.0),
        ],
        2,
    );
    [floor, wall]
}

fn only_face(world: &World, body: BodyId) -> FaceId {
    world.body(body).faces().next().expect("a face").id()
}

fn area(world: &World, body: BodyId) -> f64 {
    world.body(body).faces().map(|f| f.area().expect("converges")).sum()
}

/// Which pieces stay: those for which `stays` holds.
fn those(division: &SheetDivision, stays: impl Fn(&SheetPiece) -> bool) -> Vec<bool> {
    division.pieces().iter().map(stays).collect()
}

#[test]
fn two_sheets_that_cross_are_two_pieces_each_with_the_side_of_the_other_they_lie_on() {
    let mut world = World::new();
    let [floor, wall] = floor_and_wall(&mut world);
    let (ground, upright) = (only_face(&world, floor), only_face(&world, wall));
    let division = world.divide_sheets(&[floor, wall], &[]).expect("two planes cross");
    assert!(division.divides());
    let mut told: Vec<(BodyId, Vec<(FaceId, FaceSide)>)> = division
        .pieces()
        .iter()
        .map(|piece| (piece.sheet, piece.bounds.clone()))
        .collect();
    told.sort();
    assert_eq!(
        told,
        [
            (floor, vec![(upright, FaceSide::Front)]),
            (floor, vec![(upright, FaceSide::Behind)]),
            (wall, vec![(ground, FaceSide::Front)]),
            (wall, vec![(ground, FaceSide::Behind)]),
        ]
    );
}

#[test]
fn the_pieces_that_stay_are_one_sheet_that_faces_one_way() {
    // The piece of the wall above the floor with either half of the floor: at one of them the two face against each
    // other as they are, and the wall is turned.
    for side in [FaceSide::Front, FaceSide::Behind] {
        let mut world = World::new();
        let [floor, wall] = floor_and_wall(&mut world);
        let division = world.divide_sheets(&[floor, wall], &[]).expect("two planes cross");
        let keep = those(&division, |piece| {
            let stays = if piece.sheet == floor { side } else { FaceSide::Front };
            piece.bounds[0].1 == stays
        });
        let kept = world.keep_pieces(&division, &keep, true).expect("two pieces meet");
        assert_eq!(kept.bodies, [floor]);
        assert_eq!(world.bodies().live(), 1, "the wall is part of the floor's body");
        assert_eq!(counts(&world, floor), (2, 7, 6));
        assert!((area(&world, floor) - 100.0).abs() < 1e-9);
        let joined: Vec<EdgeId> = world
            .body(floor)
            .edges()
            .filter(|e| e.lanes().count() == 2)
            .map(|e| e.id())
            .collect();
        assert!(
            joined.len() == 1 && kept.edges.contains(&joined[0]),
            "{joined:?} of {:?}",
            kept.edges
        );
        checked(&mut world, floor);
    }
}

#[test]
fn not_joined_the_sheets_keep_their_pieces_and_a_whole_one_runs_on() {
    let mut world = World::new();
    let [floor, wall] = floor_and_wall(&mut world);
    let division = world.divide_sheets(&[floor, wall], &[]).expect("two planes cross");
    let keep = those(&division, |piece| {
        piece.sheet == floor || piece.bounds[0].1 == FaceSide::Front
    });
    let kept = world.keep_pieces(&division, &keep, false).expect("nothing is joined");
    assert_eq!(kept.bodies, [floor, wall]);
    world.merge_faces_along(&kept.edges);
    assert_eq!((counts(&world, floor), counts(&world, wall)), ((1, 4, 4), (1, 4, 4)));
    assert!((area(&world, floor) - 100.0).abs() < 1e-9 && (area(&world, wall) - 50.0).abs() < 1e-9);
    checked(&mut world, floor);
    checked(&mut world, wall);
}

#[test]
fn more_than_two_faces_at_a_cut_cannot_be_joined() {
    for dropped in 0..2 {
        let mut world = World::new();
        let sheets = floor_and_wall(&mut world);
        let division = world.divide_sheets(&sheets, &[]).expect("two planes cross");
        let mut keep = vec![true; 4];
        // With all four pieces, and with three.
        keep[3] = dropped == 0;
        let error = world.keep_pieces(&division, &keep, true).expect_err("a T or a cross");
        assert!(
            matches!(&error, KnitError::NonManifold(edges) if edges.len() == 2),
            "{error:?}"
        );
    }
}

#[test]
fn both_pieces_of_one_sheet_and_none_of_the_other_are_the_sheet_again() {
    let mut world = World::new();
    let [floor, wall] = floor_and_wall(&mut world);
    let division = world.divide_sheets(&[floor, wall], &[]).expect("two planes cross");
    let kept = world
        .keep_pieces(&division, &those(&division, |piece| piece.sheet == floor), true)
        .expect("one sheet");
    assert_eq!(kept.bodies, [floor]);
    assert_eq!(world.bodies().live(), 1);
    world.merge_faces_along(&kept.edges);
    assert_eq!(counts(&world, floor), (1, 4, 4));
    checked(&mut world, floor);
}

#[test]
fn a_sheet_that_ends_inside_another_does_not_divide_it() {
    let mut world = World::new();
    let [floor, _] = floor_and_wall(&mut world);
    // Across the middle of the floor, from y = 2 to 8 only.
    let flag = polygon(
        &mut world,
        &[p(3.0, 2.0, -5.0), p(3.0, 8.0, -5.0), p(3.0, 8.0, 5.0), p(3.0, 2.0, 5.0)],
        3,
    );
    let division = world.divide_sheets(&[floor, flag], &[]).expect("two planes cross");
    let of = |sheet: BodyId| division.pieces().iter().filter(|piece| piece.sheet == sheet).count();
    assert_eq!((of(floor), of(flag)), (1, 2));
    let whole = division
        .pieces()
        .iter()
        .find(|piece| piece.sheet == floor)
        .expect("the floor");
    assert!(
        whole.bounds.is_empty(),
        "a cut with the floor on both sides bounds nothing: {whole:?}"
    );
    let keep = those(&division, |piece| piece.sheet == floor);
    let kept = world.keep_pieces(&division, &keep, true).expect("the floor alone");
    assert_eq!(kept.bodies, [floor]);
    assert_eq!(counts(&world, floor), (1, 4, 4), "the slit is gone");
    checked(&mut world, floor);
}

#[test]
fn a_solid_cuts_the_sheets_and_stays_as_it_is() {
    let mut world = World::new();
    let [floor, wall] = floor_and_wall(&mut world);
    let cube = block(&mut world, 9, p(2.0, 2.0, -2.0), p(8.0, 8.0, 2.0));
    let before = counts(&world, cube);
    let division = world.divide_sheets(&[floor, wall], &[cube]).expect("planes");
    assert_eq!(counts(&world, cube), before);
    assert_eq!(world.bodies().live(), 3, "the copy that cuts is gone");
    // Of either sheet the half on one side of the other: a frame outside the cube, a half of the square inside.
    assert_eq!(division.pieces().len(), 8);
    let inside = |piece: &SheetPiece| {
        let of_cube = |face: FaceId| world.face(face).body().id() == cube;
        piece
            .bounds
            .iter()
            .any(|&(face, side)| of_cube(face) && side == FaceSide::Behind)
    };
    assert_eq!(division.pieces().iter().filter(|piece| inside(piece)).count(), 4);
    let of_floor = those(&division, |piece| piece.sheet == floor && !inside(piece));
    let kept = world
        .keep_pieces(&division, &of_floor, true)
        .expect("the floor with a hole");
    world.merge_faces_along(&kept.edges);
    assert_eq!(counts(&world, floor), (1, 8, 8));
    assert!((area(&world, floor) - 64.0).abs() < 1e-9);
    checked(&mut world, floor);
}

#[test]
fn three_sheets_that_meet_in_a_point_make_a_corner() {
    let mut world = World::new();
    let [floor, wall] = floor_and_wall(&mut world);
    let across = polygon(
        &mut world,
        &[
            p(0.0, 5.0, -5.0),
            p(10.0, 5.0, -5.0),
            p(10.0, 5.0, 5.0),
            p(0.0, 5.0, 5.0),
        ],
        3,
    );
    let faces = [floor, wall, across].map(|sheet| only_face(&world, sheet));
    let division = world.divide_sheets(&[floor, wall, across], &[]).expect("three planes");
    assert_eq!(division.pieces().len(), 12, "four quarters each");
    // The quarters around the corner in front of the floor and the wall and behind the third sheet.
    let corner = [
        (faces[0], FaceSide::Front),
        (faces[1], FaceSide::Front),
        (faces[2], FaceSide::Behind),
    ];
    let keep = those(&division, |piece| {
        piece.bounds.iter().all(|bound| corner.contains(bound))
    });
    let kept = world.keep_pieces(&division, &keep, true).expect("a corner");
    assert_eq!(kept.bodies, [floor]);
    assert_eq!(counts(&world, floor), (3, 9, 7));
    assert!((area(&world, floor) - 75.0).abs() < 1e-9);
    checked(&mut world, floor);
}

#[test]
fn a_wall_around_a_floor_is_closed_below_by_the_disc_it_cuts_out() {
    let mut world = World::new();
    let corners = [
        p(-5.0, -5.0, 0.0),
        p(5.0, -5.0, 0.0),
        p(5.0, 5.0, 0.0),
        p(-5.0, 5.0, 0.0),
    ];
    let floor = polygon(&mut world, &corners, 1);
    let wall = tube(&mut world, 2, 2.0, -3.0, 7.0);
    let upright = only_face(&world, wall);
    let ground = only_face(&world, floor);
    let division = world.divide_sheets(&[floor, wall], &[]).expect("a circle");
    assert_eq!(division.pieces().len(), 4);
    let keep = those(&division, |piece| {
        piece.bounds == [(upright, FaceSide::Behind)] || piece.bounds == [(ground, FaceSide::Front)]
    });
    let kept = world.keep_pieces(&division, &keep, true).expect("a cup");
    assert_eq!(kept.bodies, [floor]);
    assert_eq!(counts(&world, floor), (2, 2, 0));
    assert!(
        (area(&world, floor) - (4.0 * PI + 16.0 * PI)).abs() < 1e-9,
        "{}",
        area(&world, floor)
    );
    assert_eq!(world.body(floor).kind(), BodyKind::Sheet);
    checked(&mut world, floor);
}

#[test]
fn pieces_that_meet_no_other_are_sheets_of_their_own() {
    let mut world = World::new();
    let [floor, wall] = floor_and_wall(&mut world);
    let second = polygon(
        &mut world,
        &[
            p(8.0, 0.0, -5.0),
            p(8.0, 10.0, -5.0),
            p(8.0, 10.0, 5.0),
            p(8.0, 0.0, 5.0),
        ],
        3,
    );
    let division = world
        .divide_sheets(&[floor, wall, second], &[])
        .expect("parallel walls");
    assert_eq!(division.pieces().len(), 7);
    // The two outer strips of the floor, without the one between the walls.
    let keep = those(&division, |piece| piece.sheet == floor && piece.bounds.len() == 1);
    let kept = world.keep_pieces(&division, &keep, true).expect("two strips");
    assert_eq!(kept.bodies.len(), 2);
    let names: Vec<_> = kept
        .bodies
        .iter()
        .map(|&body| world.body(body).name().clone())
        .collect();
    assert_eq!(names[0], names[1], "both are pieces of the floor");
    let mut found: Vec<f64> = kept.bodies.iter().map(|&body| area(&world, body)).collect();
    found.sort_by(f64::total_cmp);
    assert!(
        (found[0] - 20.0).abs() < 1e-9 && (found[1] - 50.0).abs() < 1e-9,
        "{found:?}"
    );
}

#[test]
fn sheets_that_do_not_meet_are_one_piece_each() {
    let mut world = World::new();
    let [floor, _] = floor_and_wall(&mut world);
    let above = polygon(
        &mut world,
        &[
            p(0.0, 0.0, 9.0),
            p(10.0, 0.0, 9.0),
            p(10.0, 10.0, 9.0),
            p(0.0, 10.0, 9.0),
        ],
        3,
    );
    let division = world.divide_sheets(&[floor, above], &[]).expect("nothing meets");
    assert!(!division.divides());
    assert_eq!(division.pieces().len(), 2);
    let kept = world
        .keep_pieces(&division, &[true, true], true)
        .expect("nothing to join");
    assert_eq!(kept.bodies, [floor, above]);
}

#[test]
#[should_panic(expected = "a sheet is cut by another sheet or a solid")]
fn one_sheet_alone_is_a_bug() {
    let mut world = World::new();
    let [floor, _] = floor_and_wall(&mut world);
    let _ = world.divide_sheets(&[floor], &[]);
}

#[test]
#[should_panic(expected = "at least one piece stays")]
fn dropping_every_piece_is_a_bug() {
    let mut world = World::new();
    let sheets = floor_and_wall(&mut world);
    let division = world.divide_sheets(&sheets, &[]).expect("two planes cross");
    let _ = world.keep_pieces(&division, &[false; 4], true);
}
