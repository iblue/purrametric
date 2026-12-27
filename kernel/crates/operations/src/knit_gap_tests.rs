//! Tests of knitting with a tolerance of its own: boundaries a gap apart joined within it and kept apart beyond it,
//! the tolerances the knit leaves, a sliver that collapses, and the survey of what a knit with a tolerance would meet.

use pm_numerics::{LINEAR_RESOLUTION, Vec3};
use pm_topology::{BodyId, World};

use crate::KnitError;
use crate::knit_tests::{checked, counts, p, polygon};
use crate::prelude::*;

/// The gap between the floor and the wall of [`floor_and_wall`], 3 · 10⁻⁴ mm: a third of a micron, as a curve drawn onto
/// an edge leaves it.
const GAP: f64 = 3e-4;

/// A tolerance that closes [`GAP`], that of the old part that knit across it.
const ACROSS: f64 = 4.1e-4;

/// A tolerance below [`GAP`].
const BELOW: f64 = 2e-4;

/// A floor of 10 by 10 in the plane z = 0 and a wall of 10 by 6 standing [`GAP`] beside its edge at x = 10.
fn floor_and_wall(world: &mut World) -> [BodyId; 2] {
    let floor = [
        p(0.0, 0.0, 0.0),
        p(10.0, 0.0, 0.0),
        p(10.0, 10.0, 0.0),
        p(0.0, 10.0, 0.0),
    ];
    let x = 10.0 + GAP;
    let wall = [p(x, 0.0, 0.0), p(x, 0.0, 6.0), p(x, 10.0, 6.0), p(x, 10.0, 0.0)];
    [polygon(world, &floor, 1), polygon(world, &wall, 2)]
}

#[test]
fn boundaries_a_gap_apart_are_joined_within_the_tolerance_and_carry_the_gap() {
    let mut world = World::new();
    let sheets = floor_and_wall(&mut world);
    assert_eq!(world.knit(&sheets, false, None), Err(KnitError::Apart(sheets[1])));
    assert_eq!(
        world.knit(&sheets, false, Some(BELOW)),
        Err(KnitError::Apart(sheets[1]))
    );

    let mut world = World::new();
    let sheets = floor_and_wall(&mut world);
    let knitted = world.knit(&sheets, false, Some(ACROSS)).expect("joined across the gap");
    assert_eq!(knitted.joined.len(), 1);
    checked(&mut world, knitted.body);
    assert_eq!(counts(&world, knitted.body), (2, 7, 6));
    // The joined edge carries the gap, within the bound of the tolerance; every other edge its own tolerance again.
    // The gap is that of the placed wall, (10 + GAP) − 10 as the floats of its points give it.
    let gap = (10.0 + GAP) - 10.0;
    let joined = world.edge(knitted.joined[0]);
    assert!(
        joined.tolerance() >= gap && joined.tolerance() <= ACROSS,
        "{}",
        joined.tolerance()
    );
    for edge in world.body(knitted.body).edges().filter(|e| e.id() != knitted.joined[0]) {
        assert_eq!(edge.tolerance(), LINEAR_RESOLUTION, "{:?}", edge.id());
    }
}

/// How far the far edge of the plate of [`floor_and_plate`] lies above the floor, 5 · 10⁻⁵ mm over a length of 10 mm:
/// a bend five times the linear resolution, far within half of [`ACROSS`], which the joined edge has during the knit.
const RISE: f64 = 5e-5;

/// The floor of [`floor_and_wall`] and a plate of 10 by 10 that goes on from its edge at x = 10, rising by `rise`.
fn floor_and_plate(world: &mut World, rise: f64) -> [BodyId; 2] {
    let floor = [
        p(0.0, 0.0, 0.0),
        p(10.0, 0.0, 0.0),
        p(10.0, 10.0, 0.0),
        p(0.0, 10.0, 0.0),
    ];
    let plate = [
        p(10.0, 0.0, 0.0),
        p(20.0, 0.0, rise),
        p(20.0, 10.0, rise),
        p(10.0, 10.0, 0.0),
    ];
    [polygon(world, &floor, 1), polygon(world, &plate, 2)]
}

#[test]
fn a_joined_edge_is_stored_as_smooth_by_its_own_tolerance_and_not_by_that_of_the_knit() {
    for (rise, tolerance, smooth) in [
        (0.0, None, true),
        (0.0, Some(ACROSS), true),
        (RISE, None, false),
        (RISE, Some(ACROSS), false),
    ] {
        let mut world = World::new();
        let sheets = floor_and_plate(&mut world, rise);
        let knitted = world.knit(&sheets, false, tolerance).expect("one common edge");
        assert_eq!(knitted.joined.len(), 1);
        let joined = world.edge(knitted.joined[0]);
        assert_eq!(
            joined.is_smooth(),
            smooth,
            "a rise of {rise}, knit within {tolerance:?}"
        );
        checked(&mut world, knitted.body);
    }
}

#[test]
fn a_boundary_edge_no_longer_than_the_tolerance_collapses() {
    // A floor whose corner at (10, 0) a sliver of 3.4 · 10⁻⁴ cuts, and the wall along its edge at x = 10: knit
    // within the tolerance, the sliver is gone and the floor a square again.
    let mut world = World::new();
    let floor = [
        p(0.0, 10.0, 0.0),
        p(0.0, 0.0, 0.0),
        p(10.0, 0.0, 0.0),
        p(10.00034, 0.00004, 0.0),
        p(10.0, 10.0, 0.0),
    ];
    let wall = [
        p(10.0, 0.0, 0.0),
        p(10.0, 0.0, 6.0),
        p(10.0, 10.0, 6.0),
        p(10.0, 10.0, 0.0),
    ];
    let sheets = [polygon(&mut world, &floor, 1), polygon(&mut world, &wall, 2)];
    let knitted = world
        .knit(&sheets, false, Some(ACROSS))
        .expect("joined across the sliver");
    checked(&mut world, knitted.body);
    assert_eq!(counts(&world, knitted.body), (2, 7, 6));
    let corner = Vec3::new(10.0, 0.0, 0.0);
    let at_corner = world
        .body(knitted.body)
        .vertices()
        .filter(|v| v.point().coincides(corner, ACROSS))
        .count();
    assert_eq!(at_corner, 1, "one vertex where the sliver was");
}

#[test]
fn the_survey_of_a_knit_with_a_tolerance_groups_what_it_would_join_and_changes_nothing() {
    let mut world = World::new();
    let sheets = floor_and_wall(&mut world);
    let before = (world.bodies().live(), world.edges().live(), world.vertices().live());
    let apart = world.knit_survey(&sheets, None).expect("the table is built");
    assert_eq!(apart.groups, vec![vec![sheets[0]], vec![sheets[1]]]);
    let within = world.knit_survey(&sheets, Some(ACROSS)).expect("the table is built");
    assert_eq!(within.groups, vec![sheets.to_vec()]);
    assert!(within.crossings.is_empty());
    assert_eq!(
        (world.bodies().live(), world.edges().live(), world.vertices().live()),
        before
    );
    assert!(
        world
            .body(sheets[0])
            .edges()
            .all(|e| e.tolerance() == LINEAR_RESOLUTION),
        "the tolerances of the world are those it had"
    );
}
