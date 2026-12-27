//! Tests of the regions sheets enclose: sheets that hang over, regions that share a wall, a solid that takes part,
//! cavities, fins, open and tangent sheets, and what a region is told about its faces.

use pm_analysis::prelude::*;
use pm_numerics::Vec3;
use pm_topology::{BodyId, BodyKind, World};

use crate::boolean_tests::block;
use crate::knit_tests::{checked, p, polygon};
use crate::prelude::*;
use crate::{EnclosedRegion, FaceSide, KnitError};

/// How far the sheets of [`sheets_around`] reach beyond the box they enclose.
const OVERHANG: f64 = 2.0;

/// Six flat sheets around the box from `lo` to `hi`, each reaching beyond it by [`OVERHANG`], named from `first`: those
/// across x, y and z in turn, the lower before the upper.
fn sheets_around(world: &mut World, lo: Vec3, hi: Vec3, first: u32) -> Vec<BodyId> {
    let o = Vec3::new(OVERHANG, OVERHANG, OVERHANG);
    let (a, b) = (lo - o, hi + o);
    let across = [
        |at: f64, a: Vec3, b: Vec3| [p(at, a.y, a.z), p(at, b.y, a.z), p(at, b.y, b.z), p(at, a.y, b.z)],
        |at: f64, a: Vec3, b: Vec3| [p(a.x, at, a.z), p(a.x, at, b.z), p(b.x, at, b.z), p(b.x, at, a.z)],
        |at: f64, a: Vec3, b: Vec3| [p(a.x, a.y, at), p(b.x, a.y, at), p(b.x, b.y, at), p(a.x, b.y, at)],
    ];
    let places = [[lo.x, hi.x], [lo.y, hi.y], [lo.z, hi.z]];
    let mut sheets = Vec::new();
    for (corners, places) in across.into_iter().zip(places) {
        for at in places {
            let n = first + sheets.len() as u32;
            sheets.push(polygon(world, &corners(at, a, b), n));
        }
    }
    sheets
}

/// The volume of `body`.
fn volume(world: &World, body: BodyId) -> f64 {
    world
        .body(body)
        .measure()
        .expect("converges")
        .mass
        .expect("a solid")
        .volume
}

/// The volumes of the solids of `regions`, ascending, each solid checked.
fn volumes(world: &mut World, regions: &[EnclosedRegion]) -> Vec<f64> {
    let mut volumes: Vec<f64> = regions
        .iter()
        .map(|region| {
            assert_eq!(world.body(region.body).kind(), BodyKind::Solid);
            checked(world, region.body);
            volume(world, region.body)
        })
        .collect();
    volumes.sort_by(f64::total_cmp);
    volumes
}

fn assert_volumes(world: &mut World, regions: &[EnclosedRegion], expected: &[f64]) {
    let found = volumes(world, regions);
    let agree = found.len() == expected.len() && found.iter().zip(expected).all(|(a, b)| (a - b).abs() < 1e-6 * b);
    assert!(agree, "{found:?} instead of {expected:?}");
}

#[test]
fn sheets_that_hang_over_enclose_the_box_between_them() {
    let mut world = World::new();
    let sheets = sheets_around(&mut world, p(0.0, 0.0, 0.0), p(10.0, 6.0, 4.0), 1);
    let faces: Vec<_> = sheets
        .iter()
        .map(|&sheet| world.body(sheet).faces().next().expect("a face").id())
        .collect();
    let regions = world.enclosed_regions(&sheets, &[]).expect("planes that cross");
    assert_volumes(&mut world, &regions, &[240.0]);
    let region = &regions[0];
    let solid = world.body(region.body);
    assert_eq!(
        (solid.faces().count(), solid.edges().count(), solid.vertices().count()),
        (6, 12, 8)
    );
    // Every sheet is a wall, the region on one side of it, and no other region lies behind one.
    let mut walls: Vec<_> = region.walls.iter().map(|&(face, _)| face).collect();
    walls.sort();
    let mut faces = faces;
    faces.sort();
    assert_eq!(walls, faces);
    assert!(region.neighbours.is_empty() && region.shared.is_empty());
    assert_eq!(region.faces.len(), 6);
    assert_eq!(world.bodies().live(), 1, "the sheets are used up");
}

#[test]
fn a_sheet_across_the_box_makes_two_regions_that_share_it() {
    let mut world = World::new();
    let mut sheets = sheets_around(&mut world, p(0.0, 0.0, 0.0), p(10.0, 6.0, 4.0), 1);
    let across = polygon(
        &mut world,
        &[
            p(3.0, -1.0, -1.0),
            p(3.0, 7.0, -1.0),
            p(3.0, 7.0, 5.0),
            p(3.0, -1.0, 5.0),
        ],
        20,
    );
    let between = world.body(across).faces().next().expect("a face").id();
    sheets.push(across);
    let regions = world.enclosed_regions(&sheets, &[]).expect("planes that cross");
    assert_volumes(&mut world, &regions, &[72.0, 168.0]);
    assert_eq!(regions[0].neighbours, [(1, between)]);
    assert_eq!(regions[1].neighbours, [(0, between)]);
    let [a, b] = [&regions[0], &regions[1]].map(|region| {
        assert_eq!(region.shared.len(), 1);
        region.shared[0]
    });
    assert_eq!(a.1, b.1, "one piece bounds both");
    assert_ne!(a.0, b.0, "each region has its own copy");
    let sides = [regions[0].faces[&a.0], regions[1].faces[&b.0]];
    assert!(sides[0].0 == between && sides[1].0 == between && sides[0].1 != sides[1].1);
}

#[test]
fn a_sheet_that_only_stands_in_the_box_is_left_out() {
    let mut world = World::new();
    let mut sheets = sheets_around(&mut world, p(0.0, 0.0, 0.0), p(10.0, 6.0, 4.0), 1);
    // It stands on the floor and ends below the ceiling and beside the walls.
    sheets.push(polygon(
        &mut world,
        &[p(3.0, 1.0, -1.0), p(3.0, 5.0, -1.0), p(3.0, 5.0, 3.0), p(3.0, 1.0, 3.0)],
        20,
    ));
    let regions = world.enclosed_regions(&sheets, &[]).expect("planes that cross");
    assert_volumes(&mut world, &regions, &[240.0]);
    let region = &regions[0];
    let edges = region.edges.clone();
    let body = region.body;
    world.merge_faces_along(&edges);
    assert_eq!(world.body(body).faces().count(), 6);
}

#[test]
fn sheets_that_leave_a_gap_enclose_nothing() {
    let mut world = World::new();
    let mut sheets = sheets_around(&mut world, p(0.0, 0.0, 0.0), p(10.0, 6.0, 4.0), 1);
    sheets.pop();
    assert!(
        world
            .enclosed_regions(&sheets, &[])
            .expect("planes that cross")
            .is_empty()
    );
    // A single flat sheet has no inside either.
    let mut world = World::new();
    let one = polygon(&mut world, &[p(0.0, 0.0, 0.0), p(1.0, 0.0, 0.0), p(0.0, 1.0, 0.0)], 1);
    assert!(world.enclosed_regions(&[one], &[]).expect("nothing crosses").is_empty());
}

#[test]
fn a_sheet_that_closes_alone_is_a_region_and_so_is_what_it_leaves_of_another() {
    // The faces of a block as a sheet, first alone and then across a wall of a larger box, which it divides in two:
    // what lies in the block, and the rest of the box.
    let mut world = World::new();
    let shell = block(&mut world, 30, p(8.0, 2.0, 1.0), p(12.0, 4.0, 3.0));
    world.body_mut(shell).set_kind(BodyKind::Sheet);
    let regions = world.enclosed_regions(&[shell], &[]).expect("a closed sheet");
    assert_volumes(&mut world, &regions, &[16.0]);

    let mut world = World::new();
    let shell = block(&mut world, 30, p(8.0, 2.0, 1.0), p(12.0, 4.0, 3.0));
    world.body_mut(shell).set_kind(BodyKind::Sheet);
    let mut sheets = sheets_around(&mut world, p(0.0, 0.0, 0.0), p(10.0, 6.0, 4.0), 1);
    sheets.push(shell);
    let regions = world.enclosed_regions(&sheets, &[]).expect("planes that cross");
    // Half of the block on either side of the wall at x = 10.
    assert_volumes(&mut world, &regions, &[8.0, 8.0, 232.0]);
}

#[test]
fn a_solid_closes_a_region_with_its_faces_and_stays_as_it_is() {
    // Four walls and a ceiling on the top of a block, which they cut into.
    let mut world = World::new();
    let ground = block(&mut world, 40, p(-20.0, -20.0, -5.0), p(20.0, 20.0, 0.0));
    let mut sheets = sheets_around(&mut world, p(0.0, 0.0, 0.0), p(10.0, 6.0, 4.0), 1);
    let floor = sheets.remove(4);
    world.remove_body(floor);
    let before = volume(&world, ground);
    let regions = world.enclosed_regions(&sheets, &[ground]).expect("planes that cross");
    assert_volumes(&mut world, &regions, &[240.0]);
    checked(&mut world, ground);
    assert_eq!(world.body(ground).faces().count(), 6);
    assert!((volume(&world, ground) - before).abs() < 1e-9 * before);
    let of_ground: Vec<_> = world.body(ground).faces().map(|face| face.id()).collect();
    let top = regions[0].walls.iter().filter(|(face, _)| of_ground.contains(face));
    assert_eq!(top.map(|&(_, side)| side).collect::<Vec<_>>(), [FaceSide::Front]);
}

#[test]
fn a_box_within_a_box_is_a_region_and_the_cavity_of_the_one_around_it() {
    let mut world = World::new();
    let mut sheets = sheets_around(&mut world, p(0.0, 0.0, 0.0), p(20.0, 20.0, 20.0), 1);
    // Its sheets hang over by less than the room there is.
    sheets.extend(sheets_around(&mut world, p(8.0, 8.0, 8.0), p(12.0, 12.0, 12.0), 10));
    let regions = world.enclosed_regions(&sheets, &[]).expect("planes that cross");
    assert_volumes(&mut world, &regions, &[64.0, 8000.0 - 64.0]);
    let mut shells: Vec<usize> = regions
        .iter()
        .map(|region| world.body(region.body).shells().count())
        .collect();
    shells.sort_unstable();
    assert_eq!(shells, [1, 2]);
    // Each borders on the other across the six inner sheets.
    assert!(
        regions
            .iter()
            .all(|region| region.neighbours.len() == 6 && region.shared.len() == 6)
    );
}

#[test]
fn two_boxes_that_share_an_edge_are_two_regions() {
    // Four boxes would lie around the edge x = y = 0; walls close two that lie opposite each other, so that the space
    // around touches itself along the edge.
    let mut world = World::new();
    let square = |world: &mut World, a: Vec3, b: Vec3, n: u32| {
        let up = Vec3::new(0.0, 0.0, 4.0);
        polygon(world, &[a, b, b + up, a + up], n)
    };
    let mut sheets = vec![
        square(&mut world, p(-5.0, 0.0, 0.0), p(5.0, 0.0, 0.0), 1),
        square(&mut world, p(0.0, -5.0, 0.0), p(0.0, 5.0, 0.0), 2),
        square(&mut world, p(5.0, 0.0, 0.0), p(5.0, 5.0, 0.0), 3),
        square(&mut world, p(5.0, 5.0, 0.0), p(0.0, 5.0, 0.0), 4),
        square(&mut world, p(-5.0, 0.0, 0.0), p(-5.0, -5.0, 0.0), 5),
        square(&mut world, p(-5.0, -5.0, 0.0), p(0.0, -5.0, 0.0), 6),
    ];
    for (n, z) in [(7, 0.0), (8, 4.0)] {
        sheets.push(polygon(
            &mut world,
            &[p(-9.0, -9.0, z), p(9.0, -9.0, z), p(9.0, 9.0, z), p(-9.0, 9.0, z)],
            n,
        ));
    }
    let regions = world
        .enclosed_regions(&sheets, &[])
        .expect("the space around bounds no solid");
    assert_volumes(&mut world, &regions, &[100.0, 100.0]);
}

#[test]
fn a_region_that_touches_itself_along_an_edge_is_refused_with_the_faces_there() {
    // Two square columns from the floor to the ceiling of a box, which share the edge x = y = 5: what is left of the
    // box around them touches itself there. The sheets x = 5 and y = 5 cross in it.
    let mut world = World::new();
    let up = Vec3::new(0.0, 0.0, 4.0);
    let mut sheets = sheets_around(&mut world, p(0.0, 0.0, 0.0), p(10.0, 10.0, 4.0), 1);
    let lines = [
        [p(5.0, 2.0, 0.0), p(5.0, 8.0, 0.0)],
        [p(2.0, 5.0, 0.0), p(8.0, 5.0, 0.0)],
        [p(2.0, 5.0, 0.0), p(2.0, 2.0, 0.0)],
        [p(2.0, 2.0, 0.0), p(5.0, 2.0, 0.0)],
        [p(8.0, 5.0, 0.0), p(8.0, 8.0, 0.0)],
        [p(8.0, 8.0, 0.0), p(5.0, 8.0, 0.0)],
    ];
    let mut names = Vec::new();
    for (n, [a, b]) in (20..).zip(lines) {
        let wall = polygon(&mut world, &[a, b, b + up, a + up], n);
        names.extend(world.body(wall).faces().map(|face| face.name().clone()));
        sheets.push(wall);
    }
    let error = world.enclosed_regions(&sheets, &[]).expect_err("no thickness");
    let KnitError::Pinched(faces) = &error else {
        panic!("{error:?}");
    };
    // The four pieces of the two sheets that cross, still in the world of the failure.
    assert_eq!(faces.len(), 4);
    assert!(faces.iter().all(|&face| names[..2].contains(world.face(face).name())));
}

#[test]
fn faces_that_touch_along_an_edge_with_a_third_are_refused() {
    // Three sheets with one edge in common, two of them on each other beside it.
    let mut world = World::new();
    let sheets = [
        polygon(
            &mut world,
            &[
                p(0.0, 0.0, 0.0),
                p(0.0, 10.0, 0.0),
                p(10.0, 10.0, 0.0),
                p(10.0, 0.0, 0.0),
            ],
            1,
        ),
        polygon(
            &mut world,
            &[p(0.0, 0.0, 0.0), p(0.0, 10.0, 0.0), p(6.0, 10.0, 0.0), p(6.0, 0.0, 0.0)],
            2,
        ),
        polygon(
            &mut world,
            &[p(0.0, 0.0, 0.0), p(0.0, 10.0, 0.0), p(0.0, 10.0, 8.0), p(0.0, 0.0, 8.0)],
            3,
        ),
    ];
    let error = world
        .enclosed_regions(&sheets, &[])
        .expect_err("which lies beside which is not told");
    assert!(
        matches!(&error, KnitError::Tangent(faces) if faces.len() == 3),
        "{error:?}"
    );
}
