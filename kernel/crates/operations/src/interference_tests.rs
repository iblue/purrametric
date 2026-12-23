//! Tests of interference detection and of the region two solids share: every case of the principle on blocks,
//! cylinders and balls, the measures against their closed forms, and the special cases (one world, the cache, the
//! broad phase, the proof that two solids are apart, the frames, the threads) against the general ones.

use std::f64::consts::PI;

use pm_geometry::{Frame, Plane};
use pm_naming::{Name, Token};
use pm_numerics::{Box3, LINEAR_RESOLUTION, MEASURE_ACCURACY, SolveError, Transform, Vec3};
use pm_oriented_geometry::prelude::*;
use pm_topology::{BodyId, World};
use pm_trace::{TraceItem, TraceLevel, monotonic_clock};

use super::*;
use crate::boolean_tests::{ball, block, column, column_on, cube};
use crate::tests::segment;
use crate::{BoolOp, Contacts, OperationsWorld, ProfileLoop};

/// An item of the solid `solid` at `motion`, checked against every other.
fn item(solid: usize, motion: Transform) -> InterferenceItem {
    InterferenceItem {
        solid,
        frame: None,
        motion,
        group: None,
    }
}

/// The place of the pair of the items `a` and `b`, both in the common frame.
fn place_of(solids: &[InterferenceSolid<'_>], a: &InterferenceItem, b: &InterferenceItem) -> PairPlace {
    PairPlace::of(solids, [a.solid, b.solid], [a.motion, b.motion], true)
}

/// The solids of `bodies`, all of `world`.
fn solids_of<'w>(world: &'w World, bodies: &[BodyId]) -> Vec<InterferenceSolid<'w>> {
    bodies.iter().map(|&body| InterferenceSolid { world, body }).collect()
}

/// The check of a part: every body of `bodies` an item at the identity.
fn part(world: &World, bodies: &[BodyId], contacts: bool) -> Vec<InterferencePair> {
    let items: Vec<InterferenceItem> = (0..bodies.len()).map(|s| item(s, Transform::IDENTITY)).collect();
    interference(
        &solids_of(world, bodies),
        &[],
        &items,
        contacts,
        &mut InterferenceCache::default(),
    )
}

/// How the bodies `a` and `b` of `world` meet, contacts included; decided without anything where they are apart.
fn meeting(world: &World, a: BodyId, b: BodyId) -> Meeting {
    match part(world, &[a, b], true).as_slice() {
        [] => Meeting::Decided {
            shared: None,
            contact: None,
        },
        [pair] => {
            assert_eq!((pair.a, pair.b), (0, 1));
            pair.meeting.clone()
        }
        more => panic!("two bodies make one pair, got {more:?}"),
    }
}

/// How far a measured centroid may lie off: the moments to the accuracy of a measurement relative to `size`, the
/// diagonal of the box of the region, divided by its volume `volume`.
fn centroid_accuracy(size: f64, volume: f64) -> f64 {
    MEASURE_ACCURACY * size * size * size * size / volume
}

/// The volume `meeting` shares, which must be `volume` with the centroid `centroid` to the accuracy of a measurement
/// relative to its box; and its contact.
fn shared(meeting: &Meeting, volume: f64, centroid: Vec3) -> (SharedVolume, Option<Contact>) {
    let Meeting::Decided {
        shared: Some(shared),
        contact,
    } = meeting
    else {
        panic!("a shared volume, got {meeting:?}")
    };
    let size = shared.bounds.diagonal();
    assert!(
        same_measure(shared.volume, volume, size, 3),
        "the volume {} against {volume}",
        shared.volume
    );
    assert!(
        shared.centroid.dist(centroid) <= centroid_accuracy(size, volume),
        "the centroid {:?} against {centroid:?}",
        shared.centroid
    );
    (shared.clone(), *contact)
}

/// The contact of a pair that shares no volume.
fn contact_only(meeting: &Meeting) -> Contact {
    match meeting {
        Meeting::Decided {
            shared: None,
            contact: Some(contact),
        } => *contact,
        other => panic!("a contact only, got {other:?}"),
    }
}

/// Whether two measures agree to the accuracy of a measurement relative to `size`, for a quantity of the power `power`
/// of a length.
fn same_measure(a: f64, b: f64, size: f64, power: i32) -> bool {
    (a - b).abs() <= MEASURE_ACCURACY * (0..power).fold(1.0, |m, _| m * size)
}

#[test]
fn solids_apart_by_more_than_their_tolerances_are_not_listed() {
    let mut world = World::new();
    let gap = 4.0 * LINEAR_RESOLUTION;
    let a = cube(&mut world);
    let b = block(
        &mut world,
        2,
        Vec3::new(10.0 + gap, 0.0, 0.0),
        Vec3::new(20.0, 10.0, 10.0),
    );
    let c = ball(&mut world, 3, Vec3::new(5.0, 5.0, 13.0 + gap), 3.0);
    assert_eq!(part(&world, &[a, b, c], true), vec![]);
}

#[test]
fn solids_touching_in_a_point_are_in_contact_in_a_point() {
    let mut world = World::new();
    let a = cube(&mut world);
    let corner = block(&mut world, 2, Vec3::new(10.0, 10.0, 10.0), Vec3::new(20.0, 20.0, 20.0));
    let on_top = ball(&mut world, 3, Vec3::new(5.0, 5.0, 13.0), 3.0);
    assert_eq!(contact_only(&meeting(&world, a, corner)), Contact::Point);
    assert_eq!(contact_only(&meeting(&world, a, on_top)), Contact::Point);
    // Without contacts asked for, a pair that only touches is not listed.
    assert_eq!(part(&world, &[a, corner], false), vec![]);
}

#[test]
fn solids_touching_along_a_curve_are_in_contact_along_it_with_its_length() {
    let mut world = World::new();
    let a = cube(&mut world);
    // Edge to edge along x = y = 10.
    let edge = block(&mut world, 2, Vec3::new(10.0, 10.0, 0.0), Vec3::new(20.0, 20.0, 10.0));
    // A cylinder lying on the top along y = 5, over the whole width of the cube.
    let axis = Frame::new(Vec3::new(-5.0, 5.0, 12.0), Vec3::X, Vec3::Y).expect("not parallel");
    let lying = column_on(&mut world, 3, axis, 2.0, 20.0);
    for b in [edge, lying] {
        let Contact::Curve { length } = contact_only(&meeting(&world, a, b)) else {
            panic!("a curve")
        };
        assert!(same_measure(length, 10.0, 10.0, 1), "{length}");
    }
}

#[test]
fn solids_touching_in_an_area_are_in_contact_in_it_with_its_area() {
    let mut world = World::new();
    let a = cube(&mut world);
    let shifted = block(&mut world, 2, Vec3::new(5.0, 5.0, 10.0), Vec3::new(15.0, 15.0, 20.0));
    let standing = column(&mut world, 3, 5.0, 5.0, 2.0, 10.0, 5.0);
    for (b, expected) in [(shifted, 25.0), (standing, 4.0 * PI)] {
        let Contact::Area { area } = contact_only(&meeting(&world, a, b)) else {
            panic!("an area")
        };
        assert!(same_measure(area, expected, 10.0, 2), "{area} against {expected}");
    }
}

#[test]
fn blocks_overlapping_in_a_box_share_its_volume_and_centroid() {
    let mut world = World::new();
    let a = cube(&mut world);
    let b = block(&mut world, 2, Vec3::new(8.0, 7.0, 6.0), Vec3::new(20.0, 20.0, 20.0));
    let (volume, contact) = shared(&meeting(&world, a, b), 24.0, Vec3::new(9.0, 8.5, 8.0));
    assert_eq!(contact, None);
    let bounds = volume.bounds.expanded(MEASURE_ACCURACY * volume.bounds.diagonal());
    assert!(bounds.contains(Vec3::new(8.0, 7.0, 6.0)) && bounds.contains(Vec3::new(10.0, 10.0, 10.0)));
    // The region is the six faces of the box both share, three of each block.
    let mut copy = world.clone();
    let region = copy.shared_region(a, b).expect("decided");
    assert_eq!(region.faces.len(), 6);
    assert_eq!(region.contacts, Contacts::default());
}

#[test]
fn a_solid_inside_another_shares_its_whole_volume() {
    let mut world = World::new();
    let a = cube(&mut world);
    let inner = block(&mut world, 2, Vec3::new(2.0, 2.0, 2.0), Vec3::new(8.0, 8.0, 8.0));
    let pebble = ball(&mut world, 3, Vec3::new(5.0, 5.0, 5.0), 2.0);
    let centre = Vec3::new(5.0, 5.0, 5.0);
    let ball_volume = 4.0 / 3.0 * PI * 8.0;
    assert_eq!(shared(&meeting(&world, a, inner), 216.0, centre).1, None);
    assert_eq!(shared(&meeting(&world, a, pebble), ball_volume, centre).1, None);
    // The other way round, the inner solid first.
    assert_eq!(shared(&meeting(&world, pebble, a), ball_volume, centre).1, None);
}

#[test]
fn two_copies_at_one_place_share_the_volume_of_either() {
    let mut world = World::new();
    let a = cube(&mut world);
    let b = cube(&mut world);
    let (_, contact) = shared(&meeting(&world, a, b), 1000.0, Vec3::new(5.0, 5.0, 5.0));
    assert_eq!(
        contact, None,
        "faces lying on each other with the same sense bound the region"
    );
    // One solid placed twice at the same place: the copy of the assembly path.
    let solids = solids_of(&world, &[a]);
    let pairs = interference(
        &solids,
        &[],
        &[item(0, Transform::IDENTITY), item(0, Transform::IDENTITY)],
        true,
        &mut InterferenceCache::default(),
    );
    shared(&pairs[0].meeting, 1000.0, Vec3::new(5.0, 5.0, 5.0));
}

#[test]
fn a_pin_pressed_into_a_hole_shares_the_ring_between_the_radii() {
    let (r, big, length) = (3.0, 3.2, 10.0);
    let mut world = World::new();
    let plate = block(&mut world, 1, Vec3::ZERO, Vec3::new(20.0, 20.0, length));
    let drill = column(&mut world, 2, 10.0, 10.0, r, -5.0, 20.0);
    let holed = world.boolean(plate, &[drill], BoolOp::Subtract).expect("a hole").bodies[0];
    let pin = column(&mut world, 3, 10.0, 10.0, big, -5.0, 20.0);
    let ring = PI * (big * big - r * r) * length;
    let (_, contact) = shared(&meeting(&world, holed, pin), ring, Vec3::new(10.0, 10.0, length / 2.0));
    assert_eq!(
        contact, None,
        "the circles where the pin leaves the plate bound the region"
    );
}

#[test]
fn cylinders_crossing_at_right_angles_share_the_solid_of_their_two_curved_walls() {
    let r = 10.0;
    let mut world = World::new();
    let upright = column(&mut world, 1, 0.0, 0.0, r, -2.0 * r, 4.0 * r);
    let across = Frame::new(Vec3::new(-2.0 * r, 0.0, 0.0), Vec3::X, Vec3::Y).expect("not parallel");
    let lying = column_on(&mut world, 2, across, r, 4.0 * r);
    // The solid both cylinders bound: 16/3 · r³, centred where their axes cross.
    let steinmetz = 16.0 / 3.0 * r * r * r;
    let (shared, contact) = shared(&meeting(&world, upright, lying), steinmetz, Vec3::ZERO);
    assert_eq!(contact, None, "the walls cross along curves that bound the region");
    let reach = Vec3::new(r, r, r);
    assert!(
        shared.bounds.min.dist(-reach) <= LINEAR_RESOLUTION && shared.bounds.max.dist(reach) <= LINEAR_RESOLUTION,
        "the region fills the cube of the radius about the crossing: {:?}",
        shared.bounds
    );
}

#[test]
fn an_overlap_and_a_contact_of_one_pair_are_both_reported() {
    // An ell: [0, 10] × [0, 10] and [0, 20] × [10, 20], 10 high. The block [10, 14] × [5, 15] overlaps its upper arm
    // in 4 × 5 and lies on the side x = 10 of its lower arm over 5 × 10.
    let mut world = World::new();
    let whole = block(&mut world, 1, Vec3::ZERO, Vec3::new(20.0, 20.0, 10.0));
    let quarter = block(&mut world, 2, Vec3::new(10.0, -10.0, -5.0), Vec3::new(30.0, 10.0, 15.0));
    let ell = world
        .boolean(whole, &[quarter], BoolOp::Subtract)
        .expect("an ell")
        .bodies[0];
    let b = block(&mut world, 3, Vec3::new(10.0, 5.0, 0.0), Vec3::new(14.0, 15.0, 10.0));
    let (_, contact) = shared(&meeting(&world, ell, b), 200.0, Vec3::new(12.0, 12.5, 5.0));
    let Some(Contact::Area { area }) = contact else {
        panic!("an area beside the overlap, got {contact:?}")
    };
    assert!(same_measure(area, 50.0, 20.0, 2), "{area}");
}

/// What two blocks stacked at an offset make.
#[derive(Clone, Copy, Debug)]
enum Stacked {
    Contact,
    Apart,
    Overlap,
}

#[test]
fn a_gap_or_a_penetration_within_the_tolerances_is_a_contact_and_beyond_them_apart_or_interference() {
    let tol = LINEAR_RESOLUTION;
    let cases = [
        (0.5 * tol, Stacked::Contact),
        (-0.5 * tol, Stacked::Contact),
        (4.0 * tol, Stacked::Apart),
        (-4.0 * tol, Stacked::Overlap),
    ];
    for (offset, expected) in cases {
        let mut world = World::new();
        let a = cube(&mut world);
        let b = block(
            &mut world,
            2,
            Vec3::new(0.0, 0.0, 10.0 + offset),
            Vec3::new(10.0, 10.0, 20.0),
        );
        let found = meeting(&world, a, b);
        match expected {
            Stacked::Contact => {
                let Contact::Area { area } = contact_only(&found) else {
                    panic!("an area at {offset}")
                };
                assert!((area - 100.0).abs() <= 100.0 * tol, "{area} at {offset}");
            }
            Stacked::Apart => assert_eq!(
                found,
                Meeting::Decided {
                    shared: None,
                    contact: None
                },
                "at {offset}"
            ),
            Stacked::Overlap => {
                shared(&found, -offset * 100.0, Vec3::new(5.0, 5.0, 10.0 + offset / 2.0));
            }
        }
    }
}

#[test]
fn an_intersection_of_two_regions_touching_in_an_edge_is_decided_with_its_volume() {
    // The ell [0, 10] × [0, 10] ∪ [0, 20] × [10, 20] and the ell [5, 15] × [5, 10] ∪ [10, 15] × [5, 15] share the
    // squares [5, 10]² and [10, 15]², which touch along x = y = 10: no manifold body holds them.
    let mut world = World::new();
    let whole = block(&mut world, 1, Vec3::ZERO, Vec3::new(20.0, 20.0, 10.0));
    let quarter = block(&mut world, 2, Vec3::new(10.0, -10.0, -5.0), Vec3::new(30.0, 10.0, 15.0));
    let a = world
        .boolean(whole, &[quarter], BoolOp::Subtract)
        .expect("an ell")
        .bodies[0];
    let square = block(&mut world, 3, Vec3::new(5.0, 5.0, 0.0), Vec3::new(15.0, 15.0, 10.0));
    let corner = block(&mut world, 4, Vec3::new(0.0, 10.0, -5.0), Vec3::new(10.0, 20.0, 15.0));
    let b = world
        .boolean(square, &[corner], BoolOp::Subtract)
        .expect("an ell")
        .bodies[0];
    shared(&meeting(&world, a, b), 500.0, Vec3::new(10.0, 10.0, 5.0));
}

#[test]
fn a_classification_that_fails_leaves_the_pair_undecided_with_its_objects() {
    let mut world = World::new();
    let a = cube(&mut world);
    let b = block(&mut world, 2, Vec3::new(5.0, 5.0, 5.0), Vec3::new(15.0, 15.0, 15.0));
    let top = world.body(b).faces().last().expect("faces").id();
    world.remove_face(top);
    let Meeting::Undecided(Undecided::Classification { error, objects, .. }) = meeting(&world, a, b) else {
        panic!("undecided")
    };
    assert_eq!(error, BooleanError::OpenOperand(b));
    assert_eq!(objects, vec![world.body(b).name().clone()]);
}

#[test]
fn items_of_one_group_are_not_checked_against_each_other() {
    let mut world = World::new();
    let a = cube(&mut world);
    let solids = solids_of(&world, &[a]);
    let shift = |x: f64| Transform::from_translation(Vec3::X * x);
    let grouped = |solid, motion, group| InterferenceItem {
        group,
        ..item(solid, motion)
    };
    let items = [
        grouped(0, shift(0.0), Some(7)),
        grouped(0, shift(5.0), Some(7)),
        grouped(0, shift(9.0), None),
    ];
    let pairs = interference(&solids, &[], &items, false, &mut InterferenceCache::default());
    let found: Vec<(usize, usize)> = pairs.iter().map(|p| (p.a, p.b)).collect();
    assert_eq!(found, vec![(0, 2), (1, 2)]);
}

/// Blocks, a cylinder and a ball, each in a world of its own, and six items of them placed into a common frame:
///
/// | Item | Solid | Placed |
/// |---|---|---|
/// | 0 | the cube [0, 10]³ | where it is |
/// | 1 | the block [0, 12] × [0, 13] × [0, 14] | at [8, 20] × [7, 20] × [6, 20]: shares 2 × 3 × 4 with item 0 |
/// | 2 | a cylinder of radius 2.5 and length 8 about z | tilted by 0.3 about y, its centre at (15, 14, 13): in item 1 |
/// | 3 | a ball of radius 3 | its centre at (5, 5, 13): on the top of item 0 |
/// | 4 | the block [0, 3]³ | at (30, 0, 0): apart from all |
/// | 5 | the cube again | mirrored in x = 10: on the side of item 0, sharing 10 × 3 × 4 with item 1 |
fn scene() -> (Vec<World>, Vec<BodyId>, Vec<InterferenceItem>) {
    let mut worlds = Vec::new();
    let mut bodies = Vec::new();
    let mut make = |f: &dyn Fn(&mut World) -> BodyId| {
        let mut world = World::new();
        bodies.push(f(&mut world));
        worlds.push(world);
    };
    make(&|w| cube(w));
    make(&|w| block(w, 2, Vec3::ZERO, Vec3::new(12.0, 13.0, 14.0)));
    make(&|w| column(w, 3, 0.0, 0.0, 2.5, -4.0, 8.0));
    make(&|w| ball(w, 4, Vec3::ZERO, 3.0));
    make(&|w| block(w, 5, Vec3::ZERO, Vec3::new(3.0, 3.0, 3.0)));
    let shift = |x: f64, y: f64, z: f64| Transform::from_translation(Vec3::new(x, y, z));
    let items = vec![
        item(0, Transform::IDENTITY),
        item(1, shift(8.0, 7.0, 6.0)),
        item(2, Transform::from_rotation(Vec3::Y, 0.3).then(&shift(15.0, 14.0, 13.0))),
        item(3, shift(5.0, 5.0, 13.0)),
        item(4, shift(30.0, 0.0, 0.0)),
        item(0, Transform::from_reflection(Vec3::X * 10.0, Vec3::X)),
    ];
    (worlds, bodies, items)
}

/// The solids of the scene.
fn scene_solids<'w>(worlds: &'w [World], bodies: &[BodyId]) -> Vec<InterferenceSolid<'w>> {
    worlds
        .iter()
        .zip(bodies)
        .map(|(world, &body)| InterferenceSolid { world, body })
        .collect()
}

#[test]
fn the_scene_has_the_pairs_its_solids_make() {
    let (worlds, bodies, items) = scene();
    let solids = scene_solids(&worlds, &bodies);
    let pairs = interference(&solids, &[], &items, true, &mut InterferenceCache::default());
    let found: Vec<(usize, usize)> = pairs.iter().map(|p| (p.a, p.b)).collect();
    assert_eq!(found, vec![(0, 1), (0, 3), (0, 5), (1, 2), (1, 5)]);
    assert_eq!(shared(&pairs[0].meeting, 24.0, Vec3::new(9.0, 8.5, 8.0)).1, None);
    assert_eq!(contact_only(&pairs[1].meeting), Contact::Point);
    let Contact::Area { area } = contact_only(&pairs[2].meeting) else {
        panic!("an area")
    };
    assert!(same_measure(area, 100.0, 20.0, 2), "{area}");
    let column = PI * 2.5 * 2.5 * 8.0;
    assert_eq!(shared(&pairs[3].meeting, column, Vec3::new(15.0, 14.0, 13.0)).1, None);
    assert_eq!(shared(&pairs[4].meeting, 120.0, Vec3::new(15.0, 8.5, 8.0)).1, None);
}

#[test]
fn the_part_path_and_the_assembly_path_agree() {
    // The same two blocks: in one world at the identity, and in two worlds placed by motions.
    let mut world = World::new();
    let a = cube(&mut world);
    let b = block(&mut world, 2, Vec3::new(8.0, 7.0, 6.0), Vec3::new(20.0, 20.0, 20.0));
    let in_part = part(&world, &[a, b], true);
    let mut first = World::new();
    let one = block(&mut first, 1, Vec3::new(-5.0, -5.0, -5.0), Vec3::new(5.0, 5.0, 5.0));
    let mut second = World::new();
    let other = block(&mut second, 2, Vec3::ZERO, Vec3::new(13.0, 12.0, 14.0));
    // A quarter turn about z carries [0, 13] × [0, 12] to [−12, 0] × [0, 13], the shift to [8, 20] × [7, 20].
    let turn = Transform::from_rotation(Vec3::Z, PI / 2.0);
    let solids = [
        InterferenceSolid {
            world: &first,
            body: one,
        },
        InterferenceSolid {
            world: &second,
            body: other,
        },
    ];
    let placed = [
        item(0, Transform::from_translation(Vec3::new(5.0, 5.0, 5.0))),
        item(1, turn.then(&Transform::from_translation(Vec3::new(20.0, 7.0, 6.0)))),
    ];
    let in_assembly = interference(&solids, &[], &placed, true, &mut InterferenceCache::default());
    let (x, _) = shared(&in_part[0].meeting, 24.0, Vec3::new(9.0, 8.5, 8.0));
    let (y, _) = shared(&in_assembly[0].meeting, 24.0, Vec3::new(9.0, 8.5, 8.0));
    let size = x.bounds.diagonal();
    assert!(same_measure(x.volume, y.volume, size, 3));
    assert!(x.centroid.dist(y.centroid) <= centroid_accuracy(size, x.volume));
}

#[test]
fn a_cached_pair_is_the_pair_recomputed_and_only_for_the_same_worlds_bodies_and_motion() {
    let (worlds, bodies, items) = scene();
    let solids = scene_solids(&worlds, &bodies);
    let mut cache = InterferenceCache::default();
    let fresh = interference(&solids, &[], &items, true, &mut cache);
    assert_eq!(interference(&solids, &[], &items, true, &mut cache), fresh);
    // The cache answers: a result put in the place of each listed one comes back. The pairs the broad phase leaves
    // that are apart stand in the cache too, and stay apart.
    let marked = Meeting::Undecided(Undecided::Measure(SolveError::NotConverged));
    let apart = Meeting::Decided {
        shared: None,
        contact: None,
    };
    for entries in cache.entries.values_mut() {
        for entry in entries.iter_mut().filter(|entry| entry.meeting != apart) {
            entry.meeting = marked.clone();
        }
    }
    let answered = interference(&solids, &[], &items, true, &mut cache);
    assert_eq!(answered.len(), fresh.len());
    assert!(answered.iter().all(|p| p.meeting == marked));
    // The ball moved: its pairs are computed again, the others answered.
    let mut moved = items.clone();
    moved[3].motion = Transform::from_translation(Vec3::new(5.0, 5.0, 12.0));
    for pair in interference(&solids, &[], &moved, true, &mut cache) {
        assert_eq!(pair.meeting != marked, pair.a == 3 || pair.b == 3, "{pair:?}");
    }
    // A changed world is another version: the pairs of its solid are computed again, the others answered.
    let mut changed = worlds.clone();
    let _ = block(
        &mut changed[1],
        9,
        Vec3::new(100.0, 0.0, 0.0),
        Vec3::new(101.0, 1.0, 1.0),
    );
    let solids = scene_solids(&changed, &bodies);
    for pair in interference(&solids, &[], &moved, true, &mut cache) {
        let recomputed = pair.a == 1 || pair.b == 1 || pair.a == 3 || pair.b == 3;
        assert_eq!(pair.meeting != marked, recomputed, "{pair:?}");
    }
    // Without contacts, another key: computed again.
    let without = interference(&solids, &[], &moved, false, &mut cache);
    assert!(without.iter().all(|p| p.meeting != marked));
}

#[test]
fn the_broad_phase_drops_only_pairs_that_are_apart() {
    let (worlds, bodies, items) = scene();
    let solids = scene_solids(&worlds, &bodies);
    let listed = interference(&solids, &[], &items, true, &mut InterferenceCache::default());
    for a in 0..items.len() {
        for b in a + 1..items.len() {
            let place = place_of(&solids, &items[a], &items[b]);
            let met = classify_and_measure(&solids, &place, None);
            match listed.iter().find(|p| (p.a, p.b) == (a, b)) {
                Some(pair) => assert_eq!(pair.meeting, met.moved(&items[[a, b][place.base]].motion)),
                None => assert_eq!(
                    met,
                    Meeting::Decided {
                        shared: None,
                        contact: None
                    },
                    "({a}, {b})"
                ),
            }
        }
    }
}

#[test]
fn a_common_rigid_motion_changes_no_measure() {
    let (worlds, bodies, items) = scene();
    let solids = scene_solids(&worlds, &bodies);
    let before = interference(&solids, &[], &items, true, &mut InterferenceCache::default());
    let pairs_of = |pairs: &[InterferencePair]| -> Vec<(usize, usize)> { pairs.iter().map(|p| (p.a, p.b)).collect() };
    let commons = [
        Transform::from_rotation_about(Vec3::new(1.0, -2.0, 3.0), Vec3::new(0.6, 0.0, 0.8), 1.1),
        Transform::from_reflection(Vec3::new(0.0, 4.0, 0.0), Vec3::new(0.0, 0.6, 0.8)),
        Transform::from_rotation(Vec3::X, 2.5).then(&Transform::from_translation(Vec3::new(-40.0, 17.0, 9.0))),
    ];
    for common in commons {
        let moved: Vec<InterferenceItem> = items.iter().map(|i| item(i.solid, i.motion.then(&common))).collect();
        let after = interference(&solids, &[], &moved, true, &mut InterferenceCache::default());
        assert_eq!(pairs_of(&after), pairs_of(&before));
        for (x, y) in before.iter().zip(&after) {
            let (Meeting::Decided { shared: s, contact: c }, Meeting::Decided { shared: t, contact: d }) =
                (&x.meeting, &y.meeting)
            else {
                panic!("decided, got {x:?} and {y:?}")
            };
            match (s, t) {
                (Some(s), Some(t)) => {
                    let size = s.bounds.diagonal();
                    assert!(
                        same_measure(s.volume, t.volume, size, 3),
                        "{} against {}",
                        s.volume,
                        t.volume
                    );
                    let off = common.apply_point(s.centroid).dist(t.centroid);
                    assert!(off <= centroid_accuracy(size, s.volume), "{off}");
                }
                (None, None) => {}
                other => panic!("a shared volume on both or neither, got {other:?}"),
            }
            match (c, d) {
                (Some(Contact::Area { area: p }), Some(Contact::Area { area: q })) => {
                    assert!(same_measure(*p, *q, 20.0, 2), "{p} against {q}")
                }
                (Some(Contact::Curve { length: p }), Some(Contact::Curve { length: q })) => {
                    assert!(same_measure(*p, *q, 20.0, 1), "{p} against {q}")
                }
                (Some(Contact::Point), Some(Contact::Point)) | (None, None) => {}
                other => panic!("the same kind of contact, got {other:?}"),
            }
        }
    }
}

#[test]
fn the_order_of_the_items_changes_no_pair() {
    let (worlds, bodies, items) = scene();
    let solids = scene_solids(&worlds, &bodies);
    let forward = interference(&solids, &[], &items, true, &mut InterferenceCache::default());
    let reversed: Vec<InterferenceItem> = items.iter().rev().copied().collect();
    let backward = interference(&solids, &[], &reversed, true, &mut InterferenceCache::default());
    let last = items.len() - 1;
    let mut back: Vec<(usize, usize)> = backward.iter().map(|p| (last - p.b, last - p.a)).collect();
    back.sort_unstable();
    let fore: Vec<(usize, usize)> = forward.iter().map(|p| (p.a, p.b)).collect();
    assert_eq!(fore, back);
}

#[test]
fn the_pairs_computed_in_parallel_are_those_computed_one_after_the_other() {
    let (worlds, bodies, items) = scene();
    let solids = scene_solids(&worlds, &bodies);
    let parallel = interference(&solids, &[], &items, true, &mut InterferenceCache::default());
    let sequential: Vec<Meeting> = parallel
        .iter()
        .map(|p| {
            let place = place_of(&solids, &items[p.a], &items[p.b]);
            classify_and_measure(&solids, &place, None).moved(&items[[p.a, p.b][place.base]].motion)
        })
        .collect();
    assert_eq!(parallel.into_iter().map(|p| p.meeting).collect::<Vec<_>>(), sequential);
}

#[test]
fn the_region_of_a_pair_lies_where_the_check_measured_it() {
    let (worlds, bodies, items) = scene();
    let solids = scene_solids(&worlds, &bodies);
    let pairs = interference(&solids, &[], &items, true, &mut InterferenceCache::default());
    let (volume, _) = shared(&pairs[4].meeting, 120.0, Vec3::new(15.0, 8.5, 8.0));
    let (a, b) = (items[1], items[5]);
    let region = pair_region(&solids, &[], &[a, b]).expect("decided");
    assert_eq!(region.region.faces.len(), 6);
    let bounds = volume.bounds.expanded(MEASURE_ACCURACY * volume.bounds.diagonal());
    for &f in &region.region.faces {
        let moved: Box3 = region.world.face(f).space_box().transformed(&region.motion);
        assert!(
            bounds.contains(moved.min) && bounds.contains(moved.max),
            "{moved:?} outside {bounds:?}"
        );
    }
}

/// How often a check of `items` in `frames` with contacts asked the boolean to classify a pair, and its pairs.
fn classified_pairs(
    solids: &[InterferenceSolid<'_>],
    frames: &[InterferenceFrame],
    items: &[InterferenceItem],
) -> (usize, Vec<InterferencePair>) {
    let (pairs, record) = Trace::record(TraceLevel::Spans, "Check 1".to_string(), monotonic_clock, || {
        interference(solids, frames, items, true, &mut InterferenceCache::default())
    });
    let classified = record
        .expect("recorded")
        .entries
        .iter()
        .filter(|entry| matches!(entry.item, TraceItem::Begin(Span::SharedRegion)))
        .count();
    (classified, pairs)
}

/// A motion that no pose of a test shares: turned about an oblique axis and shifted.
fn oblique(angle: f64, shift: Vec3) -> Transform {
    Transform::from_rotation(Vec3::new(0.36, 0.48, 0.8), angle).then(&Transform::from_translation(shift))
}

#[test]
fn what_the_enclosures_prove_apart_the_classification_finds_apart() {
    let mut world = World::new();
    let plate = block(&mut world, 1, Vec3::new(-20.0, -20.0, 0.0), Vec3::new(20.0, 20.0, 5.0));
    let bore = column(&mut world, 2, 0.0, 0.0, 5.0, -1.0, 7.0);
    let plate = world.boolean(plate, &[bore], BoolOp::Subtract).expect("a hole").bodies[0];
    let housing = ball(&mut world, 3, Vec3::ZERO, 30.0);
    let hollow = ball(&mut world, 4, Vec3::ZERO, 28.0);
    let housing = world
        .boolean(housing, &[hollow], BoolOp::Subtract)
        .expect("a cavity")
        .bodies[0];
    let pin = column(&mut world, 5, 0.0, 0.0, 1.0, -3.0, 8.0);
    let small = ball(&mut world, 6, Vec3::ZERO, 1.0);
    let solids = solids_of(&world, &[plate, housing, pin, small]);
    let enclosed = Enclosed::new(&solids);
    let at = |x: f64, y: f64, z: f64| Transform::from_translation(Vec3::new(x, y, z));
    let [plate, housing, pin, small] = [0, 1, 2, 3];
    let still = Transform::IDENTITY;
    // Per pair, the second moved: how the two meet, and whether the enclosures prove that they are apart.
    let near = 4.0 * LINEAR_RESOLUTION;
    let cases = [
        // The pin in the hole with a gap of 4 all around, although the box of the plate's top holds its section.
        (plate, pin, still, true, true),
        // Against the wall of the hole, through it, and beside the plate.
        (plate, pin, at(4.0, 0.0, 0.0), false, false),
        (plate, pin, at(5.0, 0.0, 0.0), false, false),
        (plate, pin, at(30.0, 0.0, 0.0), true, true),
        // A gap within which the proof gives up: apart by the classification alone.
        (plate, pin, at(4.0 - near, 0.0, 0.0), true, false),
        // In the cavity of the housing; in its wall, where the boundaries do not meet either; and outside.
        (housing, small, at(3.0, 4.0, 12.0), true, true),
        (housing, small, at(0.0, 0.0, 29.0), false, false),
        (housing, small, at(0.0, 0.0, 40.0), true, true),
        // The housing around the plate: the outer solid asks and is asked.
        (plate, housing, still, false, false),
        (pin, housing, still, true, true),
        // Tangent to the plate's top, and lifted off it.
        (plate, small, at(10.0, 10.0, 6.0), false, false),
        (plate, small, at(10.0, 10.0, 6.1), true, true),
        // A solid against its own copy: at one place, and beside each other.
        (small, small, still, false, false),
        (small, small, at(2.5, 0.0, 0.0), true, true),
    ];
    for (a, b, moved, apart, proven) in cases {
        for common in [still, oblique(0.9, Vec3::new(3.0, -70.0, 11.0))] {
            for flip in [false, true] {
                let mut pair = [item(a, common), item(b, moved.then(&common))];
                if flip {
                    pair.reverse();
                }
                let place = place_of(&solids, &pair[0], &pair[1]);
                let met = classify_and_measure(&solids, &place, None);
                let nowhere = Meeting::Decided {
                    shared: None,
                    contact: None,
                };
                let case = format!("{a} and {b} at {moved:?}, flipped {flip}");
                assert_eq!(met == nowhere, apart, "{case}: {met:?}");
                assert_eq!(enclosed.compare(&place) == Proof::Apart, proven, "{case}");
                assert_eq!(meet(&enclosed, &place), met, "{case}");
            }
        }
    }
}

#[test]
fn an_open_solid_is_not_proven_apart_but_undecided_by_its_classification() {
    // The boxes of the two bodies meet, and nothing of them does: the open one is still reported.
    let mut world = World::new();
    let a = cube(&mut world);
    let corner = block(&mut world, 2, Vec3::new(9.0, 9.0, 9.0), Vec3::new(20.0, 20.0, 20.0));
    let top = world.body(corner).faces().last().expect("faces").id();
    world.remove_face(top);
    let solids = solids_of(&world, &[a, corner]);
    let turned = oblique(0.4, Vec3::new(6.0, 0.0, 1.0));
    let items = [item(0, Transform::IDENTITY), item(1, turned)];
    assert_eq!(
        Enclosed::new(&solids).compare(&place_of(&solids, &items[0], &items[1])),
        Proof::Nothing
    );
    assert!(matches!(
        classify_and_measure(&solids, &place_of(&solids, &items[0], &items[1]), None),
        Meeting::Undecided(Undecided::Classification {
            error: BooleanError::OpenOperand(_),
            ..
        })
    ));
}

#[test]
fn only_solids_whose_boundaries_come_near_each_other_are_classified() {
    // A hollow ball full of small ones in a cubic lattice, all apart: the box of the housing's wall holds them all, and
    // no pair is worth a boolean. One of them grown into the wall is.
    let mut world = World::new();
    let housing = ball(&mut world, 1, Vec3::ZERO, 30.0);
    let hollow = ball(&mut world, 2, Vec3::ZERO, 28.0);
    let housing = world
        .boolean(housing, &[hollow], BoolOp::Subtract)
        .expect("a cavity")
        .bodies[0];
    let small = ball(&mut world, 3, Vec3::ZERO, 2.0);
    let solids = solids_of(&world, &[housing, small]);
    let mut items = vec![item(0, Transform::IDENTITY)];
    let steps = [-2.0, -1.0, 0.0, 1.0, 2.0];
    for x in steps {
        for y in steps {
            for z in steps {
                items.push(item(1, Transform::from_translation(Vec3::new(x, y, z) * 5.0)));
            }
        }
    }
    assert_eq!(classified_pairs(&solids, &[], &items), (0, vec![]));
    items.push(item(1, Transform::from_translation(Vec3::X * 27.0)));
    let (classified, pairs) = classified_pairs(&solids, &[], &items);
    assert_eq!(classified, 1);
    assert_eq!(
        pairs.iter().map(|p| (p.a, p.b)).collect::<Vec<_>>(),
        vec![(0, items.len() - 1)]
    );
}

#[test]
fn the_pairs_inside_a_frame_are_decided_once_for_all_its_places() {
    let (worlds, bodies, scene) = scene();
    let solids = scene_solids(&worlds, &bodies);
    let (alone, inside) = classified_pairs(&solids, &[], &scene);
    assert_eq!((alone, inside.len()), (5, 5), "every pair of the scene meets");
    // The scene in a frame of its own, placed within another at three oblique places far from each other: no two of
    // its items have the same motion, bit for bit, relative to each other through the common frame.
    let places = [0.3, 1.7, 2.9].map(|angle| oblique(angle, Vec3::new(500.0 * angle, 0.0, 0.0)));
    let inner = oblique(-1.1, Vec3::new(3.0, 1.0, -2.0));
    let mut frames = Vec::new();
    let mut framed = Vec::new();
    let mut flat = Vec::new();
    for place in places {
        frames.push(InterferenceFrame {
            within: None,
            motion: place,
        });
        frames.push(InterferenceFrame {
            within: Some(frames.len() - 1),
            motion: inner,
        });
        for i in &scene {
            framed.push(InterferenceItem {
                frame: Some(frames.len() - 1),
                ..*i
            });
            flat.push(item(i.solid, i.motion.then(&inner.then(&place))));
        }
    }
    let (once, pairs) = classified_pairs(&solids, &frames, &framed);
    let (each, general) = classified_pairs(&solids, &[], &flat);
    assert_eq!(once, alone, "what one place decides holds at every place");
    assert_eq!(each, places.len() * alone);
    assert_eq!(pairs.len(), general.len());
    for (x, y) in pairs.iter().zip(&general) {
        assert_eq!((x.a, x.b), (y.a, y.b));
        let of_scene = &inside[pairs.iter().position(|p| std::ptr::eq(p, x)).expect("one of them") % inside.len()];
        let motion = inner.then(&places[x.a / scene.len()]);
        match (&x.meeting, &y.meeting, &of_scene.meeting) {
            (
                Meeting::Decided { shared: Some(s), .. },
                Meeting::Decided { shared: Some(t), .. },
                Meeting::Decided { shared: Some(u), .. },
            ) => {
                let size = u.bounds.diagonal();
                assert_eq!(s.volume, u.volume, "the same pair, bit for bit");
                assert!(same_measure(s.volume, t.volume, size, 3));
                let accuracy = centroid_accuracy(size, s.volume);
                assert!(s.centroid.dist(motion.apply_point(u.centroid)) <= accuracy);
                assert!(s.centroid.dist(t.centroid) <= accuracy);
            }
            (x, y, _) => assert_eq!(
                std::mem::discriminant(&contact_only(x)),
                std::mem::discriminant(&contact_only(y))
            ),
        }
    }
}

#[test]
fn two_items_in_frames_of_different_depth_meet_by_their_motions_up_to_the_common_one() {
    let (outer, inner) = (oblique(0.7, Vec3::X * 9.0), oblique(-0.2, Vec3::Y * 4.0));
    let frame = |within, motion| InterferenceFrame { within, motion };
    let frames = [frame(None, outer), frame(Some(0), inner), frame(None, inner)];
    let within = |frame| InterferenceItem {
        frame,
        ..item(0, Transform::from_translation(Vec3::Z))
    };
    let items = [within(Some(1)), within(Some(0)), within(Some(2)), within(None)];
    let placed = Placed::new(&frames, &items);
    let own = items[0].motion;
    assert_eq!(placed.relative(0, 1), [own.then(&inner), own]);
    assert_eq!(placed.relative(1, 0), [own, own.then(&inner)]);
    assert_eq!(placed.relative(0, 2), [own.then(&inner).then(&outer), own.then(&inner)]);
    assert_eq!(placed.relative(1, 3), [own.then(&outer), own]);
    assert_eq!(placed.relative(2, 2), [own, own]);
}

#[test]
#[should_panic(expected = "placed in one before it")]
fn a_frame_is_placed_in_one_before_it() {
    let mut world = World::new();
    let a = cube(&mut world);
    let solids = solids_of(&world, &[a]);
    let frame = InterferenceFrame {
        within: Some(0),
        motion: Transform::IDENTITY,
    };
    let items = [item(0, Transform::IDENTITY)];
    interference(&solids, &[frame], &items, false, &mut InterferenceCache::default());
}

#[test]
#[should_panic(expected = "rigid motion")]
fn an_item_is_placed_by_a_rigid_motion() {
    let mut world = World::new();
    let a = cube(&mut world);
    let solids = solids_of(&world, &[a]);
    interference(
        &solids,
        &[],
        &[item(0, Transform::from_scale(2.0))],
        false,
        &mut InterferenceCache::default(),
    );
}

#[test]
#[should_panic(expected = "only solids")]
fn a_sheet_is_no_solid_of_a_check() {
    let mut world = World::new();
    let c = [Vec3::ZERO, Vec3::X, Vec3::new(1.0, 1.0, 0.0), Vec3::Y];
    let loops = [ProfileLoop {
        segments: (0..4).map(|i| segment(c[i], c[(i + 1) % 4], i as u32 + 1)).collect(),
        corners: c.to_vec(),
    }];
    let plane = Plane::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel"));
    let (region, body) = (
        Name::numbered(None, Token::Region, 1),
        Name::numbered(None, Token::Body, 1),
    );
    let sheet = world.planar_sheet(plane, &loops, region, body).expect("a sheet");
    let solids = solids_of(&world, &[sheet]);
    interference(
        &solids,
        &[],
        &[item(0, Transform::IDENTITY)],
        false,
        &mut InterferenceCache::default(),
    );
}
