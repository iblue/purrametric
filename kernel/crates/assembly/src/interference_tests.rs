//! The tests of interference detection over the occurrences of an assembly: the solids it takes, the pairs it skips,
//! the region of a pair, and its cost on an assembly of a realistic size.

use std::time::Instant;

use pm_features::{BasePlane, CopyOf, ReferenceError};
use pm_naming::Name;
use pm_numerics::{MEASURE_ACCURACY, Transform, Vec3};
use pm_operations::{Contact, InterferenceCache, Meeting, SharedVolume};
use pm_oriented_geometry::prelude::*;
use pm_trace::{Span, Trace, TraceItem, TraceLevel, monotonic_clock};

use super::*;
use crate::tests::{block, canonical, insert, part_of, turned};
use crate::{ComponentSettings, Incoming, MirrorPlane, Pose};

/// The size of the blocks of the tests, in mm: 20 along x, 10 along y, 5 high.
const BLOCK: [f64; 3] = [20.0, 10.0, 5.0];

/// How far the second of two overlapping blocks stands along x from the first, in mm: they share 8 × 10 × 5 mm³.
const SHIFT: f64 = 12.0;

/// The volume two blocks at `SHIFT` share, in mm³.
const SHARED: f64 = (BLOCK[0] - SHIFT) * BLOCK[1] * BLOCK[2];

/// A block of the size `BLOCK`.
fn plain_block() -> pm_features::Part {
    block(BLOCK[0], BLOCK[1], BLOCK[2])
}

/// A block of the size `BLOCK` placed with its origin at `at`.
fn block_at(document: &mut AssemblyDocument, at: Vec3) -> Name {
    insert(document, plain_block(), "Block", Pose::translation(at))
}

/// The check of every occurrence of `document` with `options` and a new cache.
fn check(document: &AssemblyDocument, options: InterferenceOptions) -> AssemblyInterference {
    document
        .interference(&[], options, &mut InterferenceCache::default())
        .expect("every occurrence resolves")
}

/// The volume a pair shares, which it must.
fn shared(pair: &OccurrencePair) -> &SharedVolume {
    match &pair.meeting {
        Meeting::Decided {
            shared: Some(shared), ..
        } => shared,
        other => panic!("{:?} and {:?} share volume, not {other:?}", pair.a, pair.b),
    }
}

/// The pairs of `check` as the paths of their two occurrences.
fn paths(check: &AssemblyInterference) -> Vec<[OccurrencePath; 2]> {
    check
        .pairs
        .iter()
        .map(|pair| [pair.a.path.clone(), pair.b.path.clone()])
        .collect()
}

/// The path of the component `name` of the root.
fn top(name: &Name) -> OccurrencePath {
    OccurrencePath::top(name.clone())
}

/// Whether `a` and `b` agree within the accuracy of a measure of a region of `size`.
fn measured_alike(a: f64, b: f64, size: f64) -> bool {
    (a - b).abs() <= MEASURE_ACCURACY * size * size * size
}

/// The diagonal of a block of the size `BLOCK`, in mm: the size the accuracy of a measure of its region scales with.
fn block_size() -> f64 {
    Vec3::new(BLOCK[0], BLOCK[1], BLOCK[2]).length()
}

#[test]
fn two_overlapping_occurrences_share_the_box_between_them_at_their_poses() {
    let mut document = AssemblyDocument::new("Top".into());
    let lift = Vec3::new(3.0, -4.0, 7.0);
    let first = block_at(&mut document, lift);
    let second = block_at(&mut document, lift + Vec3::X * SHIFT);
    document.regenerate();
    let check = check(&document, InterferenceOptions::default());
    assert_eq!(check.solids.len(), 2);
    assert_eq!(paths(&check), vec![[top(&first), top(&second)]]);
    let volume = shared(&check.pairs[0]);
    assert!(measured_alike(volume.volume, SHARED, block_size()), "{}", volume.volume);
    // The box shared runs from x = 12 to x = 20 of the first block, lifted with both.
    let centroid = lift + Vec3::new((SHIFT + BLOCK[0]) / 2.0, BLOCK[1] / 2.0, BLOCK[2] / 2.0);
    assert!(volume.centroid.dist(centroid) < 1e-9, "{:?}", volume.centroid);
}

#[test]
fn the_assembly_measures_a_pair_as_the_operations_measure_its_two_solids_at_their_poses() {
    let mut document = AssemblyDocument::new("Top".into());
    let pose = Pose::new(Transform::from_rotation(Vec3::Z, 0.3).then(&Transform::from_translation(Vec3::X * SHIFT)));
    insert(&mut document, plain_block(), "Block", Pose::IDENTITY);
    insert(&mut document, plain_block(), "Block", pose);
    document.regenerate();
    let check = check(&document, InterferenceOptions::default());
    let definition = document.occurrences().list[0].member.definition;
    let state = document.state(definition).expect("a part");
    let solids = [InterferenceSolid {
        world: state.world(),
        body: state.bodies()[0],
    }];
    let item = |motion: Transform| InterferenceItem {
        solid: 0,
        frame: None,
        motion,
        group: None,
    };
    let items = [item(Transform::IDENTITY), item(*pose.motion())];
    let direct = interference(&solids, &[], &items, false, &mut InterferenceCache::default());
    assert_eq!(check.pairs.len(), 1);
    assert_eq!(check.pairs[0].meeting, direct[0].meeting);
}

#[test]
fn touching_occurrences_are_listed_only_with_contacts() {
    let mut document = AssemblyDocument::new("Top".into());
    block_at(&mut document, Vec3::ZERO);
    block_at(&mut document, Vec3::Z * BLOCK[2]);
    document.regenerate();
    assert!(check(&document, InterferenceOptions::default()).pairs.is_empty());
    let contacts = InterferenceOptions {
        contacts: true,
        ..InterferenceOptions::default()
    };
    let listed = check(&document, contacts);
    let [pair] = listed.pairs.as_slice() else {
        panic!("one pair, got {:?}", listed.pairs)
    };
    let Meeting::Decided {
        shared: None,
        contact: Some(Contact::Area { area }),
    } = pair.meeting
    else {
        panic!("a contact in an area, got {:?}", pair.meeting)
    };
    assert!((area - BLOCK[0] * BLOCK[1]).abs() < 1e-6, "{area}");
}

#[test]
fn a_scope_checks_only_the_solids_at_and_under_its_paths() {
    let mut document = AssemblyDocument::new("Top".into());
    let names: Vec<Name> = (0..3)
        .map(|k| block_at(&mut document, Vec3::X * (SHIFT * f64::from(k))))
        .collect();
    document.regenerate();
    let all = check(&document, InterferenceOptions::default());
    assert_eq!(
        paths(&all),
        vec![[top(&names[0]), top(&names[1])], [top(&names[1]), top(&names[2])]]
    );
    let scope = [top(&names[2]), top(&names[1])];
    let some = document
        .interference(
            &scope,
            InterferenceOptions::default(),
            &mut InterferenceCache::default(),
        )
        .expect("both resolve");
    assert_eq!(some.solids.len(), 2);
    // The order of the scope does not change the order of the pairs: that of the tree.
    assert_eq!(paths(&some), vec![[top(&names[1]), top(&names[2])]]);
}

#[test]
fn a_path_of_the_scope_that_names_no_occurrence_is_refused_up_to_its_first_lost_name() {
    let mut document = AssemblyDocument::new("Top".into());
    let first = block_at(&mut document, Vec3::ZERO);
    document.regenerate();
    let gone = Name::numbered(None, pm_naming::Token::Component, 99);
    let below = top(&first).child(gone.clone()).child(gone.clone());
    for (path, lost) in [(top(&gone), top(&gone)), (below.clone(), below.prefix(2))] {
        let refused = document.interference(
            &[path],
            InterferenceOptions::default(),
            &mut InterferenceCache::default(),
        );
        let Err(AssemblyError::ComponentLost { path }) = refused else {
            panic!("refused as lost, got {refused:?}")
        };
        assert_eq!(path, lost);
    }
}

#[test]
fn suppressed_occurrences_are_never_checked_and_hidden_ones_only_with_their_option() {
    let mut document = AssemblyDocument::new("Top".into());
    let first = block_at(&mut document, Vec3::ZERO);
    let hidden = block_at(&mut document, Vec3::X * SHIFT);
    let suppressed = block_at(&mut document, -Vec3::X * SHIFT);
    let set = |hidden: Option<bool>, suppressed: Option<bool>| ComponentSettings {
        hidden,
        suppressed,
        ..ComponentSettings::default()
    };
    document.set_component(&hidden, set(Some(true), None)).expect("there");
    document
        .set_component(&suppressed, set(None, Some(true)))
        .expect("there");
    document.regenerate();
    let without = check(&document, InterferenceOptions::default());
    assert_eq!(without.solids.len(), 1);
    assert!(without.pairs.is_empty());
    let with_hidden = InterferenceOptions {
        hidden: true,
        ..InterferenceOptions::default()
    };
    assert_eq!(paths(&check(&document, with_hidden)), vec![[top(&first), top(&hidden)]]);
    // Selected, a suppressed occurrence still has nothing to check.
    let scope = [top(&first), top(&suppressed)];
    let selected = document
        .interference(
            &scope,
            InterferenceOptions::default(),
            &mut InterferenceCache::default(),
        )
        .expect("both are occurrences");
    assert_eq!(selected.solids.len(), 1);
}

#[test]
fn the_bodies_of_one_multi_body_part_are_checked_against_each_other_only_with_their_option() {
    let mut document = AssemblyDocument::new("Top".into());
    // Two bodies side by side, touching along the face at x = 20.
    let part = part_of(
        &[(0.0, 0.0, BLOCK[0], BLOCK[1]), (BLOCK[0], 0.0, BLOCK[0], BLOCK[1])],
        BLOCK[2],
    );
    let both = insert(&mut document, part, "Pair", Pose::IDENTITY);
    document.regenerate();
    let contacts = InterferenceOptions {
        contacts: true,
        ..InterferenceOptions::default()
    };
    let one_component = check(&document, contacts);
    assert_eq!(one_component.solids.len(), 2);
    assert!(one_component.pairs.is_empty());
    let multi_body = InterferenceOptions {
        multi_body: true,
        ..contacts
    };
    let bodies = check(&document, multi_body);
    assert_eq!(paths(&bodies), vec![[top(&both), top(&both)]]);
    assert_ne!(bodies.pairs[0].a.body, bodies.pairs[0].b.body);
    assert!(matches!(
        bodies.pairs[0].meeting,
        Meeting::Decided {
            shared: None,
            contact: Some(Contact::Area { .. })
        }
    ));
}

#[test]
fn a_sub_assembly_taken_as_a_component_hides_the_pairs_inside_it_but_not_those_across_it() {
    let mut sub = AssemblyDocument::new("Sub".into());
    let inner = [block_at(&mut sub, Vec3::ZERO), block_at(&mut sub, Vec3::X * SHIFT)];
    let mut document = AssemblyDocument::new("Top".into());
    let placed = document
        .insert_component(Incoming::Document(sub), Pose::IDENTITY, &canonical)
        .expect("inserted");
    let outer = block_at(&mut document, Vec3::new(-SHIFT, 0.0, 0.0));
    document.regenerate();
    let inside = |k: usize| top(&placed).child(inner[k].clone());
    let all = check(&document, InterferenceOptions::default());
    assert_eq!(all.solids.len(), 3);
    assert_eq!(paths(&all), vec![[inside(0), inside(1)], [inside(0), top(&outer)]]);
    let as_component = InterferenceOptions {
        sub_assemblies_as_components: true,
        ..InterferenceOptions::default()
    };
    assert_eq!(paths(&check(&document, as_component)), vec![[inside(0), top(&outer)]]);
    // A scope of the sub-assembly takes every occurrence under it.
    let scope = [top(&placed)];
    let under = document
        .interference(
            &scope,
            InterferenceOptions::default(),
            &mut InterferenceCache::default(),
        )
        .expect("the sub-assembly is an occurrence");
    assert_eq!(paths(&under), vec![[inside(0), inside(1)]]);
}

#[test]
fn what_a_sub_assembly_holds_is_decided_once_for_all_its_occurrences() {
    let mut sub = AssemblyDocument::new("Sub".into());
    let inner = [
        insert(&mut sub, plain_block(), "Block", turned(0.3, Vec3::ZERO)),
        insert(&mut sub, plain_block(), "Block", turned(0.8, Vec3::X * SHIFT)),
    ];
    let mut document = AssemblyDocument::new("Top".into());
    let places: Vec<Name> = [0.1, 1.3, 2.2]
        .into_iter()
        .map(|angle| {
            document
                .insert_component(
                    Incoming::Document(sub.clone()),
                    turned(angle, Vec3::Y * (1000.0 * angle)),
                    &canonical,
                )
                .expect("inserted")
        })
        .collect();
    document.regenerate();
    let (all, record) = Trace::record(TraceLevel::Spans, "Check 1".to_string(), monotonic_clock, || {
        check(&document, InterferenceOptions::default())
    });
    let classified = record
        .expect("recorded")
        .entries
        .iter()
        .filter(|entry| matches!(entry.item, TraceItem::Begin(Span::SharedRegion)))
        .count();
    assert_eq!(classified, 1, "the pair of the sub-assembly, once");
    let expected: Vec<[OccurrencePath; 2]> = places
        .iter()
        .map(|place| [0, 1].map(|k: usize| top(place).child(inner[k].clone())))
        .collect();
    assert_eq!(paths(&all), expected);
    // Each occurrence lists what it shares where it stands, and its region lies there.
    let first = shared(&all.pairs[0]);
    let pose = |k: usize| *document.component(&places[k]).expect("placed").pose.motion();
    for (k, pair) in all.pairs.iter().enumerate() {
        let volume = shared(pair);
        assert_eq!(volume.volume, first.volume);
        let there = pose(0).inverse().then(&pose(k)).apply_point(first.centroid);
        assert!(
            volume.centroid.dist(there) < 1e-9,
            "{:?} against {there:?}",
            volume.centroid
        );
        let region = document.interference_region(&pair.a, &pair.b).expect("decided");
        let grown = volume.bounds.expanded(MEASURE_ACCURACY * volume.bounds.diagonal());
        for &f in &region.region.faces {
            let face = region.world.face(f);
            let point = region.motion.apply_point(face.point(face.uv_box().center()));
            assert!(grown.contains(point), "{point:?} outside {grown:?}");
        }
    }
}

#[test]
fn the_groups_are_the_outermost_occurrences_whose_inside_is_not_checked() {
    let name = |n: u32| Name::numbered(None, pm_naming::Token::Component, n);
    let deep = OccurrencePath::top(name(1)).child(name(2)).child(name(3));
    let shallow = OccurrencePath::top(name(4));
    let options = |sub_assemblies_as_components, multi_body| InterferenceOptions {
        sub_assemblies_as_components,
        multi_body,
        ..InterferenceOptions::default()
    };
    // The table of the four cases: sub-assemblies as components, multi-body, and the depth of the group of each path.
    let cases = [
        (false, false, Some(3), Some(1)),
        (false, true, None, None),
        (true, false, Some(1), Some(1)),
        (true, true, Some(1), None),
    ];
    for (sub, multi, deep_group, shallow_group) in cases {
        assert_eq!(group_depth(&deep, options(sub, multi)), deep_group, "{sub} {multi}");
        assert_eq!(
            group_depth(&shallow, options(sub, multi)),
            shallow_group,
            "{sub} {multi}"
        );
    }
}

#[test]
fn a_mirror_image_overlapping_its_seed_is_checked_as_a_solid_of_its_own_definition() {
    let mut document = AssemblyDocument::new("Top".into());
    // The block from x = -2 to 18, mirrored about the plane Right (x = 0) to x = -18 to 2: they share 4 × 10 × 5.
    let seed = block_at(&mut document, -Vec3::X * 2.0);
    let mirror = document
        .add_mirror(vec![seed.clone()], MirrorPlane::Base(BasePlane::Right))
        .expect("added");
    document.regenerate();
    let image = CopyOf {
        owner: mirror,
        instance: None,
    }
    .copied(&seed);
    let check = check(&document, InterferenceOptions::default());
    assert_eq!(paths(&check), vec![[top(&seed), top(&image)]]);
    let volume = shared(&check.pairs[0]).volume;
    assert!(
        measured_alike(volume, 4.0 * BLOCK[1] * BLOCK[2], block_size()),
        "{volume}"
    );
}

#[test]
fn a_check_with_the_cache_of_the_last_gives_what_a_new_check_gives_after_a_component_moved() {
    let mut document = AssemblyDocument::new("Top".into());
    let first = block_at(&mut document, Vec3::ZERO);
    block_at(&mut document, Vec3::X * SHIFT);
    block_at(&mut document, Vec3::Y * (BLOCK[1] / 2.0));
    document.regenerate();
    let mut cache = InterferenceCache::default();
    let options = InterferenceOptions::default();
    let before = document.interference(&[], options, &mut cache).expect("all");
    assert_eq!(before, check(&document, options));
    let mut moved = document.clone();
    moved
        .move_component(&first, Pose::translation(Vec3::Z * (BLOCK[2] / 2.0)))
        .expect("moved");
    moved.regenerate();
    let again = moved.interference(&[], options, &mut cache).expect("all");
    assert_eq!(again, check(&moved, options));
    assert_ne!(again, before, "the first block moved up by half its height");
}

#[test]
fn the_region_of_a_pair_is_what_the_check_measured_and_a_lost_solid_is_refused() {
    let mut document = AssemblyDocument::new("Top".into());
    let first = block_at(&mut document, Vec3::ZERO);
    block_at(&mut document, Vec3::X * SHIFT);
    document.regenerate();
    let check = check(&document, InterferenceOptions::default());
    let pair = &check.pairs[0];
    let region = document.interference_region(&pair.a, &pair.b).expect("decided");
    assert_eq!(region.region.faces.len(), 6);
    let bounds = shared(pair).bounds;
    let grown = bounds.expanded(MEASURE_ACCURACY * bounds.diagonal());
    for &f in &region.region.faces {
        let moved = region.world.face(f).space_box().transformed(&region.motion);
        assert!(
            grown.contains(moved.min) && grown.contains(moved.max),
            "{moved:?} outside {grown:?}"
        );
    }
    let gone = OccurrenceSolid {
        body: Name::numbered(None, pm_naming::Token::Body, 99),
        ..pair.a.clone()
    };
    let refused = document.interference_region(&gone, &pair.b);
    assert!(
        matches!(
            &refused,
            Err(AssemblyError::Reference { path, error: ReferenceError::Lost }) if *path == top(&first)
        ),
        "{refused:?}"
    );
    let lost = OccurrenceSolid {
        path: top(&Name::numbered(None, pm_naming::Token::Component, 99)),
        ..pair.a.clone()
    };
    assert!(matches!(
        document.interference_region(&lost, &pair.b),
        Err(AssemblyError::ComponentLost { .. })
    ));
}

#[test]
#[should_panic(expected = "two solids")]
fn the_region_of_a_pair_is_that_of_two_solids() {
    let mut document = AssemblyDocument::new("Top".into());
    block_at(&mut document, Vec3::ZERO);
    document.regenerate();
    let solid = check(&document, InterferenceOptions::default()).solids[0].clone();
    let _ = document.interference_region(&solid, &solid);
}

/// The rows and the columns of the grid of the assembly whose check is timed: 300 components.
const GRID: [usize; 2] = [15, 20];

/// The pitch of the grid along x and y, in mm: the blocks of a row overlap their neighbours by 2 mm along x, those of
/// a column touch theirs along y.
const PITCH: [f64; 2] = [BLOCK[0] - 2.0, BLOCK[1]];

/// How far the block moved before the second check is lifted, in mm: its pairs stay, with other measures.
const LIFT: f64 = 1.0;

/// The check of an assembly of a realistic size: 300 blocks in a grid, each overlapping its neighbours in its row and
/// touching those in its column, checked with the contacts, then again from the cache after one block moved. The
/// pairs are asserted, the times printed and never asserted (a time depends on the machine and its load). Run with
/// `--nocapture` to see them.
#[test]
fn the_check_of_three_hundred_components_lists_every_neighbour_and_reuses_the_pairs_that_did_not_move() {
    let mut document = AssemblyDocument::new("Grid".into());
    let mut names = Vec::new();
    for row in 0..GRID[0] {
        for column in 0..GRID[1] {
            let at = Vec3::new(PITCH[0] * column as f64, PITCH[1] * row as f64, 0.0);
            names.push(block_at(&mut document, at));
        }
    }
    document.regenerate();
    let options = InterferenceOptions {
        contacts: true,
        ..InterferenceOptions::default()
    };
    let mut cache = InterferenceCache::default();
    let start = Instant::now();
    let first = document.interference(&[], options, &mut cache).expect("all");
    let took = start.elapsed();
    let [rows, columns] = GRID;
    let overlaps = rows * (columns - 1);
    // In a column the blocks touch in faces, and so do diagonal neighbours, in the 2 mm their rows overlap; the faces
    // of two blocks of a row that lie in one plane bound the box they share and are no contact.
    let touches = (rows - 1) * columns + 2 * (rows - 1) * (columns - 1);
    let interfering = first
        .pairs
        .iter()
        .filter(|p| matches!(p.meeting, Meeting::Decided { shared: Some(_), .. }))
        .count();
    let touching = first
        .pairs
        .iter()
        .filter(|p| matches!(p.meeting, Meeting::Decided { contact: Some(_), .. }))
        .count();
    assert_eq!(first.solids.len(), names.len());
    assert_eq!(interfering, overlaps);
    assert_eq!(touching, touches);
    assert_eq!(first.pairs.len(), overlaps + touches);
    let mut moved = document.clone();
    moved
        .move_component(&names[0], Pose::translation(Vec3::Z * LIFT))
        .expect("moved");
    moved.regenerate();
    let start = Instant::now();
    let again = moved.interference(&[], options, &mut cache).expect("all");
    let again_took = start.elapsed();
    assert_eq!(again.pairs.len(), first.pairs.len());
    println!(
        "{} components, {} pairs: first check {took:?}, again after one moved {again_took:?}",
        names.len(),
        first.pairs.len()
    );
}
