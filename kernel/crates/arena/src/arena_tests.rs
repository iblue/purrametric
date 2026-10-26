//! Tests of the arena against a plain model, across many versions and threads.

use std::collections::BTreeSet;
use std::sync::Arc;
use std::sync::atomic::{AtomicUsize, Ordering};
use std::thread;

use pm_errors::{Bug, BugKind};
use pm_trace::{Counter, Trace, TraceLevel, monotonic_clock};

use crate::{Arena, ArenaChange, Id, LEAF_WIDTH};

crate::define_id! {
    /// An ID for tests.
    struct TestId;
}

/// A deterministic pseudo-random sequence (a linear congruential generator) for test data.
struct Sequence(u64);

impl Sequence {
    fn next(&mut self, below: usize) -> usize {
        const MULTIPLIER: u64 = 6364136223846793005;
        const INCREMENT: u64 = 1442695040888963407;
        const HIGH: u32 = 33;
        self.0 = self.0.wrapping_mul(MULTIPLIER).wrapping_add(INCREMENT);
        ((self.0 >> HIGH) % below as u64) as usize
    }
}

/// An object that counts how many of it are alive, to find leaks.
#[derive(Debug)]
struct Item {
    value: u64,
    live: Arc<AtomicUsize>,
}

impl Item {
    fn new(value: u64, live: &Arc<AtomicUsize>) -> Item {
        live.fetch_add(1, Ordering::Relaxed);
        Item {
            value,
            live: Arc::clone(live),
        }
    }
}

impl Clone for Item {
    fn clone(&self) -> Item {
        Item::new(self.value, &self.live)
    }
}

impl Drop for Item {
    fn drop(&mut self) {
        self.live.fetch_sub(1, Ordering::Relaxed);
    }
}

impl PartialEq for Item {
    fn eq(&self, other: &Item) -> bool {
        self.value == other.value
    }
}

#[test]
fn insert_get_get_mut_remove() {
    let mut a: Arena<TestId, u32> = Arena::new();
    let x = a.insert(10);
    let y = a.insert(20);
    assert_eq!((x.index(), y.index()), (0, 1));
    assert_eq!((*a.get(x), *a.get(y)), (10, 20));
    *a.get_mut(x) += 1;
    assert_eq!(*a.get(x), 11);
    assert_eq!(a.live(), 2);
    assert_eq!(a.id_count(), LEAF_WIDTH as u32);
    assert_eq!(a.remove(x), 11);
    assert_eq!(a.try_get(x), None);
    assert_eq!(a.live(), 1);
    assert_eq!(
        a.iter().map(|(id, v)| (id.index(), *v)).collect::<Vec<_>>(),
        vec![(1, 20)]
    );
}

#[test]
fn an_empty_slot_is_a_bug() {
    let a: Arena<TestId, u32> = Arena::new();
    let payload = Bug::guard(|| *a.get(TestId::from_index(3))).expect_err("empty slot");
    assert_eq!(payload.kind, BugKind::InvalidId);
    let mut b: Arena<TestId, u32> = Arena::new();
    let id = b.insert(1);
    b.remove(id);
    assert_eq!(
        Bug::guard(|| b.remove(id)).expect_err("removed").kind,
        BugKind::InvalidId
    );
    assert_eq!(a.try_get(TestId::from_index(u32::MAX - 1)), None);
}

#[test]
fn siblings_never_assign_the_same_id() {
    let mut base: Arena<TestId, u32> = Arena::new();
    for v in 0..16 {
        base.insert(v);
    }
    let mut a = base.clone();
    let mut b = base.clone();
    let ia = a.insert(100);
    let ib = b.insert(200);
    assert_eq!(
        (ia.index(), ib.index()),
        (16, 24),
        "a clone does not take over the block"
    );
    assert_eq!(a.try_get(ib), None);
    assert_eq!(b.try_get(ia), None);
    assert_eq!(base.try_get(ia), None);
    assert_eq!(base.live(), 16);
    assert!(a.same_family(&b) && !a.same_version(&b));
    assert!(base.same_version(&base.clone()));
    assert!(!base.same_family(&Arena::new()));
}

/// A version of the arena and its model: the value per index, empty where the slot is empty.
type Version = (Arena<TestId, Item>, Vec<Option<u64>>);

#[test]
fn matches_a_model_across_many_versions() {
    let live = Arc::new(AtomicUsize::new(0));
    let mut rng = Sequence(11);
    let mut versions: Vec<Version> = vec![(Arena::new(), Vec::new())];
    let mut assigned = BTreeSet::new();
    let check = |versions: &[Version], id_count: u32| {
        for (arena, model) in versions {
            for i in 0..id_count {
                let expected = model.get(i as usize).copied().flatten();
                assert_eq!(
                    arena.try_get(TestId::from_index(i)).map(|x| x.value),
                    expected,
                    "index {i}"
                );
            }
            let iterated: Vec<(u32, u64)> = arena.iter().map(|(id, x)| (id.index(), x.value)).collect();
            let modeled: Vec<(u32, u64)> = model
                .iter()
                .enumerate()
                .filter_map(|(i, v)| v.map(|v| (i as u32, v)))
                .collect();
            assert_eq!(iterated, modeled);
            assert_eq!(arena.live() as usize, modeled.len());
        }
    };
    for step in 0..60_000u64 {
        let v = rng.next(versions.len());
        match rng.next(10) {
            0 if versions.len() < 40 => {
                let copy = (versions[v].0.clone(), versions[v].1.clone());
                versions.push(copy);
            }
            1 if versions.len() > 1 => {
                versions.swap_remove(v);
            }
            2..=5 => {
                let (arena, model) = &mut versions[v];
                let id = arena.insert(Item::new(step, &live));
                assert!(assigned.insert(id.index()), "an ID is new in its family");
                let i = id.index() as usize;
                if model.len() <= i {
                    model.resize(i + 1, None);
                }
                model[i] = Some(step);
            }
            6 | 7 => {
                let (arena, model) = &mut versions[v];
                if let Some(i) = model.iter().position(Option::is_some) {
                    let pick = (i + rng.next(model.len() - i)..model.len())
                        .find(|&j| model[j].is_some())
                        .unwrap_or(i);
                    assert_eq!(
                        arena.remove(TestId::from_index(pick as u32)).value,
                        model[pick].take().unwrap_or(0)
                    );
                }
            }
            _ => {
                let (arena, model) = &mut versions[v];
                if let Some(i) = model.iter().rposition(Option::is_some) {
                    arena.get_mut(TestId::from_index(i as u32)).value = step;
                    model[i] = Some(step);
                }
            }
        }
        if step % 5000 == 0 {
            check(&versions, versions[0].0.id_count());
        }
    }
    check(&versions, versions[0].0.id_count());
    drop(versions);
    assert_eq!(live.load(Ordering::Relaxed), 0, "no leaks");
}

#[test]
fn threads_append_to_their_own_versions() {
    const THREADS: usize = 8;
    const PER_THREAD: u32 = 10_000;
    let mut base: Arena<TestId, u32> = Arena::new();
    for v in 0..100 {
        base.insert(v);
    }
    let ids: Vec<Vec<u32>> = thread::scope(|s| {
        let handles: Vec<_> = (0..THREADS)
            .map(|_| {
                let mut version = base.clone();
                s.spawn(move || (0..PER_THREAD).map(|v| version.insert(v).index()).collect::<Vec<u32>>())
            })
            .collect();
        handles.into_iter().map(|h| h.join().expect("thread ran")).collect()
    });
    let distinct: BTreeSet<u32> = ids.iter().flatten().copied().collect();
    assert_eq!(distinct.len(), THREADS * PER_THREAD as usize);
    assert_eq!(base.live(), 100);
    assert_eq!(base.iter().count(), 100);
}

#[test]
fn grows_across_levels() {
    let mut a: Arena<TestId, u32> = Arena::new();
    for v in 0..300_000u32 {
        assert_eq!(a.insert(v).index(), v);
    }
    for v in [0, 7, 8, 255, 256, 8191, 8192, 262_143, 262_144, 299_999] {
        assert_eq!(*a.get(TestId::from_index(v)), v);
    }
    assert!(
        a.iter()
            .map(|(id, v)| (id.index(), *v))
            .eq((0..300_000).map(|v| (v, v)))
    );
}

#[test]
fn removing_everything_empties_the_tree_and_ids_stay_new() {
    let mut a: Arena<TestId, u32> = Arena::new();
    let ids: Vec<TestId> = (0..1000).map(|v| a.insert(v)).collect();
    for id in &ids {
        a.remove(*id);
    }
    assert_eq!(a.live(), 0);
    assert_eq!(a.iter().count(), 0);
    let next = a.insert(5);
    assert!(next.index() >= 1000);
    assert_eq!(*a.get(next), 5);
}

#[test]
fn compact_founds_a_new_family_and_keeps_the_order() {
    let mut a: Arena<TestId, u32> = Arena::new();
    let ids: Vec<TestId> = (0..50).map(|v| a.insert(v)).collect();
    for id in ids.iter().step_by(3) {
        a.remove(*id);
    }
    let shared = a.clone();
    let (c, map) = a.compact();
    assert!(!c.same_family(&shared));
    let values: Vec<u32> = c.iter().map(|(_, v)| *v).collect();
    assert_eq!(values, (0..50).filter(|v| v % 3 != 0).collect::<Vec<_>>());
    assert_eq!(
        c.iter().map(|(id, _)| id.index()).collect::<Vec<_>>(),
        (0..values.len() as u32).collect::<Vec<_>>()
    );
    assert_eq!(map.len(), 50);
    for (old, new) in map.iter().enumerate() {
        match new {
            Some(new) => assert_eq!(*c.get(*new), old as u32),
            None => assert_eq!(old % 3, 0),
        }
    }
    assert_eq!(shared.live(), c.live(), "the shared version keeps its objects");
}

#[test]
fn freeing_a_large_arena_does_not_overflow_the_stack() {
    let live = Arc::new(AtomicUsize::new(0));
    let mut a: Arena<TestId, Item> = Arena::new();
    for v in 0..2_000_000u64 {
        a.insert(Item::new(v, &live));
    }
    let b = a.clone();
    drop(a);
    assert_eq!(live.load(Ordering::Relaxed), 2_000_000);
    drop(b);
    assert_eq!(live.load(Ordering::Relaxed), 0);
}

#[test]
fn diff_reports_added_removed_and_changed() {
    let mut older: Arena<TestId, u32> = Arena::new();
    let ids: Vec<TestId> = (0..1000).map(|v| older.insert(v)).collect();
    let mut newer = older.clone();
    *newer.get_mut(ids[10]) = 99;
    *newer.get_mut(ids[11]) = 11;
    newer.remove(ids[500]);
    let added = newer.insert(7);
    let changes = newer.diff(&older);
    assert_eq!(
        changes,
        vec![
            ArenaChange::Changed(ids[10]),
            ArenaChange::Removed(ids[500]),
            ArenaChange::Added(added)
        ]
    );
    assert_eq!(
        older.diff(&newer),
        vec![
            ArenaChange::Changed(ids[10]),
            ArenaChange::Added(ids[500]),
            ArenaChange::Removed(added)
        ]
    );
    assert!(newer.diff(&newer.clone()).is_empty());
}

#[test]
fn diff_across_heights() {
    let mut older: Arena<TestId, u32> = Arena::new();
    let first = older.insert(1);
    let mut newer = older.clone();
    let added: Vec<TestId> = (0..300).map(|v| newer.insert(v)).collect();
    let changes = newer.diff(&older);
    assert_eq!(changes.len(), 300);
    assert!(changes.iter().zip(&added).all(|(c, id)| *c == ArenaChange::Added(*id)));
    let removed = older.diff(&newer);
    assert!(
        removed
            .iter()
            .zip(&added)
            .all(|(c, id)| *c == ArenaChange::Removed(*id))
    );
    assert_eq!(*newer.get(first), 1);
    let empty: Arena<TestId, u32> = Arena::new();
    let mut grown = empty.clone();
    let id = grown.insert(3);
    assert_eq!(grown.diff(&empty), vec![ArenaChange::Added(id)]);
}

#[test]
#[should_panic(expected = "same family")]
fn diff_of_different_families_is_a_bug() {
    let a: Arena<TestId, u32> = Arena::new();
    a.diff(&Arena::new());
}

#[test]
fn copied_leaves_are_counted_once_per_version() {
    let mut base: Arena<TestId, u32> = Arena::new();
    let ids: Vec<TestId> = (0..100).map(|v| base.insert(v)).collect();
    let (_, record) = Trace::record(TraceLevel::Spans, "Test".to_string(), monotonic_clock, || {
        let mut version = base.clone();
        *version.get_mut(ids[0]) = 5;
        *version.get_mut(ids[1]) = 5;
        *version.get_mut(ids[90]) = 5;
    });
    assert_eq!(record.expect("recorded").counters.get(Counter::LeafCopies), 2);
}
