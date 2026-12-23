//! Values that are built on first access and kept afterwards, e.g. the fit of an intersection curve: a single value
//! ([`Cache`]), a chain of links ([`ChainCache`]) and a value per key ([`KeyedCache`]); and what an operation keeps
//! while it runs: a [`Scope`] with the [`Memo`] of the answers of its questions.
//!
//! A cache is allowed even on immutable objects, because it meets two conditions:
//!
//! - **It changes no result, only the speed.** The object stays logically immutable.
//! - **It is deterministic.** It yields the same value no matter when and on which thread it is built, because
//!   what it builds depends only on the object it belongs to. Otherwise a result would depend on who evaluated first.
//!
//! A build that aborts (a panic in the build function) leaves the cache empty, and the next access builds again.
//!
//! A build that others wait for may start parallel phases: the building thread waits for the threads that help it, and
//! none of them wants the value it builds, which depends on other values only.
//!
//! The crate is a module of its own below numerics: geometry needs caches, so they must lie in numerics or below, but
//! they have nothing to do with numerics.

#![cfg_attr(dylint_lib = "float_comparison", deny(float_comparison))]

use std::any::{Any, TypeId};
use std::collections::BTreeMap;
use std::fmt;
use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::{Arc, OnceLock, PoisonError, RwLock};

/// A value built on first access and kept afterwards. Thread-safe: it is built at most once, concurrent first
/// accesses wait for that build, and afterwards it is only read.
///
/// Invariant: once present, the value never changes. Established by [`OnceLock`].
///
/// # Cost
/// The size of `T` plus a word for the state, inline. Reading a built value is one atomic load.
#[derive(Clone)]
pub struct Cache<T> {
    value: OnceLock<T>,
}

impl<T> Cache<T> {
    /// An empty cache.
    pub const fn new() -> Cache<T> {
        Cache { value: OnceLock::new() }
    }

    /// A cache that already holds `value`, e.g. when an object is derived from another whose cache is built and the
    /// derived value follows from it without building.
    ///
    /// # Preconditions
    /// `value` is what the build function of the owning object would build.
    pub fn with_value(value: T) -> Cache<T> {
        Cache {
            value: OnceLock::from(value),
        }
    }

    /// The value, built with `build` on the first call. A concurrent first call waits for the build.
    ///
    /// # Preconditions
    /// `build` depends only on the object that owns the cache, so that every call would build the same value.
    ///
    /// # Cost
    /// One atomic load when built; otherwise what `build` costs.
    pub fn get_or_build(&self, build: impl FnOnce() -> T) -> &T {
        self.value.get_or_init(build)
    }

    /// The value if it is built, without building it.
    ///
    /// Only to carry a built value over to a derived object, never to decide a result: whether a cache is built
    /// depends on who evaluated before.
    pub fn get(&self) -> Option<&T> {
        self.value.get()
    }
}

impl<T> Default for Cache<T> {
    fn default() -> Cache<T> {
        Cache::new()
    }
}

impl<T: fmt::Debug> fmt::Debug for Cache<T> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_tuple("Cache").field(&self.value.get()).finish()
    }
}

/// Bits of the number of links in the first chunk of a [`ChainCache`]: 2² = 4 links. Most chains are short (a few
/// pieces of a guide), so the first chunk covers them; later chunks double, so a long chain allocates only
/// logarithmically often.
const FIRST_CHUNK_BITS: u32 = 2;

/// Links in the first chunk of a [`ChainCache`].
const FIRST_CHUNK: usize = 1 << FIRST_CHUNK_BITS;

/// Chunks of a [`ChainCache`]. Chunk `c` has `FIRST_CHUNK << c` links, so 30 chunks hold `FIRST_CHUNK` · (2³⁰ − 1),
/// about 4·10⁹ links: more than any chain reaches, while the table of chunks stays at 30 pointers.
const CHAIN_CHUNKS: usize = 30;

/// The most links a [`ChainCache`] can hold.
pub const CHAIN_CAPACITY: usize = FIRST_CHUNK * ((1 << CHAIN_CHUNKS) - 1);

type Chunk<T> = Box<[OnceLock<Option<T>>]>;

/// A derived value without an end that could be built at once, e.g. the guide of an intersection curve that is traced
/// as far as someone evaluates it. It is a chain of links: the first is built from the owning object, every further
/// link only from its predecessor. Each link thus depends only on the definition, not on who asked how far when, and
/// both conditions of a cache hold for every link.
///
/// Thread-safe: every link is built at most once; links are only appended, never changed.
///
/// Invariant: link `k` is present only if links `0..k` are present; a link that is `None` ends the chain, and every
/// link after it is `None` as well. Established by [`ChainCache::get`], which builds links in order.
///
/// # Cost
/// One pointer inline. On first use a table of `CHAIN_CHUNKS` chunk pointers; chunks of doubling size are allocated
/// as the chain grows, so `k` links cost O(log k) allocations. Reading a built link is O(1).
pub struct ChainCache<T> {
    chunks: OnceLock<Box<[OnceLock<Chunk<T>>; CHAIN_CHUNKS]>>,
}

impl<T> ChainCache<T> {
    /// An empty chain.
    pub const fn new() -> ChainCache<T> {
        ChainCache {
            chunks: OnceLock::new(),
        }
    }

    /// Link `k`, building every missing link up to it first. `build` gets the predecessor (`None` for the first link)
    /// and returns the next link, or `None` if the chain ends there. Empty if the chain ends before `k`.
    ///
    /// # Preconditions
    /// `k` < [`CHAIN_CAPACITY`]. `build` depends only on the owning object and the predecessor.
    ///
    /// # Cost
    /// O(1) if link `k` is built; otherwise O(k − built) calls of `build`.
    pub fn get(&self, k: usize, mut build: impl FnMut(Option<&T>) -> Option<T>) -> Option<&T> {
        assert!(k < CHAIN_CAPACITY, "link {k} exceeds the capacity of a chain");
        if let Some(link) = self.slot(k).get() {
            return link.as_ref();
        }
        let mut first = k;
        while first > 0 && self.slot(first - 1).get().is_none() {
            first -= 1;
        }
        for j in first..=k {
            if j == 0 {
                self.slot(0).get_or_init(|| build(None));
                continue;
            }
            let previous = self.slot(j - 1).get().and_then(Option::as_ref);
            self.slot(j).get_or_init(|| previous.and_then(|p| build(Some(p))));
        }
        self.slot(k).get().and_then(Option::as_ref)
    }

    /// Link `k` if it is built, without building it; empty where it is not built yet or the chain ended before it.
    ///
    /// Only to inspect how far a chain was built, e.g. in a test of how far an owner asks, never to decide a result:
    /// whether a link is built depends on who asked before.
    ///
    /// # Preconditions
    /// `k` < [`CHAIN_CAPACITY`].
    ///
    /// # Cost
    /// O(1); allocates the table and the chunk of the link on first use, as [`ChainCache::get`] does.
    pub fn built(&self, k: usize) -> Option<&T> {
        assert!(k < CHAIN_CAPACITY, "link {k} exceeds the capacity of a chain");
        self.slot(k).get().and_then(Option::as_ref)
    }

    /// The slot of link `k`, allocating the table and the chunk on first use.
    fn slot(&self, k: usize) -> &OnceLock<Option<T>> {
        let groups = k / FIRST_CHUNK + 1;
        let chunk = (usize::BITS - 1 - groups.leading_zeros()) as usize;
        let start = FIRST_CHUNK * ((1 << chunk) - 1);
        let table = self
            .chunks
            .get_or_init(|| Box::new(std::array::from_fn(|_| OnceLock::new())));
        let links = table[chunk].get_or_init(|| (0..FIRST_CHUNK << chunk).map(|_| OnceLock::new()).collect());
        &links[k - start]
    }
}

impl<T> Default for ChainCache<T> {
    fn default() -> ChainCache<T> {
        ChainCache::new()
    }
}

impl<T> fmt::Debug for ChainCache<T> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("ChainCache").finish_non_exhaustive()
    }
}

/// Values built on first access per key and kept afterwards, e.g. the boxes of the spans of a curve on a surface: an
/// entry for every span someone asked for, where the spans are too many or reach too far (a range without end) to
/// build at once.
///
/// Both conditions of a cache hold for every entry: the value of a key depends only on the owning object and the key,
/// so it changes no result, and whoever builds it first, on whichever thread, builds the same value.
///
/// Thread-safe: lookups share a read lock; a missing value is built outside the lock, so that a build may ask the
/// cache again (for another key) and a long build blocks no reader, and inserted under the write lock. Where two
/// threads build the same key at once, both build the same value and the first inserted stays.
///
/// Deterministic: the map is only looked up by its key, never walked. Which keys it holds depends on who asked before,
/// what a lookup returns does not.
///
/// Invariant: an entry never changes once inserted. Established by [`KeyedCache::get_or_build`], which inserts only
/// where the key is missing.
///
/// # Cost
/// Inline the lock and the empty map, a few words. Per key built its share of a node of the map: the key, the value
/// and about three words. A lookup takes the read lock and O(log n) comparisons; a miss the build and the write lock.
pub struct KeyedCache<K, V> {
    map: RwLock<BTreeMap<K, V>>,
}

impl<K: Ord + Copy, V: Clone> KeyedCache<K, V> {
    /// An empty cache.
    pub const fn new() -> KeyedCache<K, V> {
        KeyedCache {
            map: RwLock::new(BTreeMap::new()),
        }
    }

    /// The value of `key`, built with `build` on the first call for the key, as a clone (e.g. of an
    /// [`std::sync::Arc`] to the value).
    ///
    /// The lock is taken past a poisoning: the map changes only by the insertion of a finished value, so a panic of
    /// another thread while it held the lock leaves no entry half written; a panic in a build happens outside the
    /// lock and inserts nothing.
    ///
    /// # Preconditions
    /// `build` depends only on the object that owns the cache and on `key`, so that every call would build the same
    /// value.
    ///
    /// # Cost
    /// A read lock and O(log n) when built; otherwise what `build` costs and a write lock.
    pub fn get_or_build(&self, key: K, build: impl FnOnce() -> V) -> V {
        if let Some(value) = self.get(key) {
            return value;
        }
        let value = build();
        self.map
            .write()
            .unwrap_or_else(PoisonError::into_inner)
            .entry(key)
            .or_insert(value)
            .clone()
    }

    /// The value of `key` if it is built, without building it.
    ///
    /// Only to carry built values over to a derived object, never to decide a result: whether a value is built
    /// depends on who evaluated before.
    ///
    /// # Cost
    /// A read lock and O(log n).
    pub fn get(&self, key: K) -> Option<V> {
        self.map
            .read()
            .unwrap_or_else(PoisonError::into_inner)
            .get(&key)
            .cloned()
    }

    /// The number of keys built.
    ///
    /// Only to bound the memory of a cache whose keys have no end, never to decide a result: which keys are built
    /// depends on who evaluated before.
    ///
    /// # Cost
    /// A read lock and O(1).
    pub fn len(&self) -> usize {
        self.map.read().unwrap_or_else(PoisonError::into_inner).len()
    }

    /// True if no key is built.
    ///
    /// # Cost
    /// A read lock and O(1).
    pub fn is_empty(&self) -> bool {
        self.len() == 0
    }
}

impl<K: Ord + Copy, V: Clone> Default for KeyedCache<K, V> {
    fn default() -> KeyedCache<K, V> {
        KeyedCache::new()
    }
}

/// A clone holds the entries built so far: they depend only on the definition, which the clone shares.
impl<K: Ord + Copy, V: Clone> Clone for KeyedCache<K, V> {
    fn clone(&self) -> KeyedCache<K, V> {
        KeyedCache {
            map: RwLock::new(self.map.read().unwrap_or_else(PoisonError::into_inner).clone()),
        }
    }
}

impl<K, V> fmt::Debug for KeyedCache<K, V> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("KeyedCache").finish_non_exhaustive()
    }
}

/// The most answers a [`Memo`] keeps: 2,048. The answers of one operation that are asked twice are those of a few
/// dozen pairs of the objects it works on, e.g. the faces of a tool against the faces of a body; an operation that asks
/// thousands of different questions (a pattern of a thousand tools) repeats none of them, and keeping their answers
/// would only cost memory. Beyond the limit a question is answered without being kept. A choice.
pub const MEMO_CAPACITY: usize = 2048;

/// The answers to the questions of a pure function, kept for the time an operation runs: a question asked again gets
/// the answer it got before, as a clone, instead of a second computation.
///
/// A question is found by a hash of its identity, which only sorts it into a bucket, and by equality within the bucket,
/// which decides: two questions with another hash are other questions, two with the same hash are the same only if
/// their keys are equal. So a hash that is too coarse costs time and never a wrong answer.
///
/// Both conditions of a cache hold: the answer of a question depends only on the question, so it changes no result, and
/// whoever answers first, on whichever thread, answers the same. Where two threads answer one question at once, both
/// compute it and the first one inserted stays.
///
/// Deterministic: the buckets are only looked up, never walked. Which questions are kept depends on who asked before,
/// what a lookup returns does not.
///
/// Invariants: an entry never changes once inserted; at most `capacity` entries, [`MEMO_CAPACITY`] unless the owner
/// chose another ([`Memo::with_capacity`]). Established by [`Memo::get_or_build`].
///
/// # Cost
/// Inline the lock and the empty map. Per answer kept its key, its value and about three words. A lookup takes the read
/// lock, O(log n) for the bucket and one comparison of keys per entry of the bucket; a miss the computation, the
/// write lock and a second look at the bucket.
pub struct Memo<K, V> {
    buckets: RwLock<BTreeMap<u64, Vec<(K, V)>>>,
    kept: AtomicUsize,
    capacity: usize,
}

impl<K, V: Clone> Memo<K, V> {
    /// An empty memo that keeps at most [`MEMO_CAPACITY`] answers: for an operation, whose questions are not known
    /// in advance.
    pub const fn new() -> Memo<K, V> {
        Memo::with_capacity(MEMO_CAPACITY)
    }

    /// An empty memo that keeps at most `capacity` answers: for an owner that bounds the questions itself, e.g. a fit
    /// that keeps each answer it computed, whose memory then follows the work it did.
    pub const fn with_capacity(capacity: usize) -> Memo<K, V> {
        Memo {
            buckets: RwLock::new(BTreeMap::new()),
            kept: AtomicUsize::new(0),
            capacity,
        }
    }

    /// The answer to the question with the identity `hash` whose key `is_key` recognizes: the one kept before, else
    /// `build`, kept under the key `key` if the memo has room.
    ///
    /// The key is made (`key`) only where the answer is kept, so that a lookup copies nothing of the question.
    ///
    /// # Preconditions
    /// `build` depends only on the question: the same for every question `is_key` recognizes. Questions that are equal
    /// have the same `hash`.
    ///
    /// # Cost
    /// A read lock and a bucket of comparisons when kept; otherwise what `build` costs, a write lock and the key.
    pub fn get_or_build(
        &self,
        hash: u64,
        is_key: impl Fn(&K) -> bool,
        key: impl FnOnce() -> K,
        build: impl FnOnce() -> V,
    ) -> V {
        if let Some(value) = self.get(hash, &is_key) {
            return value;
        }
        let value = build();
        let mut buckets = self.buckets.write().unwrap_or_else(PoisonError::into_inner);
        if let Some(first) = Self::find(&buckets, hash, &is_key) {
            return first;
        }
        if self.kept.load(Ordering::Relaxed) < self.capacity {
            self.kept.fetch_add(1, Ordering::Relaxed);
            buckets.entry(hash).or_default().push((key(), value.clone()));
        }
        value
    }

    /// The answer kept for the question with the identity `hash` whose key `is_key` recognizes, none where no answer to
    /// it is kept: for an owner that computes the answers it misses together, e.g. side by side, and keeps them with
    /// [`Memo::get_or_build`] afterwards.
    ///
    /// # Preconditions
    /// Questions that are equal have the same `hash`.
    ///
    /// # Cost
    /// A read lock and a bucket of comparisons.
    pub fn get(&self, hash: u64, is_key: impl Fn(&K) -> bool) -> Option<V> {
        Self::find(
            &self.buckets.read().unwrap_or_else(PoisonError::into_inner),
            hash,
            is_key,
        )
    }

    /// The answer in `buckets` to the question with the identity `hash` whose key `is_key` recognizes.
    fn find(buckets: &BTreeMap<u64, Vec<(K, V)>>, hash: u64, is_key: impl Fn(&K) -> bool) -> Option<V> {
        buckets
            .get(&hash)
            .and_then(|bucket| bucket.iter().find(|(k, _)| is_key(k)))
            .map(|(_, v)| v.clone())
    }

    /// The number of answers kept.
    ///
    /// Only for the tests and for bounding memory, never to decide a result: which answers are kept depends on who
    /// asked before.
    ///
    /// # Cost
    /// O(1).
    pub fn len(&self) -> usize {
        self.kept.load(Ordering::Relaxed)
    }

    /// True if no answer is kept.
    ///
    /// # Cost
    /// O(1).
    pub fn is_empty(&self) -> bool {
        self.len() == 0
    }
}

impl<K, V: Clone> Default for Memo<K, V> {
    fn default() -> Memo<K, V> {
        Memo::new()
    }
}

impl<K, V> fmt::Debug for Memo<K, V> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Memo").finish_non_exhaustive()
    }
}

/// The answers of an operation and of the one before it: a [`Memo`] that hands on what is asked again, for operations
/// that follow each other and ask much of the same (the features of a part, which work on one body).
///
/// An answer the operation before kept and this one asks for is kept by this one as well, so an answer stays as long as
/// each operation asks for it, and one that is not asked for is dropped with the operation after. So the memory is that
/// of the answers of two operations, however many there are.
///
/// Invariant: `before` holds no answers of an operation further back. Established by [`HandedOn::after`].
///
/// # Cost
/// That of two [`Memo`]s; a miss looks into both.
#[derive(Debug)]
pub struct HandedOn<K, V> {
    own: Arc<Memo<K, V>>,
    before: Option<Arc<Memo<K, V>>>,
}

impl<K, V: Clone> HandedOn<K, V> {
    /// Empty answers of the operation after the one that kept `before`, which looks into what that one kept itself.
    ///
    /// # Cost
    /// One allocation.
    pub fn after(before: &HandedOn<K, V>) -> HandedOn<K, V> {
        HandedOn {
            own: Arc::default(),
            before: Some(Arc::clone(&before.own)),
        }
    }

    /// The answer to a question, as [`Memo::get_or_build`] gives it: the one this operation kept, else the one the
    /// operation before kept, which this one then keeps, else `build`.
    ///
    /// # Preconditions
    /// Those of [`Memo::get_or_build`].
    ///
    /// # Cost
    /// That of [`Memo::get_or_build`], and a second lookup where this operation has no answer.
    ///
    /// # Examples
    /// ```
    /// use pm_cache::HandedOn;
    ///
    /// let square = |answers: &HandedOn<u64, u64>, x: u64| answers.get_or_build(x, |&k| k == x, || x, || x * x);
    /// let first = HandedOn::default();
    /// square(&first, 3);
    /// // The operation after it does not compute the square of 3 again.
    /// let second = HandedOn::after(&first);
    /// assert_eq!(second.get_or_build(3, |&k| k == 3, || 3, || unreachable!("handed on")), 9);
    /// ```
    pub fn get_or_build(
        &self,
        hash: u64,
        is_key: impl Fn(&K) -> bool,
        key: impl FnOnce() -> K,
        build: impl FnOnce() -> V,
    ) -> V {
        let from_before = || self.before.as_ref().and_then(|before| before.get(hash, &is_key));
        self.own
            .get_or_build(hash, &is_key, key, || from_before().unwrap_or_else(build))
    }

    /// The number of answers this operation kept, those handed on among them once they were asked for ([`Memo::len`]).
    ///
    /// # Cost
    /// O(1).
    pub fn len(&self) -> usize {
        self.own.len()
    }

    /// True if this operation kept no answer.
    ///
    /// # Cost
    /// O(1).
    pub fn is_empty(&self) -> bool {
        self.own.is_empty()
    }
}

impl<K, V: Clone> Default for HandedOn<K, V> {
    fn default() -> HandedOn<K, V> {
        HandedOn {
            own: Arc::default(),
            before: None,
        }
    }
}

/// A value a [`Scope`] has a place for.
pub trait Slot: Default + Any + Send + Sync {
    /// The value of the scope after the one that holds `before` ([`Scope::after`]): what an operation hands on to the
    /// next, e.g. by [`HandedOn::after`].
    fn after(before: &Self) -> Self;
}

/// The values of a scope by their types.
type Slots = Vec<(TypeId, Arc<dyn Any + Send + Sync>)>;

/// The value of type `T` among `slots`.
fn slot_in<T: Slot>(slots: &Slots) -> Option<Arc<T>> {
    let (_, value) = slots.iter().find(|(t, _)| *t == TypeId::of::<T>())?;
    let value = Arc::clone(value).downcast::<T>();
    Some(value.unwrap_or_else(|_| unreachable!("a slot of the type id of T holds a T")))
}

/// What an operation keeps while it runs and drops with it: one value of each type that asks for a place, e.g. the
/// answers of the intersections it computes. The operation owns the scope; the layers it calls into find their value
/// by its type, so that no signature between them names what only the layer above knows.
///
/// Operations that follow each other may hand on what they keep: a scope made after another one ([`Scope::after`])
/// makes each of its values from the one of that scope ([`Slot::after`]).
///
/// A value is what a cache is ([`Memo`]): it changes no result, only the speed, and it is the same whoever builds it
/// first. The scope holds nothing else.
///
/// Invariant: at most one value per type; a value never changes its place once built; `before` holds, per type, the
/// value of the last scope before this one that had one, and none for a type this scope has a value of. Established by
/// [`Scope::after`] and [`Scope::slot`].
///
/// # Cost
/// Inline the lock and two empty lists. A lookup takes the read lock and compares as many type IDs as there are values
/// (a handful).
#[derive(Default)]
pub struct Scope {
    slots: RwLock<ScopeSlots>,
}

/// The values of a [`Scope`] and those handed to it.
#[derive(Default)]
struct ScopeSlots {
    own: Slots,
    before: Slots,
}

impl Scope {
    /// An empty scope.
    pub const fn new() -> Scope {
        Scope {
            slots: RwLock::new(ScopeSlots {
                own: Vec::new(),
                before: Vec::new(),
            }),
        }
    }

    /// An empty scope of the operation after the one of `scope`: each value is made from that of `scope` on its first
    /// use. A value `scope` was handed and did not use is handed on as it is, so that an operation that asks nothing of
    /// a kind (a sketch between two solids) loses no answers.
    ///
    /// # Cost
    /// A reference count per value.
    pub fn after(scope: &Scope) -> Scope {
        let slots = scope.slots.read().unwrap_or_else(PoisonError::into_inner);
        let handed = slots.own.iter().chain(&slots.before);
        Scope {
            slots: RwLock::new(ScopeSlots {
                own: Vec::new(),
                before: handed.map(|(t, value)| (*t, Arc::clone(value))).collect(),
            }),
        }
    }

    /// The value of type `T` of this scope, made on the first call for the type: from the value handed to the scope
    /// ([`Scope::after`]) where there is one, otherwise with `T::default()`.
    ///
    /// # Cost
    /// A read lock, a handful of comparisons and a reference count; the first call for a type also the write lock and
    /// the value.
    pub fn slot<T: Slot>(&self) -> Arc<T> {
        let found = slot_in::<T>(&self.slots.read().unwrap_or_else(PoisonError::into_inner).own);
        found.unwrap_or_else(|| {
            let mut slots = self.slots.write().unwrap_or_else(PoisonError::into_inner);
            slot_in::<T>(&slots.own).unwrap_or_else(|| {
                let made = Arc::new(slot_in::<T>(&slots.before).map_or_else(T::default, |before| T::after(&before)));
                slots.before.retain(|(t, _)| *t != TypeId::of::<T>());
                slots.own.push((TypeId::of::<T>(), made.clone()));
                made
            })
        })
    }
}

impl fmt::Debug for Scope {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Scope").finish_non_exhaustive()
    }
}

#[cfg(test)]
mod tests {
    use std::panic::{AssertUnwindSafe, catch_unwind};
    use std::sync::atomic::{AtomicUsize, Ordering};
    use std::thread;

    use super::*;

    /// The items of a phase each want a value whose build starts a phase of its own: on every thread, those that wait
    /// for a build and those that build, the phases end, and every item has the value.
    #[test]
    fn values_whose_builds_start_parallel_phases_are_built_for_the_items_of_a_phase() {
        let numbers: Vec<u64> = (0..64).collect();
        let sum = |k: u64| pm_trace::map_parallel(&numbers, 4, |_, &x| x * k).iter().sum::<u64>();
        let caches: Vec<Cache<u64>> = (0..4).map(|_| Cache::new()).collect();
        let chain = ChainCache::new();
        let wanted = pm_trace::map_parallel(&numbers, 16, |i, _| {
            let k = i % caches.len();
            let link = chain.get(k, |before: Option<&u64>| Some(before.map_or(0, |b| b + sum(1))));
            (*caches[k].get_or_build(|| sum(k as u64)), link.copied())
        });
        for (i, &value) in wanted.iter().enumerate() {
            let k = (i % caches.len()) as u64;
            assert_eq!(value, (k * 2016, Some(k * 2016)), "0 + 1 + … + 63 = 2016, {k} times");
        }
    }

    #[test]
    fn cache_builds_once() {
        let builds = AtomicUsize::new(0);
        let cache = Cache::new();
        for _ in 0..3 {
            let v = cache.get_or_build(|| {
                builds.fetch_add(1, Ordering::Relaxed);
                7
            });
            assert_eq!(*v, 7);
        }
        assert_eq!(builds.load(Ordering::Relaxed), 1);
    }

    #[test]
    fn cache_get_does_not_build() {
        let cache: Cache<u32> = Cache::default();
        assert_eq!(cache.get(), None);
        cache.get_or_build(|| 3);
        assert_eq!(cache.get(), Some(&3));
        assert_eq!(Cache::with_value(5).get(), Some(&5));
    }

    #[test]
    fn cache_is_empty_after_an_aborted_build() {
        let cache: Cache<u32> = Cache::new();
        let aborted = catch_unwind(AssertUnwindSafe(|| cache.get_or_build(|| panic!("build aborts"))));
        assert!(aborted.is_err());
        assert_eq!(cache.get(), None);
        assert_eq!(*cache.get_or_build(|| 9), 9);
    }

    #[test]
    fn cache_builds_once_across_threads() {
        let builds = AtomicUsize::new(0);
        let cache = Cache::new();
        thread::scope(|s| {
            for _ in 0..8 {
                s.spawn(|| {
                    let v = cache.get_or_build(|| {
                        builds.fetch_add(1, Ordering::Relaxed);
                        11
                    });
                    assert_eq!(*v, 11);
                });
            }
        });
        assert_eq!(builds.load(Ordering::Relaxed), 1);
    }

    /// A chain of the squares 0, 1, 4, 9, … that ends after `len` links, built from the predecessor only.
    fn squares(len: usize) -> impl FnMut(Option<&(usize, usize)>) -> Option<(usize, usize)> {
        move |previous| {
            let next = previous.map_or(0, |&(i, _)| i + 1);
            (next < len).then_some((next, next * next))
        }
    }

    #[test]
    fn chain_builds_links_in_order_from_their_predecessor() {
        let chain = ChainCache::new();
        assert_eq!(chain.get(5, squares(100)), Some(&(5, 25)));
        assert_eq!(chain.get(2, |_| panic!("link 2 is built")), Some(&(2, 4)));
        assert_eq!(chain.get(40, squares(100)), Some(&(40, 1600)));
    }

    #[test]
    fn chain_ends_where_build_returns_none() {
        let chain = ChainCache::new();
        assert_eq!(chain.get(10, squares(3)), None);
        assert_eq!(chain.get(2, |_| panic!("link 2 is built")), Some(&(2, 4)));
        assert_eq!(chain.get(3, |_| panic!("the chain ended")), None);
        assert_eq!(chain.get(20, |_| panic!("the chain ended")), None);
    }

    #[test]
    fn built_links_are_seen_without_building_more() {
        let chain = ChainCache::new();
        assert_eq!(chain.built(0), None);
        assert_eq!(chain.get(5, squares(100)), Some(&(5, 25)));
        assert_eq!(chain.built(5), Some(&(5, 25)));
        assert_eq!(chain.built(6), None);
        // Asking whether a link is built built nothing: the next link is still built from its predecessor.
        assert_eq!(chain.get(6, squares(100)), Some(&(6, 36)));
        let ended = ChainCache::new();
        assert_eq!(ended.get(5, squares(3)), None);
        assert_eq!((ended.built(2), ended.built(3)), (Some(&(2, 4)), None));
    }

    #[test]
    fn chain_crosses_chunk_boundaries() {
        let chain = ChainCache::new();
        for k in [0, 3, 4, 11, 12, 27, 28, 1000] {
            assert_eq!(chain.get(k, squares(2000)), Some(&(k, k * k)));
        }
    }

    #[test]
    fn chain_is_the_same_whoever_asks_first() {
        let chain = ChainCache::new();
        thread::scope(|s| {
            for t in 0..8 {
                let chain = &chain;
                s.spawn(move || {
                    let k = 50 + t * 7;
                    assert_eq!(chain.get(k, squares(1000)), Some(&(k, k * k)));
                });
            }
        });
        for k in 0..100 {
            assert_eq!(chain.get(k, |_| panic!("all built")), Some(&(k, k * k)));
        }
    }

    #[test]
    fn keyed_cache_builds_each_key_once() {
        let builds = AtomicUsize::new(0);
        let cache: KeyedCache<i64, i64> = KeyedCache::new();
        let square = |k: i64| {
            builds.fetch_add(1, Ordering::Relaxed);
            k * k
        };
        for _ in 0..3 {
            for k in [3, -2, 7] {
                assert_eq!(cache.get_or_build(k, || square(k)), k * k);
            }
        }
        assert_eq!(builds.load(Ordering::Relaxed), 3);
    }

    #[test]
    fn keyed_cache_get_does_not_build() {
        let cache: KeyedCache<i64, i64> = KeyedCache::default();
        assert_eq!(cache.get(4), None);
        cache.get_or_build(4, || 16);
        assert_eq!((cache.get(4), cache.get(5)), (Some(16), None));
        assert_eq!(cache.clone().get(4), Some(16), "a clone keeps the built entries");
    }

    #[test]
    fn keyed_cache_is_empty_for_a_key_after_an_aborted_build() {
        let cache: KeyedCache<i64, i64> = KeyedCache::new();
        let aborted = catch_unwind(AssertUnwindSafe(|| cache.get_or_build(1, || panic!("build aborts"))));
        assert!(aborted.is_err());
        assert_eq!(cache.get(1), None);
        assert_eq!(cache.get_or_build(1, || 9), 9);
    }

    #[test]
    fn keyed_cache_gives_threads_asking_for_the_same_key_the_same_value() {
        // Every thread asks for the same keys at once: each gets the value of the key, and the first value inserted
        // stays, whoever built it.
        let cache: KeyedCache<i64, i64> = KeyedCache::new();
        thread::scope(|s| {
            for _ in 0..8 {
                s.spawn(|| {
                    for k in 0..50 {
                        assert_eq!(cache.get_or_build(k, || k * 3), k * 3);
                    }
                });
            }
        });
        for k in 0..50 {
            assert_eq!(cache.get_or_build(k, || panic!("key {k} is built")), k * 3);
        }
    }

    #[test]
    #[should_panic(expected = "exceeds the capacity")]
    fn chain_beyond_capacity_is_a_bug() {
        ChainCache::<u32>::new().get(CHAIN_CAPACITY, |_| None);
    }

    #[test]
    fn memo_answers_a_question_asked_again_with_the_answer_kept() {
        let builds = AtomicUsize::new(0);
        let memo: Memo<u32, u32> = Memo::new();
        let ask = |n: u32| {
            memo.get_or_build(
                u64::from(n % 3),
                |&k| k == n,
                || n,
                || {
                    builds.fetch_add(1, Ordering::Relaxed);
                    n * n
                },
            )
        };
        assert_eq!([ask(4), ask(7), ask(4), ask(10), ask(7)], [16, 49, 16, 100, 49]);
        // 4, 7 and 10 share a bucket (hash 1): the key decides, not the hash.
        assert_eq!(builds.load(Ordering::Relaxed), 3);
        assert_eq!(memo.len(), 3);
    }

    #[test]
    fn memo_gives_the_kept_answer_and_none_for_a_question_not_kept() {
        let memo: Memo<u32, u32> = Memo::new();
        assert_eq!(memo.get(1, |&k| k == 4), None);
        assert_eq!(memo.get_or_build(1, |&k| k == 4, || 4, || 16), 16);
        assert_eq!(memo.get(1, |&k| k == 4), Some(16));
        // Another question in the same bucket is not kept: the key decides.
        assert_eq!(memo.get(1, |&k| k == 7), None);
        // A question kept keeps its first answer.
        assert_eq!(memo.get_or_build(1, |&k| k == 4, || 4, || 0), 16);
    }

    #[test]
    fn memo_keeps_no_more_than_its_capacity_and_still_answers() {
        let memo: Memo<usize, usize> = Memo::new();
        for n in 0..MEMO_CAPACITY + 10 {
            assert_eq!(memo.get_or_build(n as u64, |&k| k == n, || n, || n + 1), n + 1);
        }
        assert_eq!(memo.len(), MEMO_CAPACITY);
        // A question beyond the capacity is computed again; one kept is not.
        let builds = AtomicUsize::new(0);
        let again = |n: usize| {
            memo.get_or_build(
                n as u64,
                |&k| k == n,
                || n,
                || {
                    builds.fetch_add(1, Ordering::Relaxed);
                    n + 1
                },
            )
        };
        assert_eq!((again(5), again(MEMO_CAPACITY + 5)), (6, MEMO_CAPACITY + 6));
        assert_eq!(builds.load(Ordering::Relaxed), 1);
    }

    /// The special case against the general one: a memo with the capacity of an operation keeps what one of its own
    /// capacity does, up to that capacity.
    #[test]
    fn memo_keeps_up_to_the_capacity_its_owner_chose() {
        let own: Memo<usize, usize> = Memo::with_capacity(3);
        let operation: Memo<usize, usize> = Memo::new();
        for n in 0..5 {
            for memo in [&own, &operation] {
                assert_eq!(memo.get_or_build(n as u64, |&k| k == n, || n, || n + 1), n + 1);
            }
        }
        assert_eq!((own.len(), operation.len()), (3, 5));
        assert_eq!(
            Memo::<usize, usize>::with_capacity(MEMO_CAPACITY).len(),
            Memo::<usize, usize>::new().len()
        );
    }

    #[test]
    fn memo_is_the_same_whoever_asks_first() {
        let memo: Memo<usize, usize> = Memo::new();
        thread::scope(|s| {
            for t in 0..8 {
                let memo = &memo;
                s.spawn(move || {
                    for n in 0..50 {
                        let k = (n + t) % 50;
                        assert_eq!(memo.get_or_build(k as u64, |&q| q == k, || k, || k * 2), k * 2);
                    }
                });
            }
        });
        assert_eq!(memo.len(), 50);
    }

    /// A number per scope that starts from the one handed on.
    #[derive(Default)]
    struct Counter(AtomicUsize);

    impl Slot for Counter {
        fn after(before: &Counter) -> Counter {
            Counter(AtomicUsize::new(before.0.load(Ordering::Relaxed)))
        }
    }

    impl Counter {
        fn add(&self, n: usize) -> usize {
            self.0.fetch_add(n, Ordering::Relaxed) + n
        }
    }

    #[derive(Default)]
    struct Other(AtomicUsize);

    impl Slot for Other {
        fn after(_: &Other) -> Other {
            Other::default()
        }
    }

    #[test]
    fn scope_holds_one_value_per_type() {
        let scope = Scope::new();
        scope.slot::<Counter>().add(2);
        scope.slot::<Other>().0.fetch_add(5, Ordering::Relaxed);
        assert_eq!(scope.slot::<Counter>().add(1), 3);
        assert_eq!(scope.slot::<Other>().0.load(Ordering::Relaxed), 5);
    }

    #[test]
    fn a_scope_makes_its_values_from_those_of_the_scope_before_it() {
        let first = Scope::new();
        first.slot::<Counter>().add(2);
        first.slot::<Other>().0.fetch_add(5, Ordering::Relaxed);
        let second = Scope::after(&first);
        assert_eq!(second.slot::<Counter>().add(1), 3, "handed on");
        assert_eq!(
            second.slot::<Other>().0.load(Ordering::Relaxed),
            0,
            "as its type hands it on"
        );
        assert_eq!(first.slot::<Counter>().add(0), 2, "the scope before keeps its own");
        // A scope that does not use a value hands it on as it is.
        let fourth = Scope::after(&Scope::after(&second));
        assert_eq!(fourth.slot::<Counter>().add(0), 3);
    }

    #[test]
    fn answers_are_handed_on_as_long_as_each_operation_asks_for_them() {
        let builds = AtomicUsize::new(0);
        let ask = |answers: &HandedOn<u64, u64>, x: u64| {
            let build = || {
                builds.fetch_add(1, Ordering::Relaxed);
                x * x
            };
            assert_eq!(answers.get_or_build(x % 2, |&k| k == x, || x, build), x * x);
            builds.load(Ordering::Relaxed)
        };
        let first = HandedOn::default();
        assert_eq!((ask(&first, 3), ask(&first, 5), ask(&first, 3)), (1, 2, 2));
        let second = HandedOn::after(&first);
        assert!(second.is_empty());
        assert_eq!(ask(&second, 3), 2, "from the operation before");
        assert_eq!(second.len(), 1, "and kept");
        let third = HandedOn::after(&second);
        assert_eq!(ask(&third, 3), 2, "asked for by each operation");
        assert_eq!(ask(&third, 5), 3, "not asked for by the second one");
    }
}
