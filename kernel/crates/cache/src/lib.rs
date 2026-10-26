//! Values that are built on first access and kept afterwards, e.g. the fit of an intersection curve.
//!
//! A cache is allowed even on immutable objects, because it meets two conditions:
//!
//! - **It changes no result, only the speed.** The object stays logically immutable.
//! - **It is deterministic.** It yields bit-identical values no matter when and on which thread it is built, because
//!   what it builds depends only on the object it belongs to. Otherwise a result would depend on who evaluated first.
//!
//! A build that aborts (a panic in the build function) leaves the cache empty, and the next access builds again.
//!
//! The crate is a module of its own below numerics: geometry needs caches, so they must lie in numerics or below, but
//! they have nothing to do with numerics.

use std::fmt;
use std::sync::OnceLock;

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
    /// `value` is bit-identical to what the build function of the owning object would build.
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
/// Rejected: a [`Cache`] that is rebuilt when the chain grows. A fit over the longer guide would have other bits in
/// the old range too, and what a point is would depend on how far someone evaluated before.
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

#[cfg(test)]
mod tests {
    use std::panic::{AssertUnwindSafe, catch_unwind};
    use std::sync::atomic::{AtomicUsize, Ordering};
    use std::thread;

    use super::*;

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
    #[should_panic(expected = "exceeds the capacity")]
    fn chain_beyond_capacity_is_a_bug() {
        ChainCache::<u32>::new().get(CHAIN_CAPACITY, |_| None);
    }
}
