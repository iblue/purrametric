//! The persistent map: a hash array mapped trie (HAMT) on the same principles as the arena.
//!
//! Nodes live in `Arc`, writing copies the path (shared copy-on-write with the arena), cloning is O(1). The hash of a
//! key is cut into groups of [`MAP_BITS`] bits that choose the path through the tree. The leaves hold the keys
//! themselves, and an entry is found only if its key is equal by `==`; two different keys with the same hash share a
//! leaf. Unlike the arena, a node stores only its occupied children, with a bitmap saying which of its positions are
//! occupied (the usual form of a HAMT): IDs lie densely, hashes randomly, and fixed nodes of 32 children would be
//! nearly empty in the lower levels. A version that sets or removes k keys copies O(k log n) nodes, about 15 KB for
//! the 100 objects of a typical feature in an index of names; without the bitmap about 50 KB.
//!
//! The map offers no iteration: the order of a HAMT is the order of the hashes, and nothing in the kernel may depend
//! on it. The hash therefore decides no result, only the layout.

use std::fmt;
use std::hash::{Hash, Hasher};
use std::mem;
use std::sync::Arc;

use crate::cow::{write_leaf, write_node};

/// Bits of the hash per level of a [`PersistentMap`]. Gives 32 positions per node, like the inner nodes of the arena
/// and for the same reason: a flat tree, a child is a pointer. 32 positions also fill the `u32` bitmap of a node
/// exactly.
pub const MAP_BITS: u32 = 5;

/// Positions per node.
const MAP_WIDTH: u32 = 1 << MAP_BITS;

const _: () = assert!(MAP_WIDTH == u32::BITS, "the bitmap of a node has one bit per position");

/// Cuts the position on one level from a shifted hash.
const MAP_MASK: u64 = (MAP_WIDTH - 1) as u64;

/// Offset basis of the 64-bit FNV-1a hash.
const FNV_OFFSET: u64 = 0xCBF2_9CE4_8422_2325;

/// Prime of the 64-bit FNV-1a hash.
const FNV_PRIME: u64 = 0x0000_0100_0000_01B3;

/// Shift that folds the upper half of the FNV state onto the lower half in [`MapHasher::finish`]. Multiplication
/// carries entropy only upwards, and the first levels of the trie use the lowest bits.
const FOLD_SHIFT: u32 = u64::BITS / 2;

/// A deterministic hasher for the keys of a [`PersistentMap`] (64-bit FNV-1a, folded), the same on every platform
/// and in every run, unlike the randomly seeded hasher of the standard library.
#[derive(Clone, Copy, Debug)]
pub struct MapHasher(u64);

impl Default for MapHasher {
    fn default() -> MapHasher {
        MapHasher(FNV_OFFSET)
    }
}

impl Hasher for MapHasher {
    fn write(&mut self, bytes: &[u8]) {
        for &b in bytes {
            self.0 = (self.0 ^ u64::from(b)).wrapping_mul(FNV_PRIME);
        }
    }

    fn finish(&self) -> u64 {
        self.0 ^ (self.0 >> FOLD_SHIFT)
    }
}

fn hash_of<K: Hash>(key: &K) -> u64 {
    let mut hasher = MapHasher::default();
    key.hash(&mut hasher);
    hasher.finish()
}

/// The position of `hash` on `level`.
fn position(hash: u64, level: u32) -> u32 {
    ((hash >> (level * MAP_BITS)) & MAP_MASK) as u32
}

/// A node: a bitmap of the occupied positions and the children of those positions in order.
///
/// Invariant: `children.len()` is the number of bits set in `bitmap`; a node below the root has at least two
/// children or one child that is a node.
#[derive(Clone)]
struct Node<K, V> {
    bitmap: u32,
    children: Vec<Child<K, V>>,
}

enum Child<K, V> {
    Node(Arc<Node<K, V>>),
    Leaf(Arc<Leaf<K, V>>),
}

impl<K, V> Clone for Child<K, V> {
    /// Clones only the `Arc`.
    fn clone(&self) -> Child<K, V> {
        match self {
            Child::Node(n) => Child::Node(Arc::clone(n)),
            Child::Leaf(l) => Child::Leaf(Arc::clone(l)),
        }
    }
}

/// A leaf: the entries whose keys have exactly this hash, the first inline and further ones (collisions) in a list,
/// so that the usual leaf is one allocation.
#[derive(Clone)]
struct Leaf<K, V> {
    hash: u64,
    key: K,
    value: V,
    more: Vec<(K, V)>,
}

impl<K: Eq, V> Leaf<K, V> {
    fn new(hash: u64, key: K, value: V) -> Leaf<K, V> {
        Leaf {
            hash,
            key,
            value,
            more: Vec::new(),
        }
    }

    fn len(&self) -> usize {
        1 + self.more.len()
    }

    fn get(&self, key: &K) -> Option<&V> {
        if self.key == *key {
            return Some(&self.value);
        }
        self.more.iter().find(|(k, _)| k == key).map(|(_, v)| v)
    }

    fn set(&mut self, key: K, value: V) -> Option<V> {
        if self.key == key {
            return Some(mem::replace(&mut self.value, value));
        }
        if let Some((_, v)) = self.more.iter_mut().find(|(k, _)| *k == key) {
            return Some(mem::replace(v, value));
        }
        self.more.push((key, value));
        None
    }

    /// Removes the entry of a key that is present, from a leaf with more than one entry.
    fn remove(&mut self, key: &K) -> V {
        if self.key == *key {
            let (k, v) = self
                .more
                .pop()
                .expect("a leaf from which one of several entries is removed");
            self.key = k;
            return mem::replace(&mut self.value, v);
        }
        let i = self
            .more
            .iter()
            .position(|(k, _)| k == key)
            .expect("the key was found in the leaf");
        self.more.swap_remove(i).1
    }
}

impl<K, V> Node<K, V> {
    /// The node on `level` that holds two leaves of different hashes, with further nodes below as long as their
    /// positions agree.
    fn pair(a: Arc<Leaf<K, V>>, b: Arc<Leaf<K, V>>, level: u32) -> Node<K, V> {
        let (pa, pb) = (position(a.hash, level), position(b.hash, level));
        if pa == pb {
            return Node {
                bitmap: 1 << pa,
                children: vec![Child::Node(Arc::new(Node::pair(a, b, level + 1)))],
            };
        }
        let children = if pa < pb {
            vec![Child::Leaf(a), Child::Leaf(b)]
        } else {
            vec![Child::Leaf(b), Child::Leaf(a)]
        };
        Node {
            bitmap: (1 << pa) | (1 << pb),
            children,
        }
    }

    /// The bit of a position and the index of its child among the occupied ones.
    fn locate(&self, position: u32) -> (u32, usize) {
        let bit = 1u32 << position;
        (bit, (self.bitmap & (bit - 1)).count_ones() as usize)
    }
}

/// A map from keys to values with versions that share their unchanged parts. `K` needs `Hash` and `==`; equal keys
/// have equal hashes, different keys may share one.
///
/// Invariant: `len` is the number of entries; the root, if present, has at least one child. Established by
/// [`PersistentMap::new`] and kept by every method.
///
/// # Cost
/// 16 bytes inline. Per entry one leaf (16 bytes of counts, the hash, key, value and an empty list) and its share of
/// the nodes (16 bytes per occupied position plus a node header). `get` visits about log₃₂ n nodes.
pub struct PersistentMap<K, V> {
    root: Option<Arc<Node<K, V>>>,
    len: usize,
}

impl<K, V> Clone for PersistentMap<K, V> {
    /// O(1), shares every node.
    fn clone(&self) -> PersistentMap<K, V> {
        PersistentMap {
            root: self.root.clone(),
            len: self.len,
        }
    }
}

impl<K, V> Default for PersistentMap<K, V> {
    fn default() -> PersistentMap<K, V> {
        PersistentMap::new()
    }
}

impl<K, V> fmt::Debug for PersistentMap<K, V> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("PersistentMap")
            .field("len", &self.len)
            .finish_non_exhaustive()
    }
}

impl<K, V> PersistentMap<K, V> {
    /// An empty map.
    pub const fn new() -> PersistentMap<K, V> {
        PersistentMap { root: None, len: 0 }
    }

    /// The number of entries.
    pub fn len(&self) -> usize {
        self.len
    }

    /// True if the map has no entries.
    pub fn is_empty(&self) -> bool {
        self.len == 0
    }

    /// True if both share the same tree: one is an unchanged clone of the other.
    pub fn same_version(&self, other: &PersistentMap<K, V>) -> bool {
        match (&self.root, &other.root) {
            (None, None) => true,
            (Some(a), Some(b)) => Arc::ptr_eq(a, b),
            _ => false,
        }
    }
}

impl<K: Hash + Eq, V> PersistentMap<K, V> {
    /// The value of `key`, if present.
    ///
    /// # Cost
    /// One hash of the key and one step per level, no allocation and no atomic operation.
    pub fn get(&self, key: &K) -> Option<&V> {
        let hash = hash_of(key);
        let mut node = self.root.as_ref()?;
        let mut level = 0;
        loop {
            let (bit, index) = node.locate(position(hash, level));
            if node.bitmap & bit == 0 {
                return None;
            }
            match &node.children[index] {
                Child::Node(child) => {
                    node = child;
                    level += 1;
                }
                Child::Leaf(leaf) => return if leaf.hash == hash { leaf.get(key) } else { None },
            }
        }
    }

    /// True if `key` has a value.
    pub fn contains_key(&self, key: &K) -> bool {
        self.get(key).is_some()
    }
}

impl<K: Hash + Eq + Clone, V: Clone> PersistentMap<K, V> {
    /// Sets the value of `key` and returns the value it replaces. Copies the path and the leaf if they are shared.
    ///
    /// # Cost
    /// O(log n) copied nodes if shared, one new leaf for a new key.
    pub fn set(&mut self, key: K, value: V) -> Option<V> {
        let hash = hash_of(&key);
        let root = self.root.get_or_insert_with(|| {
            Arc::new(Node {
                bitmap: 0,
                children: Vec::new(),
            })
        });
        let replaced = set_in(root, 0, hash, key, value);
        if replaced.is_none() {
            self.len += 1;
        }
        replaced
    }

    /// Removes the entry of `key` and returns its value. Copies nothing if the key is absent. A node left with a
    /// single leaf is replaced by that leaf, so the tree stays as flat as for the remaining keys.
    ///
    /// # Cost
    /// As [`PersistentMap::set`].
    pub fn remove(&mut self, key: &K) -> Option<V> {
        self.get(key)?;
        let hash = hash_of(key);
        let root = self.root.as_mut().expect("a map with the key has a root");
        let value = remove_in(root, 0, hash, key);
        if root.children.is_empty() {
            self.root = None;
        }
        self.len -= 1;
        Some(value)
    }
}

fn set_in<K: Eq + Clone, V: Clone>(node: &mut Arc<Node<K, V>>, level: u32, hash: u64, key: K, value: V) -> Option<V> {
    let n = write_node(node);
    let (bit, index) = n.locate(position(hash, level));
    if n.bitmap & bit == 0 {
        n.children
            .insert(index, Child::Leaf(Arc::new(Leaf::new(hash, key, value))));
        n.bitmap |= bit;
        return None;
    }
    let other = match &mut n.children[index] {
        Child::Node(child) => return set_in(child, level + 1, hash, key, value),
        Child::Leaf(leaf) if leaf.hash == hash => return write_leaf(leaf).set(key, value),
        Child::Leaf(leaf) => Arc::clone(leaf),
    };
    let fresh = Arc::new(Leaf::new(hash, key, value));
    n.children[index] = Child::Node(Arc::new(Node::pair(other, fresh, level + 1)));
    None
}

/// Removes the entry of a key that is present below `node`.
fn remove_in<K: Eq + Clone, V: Clone>(node: &mut Arc<Node<K, V>>, level: u32, hash: u64, key: &K) -> V {
    let n = write_node(node);
    let (bit, index) = n.locate(position(hash, level));
    match &mut n.children[index] {
        Child::Leaf(leaf) if leaf.len() > 1 => write_leaf(leaf).remove(key),
        Child::Leaf(leaf) => {
            let leaf = Arc::clone(leaf);
            n.children.remove(index);
            n.bitmap &= !bit;
            Arc::try_unwrap(leaf).map_or_else(|shared| shared.value.clone(), |leaf| leaf.value)
        }
        Child::Node(child) => {
            let value = remove_in(child, level + 1, hash, key);
            let collapse = match child.children.as_slice() {
                [Child::Leaf(only)] => Some(Arc::clone(only)),
                _ => None,
            };
            if let Some(only) = collapse {
                n.children[index] = Child::Leaf(only);
            }
            value
        }
    }
}

#[cfg(test)]
mod tests {
    use std::collections::BTreeMap;

    use pm_trace::{Counter, Trace, TraceLevel, monotonic_clock};

    use super::*;

    /// A deterministic pseudo-random sequence (a linear congruential generator) for test data.
    struct Sequence(u64);

    impl Sequence {
        fn next(&mut self, below: u64) -> u64 {
            const MULTIPLIER: u64 = 6364136223846793005;
            const INCREMENT: u64 = 1442695040888963407;
            const HIGH: u32 = 33;
            self.0 = self.0.wrapping_mul(MULTIPLIER).wrapping_add(INCREMENT);
            (self.0 >> HIGH) % below
        }
    }

    /// A key whose hash is the same for every value, so every entry collides.
    #[derive(Clone, Debug, PartialEq, Eq)]
    struct Colliding(u32);

    impl Hash for Colliding {
        fn hash<H: Hasher>(&self, state: &mut H) {
            state.write_u8(1);
        }
    }

    #[test]
    fn set_get_remove() {
        let mut map = PersistentMap::new();
        assert!(map.is_empty());
        assert_eq!(map.set(1u32, "a"), None);
        assert_eq!(map.set(2, "b"), None);
        assert_eq!(map.set(1, "c"), Some("a"));
        assert_eq!(map.len(), 2);
        assert_eq!(map.get(&1), Some(&"c"));
        assert_eq!(map.get(&3), None);
        assert_eq!(map.remove(&1), Some("c"));
        assert_eq!(map.remove(&1), None);
        assert_eq!(map.remove(&2), Some("b"));
        assert!(map.is_empty());
        assert!(map.same_version(&PersistentMap::new()));
    }

    #[test]
    fn matches_a_model_across_versions() {
        let mut rng = Sequence(7);
        let mut versions: Vec<(PersistentMap<u32, u64>, BTreeMap<u32, u64>)> = vec![Default::default()];
        for step in 0..20_000u64 {
            let v = rng.next(versions.len() as u64) as usize;
            let (mut map, mut model) = versions[v].clone();
            let key = rng.next(3000) as u32;
            if rng.next(3) == 0 {
                assert_eq!(map.remove(&key), model.remove(&key));
            } else {
                assert_eq!(map.set(key, step), model.insert(key, step));
            }
            assert_eq!(map.len(), model.len());
            if versions.len() < 30 {
                versions.push((map, model));
            } else {
                versions[v] = (map, model);
            }
        }
        for (map, model) in &versions {
            for key in 0..3000 {
                assert_eq!(map.get(&key), model.get(&key), "key {key}");
            }
        }
    }

    #[test]
    fn a_clone_is_unchanged_by_writes_to_the_original() {
        let mut a = PersistentMap::new();
        for k in 0..1000u32 {
            a.set(k, k);
        }
        let b = a.clone();
        assert!(a.same_version(&b));
        a.set(5, 0);
        a.remove(&6);
        assert!(!a.same_version(&b));
        assert_eq!((b.get(&5), b.get(&6), b.len()), (Some(&5), Some(&6), 1000));
        assert_eq!((a.get(&5), a.get(&6), a.len()), (Some(&0), None, 999));
    }

    #[test]
    fn colliding_keys_share_a_leaf() {
        let mut map = PersistentMap::new();
        for k in 0..5 {
            map.set(Colliding(k), k);
        }
        assert_eq!(map.len(), 5);
        for k in 0..5 {
            assert_eq!(map.get(&Colliding(k)), Some(&k));
        }
        assert_eq!(map.set(Colliding(3), 30), Some(3));
        assert_eq!(map.remove(&Colliding(0)), Some(0));
        assert_eq!(map.remove(&Colliding(4)), Some(4));
        assert_eq!(map.get(&Colliding(3)), Some(&30));
        assert_eq!(map.get(&Colliding(0)), None);
        for k in [1, 2, 3] {
            assert!(map.remove(&Colliding(k)).is_some());
        }
        assert!(map.is_empty());
    }

    #[test]
    fn removing_collapses_nodes() {
        let mut map = PersistentMap::new();
        for k in 0..100u32 {
            map.set(k, k);
        }
        for k in 1..100u32 {
            map.remove(&k);
        }
        let root = map.root.as_ref().expect("one key left");
        assert_eq!(root.children.len(), 1);
        assert!(matches!(root.children[0], Child::Leaf(_)));
        assert_eq!(map.get(&0), Some(&0));
    }

    #[test]
    fn copied_leaves_are_counted() {
        let mut a = PersistentMap::new();
        for k in 0..100u32 {
            a.set(k, k);
        }
        let (_, record) = Trace::record(TraceLevel::Spans, "Test".to_string(), monotonic_clock, || {
            let mut b = a.clone();
            b.set(7, 70);
            b.set(7, 71);
        });
        assert_eq!(record.expect("recorded").counters.get(Counter::LeafCopies), 1);
    }

    #[test]
    fn the_hasher_is_deterministic() {
        assert_eq!(hash_of(&42u32), hash_of(&42u32));
        assert_ne!(hash_of(&42u32), hash_of(&43u32));
        assert_eq!(MapHasher::default().finish(), FNV_OFFSET ^ (FNV_OFFSET >> FOLD_SHIFT));
    }
}
