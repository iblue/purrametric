//! The arena as a persistent vector: an array with versions whose unchanged parts are shared.
//!
//! A tree whose leaves hold the objects contiguously and whose nodes are shared through `Arc`. A new version shares
//! every unchanged node with the old one. Writing copies only the leaf concerned and the nodes on the path from the
//! root to it (path copying). Leaves are small ([`LEAF_WIDTH`] objects), so a change copies few unchanged objects;
//! inner nodes are wide ([`BRANCH_WIDTH`] children), so the tree stays flat.
//!
//! **IDs belong to the family, not the version.** All versions that arise by cloning from the same arena form a
//! family and share one counter for the next ID. Whoever assigns an ID uses it up for every version of the family; in
//! the other versions its slot stays empty, and an access there is a bug. So that threads do not contend for the
//! counter, every version takes IDs in blocks of a whole leaf.
//!
//! Costs, measured on a realistic world (five arenas for 20,000 faces with about 1.08 KB of topology per face, a
//! history of 300 features each changing 30 faces and creating 20, half clustered and half scattered): 292 KB of new
//! memory and 283 µs per feature, 52 ns for four random `get`s, 147 µs to iterate all edges and lanes. 300 features
//! cost 88 MB instead of 6.4 GB for full copies. Against a plain array: random `get` about 2.6 times slower (use
//! [`Arena::iter`] to visit everything), `get_mut` about 7 times slower because `Arc::make_mut` checks a count on every
//! level, `clone` O(1) instead of O(n).

use std::fmt;
use std::marker::PhantomData;
use std::sync::Arc;
use std::sync::atomic::{AtomicU64, Ordering};

use pm_errors::{Bug, BugKind};
use pm_trace::Module;

use crate::cow::{write_leaf, write_node};
use crate::id::Id;

/// Bits of the index for the slot in a leaf.
///
/// Gives [`LEAF_WIDTH`] = 8. Every change copies a whole leaf, so smaller leaves mean less memory per version, but
/// also more nodes and more cache misses when reading. Measured on the realistic world: 8 needs 58 % less memory per
/// feature than 32 and reads 27 % slower; 4 saves another 27 % but reads 6 % slower and iterates 26 % slower. Depends
/// on the size of the objects (an estimated 32 to 168 bytes).
pub const LEAF_BITS: u32 = 3;

/// Bits of the index per level of inner nodes.
///
/// Gives [`BRANCH_WIDTH`] = 32. Wider nodes make the tree flatter, but every change copies the nodes on the path.
/// Measured: 64 reads 17 % faster and needs 11 % more memory per feature, 16 saves 5 % memory and reads 29 % slower.
/// Hardly depends on the size of the objects, a child is always one pointer.
pub const BRANCH_BITS: u32 = 5;

/// Slots per leaf, 2^[`LEAF_BITS`]; also the number of IDs a version takes from the family at once. A block of
/// exactly one leaf fills the leaf even when several versions take IDs at the same time.
pub const LEAF_WIDTH: usize = 1 << LEAF_BITS;

/// Children per inner node, 2^[`BRANCH_BITS`].
pub const BRANCH_WIDTH: usize = 1 << BRANCH_BITS;

/// Cuts the slot in a leaf from an index.
const LEAF_MASK: usize = LEAF_WIDTH - 1;

/// Cuts the child in an inner node from an index shifted to its level.
const BRANCH_MASK: usize = BRANCH_WIDTH - 1;

/// The `id_count` from which the part rebuilds the family: half of `u32`. As much remains in reserve as was used up
/// to then, i.e. the session so far once more, until a quiet moment for the rebuild comes. Depends on the width of
/// the IDs.
pub const ID_REBUILD_THRESHOLD: u32 = 1 << 31;

/// A leaf: the objects contiguously; a slot is empty if removed, assigned in another version of the family, or not
/// assigned yet.
type Leaf<T> = [Option<T>; LEAF_WIDTH];

/// An inner node. Whether its children are leaves or inner nodes is stored once in the node, not in every child,
/// because all leaves lie at the same depth; a child is therefore one pointer, null for "no child".
#[derive(Clone)]
enum Branch<T> {
    Inner([Option<Arc<Branch<T>>>; BRANCH_WIDTH]),
    Bottom([Option<Arc<Leaf<T>>>; BRANCH_WIDTH]),
}

/// The root: a leaf while the arena spans at most [`LEAF_WIDTH`] IDs, otherwise an inner node.
enum Root<T> {
    Leaf(Arc<Leaf<T>>),
    Branch(Arc<Branch<T>>),
}

impl<T> Clone for Root<T> {
    /// Clones only the `Arc`, so it works for every `T`.
    fn clone(&self) -> Root<T> {
        match self {
            Root::Leaf(l) => Root::Leaf(Arc::clone(l)),
            Root::Branch(b) => Root::Branch(Arc::clone(b)),
        }
    }
}

/// An array of empty slots, also for types that are neither `Copy` nor `Default`.
fn empty<X, const W: usize>() -> [Option<X>; W] {
    std::array::from_fn(|_| None)
}

/// An empty inner node at this level: `Bottom` right above the leaves, `Inner` otherwise.
fn new_branch<T>(shift: u32) -> Branch<T> {
    if shift == LEAF_BITS {
        Branch::Bottom(empty())
    } else {
        Branch::Inner(empty())
    }
}

/// The number of IDs a tree whose root has this shift can hold: [`LEAF_WIDTH`] for a leaf as root, otherwise
/// `BRANCH_WIDTH << shift`. In `u64`, so that it does not overflow on 32-bit platforms such as WebAssembly.
fn capacity(shift: u32) -> u64 {
    if shift == 0 {
        LEAF_WIDTH as u64
    } else {
        (BRANCH_WIDTH as u64) << shift
    }
}

/// The level of the children of a node at level `shift`.
fn child_shift(shift: u32) -> u32 {
    if shift == LEAF_BITS { 0 } else { shift - BRANCH_BITS }
}

/// A change of a slot between an older and a newer version of a family.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum ArenaChange<I> {
    /// Empty in the older, occupied in the newer version.
    Added(I),
    /// Occupied in the older, empty in the newer version.
    Removed(I),
    /// Occupied in both, the objects differ.
    Changed(I),
}

/// All objects of one kind, e.g. all faces, each under an ID. To the outside an array with IDs as indices in which
/// slots may be empty; how it is built inside nobody sees.
///
/// Invariant: `shift` is 0 exactly when the root is a leaf, otherwise the bits below the root, a multiple of
/// [`BRANCH_BITS`] above [`LEAF_BITS`]; every leaf lies at the same depth; no node is empty (an emptied node is
/// removed); `live` is the number of occupied slots; every assigned ID is below the family counter `next_id`, and the
/// block `(next, left)` of this version lies above every ID assigned before it was taken. Established by
/// [`Arena::new`] and kept by every method.
///
/// Whether the arena may be shared between threads follows from `Arc`, `AtomicU64` and `T`: if `T` is thread-safe,
/// so is the arena. `PhantomData<fn() -> I>` binds the ID type without storing an ID and without making the arena's
/// thread safety depend on `I`.
///
/// # Cost
/// 40 bytes inline. A leaf is one allocation of `LEAF_WIDTH` slots plus 16 bytes of counts; an inner node 32 × 8
/// bytes plus the tag and 16 bytes of counts. Heights: up to 8 IDs 1 level, 256 2, 8,192 3, 262,144 4, 2³² 7.
pub struct Arena<I, T> {
    root: Option<Root<T>>,
    shift: u32,
    live: u32,
    next_id: Arc<AtomicU64>,
    block: (u32, u32),
    _id: PhantomData<fn() -> I>,
}

impl<I, T> Clone for Arena<I, T> {
    /// O(1): the tree and the counter of the family are shared, the block is not, so that original and clone never
    /// assign the same ID. IDs left in a block a version drops are used up and never assigned.
    fn clone(&self) -> Arena<I, T> {
        Arena {
            root: self.root.clone(),
            shift: self.shift,
            live: self.live,
            next_id: Arc::clone(&self.next_id),
            block: (0, 0),
            _id: PhantomData,
        }
    }
}

impl<I: Id, T> Default for Arena<I, T> {
    fn default() -> Arena<I, T> {
        Arena::new()
    }
}

impl<I, T> fmt::Debug for Arena<I, T> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Arena")
            .field("live", &self.live)
            .field("shift", &self.shift)
            .finish_non_exhaustive()
    }
}

impl<I: Id, T> Arena<I, T> {
    /// An empty arena that founds a new family.
    pub fn new() -> Arena<I, T> {
        Arena {
            root: None,
            shift: 0,
            live: 0,
            next_id: Arc::new(AtomicU64::new(0)),
            block: (0, 0),
            _id: PhantomData,
        }
    }

    /// The number of IDs the family has assigned so far, including the blocks of all versions; every ID of the family
    /// is smaller. It may grow between two calls while other versions take blocks. Arrays indexed by ID need this many
    /// slots, not [`Arena::live`]: IDs have gaps.
    pub fn id_count(&self) -> u32 {
        // Relaxed: only the number itself is needed; no other data is published through the counter.
        u32::try_from(self.next_id.load(Ordering::Relaxed)).unwrap_or(u32::MAX)
    }

    /// The number of occupied slots of this version.
    pub fn live(&self) -> u32 {
        self.live
    }

    /// The object with this ID.
    ///
    /// # Preconditions
    /// The slot is occupied in this version; otherwise it is a bug ([`BugKind::InvalidId`]): removed, assigned in
    /// another version, or never assigned.
    ///
    /// # Cost
    /// One step per level, no atomic operation; about 8.6 ns at 100,000 objects.
    pub fn get(&self, id: I) -> &T {
        match self.try_get(id) {
            Some(item) => item,
            None => invalid_id::<I>(id),
        }
    }

    /// The object with this ID, empty if the slot is empty in this version.
    ///
    /// The index is first checked against the capacity of the tree; without that the masks would cut off the upper
    /// bits and a too large index would find a wrong object.
    pub fn try_get(&self, id: I) -> Option<&T> {
        let i = u64::from(id.index());
        if i >= capacity(self.shift) {
            return None;
        }
        let i = i as usize;
        let mut branch = match self.root.as_ref()? {
            Root::Leaf(l) => return l[i & LEAF_MASK].as_ref(),
            Root::Branch(b) => b,
        };
        let mut shift = self.shift;
        loop {
            let k = (i >> shift) & BRANCH_MASK;
            match &**branch {
                Branch::Inner(children) => {
                    branch = children[k].as_ref()?;
                    shift -= BRANCH_BITS;
                }
                Branch::Bottom(children) => return children[k].as_ref()?[i & LEAF_MASK].as_ref(),
            }
        }
    }

    /// Every occupied slot in ascending order of the ID, without copying. Missing subtrees are skipped.
    ///
    /// Walks the tree once per leaf and then the slots of the leaf as a plain loop over an array, which the compiler
    /// optimizes well; an iterator that went through the tree for every object was 2.5 times slower.
    ///
    /// # Cost
    /// One allocation for a stack of one frame per level; about 89 µs for 100,000 objects (a plain array 69 µs).
    pub fn iter(&self) -> impl Iterator<Item = (I, &T)> + '_ {
        let mut leaves = Leaves {
            stack: Vec::new(),
            root_leaf: None,
        };
        match &self.root {
            None => {}
            Some(Root::Leaf(l)) => leaves.root_leaf = Some(&**l),
            Some(Root::Branch(b)) => leaves.stack.push((&**b, 0, self.shift, 0)),
        }
        leaves.flat_map(|(base, leaf)| {
            leaf.iter().enumerate().filter_map(move |(k, slot)| {
                slot.as_ref()
                    .map(|item| (I::from_index((base + k as u64) as u32), item))
            })
        })
    }

    /// True if both belong to the same family and share the same tree: one is an unchanged clone of the other.
    pub fn same_version(&self, other: &Arena<I, T>) -> bool {
        self.same_family(other)
            && match (&self.root, &other.root) {
                (None, None) => true,
                (Some(Root::Branch(a)), Some(Root::Branch(b))) => Arc::ptr_eq(a, b),
                (Some(Root::Leaf(a)), Some(Root::Leaf(b))) => Arc::ptr_eq(a, b),
                _ => false,
            }
    }

    /// True if both belong to the same family, i.e. share the counter of the next ID.
    pub fn same_family(&self, other: &Arena<I, T>) -> bool {
        Arc::ptr_eq(&self.next_id, &other.next_id)
    }
}

/// Raises [`BugKind::InvalidId`] for an access to an empty slot.
#[cold]
#[track_caller]
fn invalid_id<I: Id>(id: I) -> ! {
    let detail = format!(
        "access to the empty slot {} of an arena of {}",
        id.index(),
        std::any::type_name::<I>()
    );
    Bug::raise(BugKind::InvalidId, Module::Arena, Vec::new(), detail)
}

/// An iterator over the existing leaves with the index of their first slot. Indices are `u64`, because the children
/// of the top level of a full tree reach beyond `u32` (and `usize` on 32-bit platforms) even where they are empty.
struct Leaves<'a, T> {
    /// Node, first index below it, shift, next child.
    stack: Vec<(&'a Branch<T>, u64, u32, usize)>,
    /// The root if it is a leaf.
    root_leaf: Option<&'a Leaf<T>>,
}

impl<'a, T> Iterator for Leaves<'a, T> {
    type Item = (u64, &'a Leaf<T>);

    fn next(&mut self) -> Option<Self::Item> {
        if let Some(leaf) = self.root_leaf.take() {
            return Some((0, leaf));
        }
        loop {
            let (node, base, shift, k) = self.stack.last_mut()?;
            if *k == BRANCH_WIDTH {
                self.stack.pop();
                continue;
            }
            let (node, child, shift) = (*node, *k, *shift);
            let child_base = *base + ((child as u64) << shift);
            *k += 1;
            match node {
                Branch::Inner(children) => {
                    if let Some(b) = &children[child] {
                        self.stack.push((&**b, child_base, shift - BRANCH_BITS, 0));
                    }
                }
                Branch::Bottom(children) => {
                    if let Some(leaf) = &children[child] {
                        return Some((child_base, &**leaf));
                    }
                }
            }
        }
    }
}

impl<I: Id, T: Clone> Arena<I, T> {
    /// Appends `item` and returns its ID, which is new in the whole family. Copies path and leaf if they are shared.
    ///
    /// When the block of this version is used up, one atomic addition takes the next block of [`LEAF_WIDTH`] IDs from
    /// the counter of the family; blocks always begin at the boundary of a leaf. If the ID does not fit into the tree,
    /// a new root is put above the old one, which becomes its first child, until it fits.
    ///
    /// # Preconditions
    /// The family has assigned fewer than `u32::MAX` − [`LEAF_WIDTH`] IDs; the part rebuilds the family long before,
    /// at [`ID_REBUILD_THRESHOLD`].
    ///
    /// # Cost
    /// About 73 ns; with 8 threads appending to their own versions of the same base 145 ns, because they write the
    /// same counters.
    pub fn insert(&mut self, item: T) -> I {
        if self.block.1 == 0 {
            let start = self.next_id.fetch_add(LEAF_WIDTH as u64, Ordering::Relaxed);
            let end = start + LEAF_WIDTH as u64;
            assert!(
                end <= u64::from(u32::MAX),
                "the arena's family has used up the IDs of u32"
            );
            self.block = (start as u32, LEAF_WIDTH as u32);
        }
        let i = self.block.0;
        self.block = (i + 1, self.block.1 - 1);
        while u64::from(i) >= capacity(self.shift) {
            self.grow();
        }
        *self.slot_mut(i, true).expect("a slot is created on the way") = Some(item);
        self.live += 1;
        I::from_index(i)
    }

    /// A new root above the old one, which becomes its first child; the old root is moved, not copied, and stays
    /// shared with other versions. An empty arena only grows its shift; nodes arise when a slot is created.
    fn grow(&mut self) {
        self.root = self.root.take().map(|old| {
            let top = match old {
                Root::Leaf(l) => {
                    let mut children = empty();
                    children[0] = Some(l);
                    Branch::Bottom(children)
                }
                Root::Branch(b) => {
                    let mut children = empty();
                    children[0] = Some(b);
                    Branch::Inner(children)
                }
            };
            Root::Branch(Arc::new(top))
        });
        self.shift = if self.shift == 0 {
            LEAF_BITS
        } else {
            self.shift + BRANCH_BITS
        };
    }

    /// Writable access to the object with this ID. Copies leaf and path if they are shared with another version; it
    /// first checks the slot, so a wrong ID copies nothing before it fails.
    ///
    /// # Preconditions
    /// The slot is occupied in this version, otherwise a bug ([`BugKind::InvalidId`]).
    ///
    /// # Cost
    /// About 23 ns without copying (a plain array 3.1 ns), because every level checks a count atomically.
    pub fn get_mut(&mut self, id: I) -> &mut T {
        if self.try_get(id).is_none() {
            invalid_id::<I>(id);
        }
        self.slot_mut(id.index(), false)
            .and_then(Option::as_mut)
            .expect("the slot was found occupied by try_get")
    }

    /// The slot of index `i`. With `create`, missing nodes are created empty; otherwise empty if the path is missing.
    fn slot_mut(&mut self, i: u32, create: bool) -> Option<&mut Option<T>> {
        let i = i as usize;
        let shift = self.shift;
        if self.root.is_none() {
            if !create {
                return None;
            }
            self.root = Some(if shift == 0 {
                Root::Leaf(Arc::new(empty()))
            } else {
                Root::Branch(Arc::new(new_branch(shift)))
            });
        }
        let mut branch = match self.root.as_mut()? {
            Root::Leaf(l) => return Some(&mut write_leaf(l)[i & LEAF_MASK]),
            Root::Branch(b) => b,
        };
        let mut shift = shift;
        loop {
            let k = (i >> shift) & BRANCH_MASK;
            match write_node(branch) {
                Branch::Inner(children) => {
                    shift -= BRANCH_BITS;
                    if children[k].is_none() {
                        if !create {
                            return None;
                        }
                        children[k] = Some(Arc::new(new_branch(shift)));
                    }
                    branch = children[k].as_mut()?;
                }
                Branch::Bottom(children) => {
                    if children[k].is_none() {
                        if !create {
                            return None;
                        }
                        children[k] = Some(Arc::new(empty()));
                    }
                    return Some(&mut write_leaf(children[k].as_mut()?)[i & LEAF_MASK]);
                }
            }
        }
    }

    /// Empties the slot and returns the object. The ID stays used up and is never assigned again. A leaf or node that
    /// becomes empty is removed from its parent; an empty root leaves the version without a tree (the shift stays).
    /// Otherwise the empty slot costs the memory of an object until [`Arena::compact`].
    ///
    /// # Preconditions
    /// The slot is occupied in this version, otherwise a bug ([`BugKind::InvalidId`]).
    ///
    /// # Cost
    /// As `get_mut`, plus a look at 8 slots or 32 children per level to detect emptiness.
    pub fn remove(&mut self, id: I) -> T {
        if self.try_get(id).is_none() {
            invalid_id::<I>(id);
        }
        let i = id.index() as usize;
        let (item, now_empty) = match self.root.as_mut().expect("an occupied slot has a root") {
            Root::Leaf(l) => take_leaf(l, i),
            Root::Branch(b) => take_branch(b, i, self.shift),
        };
        if now_empty {
            self.root = None;
        }
        self.live -= 1;
        item
    }

    /// A new arena without empty slots, and the mapping old ID → new ID (empty for IDs without an object), with an
    /// entry for every old ID up to the last occupied one.
    ///
    /// The new arena founds a new family: its IDs begin at 0 again and have nothing to do with those of the old
    /// family; IDs of the old family are converted only through the mapping. Because every ID may change, the result
    /// shares no node with other versions. Objects in nodes no other version shares are moved instead of copied
    /// (that is why it consumes the arena). Useful only when no old versions are needed any more, e.g. when saving.
    ///
    /// # Cost
    /// O(live), a full copy of the occupied objects.
    pub fn compact(self) -> (Arena<I, T>, Vec<Option<I>>) {
        let mut out = Arena::new();
        let mut map: Vec<Option<I>> = Vec::new();
        let mut put = |old: usize, item: T| {
            map.resize(old + 1, None);
            map[old] = Some(out.insert(item));
        };
        match self.root {
            None => {}
            Some(Root::Leaf(l)) => drain_leaf(l, 0, &mut put),
            Some(Root::Branch(b)) => drain_branch(b, 0, self.shift, &mut put),
        }
        (out, map)
    }
}

/// Hands every object of the leaf with its index to `f`: moved if the leaf is not shared, cloned otherwise.
fn drain_leaf<T: Clone>(leaf: Arc<Leaf<T>>, base: usize, f: &mut impl FnMut(usize, T)) {
    match Arc::try_unwrap(leaf) {
        Ok(slots) => {
            for (k, slot) in slots.into_iter().enumerate() {
                if let Some(x) = slot {
                    f(base + k, x);
                }
            }
        }
        Err(shared) => {
            for (k, slot) in shared.iter().enumerate() {
                if let Some(x) = slot {
                    f(base + k, x.clone());
                }
            }
        }
    }
}

fn drain_branch<T: Clone>(branch: Arc<Branch<T>>, base: usize, shift: u32, f: &mut impl FnMut(usize, T)) {
    match Arc::try_unwrap(branch).unwrap_or_else(|shared| (*shared).clone()) {
        Branch::Inner(children) => {
            for (k, child) in children.into_iter().enumerate() {
                if let Some(b) = child {
                    drain_branch(b, base + (k << shift), shift - BRANCH_BITS, f);
                }
            }
        }
        Branch::Bottom(children) => {
            for (k, child) in children.into_iter().enumerate() {
                if let Some(l) = child {
                    drain_leaf(l, base + (k << shift), f);
                }
            }
        }
    }
}

/// Takes object `i` out of the leaf. Returns it and whether the leaf is empty afterwards.
fn take_leaf<T: Clone>(leaf: &mut Arc<Leaf<T>>, i: usize) -> (T, bool) {
    let slots = write_leaf(leaf);
    let item = slots[i & LEAF_MASK]
        .take()
        .expect("the slot was found occupied by try_get");
    (item, slots.iter().all(Option::is_none))
}

/// Takes object `i` out of the subtree; empty children are removed. Returns it and whether the subtree is empty.
fn take_branch<T: Clone>(branch: &mut Arc<Branch<T>>, i: usize, shift: u32) -> (T, bool) {
    let k = (i >> shift) & BRANCH_MASK;
    let missing = "the path to an occupied slot exists";
    match write_node(branch) {
        Branch::Inner(children) => {
            let (item, child_empty) = take_branch(children[k].as_mut().expect(missing), i, shift - BRANCH_BITS);
            if child_empty {
                children[k] = None;
            }
            (item, children.iter().all(Option::is_none))
        }
        Branch::Bottom(children) => {
            let (item, child_empty) = take_leaf(children[k].as_mut().expect(missing), i);
            if child_empty {
                children[k] = None;
            }
            (item, children.iter().all(Option::is_none))
        }
    }
}

/// A node of one version seen at a level of the comparison in [`Arena::diff`]. A version with a lower tree is seen,
/// on the higher levels, as if its root were the first child (the tree grows that way when appending).
enum View<'a, T> {
    Empty,
    Leaf(&'a Arc<Leaf<T>>),
    Branch(&'a Arc<Branch<T>>),
    /// A level above the real root, whose child 0 leads down to it.
    Above(&'a Root<T>, u32),
}

impl<T> Clone for View<'_, T> {
    fn clone(&self) -> Self {
        *self
    }
}

impl<T> Copy for View<'_, T> {}

impl<'a, T> View<'a, T> {
    /// The view of a whole version at the level `shift` ≥ its own shift.
    fn of(root: &'a Option<Root<T>>, own_shift: u32, shift: u32) -> View<'a, T> {
        match root {
            None => View::Empty,
            Some(root) if own_shift == shift => View::root(root),
            Some(root) => View::Above(root, own_shift),
        }
    }

    fn root(root: &'a Root<T>) -> View<'a, T> {
        match root {
            Root::Leaf(l) => View::Leaf(l),
            Root::Branch(b) => View::Branch(b),
        }
    }

    /// Child `k` of this view at level `shift` > 0.
    fn child(self, k: usize, shift: u32) -> View<'a, T> {
        match self {
            View::Empty | View::Leaf(_) => View::Empty,
            View::Branch(b) => match &**b {
                Branch::Inner(children) => children[k].as_ref().map_or(View::Empty, View::Branch),
                Branch::Bottom(children) => children[k].as_ref().map_or(View::Empty, View::Leaf),
            },
            View::Above(root, own_shift) => {
                if k != 0 {
                    View::Empty
                } else if child_shift(shift) == own_shift {
                    View::root(root)
                } else {
                    View::Above(root, own_shift)
                }
            }
        }
    }

    /// Slot `k` of this view at the level of the leaves.
    fn slot(self, k: usize) -> Option<&'a T> {
        match self {
            View::Leaf(l) => l[k].as_ref(),
            _ => None,
        }
    }

    /// True if both views are the same node, so the whole subtree is unchanged.
    fn same(self, other: View<'a, T>) -> bool {
        match (self, other) {
            (View::Empty, View::Empty) => true,
            (View::Leaf(a), View::Leaf(b)) => Arc::ptr_eq(a, b),
            (View::Branch(a), View::Branch(b)) => Arc::ptr_eq(a, b),
            (View::Above(a, sa), View::Above(b, sb)) => sa == sb && View::root(a).same(View::root(b)),
            _ => false,
        }
    }
}

impl<I: Id, T: PartialEq> Arena<I, T> {
    /// Every slot in which `self` differs from `older`, in ascending order of the ID, e.g. so that naming at the end
    /// of a feature handles only the changed objects.
    ///
    /// Walks both trees from the root at once. Where both point at the same node, the whole subtree is unchanged and
    /// skipped; otherwise the children are compared, in a leaf every slot: empty in the older and occupied in the
    /// newer version is `Added`, the other way round `Removed`, occupied in both `Changed` if the objects differ.
    /// Objects are compared with `==`, because a copied leaf also holds the objects that did not change. A version
    /// with more levels is compared as if the root of the other were its first child.
    ///
    /// # Preconditions
    /// `older` belongs to the same family.
    ///
    /// # Cost
    /// O(changed leaves · (`LEAF_WIDTH` + height)), independent of the size of the arena, because path copying copies
    /// exactly the leaves and nodes in which something changed. One allocation for the result.
    pub fn diff(&self, older: &Arena<I, T>) -> Vec<ArenaChange<I>> {
        assert!(self.same_family(older), "diff compares versions of the same family");
        let shift = self.shift.max(older.shift);
        let mut changes = Vec::new();
        diff_views(
            View::of(&self.root, self.shift, shift),
            View::of(&older.root, older.shift, shift),
            shift,
            0,
            &mut changes,
        );
        changes
    }
}

fn diff_views<I: Id, T: PartialEq>(
    new: View<'_, T>,
    old: View<'_, T>,
    shift: u32,
    base: u64,
    out: &mut Vec<ArenaChange<I>>,
) {
    if new.same(old) {
        return;
    }
    if shift == 0 {
        for k in 0..LEAF_WIDTH {
            let id = || I::from_index((base + k as u64) as u32);
            match (new.slot(k), old.slot(k)) {
                (Some(_), None) => out.push(ArenaChange::Added(id())),
                (None, Some(_)) => out.push(ArenaChange::Removed(id())),
                (Some(a), Some(b)) if a != b => out.push(ArenaChange::Changed(id())),
                _ => {}
            }
        }
        return;
    }
    let below = child_shift(shift);
    for k in 0..BRANCH_WIDTH {
        diff_views(
            new.child(k, shift),
            old.child(k, shift),
            below,
            base + ((k as u64) << shift),
            out,
        );
    }
}
