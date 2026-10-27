//! Short lists that live inside the object up to a fixed number of elements and on the heap beyond it.
//!
//! The lists downwards in the topology are short (a loop has 4 to 5 lanes, a vertex 3 edges), so the great majority
//! of objects needs no allocation of its own: a leaf of the arena is copied as a whole, and reading does not jump
//! through a pointer.

use std::fmt;

/// A list of `Copy` elements with room for `N` of them inside the list; longer lists live on the heap.
///
/// Invariant: `Inline` holds 1 to `N` elements (`len` of them, the slots beyond `len` hold copies of elements and are
/// never read); `Heap` holds any number. Established by the methods, which never leave `Inline` with zero elements.
///
/// Equality compares the elements in order, independent of where they live.
///
/// The heap branch is a boxed slice (pointer and length, no capacity), so that it is no larger than the inline branch
/// for small `N`: lists beyond `N` are rare, and every insertion or removal there reallocates the slice. Rejected: a
/// `Vec` on the heap, which grows by doubling but costs 8 bytes more in every list (32 instead of 24 for four IDs).
///
/// # Cost
/// 8 bytes for the tag and the length plus the larger of N × size of `T` and 16 bytes; e.g. 24 bytes for two or four
/// IDs, 40 for eight. No allocation up to `N` elements; beyond it one allocation per insertion or removal.
#[derive(Clone)]
pub struct SmallList<T: Copy, const N: usize> {
    repr: Repr<T, N>,
}

#[derive(Clone)]
enum Repr<T: Copy, const N: usize> {
    Empty,
    Inline { len: u8, items: [T; N] },
    Heap(Box<[T]>),
}

impl<T: Copy, const N: usize> SmallList<T, N> {
    /// The inline length is stored in a `u8`.
    const FITS: () = assert!(
        N >= 1 && N <= u8::MAX as usize,
        "an inline list holds 1 to 255 elements"
    );

    /// The empty list.
    pub const fn new() -> SmallList<T, N> {
        let () = Self::FITS;
        SmallList { repr: Repr::Empty }
    }

    /// The list with the elements of `items`, in order.
    ///
    /// # Cost
    /// O(len); one allocation if longer than `N`, none otherwise.
    pub fn from_slice(items: &[T]) -> SmallList<T, N> {
        let () = Self::FITS;
        let repr = match items {
            [] => Repr::Empty,
            [first, ..] if items.len() <= N => {
                let mut inline = [*first; N];
                inline[..items.len()].copy_from_slice(items);
                Repr::Inline {
                    len: items.len() as u8,
                    items: inline,
                }
            }
            _ => Repr::Heap(items.into()),
        };
        SmallList { repr }
    }

    /// The elements in order.
    pub fn as_slice(&self) -> &[T] {
        match &self.repr {
            Repr::Empty => &[],
            Repr::Inline { len, items } => &items[..*len as usize],
            Repr::Heap(v) => v,
        }
    }

    /// The number of elements.
    pub fn len(&self) -> usize {
        self.as_slice().len()
    }

    /// True if the list has no element.
    pub fn is_empty(&self) -> bool {
        self.len() == 0
    }

    /// The elements in order, by value.
    pub fn iter(&self) -> std::iter::Copied<std::slice::Iter<'_, T>> {
        self.as_slice().iter().copied()
    }

    /// The element at `i`.
    ///
    /// # Preconditions
    /// `i` < len.
    pub fn get(&self, i: usize) -> T {
        self.as_slice()[i]
    }

    /// The elements as a mutable slice, to change elements in place.
    fn as_mut_slice(&mut self) -> &mut [T] {
        match &mut self.repr {
            Repr::Empty => &mut [],
            Repr::Inline { len, items } => &mut items[..*len as usize],
            Repr::Heap(v) => v,
        }
    }

    /// Replaces the element at `i`.
    ///
    /// # Preconditions
    /// `i` < len.
    pub fn set(&mut self, i: usize, item: T) {
        self.as_mut_slice()[i] = item;
    }

    /// Appends `item`.
    ///
    /// # Cost
    /// O(1) inline; on the heap O(len) and one allocation, so a long list is built at once with
    /// [`SmallList::from_slice`].
    pub fn push(&mut self, item: T) {
        let len = self.len();
        self.insert(len, item);
    }

    /// Inserts `item` at `i`, shifting the elements from `i` on by one.
    ///
    /// # Preconditions
    /// `i` ≤ len.
    ///
    /// # Cost
    /// O(len).
    pub fn insert(&mut self, i: usize, item: T) {
        let len = self.len();
        assert!(i <= len, "insertion at {i} into a list of {len}");
        match &mut self.repr {
            Repr::Empty => {
                self.repr = Repr::Inline {
                    len: 1,
                    items: [item; N],
                };
            }
            Repr::Inline { len: n, items } if (*n as usize) < N => {
                let n_now = *n as usize;
                items.copy_within(i..n_now, i + 1);
                items[i] = item;
                *n += 1;
            }
            Repr::Inline { items, .. } => {
                let mut v = Vec::with_capacity(N + 1);
                v.extend_from_slice(&items[..i]);
                v.push(item);
                v.extend_from_slice(&items[i..]);
                self.repr = Repr::Heap(v.into_boxed_slice());
            }
            Repr::Heap(old) => {
                let mut v = Vec::with_capacity(old.len() + 1);
                v.extend_from_slice(&old[..i]);
                v.push(item);
                v.extend_from_slice(&old[i..]);
                *old = v.into_boxed_slice();
            }
        }
    }

    /// Removes and returns the element at `i`, shifting the later elements down by one.
    ///
    /// # Preconditions
    /// `i` < len.
    ///
    /// # Cost
    /// O(len); on the heap one allocation. A list on the heap stays there.
    pub fn remove(&mut self, i: usize) -> T {
        let len = self.len();
        assert!(i < len, "removal at {i} from a list of {len}");
        match &mut self.repr {
            Repr::Empty => unreachable!("a list with elements is not empty"),
            Repr::Inline { len: n, items } => {
                let item = items[i];
                let n_now = *n as usize;
                items.copy_within(i + 1..n_now, i);
                if n_now == 1 {
                    self.repr = Repr::Empty;
                } else {
                    *n -= 1;
                }
                item
            }
            Repr::Heap(old) => {
                let item = old[i];
                let mut v = Vec::with_capacity(old.len() - 1);
                v.extend_from_slice(&old[..i]);
                v.extend_from_slice(&old[i + 1..]);
                *old = v.into_boxed_slice();
                item
            }
        }
    }

    /// Reverses the order of the elements.
    pub fn reverse(&mut self) {
        self.as_mut_slice().reverse();
    }

    /// Replaces every element by `f` of it, e.g. to rewrite IDs.
    pub fn map_in_place(&mut self, mut f: impl FnMut(T) -> T) {
        for item in self.as_mut_slice() {
            *item = f(*item);
        }
    }
}

impl<T: Copy + PartialEq, const N: usize> SmallList<T, N> {
    /// The index of the first element equal to `item`.
    ///
    /// # Cost
    /// O(len).
    pub fn position(&self, item: T) -> Option<usize> {
        self.as_slice().iter().position(|&x| x == item)
    }

    /// True if an element equals `item`.
    pub fn contains(&self, item: T) -> bool {
        self.position(item).is_some()
    }
}

impl<T: Copy, const N: usize> Default for SmallList<T, N> {
    fn default() -> SmallList<T, N> {
        SmallList::new()
    }
}

impl<T: Copy + PartialEq, const N: usize> PartialEq for SmallList<T, N> {
    fn eq(&self, other: &SmallList<T, N>) -> bool {
        self.as_slice() == other.as_slice()
    }
}

impl<T: Copy + fmt::Debug, const N: usize> fmt::Debug for SmallList<T, N> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_list().entries(self.as_slice()).finish()
    }
}

#[cfg(test)]
mod tests {
    use std::num::NonZeroU32;

    use super::*;

    type List = SmallList<u32, 3>;

    #[test]
    fn grows_onto_the_heap_and_keeps_the_order() {
        let mut list = List::new();
        assert!(list.is_empty());
        for i in 0..5 {
            list.push(i);
        }
        assert_eq!(list.as_slice(), &[0, 1, 2, 3, 4]);
        list.insert(0, 9);
        assert_eq!(list.remove(2), 1);
        assert_eq!(list.as_slice(), &[9, 0, 2, 3, 4]);
        assert_eq!(list.position(3), Some(3));
        assert!(!list.contains(7));
    }

    #[test]
    fn a_list_from_a_slice_is_the_list_built_by_pushing_inline_or_on_the_heap() {
        for n in 0..8 {
            let items: Vec<u32> = (0..n).collect();
            let mut pushed = List::new();
            for &i in &items {
                pushed.push(i);
            }
            let from = List::from_slice(&items);
            assert_eq!(from, pushed);
            assert_eq!(from.as_slice(), &items[..]);
        }
        assert!(List::from_slice(&[]).is_empty());
        assert!(matches!(List::from_slice(&[1, 2, 3]).repr, Repr::Inline { len: 3, .. }));
        assert!(matches!(List::from_slice(&[1, 2, 3, 4]).repr, Repr::Heap(_)));
    }

    #[test]
    fn inline_insert_remove_reverse() {
        let mut list = List::from_slice(&[1, 2]);
        list.insert(1, 5);
        assert_eq!(list.as_slice(), &[1, 5, 2]);
        list.reverse();
        assert_eq!(list.as_slice(), &[2, 5, 1]);
        list.set(0, 7);
        assert_eq!(list.get(0), 7);
        assert_eq!(list.remove(0), 7);
        assert_eq!(list.remove(1), 1);
        assert_eq!(list.remove(0), 5);
        assert!(list.is_empty());
        list.map_in_place(|x| x + 1);
        assert!(list.is_empty());
    }

    #[test]
    fn equality_ignores_the_unused_slots_and_the_place() {
        let mut a = List::from_slice(&[1, 2, 3]);
        a.remove(2);
        let b = List::from_slice(&[1, 2]);
        assert_eq!(a, b);
        let mut heap = List::from_slice(&[1, 2, 3, 4]);
        heap.remove(3);
        heap.remove(2);
        assert_eq!(heap, b);
        assert_ne!(heap, List::new());
    }

    #[test]
    fn eight_ids_fit_in_forty_bytes() {
        assert!(std::mem::size_of::<SmallList<NonZeroU32, 8>>() <= 40);
        assert!(std::mem::size_of::<SmallList<NonZeroU32, 4>>() <= 24);
        assert!(std::mem::size_of::<SmallList<NonZeroU32, 2>>() <= 24);
    }

    #[test]
    #[should_panic(expected = "removal at 0")]
    fn removing_from_an_empty_list_is_a_bug() {
        List::new().remove(0);
    }
}
