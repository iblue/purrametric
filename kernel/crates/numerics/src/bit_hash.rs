//! The hash of the bits of values: for comparing results bit for bit without keeping them, e.g. the snapshot of a
//! test against the result of a later run. It decides no geometric question; the one choice it makes is an order among
//! values that are otherwise alike, so that the choice does not depend on addresses or on the order they came in (see
//! [`bit_order`]).
//!
//! Rejected: the `Hash` of the standard library. It must give equal hashes for values that are `==`, and 0.0 and −0.0
//! are `==` with different bits; a geometry that changes the sign of a zero has changed its bits.

use std::cmp::Ordering;
use std::hash::Hasher;

use crate::boxes::Box2;
use crate::hasher::StableHasher;
use crate::matrix3::Mat3;
use crate::transform::Transform;
use crate::vector::{Vec2, Vec3};

/// A value whose bits can be fed into a hasher.
pub trait BitHash {
    /// Feeds the bits of the value into `state`, field by field in the order of their declaration, every number as
    /// its bytes in little-endian order, so that the hash is the same on every platform. Values with the same bits
    /// feed the same bytes; a value that holds a variable number of items feeds their number first.
    fn bit_hash<H: Hasher>(&self, state: &mut H);
}

/// A total order of two values by their bits, the same on every platform and in every run: by the hash of their bits
/// ([`StableHasher::hash_bits`]), and where the hashes are equal, by the bytes they feed, compared lexicographically.
/// Values are equal in it only if they feed the same bytes, so if they have the same bits.
///
/// It means nothing geometric. It serves where one of two values must be taken first the same way whatever order they
/// come in, and neither their addresses nor the order of their creation may decide: e.g. which of two surfaces an
/// intersection takes as its first, so that both orders of a pair give the same bits.
///
/// Decision: the hash first, the bytes only on a tie. Both orders are total and deterministic; the hash costs a pass
/// over each value without an allocation, and two values of different bits share a hash with a probability of 2⁻⁶⁴.
/// Rejected: the bytes alone, which allocate both values on every call, also for two planes, whose intersection costs
/// little more than that.
///
/// # Parameters
/// - `a`: the first value.
/// - `b`: the second value, of the same type.
///
/// # Returns
/// `Less` if `a` comes before `b`, `Greater` if after, `Equal` if both feed the same bytes.
///
/// # Cost
/// One pass over each value; where the hashes are equal (in practice only for values with the same bits) a second
/// pass and an allocation of the bytes of each.
///
/// # Examples
/// ```
/// use std::cmp::Ordering;
///
/// use pm_numerics::{Vec3, bit_order};
///
/// // A total order: one of two different values comes first, whichever is asked first, and a value equals itself.
/// let (p, q) = (Vec3::new(1.0, 2.0, 3.0), Vec3::new(1.0, 2.0, 3.5));
/// assert_ne!(bit_order(&p, &q), Ordering::Equal);
/// assert_eq!(bit_order(&q, &p), bit_order(&p, &q).reverse());
/// assert_eq!(bit_order(&p, &p), Ordering::Equal);
/// ```
pub fn bit_order<T: BitHash + ?Sized>(a: &T, b: &T) -> Ordering {
    StableHasher::hash_bits(a)
        .cmp(&StableHasher::hash_bits(b))
        .then_with(|| FedBytes::of(a).cmp(&FedBytes::of(b)))
}

/// The bytes a value feeds ([`BitHash`]), in their order: what [`bit_order`] compares on a tie of the hashes.
#[derive(Debug, Default, PartialEq, Eq, PartialOrd, Ord)]
struct FedBytes(Vec<u8>);

impl FedBytes {
    /// The bytes `value` feeds.
    fn of<T: BitHash + ?Sized>(value: &T) -> FedBytes {
        let mut bytes = FedBytes::default();
        value.bit_hash(&mut bytes);
        bytes
    }
}

impl Hasher for FedBytes {
    fn write(&mut self, bytes: &[u8]) {
        self.0.extend_from_slice(bytes);
    }

    /// The hash of the bytes; [`BitHash`] only writes, and nothing reads it.
    fn finish(&self) -> u64 {
        StableHasher::hash_one(&self.0)
    }
}

impl BitHash for f64 {
    fn bit_hash<H: Hasher>(&self, state: &mut H) {
        state.write(&self.to_bits().to_le_bytes());
    }
}

impl BitHash for u64 {
    fn bit_hash<H: Hasher>(&self, state: &mut H) {
        state.write(&self.to_le_bytes());
    }
}

impl BitHash for u32 {
    fn bit_hash<H: Hasher>(&self, state: &mut H) {
        state.write(&self.to_le_bytes());
    }
}

impl BitHash for bool {
    fn bit_hash<H: Hasher>(&self, state: &mut H) {
        state.write(&[u8::from(*self)]);
    }
}

impl<T: BitHash> BitHash for Option<T> {
    /// A tag (0 for none, 1 for some), then the value.
    fn bit_hash<H: Hasher>(&self, state: &mut H) {
        self.is_some().bit_hash(state);
        if let Some(value) = self {
            value.bit_hash(state);
        }
    }
}

impl<T: BitHash> BitHash for [T] {
    /// The number of items, then the items in order.
    fn bit_hash<H: Hasher>(&self, state: &mut H) {
        (self.len() as u64).bit_hash(state);
        for item in self {
            item.bit_hash(state);
        }
    }
}

impl BitHash for Vec2 {
    fn bit_hash<H: Hasher>(&self, state: &mut H) {
        self.x.bit_hash(state);
        self.y.bit_hash(state);
    }
}

impl BitHash for Vec3 {
    fn bit_hash<H: Hasher>(&self, state: &mut H) {
        self.x.bit_hash(state);
        self.y.bit_hash(state);
        self.z.bit_hash(state);
    }
}

impl BitHash for Box2 {
    /// The lower corner, then the upper.
    fn bit_hash<H: Hasher>(&self, state: &mut H) {
        self.min.bit_hash(state);
        self.max.bit_hash(state);
    }
}

impl BitHash for Mat3 {
    /// The rows in order.
    fn bit_hash<H: Hasher>(&self, state: &mut H) {
        for i in 0..3 {
            self.row(i).bit_hash(state);
        }
    }
}

impl BitHash for Transform {
    fn bit_hash<H: Hasher>(&self, state: &mut H) {
        self.linear().bit_hash(state);
        self.translation().bit_hash(state);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn bytes<T: BitHash + ?Sized>(value: &T) -> Vec<u8> {
        FedBytes::of(value).0
    }

    #[test]
    fn numbers_feed_their_bits_in_little_endian_order() {
        assert_eq!(bytes(&1.0f64), 1.0f64.to_bits().to_le_bytes().to_vec());
        assert_eq!(bytes(&0x0102_0304u32), vec![4, 3, 2, 1]);
        assert_ne!(bytes(&0.0f64), bytes(&-0.0f64), "the sign of a zero is a bit");
        assert_eq!(bytes(&true), vec![1]);
    }

    #[test]
    fn options_and_slices_are_tagged_and_counted() {
        assert_eq!(bytes(&None::<u32>), vec![0]);
        assert_eq!(bytes(&Some(7u32)), vec![1, 7, 0, 0, 0]);
        let empty: [u32; 0] = [];
        assert_eq!(bytes(&empty[..]), 0u64.to_le_bytes().to_vec());
        assert_ne!(bytes(&[1u32, 2][..]), bytes(&[1u32][..]));
        assert_eq!(
            bytes(&Transform::from_translation(Vec3::X)),
            [bytes(&Mat3::IDENTITY), bytes(&Vec3::X)].concat()
        );
        assert_eq!(
            bytes(&Vec3::new(1.0, 2.0, 3.0)),
            [bytes(&1.0), bytes(&2.0), bytes(&3.0)].concat()
        );
        assert_eq!(bytes(&Vec2::new(1.0, 2.0)), [bytes(&1.0), bytes(&2.0)].concat());
        let range = Box2::new(Vec2::new(0.0, 1.0), Vec2::new(2.0, 3.0));
        assert_eq!(bytes(&range), [bytes(&range.min), bytes(&range.max)].concat());
    }

    #[test]
    fn the_order_of_bits_is_total_antisymmetric_and_equal_only_for_the_same_bits() {
        let values = [0.0, -0.0, 1.0, -1.0, 1e-300, f64::INFINITY, 2.5, 1.0 + f64::EPSILON];
        for x in &values {
            assert_eq!(bit_order(x, x), Ordering::Equal);
            for y in &values {
                let order = bit_order(x, y);
                assert_eq!(bit_order(y, x), order.reverse());
                assert_eq!(order == Ordering::Equal, x.to_bits() == y.to_bits());
            }
        }
        // Transitive: sorting by it gives one order whatever the order given.
        let mut forward = values.to_vec();
        let mut backward: Vec<f64> = values.iter().rev().copied().collect();
        forward.sort_by(bit_order);
        backward.sort_by(bit_order);
        assert_eq!(
            forward.iter().map(|x| x.to_bits()).collect::<Vec<_>>(),
            backward.iter().map(|x| x.to_bits()).collect::<Vec<_>>()
        );
    }

    #[test]
    fn a_tie_of_the_hashes_is_broken_by_the_bytes_in_lexicographic_order() {
        // No two values of the tests share a hash, so the bytes are compared directly: lexicographic, a shorter
        // prefix first, and equal bytes give equal.
        assert_eq!(
            FedBytes::of(&[1u32, 2][..]).cmp(&FedBytes::of(&[1u32, 2][..])),
            Ordering::Equal
        );
        assert_eq!(
            FedBytes::of(&[1u32][..]).cmp(&FedBytes::of(&[2u32][..])),
            Ordering::Less
        );
        assert_eq!(
            FedBytes::of(&Some(1u32)).cmp(&FedBytes::of(&None::<u32>)),
            Ordering::Greater
        );
    }
}
