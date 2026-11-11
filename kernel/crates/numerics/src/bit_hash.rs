//! The hash of the bits of values: for comparing results bit for bit without keeping them, e.g. the snapshot of a
//! test against the result of a later run. It never decides a result of the kernel.
//!
//! Rejected: the `Hash` of the standard library. It must give equal hashes for values that are `==`, and 0.0 and −0.0
//! are `==` with different bits; a geometry that changes the sign of a zero has changed its bits.

use std::hash::Hasher;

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

    /// Collects the bytes fed to it, to see exactly what a value feeds.
    #[derive(Default)]
    struct Bytes(Vec<u8>);

    impl Hasher for Bytes {
        fn write(&mut self, bytes: &[u8]) {
            self.0.extend_from_slice(bytes);
        }

        fn finish(&self) -> u64 {
            0
        }
    }

    fn bytes<T: BitHash + ?Sized>(value: &T) -> Vec<u8> {
        let mut h = Bytes::default();
        value.bit_hash(&mut h);
        h.0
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
    }
}
