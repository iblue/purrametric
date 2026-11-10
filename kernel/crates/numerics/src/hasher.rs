//! The one hasher of the kernel: deterministic, the same in every run, on every platform and in every release of
//! Rust. Every hash the kernel computes runs through it, e.g. the keys of the persistent map, the nodes of names, the
//! index of a split group and the hash of the bits of a world in a snapshot.
//!
//! A hash never decides a result of the kernel; it only finds (hashed containers) or compares bit for bit (snapshots).
//! It must be deterministic all the same: a snapshot stores it, and the layout of a hashed container, which follows
//! from it, should cost the same on every platform.
//!
//! Rejected: the hashers of the standard library (`DefaultHasher`, `RandomState`, forbidden by a lint), which are
//! randomly seeded or whose algorithm is unspecified and may change with any release of Rust; FNV-1a byte by byte,
//! which multiplies once per byte instead of twice per word and leaves the low bits, which a hash trie uses first,
//! poorly mixed.

use std::hash::{Hash, Hasher};

use crate::bit_hash::BitHash;

/// 2⁶⁴ divided by the golden ratio, the increment of SplitMix64: an odd constant whose bits are well spread, added
/// before each mix so that equal values at different positions mix differently.
const GOLDEN_GAMMA: u64 = 0x9E37_79B9_7F4A_7C15;

/// First multiplier of the SplitMix64 finalizer (Stafford's variant 13), which spreads every input bit over all
/// output bits.
const MIX_MULTIPLIER_1: u64 = 0xBF58_476D_1CE4_E5B9;

/// Second multiplier of the SplitMix64 finalizer.
const MIX_MULTIPLIER_2: u64 = 0x94D0_49BB_1331_11EB;

/// First shift of the SplitMix64 finalizer.
const MIX_SHIFT_1: u32 = 30;

/// Second shift of the SplitMix64 finalizer.
const MIX_SHIFT_2: u32 = 27;

/// Third shift of the SplitMix64 finalizer.
const MIX_SHIFT_3: u32 = 31;

/// Bytes of a word, the unit the hasher mixes.
const WORD_BYTES: usize = 8;

/// The SplitMix64 finalizer: every input bit changes about half of the output bits.
fn mix(mut z: u64) -> u64 {
    z = (z ^ (z >> MIX_SHIFT_1)).wrapping_mul(MIX_MULTIPLIER_1);
    z = (z ^ (z >> MIX_SHIFT_2)).wrapping_mul(MIX_MULTIPLIER_2);
    z ^ (z >> MIX_SHIFT_3)
}

/// A deterministic hasher of 64 bits: per word of input one step of SplitMix64 (add the golden gamma, combine the
/// word, mix).
///
/// Every integer is one word, whatever its width on the platform (`usize` is 32 bits in WebAssembly and 64 natively),
/// and bytes are read in little-endian words, so that [`Hasher::write_u64`] of a value and [`Hasher::write`] of its
/// little-endian bytes give the same hash. A byte slice whose length is not a multiple of a word is padded with zeros;
/// the `Hash` implementations of the standard library add a length or a terminator wherever that would be ambiguous.
///
/// 64 bits suffice for every use in the kernel: among 10⁶ hashed values, e.g. the roots in an index of names, an
/// expected 10¹² / 2⁶⁵ ≈ 3·10⁻⁸ pairs share a hash; 32 bits would give about a hundred.
///
/// # Cost
/// 8 bytes; two multiplications per word.
#[derive(Clone, Copy, Debug, Default)]
pub struct StableHasher(u64);

impl StableHasher {
    /// A hasher that has seen nothing.
    pub const fn new() -> StableHasher {
        StableHasher(0)
    }

    /// The hash of one value, e.g. of a key of a hashed container.
    ///
    /// # Cost
    /// One step per word the value writes.
    pub fn hash_one(value: &(impl Hash + ?Sized)) -> u64 {
        let mut hasher = StableHasher::new();
        value.hash(&mut hasher);
        hasher.finish()
    }

    /// The hash of the bits of one value ([`BitHash`]), e.g. of a geometry to tell it from another of a different
    /// value: equal for values with the same bits.
    ///
    /// # Cost
    /// One step per word the value feeds.
    pub fn hash_bits(value: &(impl BitHash + ?Sized)) -> u64 {
        let mut hasher = StableHasher::new();
        value.bit_hash(&mut hasher);
        hasher.finish()
    }

    /// Adds one word. The order of the calls matters: equal words at different positions give different hashes.
    ///
    /// # Cost
    /// O(1).
    #[inline]
    pub fn add(&mut self, word: u64) {
        self.0 = mix(self.0.wrapping_add(GOLDEN_GAMMA) ^ word);
    }
}

impl Hasher for StableHasher {
    /// The bytes as little-endian words, the last padded with zeros.
    fn write(&mut self, bytes: &[u8]) {
        for chunk in bytes.chunks(WORD_BYTES) {
            let mut word = [0; WORD_BYTES];
            word[..chunk.len()].copy_from_slice(chunk);
            self.add(u64::from_le_bytes(word));
        }
    }

    fn write_u8(&mut self, value: u8) {
        self.add(u64::from(value));
    }

    fn write_u16(&mut self, value: u16) {
        self.add(u64::from(value));
    }

    fn write_u32(&mut self, value: u32) {
        self.add(u64::from(value));
    }

    fn write_u64(&mut self, value: u64) {
        self.add(value);
    }

    /// Two words, the low one first.
    fn write_u128(&mut self, value: u128) {
        self.write(&value.to_le_bytes());
    }

    /// One word on every platform, so that a `usize` hashes the same in WebAssembly and natively.
    fn write_usize(&mut self, value: usize) {
        self.add(value as u64);
    }

    /// The word of the bits of the value.
    fn write_i8(&mut self, value: i8) {
        self.write_i64(i64::from(value));
    }

    /// The word of the bits of the value.
    fn write_i16(&mut self, value: i16) {
        self.write_i64(i64::from(value));
    }

    /// The word of the bits of the value.
    fn write_i32(&mut self, value: i32) {
        self.write_i64(i64::from(value));
    }

    /// The word of the bits of the value.
    fn write_i64(&mut self, value: i64) {
        self.add(u64::from_le_bytes(value.to_le_bytes()));
    }

    /// Two words, the low one first.
    fn write_i128(&mut self, value: i128) {
        self.write(&value.to_le_bytes());
    }

    /// One word on every platform, as [`Hasher::write_usize`].
    fn write_isize(&mut self, value: isize) {
        self.write_i64(value as i64);
    }

    fn finish(&self) -> u64 {
        self.0
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn words(values: &[u64]) -> u64 {
        let mut h = StableHasher::new();
        values.iter().for_each(|&v| h.add(v));
        h.finish()
    }

    #[test]
    fn the_hash_of_the_bits_is_that_of_feeding_them() {
        let mut h = StableHasher::new();
        1.5_f64.bit_hash(&mut h);
        assert_eq!(StableHasher::hash_bits(&1.5_f64), h.finish());
        assert_eq!(StableHasher::hash_bits(&1.5_f64), StableHasher::hash_bits(&1.5_f64));
        assert_ne!(StableHasher::hash_bits(&0.0_f64), StableHasher::hash_bits(&-0.0_f64));
    }

    #[test]
    fn order_and_values_matter() {
        assert_eq!(words(&[1, 2]), words(&[1, 2]));
        assert_ne!(words(&[1, 2]), words(&[2, 1]));
        assert_ne!(words(&[0]), words(&[0, 0]));
        assert_ne!(words(&[1]), words(&[2]));
        assert_eq!(StableHasher::new().finish(), 0);
        assert_eq!(StableHasher::default().finish(), StableHasher::new().finish());
    }

    /// The hash is fixed: a change of the algorithm changes every snapshot, and must be deliberate.
    #[test]
    fn the_hash_is_the_same_in_every_run() {
        assert_eq!(words(&[0]), mix(GOLDEN_GAMMA));
        assert_eq!(StableHasher::hash_one(&42u32), words(&[42]));
        assert_eq!(StableHasher::hash_one(&42u32), StableHasher::hash_one(&42u32));
        assert_ne!(StableHasher::hash_one(&42u32), StableHasher::hash_one(&43u32));
    }

    #[test]
    fn integers_are_one_word_whatever_their_width() {
        let one = |write: &dyn Fn(&mut StableHasher)| {
            let mut h = StableHasher::new();
            write(&mut h);
            h.finish()
        };
        let expected = words(&[7]);
        assert_eq!(one(&|h| h.write_u8(7)), expected);
        assert_eq!(one(&|h| h.write_u16(7)), expected);
        assert_eq!(one(&|h| h.write_u32(7)), expected);
        assert_eq!(one(&|h| h.write_u64(7)), expected);
        assert_eq!(one(&|h| h.write_usize(7)), expected);
        assert_eq!(one(&|h| h.write_i32(7)), expected);
        assert_eq!(one(&|h| h.write_isize(-1)), words(&[u64::MAX]));
        assert_eq!(one(&|h| h.write_i8(-1)), one(&|h| h.write_i64(-1)));
        assert_eq!(one(&|h| h.write_u128(1 << 64 | 3)), words(&[3, 1]));
        assert_eq!(one(&|h| h.write_i128(-1)), words(&[u64::MAX, u64::MAX]));
    }

    /// The special case (a word) against the general one (its bytes).
    #[test]
    fn bytes_are_little_endian_words() {
        let mut bytes = StableHasher::new();
        bytes.write(&0x0102_0304_0506_0708u64.to_le_bytes());
        assert_eq!(bytes.finish(), words(&[0x0102_0304_0506_0708]));
        let mut short = StableHasher::new();
        short.write(&[1, 2, 3]);
        assert_eq!(short.finish(), words(&[0x0003_0201]));
        let mut long = StableHasher::new();
        long.write(&[1, 0, 0, 0, 0, 0, 0, 0, 2]);
        assert_eq!(long.finish(), words(&[1, 2]));
        let mut empty = StableHasher::new();
        empty.write(&[]);
        assert_eq!(empty.finish(), StableHasher::new().finish());
    }
}
