//! The hash of a name node: computed once when the node is created, from the hashes of its children.
//!
//! It speeds up equality and the persistent map but decides no result: different hashes prove different names, equal
//! hashes prove nothing. The procedure is not part of the file format; hashes are never stored and may be computed
//! differently in every version.

/// 2⁶⁴ divided by the golden ratio, the increment of SplitMix64: an odd constant whose bits are well spread, added
/// before each mix so that equal values at different positions mix differently.
const GOLDEN_GAMMA: u64 = 0x9E37_79B9_7F4A_7C15;

/// First multiplier of the SplitMix64 finalizer (Stafford's variant 13), which spreads every input bit over all
/// output bits.
const MIX_MULTIPLIER_1: u64 = 0xBF58_476D_1CE4_E5B9;

/// Second multiplier of the SplitMix64 finalizer.
const MIX_MULTIPLIER_2: u64 = 0x94D0_49BB_1331_11EB;

/// Shifts of the SplitMix64 finalizer.
const MIX_SHIFT_1: u32 = 30;
const MIX_SHIFT_2: u32 = 27;
const MIX_SHIFT_3: u32 = 31;

fn mix(mut z: u64) -> u64 {
    z = (z ^ (z >> MIX_SHIFT_1)).wrapping_mul(MIX_MULTIPLIER_1);
    z = (z ^ (z >> MIX_SHIFT_2)).wrapping_mul(MIX_MULTIPLIER_2);
    z ^ (z >> MIX_SHIFT_3)
}

/// Accumulates the attributes of a node in the order of their declaration.
pub(crate) struct NodeHasher(u64);

impl NodeHasher {
    /// A hasher for a node of the variant with this fixed value.
    pub(crate) fn new(variant: u8) -> NodeHasher {
        let mut h = NodeHasher(0);
        h.add(u64::from(variant));
        h
    }

    /// Adds one attribute. The order of the calls matters.
    pub(crate) fn add(&mut self, value: u64) {
        self.0 = mix(self.0.wrapping_add(GOLDEN_GAMMA) ^ value);
    }

    pub(crate) fn finish(self) -> u64 {
        self.0
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn order_and_values_matter() {
        let hash = |values: &[u64]| {
            let mut h = NodeHasher::new(1);
            values.iter().for_each(|&v| h.add(v));
            h.finish()
        };
        assert_eq!(hash(&[1, 2]), hash(&[1, 2]));
        assert_ne!(hash(&[1, 2]), hash(&[2, 1]));
        assert_ne!(hash(&[0]), hash(&[0, 0]));
        assert_ne!(NodeHasher::new(1).finish(), NodeHasher::new(2).finish());
    }
}
