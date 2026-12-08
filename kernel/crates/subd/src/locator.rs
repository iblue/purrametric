//! Where the places of a cage lie in the surface: for every cell of the first level and every cell below it the face of the
//! complex it is in and its place in the grid of that face.
//!
//! A cell of level 1 that is refined to level ℓ has 4^(ℓ−1) cells of that level, one per path of ℓ − 1 steps, each step
//! the corner of the parent the child is the quarter at ([`PATH_BITS`](crate::local::PATH_BITS) bits per step). Every one
//! of them is a cell of one face, so the places are a table with 4^(ℓ−1) entries per cell of the first level, found by
//! the number of the cell and its path.

/// The place of a cell of the first level, cut to a level, in a face: the face, the place of the cell in its grid and the
/// corner of the cell that is the origin of the chart of the face.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct CellEntry {
    pub(crate) patch: u32,
    pub(crate) i: u32,
    pub(crate) j: u32,
    pub(crate) corner: u8,
}

/// The face number of an entry that is not set.
const UNSET: u32 = u32::MAX;

/// The places of the cells of a layout in its faces.
///
/// Invariant: `start` has one entry more than there are cells of the first level and rises; the entries of the cell c are
/// `entries[start[c]..start[c + 1]]`, one per path, 4^(level of c − 1) of them. Established by [`Locator::new`].
///
/// # Cost
/// 16 bytes per cell of the final level and 4 per cell of the first; a lookup is O(1), no allocation.
#[derive(Clone, Debug)]
pub(crate) struct Locator {
    start: Vec<u32>,
    entries: Vec<CellEntry>,
}

impl Locator {
    /// The locator of a cage whose cells of the first level are refined to `levels`, with no place set.
    ///
    /// # Parameters
    /// - `levels`: the level of every cell of the first level, from 1.
    ///
    /// # Preconditions
    /// Every level is at least 1, and the cells of the final levels fit in a `u32`.
    ///
    /// # Cost
    /// O(cells of the first level + cells of the final levels).
    pub(crate) fn new(levels: &[u8]) -> Locator {
        let mut start = Vec::with_capacity(levels.len() + 1);
        let mut total = 0u32;
        for &level in levels {
            start.push(total);
            let paths = 1u32
                .checked_shl(crate::local::PATH_BITS * (u32::from(level) - 1))
                .expect("a cell is refined to few enough levels that its paths fit in a u32");
            total = total
                .checked_add(paths)
                .expect("a layout has fewer than u32::MAX cells");
        }
        start.push(total);
        let unset = CellEntry {
            patch: UNSET,
            i: 0,
            j: 0,
            corner: 0,
        };
        Locator {
            start,
            entries: vec![unset; total as usize],
        }
    }

    /// Sets the place of the cell of the first level `root` below the path `path`.
    ///
    /// # Preconditions
    /// The path is one of the cell's level: below 4^(level − 1); the face of the entry is below `u32::MAX`.
    pub(crate) fn set(&mut self, root: u32, path: u32, entry: CellEntry) {
        assert_ne!(entry.patch, UNSET, "a face number is below u32::MAX");
        let at = self.start[root as usize] + path;
        assert!(
            at < self.start[root as usize + 1],
            "the path {path} is a path of the level of the cell {root}"
        );
        self.entries[at as usize] = entry;
    }

    /// The place of the cell of the first level `root` below the path `path`, absent where no face has it.
    ///
    /// # Preconditions
    /// `root` is a cell of the first level.
    ///
    /// # Cost
    /// O(1).
    pub(crate) fn get(&self, root: u32, path: u32) -> Option<&CellEntry> {
        let at = self.start[root as usize].checked_add(path)?;
        if at >= self.start[root as usize + 1] {
            return None;
        }
        Some(&self.entries[at as usize]).filter(|entry| entry.patch != UNSET)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn entry(patch: u32) -> CellEntry {
        CellEntry {
            patch,
            i: 1,
            j: 2,
            corner: 3,
        }
    }

    #[test]
    fn a_cell_has_a_place_per_path_of_its_level() {
        // Level 1 has one path, level 2 four, level 3 sixteen.
        let mut locator = Locator::new(&[1, 2, 3]);
        locator.set(0, 0, entry(10));
        locator.set(1, 3, entry(11));
        locator.set(2, 15, entry(12));
        assert_eq!(locator.get(0, 0), Some(&entry(10)));
        assert_eq!(locator.get(1, 3), Some(&entry(11)));
        assert_eq!(locator.get(2, 15), Some(&entry(12)));
    }

    #[test]
    fn a_place_that_is_not_set_or_beyond_the_paths_of_its_cell_is_absent() {
        let mut locator = Locator::new(&[1, 2]);
        locator.set(1, 2, entry(5));
        assert_eq!(locator.get(0, 0), None);
        assert_eq!(locator.get(1, 1), None);
        // The path 4 is not one of a cell of level 2, and it is not the first path of the next cell either.
        assert_eq!(locator.get(1, 4), None);
        assert_eq!(locator.get(0, 1), None);
    }

    #[test]
    #[should_panic(expected = "is a path of the level of the cell")]
    fn setting_a_path_beyond_the_level_of_the_cell_is_a_bug() {
        Locator::new(&[1, 2]).set(0, 1, entry(0));
    }
}
