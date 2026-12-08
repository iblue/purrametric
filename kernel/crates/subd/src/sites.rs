//! Sites: the places of the points of the refined meshes of all levels, so that points of different levels that are at
//! the same place of the surface have the same name.
//!
//! The vertices of the first refined mesh are the first sites, named by their index. A vertex point is at the site of
//! the vertex it comes from; an edge point is at the middle of the sites at the ends of its edge, and a face point at the
//! middle of the sites of two opposite corners of its face. A site made as a middle is named by the pair of sites it is
//! the middle of, so that the middle of a coarse edge and the point of that edge in the next mesh are one site, and the
//! sites along a coarse side that a finer mesh has points at can be found by halving the side.

use std::collections::BTreeMap;

/// The sites of all levels of one layout.
///
/// Invariant: the sites below `base` are the vertices of the first refined mesh; every site from `base` on is the
/// middle of exactly one pair of sites, kept in `middles` under the pair with the smaller site first. A pair of opposite
/// corners of a face is never the pair of ends of an edge, which holds for every mesh a refinement makes, so a face
/// point never takes the site of an edge point. Established by [`Sites::new`] and [`Sites::middle`].
///
/// # Cost
/// 24 bytes per middle in the map; a lookup is O(log).
#[derive(Clone, Debug)]
pub(crate) struct Sites {
    base: u32,
    middles: BTreeMap<(u32, u32), u32>,
}

impl Sites {
    /// The sites of a layout whose first refined mesh has `base` vertices.
    pub(crate) fn new(base: usize) -> Sites {
        Sites {
            base: u32::try_from(base).expect("a mesh has fewer than u32::MAX vertices"),
            middles: BTreeMap::new(),
        }
    }

    /// The number of vertices of the first refined mesh, the sites that are not middles.
    pub(crate) fn base(&self) -> u32 {
        self.base
    }

    /// The number of sites: the vertices of the first refined mesh and the middles made so far. Every site is below it.
    pub(crate) fn count(&self) -> usize {
        self.base as usize + self.middles.len()
    }

    /// The site in the middle of two sites, made if it does not exist.
    ///
    /// # Cost
    /// O(log sites).
    pub(crate) fn middle(&mut self, a: u32, b: u32) -> u32 {
        let next = self.base + u32::try_from(self.middles.len()).expect("a layout has fewer than u32::MAX sites");
        *self.middles.entry(ordered(a, b)).or_insert(next)
    }

    /// The site in the middle of two sites, if a mesh has a point there.
    ///
    /// # Cost
    /// O(log sites).
    pub(crate) fn find_middle(&self, a: u32, b: u32) -> Option<u32> {
        self.middles.get(&ordered(a, b)).copied()
    }
}

/// The pair with the smaller site first.
fn ordered(a: u32, b: u32) -> (u32, u32) {
    if a < b { (a, b) } else { (b, a) }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_middle_is_named_by_its_pair_in_either_order() {
        let mut sites = Sites::new(10);
        let m = sites.middle(3, 7);
        assert_eq!(sites.middle(7, 3), m);
        assert!(m >= sites.base());
        assert_eq!(sites.find_middle(3, 7), Some(m));
        assert_eq!(sites.find_middle(3, 8), None);
        assert_eq!(sites.count(), 11);
        // The middle of a middle and one of its ends is a further site.
        let n = sites.middle(m, 7);
        assert_ne!(n, m);
        assert_eq!(sites.find_middle(7, m), Some(n));
    }
}
