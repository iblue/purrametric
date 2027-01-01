//! Integration sites of a scalar field on an adaptive mesh. All cells of a
//! leaf with the same role share one site, so a pass over a field costs as
//! much as the mesh has leaves, not as much as the lattice has cells.

use super::{Fem, Structure};

/// One volume and one leaf per site and the site of every lattice cell. A
/// cell without a site or without a leaf has the entry `usize::MAX`.
#[derive(Clone, Debug)]
pub(crate) struct Sites {
    leaf: Vec<usize>,
    volume: Vec<f64>,
    of: Vec<usize>,
}

impl Sites {
    /// One site per lattice cell, in the order of the cells.
    pub(crate) fn cells(fem: &Fem, system: &Structure) -> Self {
        let n = fem.leaves().len();
        Self {
            leaf: fem.leaves().to_vec(),
            volume: (0..n).map(|i| system.volume(i)).collect(),
            of: (0..n).collect(),
        }
    }

    /// At most two sites per leaf, one for each role of its cells. A cell
    /// without a role belongs to no site. The sites follow the lattice
    /// order of their first cells.
    pub(crate) fn merged(fem: &Fem, system: &Structure, role: impl Fn(usize) -> Option<bool>) -> Self {
        let mut index = vec![[usize::MAX; 2]; fem.count()];
        let mut sites = Self {
            leaf: Vec::with_capacity(fem.count()),
            volume: Vec::with_capacity(fem.count()),
            of: vec![usize::MAX; fem.leaves().len()],
        };
        for (i, &leaf) in fem.leaves().iter().enumerate() {
            let Some(second) = role(i) else { continue };
            let slot = &mut index[leaf][usize::from(second)];
            if *slot == usize::MAX {
                *slot = sites.leaf.len();
                sites.leaf.push(leaf);
                sites.volume.push(0.0);
            }
            sites.volume[*slot] += system.volume(i);
            sites.of[i] = *slot;
        }
        sites
    }

    pub(crate) fn len(&self) -> usize {
        self.leaf.len()
    }

    /// Volume of the cells of one site in mm³.
    pub(crate) fn volume(&self, site: usize) -> f64 {
        self.volume[site]
    }

    /// The leaf holding a site, `usize::MAX` for a cell in the air.
    pub(crate) fn leaf(&self, site: usize) -> usize {
        self.leaf[site]
    }

    /// The site of a lattice cell, `usize::MAX` for a cell without one.
    pub(crate) fn of(&self, cell: usize) -> usize {
        self.of[cell]
    }

    /// The value of its leaf at every site, zero in the air.
    pub(crate) fn gather(&self, leaves: &[f64]) -> Vec<f64> {
        self.leaf
            .iter()
            .map(|&i| leaves.get(i).copied().unwrap_or_default())
            .collect()
    }

    /// The value of its site at every lattice cell, zero without a site.
    pub(crate) fn spread(&self, values: &[f64]) -> Vec<f64> {
        assert_eq!(values.len(), self.len(), "one field value per site");
        self.of
            .iter()
            .map(|&i| values.get(i).copied().unwrap_or_default())
            .collect()
    }

    /// Volume average of a lattice field over the cells of every site.
    pub(crate) fn average(&self, system: &Structure, cells: &[f64]) -> Vec<f64> {
        let mut sums = vec![0.0; self.len()];
        for (i, (&site, &x)) in self.of.iter().zip(cells).enumerate() {
            if let Some(sum) = sums.get_mut(site) {
                *sum += x * system.volume(i);
            }
        }
        sums.iter().zip(&self.volume).map(|(s, v)| s / v).collect()
    }
}
