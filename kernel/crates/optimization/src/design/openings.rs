//! Resolution of small openings and interruptions in projected layers.

use super::{Design, Rules};
use crate::grid::Grid;

impl Rules {
    /// A void has a resolved interior if a site and all its neighbours
    /// are empty. Open boundaries and prescribed cuts also seed the flood.
    fn openings(&self, material: &[bool], free: &[bool], sides: usize) -> Vec<bool> {
        let seeds = (0..material.len())
            .filter(|&i| {
                let neighbors = &self.neighbors[i][..sides];
                !material[i]
                    && (!free[i] || neighbors.contains(&None) || neighbors.iter().flatten().all(|&j| !material[j]))
            })
            .collect();
        self.flood(seeds, material, false, sides)
    }

    /// The projected openings of a built or reflected sheet can be
    /// unresolved even if both ends of a pinhole are open to air. Only
    /// close through an adjacent layer carrying material. Treat an isolated
    /// interruption between two spans the same way. A neighbouring gap
    /// leaves an undercut intact.
    fn sheet_openings(&self, grid: &Grid, material: &[bool], free: &[bool], retained: &mut [bool]) {
        const LATERAL: usize = 4;
        let [nx, ny, nz] = grid.n;
        let stride = nx * ny;
        let mut footprint = vec![false; stride];
        let mut movable = vec![true; stride];
        let mut gap = vec![None; stride];
        for i in 0..stride {
            let mut last = None;
            for k in 0..nz {
                let id = i + k * stride;
                if material[id] {
                    footprint[i] = true;
                    if let Some(first) = last
                        && first + 1 < k
                    {
                        gap[i] = Some(first + 1..k);
                    }
                    last = Some(k);
                } else {
                    movable[i] &= free[id];
                }
            }
        }
        let clear = self.openings(&footprint, &movable, LATERAL);
        for i in 0..stride {
            if !footprint[i] && !clear[i] {
                for j in (i..material.len()).step_by(stride) {
                    if self.neighbors[j][..LATERAL].iter().flatten().any(|&v| material[v]) {
                        retained[j] = false;
                    }
                }
            }
            if let Some(slot) = gap[i].clone()
                && movable[i]
                && self.neighbors[i][..LATERAL].iter().flatten().all(|&j| gap[j].is_none())
            {
                for k in slot {
                    retained[i + k * stride] = false;
                }
            }
        }
    }

    /// An enclosed void has a resolved interior if one sample and all
    /// its face neighbours are void. Exterior openings and the components
    /// of prescribed cuts are exempt. Closing the other cavities is one
    /// trial at unchanged mass, paid for on the remaining free boundary.
    pub(crate) fn resolve(&self, grid: &Grid, design: &Design, rank: &[usize]) -> Option<Design> {
        let n = if grid.extrude {
            grid.n[0] * grid.n[1]
        } else {
            grid.count()
        };
        let sides = grid.design_sides();
        let blank = design.blank(grid);
        let material = &blank.material[..n];
        let mut free = vec![false; n];
        for g in &self.groups {
            if g.free {
                for &i in &g.cells {
                    free[i % n] = true;
                }
            }
        }
        let mut retained = self.openings(material, &free, sides);
        if !grid.extrude && grid.block && (grid.mirror[2] || grid.support.is_some()) {
            self.sheet_openings(grid, material, &free, &mut retained);
        }
        let fill: Vec<_> = self
            .groups
            .iter()
            .filter(|g| g.free && !design.enabled(g) && g.cells.iter().all(|&i| !retained[i % n]))
            .collect();
        if fill.is_empty() {
            return None;
        }
        let mut trial = design.clone();
        for group in &fill {
            trial.set(grid, group, true);
        }
        if !self.valid(&trial) || fill.iter().any(|g| !trial.web(grid, g)) {
            return None;
        }
        let order: Vec<_> = rank
            .iter()
            .copied()
            .filter(|&j| design.enabled(&self.groups[j]))
            .collect();
        self.erode(grid, &mut trial, &order, design.mass, 0);
        (!trial.above(design.mass)).then_some(trial)
    }
}
