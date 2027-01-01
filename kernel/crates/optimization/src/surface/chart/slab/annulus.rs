//! Periodic thickness graph of a web between two complete cylindrical walls.

use pm_numerics::{Comparison, LINEAR_RESOLUTION, classify};

use super::{Chart, Fit, Net, Patch, Row, SIDES, Stack, Trim, Vec3};

impl Chart {
    /// Wrap the angular direction of a pair of graphs. The two radial
    /// collars extend beyond the profile, which supplies the exact walls.
    ///
    /// # Preconditions
    /// A periodic projection has one band with one height pair per column.
    ///
    /// # Errors
    /// Returns None for an incomplete wall, an inner collar reaching the
    /// axis, an excessive control count or an invalid trimmed solid.
    pub(super) fn annulus(&self, fit: &Fit<'_>, heights: &[[f64; 2]]) -> Option<Trim> {
        let grid = &fit.domain.grid;
        let [nr, nt, nz] = self.frame.count;
        let radial = self.rows(grid, 0, 1, super::STRIDE);
        let width = radial.len();
        match classify(radial[0].coord, LINEAR_RESOLUTION) {
            Comparison::Greater => {}
            Comparison::Less | Comparison::Within => return None,
        }
        let n = width.checked_mul(nt)?;
        // Both caps have one fewer radial interval than controls.
        // The inner and outer walls add back two quads per sector.
        if n > Stack::CAPACITY / 2 {
            return None;
        }
        let mut positions = vec![Vec3::ZERO; n * 2];
        let mut net = Net::default();
        for j in 0..nt {
            let at = j * nr;
            if [at, at + nr - 1].into_iter().enumerate().any(|(side, i)| {
                let contact = (self.frame.index(grid, i, 0), side);
                self.spans[i].ends != [0, nz] || !fit.domain.protected.contains_key(&contact)
            }) {
                return None;
            }
            let angular = Row {
                coord: 0.5 * (grid.at(1, j) + grid.at(1, j + 1)),
                sample: [j, j + 1],
                toward: None,
            };
            for (i, &r) in radial.iter().enumerate() {
                let p = i + j * width;
                for (k, h) in self.sample(heights, r, angular).into_iter().enumerate() {
                    positions[p + k * n] = Vec3::new(r.coord, angular.coord, h);
                }
                if i + 1 == width {
                    continue;
                }
                let q = i + ((j + 1) % nt) * width;
                let ids = [p, p + 1, q, q + 1];
                for s in [0, 1, 4, 5] {
                    if (s == 0 && i != 0) || (s == 1 && i + 2 != width) {
                        continue;
                    }
                    let corners = SIDES[s].map(|v| ids[v % 4] + n * (v / 4));
                    net.add(corners.to_vec(), Patch::Wall(s), None).ok()?;
                }
            }
        }
        self.clip(fit, positions, net, false)
    }
}
