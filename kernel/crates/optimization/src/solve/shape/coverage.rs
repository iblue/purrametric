//! Oriented ray integration on the current limit surface. Rays run along the
//! first stock axis. Winding counts include overlapping and inward shells.

use crate::grid::Grid;
use pm_numerics::{
    Comparison, LINEAR_RESOLUTION, Vec2, Vec3, clamp_exact, classify, compare_with_tolerance, largest_exact,
    smallest_exact, total_order_key,
};

/// Three subdivision steps give eight intervals per control edge.
pub(super) const COVERAGE_LEVEL: usize = 3;
/// Displace the two transverse coordinates by distinct fractions of one subcell
/// to avoid a whole row of samples along a control edge.
const JITTER: [f64; 2] = [0.000137, 0.000211];

/// All sample coordinates and their sorted crossings for a single integration.
struct Rays {
    y: Vec<f64>,
    z: Vec<f64>,
    hits: Vec<Vec<(f64, i32)>>,
    sub: usize,
}

impl Rays {
    fn new(grid: &Grid, sub: usize) -> Self {
        let coords = |axis: usize| {
            (0..grid.n[axis])
                .flat_map(|i| {
                    let a = grid.at(axis, i);
                    let width = grid.at(axis, i + 1) - a;
                    (0..sub).map(move |j| a + width * ((j as f64 + 0.5 + JITTER[axis - 1]) / sub as f64))
                })
                .collect::<Vec<_>>()
        };
        let y = coords(1);
        let z = coords(2);
        let hits = vec![Vec::new(); y.len() * z.len()];
        Self { y, z, hits, sub }
    }

    fn span(samples: &[f64], coords: [f64; 3]) -> std::ops::Range<usize> {
        let a = smallest_exact(coords, f64::INFINITY, "first projected triangle coordinate");
        let b = largest_exact(coords, f64::NEG_INFINITY, "last projected triangle coordinate");
        let lo =
            samples.partition_point(|&x| matches!(compare_with_tolerance(x, a, LINEAR_RESOLUTION), Comparison::Less));
        let hi = samples
            .partition_point(|&x| !matches!(compare_with_tolerance(x, b, LINEAR_RESOLUTION), Comparison::Greater));
        lo..hi
    }

    fn triangle(&mut self, points: [Vec3; 3]) {
        let tri = points.map(|p| Vec2::new(p.y, p.z));
        let u = tri[1] - tri[0];
        let v = tri[2] - tri[0];
        let sign = match classify(u.cross(v), LINEAR_RESOLUTION * (u.length() + v.length())) {
            Comparison::Less => 1,
            Comparison::Greater => -1,
            Comparison::Within => return,
        };
        let rows = Self::span(&self.z, points.map(|p| p.z));
        let cols = Self::span(&self.y, points.map(|p| p.y));
        for z in rows {
            for y in cols.clone() {
                let p = Vec2::new(self.y[y], self.z[z]);
                if let Some([a, b, c]) = p.half_open_barycentric(tri) {
                    let x = points[0].x * a + points[1].x * b + points[2].x * c;
                    self.hits[y + self.y.len() * z].push((x, sign));
                }
            }
        }
    }

    /// Intersect every inside interval with the fitted grid, integrating the
    /// exact overlap of each chord instead of snapping it to cell centres.
    fn fractions(mut self, grid: &Grid) -> Vec<f64> {
        let mut fill = vec![0.0; grid.count()];
        let weight = 1.0 / (self.sub * self.sub) as f64;
        for (index, hits) in self.hits.iter_mut().enumerate() {
            if hits.len() < 2 {
                continue;
            }
            hits.sort_unstable_by_key(|&(x, sign)| (total_order_key(x), sign));
            let base = grid.index([0, index % self.y.len() / self.sub, index / self.y.len() / self.sub]);
            let mut winding = 0;
            let mut i = 0;
            for interval in hits.windows(2) {
                let (lo, direction) = interval[0];
                let hi = interval[1].0;
                winding += direction;
                if winding <= 0 {
                    continue;
                }
                while i < grid.n[0] {
                    let x = grid.at(0, i);
                    let end = grid.at(0, i + 1);
                    let t = |p| clamp_exact((p - x) / (end - x), 0.0, 1.0, "intersection with cell chord");
                    fill[base + i] += weight * (t(hi) - t(lo));
                    match compare_with_tolerance(hi, end, LINEAR_RESOLUTION) {
                        Comparison::Less => break,
                        Comparison::Within | Comparison::Greater => i += 1,
                    }
                }
            }
        }
        for f in &mut fill {
            *f = clamp_exact(*f, 0.0, 1.0, "sum of disjoint chord fractions");
        }
        fill
    }
}

impl Grid {
    /// Occupied fraction of each Cartesian cell on a square subgrid of rays.
    pub(super) fn coverage(&self, quads: &[[Vec3; 4]], sub: usize) -> Vec<f64> {
        let mut rays = Rays::new(self, sub);
        for &quad in quads {
            let [a, b, c, d] = quad.map(|p| self.frame.local(p));
            rays.triangle([a, b, c]);
            rays.triangle([a, c, d]);
        }
        rays.fractions(self)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{domain::Domain, grid::SIDES, tests::bar};
    #[test]
    fn exact_chord_lengths_include_a_reversed_shell_and_a_cut_cell() {
        let (world, study) = bar();
        let domain = Domain::new(&world, &study).unwrap();
        let grid = &domain.grid;
        let mut quads = Vec::new();
        for (lo, hi, inside) in [(0.0, 12.0, false), (3.25, 8.75, true)] {
            let points: [Vec3; 8] = std::array::from_fn(|i| {
                Vec3::new(
                    if i & 1 == 0 { lo } else { hi },
                    if i & 2 == 0 { -3.0 } else { 3.0 },
                    if i & 4 == 0 { -3.0 } else { 3.0 },
                )
            });
            for side in SIDES {
                let mut q = side.map(|i| points[i]);
                if inside {
                    q.reverse();
                }
                quads.push(q);
            }
        }
        let result = grid.coverage(&quads, 3);
        for (i, &fraction) in result.iter().enumerate() {
            let x = domain.centers[i].x.floor() as usize;
            let want = match x {
                3 | 8 => 0.25,
                4..=7 => 0.0,
                _ => 1.0,
            };
            assert!((fraction - want).abs() < 1e-10, "{i}: {fraction} vs {want}");
        }
    }
}
