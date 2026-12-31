//! Coarse quad cages of the same topology as the cleaned density field.
//! A corner sum table gives the volume fraction of any coarse cell in constant time.

use super::{BED, PAD, Sdf};
use crate::{
    design::repairs,
    domain::Domain,
    grid::{Grid, SIDES},
    positive,
    surface::{Boundary, Net, Patch},
};
use pm_numerics::{
    Comparison, LINEAR_RESOLUTION, MEASURE_ACCURACY, Vec3, compare_with_tolerance, larger_exact, total_order_key,
};
use std::{array, collections::BTreeSet};

/// Thresholds on the fraction of occupied fine voxels in a box. Start
/// at the midpoint and try both a thicker and a thinner connection.
pub(crate) const THRESHOLDS: [f64; 5] = [0.5, 0.42, 0.58, 0.35, 0.28];
/// The densest net along the long axis. Beyond 20 intervals, use at least three
/// layers across a half section, which takes four coordinates.
const LAST: usize = 40;
const FINE_SECTION: usize = 4;
/// Two extra plate layers can fall outside the uniform interval count.
pub(crate) const SEED_CAP: usize = (LAST + 2).pow(3);
const DEEP: usize = 20;
/// Half sections in units of a 25 mm reference half-width.
const SECTIONS: [&[f64]; 5] = [
    &[0.0, 0.5, 1.0],
    &[0.0, 8.0 / 25.0, 1.0],
    &[0.0, 1.0 / 3.0, 2.0 / 3.0, 1.0],
    &[0.0, 6.0 / 25.0, 14.0 / 25.0, 1.0],
    &[0.0, 6.0 / 25.0, 12.0 / 25.0, 18.0 / 25.0, 1.0],
];
/// A full protected layer is at least 5 mm in reference dimensions.
const PLATE: f64 = 5.0;
/// Bound propagation along a staircase by sixty complete sweeps.
const REPAIRS: usize = 60;

/// Solid components, enclosed voids, and handles before and after closing
/// the fixed sides of the stock. Computed on the complete reflected shape.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub(crate) struct Signature {
    solid: usize,
    voids: usize,
    tunnels: isize,
    pub(crate) loops: isize,
    closed: usize,
}

/// Occupancy and connectivity on one rectangular lattice. Incident cells
/// are encoded in exactly the same order as during design changes.
struct Voxels {
    grid: Grid,
    filled: Vec<bool>,
    octants: Vec<u8>,
}

impl Voxels {
    fn new(grid: Grid, filled: Vec<bool>) -> Self {
        let mut octants = vec![0; grid.node_count()];
        for (i, &on) in filled.iter().enumerate() {
            if on {
                grid.toggle_octants(i, &mut octants);
            }
        }
        Self { grid, filled, octants }
    }

    /// Fill the denser of two diagonally opposed empty cells or the
    /// densest available octant around a pinched corner. Replicate each
    /// change before continuing through the remaining nodes.
    fn compose(&mut self, field: &[f64]) -> bool {
        let grid = &self.grid;
        for _ in 0..REPAIRS {
            let mut changed = false;
            for i in 0..self.octants.len() {
                let allowed = repairs(self.octants[i]);
                if allowed == 0 {
                    continue;
                }
                let corner = grid.node_coordinates(i);
                let mut best = None;
                for bit in 0..crate::element::CORNERS {
                    if allowed & (1 << bit) == 0 {
                        continue;
                    }
                    let p = array::from_fn(|a| corner[a].wrapping_sub((bit >> a) & 1));
                    if (0..3).any(|a| p[a] >= grid.n[a]) {
                        continue;
                    }
                    let j = grid.index(p);
                    best = Some(best.map_or(j, |k: usize| {
                        if total_order_key(field[j]) > total_order_key(field[k]) {
                            j
                        } else {
                            k
                        }
                    }));
                }
                let Some(j) = best else { return false };
                let p = grid.coordinates(j);
                for image in 0..crate::element::CORNERS {
                    if (0..3).any(|a| image & (1 << a) != 0 && !grid.mirror[a]) {
                        continue;
                    }
                    let k = grid.index(array::from_fn(|a| {
                        if image & (1 << a) == 0 {
                            p[a]
                        } else {
                            grid.n[a] - 1 - p[a]
                        }
                    }));
                    if !self.filled[k] {
                        self.filled[k] = true;
                        grid.toggle_octants(k, &mut self.octants);
                    }
                }
                changed = true;
            }
            if !changed {
                return true;
            }
        }
        false
    }

    /// Remove the pieces besides the largest one that nowhere reach the given depth.
    /// These are remains of a prescribed skin thinner than the samples. The exact trim
    /// adds the skin itself.
    fn drop_films(self, depths: &[f64], least: f64) -> Self {
        let Self {
            grid,
            mut filled,
            octants,
        } = self;
        let mut seen = vec![false; filled.len()];
        let mut pieces: Vec<Vec<usize>> = Vec::new();
        for seed in 0..filled.len() {
            if seen[seed] || !filled[seed] {
                continue;
            }
            seen[seed] = true;
            let mut piece = vec![seed];
            let mut at = 0;
            while at < piece.len() {
                for j in grid.neighbors(piece[at]).into_iter().flatten() {
                    if !seen[j] && filled[j] {
                        seen[j] = true;
                        piece.push(j);
                    }
                }
                at += 1;
            }
            pieces.push(piece);
        }
        if pieces.len() < 2 {
            return Self { grid, filled, octants };
        }
        pieces.sort_by_key(|piece| std::cmp::Reverse(piece.len()));
        for piece in &pieces[1..] {
            let deep = piece.iter().any(|&i| {
                matches!(
                    compare_with_tolerance(depths[i], least, LINEAR_RESOLUTION),
                    Comparison::Greater
                )
            });
            if !deep {
                for &i in piece {
                    filled[i] = false;
                }
            }
        }
        Self::new(grid, filled)
    }

    /// Count each cell, face, edge and node at its lowest corner. Bit
    /// zero belongs to the cell above the node in all three coordinates.
    fn topology(&self) -> (usize, usize, isize) {
        let mut chi = 0;
        for &mask in &self.octants {
            if mask == 0 {
                continue;
            }
            chi += 1 - isize::from(mask & 1 != 0);
            for axis in 0..3 {
                let face = 1 | (1 << (1 << axis));
                let edge = SIDES[axis * 2].iter().fold(0u8, |mask, &i| mask | (1 << i));
                chi += isize::from(mask & face != 0) - isize::from(mask & edge != 0);
            }
        }
        let mut seen = vec![false; self.filled.len()];
        let mut stack = Vec::new();
        let mut solid = 0;
        let mut voids = 0;
        for (i, &on) in self.filled.iter().enumerate() {
            if seen[i] {
                continue;
            }
            seen[i] = true;
            stack.push(i);
            let mut open = false;
            while let Some(k) = stack.pop() {
                for next in self.grid.neighbors(k) {
                    if let Some(j) = next {
                        if !seen[j] && self.filled[j] == on {
                            seen[j] = true;
                            stack.push(j);
                        }
                    } else {
                        open = true;
                    }
                }
            }
            if on {
                solid += 1;
            } else if !open {
                voids += 1;
            }
        }
        (solid, voids, (solid + voids) as isize - chi)
    }

    fn signature(&self, walls: [bool; 6]) -> Signature {
        let (solid, voids, tunnels) = self.topology();
        let offset: [usize; 3] = array::from_fn(|a| usize::from(walls[2 * a]));
        let n = array::from_fn(|a| self.grid.n[a] + offset[a] + usize::from(walls[2 * a + 1]));
        let extended = self.grid.resampled(n);
        let mut slab = vec![true; extended.count()];
        for (i, &on) in self.filled.iter().enumerate() {
            let p = self.grid.coordinates(i);
            slab[extended.index(array::from_fn(|a| p[a] + offset[a]))] = on;
        }
        let (_, closed, loops) = Self::new(extended, slab).topology();
        Signature {
            solid,
            voids,
            tunnels,
            closed,
            loops,
        }
    }

    /// The net around the filled boxes. It passes the attached sides, on the bed so far that
    /// its walls cross the plane upright and the trim cuts a base without a lean.
    fn boundary(&self, axes: &[Vec<f64>; 3], attached: [bool; 6]) -> Option<Boundary> {
        /// Extension of a contact rim in local knot spans. Half a span makes the trimmed
        /// limit cover the stock at the rounded turn.
        const COVER: f64 = 0.5;
        /// A cubic wall that turns two spans below a plane leans by about one degree there.
        const UPRIGHT: f64 = 2.0;
        let grid = &self.grid;
        let mut net = Net {
            contour: true,
            ..Net::default()
        };
        for (i, side, _) in grid.exposed(&self.filled) {
            net.add(grid.polygon(i, side).ok()?, Patch::Free, None).ok()?;
        }
        let mut points = Vec::with_capacity(grid.node_count());
        for i in 0..grid.node_count() {
            let p = grid.node_coordinates(i);
            let contact = (0..3).any(|a| (p[a] == 0 && attached[2 * a]) || (p[a] == grid.n[a] && attached[2 * a + 1]));
            let q: Vec3 = array::from_fn(|a| {
                let j = p[a];
                let row = &axes[a];
                if contact && j == 0 {
                    let print = grid.support.is_some() && 2 * a == BED;
                    row[j] - (row[1] - row[0]) * if print { UPRIGHT } else { COVER }
                } else if contact && j == grid.n[a] {
                    row[j] + (row[j] - row[j - 1]) * COVER
                } else {
                    row[j]
                }
            })
            .into();
            points.push(grid.frame.global(q));
        }
        net.finish(grid, points.clone(), points, &vec![false; grid.node_count()], false)
            .ok()
    }
}

/// A summed-volume table of the well-composed target with the boundary
/// conditions of its source. Storage is linear in the fine voxel count.
pub(crate) struct Seeds<'a> {
    domain: &'a Domain,
    sdf: &'a Sdf,
    table: Grid,
    prefix: Vec<i32>,
    attached: [bool; 6],
    walls: [bool; 6],
    pub(crate) signature: Signature,
    thin: usize,
}

impl<'a> Seeds<'a> {
    /// None if the material falls apart or cannot be composed into a manifold.
    pub(crate) fn new(domain: &'a Domain, sdf: &'a Sdf) -> Option<Self> {
        let n = sdf.n.map(|d| d - 2 * PAD);
        let vox = Self::occupancy(domain, sdf, 0.0)?;
        let signature = vox.signature(sdf.walls);
        if signature.solid != 1 {
            return None;
        }
        Some(Self {
            domain,
            sdf,
            table: domain.grid.resampled(n.map(|d| d + 1)),
            prefix: Vec::new(),
            attached: sdf.attached,
            walls: sdf.walls,
            signature,
            thin: (0..3).min_by_key(|&a| n[a])?,
        })
    }

    /// The composed fine voxels of the field without the crumbs of thin prescribed skins.
    /// Members with less than the given half thickness count as if they had it.
    fn occupancy(domain: &Domain, sdf: &Sdf, least: f64) -> Option<Voxels> {
        let grid = domain.grid.resampled(sdf.n.map(|d| d - 2 * PAD));
        let field: Vec<_> = (0..grid.count())
            .map(|i| {
                let i = sdf.index(grid.coordinates(i).map(|j| j + PAD));
                let half = sdf.thickness[i];
                let grown = positive(half) && !sdf.sites.excluded[i];
                let extra = if grown {
                    larger_exact(least - half, 0.0, "growth of a slender member")
                } else {
                    0.0
                };
                sdf.values[i] + extra
            })
            .collect();
        let mut vox = Voxels::new(grid, field.iter().map(|&x| positive(x)).collect());
        vox.compose(&field).then(|| vox.drop_films(&field, sdf.pitch + least))
    }

    /// Tabulate the volume of the material for a net with the given spacing.
    fn tabulate(&mut self, spacing: f64) -> Option<()> {
        /// Half thickness in cells to which a slender member grows. In any position it then
        /// fills one cell of a net to three quarters, clear of every threshold. With half a
        /// cell a member centred on a plane of the net fills both sides only to one half.
        const HALF_CELL: f64 = 0.75;
        let vox = Self::occupancy(self.domain, self.sdf, HALF_CELL * spacing)?;
        let table = &self.table;
        let mut prefix = vec![0; table.count()];
        for (i, on) in vox.filled.into_iter().enumerate() {
            let p = vox.grid.coordinates(i).map(|v| v + 1);
            prefix[table.index(p)] = i32::from(on);
        }
        for a in 0..3 {
            let stride = table.index(array::from_fn(|b| usize::from(a == b)));
            for i in stride..prefix.len() {
                if table.coordinates(i)[a] > 0 {
                    prefix[i] += prefix[i - stride];
                }
            }
        }
        self.prefix = prefix;
        Some(())
    }

    fn fraction(&self, ranges: [[usize; 2]; 3]) -> f64 {
        let cells = ranges.iter().map(|[a, b]| b - a).product::<usize>();
        let mut sum = 0;
        for bit in 0..crate::element::CORNERS {
            let i = self.table.index(array::from_fn(|a| ranges[a][(bit >> a) & 1]));
            if bit.count_ones().is_multiple_of(2) {
                sum -= self.prefix[i];
            } else {
                sum += self.prefix[i];
            }
        }
        f64::from(sum) / cells as f64
    }

    fn axis(&self, a: usize, n: usize, section: &[f64], thick: bool) -> Vec<f64> {
        let g = &self.domain.grid;
        let lo = g.at(a, 0);
        let hi = g.at(a, g.n[a]);
        let scale = g.net_scale();
        let pitch = scale * Grid::REFERENCE_LENGTH / n as f64;
        let width = hi - lo;
        if a == self.thin
            && matches!(
                compare_with_tolerance(width, scale * Grid::REFERENCE_LENGTH * 0.5, LINEAR_RESOLUTION),
                Comparison::Less | Comparison::Within
            )
        {
            let middle = (lo + hi) * 0.5;
            return section[1..]
                .iter()
                .rev()
                .map(|&x| middle - width * x * 0.5)
                .chain(section.iter().map(|&x| middle + width * x * 0.5))
                .collect();
        }
        let end = |s: usize| {
            if !self.attached[s] {
                return 0.0;
            }
            let sample = if s.is_multiple_of(2) {
                g.at(a, 1) - lo
            } else {
                hi - g.at(a, g.n[a] - 1)
            };
            larger_exact(
                sample,
                if thick { pitch } else { scale * PLATE },
                "minimum thickness of a contact layer",
            )
        };
        let left = end(2 * a);
        let right = end(2 * a + 1);
        let span = width - left - right;
        let (left, right) = match compare_with_tolerance(span, pitch, LINEAR_RESOLUTION) {
            Comparison::Less => (0.0, 0.0),
            Comparison::Within | Comparison::Greater => (left, right),
        };
        let interior = width - left - right;
        let mut count = ((interior / pitch).round() as usize).max(2);
        if g.mirror[a] {
            count += count % 2;
        }
        let mut row = Vec::with_capacity(count + 3);
        if positive(left) {
            row.push(lo);
        }
        for i in 0..=count {
            row.push(lo + left + interior * i as f64 / count as f64);
        }
        if positive(right) {
            row.push(hi);
        }
        row
    }

    fn candidate(&self, axes: &[Vec<f64>; 3]) -> Option<Boundary> {
        let g = &self.domain.grid;
        let n = array::from_fn(|a| axes[a].len() - 1);
        let grid = g.resampled(n);
        let indices: [Vec<usize>; 3] = array::from_fn(|a| {
            let lo = g.at(a, 0);
            let length = g.at(a, g.n[a]) - lo;
            let scale = (self.table.n[a] - 1) as f64 / length;
            axes[a].iter().map(|&x| ((x - lo) * scale).round() as usize).collect()
        });
        let mut field = Vec::with_capacity(grid.count());
        for i in 0..grid.count() {
            let p = grid.coordinates(i);
            let range = array::from_fn(|a| {
                let lower = indices[a][p[a]].min(self.table.n[a] - 2);
                [lower, indices[a][p[a] + 1].clamp(lower + 1, self.table.n[a] - 1)]
            });
            field.push(self.fraction(range));
        }
        // Opposite half boxes can round to different voxel indices at a
        // tie. Average the two observations before applying a threshold.
        for a in 0..3 {
            if !g.mirror[a] {
                continue;
            }
            for i in 0..grid.count() {
                let mut p = grid.coordinates(i);
                p[a] = n[a] - 1 - p[a];
                let j = grid.index(p);
                if i < j {
                    field[i] = (field[i] + field[j]) * 0.5;
                    field[j] = field[i];
                }
            }
        }
        for &threshold in &THRESHOLDS {
            let filled = field
                .iter()
                .map(|&x| {
                    matches!(
                        compare_with_tolerance(x, threshold, MEASURE_ACCURACY),
                        Comparison::Greater
                    )
                })
                .collect();
            let mut vox = Voxels::new(grid.clone(), filled);
            if !vox.compose(&field) || vox.signature(self.walls) != self.signature {
                continue;
            }
            if self.attached.iter().enumerate().any(|(s, &on)| {
                on && !vox
                    .filled
                    .iter()
                    .enumerate()
                    .any(|(i, &filled)| filled && grid.neighbors(i)[s].is_none())
            }) {
                continue;
            }
            if let Some(cage) = vox.boundary(axes, self.attached) {
                return Some(cage);
            }
        }
        None
    }

    /// The coarsest net with at least the given number of intervals along the
    /// reference length in the scale of the net that has the topology of the field, with its own number of intervals.
    /// Two contact thicknesses and all half sections are tried at each spacing.
    pub(crate) fn start(&mut self, from: usize) -> Option<(Boundary, usize)> {
        let mut seen = BTreeSet::new();
        let length = self.domain.grid.net_scale() * Grid::REFERENCE_LENGTH;
        for n in from..=LAST {
            self.tabulate(length / n as f64)?;
            for section in SECTIONS.into_iter().filter(|s| n <= DEEP || s.len() >= FINE_SECTION) {
                for thick in [false, true] {
                    let axes = array::from_fn(|a| self.axis(a, n, section, thick));
                    let key = axes
                        .each_ref()
                        .map(|v| v.iter().copied().map(total_order_key).collect::<Vec<_>>());
                    if seen.insert(key)
                        && let Some(net) = self.candidate(&axes)
                    {
                        return Some((net, n));
                    }
                }
            }
        }
        None
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::tests::bar;

    #[test]
    fn only_shallow_pieces_beside_the_largest_are_dropped() {
        let (world, study) = bar();
        let g = Domain::new(&world, &study).unwrap().grid.resampled([5, 1, 1]);
        let filled = vec![true, true, false, true, false];
        let shallow = Voxels::new(g.clone(), filled.clone()).drop_films(&[0.5; 5], 1.0);
        assert_eq!(shallow.filled, [true, true, false, false, false]);
        assert_eq!(shallow.topology().0, 1);
        let deep = Voxels::new(g, filled.clone()).drop_films(&[0.5, 0.5, 0.0, 2.0, 0.0], 1.0);
        assert_eq!(deep.filled, filled);
    }

    #[test]
    fn signatures_distinguish_voids_handles_and_components() {
        let (world, study) = bar();
        let g = Domain::new(&world, &study).unwrap().grid.resampled([3; 3]);
        let cases = [
            (Vec::new(), (1, 0, 0)),
            (vec![13], (1, 1, 0)),
            (vec![4, 13, 22], (1, 0, 1)),
            ((9..18).collect(), (2, 0, 0)),
        ];
        for (holes, expected) in cases {
            let mut cells = vec![true; g.count()];
            for i in holes {
                cells[i] = false;
            }
            assert_eq!(Voxels::new(g.clone(), cells).topology(), expected);
        }
        let mut feet = vec![true; g.count()];
        for z in 0..3 {
            feet[g.index([0, 1, z])] = false;
        }
        let sig = Voxels::new(g, feet).signature([true, false, false, false, false, false]);
        assert_eq!((sig.tunnels, sig.loops), (0, 1));
    }

    #[test]
    fn a_diagonal_contact_fills_the_denser_side() {
        let (world, study) = bar();
        let grid = Domain::new(&world, &study).unwrap().grid.resampled([2, 2, 1]);
        let mut vox = Voxels::new(grid, vec![true, false, false, true]);
        assert!(vox.compose(&[1., 0.2, 0.4, 1.]));
        assert_eq!(vox.filled, [true, false, true, true]);
    }

    #[test]
    fn full_density_has_unit_box_averages_and_a_closed_quad_seed() {
        let (world, study) = bar();
        let d = Domain::new(&world, &study).unwrap();
        let sdf = Sdf::from_density(
            &d,
            3.0,
            (&vec![1.; d.grid.node_count()], 0.5),
            d.mass / d.kg_per_volume,
            0.,
            false,
        );
        let mut seeds = Seeds::new(&d, &sdf).unwrap();
        seeds.tabulate(0.0).unwrap();
        assert_eq!(seeds.fraction(seeds.table.n.map(|n| [0, n - 1])), 1.);
        assert_eq!(seeds.fraction([[1, 4], [2, 5], [1, 8]]), 1.);
        let (net, n) = seeds.start(6).unwrap();
        assert_eq!(n, 6);
        assert!(net.cage.check().is_ok());
        assert_eq!(net.cage.vertex_count(), net.cage.face_count() + 2);
    }
}
