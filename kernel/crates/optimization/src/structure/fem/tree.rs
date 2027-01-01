//! Dyadic subdivision of the analysis lattice. A leaf contains only
//! admissible material, except for one level of partly filled cubes along
//! a boundary that crosses the lattice. Its integer addresses remain stable when
//! the active mesh changes and when the displacement space is coarsened.

use super::{CORNERS, Grid, Structure, Vec3, array};
use crate::element::Brick;

/// Three binary coordinates identify the eight children of a cube.
const CHILDREN: usize = CORNERS;
/// The initial mesh has four leaves per root direction, with up to
/// four additional bisections on a sufficiently resolved lattice.
pub(super) const INITIAL: usize = 2;
const MAX_LEVEL: usize = INITIAL + 4;
/// Eight roots span the longest side before any refinement.
const ROOTS: usize = 8;

/// Index-space cube. At a coarsened boundary the final interval ends
/// at the last grid plane. Physical coordinates follow those planes.
#[derive(Clone, Copy, Debug, Eq, Ord, PartialEq, PartialOrd)]
pub(super) struct Cube {
    pub(super) size: usize,
    pub(super) low: [usize; 3],
}

impl Cube {
    pub(super) fn high(self, grid: &Grid) -> [usize; 3] {
        array::from_fn(|a| (self.low[a] + self.size).min(grid.n[a]))
    }

    pub(super) fn nodes(self, grid: &Grid) -> [usize; CORNERS] {
        if self.size == 1 {
            return grid.nodes(grid.index(self.low));
        }
        let high = self.high(grid);
        array::from_fn(|corner| {
            let at = array::from_fn(|a| {
                if corner & (1 << a) == 0 {
                    self.low[a]
                } else {
                    high[a] - 1
                }
            });
            grid.nodes(grid.index(at))[corner]
        })
    }

    pub(super) fn parent(self, width: usize) -> Self {
        Self {
            size: self.size.max(width),
            low: self.low.map(|x| (x / width) * width),
        }
    }

    /// The trilinear basis in the actual element, including a periodic
    /// seam or a collapsed pair of corners at a polar axis.
    fn basis(self, grid: &Grid, node: usize) -> [f64; CORNERS] {
        let high = self.high(grid);
        let mut p = grid.node_coordinates(node);
        if grid.polar() && p[1] == 0 && self.low[1] != 0 {
            p[1] = if grid.pole && p[0] == 0 { self.low[1] } else { grid.n[1] };
        }
        let fractions: [f64; 3] = array::from_fn(|a| {
            let start = grid.at(a, self.low[a]);
            (grid.at(a, p[a]) - start) / (grid.at(a, high[a]) - start)
        });
        Brick::weights(Vec3::from(fractions))
    }

    /// Whether interpolation from the corners alone clamps precisely the
    /// clamped lattice nodes of this cube. A coarse corner then stands for
    /// the support around it without extending or shortening it.
    pub(super) fn clamps(self, grid: &Grid, locked: &[bool]) -> bool {
        let corners = self.nodes(grid).map(|i| locked[i]);
        let high = self.high(grid);
        (self.low[2]..=high[2]).all(|z| {
            (self.low[1]..=high[1]).all(|y| {
                (self.low[0]..=high[0]).all(|x| {
                    let node = grid.node([x, y, z]);
                    let mut weights = self.basis(grid, node).into_iter().zip(corners);
                    locked[node] == weights.all(|(w, fixed)| fixed || !super::positive(w))
                })
            })
        })
    }

    /// Area of the open sides at each corner in the units of the grid. Every side gives its
    /// corners equal parts.
    pub(super) fn wall(self, grid: &Grid, open: &[u8]) -> [f64; CORNERS] {
        let mut share = [0.0; CORNERS];
        if open.is_empty() {
            return share;
        }
        let high = self.high(grid);
        for (side, corners) in crate::grid::SIDES.iter().enumerate() {
            let axis = side / 2;
            let mut layer = [self.low, high];
            if side.is_multiple_of(2) {
                layer[1][axis] = layer[0][axis] + 1;
            } else {
                layer[0][axis] = layer[1][axis] - 1;
            }
            let [low, end] = layer;
            let mut area = 0.0;
            for z in low[2]..end[2] {
                for y in low[1]..end[1] {
                    for x in low[0]..end[0] {
                        let p = [x, y, z];
                        if open[grid.index(p)] & (1 << side) != 0 {
                            area += (0..3)
                                .filter(|&a| a != axis)
                                .map(|a| grid.at(a, p[a] + 1) - grid.at(a, p[a]))
                                .product::<f64>();
                        }
                    }
                }
            }
            for &corner in corners {
                share[corner] += area / corners.len() as f64;
            }
        }
        share
    }

    pub(super) fn cells(self, grid: &Grid) -> impl Iterator<Item = usize> + '_ {
        let [x, y, z] = self.low;
        let [u, v, w] = self.high(grid);
        (z..w).flat_map(move |k| {
            (y..v).flat_map(move |j| {
                let first = grid.index([x, j, k]);
                first..first + u - x
            })
        })
    }
}

/// A partition and the inverse map used for volume transfers. An inactive
/// cell has a leaf only inside a partly filled cube. Neighboring cubes differ by at most one split
/// across sides, edges and corners.
#[derive(Clone, Debug)]
pub(super) struct Tree {
    pub(super) cubes: Vec<Cube>,
    pub(super) leaves: Vec<usize>,
    pub(super) levels: Vec<usize>,
    pub(super) depth: usize,
}

impl Tree {
    /// Combine complete siblings bottom up. A node records the smallest
    /// incident span, so one test per node enforces all 26 neighbors.
    /// On a lattice two bisections beyond the initial mesh, a cube crossed
    /// by the boundary of the part may join its eight finest cells. A gap
    /// in the part two of these cells wide stays open. The cells marked in `resolved`,
    /// none if it is empty, stay at the resolution of the lattice.
    pub(super) fn build(
        system: &Structure,
        active: &[bool],
        locked: &[bool],
        resolved: &[bool],
        want: &[usize],
    ) -> Self {
        /// Side of the largest partly filled cube.
        const PARTIAL: usize = 2;
        let partial = |depth: usize, step: usize| depth > INITIAL + 1 && step == PARTIAL;
        let grid = &system.grid;
        let largest = grid.n.into_iter().max().expect("three axes");
        let depth = largest.div_ceil(ROOTS).next_power_of_two().ilog2() as usize;
        let depth = depth.clamp(INITIAL, MAX_LEVEL);
        let mut width = vec![1; grid.count()];
        let supported: Vec<_> = system
            .cells
            .iter()
            .map(|c| c.nodes.iter().any(|&i| locked[i]))
            .collect();
        let threads = super::threads(grid.count());
        // The smallest width of the active cells at each lattice node, one plane of nodes
        // after the other. A plane meets the cells on both of its sides.
        let [columns, rows, layers] = grid.n;
        let plane = grid.node([0, 0, 1]);
        let nodes = super::parts(layers + 1, threads);
        let touching = |width: &[usize]| {
            super::joined(&nodes, threads, |planes| {
                let first = planes.start * plane;
                let mut touch = vec![usize::MAX; planes.len() * plane];
                for i in grid.index([0, 0, planes.start.saturating_sub(1)])..grid.index([0, 0, planes.end.min(layers)])
                {
                    if active[i] {
                        for j in system.cells[i].nodes {
                            if let Some(least) = j.checked_sub(first).and_then(|j| touch.get_mut(j)) {
                                *least = width[i].min(*least);
                            }
                        }
                    }
                }
                touch
            })
        };
        // Polar chords are distinct physical edges. Merging angular
        // intervals would change the domain and nodal load moment.
        if !grid.polar() {
            for l in (0..depth).rev() {
                let step = 1 << (depth - l);
                let touch = touching(&width);
                // Whether a cube joins depends on its own cells and on the nodes, not on
                // the other cubes of this size.
                let joins = |cube: &Cube| {
                    let whole = |p: usize| {
                        (active[p] && want[p] <= l || !active[p] && partial(depth, step))
                            && resolved.get(p) != Some(&true)
                            && width[p] == step / 2
                            && system.cells[p].nodes.iter().all(|&q| touch[q] >= step / 2)
                    };
                    cube.cells(grid).all(whole)
                        && cube.cells(grid).any(|p| active[p])
                        && (!cube.cells(grid).any(|p| supported[p]) || cube.clamps(grid, locked))
                };
                // The cubes that fit into the lattice.
                let slabs = super::parts(layers / step, threads);
                let cubes = super::joined(&slabs, threads, |slab| {
                    let low = slab.clone().flat_map(|k| {
                        (0..rows / step)
                            .flat_map(move |j| (0..columns / step).map(move |i| [i, j, k].map(|a| a * step)))
                    });
                    low.map(|low| Cube { low, size: step }).filter(joins).collect()
                });
                for cube in cubes {
                    for p in cube.cells(grid) {
                        width[p] = step;
                    }
                }
            }
        }
        let mut out = Self {
            depth,
            cubes: Vec::new(),
            leaves: vec![usize::MAX; grid.count()],
            levels: vec![0; grid.count()],
        };
        let size = 1 << depth;
        for k in (0..grid.n[2]).step_by(size) {
            for j in (0..grid.n[1]).step_by(size) {
                for i in (0..grid.n[0]).step_by(size) {
                    out.walk(grid, &width, active, Cube { low: [i, j, k], size }, 0);
                }
            }
        }
        out
    }

    fn walk(&mut self, grid: &Grid, width: &[usize], active: &[bool], cube: Cube, level: usize) {
        if (0..3).any(|a| cube.low[a] >= grid.n[a]) {
            return;
        }
        let i = grid.index(cube.low);
        if cube.size == width[i] {
            if cube.cells(grid).any(|p| active[p]) {
                for p in cube.cells(grid) {
                    self.leaves[p] = self.cubes.len();
                    self.levels[p] = level;
                }
                self.cubes.push(cube);
            }
            return;
        }
        let size = cube.size / 2;
        for child in 0..CHILDREN {
            let low = array::from_fn(|a| cube.low[a] + ((child >> a) & 1) * size);
            self.walk(grid, width, active, Cube { low, size }, level + 1);
        }
    }
}

/// Interpolation from the independent unknowns. Every corner of a leaf has
/// a row of masters. A corner of a smaller cube on a coarse edge or face
/// inherits the edge or face interpolation of the larger one. Leaves refer
/// to their corners by dense indices, so no pass over the mesh touches the
/// lattice nodes between them.
#[derive(Clone, Debug, Default)]
pub(super) struct Basis {
    /// Lattice node of every independent unknown.
    pub(super) masters: Vec<usize>,
    rows: Vec<std::ops::Range<usize>>,
    weights: Vec<(usize, f64)>,
    /// Corner index of a lattice node, `NONE` between the corners.
    corner: Vec<u32>,
    /// The largest cube at each lattice node, `NONE` in the air.
    owner: Vec<u32>,
}

/// No entry in one of the lattice maps of the basis.
const NONE: u32 = u32::MAX;

impl Basis {
    /// Masters and weights of one corner.
    #[inline]
    pub(super) fn row(&self, corner: usize) -> &[(usize, f64)] {
        &self.weights[self.rows[corner].clone()]
    }

    /// Number of distinct leaf corners.
    pub(super) fn corners(&self) -> usize {
        self.rows.len()
    }

    /// The corner at a lattice node of a leaf.
    pub(super) fn corner(&self, node: usize) -> usize {
        self.corner[node] as usize
    }

    /// Masters and weights at any lattice node of the mesh, written over
    /// the previous contents. Empty in the air.
    ///
    /// # Preconditions
    /// The grid and the cubes are those of the construction.
    pub(super) fn terms(&self, grid: &Grid, cubes: &[Cube], node: usize, out: &mut Vec<(usize, f64)>) {
        out.clear();
        if self.corner[node] != NONE {
            out.extend_from_slice(self.row(self.corner(node)));
        } else if self.owner[node] != NONE {
            let cube = cubes[self.owner[node] as usize];
            for (j, w) in cube.nodes(grid).into_iter().zip(cube.basis(grid, node)) {
                if super::positive(w) {
                    Self::merge(out, self.row(self.corner(j)), w);
                }
            }
        }
    }

    /// Add a scaled row to the terms collected so far.
    fn merge(terms: &mut Vec<(usize, f64)>, row: &[(usize, f64)], w: f64) {
        for &(id, scale) in row {
            if let Some((_, v)) = terms.iter_mut().find(|(k, _)| *k == id) {
                *v += w * scale;
            } else {
                terms.push((id, w * scale));
            }
        }
    }

    pub(super) fn new(grid: &Grid, cubes: &[Cube]) -> Self {
        let mut result = Self {
            corner: vec![NONE; grid.node_count()],
            owner: vec![NONE; grid.node_count()],
            ..Self::default()
        };
        for (i, &cube) in cubes.iter().enumerate() {
            let mut claim = |node: usize| {
                let old = &mut result.owner[node];
                if *old == NONE || cubes[*old as usize].size < cube.size {
                    *old = i as u32;
                }
            };
            if cube.size == 1 {
                cube.nodes(grid).into_iter().for_each(claim);
                continue;
            }
            let high = cube.high(grid);
            for z in cube.low[2]..=high[2] {
                for y in cube.low[1]..=high[1] {
                    let first = grid.node([cube.low[0], y, z]);
                    (first..=first + high[0] - cube.low[0]).for_each(&mut claim);
                }
            }
        }
        for &cube in cubes {
            for node in cube.nodes(grid) {
                if result.corner[node] == NONE {
                    let owner = cubes[result.owner[node] as usize];
                    if owner.nodes(grid).contains(&node) {
                        let start = result.weights.len();
                        result.weights.push((result.masters.len(), 1.0));
                        result.masters.push(node);
                        result.append(node, start);
                    }
                }
            }
        }
        for &cube in cubes {
            for node in cube.nodes(grid) {
                result.expand(grid, cubes, node);
            }
        }
        result
    }

    /// Finish the row of the next corner.
    fn append(&mut self, node: usize, start: usize) {
        self.corner[node] = self.rows.len() as u32;
        self.rows.push(start..self.weights.len());
    }

    /// Resolve coarse corners first. A dependency strictly increases the
    /// owning cube size, so the depth cannot exceed the number of levels.
    fn expand(&mut self, grid: &Grid, cubes: &[Cube], node: usize) {
        if self.corner[node] != NONE {
            return;
        }
        let cube = cubes[self.owner[node] as usize];
        let nodes = cube.nodes(grid);
        for &j in &nodes {
            self.expand(grid, cubes, j);
        }
        let mut row = Vec::with_capacity(CORNERS);
        for (j, w) in nodes.into_iter().zip(cube.basis(grid, node)) {
            if super::positive(w) {
                Self::merge(&mut row, self.row(self.corner(j)), w);
            }
        }
        let start = self.weights.len();
        self.weights.append(&mut row);
        self.append(node, start);
    }
}
