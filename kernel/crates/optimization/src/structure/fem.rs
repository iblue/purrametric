//! Adaptive analysis for the density and subdivision searches. The
//! finest address space is the study grid. A volume average associates
//! each field with the leaves of a balanced octree on that lattice.

mod cycle;
mod sites;
mod sparse;
mod tree;
pub(crate) use sites::Sites;

use super::{CORNERS, Cell, Failure, Grid, Response, Structure, Vec3, array, positive};
use crate::element::Element;
use cycle::{Cycle, Link};
use pm_numerics::{Comparison, MEASURE_ACCURACY, compare_with_tolerance, larger_exact, sqrt};
use sparse::Assembly;
use std::collections::BTreeMap;
use std::sync::Arc;
use tree::{Basis, Cube, Tree};

/// Relative allowance for retaining a warm start after a change of
/// stiffness. Discard a residual over 0.01 percent above a cold start.
const RESTART: f64 = 1.0001;

/// Lattice cells that need more than a coarse average, one entry per cell or none at all.
#[derive(Clone, Debug, Default)]
pub(crate) struct Borders {
    /// The sides followed by air as bits in the order of [`crate::grid::SIDES`]. Without them
    /// the filter ends at every wall.
    pub(crate) open: Arc<[u8]>,
    /// Cells that stay leaves of their own.
    pub(crate) resolved: Arc<[bool]>,
}

/// An immutable adaptive mesh. Grid membership and constraints are
/// fixed by construction. The topology, independent rows and filter
/// change together on refinement.
#[derive(Clone, Debug)]
pub(crate) struct Fem {
    active: Vec<bool>,
    locked: Vec<bool>,
    radius: f64,
    borders: Borders,
    tree: Tree,
    cells: Vec<Cell>,
    elements: Vec<Element>,
    basis: Basis,
    fixed: Vec<usize>,
    load: Vec<f64>,
    assembly: Assembly,
    links: Vec<Link>,
}

impl Fem {
    /// As [`Self::walled`] with a filter that ends at the walls.
    #[cfg(test)]
    pub(crate) fn new(system: &Structure, occupied: &[bool], radius: f64) -> Result<Self, Failure> {
        Self::walled(system, occupied, radius, Borders::default())
    }

    /// Build the initial displacement space and its Helmholtz filter. The filter continues
    /// as if air followed the open sides of the lattice cells. A member along such a wall then
    /// needs its full thickness, whereas a filter that ends at the wall mirrors it and admits
    /// half of that.
    ///
    /// # Preconditions
    /// One occupancy flag per design cell. The filter radius is a nonnegative length
    /// in the units of the grid.
    ///
    /// # Errors
    /// Returns a connectivity error for an empty domain, a material or
    /// resolution error on singular elements or an invalid filter.
    ///
    /// # Cost
    /// Linear storage in the grid, the adaptive elements and all nonzero
    /// nodal couplings of the multigrid hierarchy.
    pub(crate) fn walled(
        system: &Structure,
        occupied: &[bool],
        radius: f64,
        borders: Borders,
    ) -> Result<Self, Failure> {
        let grid = &system.grid;
        assert!(
            borders.open.is_empty() || borders.open.len() == grid.count(),
            "one set of sides per grid cell"
        );
        assert!(
            borders.resolved.is_empty() || borders.resolved.len() == grid.count(),
            "one flag per grid cell"
        );
        assert_eq!(occupied.len(), grid.count(), "one occupancy per grid cell");
        let mut locked = vec![false; grid.node_count()];
        for &i in &system.fixed {
            locked[i] = true;
        }
        let tree = Tree::build(
            system,
            occupied,
            &locked,
            &borders.resolved,
            &vec![tree::INITIAL; grid.count()],
        );
        Self::build(system, occupied, locked, (radius, borders), tree)
    }

    /// Bisections between a root cube and one leaf.
    pub(crate) fn level(&self, leaf: usize) -> usize {
        self.tree.depth - self.tree.cubes[leaf].size.ilog2() as usize
    }

    /// Lattice cells along the longest side of an undivided cube of the size of a leaf.
    pub(crate) fn width(&self, leaf: usize) -> usize {
        self.tree.cubes[leaf].size
    }

    /// First and last grid plane of a leaf along each axis.
    pub(crate) fn span(&self, grid: &Grid, leaf: usize) -> ([usize; 3], [usize; 3]) {
        let cube = self.tree.cubes[leaf];
        (cube.low, cube.high(grid))
    }

    /// The lattice cells of a leaf.
    pub(crate) fn cells<'a>(&self, grid: &'a Grid, leaf: usize) -> impl Iterator<Item = usize> + 'a {
        self.tree.cubes[leaf].cells(grid)
    }

    /// The leaf across the middle of one side, in the order of
    /// [`crate::grid::SIDES`]. None at the end of the material.
    pub(crate) fn adjacent(&self, grid: &Grid, leaf: usize, side: usize) -> Option<usize> {
        let cube = self.tree.cubes[leaf];
        let mut p = cube.low.map(|x| x + cube.size / 2);
        let axis = side / 2;
        p[axis] = cube.low[axis] + if side.is_multiple_of(2) { 0 } else { cube.size - 1 };
        let across = self.leaves()[grid.neighbors(grid.index(p))[side]?];
        (across != usize::MAX).then_some(across)
    }

    /// Volume of the element of a leaf in mm³, including its empty part.
    pub(crate) fn volume(&self, leaf: usize) -> f64 {
        self.elements[self.cells[leaf].template].volume
    }

    /// Leaf of each lattice cell, with usize::MAX for air.
    pub(crate) fn leaves(&self) -> &[usize] {
        &self.tree.leaves
    }

    /// Deepest level that the study lattice can address.
    pub(crate) fn depth(&self) -> usize {
        self.tree.depth
    }

    /// Number of active leaf elements.
    pub(crate) fn count(&self) -> usize {
        self.cells.len()
    }

    /// Count splits at old leaf origins and merges at new origins.
    /// Both trees cover the same occupied sites on the supplied grid.
    pub(crate) fn changes(&self, next: &Self, grid: &Grid) -> (usize, usize) {
        let refined = |from: &Self, to: &Self| {
            from.tree
                .cubes
                .iter()
                .filter(|cube| {
                    let mut cells = cube.cells(grid);
                    let i = cells.find(|&i| from.active[i]).expect("a leaf holds material");
                    to.tree.levels[i] > from.tree.levels[i]
                })
                .count()
        };
        (refined(self, next), refined(next, self))
    }

    /// Refine or coarsen by one level per request and reestablish
    /// balance. A leaf crossing the rim of a support stays at the study
    /// resolution there.
    ///
    /// # Preconditions
    /// Supply the original system and one requested level per leaf.
    ///
    /// # Errors
    /// The construction errors of [`Self::new`] on the new elements.
    ///
    /// # Cost
    /// Rebuilds the basis, filter and multigrid transfers as in [`Self::new`].
    pub(crate) fn adapt(&self, system: &Structure, want: &[usize], max_level: usize) -> Result<Self, Failure> {
        assert_eq!(want.len(), self.count(), "one level request per leaf");
        let max = max_level.min(self.tree.depth);
        let levels: Vec<_> = self
            .leaves()
            .iter()
            .map(|&leaf| {
                want.get(leaf).map_or(0, |&w| {
                    let level = self.level(leaf);
                    w.clamp(level.saturating_sub(1), level + 1).min(max)
                })
            })
            .collect();
        let tree = Tree::build(system, &self.active, &self.locked, &self.borders.resolved, &levels);
        Self::build(
            system,
            &self.active,
            self.locked.clone(),
            (self.radius, self.borders.clone()),
            tree,
        )
    }

    fn build(
        system: &Structure,
        active: &[bool],
        locked: Vec<bool>,
        (radius, borders): (f64, Borders),
        tree: Tree,
    ) -> Result<Self, Failure> {
        if tree.cubes.is_empty() {
            return Err(Failure::Disconnected);
        }
        let grid = &system.grid;
        let basis = Basis::new(grid, &tree.cubes);
        let mut cells = Vec::with_capacity(tree.cubes.len());
        let mut elements = Vec::new();
        let mut cache = BTreeMap::new();
        for (index, &cube) in tree.cubes.iter().enumerate() {
            let nodes = cube.nodes(grid);
            let shape = if grid.uniform() || cube.size == 1 {
                grid.template(grid.index(cube.low))
            } else {
                grid.index(cube.low)
            };
            let template = *cache.entry((cube.size, shape)).or_insert(elements.len());
            if template == elements.len() {
                elements.push(Element::new(nodes.map(|i| grid.position(i)), system.law)?);
            }
            cells.push(Cell {
                index,
                nodes: nodes.map(|i| basis.corner(i)),
                template,
                scale: 1.0,
            });
        }
        let mut terms = Vec::new();
        // Each clamped node interpolates from clamped corners alone.
        let mut fixed = Vec::new();
        for &node in &system.fixed {
            basis.terms(grid, &tree.cubes, node, &mut terms);
            fixed.extend(terms.iter().map(|t| t.0));
        }
        fixed.sort_unstable();
        fixed.dedup();
        let mut load = vec![0.0; 3 * basis.masters.len()];
        for (node, f) in system.load.as_chunks::<3>().0.iter().enumerate() {
            if pm_numerics::equal_exact(f, &[0.0; 3], "only assembled loads need a transfer") {
                continue;
            }
            basis.terms(grid, &tree.cubes, node, &mut terms);
            for &(i, w) in &terms {
                for a in 0..3 {
                    load[3 * i + a] += w * f[a];
                }
            }
        }
        for &i in &fixed {
            load[3 * i..3 * i + 3].fill(0.0);
        }
        let walls: Vec<_> = tree.cubes.iter().map(|cube| cube.wall(grid, &borders.open)).collect();
        let assembly = Assembly::new(&basis, &cells, &elements, &walls, radius)?;
        let links = Link::hierarchy(system, &tree.cubes, &basis, &assembly.pattern);
        Ok(Self {
            active: active.to_vec(),
            locked,
            radius,
            borders,
            tree,
            cells,
            elements,
            basis,
            fixed,
            load,
            assembly,
            links,
        })
    }

    /// Integral of a field given at the sites, for each leaf.
    fn integrate(&self, sites: &Sites, values: &[f64]) -> Vec<f64> {
        assert_eq!(values.len(), sites.len(), "one field value per site");
        let mut out = vec![0.0; self.count()];
        for (i, &x) in values.iter().enumerate() {
            if let Some(sum) = out.get_mut(sites.leaf(i)) {
                *sum += x * sites.volume(i);
            }
        }
        out
    }

    /// Solve the volume-weighted Helmholtz filter and return the mean of
    /// the corners of each leaf. The scalar filter is self-adjoint in the
    /// volume inner product. Both the energy density and the volume
    /// gradient enter per unit volume.
    ///
    /// # Preconditions
    /// Supply one value per site of this mesh and either an empty warm
    /// start or a previous filter solution on this mesh.
    ///
    /// # Errors
    /// Returns [`Failure::Equilibrium`] on arithmetic breakdown.
    ///
    /// # Cost
    /// One product per scalar iteration, linear in the nonzero couplings.
    /// The solution replaces the warm start in independent node order.
    pub(crate) fn filter(&self, sites: &Sites, values: &[f64], warm: &mut Arc<[f32]>) -> Result<Vec<f64>, Failure> {
        let rhs = self.integrate(sites, values);
        self.assembly.solve(&self.basis, &self.cells, &rhs, warm)?;
        let corners: Vec<f64> = (0..self.basis.corners())
            .map(|c| self.basis.row(c).iter().map(|&(i, w)| f64::from(warm[i]) * w).sum())
            .collect();
        Ok(self
            .cells
            .iter()
            .map(|cell| cell.nodes.iter().map(|&i| corners[i]).sum::<f64>() / CORNERS as f64)
            .collect())
    }

    /// A filter solution at every lattice node, zero in the air.
    ///
    /// # Cost
    /// One interpolation per node of the lattice.
    pub(crate) fn nodal(&self, grid: &Grid, solution: &[f32]) -> Vec<f64> {
        let mut terms = Vec::new();
        (0..grid.node_count())
            .map(|node| {
                self.basis.terms(grid, &self.tree.cubes, node, &mut terms);
                terms.iter().map(|&(i, w)| f64::from(solution[i]) * w).sum()
            })
            .collect()
    }

    /// Interpolate a displacement of another mesh of the same lattice at
    /// the independent nodes of this one, as the start of its next solve.
    pub(crate) fn carry(&self, grid: &Grid, from: &Self, u: &[f64]) -> Vec<f64> {
        let mut terms = Vec::new();
        let mut out = vec![0.0; self.load.len()];
        for (v, &node) in out.as_chunks_mut::<3>().0.iter_mut().zip(&self.basis.masters) {
            from.basis.terms(grid, &from.tree.cubes, node, &mut terms);
            for &(j, w) in &terms {
                for a in 0..3 {
                    v[a] += u[3 * j + a] * w;
                }
            }
        }
        out
    }

    /// Solve a weighted equilibrium, preserving interpolation at every
    /// hanging node. The start and the returned displacement hold three
    /// components per independent node, [`Self::carry`] transfers them to
    /// another mesh. The response has one entry per leaf and one motion per
    /// independent node. Stops at the relative load residual or after the
    /// requested rounds.
    ///
    /// # Preconditions
    /// Supply a stiffness multiplier per site with a positive integral on
    /// every leaf. The start may be empty.
    ///
    /// # Errors
    /// Returns [`Failure::Load`] for zero effective load and
    /// [`Failure::Equilibrium`] for singular or nonfinite operators.
    ///
    /// # Cost
    /// One hierarchy assembly and bounded dense factorization. Each
    /// iteration performs a sparse V-cycle and a matrix-free product.
    pub(crate) fn solve(
        &self,
        system: &Structure,
        sites: &Sites,
        scale: &[f64],
        previous: &[f64],
        tol: f64,
        maxit: usize,
    ) -> Result<(Response, Vec<f64>), Failure> {
        let mut cells = self.cells.clone();
        let integrals = self.integrate(sites, scale);
        for (cell, integral) in cells.iter_mut().zip(integrals) {
            cell.scale = integral / self.elements[cell.template].volume;
            if !positive(cell.scale) {
                return Err(Failure::Equilibrium);
            }
        }
        let values = self.assembly.stiffness(&cells, &self.elements);
        let mut cycle = Cycle::new(&self.assembly.pattern, values, &self.fixed, &self.links)?;
        let (u, rounds) = self.iterate(&cells, previous, tol, maxit, &mut cycle)?;
        let full = self.expand(&u);
        let mut sensitivity = Vec::with_capacity(self.count());
        let mut stress = Vec::with_capacity(self.count());
        let mut compliance = 0.0;
        for cell in &cells {
            let element = &self.elements[cell.template];
            let (density, sigma) = element.response(&cell.gather(&full), system.law);
            sensitivity.push(density);
            stress.push(cell.scale * sigma);
            compliance += density * element.volume * cell.scale;
        }
        if !positive(compliance) || !stress.iter().all(|v| v.is_finite()) {
            return Err(Failure::Equilibrium);
        }
        let response = Response {
            compliance,
            rounds,
            occupied_peak: None,
            stress,
            sensitivity,
            displacement: u.as_chunks::<3>().0.iter().copied().map(Vec3::from).collect(),
        };
        Ok((response, u))
    }

    /// Interpolation to the corners of the leaves.
    fn expand(&self, u: &[f64]) -> Vec<f64> {
        let mut full = vec![0.0; 3 * self.basis.corners()];
        for (i, d) in full.as_chunks_mut::<3>().0.iter_mut().enumerate() {
            for &(j, w) in self.basis.row(i) {
                for a in 0..3 {
                    d[a] += u[3 * j + a] * w;
                }
            }
        }
        full
    }

    fn constrain(&self, x: &mut [f64]) {
        for &i in &self.fixed {
            x[3 * i..3 * i + 3].fill(0.0);
        }
    }

    /// Matrix-free Hᵀ K H in double precision. Only the V-cycle
    /// uses single precision and explicit block storage.
    fn apply(&self, cells: &[Cell], x: &[f64], out: &mut [f64]) {
        out.fill(0.0);
        for cell in cells {
            let mut u = [[0.0; 3]; CORNERS];
            for (&node, v) in cell.nodes.iter().zip(&mut u) {
                for &(i, w) in self.basis.row(node) {
                    for a in 0..3 {
                        v[a] += w * x[3 * i + a];
                    }
                }
            }
            let displacement = u.as_flattened().try_into().expect("three components per corner");
            let f = self.elements[cell.template].stiffness.product(displacement);
            for (&node, v) in cell.nodes.iter().zip(f.as_chunks::<3>().0) {
                for &(i, w) in self.basis.row(node) {
                    let weight = w * cell.scale;
                    for a in 0..3 {
                        out[3 * i + a] += v[a] * weight;
                    }
                }
            }
        }
        self.constrain(out);
    }

    /// Flexible conjugate gradients. The preconditioned residual
    /// difference accounts for roundoff in the variable V-cycle.
    fn iterate(
        &self,
        cells: &[Cell],
        previous: &[f64],
        tol: f64,
        maxit: usize,
        cycle: &mut Cycle<'_>,
    ) -> Result<(Vec<f64>, usize), Failure> {
        let dot = |a: &[f64], b: &[f64]| a.iter().zip(b).map(|(x, y)| x * y).sum::<f64>();
        let norm = |a: &[f64]| sqrt(dot(a, a));
        let n = self.load.len();
        let load = norm(&self.load);
        if !positive(load) {
            return Err(Failure::Load);
        }
        let mut x = vec![0.0; n];
        if !previous.is_empty() {
            assert_eq!(previous.len(), n, "warm start on the same mesh");
            x.copy_from_slice(previous);
            self.constrain(&mut x);
        }
        let mut q = vec![0.0; n];
        self.apply(cells, &x, &mut q);
        let mut r: Vec<_> = self.load.iter().zip(&q).map(|(f, y)| f - y).collect();
        let mut residual = norm(&r);
        if !residual.is_finite() {
            return Err(Failure::Equilibrium);
        }
        match compare_with_tolerance(residual, RESTART * load, MEASURE_ACCURACY * load) {
            Comparison::Less => {}
            Comparison::Greater | Comparison::Within => {
                x.fill(0.0);
                r.copy_from_slice(&self.load);
                residual = load;
            }
        }
        let mut old = vec![0.0; n];
        let mut z = vec![0.0; n];
        let mut p = vec![0.0; n];
        let mut rhs = vec![[0.0; 3]; n / 3];
        let mut correction = rhs.clone();
        let mut rz = 0.0;
        let mut rounds = 0;
        while rounds < maxit {
            match compare_with_tolerance(residual, 0.0, tol * load) {
                Comparison::Less | Comparison::Within => break,
                Comparison::Greater => {}
            }
            for (v, &u) in rhs.as_flattened_mut().iter_mut().zip(&r) {
                *v = u as f32;
            }
            cycle.apply(&rhs, &mut correction);
            for (v, &u) in z.iter_mut().zip(correction.as_flattened()) {
                *v = f64::from(u);
            }
            self.constrain(&mut z);
            let next = dot(&r, &z);
            if !positive(next) {
                return Err(Failure::Equilibrium);
            }
            let beta = if rounds == 0 {
                0.0
            } else {
                larger_exact(
                    0.0,
                    (next - dot(&old, &z)) / rz,
                    "restart flexible CG on negative conjugacy",
                )
            };
            rz = next;
            for i in 0..n {
                p[i] = z[i] + beta * p[i];
            }
            self.apply(cells, &p, &mut q);
            let curvature = dot(&p, &q);
            if !positive(curvature) {
                return Err(Failure::Equilibrium);
            }
            let step = rz / curvature;
            old.copy_from_slice(&r);
            for i in 0..n {
                x[i] += step * p[i];
                r[i] -= step * q[i];
            }
            residual = norm(&r);
            if !residual.is_finite() {
                return Err(Failure::Equilibrium);
            }
            rounds += 1;
        }
        Ok((x, rounds))
    }
}

#[cfg(test)]
mod tests;
