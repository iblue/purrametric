//! Adaptive analysis for the density and subdivision searches. The
//! finest address space is the study grid. A volume average associates
//! each field with the leaves of a balanced octree on that lattice.

mod chunks;
mod cycle;
mod incidence;
mod shared;
mod sites;
mod sparse;
mod tree;
pub(crate) use sites::Sites;

use super::{CORNERS, Cell, Failure, Grid, Response, Structure, Vec3, array, positive};
use crate::element::Element;
use cycle::{Cycle, Link};
use incidence::Incidence;
use pm_numerics::{Comparison, MEASURE_ACCURACY, compare_with_tolerance, larger_exact, sqrt};
use pm_trace::Member;
use shared::{Sums, Triples, dot};
use sparse::Assembly;
use std::collections::BTreeMap;
use std::ops::Range;
use std::sync::Arc;
use tree::{Basis, Cube, Tree};

/// Relative allowance for retaining a warm start after a change of
/// stiffness. Discard a residual over 0.01 percent above a cold start.
const RESTART: f64 = 1.0001;

/// Elements or nodes that a member takes at a time in a product. They take some ten microseconds.
const GRAIN: usize = 128;
/// Independent nodes for each further thread.
const NODES_PER_THREAD: usize = 2048;
/// The most threads that build the matrices of a level.
const THREADS: usize = 8;
/// The most threads of an iterative solve. In a sweep the dependencies between the rows of an
/// adaptive mesh let hardly more of them work at the same time, and a sum is taken by one.
const SOLVERS: usize = 4;

/// The threads that build the matrices of a level with the given number of independent nodes.
fn threads(nodes: usize) -> usize {
    (1 + nodes / NODES_PER_THREAD).min(THREADS)
}

/// Parts of a list per thread. Threads that finish early take over from slower ones.
const PARTS_PER_THREAD: usize = 2;

/// Consecutive ranges that together cover `0..items`, for the given number of threads. A
/// single thread gets one range.
fn parts(items: usize, threads: usize) -> Vec<Range<usize>> {
    let count = if threads == 1 { 1 } else { threads * PARTS_PER_THREAD };
    let bound = |k: usize| k * items / count;
    (0..count).map(|k| bound(k)..bound(k + 1)).collect()
}

/// The lists of all items, computed on several threads and joined in the order of the items.
fn joined<I: Sync, T: Send>(items: &[I], threads: usize, list: impl Fn(&I) -> Vec<T> + Sync) -> Vec<T> {
    let lists = pm_trace::map_parallel(items, threads, |_, item| list(item));
    let mut lists = lists.into_iter();
    let mut out = lists.next().unwrap_or_default();
    out.reserve(lists.as_slice().iter().map(Vec::len).sum());
    lists.for_each(|list| out.extend(list));
    out
}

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
    incidence: Incidence,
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
        let incidence = Incidence::new(&basis, &cells);
        let assembly = Assembly::new(&basis, &incidence, &cells, &elements, &walls, radius)?;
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
            incidence,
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
        self.assembly.solve(&self.incidence, &rhs, warm, self.solvers())?;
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
        let values = self.assembly.stiffness(&cells, &self.elements, self.threads());
        let cycle = Cycle::new(&self.assembly.pattern, values, &self.fixed, &self.links)?;
        let (u, rounds) = self.iterate(&cells, previous, (tol, maxit), &cycle, self.solvers())?;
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

    /// One step that clears the motion of the fixed nodes.
    fn constrain(&self, member: &Member<'_>, x: &Triples<f64>) {
        member.once(|| self.fixed.iter().for_each(|&i| x.set(i, [0.0; 3])));
    }

    /// Steps for the matrix-free Hᵀ K H in double precision. Only the V-cycle
    /// uses single precision and explicit block storage. Every node adds the `forces` at the
    /// corners of its elements in the order of the elements.
    fn apply(&self, member: &Member<'_>, cells: &[Cell], x: &Triples<f64>, forces: &Triples<f64>, out: &Triples<f64>) {
        member.each(cells.len(), GRAIN, |range| {
            for e in range {
                let cell = &cells[e];
                let mut u = [[0.0; 3]; CORNERS];
                for (&node, v) in cell.nodes.iter().zip(&mut u) {
                    for &(i, w) in self.basis.row(node) {
                        let p = x.get(i);
                        for a in 0..3 {
                            v[a] += w * p[a];
                        }
                    }
                }
                let displacement = u.as_flattened().try_into().expect("three components per corner");
                let f = self.elements[cell.template].stiffness.product(displacement);
                for (corner, &v) in f.as_chunks::<3>().0.iter().enumerate() {
                    forces.set(CORNERS * e + corner, v);
                }
            }
        });
        member.each(out.len(), GRAIN, |range| {
            for i in range {
                let sum = self.incidence.of(i).iter().fold([0.0; 3], |sum, &(corner, w)| {
                    let corner = corner as usize;
                    let weight = w * cells[corner / CORNERS].scale;
                    let v = forces.get(corner);
                    array::from_fn(|a| sum[a] + v[a] * weight)
                });
                out.set(i, sum);
            }
        });
        self.constrain(member, out);
    }

    /// The threads that build the matrices of this mesh.
    fn threads(&self) -> usize {
        threads(self.basis.masters.len())
    }

    /// The threads that an iterative solve on this mesh is worth.
    fn solvers(&self) -> usize {
        self.threads().min(SOLVERS)
    }

    /// Flexible conjugate gradients on up to `threads` threads. The preconditioned
    /// residual difference accounts for roundoff in the variable V-cycle. The result
    /// does not depend on the number of threads.
    fn iterate(
        &self,
        cells: &[Cell],
        previous: &[f64],
        limits: (f64, usize),
        cycle: &Cycle<'_>,
        threads: usize,
    ) -> Result<(Vec<f64>, usize), Failure> {
        let n = self.load.len() / 3;
        assert!(
            previous.is_empty() || previous.len() == 3 * n,
            "warm start on the same mesh"
        );
        let load = self.load.as_chunks::<3>().0;
        let work = Work::new(n, cells.len());
        let rounds = pm_trace::team(threads, |member| {
            work.load.fill(member, |i| load[i]);
            if let Some(start) = previous.as_chunks::<3>().0.get(..n) {
                work.x.fill(member, |i| start[i]);
                self.constrain(member, &work.x);
            }
            self.descend(member, cells, limits, cycle, &work)
        })?;
        Ok(((0..n).flat_map(|i| work.x.get(i)).collect(), rounds))
    }

    /// The program of one thread of [`Self::iterate`]. It starts at `work.x` and leaves the
    /// solution there. All threads compute the same scalars and take the same branches.
    fn descend(
        &self,
        member: &Member<'_>,
        cells: &[Cell],
        (tol, maxit): (f64, usize),
        cycle: &Cycle<'_>,
        work: &Work,
    ) -> Result<usize, Failure> {
        let Work {
            load,
            x,
            r,
            old,
            z,
            p,
            q,
            rhs,
            correction,
            forces,
            sums,
        } = work;
        let norm = |a: &Triples<f64>| {
            let [square] = sums.of(member, [&|| dot(a, a)]);
            sqrt(square)
        };
        let size = norm(load);
        if !positive(size) {
            return Err(Failure::Load);
        }
        self.apply(member, cells, x, forces, q);
        r.fill(member, |i| {
            let (f, y) = (load.get(i), q.get(i));
            array::from_fn(|a| f[a] - y[a])
        });
        let mut residual = norm(r);
        if !residual.is_finite() {
            return Err(Failure::Equilibrium);
        }
        match compare_with_tolerance(residual, RESTART * size, MEASURE_ACCURACY * size) {
            Comparison::Less => {}
            Comparison::Greater | Comparison::Within => {
                x.fill(member, |_| [0.0; 3]);
                r.fill(member, |i| load.get(i));
                residual = size;
            }
        }
        let mut rz = 0.0;
        let mut rounds = 0;
        while rounds < maxit {
            match compare_with_tolerance(residual, 0.0, tol * size) {
                Comparison::Less | Comparison::Within => break,
                Comparison::Greater => {}
            }
            rhs.fill(member, |i| r.get(i).map(|v| v as f32));
            cycle.apply(member, rhs, correction);
            z.fill(member, |i| correction.get(i).map(f64::from));
            self.constrain(member, z);
            let [next, last] = sums.of(member, [&|| dot(r, z), &|| dot(old, z)]);
            if !positive(next) {
                return Err(Failure::Equilibrium);
            }
            let beta = if rounds == 0 {
                0.0
            } else {
                larger_exact(0.0, (next - last) / rz, "restart flexible CG on negative conjugacy")
            };
            rz = next;
            p.fill(member, |i| {
                let (z, p) = (z.get(i), p.get(i));
                array::from_fn(|a| z[a] + beta * p[a])
            });
            self.apply(member, cells, p, forces, q);
            let [curvature] = sums.of(member, [&|| dot(p, q)]);
            if !positive(curvature) {
                return Err(Failure::Equilibrium);
            }
            let step = rz / curvature;
            x.fill(member, |i| {
                let (x, p) = (x.get(i), p.get(i));
                array::from_fn(|a| x[a] + step * p[a])
            });
            r.fill(member, |i| {
                let (r, q) = (r.get(i), q.get(i));
                old.set(i, r);
                array::from_fn(|a| r[a] - step * q[a])
            });
            residual = norm(r);
            if !residual.is_finite() {
                return Err(Failure::Equilibrium);
            }
            rounds += 1;
        }
        Ok(rounds)
    }
}

/// The vectors of a conjugate gradient solve, allocated once for all rounds.
struct Work {
    load: Triples<f64>,
    x: Triples<f64>,
    /// The residual and the one of the round before.
    r: Triples<f64>,
    old: Triples<f64>,
    z: Triples<f64>,
    p: Triples<f64>,
    q: Triples<f64>,
    rhs: Triples<f32>,
    correction: Triples<f32>,
    /// Three components per corner of every element.
    forces: Triples<f64>,
    sums: Sums,
}

impl Work {
    fn new(nodes: usize, elements: usize) -> Self {
        Self {
            load: Triples::new(nodes),
            x: Triples::new(nodes),
            r: Triples::new(nodes),
            old: Triples::new(nodes),
            z: Triples::new(nodes),
            p: Triples::new(nodes),
            q: Triples::new(nodes),
            rhs: Triples::new(nodes),
            correction: Triples::new(nodes),
            forces: Triples::new(CORNERS * elements),
            sums: Sums::default(),
        }
    }
}

#[cfg(test)]
mod tests;
