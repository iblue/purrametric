//! Elastic equilibrium on the retained cells. Constrained rows and columns vanish on the
//! free subspace. Empty cells contribute no stiffness. Force and displacement are work conjugate.

use std::array;

mod cut;
mod fem;
pub(crate) use fem::{Borders, Fem, Sites};
mod multigrid;
mod sweep;
mod transfer;
use crate::grid::Grid;
mod operator;
mod packing;
use operator::Operator;
use pm_numerics::{Vec3, largest_exact};

use crate::domain::Domain;
use crate::element::{Brick, CORNERS, DOFS, Law};
use crate::{Failure, positive};

/// Covers bending of slender members across the full automatic range. A mechanism must not
/// keep a request busy for the full number of unknowns of a fine grid.
const MAX_ROUNDS: usize = 4096;

/// Number of fine elements per task. The loop computes the constitutive
/// response at eight Gauss points of each cell, or assembles 24² products
/// into each parent stiffness. Eight thousand contributions keep the
/// working set of the element data below a megabyte, with enough work
/// to amortize a call to a worker on the shared pool.
const ELEMENT_GRAIN: usize = 8192;

/// Work on disjoint portions of a mesh in deterministic index order.
/// Each item owns its output slices. Workers acquire a single lock per
/// item to take the slices and never share a mutable entry.
fn batches<T: Send>(items: impl ExactSizeIterator<Item = T>, apply: impl Fn(usize, T) + Sync) {
    use std::sync::{Mutex, PoisonError};
    if items.len() <= 1 || pm_trace::threads() == 1 {
        for (i, item) in items.enumerate() {
            apply(i, item);
        }
        return;
    }
    let tasks: Vec<_> = items.map(|item| Mutex::new(Some(item))).collect();
    pm_trace::map_parallel(&tasks, pm_trace::threads(), |i, task| {
        let item = task
            .lock()
            .unwrap_or_else(PoisonError::into_inner)
            .take()
            .expect("each mesh batch is claimed once");
        apply(i, item);
    });
}

/// Maps the eight local nodes to the shared global displacement vector.
#[derive(Clone, Copy, Debug)]
struct Cell {
    index: usize,
    nodes: [usize; CORNERS],
    template: usize,
    /// Effective elasticity relative to solid material. Unity for an ordinary brick.
    scale: f64,
}

impl Cell {
    /// A most frequent translation class in the active set. A tie uses
    /// the larger class index so the choice is independent of traversal.
    fn common(cells: &[Cell], classes: usize) -> usize {
        let mut uses = vec![0usize; classes];
        for c in cells {
            uses[c.template] += 1;
        }
        uses.into_iter()
            .enumerate()
            .max_by_key(|&(_, count)| count)
            .map_or(0, |(i, _)| i)
    }

    /// A repeated stiffness is reusable unscaled only at unit modulus.
    fn reference(&self, common: usize) -> bool {
        self.template == common
            && pm_numerics::equal_exact(&self.scale, &1.0, "sharing requires identical stiffness scales")
    }

    #[inline]
    fn gather(&self, x: &[f64]) -> [f64; DOFS] {
        array::from_fn(|i| x[3 * self.nodes[i / 3] + i % 3])
    }

    #[inline]
    fn scatter(&self, local: &[f64; DOFS], out: &mut [f64]) {
        for (&node, f) in self.nodes.iter().zip(local.as_chunks::<3>().0) {
            let at = 3 * node;
            out[at] += f[0] * self.scale;
            out[at + 1] += f[1] * self.scale;
            out[at + 2] += f[2] * self.scale;
        }
    }
}

/// Geometry, elastic law and external forces, fixed through all design steps.
/// There is one stiffness matrix per congruent translation class.
#[derive(Clone, Debug)]
pub(crate) struct Structure {
    law: Law,
    bricks: Vec<Brick>,
    cells: Vec<Cell>,
    load: Vec<f64>,
    fixed: Vec<usize>,
    grid: Grid,
}

/// Nodal displacements and element results of one equilibrium configuration.
#[derive(Clone, Debug)]
pub(crate) struct Response {
    pub(crate) displacement: Vec<Vec3>,
    /// A cut can leave interpolation nodes outside material.
    occupied_peak: Option<f64>,
    pub(crate) stress: Vec<f64>,
    pub(crate) sensitivity: Vec<f64>,
    pub(crate) compliance: f64,
    pub(crate) rounds: usize,
}

impl Structure {
    pub(crate) fn new(domain: &Domain, law: Law) -> Result<Self, Failure> {
        let grid = &domain.grid;
        let mut bricks = Vec::new();
        let mut cells = Vec::with_capacity(grid.count());
        for i in 0..grid.count() {
            let nodes = grid.nodes(i);
            let template = grid.template(i);
            if template == bricks.len() {
                bricks.push(Brick::new(nodes.map(|id| domain.nodes[id]), law)?);
            }
            cells.push(Cell {
                index: i,
                nodes,
                template,
                scale: 1.0,
            });
        }
        let fixed = domain
            .fixed
            .iter()
            .enumerate()
            .filter_map(|(i, &b)| b.then_some(i))
            .collect();
        let load = Vec3::flatten(domain.forces.iter().copied());
        Ok(Self {
            law,
            bricks,
            cells,
            load,
            fixed,
            grid: grid.clone(),
        })
    }

    pub(crate) fn volume(&self, i: usize) -> f64 {
        self.bricks[self.cells[i].template].volume
    }

    /// Volume-weighted equivalent stress and area-weighted fixture tension
    /// on the verified material. The stress quantile excludes the highest
    /// thousandth of the volume. The pull excludes the top two percent of
    /// fixture area to limit sensitivity to edge singularities.
    pub(crate) fn statistics(&self, domain: &Domain, material: &[bool], response: &Response) -> (f64, f64, f64, f64) {
        const STRESS_SHARE: f64 = 0.999;
        const PULL_SHARE: f64 = 0.98;
        let mut stresses: Vec<_> = material
            .iter()
            .enumerate()
            .filter(|&(_, &on)| on)
            .map(|(i, _)| (response.stress[i], self.volume(i)))
            .collect();
        let mut area = 0.0;
        let mut pulls = Vec::new();
        for patch in &domain.contacts {
            if let Some((weight, normal)) = patch.fixture {
                area += weight;
                if material[patch.cell] {
                    let cell = &self.cells[patch.cell];
                    let motion = cell.nodes.map(|node| response.displacement[node]);
                    pulls.push((self.bricks[cell.template].pull(motion, self.law, normal), weight));
                }
            }
        }
        let displacement = largest_exact(
            domain
                .forces
                .iter()
                .zip(&response.displacement)
                .filter(|(force, _)| crate::positive(force.length()))
                .map(|(_, u)| u.length()),
            0.0,
            "largest motion among loaded nodes",
        );
        (
            pm_analysis::weighted_percentile(&mut stresses, STRESS_SHARE).unwrap_or_default(),
            area,
            pm_analysis::weighted_percentile(&mut pulls, PULL_SHARE).unwrap_or_default(),
            displacement,
        )
    }

    /// Shares a cut cell's integration boxes with the field interpolator.
    pub(crate) fn cuts(&self, i: usize) -> Option<&std::sync::Arc<[pm_numerics::Box3]>> {
        self.bricks[self.cells[i].template].cuts()
    }

    /// Adds the stress integrals at shared nodes, including coincident corners
    /// at a pole. Every node touched by material has a strictly positive weight.
    pub(crate) fn recover(&self, material: &[bool], response: &Response) -> Vec<f64> {
        let mut sums = vec![(0.0, 0.0); response.displacement.len()];
        for (cell, &active) in self.cells.iter().zip(material) {
            if !active {
                continue;
            }
            let motion = cell.nodes.map(|node| response.displacement[node]);
            let weights = self.bricks[cell.template].stress_integrals(motion, self.law);
            for (node, (value, w)) in cell.nodes.into_iter().zip(weights) {
                sums[node].0 += value;
                sums[node].1 += w;
            }
        }
        sums.into_iter()
            .map(|(value, w)| if positive(w) { value / w } else { 0.0 })
            .collect()
    }

    /// The material nodes are shared by the solver and saved equilibrium verification.
    fn active(&self, material: &[bool]) -> Vec<Cell> {
        self.cells
            .iter()
            .zip(material)
            .filter_map(|(&c, &used)| used.then_some(c))
            .collect()
    }

    /// Solves for the current design and independently checks the assembled residual. The
    /// energy density gives the first variation of compliance with a change of local stiffness.
    pub(crate) fn solve(&self, material: &[bool]) -> Result<Response, Failure> {
        self.solve_checked(material, |_| false)
    }

    /// Resolve the response again from the converged displacement if
    /// a quantity is close to an acceptance threshold.
    pub(crate) fn solve_checked(
        &self,
        material: &[bool],
        refine: impl FnOnce(&Response) -> bool,
    ) -> Result<Response, Failure> {
        let matrices: Vec<_> = self.bricks.iter().map(|b| &b.stiffness).collect();
        let active = self.active(material);
        let operator = self.operator(&active, &matrices);
        let first = operator.solve()?;
        let response = self.response(material, &first.motion, first.rounds, first.compliance)?;
        if !refine(&response) {
            return Ok(response);
        }
        let next = operator.refine(&first.motion)?;
        self.response(material, &next.motion, first.rounds + next.rounds, next.compliance)
    }

    fn operator<'a>(&'a self, active: &'a [Cell], matrices: &'a [&'a crate::element::Stiffness]) -> Operator<'a> {
        Operator {
            grid: &self.grid,
            cells: active,
            matrices,
            load: &self.load,
            fixed: &self.fixed,
        }
    }

    /// Checks a candidate nodal field by the full assembled residual, without a linear solve.
    /// Input motion has exactly three entries per node and vanishes on fixed and unused nodes.
    pub(crate) fn verify(&self, material: &[bool], u: &[f64], rounds: usize) -> Result<Response, Failure> {
        let matrices: Vec<_> = self.bricks.iter().map(|b| &b.stiffness).collect();
        let active = self.active(material);
        let work = self
            .operator(&active, &matrices)
            .verify(u, &mut vec![0.0; self.load.len()])?;
        self.response(material, u, rounds, work)
    }

    /// Recover fields and the virtual work of an increase in element modulus.
    ///
    /// # Preconditions
    /// Material is indexed by grid cell, motion by node.
    fn response(&self, material: &[bool], u: &[f64], rounds: usize, compliance: f64) -> Result<Response, Failure> {
        let mut sensitivity = vec![0.0; self.cells.len()];
        let mut stress = vec![0.0; self.cells.len()];
        let slices = sensitivity
            .chunks_mut(ELEMENT_GRAIN)
            .zip(stress.chunks_mut(ELEMENT_GRAIN));
        batches(slices, |i, (sensitivity, stress)| {
            let base = i * ELEMENT_GRAIN;
            for i in 0..sensitivity.len() {
                let index = base + i;
                if !material[index] {
                    continue;
                }
                let c = &self.cells[index];
                (sensitivity[i], stress[i]) = self.bricks[c.template].response(&c.gather(u), self.law);
            }
        });
        if !sensitivity.iter().chain(&stress).all(|x| x.is_finite()) {
            return Err(Failure::Equilibrium);
        }
        let displacement: Vec<_> = u.as_chunks::<3>().0.iter().copied().map(Vec3::from).collect();
        let occupied_peak = self.bricks.iter().any(|b| b.cuts().is_some()).then(|| {
            let peaks = self
                .cells
                .iter()
                .zip(material)
                .filter(|(_, active)| **active)
                .map(|(c, _)| self.bricks[c.template].peak(c.nodes.map(|i| displacement[i])));
            largest_exact(peaks, 0.0, "largest displacement in occupied material")
        });
        Ok(Response {
            displacement,
            occupied_peak,
            stress,
            sensitivity,
            compliance,
            rounds,
        })
    }
}

impl Response {
    pub(crate) fn peak_stress(&self) -> f64 {
        largest_exact(
            self.stress.iter().copied(),
            0.0,
            "maximum of sampled equivalent stresses",
        )
    }

    pub(crate) fn peak_displacement(&self) -> f64 {
        self.occupied_peak.unwrap_or_else(|| {
            largest_exact(
                self.displacement.iter().map(|d| d.length()),
                0.0,
                "maximum nodal displacement",
            )
        })
    }
}
