//! A portable equilibrium and design, shared by copies of a feature. The optimizer
//! compares the actual discrete problem byte for byte and checks the restored result
//! with the same full residual, recovery and solid checks as a newly computed result.
//! A checksum detects accidental damage. No equality decision relies on that checksum.

use std::{mem::size_of, sync::Arc};

use pm_numerics::{Comparison, MEASURE_ACCURACY, StableHasher, Vec3, compare_with_tolerance, equal_exact};

use super::{Failure, Job, Problem, Progress, Response, Solution, Study, Support};
use crate::domain::Domain;
use crate::surface::Boundary;
use crate::{Elasticity, Shape, positive};
use pm_subd::{Cage, CageBuilder};
use pm_topology::World;

/// The version of the discrete problem, evolution, surface and checkpoint encoding.
/// A different version is a cache miss, independent of the version of the containing part.
const VERSION: u8 = 14;
/// The fit occupies the high bits of the problem tag. Zero denotes the
/// constrained construction. The low bit records a verification grid.
const CONTOUR_VERSION: u8 = 8;
/// The small work history is bounded by the number of cycles and mass corrections.
const SUPPORT_RELATIONS: [Support; 3] = [Support::Cone, Support::Direct, Support::Stack];
/// Bound the stored history to a million iterations even on a fast host.
/// Each entry has three counts and five engineering measurements.
const MOST_STEPS: usize = 1 << 20;
/// The closed Cartesian contour has one quad per exposed side at most,
/// each with four corners and each edge shared by two quads.
const QUAD: usize = 4;
/// One decision bit per cell or node.
const BITS: usize = u8::BITS as usize;

/// Increasing byte order of the fields and little-endian scalar encodings, on every target.
#[derive(Default)]
struct Writer(Vec<u8>);

impl Writer {
    fn number(&mut self, n: usize) {
        self.0.extend_from_slice(&(n as u32).to_le_bytes());
    }

    fn scalar(&mut self, x: f64) {
        self.0.extend_from_slice(&x.to_le_bytes());
    }

    fn point(&mut self, p: Vec3) {
        self.scalar(p.x);
        self.scalar(p.y);
        self.scalar(p.z);
    }

    fn bits(&mut self, mask: &[bool]) {
        self.0.extend(mask.chunks(BITS).map(|piece| {
            piece
                .iter()
                .enumerate()
                .fold(0u8, |byte, (i, &on)| byte | (u8::from(on) << i))
        }));
    }

    /// The fitted grid, constitutive parameters, allowable cells, groups, constraints,
    /// clamped nodes and actual nodal load vector. No transient World IDs occur.
    fn problem(&mut self, problem: &Problem) {
        self.number(problem.study.time_seconds.unwrap_or_default() as usize);
        self.scalar(problem.study.stiffness_loss);
        self.scalar(problem.radius);
        // The fit determines the cut elements even for identical material bits.
        let fit = if problem.smooth { CONTOUR_VERSION } else { 0 };
        self.0.push((fit << 1) | u8::from(problem.verification.is_some()));
        if let Some(full) = &problem.verification {
            self.domain(problem, full);
        }
        if problem.contour && problem.verification.is_some() {
            // A stored net is measured on the analysis lattice alone. The
            // search lattice follows from it and enters only by its size.
            for n in problem.domain.grid.n {
                self.number(n);
            }
        } else {
            self.domain(problem, &problem.domain);
        }
    }

    fn domain(&mut self, problem: &Problem, domain: &Domain) {
        let grid = &domain.grid;
        for (i, &n) in grid.n.iter().enumerate() {
            self.number(n);
            for j in 0..=n {
                self.scalar(grid.at(i, j));
            }
        }
        let frame = grid.frame;
        for p in [frame.origin(), frame.x(), frame.y(), frame.z()] {
            self.point(p);
        }
        self.scalar(grid.pitch);
        self.number(grid.sectors);
        self.bits(&grid.mirror);
        self.bits(&[
            grid.extrude,
            grid.pole,
            grid.cylinder,
            grid.block,
            grid.support.is_some(),
        ]);
        if let Some(print) = grid.support {
            self.scalar(print.reach);
            for shape in &problem.study.shapes {
                if let Shape::Print(_, a) = shape {
                    self.scalar(*a);
                }
            }
        }
        let material = problem.study.material;
        self.scalar(material.density);
        self.scalar(material.strength);
        match material.elasticity {
            Elasticity::Isotropic { young, poisson } => {
                self.0.push(0);
                self.scalar(young);
                self.scalar(poisson);
            }
            Elasticity::Orthotropic {
                build,
                bead,
                young,
                poisson,
                shear,
            } => {
                self.0.push(1);
                for p in [build, bead, young, poisson, shear] {
                    self.point(p);
                }
            }
        }
        self.scalar(domain.mass);
        // All limits are strictly positive. Zero means no bound in that dimension.
        self.scalar(problem.limits.mass.unwrap_or(0.0));
        self.scalar(problem.limits.stress.unwrap_or(0.0));
        self.scalar(problem.limits.displacement.unwrap_or(0.0));
        for mask in [&domain.inside, &domain.excluded, &domain.required, &domain.fixed] {
            self.bits(mask);
        }
        // Most entries are exactly zero after assembly.
        for (i, &load) in domain.forces.iter().enumerate() {
            if !equal_exact(
                &load,
                &Vec3::ZERO,
                "the sparse checkpoint must reproduce every nonzero component of the assembled force vector",
            ) {
                self.number(i);
                self.point(load);
            }
        }
        self.number(domain.forces.len());
    }

    fn step(&mut self, p: &Progress) {
        self.number(p.total);
        self.number(p.rounds);
        self.number(p.cells);
        self.number(p.splits);
        self.number(p.merges);
        self.scalar(p.compliance);
        self.scalar(p.original_mass);
        self.scalar(p.mass);
        self.scalar(p.stress);
        self.scalar(p.displacement);
    }

    /// Store the selected smooth net. Time-limited simplification cannot
    /// be reconstructed solely from the cell field.
    fn contour(&mut self, cage: &Cage) {
        let topology = cage.topology();
        self.number(cage.vertex_count());
        self.number(cage.face_count());
        for &id in topology.vertex_ids() {
            self.point(cage.vertex(id).position());
        }
        for (_, face) in cage.faces() {
            assert_eq!(face.corners().len(), QUAD, "Cartesian volume nets have four sides");
            for &id in face.corners() {
                self.number(
                    topology
                        .vertex_index(id)
                        .expect("a corner has a dense vertex index")
                        .at(),
                );
            }
        }
    }

    fn finish(mut self) -> Arc<[u8]> {
        let checksum = StableHasher::hash_one(&self.0[..]);
        self.0.extend_from_slice(&checksum.to_le_bytes());
        self.0.into()
    }
}

/// A bounded cursor over the payload, excluding the trailing checksum. Sizes come
/// from the computed mesh and the iteration budget, never from unchecked lengths.
struct Reader<'a>(&'a [u8]);

impl<'a> Reader<'a> {
    fn open(bytes: &'a [u8]) -> Option<(Support, Self)> {
        let (data, stamp) = bytes.split_last_chunk::<{ size_of::<u64>() }>()?;
        if StableHasher::hash_one(data) != u64::from_le_bytes(*stamp) {
            return None;
        }
        let (&[VERSION, stage], rest) = data.split_first_chunk::<2>()? else {
            return None;
        };
        Some((*SUPPORT_RELATIONS.get(stage as usize)?, Self(rest)))
    }

    fn take(&mut self, n: usize) -> Option<&'a [u8]> {
        let (front, rest) = self.0.split_at_checked(n)?;
        self.0 = rest;
        Some(front)
    }

    fn number(&mut self) -> Option<usize> {
        Some(u32::from_le_bytes(self.take(size_of::<u32>())?.try_into().ok()?) as usize)
    }

    fn scalar(&mut self) -> Option<f64> {
        let value = f64::from_le_bytes(self.take(size_of::<f64>())?.try_into().ok()?);
        value.is_finite().then_some(value)
    }

    fn bits(&mut self, n: usize) -> Option<Vec<bool>> {
        let bytes = self.take(n.div_ceil(BITS))?;
        Some((0..n).map(|i| (bytes[i / BITS] >> (i % BITS)) & 1 != 0).collect())
    }

    /// Read a bounded, closed manifold net. The full size must fit the
    /// payload before allocating the first vertex or adding a Face.
    fn contour(&mut self, cells: usize) -> Option<Boundary> {
        let vertices = self.number()?;
        let faces = self.number()?;
        // The contour lattice is independent of the FE sampling. A very
        // small study can have fewer FE sites than fitted cage faces.
        let bound = crate::grid::SIDES.len() * cells.max(crate::surface::distance::SEED_CAP);
        if !(1..=bound).contains(&faces)
            || !(1..=QUAD * faces).contains(&vertices)
            || self.0.len() < vertices * 3 * size_of::<f64>() + faces * QUAD * size_of::<u32>()
        {
            return None;
        }
        let mut builder = CageBuilder::new(&Cage::new());
        let mut ids = Vec::with_capacity(vertices);
        for _ in 0..vertices {
            ids.push(builder.add_vertex(Vec3::new(self.scalar()?, self.scalar()?, self.scalar()?)));
        }
        for _ in 0..faces {
            let mut corners = [ids[0]; QUAD];
            for v in &mut corners {
                *v = *ids.get(self.number()?)?;
            }
            if corners.iter().enumerate().any(|(i, id)| corners[..i].contains(id)) {
                return None;
            }
            builder.add_face(&corners);
        }
        let cage = builder.finish().cage;
        cage.check().ok()?;
        (cage.vertex_count() == vertices && cage.topology().half_edge_count() == 2 * cage.edge_count())
            .then(|| Boundary::edited(&cage))
    }

    fn step(&mut self, iteration: usize, count: usize, cells: usize) -> Option<Progress> {
        let step = Progress {
            iteration,
            total: self.number()?,
            rounds: self.number()?,
            cells: self.number()?,
            splits: self.number()?,
            merges: self.number()?,
            compliance: self.scalar()?,
            original_mass: self.scalar()?,
            mass: self.scalar()?,
            stress: self.scalar()?,
            displacement: self.scalar()?,
            done: iteration == count,
        };
        if !(iteration..=MOST_STEPS).contains(&step.total)
            || !(1..=cells).contains(&step.cells)
            || step.splits > step.cells
            || step.merges > step.cells
            || (step.done && step.total != count)
            || ![step.compliance, step.original_mass, step.mass, step.displacement]
                .into_iter()
                .all(positive)
        {
            return None;
        }
        Some(step)
    }
}

impl Job {
    /// Writes only active, unconstrained motion. All other components are fixed zeros.
    /// `net` is the cage of a fitted net, none for the solid of a cell design.
    pub(super) fn save(&self, material: &[bool], response: &Response, net: Option<&Cage>) -> Arc<[u8]> {
        let problem = &self.problem;
        let mut writer = Writer::default();
        let stage = SUPPORT_RELATIONS
            .iter()
            .position(|&s| s == problem.support)
            .expect("every support relation has a position");
        writer.0.extend_from_slice(&[VERSION, stage as u8]);
        writer.problem(problem);
        writer.number(self.density_iteration.unwrap_or_default());
        writer.number(self.history.len());
        for step in &self.history {
            writer.step(step);
        }
        writer.bits(&[net.is_some()]);
        if let Some(cage) = net {
            writer.contour(cage);
        } else {
            let best = self
                .best
                .as_ref()
                .expect("a constrained solid has a measured material field");
            writer.bits(&best.design.material);
            if !best.design.field().is_empty() {
                for group in problem.rules.groups.iter().filter(|g| g.free) {
                    writer.scalar(best.design.field()[group.cells[0]]);
                }
            }
        }
        for i in problem.analysis_domain().moving(material) {
            writer.point(response.displacement[i]);
        }
        writer.finish()
    }

    /// Refuses a stale or invalid candidate without changing the initial problem.
    fn restore(&self, mut reader: Reader<'_>, bytes: &Arc<[u8]>) -> Option<Solution> {
        let problem = &self.problem;
        let mut identity = Writer::default();
        identity.problem(problem);
        if reader.take(identity.0.len())? != identity.0 {
            return None;
        }
        let density_iteration = std::num::NonZeroUsize::new(reader.number()?).map(|v| v.get());
        let count = reader.number()?;
        if density_iteration.is_some_and(|step| step >= count) {
            return None;
        }
        if !(1..=MOST_STEPS).contains(&count) {
            return None;
        }
        let full = problem.analysis_domain();
        let cells = problem.domain.grid.count();
        let history: Vec<_> = (1..=count)
            .map(|i| {
                reader.step(
                    i,
                    count,
                    if i == count || self.sizing.is_some() {
                        full.grid.count().max(cells)
                    } else {
                        cells
                    },
                )
            })
            .collect::<Option<_>>()?;
        let progress = *history.last()?;
        let net = reader.bits(1)?[0];
        let (solid, system, material) = if net {
            let mut boundary = reader.contour(cells)?;
            let solid = boundary.trim_trial(&problem.domain, &problem.masks).ok()?;
            let (system, material) = problem.integrate(&solid).ok()?;
            (solid, system, material)
        } else {
            let material = reader.bits(cells)?;
            let mut design = problem.rules.restore(&problem.domain.grid, &self.design, &material)?;
            if self.search.is_some() {
                design.set_level(&problem.rules, |_| reader.scalar())?;
            }
            let solid = problem.reconstruct(&design).ok()?;
            let super::Candidate {
                solid,
                system,
                material,
            } = problem.connect(&design, solid).ok()?;
            (solid, system, material)
        };
        let mut u = vec![0.0; 3 * full.nodes.len()];
        for i in full.moving(&material) {
            for k in 0..3 {
                u[3 * i + k] = reader.scalar()?;
            }
        }
        if !reader.0.is_empty() {
            return None;
        }
        let response = system.verify(&material, &u, progress.rounds).ok()?;
        let within = |x: f64, y: f64| match compare_with_tolerance(x, y, MEASURE_ACCURACY * y.abs()) {
            Comparison::Within => true,
            Comparison::Less | Comparison::Greater => false,
        };
        if progress.cells != material.iter().filter(|&&m| m).count()
            || !within(progress.mass, solid.mass)
            || !within(progress.original_mass, problem.domain.mass)
            || !within(progress.compliance, response.compliance)
            || !within(progress.stress, response.peak_stress())
            || !within(progress.displacement, response.peak_displacement())
        {
            return None;
        }
        problem.limits.check(&progress).ok()?;
        let mut solution = solid.solution(full, problem.limits.mass, &system, &material, &response, progress);
        solution.report.history = history;
        solution.report.density_iteration = density_iteration;
        solution.report.checkpoint = bytes.clone();
        Some(solution)
    }
}

impl Domain {
    /// A node carries an unknown precisely when it meets at least one active element
    /// and has no prescribed displacement.
    fn moving(&self, material: &[bool]) -> impl Iterator<Item = usize> {
        let mut used = vec![false; self.nodes.len()];
        for (i, &active) in material.iter().enumerate() {
            if active {
                for j in self.grid.nodes(i) {
                    used[j] = !self.fixed[j];
                }
            }
        }
        used.into_iter().enumerate().filter_map(|(i, used)| used.then_some(i))
    }
}

impl Study {
    /// Restores an equilibrium only when its input, residual and reconstructed
    /// solid all agree. Never starts an optimization on a cache miss.
    ///
    /// # Preconditions
    /// The study IDs refer to live objects in `world`.
    ///
    /// # Errors
    /// Returns none for missing, corrupt, stale or unverifiable data.
    ///
    /// # Cost
    /// At most one classification, one reconstruction and one residual check.
    pub fn restore(&self, world: &World, bytes: &Arc<[u8]>) -> Option<Solution> {
        let (stage, reader) = Reader::open(bytes)?;
        if stage != Support::Cone && !self.shapes.iter().any(|s| matches!(s, Shape::Print(..))) {
            return None;
        }
        self.begin(world, stage).ok()?.restore(reader, bytes)
    }

    /// Obtains the result for this study, reusing a matching [`Report::checkpoint`].
    /// Stale, incompatible and damaged checkpoints are discarded. Every reused
    /// solution passes the full equilibrium and solid checks.
    ///
    /// # Parameters
    /// - `world` contains the Body and Face IDs of this study.
    /// - `checkpoint` is the optional saved result of an earlier solve.
    ///
    /// # Returns
    /// The accepted subdivision solid, history and structural fields.
    ///
    /// # Preconditions
    /// IDs are live in `world`.
    ///
    /// # Errors
    /// Errors of [`Study::start`] and [`Job::finish`] on a fresh solve.
    ///
    /// # Cost
    /// A hit takes one domain classification, one fine matrix product, stress recovery
    /// and one solid reconstruction. A miss takes the cost of the new solve as well.
    ///
    /// # Examples
    /// ```
    /// # use pm_topology::World;
    /// # use pm_optimization::{Study,Report,Solution,Failure};
    /// fn reopen(s:&Study,world:&World,prior:&Report)->Result<Solution,Failure>{
    ///     s.solve(world,Some(&prior.checkpoint))
    /// }
    /// ```
    pub fn solve(&self, world: &World, checkpoint: Option<&Arc<[u8]>>) -> Result<Solution, Failure> {
        if let Some(solution) = checkpoint.and_then(|bytes| self.restore(world, bytes)) {
            return Ok(solution);
        }
        self.start(world)?.finish()
    }
}
