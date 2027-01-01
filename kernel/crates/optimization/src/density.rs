//! Density optimization on adaptive octree leaves. A Helmholtz filter and
//! volume-preserving projection supply the physical density for a penalized
//! elastic solve. Both gradients return through the same filter.

use std::sync::Arc;

use pm_numerics::{Comparison, DisjointSets, EQUILIBRIUM_RESIDUAL, MEASURE_ACCURACY, clamp_exact, classify, pow, sqrt};

use crate::design::{Design, Pools, Rules, solid};
use crate::domain::Domain;
use crate::structure::{Borders, Fem, Response, Structure};
use crate::{Failure, positive};

mod projection;
mod refine;
mod samples;
mod schedule;
mod update;
use projection::Physical;
use samples::Samples;
use schedule::{Budget, SHARP, Schedule};

/// A million-to-one stiffness contrast keeps the linear system positive
/// definite through the search, even on a completely empty leaf.
const MIN_MODULUS: f64 = 1.0e-6;
/// Start with at least one percent of each free cell available to the
/// multiplicative design update, even at the prescribed mass alone.
const INITIAL_SEED: f64 = 0.01;
/// Each density step permits sixty multigrid cycles for the force solve.
const FORCE_ROUNDS: usize = 60;

/// One search. The design has one value per site of the current mesh. The
/// displacement and both filter starts use its independent nodes. Clones
/// share all arrays and the current mesh until the following update.
#[derive(Clone, Debug)]
pub(crate) struct Topo {
    fem: Arc<Fem>,
    samples: Arc<Samples>,
    x: Arc<[f64]>,
    motion: Arc<[f64]>,
    volume_start: Arc<[f32]>,
    gain_start: Arc<[f32]>,
    target: f64,
    schedule: Schedule,
}

/// Results of a density step. The final field incorporates the last design
/// update at full sharpness. Its nodal values and threshold define the surface.
/// The response is always that of the last equilibrium actually measured.
pub(crate) struct Layout {
    pub(crate) response: Response,
    /// Physical density of every lattice cell.
    pub(crate) samples: Vec<f64>,
    /// A discrete projection with connected prescribed regions when
    /// thresholding the continuous field would sever a load path.
    pub(crate) connected: Option<Vec<f64>>,
    /// The filtered field at the lattice nodes, empty before the last step.
    pub(crate) nodal: Vec<f64>,
    pub(crate) eta: f64,
    pub(crate) mass: f64,
    pub(crate) remaining: usize,
    pub(crate) leaves: usize,
    pub(crate) adaptation: (usize, usize),
    pub(crate) sharpening: bool,
}

impl Topo {
    /// Forecast of the elements that the finest mesh of a search can have in the given
    /// reference seconds. The border between solid and void needs most of them.
    pub(crate) fn capacity(seconds: f64) -> f64 {
        Schedule::capacity(seconds)
    }

    /// Initialize the free material uniformly from the mass after subtracting
    /// the cells at fixed density.
    ///
    /// # Preconditions
    /// The domain, structural operator, rules and initial material refer to
    /// the same study. The mass in kg, filter radius in mm and work budget
    /// in reference seconds are positive. All prescribed cells are initially present.
    ///
    /// # Errors
    /// Returns the octree construction error if the initial domain cannot
    /// be resolved, or a mass error if it has no free material.
    ///
    /// # Cost
    /// Linear storage in the grid and the initial finite element hierarchy.
    pub(crate) fn new(
        system: &Structure,
        domain: &Domain,
        rules: &Rules,
        initial: &Design,
        target: f64,
        radius: f64,
        seconds: f64,
    ) -> Result<Self, Failure> {
        assert!(
            positive(seconds) && positive(radius) && positive(target),
            "positive search parameters"
        );
        let prescribed: f64 = rules.groups.iter().filter(|g| !g.free).map(|g| g.mass).sum();
        let available = initial.mass - prescribed;
        match classify(available, MEASURE_ACCURACY * initial.mass) {
            Comparison::Greater => {}
            Comparison::Less | Comparison::Within => return Err(Failure::Mass),
        }
        let fraction = clamp_exact(
            (target - prescribed) / available,
            INITIAL_SEED,
            1.0,
            "initial free density",
        );
        // Design variables on lattice cells follow the supports cell by cell, and a leaf that
        // averages them with prescribed material hides the layout there.
        let borders = Borders {
            open: domain.open_sides().into(),
            resolved: if domain.grid.free_volume() {
                Arc::from([])
            } else {
                domain.required.as_slice().into()
            },
        };
        let fem = Fem::walled(system, &initial.material, radius, borders)?;
        let samples = Samples::new(&fem, system, domain, rules, initial, None);
        let x = samples.assign(&vec![fraction; fem.count()]);
        Ok(Self {
            fem: Arc::new(fem),
            samples: Arc::new(samples),
            x,
            motion: Arc::from([]),
            volume_start: Arc::from([]),
            gain_start: Arc::from([]),
            target,
            schedule: Schedule::new(seconds, domain.grid.free_volume()),
        })
    }

    /// Reference time used by the steps so far in seconds.
    pub(crate) fn elapsed(&self) -> f64 {
        self.schedule.elapsed()
    }

    /// The mesh of the next equilibrium.
    pub(crate) fn mesh(&self) -> &Fem {
        &self.fem
    }

    /// Response of the complete design space on the initial mesh and the
    /// number of its elements, before any material is removed.
    ///
    /// # Errors
    /// As for a density step.
    pub(crate) fn reference(&self, system: &Structure) -> Result<(Response, usize), Failure> {
        let samples = &self.samples;
        let scale: Vec<_> = samples.enabled.iter().map(|&on| f64::from(on)).collect();
        let residual = sqrt(EQUILIBRIUM_RESIDUAL);
        let (response, _) = self
            .fem
            .solve(system, &samples.sites, &scale, &[], residual, FORCE_ROUNDS)?;
        Ok((response, self.fem.count()))
    }

    /// The SIMP relative modulus and its derivative use the same void floor.
    fn stiffness(rho: f64, p: f64) -> f64 {
        MIN_MODULUS + (1.0 - MIN_MODULUS) * pow(rho, p)
    }

    fn stiffness_slope(rho: f64, p: f64) -> f64 {
        p * (1.0 - MIN_MODULUS) * pow(rho, p - 1.0)
    }

    /// Filter, impose geometric restrictions and fit a threshold. A constrained
    /// section or print needs connected load paths when its final field is cut.
    /// Each active bridge joins two blocks before support is projected again.
    /// Connecting requires one site per lattice cell.
    fn physical(
        &mut self,
        system: &Structure,
        rules: &Rules,
        initial: &Design,
        beta: f64,
        connect: bool,
    ) -> Result<Physical, Failure> {
        let sites = &self.samples;
        let means = self.fem.filter(&sites.sites, &self.x, &mut self.volume_start)?;
        if !means.iter().all(|v| v.is_finite()) {
            return Err(Failure::Equilibrium);
        }
        let mut samples = sites.sites.gather(&means);
        for (x, &enabled) in samples.iter_mut().zip(&sites.enabled) {
            *x = if enabled {
                clamp_exact(*x, 0.0, 1.0, "admissible range of an element density")
            } else {
                0.0
            };
        }
        sites.share(&mut samples);
        let mut bridges = None;
        let mut unbridged = None;
        loop {
            let mut field = samples.clone();
            let pools = rules.project_field(system, initial, &mut field, bridges.as_mut());
            let mut physical = Physical::project(sites, field, pools, beta, self.target);
            if connect && let Some(gap) = rules.gap(physical.samples.iter().copied().map(solid).collect()) {
                let links = bridges.get_or_insert_with(|| DisjointSets::new(samples.len()));
                gap.link(rules, initial, system, &physical.samples, &[], links);
                unbridged.get_or_insert(physical);
                continue;
            }
            // The threshold belongs to the filtered nodal values. A
            // discrete bridge changes only the sharp manufacturing trial.
            if let Some(mut original) = unbridged {
                original.connected = Some(physical.samples);
                physical = original;
            }
            return Ok(physical);
        }
    }

    /// Advance the continuation by one equilibrium and one optimality
    /// criteria step. A zero estimate means the final sharp field is ready.
    ///
    /// # Preconditions
    /// The arguments are those used to start this search. No further steps
    /// are requested after the estimate becomes zero.
    ///
    /// # Errors
    /// Returns a filter, equilibrium or mesh error on a failed solve.
    ///
    /// # Cost
    /// Three scalar filter solves, one elastic equilibrium and linear passes
    /// over the sites. Adaptation sorts the leaves and rebuilds the hierarchy.
    /// The last step filters once more for surface construction, at every
    /// cell and node of the lattice.
    pub(crate) fn step(
        &mut self,
        system: &Structure,
        domain: &Domain,
        rules: &Rules,
        initial: &Design,
    ) -> Result<Layout, Failure> {
        let leaves = self.fem.count();
        let step = self.schedule.begin();
        let mut field = self.physical(system, rules, initial, step.beta, false)?;
        let scale: Vec<_> = field.samples.iter().map(|&rho| Self::stiffness(rho, step.p)).collect();
        let (response, motion) = self.fem.solve(
            system,
            &self.samples.sites,
            &scale,
            &self.motion,
            step.residual,
            FORCE_ROUNDS,
        )?;
        self.motion = motion.into();
        let (dc, dv) = self.adjoints(&field, system, &response, step.p)?;
        self.update(domain, step.movement, (&dc, &dv))?;
        let (remaining, budget) = self.schedule.finish(step, response.compliance, leaves, response.rounds);
        let mut adaptation = (0, 0);
        let mut nodal = Vec::new();
        let mut samples = Vec::new();
        if remaining == 0 {
            let cells = Samples::cells(&self.fem, system, domain, rules, initial, None);
            self.transfer(system, cells);
            field = self.physical(system, rules, initial, SHARP, true)?;
            nodal = self.fem.nodal(&domain.grid, &self.volume_start);
        } else {
            samples = self.samples.sites.spread(&field.samples);
        }
        if let Some(budget) = budget {
            let grid = &domain.grid;
            let (want, deepest) = budget.levels(&self.fem, grid, &self.samples, &field.samples, &response.sensitivity);
            let next = self.fem.adapt(system, &want, deepest)?;
            self.schedule.refit(next.count());
            adaptation = self.fem.changes(&next, grid);
            let sites = Samples::new(&next, system, domain, rules, initial, Some(&self.samples));
            self.motion = next.carry(grid, &self.fem, &self.motion).into();
            self.fem = Arc::new(next);
            self.transfer(system, sites);
        }
        if remaining == 0 {
            samples = field.samples;
        }
        Ok(Layout {
            response,
            samples,
            connected: field.connected,
            nodal,
            eta: field.eta,
            mass: field.mass,
            remaining,
            leaves,
            adaptation,
            sharpening: pm_numerics::compare_exact(step.beta, 1.0, "projection ramp above its initial value").is_gt(),
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{Action, Resolution, Shape, tests::bar};
    use pm_numerics::Vec3;

    #[test]
    fn the_last_projection_uses_the_updated_variables_and_a_full_sharpness_cut() {
        let (world, mut study) = bar();
        study.loads[0].1 = Action::Force(-Vec3::Z);
        let mut domain = Domain::new(&world, &study).unwrap();
        let system = Structure::new(&domain, study.material.law().unwrap()).unwrap();
        let (rules, initial) = Rules::new(&mut domain, &system).unwrap();
        let target = 0.6 * initial.mass;
        let mut topo = Topo::new(&system, &domain, &rules, &initial, target, 1.0, f64::MIN_POSITIVE).unwrap();
        let prior = topo.clone();
        let last = topo.step(&system, &domain, &rules, &initial).unwrap();
        assert_eq!(last.remaining, 0);
        assert!(last.response.compliance > 0.0);
        assert_ne!(topo.x, prior.x);
        assert_eq!(last.nodal.len(), domain.nodes.len());
        let final_field = topo.physical(&system, &rules, &initial, SHARP, false).unwrap();
        assert!(last.samples.len() == domain.grid.count());
        assert_eq!(last.eta, final_field.eta);
        assert_eq!(last.mass, final_field.mass);
        assert_eq!(last.samples, final_field.samples);
        let connected = last.connected.as_ref().unwrap();
        assert_ne!(*connected, last.samples);
        assert!(rules.gap(connected.iter().copied().map(solid).collect()).is_none());
        assert!(last.samples.iter().all(|v| (0.0..=1.0).contains(v)));
        for (i, &fixed) in domain.required.iter().enumerate() {
            if fixed {
                assert_eq!(last.samples[i], 1.0);
            }
        }
        let mass = topo
            .x
            .iter()
            .enumerate()
            .map(|(i, x)| x * topo.samples.sites.volume(i))
            .sum::<f64>()
            * domain.kg_per_volume;
        assert!((mass - target).abs() < target * 1.0e-6);
    }

    #[test]
    fn an_extruded_load_path_respects_the_column_equalities() {
        let (world, mut study) = bar();
        study.shapes = vec![Shape::Extrude(Vec3::Y)];
        study.loads[0].1 = Action::Force(-Vec3::Z);
        let mut domain = Domain::new(&world, &study).unwrap();
        let system = Structure::new(&domain, study.material.law().unwrap()).unwrap();
        let (rules, initial) = Rules::new(&mut domain, &system).unwrap();
        let target = 0.4 * initial.mass;
        let mut topo = Topo::new(&system, &domain, &rules, &initial, target, 1.0, f64::MIN_POSITIVE).unwrap();
        let last = loop {
            let layout = topo.step(&system, &domain, &rules, &initial).unwrap();
            if layout.remaining == 0 {
                break layout;
            }
        };
        let samples = last.connected.as_ref().unwrap_or(&last.samples);
        assert!(rules.gap(samples.iter().copied().map(solid).collect()).is_none());
        for group in &rules.groups {
            let at = samples[group.cells[0]];
            assert!(group.cells.iter().all(|&i| samples[i] == at));
        }
    }

    #[test]
    fn a_repeated_search_takes_the_same_steps_to_the_same_design() {
        let (world, mut study) = bar();
        study.resolution = Resolution::Volume(0.125);
        let mut domain = Domain::new(&world, &study).unwrap();
        let system = Structure::new(&domain, study.material.law().unwrap()).unwrap();
        let (rules, initial) = Rules::new(&mut domain, &system).unwrap();
        let target = 0.5 * initial.mass;
        let first = Topo::new(&system, &domain, &rules, &initial, target, 1.0, 0.25).unwrap();
        let run = |mut topo: Topo, pause: std::time::Duration| {
            let mut steps = Vec::new();
            loop {
                std::thread::sleep(pause);
                let layout = topo.step(&system, &domain, &rules, &initial).unwrap();
                steps.push((layout.remaining, layout.leaves, layout.response.compliance));
                if layout.remaining == 0 {
                    return (steps, layout.samples, layout.nodal, topo.elapsed());
                }
            }
        };
        let quick = run(first.clone(), std::time::Duration::ZERO);
        let slow = run(first, std::time::Duration::from_millis(5));
        assert!(quick.0.len() > 1 && quick.3 > 0.0);
        assert_eq!(quick, slow);
    }

    #[test]
    fn coarsening_preserves_the_volume_of_the_design_and_marks_the_equilibrium_front() {
        let (world, mut study) = bar();
        study.resolution = Resolution::Volume(0.125);
        let mut domain = Domain::new(&world, &study).unwrap();
        let system = Structure::new(&domain, study.material.law().unwrap()).unwrap();
        let (rules, initial) = Rules::new(&mut domain, &system).unwrap();
        let target = 0.5 * initial.mass;
        let mut topo = Topo::new(&system, &domain, &rules, &initial, target, 1.0, 0.25).unwrap();
        let grid = &domain.grid;
        let samples = |fem: &Fem| Samples::new(fem, &system, &domain, &rules, &initial, None);
        let material = |i| {
            if domain.required[i] {
                1.0
            } else if grid.coordinates(i)[0].is_multiple_of(2) {
                0.1
            } else {
                0.3
            }
        };
        let cells: Vec<_> = (0..grid.count()).map(material).collect();
        topo.x = topo.samples.sites.average(&system, &cells).into();
        let integral = |topo: &Topo| {
            let sites = &topo.samples.sites;
            topo.x.iter().enumerate().map(|(i, x)| x * sites.volume(i)).sum::<f64>()
        };
        let original = integral(&topo);
        let count = topo.fem.count();
        let original_mesh = topo.fem.clone();
        topo.fem = Arc::new(topo.fem.adapt(&system, &vec![1; count], 2).unwrap());
        let merges = (count - topo.fem.count()) / 7;
        assert_eq!(original_mesh.changes(&topo.fem, grid), (0, merges));
        assert_eq!(topo.fem.changes(&original_mesh, grid), (merges, 0));
        topo.transfer(&system, samples(&topo.fem));
        assert!(topo.fem.count() < count);
        assert!((integral(&topo) - original).abs() < original * 1.0e-12);
        let budget = Budget {
            level: 2,
            leaves: count as f64,
            sharp: true,
            even: true,
        };
        let idle = vec![0.0; topo.fem.count()];
        let (levels, _) = budget.levels(&topo.fem, grid, &topo.samples, &topo.x, &idle);
        for (i, &l) in levels.iter().enumerate() {
            if topo.fem.level(i) == 1 {
                assert_eq!(l, 2);
            }
        }
        topo.fem = Arc::new(topo.fem.adapt(&system, &levels, 2).unwrap());
        topo.transfer(&system, samples(&topo.fem));
        assert_eq!(topo.fem.count(), count);
        assert!((integral(&topo) - original).abs() < original * 1.0e-12);
    }
}
