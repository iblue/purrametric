//! Compliance minimization on a nested spline space, followed by full-resolution
//! equilibrium tests of the sharp material boundary. A candidate is admitted
//! only after all void elements have been removed from the stiffness operator.

mod budget;
mod checkpoint;
mod sizing;
use budget::{Budget, Change};
use sizing::Sizing;

use std::cmp::Ordering;
use std::sync::Arc;

use crate::masks::Masks;
use crate::printing::Support;
use crate::surface::{ContactFit, Solid};
use pm_numerics::{
    Comparison, MEASURE_ACCURACY, compare_exact, compare_with_tolerance, larger_exact, smaller_exact, total_order_key,
};
use pm_subd::Cage;
use pm_topology::{BodyId, World};

use crate::design::{Design, Rules};
use crate::domain::Domain;
use crate::field::Fields;
use crate::level_set::{Layout, Phase};
use crate::structure::{Analysis, Response, Structure};
use crate::{Failure, Limit, Study, positive};

/// Four consecutive small changes certify the final field. Fixed-length
/// intermediate projection levels also use this interval.
const INTERVAL: usize = 4;
/// Four doublings give a final odds ratio exponent of sixteen.
const SHARPEN: usize = 4;
/// Forecast one interval per sharpening level and one for final convergence.
const RELAXATIONS: usize = INTERVAL * (SHARPEN + 1);
/// Reassess displacement residuals through the first half of sharpening,
/// while a single move can still span a substantial part of the transition.
const ADAPT_LEVELS: usize = SHARPEN / 2;
/// Additional work for moving boundaries. Two full coefficient traversals
/// at the final move limit bound work even under a persistent oscillation.
const POLISH: usize = 2 * (1 << SHARPEN) * crate::level_set::SWEEP;
/// The forecast includes an initial exchange and two backtracking trials.
const FORECAST: usize = 3;
/// One fortieth of the remaining mass in the first exchange.
const EXCHANGE_DIVISOR: usize = 40;
const EXCHANGE_FRACTION: f64 = 1.0 / EXCHANGE_DIVISOR as f64;
/// Bound the discrete work at two full mass turnovers at the initial step size.
const TRIAL_LIMIT: usize = 2 * EXCHANGE_DIVISOR;
/// A full search includes the uniform design and a separate binary solve.
const SEARCH_STEPS: usize = 1 + RELAXATIONS + 1 + FORECAST;
/// A one-cell member with less than a tenth of the mean strain energy per
/// unit mass can open during the initial cut. Its contribution per unit mass
/// is an order of magnitude below the mean. Higher-energy bars are trimmed last.
const LIGHT_MEMBER: f64 = 0.1;
/// A second weight for active constraints doubles the priority at the requested bound.
const LIMIT_WEIGHT: f64 = 1.0;
/// One halving per bit of precision in the bounded cell count covers
/// an entire design down to a single group at the finest sampling.
const MASS_CORRECTIONS: usize = crate::grid::MAX_CELLS.ilog2() as usize;

/// One solved iterate, with the work estimate for a complete run. The mass is the integrated
/// cell mass during search and the measured solid mass at verification.
/// Displacements are in mm and stresses in MPa.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Progress {
    /// Completed equilibrium solves, starting at one.
    pub iteration: usize,
    /// Planned total including the last verification.
    pub total: usize,
    /// Linear iterations in this step.
    pub rounds: usize,
    /// Number of occupied cells.
    pub cells: usize,
    /// Work fᵀu in N mm, twice the elastic energy.
    pub compliance: f64,
    /// Original mass in kg.
    pub original_mass: f64,
    /// Current mass in kg.
    pub mass: f64,
    /// Maximum equivalent stress over all Gauss points.
    pub stress: f64,
    /// Largest displacement in the occupied element domains.
    pub displacement: f64,
    /// No more design changes remain.
    pub done: bool,
}

/// A verified design and the surface and fields derived from it. Constructed only by [`Job::finish`].
#[derive(Clone, Debug)]
pub struct Solution {
    pub(crate) prepared: World,
    pub(crate) body: BodyId,
    /// Results independent of the working World. Retain them after publishing the solid.
    pub report: Report,
}

/// The accepted equilibrium, limit surface cage and structural results, in engineering units.
/// Established together for a single verified design.
#[derive(Clone, Debug)]
pub struct Report {
    /// Opaque, portable design decisions, equilibrium field and history for [`Study::solve`].
    pub checkpoint: Arc<[u8]>,
    /// Measured mass of the smoothed Body in kg.
    pub mass: f64,
    /// Control net for the additional solid.
    pub cage: Arc<Cage>,
    /// Second subdivision solid trimming the profile to its variable thickness.
    pub thickness: Option<Arc<Cage>>,
    /// Samples of the structural fields on the retained elements.
    pub fields: Fields,
    /// The verified equilibrium of the selected solid.
    pub best: Progress,
    /// All iterations in order.
    pub history: Vec<Progress>,
    /// Number of intervals along each grid coordinate.
    pub dimensions: [usize; 3],
    /// Maximum allowed mass, if specified, in kg.
    pub mass_limit: Option<f64>,
}

/// Simultaneous bounds on the solution. Only the tightest bound of each dimension can be active.
#[derive(Clone, Copy, Debug, Default)]
struct Bounds {
    mass: Option<f64>,
    stress: Option<f64>,
    displacement: Option<f64>,
}

impl Bounds {
    fn new(study: &Study, mass: f64) -> Result<Self, Failure> {
        let mut result = Self::default();
        for &limit in &study.limits {
            let (field, value) = match limit {
                Limit::Mass(x) => (&mut result.mass, x),
                Limit::MassFraction(x) => (&mut result.mass, x * mass),
                Limit::Stress(x) => (&mut result.stress, x),
                Limit::StrengthFraction(x) => (&mut result.stress, x * study.material.strength),
                Limit::Displacement(x) => (&mut result.displacement, x),
            };
            if !positive(value) {
                return Err(Failure::Quantity);
            }
            if let Limit::MassFraction(x) | Limit::StrengthFraction(x) = limit
                && compare_exact(x, 1.0, "specified fraction of the full quantity") == Ordering::Greater
            {
                return Err(Failure::Quantity);
            }
            *field = Some(smaller_exact(
                field.unwrap_or(value),
                value,
                "intersection of prescribed upper bounds",
            ));
        }
        Ok(result)
    }

    /// An extremum within one relative solver residual of its limit
    /// triggers a more accurate solve before comparing measured values.
    fn borderline(&self, response: &Response) -> bool {
        let near = |value: f64, bound: f64| {
            matches!(
                compare_with_tolerance(value, bound, pm_numerics::EQUILIBRIUM_RESIDUAL * bound),
                Comparison::Within
            )
        };
        self.stress.is_some_and(|s| near(response.peak_stress(), s))
            || self.displacement.is_some_and(|u| near(response.peak_displacement(), u))
    }

    fn check(&self, p: &Progress) -> Result<(), Failure> {
        for (limit, value, error) in [
            (self.mass, p.mass, Failure::Mass),
            (self.stress, p.stress, Failure::Stress),
            (self.displacement, p.displacement, Failure::Displacement),
        ] {
            if let Some(max) = limit {
                let tolerance = MEASURE_ACCURACY * max;
                match compare_with_tolerance(value, max, tolerance) {
                    Comparison::Greater => return Err(error),
                    Comparison::Within | Comparison::Less => {}
                }
            }
        }
        Ok(())
    }
}

/// The part of a run that does not change between steps. Shared across snapshots.
#[derive(Debug)]
struct Problem {
    source: World,
    study: Study,
    support: Support,
    masks: Masks,
    /// The search fits one closed, crease-free net to its three-dimensional field.
    contour: bool,
    domain: Domain,
    verification: Option<Domain>,
    rules: Rules,
    system: Structure,
    space: crate::level_set::Space,
    limits: Bounds,
    target: f64,
}

/// Free design groups in order of increasing marginal compliance per mass.
/// The first `open` active groups are allowed to open a closed loop.
struct Ranking {
    remove: Vec<usize>,
    restore: Vec<usize>,
    open: usize,
}

/// A design and equilibrium retained for ranking exchanges. A sizing
/// descent may start above the cap. Only a verified solid can be published.
#[derive(Debug)]
struct Accepted {
    design: Arc<Design>,
    response: Response,
    progress: Progress,
}

/// One measured solid and the integration of its trimmed material on
/// the verification mesh. Only a connected assembly can enter equilibrium.
#[derive(Clone, Debug)]
struct Candidate {
    solid: Solid,
    system: Structure,
    material: Vec<bool>,
}

/// A relaxed equilibrium uses a nested displacement space. The selected
/// planes and the coefficient lattice can change independently.
#[derive(Clone, Debug)]
struct Search {
    phase: Phase,
    analysis: Option<Arc<Analysis>>,
    motion: Arc<[f64]>,
    /// Moves at the final allowance and at the current projection, respectively.
    step: usize,
    level_steps: usize,
    /// Select the next projection by measured change after independent
    /// cuts or once a bridge has altered the print support constraints.
    adaptive: bool,
    budget: Budget,
    /// Densities used in the previous solve.
    prior: Arc<[f64]>,
    /// Consecutive changes below both the work and redistribution thresholds.
    settled: usize,
}

impl Search {
    /// Forecast the remaining plateaus independently. Delays on one
    /// level do not spend the forecast for any subsequent level.
    fn estimate(&self) -> usize {
        let levels = SHARPEN - self.phase.sharpness;
        let remaining = if levels == 0 {
            INTERVAL - self.settled
        } else {
            INTERVAL.saturating_sub(self.level_steps) + INTERVAL * levels
        };
        self.budget.estimate() + remaining
    }

    /// The first solve at each projection supplies a new reference.
    /// A growing displacement basis invalidates the work comparison.
    fn can_sharpen(&self, change: Option<Change>) -> bool {
        if self.phase.sharpness == SHARPEN {
            return false;
        }
        if !self.adaptive {
            return self.level_steps == INTERVAL;
        }
        self.level_steps >= 2 && change.is_some_and(|c| !c.refined && c.ready())
    }

    /// Advance the design from this equilibrium. Knot insertion preserves
    /// the material field. Residual adaptation restarts the displacement solve.
    fn update(
        &mut self,
        problem: &Problem,
        initial: &Design,
        layout: &mut Layout,
        change: Option<Change>,
        response_limited: bool,
    ) -> Result<(), Failure> {
        if self.step >= RELAXATIONS + POLISH {
            return Err(Failure::Convergence);
        }
        let reducing = self.budget.active();
        if reducing {
            if response_limited {
                self.budget.hold();
            } else {
                self.budget.advance(change)?;
            }
        } else {
            self.step += 1;
            self.level_steps += 1;
        }
        let final_drop = reducing && !self.budget.active();
        let refine = !self.phase.fine()
            && (final_drop || (layout.opened && problem.rules.separate_cuts && self.budget.within_sweep()));
        self.adaptive |= layout.bridged && problem.domain.grid.support.is_some();
        let sharpen = self.can_sharpen(change);
        let adapt = final_drop || refine || (sharpen && self.phase.sharpness < ADAPT_LEVELS);
        if adapt && let Some(coarse) = &self.analysis {
            self.analysis = coarse
                .refined(&problem.system, &initial.material, &layout.scale, &layout.response)
                .map(Arc::new);
        }
        problem.weigh(&mut layout.response);
        self.phase = self.phase.advance(
            &problem.space,
            &problem.system,
            &problem.rules,
            initial,
            layout,
            self.budget.mass,
        );
        if refine {
            self.phase.refine(&problem.space);
        }
        if sharpen {
            self.phase.sharpness += 1;
            self.level_steps = 0;
        }
        self.motion = if adapt {
            Arc::from([])
        } else {
            std::mem::take(&mut layout.motion).into()
        };
        Ok(())
    }

    /// Compare the latest two equilibria when a reference is available.
    fn change(
        &self,
        rules: &Rules,
        samples: &[f64],
        current: &Progress,
        last: Option<&Progress>,
        refined: bool,
    ) -> Option<Change> {
        if self.prior.is_empty() {
            return None;
        }
        let last = last?;
        Some(Change {
            refined,
            work: (current.compliance - last.compliance) / last.compliance,
            transfer: rules.transfer(&self.prior, samples, current.mass),
        })
    }
}

impl Rules {
    /// Half the integrated absolute difference counts a transfer once
    /// at constant mass. A net cut is included between different allowances.
    fn transfer(&self, prior: &[f64], samples: &[f64], mass: f64) -> f64 {
        let moved: f64 = self
            .groups
            .iter()
            .filter(|g| g.free)
            .map(|g| {
                let i = g.cells[0];
                g.mass * (samples[i] - prior[i]).abs()
            })
            .sum();
        moved / (2.0 * mass)
    }
}

/// A material distribution for the preview. Extraction of the contour is
/// deferred until a preview mesh is actually requested.
#[derive(Clone, Debug)]
enum Preview {
    Solid(Arc<Design>),
    Field(Arc<[f64]>, f64),
}

impl Preview {
    fn design(&self, problem: &Problem, initial: &Design) -> Arc<Design> {
        match self {
            Self::Solid(design) => design.clone(),
            Self::Field(samples, mass) => Arc::new(problem.extract(initial, samples, *mass)),
        }
    }
}

/// An incremental solve. Clones share the immutable problem and incumbent.
/// A cancelled request can discard the changed iterate without disturbing the committed one.
#[derive(Clone, Debug)]
pub struct Job {
    problem: Arc<Problem>,
    latest: Option<Preview>,
    search: Option<Search>,
    design: Arc<Design>,
    best: Option<Arc<Accepted>>,
    history: Vec<Progress>,
    corrections: usize,
    /// Last pair of discrete and manufactured masses for the secant.
    measured: Option<(f64, f64)>,
    /// Denominator of the discrete trust region, doubled on rejection.
    divisor: usize,
    trials: usize,
    total: usize,
    sizing: Option<Sizing>,
    pending: Option<Arc<Candidate>>,
    solution: Option<Arc<Solution>>,
    failure: Option<Failure>,
}

impl Study {
    /// Classifies the design space, transfers all loads and constructs the structural operator.
    ///
    /// # Parameters
    /// - `world` contains the Body and Face IDs of this study.
    ///
    /// # Returns
    /// A self-contained solve at the initial admissible design.
    ///
    /// # Preconditions
    /// IDs are live in `world`.
    ///
    /// # Errors
    /// [`Failure`] for a missing or invalid condition, incompatible constraints, an
    /// unresolved grid, a disconnected domain or required mass exceeding the bound.
    ///
    /// # Cost
    /// O(cells) storage plus one brick matrix per distinct transverse cell for a polar grid.
    /// Classification and the nearest-Face queries use one spatial index per solid.
    ///
    /// # Examples
    /// ```
    /// # use pm_optimization::{Study, Job, Failure};
    /// # use pm_topology::{World,BodyId};
    /// fn prepare(world: &World, study: &Study) -> Result<Job,Failure> {
    ///     study.start(world)
    /// }
    /// ```
    pub fn start(&self, world: &World) -> Result<Job, Failure> {
        self.begin(world, Support::Cone)
    }

    /// Rebuilds the edited subdivision solid and calculates its response from scratch.
    /// The mass, displacement and stress are measured values, even when the edited
    /// part exceeds a design target. No design optimization or checkpoint reuse occurs.
    ///
    /// # Preconditions
    /// The resolved references of this study belong to `world`. Both cages have been
    /// expanded and matched to their targets. The optional second cage cuts down
    /// the first to the intersection of the two solids.
    ///
    /// # Errors
    /// The input errors of [`Study::start`], [`Failure::Surface`] for an invalid
    /// subdivision, [`Failure::Region`] for a failed trim, [`Failure::Disconnected`]
    /// for a lost attachment or separated result, [`Failure::Unsupported`] for an
    /// overhang, or [`Failure::Equilibrium`] if the solid cannot carry the loads.
    ///
    /// # Cost
    /// One subdivision conversion per cage, the Boolean operations, and a single
    /// embedded finite element assembly and equilibrium solve.
    pub fn evaluate_cages(
        &self,
        world: &World,
        cage: Arc<Cage>,
        thickness: Option<Arc<Cage>>,
    ) -> Result<Solution, Failure> {
        let domain = Domain::new(world, self)?;
        let bounds = Bounds::new(self, domain.mass)?;
        let masks = Masks::new(world, self, &domain.grid)?;
        let mut prepared = masks.world.clone();
        let skin = domain.edited(&mut prepared, &cage, thickness.as_deref())?;
        // Edited control points can leave the design space. The profile of
        // a fitted box is contained when the entire control hull is inside.
        let clip = !domain.grid.block
            || cage.vertices().any(|(_, v)| {
                let p = v.position();
                !p.coincides(domain.grid.confine(p, true), pm_numerics::LINEAR_RESOLUTION)
            });
        let body = masks.finish(&mut prepared, skin, &domain, clip, Some(&cage))?;
        let solid = Solid::measure(&domain, prepared, body, cage, thickness)?;
        let (system, material) =
            Structure::new(&domain, self.material.law()?)?.clipped(&domain, solid.prepared.body(solid.body))?;
        let response = system.solve_checked(&material, |r| bounds.borderline(r))?;
        let progress = Progress::measured(&response, solid.mass, &material, domain.mass, 1, 1);
        let mut result = solid.solution(&domain, bounds.mass, &system, &material, &response, progress);
        result.report.history.push(progress);
        Ok(result)
    }

    fn begin(&self, world: &World, support: Support) -> Result<Job, Failure> {
        let law = self.material.law()?;
        let (full, search) = Domain::for_support(world, self, support)?;
        let (mut domain, verification) = if let Some(search) = search {
            (search, Some(full))
        } else {
            (full, None)
        };
        let system = Structure::new(&domain, law)?;
        let limits = Bounds::new(self, domain.mass)?;
        let (rules, design) = Rules::new(&mut domain, &system)?;
        let start = design.mass;
        let target = smaller_exact(
            start,
            limits.mass.unwrap_or(start),
            "restrict the requested mass to available mass",
        );
        let locked = rules.groups.iter().filter(|g| !g.free).map(|g| g.mass).sum();
        let tolerance = MEASURE_ACCURACY * target;
        match compare_with_tolerance(locked, target, tolerance) {
            Comparison::Greater => return Err(Failure::Mass),
            Comparison::Within | Comparison::Less => {}
        }
        let space = crate::level_set::Space::new(&domain.grid);
        let sizing = Sizing::new(limits, locked, target, &rules, &design);
        // With a binding mass cap, establish load paths at that volume
        // before sizing. Otherwise continue to a mechanical or geometric bound.
        let goal = if sizing.is_some() && !design.above(target) {
            locked
        } else {
            target
        };
        let search = design.above(goal).then(|| Search {
            phase: Phase::full(&space, start),
            analysis: Analysis::new(&system, &design.material, &domain.required).map(Arc::new),
            step: 0,
            level_steps: 0,
            adaptive: rules.separate_cuts,
            budget: Budget::new(start, goal),
            prior: Arc::from([]),
            settled: 0,
            motion: Arc::from([]),
        });
        let total = search.as_ref().map_or(1, |s| SEARCH_STEPS + s.budget.estimate());
        let masks = Masks::new(world, self, &domain.grid)?;
        let contour = search.is_some() && !domain.grid.polar() && !domain.grid.extrude && domain.grid.support.is_none();
        let problem = Arc::new(Problem {
            contour,
            source: world.clone(),
            study: self.clone(),
            support,
            masks,
            space,
            verification,
            domain,
            rules,
            system,
            limits,
            target,
        });
        Ok(Job {
            problem,
            design: Arc::new(design),
            latest: None,
            best: None,
            history: Vec::new(),
            search,
            divisor: 1,
            trials: 0,
            corrections: 0,
            measured: None,
            total,
            sizing,
            pending: None,
            solution: None,
            failure: None,
        })
    }
}

impl Job {
    /// Runs one equilibrium solve and chooses the next design if another step is needed.
    /// Repeating a finished step returns the same final sample.
    ///
    /// # Returns
    /// Actual measured work and extrema of this iterate.
    ///
    /// # Preconditions
    /// None.
    ///
    /// # Errors
    /// [`Failure::Equilibrium`] if the residual did not converge, and on the last step
    /// the constraint or reconstruction errors of [`Self::finish`].
    ///
    /// # Cost
    /// O(cells × linear iterations + groups log groups), plus connectivity checks on batches.
    /// The last iteration of a cycle also assembles and measures its best solid.
    ///
    /// # Examples
    /// ```
    /// # use pm_optimization::{Job, Failure};
    /// fn run(job: &mut Job) -> Result<(),Failure> {
    ///     while !job.advance()?.done {}
    ///     Ok(())
    /// }
    /// ```
    pub fn advance(&mut self) -> Result<Progress, Failure> {
        if let Some(error) = self.failure {
            return Err(error);
        }
        if let Some(&last) = self.history.last()
            && last.done
        {
            return Ok(last);
        }
        let result = self.step();
        self.failure = result.as_ref().err().copied();
        result
    }

    /// One solve of the graded material. These samples indicate search
    /// progress only. A graded equilibrium never enters the feasible set.
    fn relax(&mut self, mut search: Search) -> Result<Progress, Failure> {
        let problem = &self.problem;
        let mut layout = search.phase.solve(
            &problem.space,
            &problem.system,
            &problem.rules,
            &self.design,
            &mut search.analysis,
            (&search.motion, &search.prior),
        )?;
        let mut progress = self.progress(&layout.response, layout.mass, &self.design.material);
        let change = search.change(
            &problem.rules,
            &layout.samples,
            &progress,
            self.history.last(),
            layout.refined,
        );
        if search.phase.sharpness == SHARPEN && search.level_steps > 0 {
            search.settled = if change.is_some_and(Change::settled) {
                search.settled + 1
            } else {
                0
            };
        }
        let response_limited = self.sizing.is_some()
            && problem
                .limits
                .check(&progress)
                .is_err_and(|f| matches!(f, Failure::Stress | Failure::Displacement));
        let saturated = self.sizing.is_some()
            && matches!(
                compare_with_tolerance(progress.mass, search.budget.mass, MEASURE_ACCURACY * progress.mass),
                Comparison::Greater
            );
        // Once the projection is fully sharp, a violated response calls for
        // a different mass. Bracket on reconstructed Bodies before further
        // removal. The penalized equilibrium cannot certify a feasible mass.
        let bracket = response_limited && search.phase.sharpness == SHARPEN;
        if search.settled >= INTERVAL || saturated || bracket {
            self.total = progress.iteration + 1 + FORECAST;
            progress.total = self.total + 1;
            let mass = if self.sizing.is_some() {
                smaller_exact(
                    problem.target,
                    layout.mass,
                    "the requested cap bounds the first sharp trial",
                )
            } else {
                problem.target
            };
            self.design = Arc::new(problem.extract(&self.design, &layout.level, mass));
            self.latest = Some(Preview::Solid(self.design.clone()));
        } else {
            search.update(problem, &self.design, &mut layout, change, response_limited)?;
            self.total = progress.iteration + search.estimate() + 1 + FORECAST;
            progress.total = self.total + 1;
            let samples: Arc<[f64]> = layout.samples.into();
            search.prior = samples.clone();
            self.latest = Some(if self.history.is_empty() {
                Preview::Solid(self.design.clone())
            } else {
                Preview::Field(samples, layout.mass)
            });
            self.search = Some(search);
        }
        self.history.push(progress);
        Ok(progress)
    }

    fn progress(&self, response: &Response, mass: f64, material: &[bool]) -> Progress {
        Progress::measured(
            response,
            mass,
            material,
            self.problem.domain.mass,
            self.history.len() + 1,
            self.total + 1,
        )
    }

    /// Evaluate one manufactured body on the verification mesh.
    fn evaluate(&self, candidate: &Candidate) -> Result<(Response, Progress), Failure> {
        let Candidate {
            system,
            material,
            solid,
        } = candidate;
        let response = system.solve_checked(material, |r| self.problem.limits.borderline(r))?;
        let progress = self.progress(&response, solid.mass, material);
        Ok((response, progress))
    }

    /// The final equilibrium is solved on the material of the curved
    /// solid, including exact source Faces and the restored bores.
    fn verify(&mut self, candidate: Candidate) -> Result<Progress, Failure> {
        let problem = &self.problem;
        let (response, mut progress) = self.evaluate(&candidate)?;
        let Candidate {
            system,
            material,
            solid,
        } = candidate;
        progress.done = true;
        problem.limits.check(&progress)?;
        self.history.push(progress);
        let mut solution = solid.solution(
            problem.analysis_domain(),
            problem.limits.mass,
            &system,
            &material,
            &response,
            progress,
        );
        solution.report.checkpoint = self.save(&material, &response);
        self.solution = Some(Arc::new(solution));
        Ok(progress)
    }

    /// A more restrictive support relation must be applied to the
    /// complete history of design moves from a fresh initial field.
    fn restart_support(&mut self, iteration: usize) -> Result<(), Failure> {
        let problem = &self.problem;
        let support = problem
            .support
            .stronger(&problem.domain.grid)
            .ok_or(Failure::Unsupported)?;
        let mut restart = problem.study.begin(&problem.source, support)?;
        restart.history = std::mem::take(&mut self.history);
        restart.total += iteration;
        *self = restart;
        Ok(())
    }

    /// Measures one design. Mass corrections and stronger support relations are
    /// visible iterations too. A failed trial is never published as a result.
    fn step(&mut self) -> Result<Progress, Failure> {
        if let Some(candidate) = self.pending.take() {
            return self.verify(Arc::unwrap_or_clone(candidate));
        }
        if let Some(search) = self.search.take() {
            return self.relax(search);
        }
        if let Some(sizing) = self.sizing.take() {
            return self.size(sizing);
        }
        let problem = &self.problem;
        let response = problem.system.solve(&self.design.material)?;
        let mut progress = self.progress(&response, self.design.mass, &self.design.material);
        let iteration = progress.iteration;
        let improves = problem.limits.check(&progress).is_ok()
            && self.best.as_ref().is_none_or(|old| {
                let tolerance = MEASURE_ACCURACY * old.progress.compliance;
                match compare_with_tolerance(progress.compliance, old.progress.compliance, tolerance) {
                    Comparison::Less => true,
                    Comparison::Within | Comparison::Greater => false,
                }
            });
        // A sharp trial is valuable only if the change exceeds the
        // uncertainty of the two independently solved equilibrium states.
        let resolving = improves
            && self.best.as_ref().is_none_or(|old| {
                let tol = pm_numerics::sqrt(pm_numerics::EQUILIBRIUM_RESIDUAL) * old.progress.compliance;
                match compare_with_tolerance(progress.compliance, old.progress.compliance, tol) {
                    Comparison::Less => true,
                    Comparison::Within | Comparison::Greater => false,
                }
            });
        if improves {
            self.best = Some(Arc::new(Accepted {
                design: self.design.clone(),
                response: response.clone(),
                progress,
            }));
        }
        let next = if self.corrections > 0 || (iteration == self.total && self.trials == 0) {
            None
        } else {
            if !resolving {
                self.divisor *= 2;
            }
            let accuracy = pm_numerics::sqrt(pm_numerics::EQUILIBRIUM_RESIDUAL);
            match compare_with_tolerance(EXCHANGE_FRACTION / self.divisor as f64, 0.0, accuracy) {
                Comparison::Less | Comparison::Within => None,
                Comparison::Greater => {
                    if self.trials >= TRIAL_LIMIT {
                        return Err(Failure::Convergence);
                    }
                    self.trials += 1;
                    if let Some(best) = &self.best {
                        let rank = problem.ranking(&best.design, &best.response);
                        problem.change(&best.design, &rank, self.divisor, problem.target)
                    } else {
                        let rank = problem.ranking(&self.design, &response);
                        problem.change(&self.design, &rank, self.divisor, problem.target)
                    }
                }
            }
        };
        self.latest = Some(Preview::Solid(
            self.best
                .as_ref()
                .map_or_else(|| self.design.clone(), |b| b.design.clone()),
        ));
        if let Some(design) = next {
            self.total = self.total.max(iteration + 1);
            self.design = Arc::new(design);
        } else {
            let best = self.best.as_ref().ok_or_else(|| {
                problem
                    .limits
                    .check(&progress)
                    .expect_err("a feasible design becomes the first incumbent")
            })?;
            match problem.reconstruct(&best.design) {
                Ok(solid) => {
                    // A fit already above the cap needs a cut before integration.
                    // Restoring backing to a contact can itself add mass.
                    let mut actual = Progress {
                        mass: solid.mass,
                        ..best.progress
                    };
                    let candidate = if problem.limits.check(&actual).is_ok() {
                        let connected = problem.connect(&best.design, solid)?;
                        actual.mass = connected.solid.mass;
                        Some(connected)
                    } else {
                        None
                    };
                    if let Err(failure) = problem.limits.check(&actual) {
                        let discrete = best.progress.mass;
                        let mut slope = 1.0;
                        if let Some((before, solid)) = self.measured {
                            let delta = solid - actual.mass;
                            if positive(delta) {
                                // Never take a smaller step than the excess.
                                // Limit extrapolation to twice that step across a topology change.
                                slope = pm_numerics::clamp_exact(
                                    (before - discrete) / delta,
                                    1.0,
                                    2.0,
                                    "bounded inverse mass slope",
                                );
                            }
                        }
                        self.measured = Some((discrete, actual.mass));
                        let target = discrete - slope * (actual.mass - problem.target);
                        if self.corrections == MASS_CORRECTIONS || !positive(target) {
                            return Err(failure);
                        }
                        let design = problem
                            .change(&best.design, &problem.ranking(&best.design, &best.response), 0, target)
                            .ok_or(failure)?;
                        self.design = Arc::new(design);
                        self.corrections += 1;
                        self.total = iteration + 1;
                        self.best = None;
                    } else {
                        self.pending = Some(Arc::new(candidate.expect("a fit below the limit was integrated")));
                        self.latest = Some(Preview::Solid(best.design.clone()));
                        self.total = iteration;
                    }
                }
                Err(Failure::Unsupported) => self.restart_support(iteration)?,
                Err(other) => return Err(other),
            }
        }
        progress.total = self.total + 1;
        self.history.push(progress);
        Ok(progress)
    }

    /// The coarse mesh of the most recently solved iterate. A preview is never used to measure a result.
    ///
    /// # Preconditions
    /// None.
    ///
    /// # Errors
    /// Returns none before the first step, for an invalid intermediate cage or if it exceeds the preview budget.
    ///
    /// # Cost
    /// One scan over the grid. Polar sections and the initial cage require a sorted boundary edge map.
    ///
    /// # Examples
    /// ```
    /// # use pm_optimization::{Job, Failure};
    /// fn show(job:&Job) -> usize {
    ///     job.preview_mesh().map_or(0, |mesh|mesh.triangles.len())
    /// }
    /// ```
    pub fn preview_mesh(&self) -> Option<pm_subd::FaceMesh> {
        let domain = &self.problem.domain;
        if !domain.grid.polar() {
            match self.latest.as_ref()? {
                Preview::Field(samples, _) => return domain.preview(samples, &self.design),
                Preview::Solid(design) if !design.field().is_empty() => return domain.preview(&[], design),
                _ => {}
            }
        }
        domain
            .cage(
                &self
                    .latest
                    .as_ref()?
                    .design(&self.problem, &self.design)
                    .blank(&self.problem.domain.grid),
            )
            .ok()?
            .cage
            .preview_mesh()
    }

    /// Completes any outstanding steps and reconstructs the best feasible design.
    ///
    /// # Returns
    /// A single checked subdivision cage with its analysis and history.
    ///
    /// # Preconditions
    /// None.
    ///
    /// # Errors
    /// [`Job::advance`] errors, [`Failure::Mass`], [`Failure::Stress`] or [`Failure::Displacement`]
    /// if no candidate met all bounds, or [`Failure::Surface`] on reconstruction.
    ///
    /// # Cost
    /// The remaining steps plus O(boundary cells log boundary cells) to assemble the cage.
    ///
    /// # Examples
    /// ```
    /// # use pm_optimization::{Job, Failure, Solution};
    /// fn complete(job: Job) -> Result<Solution, Failure> { job.finish() }
    /// ```
    pub fn finish(mut self) -> Result<Solution, Failure> {
        while !self.advance()?.done {}
        let mut solution = Arc::unwrap_or_clone(self.solution.take().expect("a done iteration has a measured Body"));
        solution.report.history = self.history;
        Ok(solution)
    }
}

impl Progress {
    /// A snapshot of one equilibrium state, including the number of active elements.
    fn measured(
        response: &Response,
        mass: f64,
        material: &[bool],
        original_mass: f64,
        iteration: usize,
        total: usize,
    ) -> Self {
        Self {
            iteration,
            total,
            rounds: response.rounds,
            cells: material.iter().filter(|&&b| b).count(),
            compliance: response.compliance,
            original_mass,
            mass,
            stress: response.peak_stress(),
            displacement: response.peak_displacement(),
            done: iteration == total,
        }
    }
}

impl Solid {
    /// Build display fields from the same material and equilibrium that
    /// supplied the scalar limits. History and checkpoint are installed
    /// by the owner of the run.
    fn solution(
        self,
        domain: &Domain,
        mass_limit: Option<f64>,
        system: &Structure,
        material: &[bool],
        response: &Response,
        best: Progress,
    ) -> Solution {
        let report = Report {
            checkpoint: Arc::from([]),
            mass: self.mass,
            cage: self.cage,
            thickness: self.thickness,
            fields: Fields::new(domain, material, system, response),
            best,
            history: Vec::new(),
            dimensions: domain.grid.n,
            mass_limit,
        };
        Solution {
            prepared: self.prepared,
            body: self.body,
            report,
        }
    }
}

impl Problem {
    fn analysis_domain(&self) -> &Domain {
        self.verification.as_ref().unwrap_or(&self.domain)
    }

    fn integrate(&self, solid: &Solid) -> Result<(Structure, Vec<bool>), Failure> {
        let body = solid.prepared.body(solid.body);
        if let Some(full) = &self.verification {
            Structure::new(full, self.study.material.law()?)?.clipped(full, body)
        } else {
            self.system.clipped(&self.domain, body)
        }
    }

    /// Integrate the fitted shape. If a rounded web loses a fixture or a
    /// loaded basis function, repeat the fit with the contact cells backed.
    /// Use the same contact test on the verification mesh for both fits.
    fn connect(&self, design: &Design, solid: Solid) -> Result<Candidate, Failure> {
        let assemble = |solid: Solid| {
            let (system, material) = self.integrate(&solid)?;
            Ok(Candidate {
                solid,
                system,
                material,
            })
        };
        match assemble(solid) {
            Err(Failure::Disconnected) if self.contour && !design.field().is_empty() => {
                let backed =
                    self.domain
                        .contour(design, &self.rules, &self.masks, self.limits.mass, ContactFit::Backed)?;
                assemble(backed)
            }
            result => result,
        }
    }

    /// Rebuild, trim, check the print normals and measure the solid.
    fn reconstruct(&self, design: &Design) -> Result<Solid, Failure> {
        let domain = &self.domain;
        let grid = &domain.grid;
        if self.contour && !design.field().is_empty() {
            return domain.contour(design, &self.rules, &self.masks, self.limits.mass, ContactFit::Field);
        }
        let blank = design.blank(grid);
        let mut prepared = self.masks.world.clone();
        let (body, cage, thickness) = if let Some((id, cage, tool)) =
            domain.trimmed(&blank, &mut prepared, Some((&self.masks, self.limits.mass)))
        {
            (id, cage, Some(Arc::new(tool)))
        } else {
            prepared = self.masks.world.clone();
            let (boundary, complex) = domain.skin(&blank)?;
            let id = boundary.build(
                &mut prepared,
                domain.source,
                &complex,
                domain.grid.support.map(|s| s.bed),
            )?;
            let body = self
                .masks
                .finish(&mut prepared, id, domain, false, Some(&boundary.cage))?;
            (body, boundary.cage, None)
        };
        Solid::measure(domain, prepared, body, Arc::new(cage), thickness)
    }

    /// Extract the requested volume in the order of the scalar field. A
    /// group is present or absent as a whole. The extracted material must be connected.
    fn extract(&self, initial: &Design, samples: &[f64], mass: f64) -> Design {
        let mut order: Vec<_> = self
            .rules
            .groups
            .iter()
            .enumerate()
            .filter(|(_, g)| g.free && initial.enabled(g))
            .map(|(i, _)| i)
            .collect();
        order.sort_unstable_by_key(|&i| {
            (
                total_order_key(samples[self.rules.groups[i].cells[0]]),
                std::cmp::Reverse(i),
            )
        });
        let design = self.rules.project(&self.domain.grid, initial, &order, samples, mass);
        let mut clean = self.rules.resolve(&self.domain.grid, &design, &order).unwrap_or(design);
        clean
            .set_level(&self.rules, |g| Some(samples[g.cells[0]]))
            .expect("convex combinations of unit spline coefficients");
        clean
    }

    /// Bounded stress and displacement add penalties proportional to the
    /// squared local utilization to the energy density of the material.
    fn weigh(&self, response: &mut Response) {
        let grid = &self.domain.grid;
        let penalty = |x: f64| {
            let utilization = smaller_exact(x, 1.0, "saturation of the design weight at the requested limit");
            LIMIT_WEIGHT * utilization * utilization
        };
        for (i, s) in response.sensitivity.iter_mut().enumerate() {
            if let Some(limit) = self.limits.stress {
                *s *= 1.0 + penalty(response.stress[i] / limit);
            }
            if let Some(limit) = self.limits.displacement {
                let peak = grid.nodes(i).iter().fold(0.0, |p, &n| {
                    larger_exact(p, response.displacement[n].length(), "maximum at the nodes of a cell")
                });
                *s *= 1.0 + penalty(peak / limit);
            }
        }
    }

    /// Groups are ranked by energy per unit mass. A tie uses the grid address.
    fn ranking(&self, design: &Design, response: &Response) -> Ranking {
        let mut rated = response.clone();
        self.weigh(&mut rated);
        let filtered = self.space.driving(&self.system, &rated.sensitivity);
        let reference = LIGHT_MEMBER * response.compliance / design.mass;
        let tolerance = MEASURE_ACCURACY * reference;
        let mut order: Vec<_> = self
            .rules
            .groups
            .iter()
            .enumerate()
            .filter(|(_, g)| g.free)
            .map(|(index, g)| {
                let sum = g
                    .cells
                    .iter()
                    .map(|&i| {
                        // Only occupied sites have a physical energy. Nearby
                        // values predict growth in the stress-free void.
                        let energy = if design.material[i] {
                            rated.sensitivity[i]
                        } else {
                            filtered[i]
                        };
                        energy * self.system.volume(i)
                    })
                    .sum::<f64>();
                let score = sum / g.mass;
                let lightly_loaded = match compare_with_tolerance(score, reference, tolerance) {
                    Comparison::Less => true,
                    Comparison::Within | Comparison::Greater => false,
                };
                (total_order_key(score), index, lightly_loaded)
            })
            .collect();
        order.sort_unstable();
        let mut remove = Vec::new();
        let mut restore = Vec::new();
        let mut open = 0;
        for (_, index, lightly_loaded) in order {
            if design.enabled(&self.rules.groups[index]) {
                open += usize::from(lightly_loaded);
                remove.push(index);
            } else {
                restore.push(index);
            }
        }
        Ranking { remove, restore, open }
    }

    /// Add exposed groups at high elastic energy and remove the least
    /// loaded material to meet the bound. A mass correction has no growth
    /// allowance. The caller tests every exchange on the full analysis mesh.
    fn change(&self, design: &Design, rank: &Ranking, exchange: usize, target: f64) -> Option<Design> {
        let grid = &self.domain.grid;
        let mut next = design.clone();
        if exchange != 0 {
            let add = target * EXCHANGE_FRACTION / exchange as f64;
            self.rules.grow(grid, &mut next, &rank.restore, target + add);
        }
        self.rules.erode(grid, &mut next, &rank.remove, target, rank.open);
        self.rules.grow(grid, &mut next, &rank.restore, target);
        let next = self.rules.resolve(grid, &next, &rank.remove).unwrap_or(next);
        (next.material != design.material).then_some(next)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{Limit, design::solid};
    #[test]
    fn each_sharper_projection_needs_a_comparable_pair_of_equilibria() {
        let (world, mut study) = crate::tests::bar();
        study.limits = vec![Limit::MassFraction(0.6)];
        let job = study.start(&world).unwrap();
        let mut search = job.search.unwrap();
        let quiet = Change {
            transfer: 0.0,
            work: 0.0,
            refined: false,
        };
        search.level_steps = 1;
        assert!(!search.can_sharpen(Some(quiet)));
        search.level_steps = 2;
        assert!(search.can_sharpen(Some(quiet)));
        search.level_steps = INTERVAL + 1;
        for change in [
            Change { transfer: 0.1, ..quiet },
            Change { work: -0.1, ..quiet },
            Change { refined: true, ..quiet },
        ] {
            assert!(!search.can_sharpen(Some(change)));
        }
        search.phase.sharpness = SHARPEN;
        assert!(!search.can_sharpen(Some(quiet)));
    }

    #[test]
    fn prescribed_material_or_support_can_require_coupled_updates() {
        let (world, mut study) = crate::tests::bar();
        study.limits = vec![Limit::MassFraction(0.9)];
        let separate = |study: &Study| study.start(&world).unwrap().problem.rules.separate_cuts;
        assert!(separate(&study));
        study.retain = vec![crate::Region::Faces(study.fixed.clone(), 7.0)];
        assert!(!separate(&study));
        study.retain.clear();
        study.shapes = vec![crate::Shape::Print(pm_numerics::Vec3::Z, 0.0)];
        assert!(!separate(&study));
    }

    #[test]
    fn small_mass_steps_and_connected_material_throughout_the_beam_search() {
        let (world, mut study) = crate::tests::beam::beam(40.0, 30.0);
        study.limits = vec![Limit::MassFraction(0.20)];
        let mut job = study.start(&world).unwrap();
        let mut previous = job.design.mass;
        let mut held = true;
        let mut refined_before_target = false;
        let mut transfer = 0.0;
        while let Some(search) = &job.search {
            refined_before_target |= search.phase.fine() && search.budget.active();
            let at_target = search.step > 0;
            let prior = search.prior.clone();
            let progress = job.advance().unwrap();
            let tolerance = previous * MEASURE_ACCURACY * 2.0;
            if progress.mass < previous - tolerance {
                assert!(held && progress.mass >= 0.95 * previous - tolerance);
                held = false;
            } else {
                held = true;
            }
            previous = progress.mass;
            if let Some(Preview::Field(samples, _)) = job.latest.as_ref() {
                if at_target {
                    transfer += job.problem.rules.transfer(&prior, samples, progress.mass);
                }
                let mask = samples.iter().copied().map(solid).collect();
                assert!(
                    job.problem.rules.gap(mask).is_none(),
                    "iteration {}",
                    progress.iteration
                );
            }
        }
        assert!(refined_before_target);
        // Sharpening this web should move less than half the final mass
        // in total, including the transfers at changes of exponent.
        assert!(transfer < 0.5, "transferred {transfer} of the beam mass");
        let answer = job.finish().unwrap();
        assert!(answer.report.mass <= answer.report.best.original_mass * 0.20);
    }
}
