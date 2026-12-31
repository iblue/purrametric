//! Adaptive density optimization followed by the fit of a smooth subdivision net and
//! structural checks on the measured CAD solid. Each request owns its iterate.

mod checkpoint;
mod shape;
mod sizing;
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

use crate::density::Topo;
use crate::design::{Design, Rules};
use crate::domain::Domain;
use crate::elements::{Elements, Section};
use crate::field::Fields;
use crate::structure::{Response, Structure};
use crate::{Failure, Limit, Study, positive};

/// The reference block spans 200 mm. Its 16 mm filter and its fitting bounds
/// scale with the largest extent of the selected design space.
const FILTER_RADIUS: f64 = 16.0;
/// The coarse reference block has eight layers of 32 × 32 bricks.
/// Its short run takes 15 seconds. At the fourth level the box has
/// 64 times as many sites and gets the two-minute budget.
const COARSE_SIDE: usize = 32;
const COARSE_CELLS: usize = COARSE_SIDE * COARSE_SIDE * 8;
/// The smallest feature spans 2.56 intervals on the reference block.
/// A profile or print with a prescribed thickness can have a much finer
/// pitch to resolve that thickness. Limit smoothing to that support.
const FILTER_INTERVALS: f64 = FILTER_RADIUS * COARSE_SIDE as f64 / crate::grid::Grid::REFERENCE_LENGTH;
const COARSE_SECONDS: f64 = 15.0;
/// Explicit budgets span the interactive presets from 15 seconds to 30 minutes.
const TIME_RANGE: std::ops::RangeInclusive<u32> = 15..=1800;
/// The fit admits at most ten percent additional compliance.
const MAX_LOSS_PERCENT: f64 = 10.0;
/// Layout takes three quarters of the time if a smooth net follows. The rest covers the
/// fit of the net, the stock trims and the final equilibrium.
const LAYOUT_SHARE: f64 = 0.75;
/// First preview, initial shape measurement and final check.
const FIXED_STEPS: usize = 3;
/// One fortieth of the remaining mass in the first exchange.
const EXCHANGE_DIVISOR: usize = 40;
const EXCHANGE_FRACTION: f64 = 1.0 / EXCHANGE_DIVISOR as f64;
/// Bound the discrete work at two full mass turnovers at the initial step size.
const TRIAL_LIMIT: usize = 2 * EXCHANGE_DIVISOR;
/// A one-cell member with less than a tenth of the mean strain energy per
/// unit mass can open during the initial cut. Its contribution per unit mass
/// is an order of magnitude below the mean. Higher-energy bars are trimmed last.
const LIGHT_MEMBER: f64 = 0.1;
/// A second weight for active constraints doubles the priority at the requested bound.
const LIMIT_WEIGHT: f64 = 1.0;
/// One halving per bit of precision in the bounded cell count covers
/// an entire design down to a single group at the finest sampling.
const MASS_CORRECTIONS: usize = crate::grid::MAX_CELLS.ilog2() as usize;

/// Operation scheduled by the current iterate. Cage previews can change
/// without adding a mechanical equilibrium to the study history.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum Stage {
    /// Redistribute initial densities.
    Layout,
    /// Increase projection slope and adapt the mesh.
    Sharpen,
    /// Fit a subdivision cage to the filtered layout.
    Fit,
    /// Cut the fitted solid against the stock and material regions.
    Trim,
    /// Search for a mass that satisfies the response limits.
    Size,
    /// Solve the retained material on the verification mesh.
    Verify,
    /// Build the accepted result in the document.
    Build,
}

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
    /// Number of finite elements holding material.
    pub cells: usize,
    /// Number of octree leaves split after measuring this equilibrium.
    pub splits: usize,
    /// Number of new leaves formed by coarsening after this equilibrium.
    pub merges: usize,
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
    /// Control points across the editable nets.
    pub control_points: usize,
    /// Measured volume in mm³.
    pub volume: f64,
    /// End of the density phase in the history, absent on a cage edit.
    pub density_iteration: Option<usize>,
    /// Volume-weighted 99.9th percentile of element stresses in MPa.
    pub stress_999: f64,
    /// Total clamped surface area in mm².
    pub fixture_area: f64,
    /// Area-weighted 98th percentile of positive normal traction in MPa.
    pub fixture_pull: f64,
    /// Maximum displacement at a load application node in mm.
    pub load_displacement: f64,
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
    /// The design is a free volume, and one closed, crease-free net is its only solid.
    contour: bool,
    /// The first choice for the solid is a smooth net of the layout. A print without one
    /// that supports itself takes the height field of its cell design.
    smooth: bool,
    initial: Arc<Design>,
    domain: Domain,
    verification: Option<Domain>,
    rules: Rules,
    system: Structure,
    seconds: f64,
    radius: f64,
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

/// A design and equilibrium retained for the response bracket. A sizing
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

/// The first step measures the available material. Only the time of the
/// subsequent optimization belongs to the layout and fitting budget.
#[derive(Clone, Debug)]
struct Search {
    target: f64,
    topo: Option<Topo>,
    started: f64,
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
    fitting: Option<Arc<shape::Fitting>>,
    sharpening: bool,
    density_iteration: Option<usize>,
    trials: usize,
    total: usize,
    sizing: Option<Sizing>,
    pending: Option<Arc<Candidate>>,
    solution: Option<Arc<Solution>>,
    failure: Option<Failure>,
}

impl crate::grid::Grid {
    /// Default smoothing radius for the geometry and sampling in mm.
    pub(crate) fn suggested_radius(&self) -> f64 {
        let radius = FILTER_RADIUS * self.reference_scale();
        if self.support.is_some() || self.polar() || self.extrude {
            smaller_exact(
                radius,
                FILTER_INTERVALS * self.pitch,
                "preserve resolution in thin sections",
            )
        } else {
            radius
        }
    }

    /// Smallest and largest smoothing radius of a free volume in mm. A density field
    /// below the lower bound follows single cells of the mesh instead of members, and no
    /// control net of its topology fits it. The suggested radius is always admissible.
    /// Above the upper bound members merge into the walls of the stock.
    pub(crate) fn feature_range(&self) -> [f64; 2] {
        /// The lower bound in leaves of the finest mesh.
        const LEAVES: f64 = 5.0;
        /// The upper bound relative to the longest side, five leaves of the initial mesh.
        const MOST: f64 = 0.15;
        let most = MOST * Self::REFERENCE_LENGTH * self.reference_scale();
        let usual = smaller_exact(self.suggested_radius(), most, "largest admissible size");
        let least = smaller_exact(LEAVES * self.pitch, usual, "the usual size on a coarse lattice");
        [least, most]
    }

    /// The address lattice for the computing time of a study, none if the grid itself is the
    /// finest one.
    pub(crate) fn finest(&self, study: &Study) -> Option<Self> {
        let seconds = study.time_seconds.map_or_else(|| self.runtime(), f64::from);
        self.addresses(study, Topo::capacity(LAYOUT_SHARE * seconds))
    }

    /// Time available for a run at this sampling. Below the base
    /// resolution all sites enter the first solve. Above it the adaptive
    /// hierarchy makes the work grow sublinearly with the number of sites.
    pub(crate) fn runtime(&self) -> f64 {
        let ratio = self.count() as f64 / COARSE_CELLS as f64;
        COARSE_SECONDS
            * if self.count() <= COARSE_CELLS {
                ratio
            } else {
                pm_numerics::sqrt(ratio)
            }
    }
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
        if self.time_seconds.is_some_and(|s| !TIME_RANGE.contains(&s))
            || !self.stiffness_loss.is_finite()
            || compare_exact(self.stiffness_loss, 0.0, "lower bound of the supplied loss budget") == Ordering::Less
            || compare_exact(
                self.stiffness_loss,
                MAX_LOSS_PERCENT,
                "upper bound of the supplied loss budget",
            ) == Ordering::Greater
        {
            return Err(Failure::Quantity);
        }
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
        let sizing = Sizing::new(limits, locked, target, &rules, &design);
        // A response-only study needs a nonuniform field to order the
        // bracketing trials. Start halfway between its two mass endpoints.
        let goal = if sizing.is_some() && !design.above(target) {
            (locked + target) * 0.5
        } else {
            target
        };
        let search = design.above(goal).then_some(Search {
            target: goal,
            topo: None,
            started: 0.0,
        });
        let total = if search.is_some() { FIXED_STEPS + 1 } else { 1 };
        let seconds = self.time_seconds.map_or_else(|| domain.grid.runtime(), f64::from);
        let mut radius = self.minimum_feature.unwrap_or_else(|| domain.grid.suggested_radius());
        if !positive(radius) {
            return Err(Failure::Quantity);
        }
        let masks = Masks::new(world, self, &domain.grid)?;
        let smooth = search.is_some() && domain.grid.smoothable();
        let contour = smooth && domain.grid.free_volume();
        if contour {
            let [least, most] = domain.grid.feature_range();
            radius = pm_numerics::clamp_exact(radius, least, most, "features that a control net can represent");
            domain.grid.resolve_features(radius);
        }
        let design = Arc::new(design);
        let problem = Arc::new(Problem {
            initial: design.clone(),
            contour,
            smooth,
            source: world.clone(),
            study: self.clone(),
            support,
            masks,
            seconds,
            radius,
            verification,
            domain,
            rules,
            system,
            limits,
            target,
        });
        Ok(Job {
            problem,
            design,
            latest: None,
            best: None,
            history: Vec::new(),
            search,
            fitting: None,
            sharpening: false,
            density_iteration: None,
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
    /// Advances one density update, constrained trial or final geometry and verification step.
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
    /// A density step costs one elastic equilibrium and three scalar solves on the
    /// adaptive hierarchy. The final fit can include several thinning and equilibrium
    /// trials plus the cost of the Boolean trims and the verification solve.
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

    /// The reference load case for the plots precedes the timed density steps.
    /// The projected material drives the preview and the final nodal filter
    /// provides the zero contour for the subdivision fit.
    fn relax(&mut self, mut search: Search) -> Result<Progress, Failure> {
        let p = &self.problem;
        let mut progress = if let Some(topo) = &mut search.topo {
            let layout = topo.step(&p.system, &p.domain, &p.rules, &self.design)?;
            let mut step = self.progress(&layout.response, layout.mass, &self.design.material);
            step.cells = layout.leaves;
            (step.splits, step.merges) = layout.adaptation;
            self.sharpening = layout.sharpening;
            self.total = step.iteration + layout.remaining + 1;
            if layout.remaining == 0 {
                self.density_iteration = Some(step.iteration);
                let target = if self.sizing.is_some() { search.target } else { p.target };
                let samples = layout.connected.as_deref().unwrap_or(&layout.samples);
                let design = if p.contour {
                    p.extract(&self.design, samples, target)
                } else {
                    p.sharp(samples, target)
                };
                if p.smooth {
                    self.fitting = Some(Arc::new(shape::Fitting::new(
                        p,
                        (&layout.nodal, layout.eta),
                        &design.material,
                        target,
                        search.started,
                        step.compliance,
                    )));
                }
                self.design = Arc::new(design);
                self.latest = Some(Preview::Solid(self.design.clone()));
            } else {
                self.latest = Some(Preview::Field(layout.samples.into(), layout.mass));
                self.search = Some(search);
            }
            step
        } else {
            // The profile builders have no timed surface search. Their
            // layout can use the whole budget.
            let fraction = if p.smooth { LAYOUT_SHARE } else { 1.0 };
            let topo = Topo::new(
                &p.system,
                &p.domain,
                &p.rules,
                &self.design,
                search.target,
                p.radius,
                fraction * p.seconds,
            )?;
            let (response, cells) = if p.contour {
                topo.reference(&p.system)?
            } else {
                (p.system.solve(&self.design.material)?, p.domain.grid.count())
            };
            search.started = crate::clock::seconds();
            search.topo = Some(topo);
            self.latest = Some(Preview::Solid(self.design.clone()));
            self.search = Some(search);
            let mut step = self.progress(&response, self.design.mass, &self.design.material);
            step.cells = step.cells.min(cells);
            step
        };
        progress.total = self.total + 1;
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
        let (response, progress) = self.evaluate(&candidate)?;
        let net = self.problem.contour;
        self.publish(candidate, response, progress, net)
    }

    /// Keep the exact equilibrium used to rank the trimmed candidate. `net` tells whether
    /// its cage alone describes the solid.
    fn publish(
        &mut self,
        candidate: Candidate,
        response: Response,
        mut progress: Progress,
        net: bool,
    ) -> Result<Progress, Failure> {
        let problem = &self.problem;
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
        solution.report.density_iteration = self.density_iteration;
        solution.report.checkpoint = self.save(&material, &response, net.then_some(&solution.report.cage));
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
        if let Some(search) = self.search.take() {
            return self.relax(search);
        }
        if let Some(sizing) = self.sizing.take() {
            return self.size(sizing);
        }
        // A smooth net of the continuous nodal contour comes first. Without one the result
        // is the solid that met the limits on the response or the one of a print's cells.
        if let Some(mut fitting) = self.fitting.take() {
            let last = *self.history.last().expect("a density field precedes the fit");
            let limit = self.pending.as_ref().map_or(self.problem.target, |c| c.solid.mass);
            if !self.fit(Arc::make_mut(&mut fitting), limit) {
                self.fitting = Some(fitting);
                return Ok(last);
            }
            if let Some(shape::Trial {
                candidate,
                response,
                mut progress,
            }) = self.fitted(&fitting)
            {
                self.total = self.history.len();
                progress.total = progress.iteration;
                self.pending = None;
                return self.publish(candidate, response, progress, true);
            }
            if self.pending.is_none() && self.problem.contour {
                return Err(Failure::Surface);
            }
        }
        if let Some(candidate) = self.pending.take() {
            return self.verify(Arc::unwrap_or_clone(candidate));
        }
        let problem = &self.problem;
        let response = problem.system.solve(&self.design.material)?;
        let mut progress = self.progress(&response, self.design.mass, &self.design.material);
        let iteration = progress.iteration;
        self.latest = Some(Preview::Solid(self.design.clone()));
        let mut next = None;
        if self.design.above(problem.target) {
            next = problem.change(&self.design, &problem.ranking(&self.design, &response), problem.target);
        }
        if let Some(design) = next {
            self.total = iteration + 1;
            self.design = Arc::new(design);
        } else {
            self.best = Some(Arc::new(Accepted {
                design: self.design.clone(),
                response,
                progress,
            }));
            let best = self.best.as_ref().expect("the sharp design has just been measured");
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
                            .change(&best.design, &problem.ranking(&best.design, &best.response), target)
                            .ok_or(Failure::Unsupported)?;
                        self.design = Arc::new(design);
                        self.corrections += 1;
                        self.total = iteration + 1;
                        self.best = None;
                    } else {
                        let candidate = candidate.expect("a fit below the limit was integrated");
                        self.pending = Some(Arc::new(candidate));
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

    /// The next operation and the live control net.
    /// Fitting requests repeat the last equilibrium until a new solve is available.
    ///
    /// # Preconditions
    /// None.
    ///
    /// # Errors
    /// None. A density field has no control net.
    ///
    /// # Cost
    /// Constant time and no allocation.
    pub fn preview_stage(&self) -> (Stage, Option<&Cage>) {
        if let Some(solution) = &self.solution {
            (Stage::Build, Some(solution.report.cage.as_ref()))
        } else if self.search.is_some() {
            (if self.sharpening { Stage::Sharpen } else { Stage::Layout }, None)
        } else if self.sizing.is_some() {
            (Stage::Size, None)
        } else if let Some(fitting) = &self.fitting {
            (fitting.stage(), fitting.preview())
        } else if let Some(candidate) = &self.pending {
            (Stage::Verify, Some(candidate.solid.cage.as_ref()))
        } else {
            (Stage::Trim, None)
        }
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
        if let (_, Some(cage)) = self.preview_stage() {
            return cage.preview_mesh();
        }
        let domain = &self.problem.domain;
        if !domain.grid.polar() {
            match self.latest.as_ref()? {
                Preview::Field(samples, _) => return domain.preview(samples, &self.design),
                Preview::Solid(design) if self.problem.contour || !design.field().is_empty() => {
                    return domain.preview(&[], design);
                }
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

    /// The finite elements of the search by size, for a display during the run. Those that
    /// the given section meets come as tiles, separated by the density of the last step.
    ///
    /// # Preconditions
    /// None.
    ///
    /// # Errors
    /// None before the first and after the last step of the density search, and on a polar grid.
    ///
    /// # Cost
    /// One pass over the elements and one over the lattice cells of those in the section.
    ///
    /// # Examples
    /// ```
    /// # use pm_optimization::{Job, Section, Side};
    /// fn finest(job: &Job) -> Option<f64> {
    ///     let section = Section::new(Side::Shortest, 0.5);
    ///     Some(job.elements(section)?.last()?.size)
    /// }
    /// ```
    pub fn elements(&self, section: Option<Section>) -> Option<Vec<Elements>> {
        let topo = self.search.as_ref()?.topo.as_ref()?;
        let material = &self.design.material;
        Elements::of(topo.mesh(), &self.problem.domain.grid, section, |i| {
            match &self.latest {
                Some(Preview::Field(samples, _)) => samples[i],
                _ => f64::from(material[i]),
            }
        })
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
    /// All remaining steps, including the timed fit and the final clipped equilibrium.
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
            splits: 0,
            merges: 0,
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
        let (stress_999, fixture_area, fixture_pull, load_displacement) = system.statistics(domain, material, response);
        let report = Report {
            volume: self.mass / domain.kg_per_volume,
            control_points: self.cage.vertex_count() + self.thickness.as_ref().map_or(0, |c| c.vertex_count()),
            density_iteration: None,
            stress_999,
            fixture_area,
            fixture_pull,
            load_displacement,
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
        } else if self.smooth {
            // The stepped surface of the cells is no solid for a print. Material over a gap
            // needs a more restrictive support relation.
            return Err(Failure::Unsupported);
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

    /// A profile, repeated sector or print has to satisfy exact group
    /// equalities at every threshold. Measure each distinct sharp candidate
    /// after restoring the mass. Protect thin braces by ranking the excess
    /// on the connected trial before cutting it.
    fn sharp(&self, samples: &[f64], target: f64) -> Design {
        let initial = &self.initial;
        let mut best = self.extract(initial, samples, target);

        let grid = &self.domain.grid;
        let order = self.order(initial, samples);
        let mut work = if best.above(target) {
            f64::INFINITY
        } else {
            self.system
                .solve(&best.material)
                .map_or(f64::INFINITY, |s| s.compliance)
        };
        let mut previous = None;
        // Include the lower tail of the sharp projection on a coarse
        // profile where a diagonal brace can be narrower than a cell.
        const TAIL: f64 = 0.15;
        for cut in crate::surface::distance::THRESHOLDS.into_iter().chain([TAIL]) {
            let Some(mut trial) = self.rules.threshold(grid, initial, &order, samples, cut, target) else {
                continue;
            };
            if trial.material == best.material || previous.as_ref() == Some(&trial.material) {
                continue;
            }
            previous = Some(trial.material.clone());
            if trial.above(target) {
                let Ok(state) = self.system.solve(&trial.material) else {
                    continue;
                };
                let Some(next) = self.change(&trial, &self.ranking(&trial, &state), target) else {
                    continue;
                };
                trial = next;
            } else {
                self.rules.grow(grid, &mut trial, &order, target);
            }
            if trial.above(target) || trial.material == best.material {
                continue;
            }
            let Ok(response) = self.system.solve(&trial.material) else {
                continue;
            };
            if !work.is_finite()
                || matches!(
                    compare_with_tolerance(response.compliance, work, MEASURE_ACCURACY * work),
                    Comparison::Less
                )
            {
                trial
                    .set_level(&self.rules, |g| Some(samples[g.cells[0]]))
                    .expect("unit material samples");
                best = trial;
                work = response.compliance;
            }
        }
        best
    }

    fn order(&self, initial: &Design, samples: &[f64]) -> Vec<usize> {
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
        order
    }

    /// Extract the requested volume in the order of the scalar field. A
    /// group is present or absent as a whole. The extracted material must be connected.
    fn extract(&self, initial: &Design, samples: &[f64], mass: f64) -> Design {
        let order = self.order(initial, samples);
        let design = self.rules.project(&self.domain.grid, initial, &order, samples, mass);
        let mut clean = self.rules.resolve(&self.domain.grid, &design, &order).unwrap_or(design);
        clean
            .set_level(&self.rules, |g| Some(samples[g.cells[0]]))
            .expect("densities lie in the unit interval");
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
                    .map(|&i| rated.sensitivity[i] * self.system.volume(i))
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

    /// Correct an excess measured mass or test the next sizing bracket.
    fn change(&self, design: &Design, rank: &Ranking, target: f64) -> Option<Design> {
        let grid = &self.domain.grid;
        let mut next = design.clone();
        self.rules.erode(grid, &mut next, &rank.remove, target, rank.open);
        self.rules.grow(grid, &mut next, &rank.restore, target);
        let next = self.rules.resolve(grid, &next, &rank.remove).unwrap_or(next);
        (next.material != design.material).then_some(next)
    }
}
