//! Mass search under upper bounds on stress and displacement. The
//! continuation supplies a load path. Sharp trials first vary its volume,
//! then use local energy densities to look for further removals.

use super::{
    Accepted, Arc, Bounds, Candidate, Comparison, Design, EXCHANGE_FRACTION, Failure, Job, MEASURE_ACCURACY, Preview,
    Problem, Progress, Rules, TRIAL_LIMIT, compare_with_tolerance, larger_exact, smaller_exact,
};

/// The bracket is in discrete mass. Only verified solids compete on
/// measured mass. Once the bracket closes, local removal starts at the
/// incumbent and backtracks after rejection.
#[derive(Clone, Debug)]
pub(super) struct Sizing {
    initial: Arc<Design>,
    lower: f64,
    upper: f64,
    resolution: f64,
    candidate: Option<Arc<Candidate>>,
    removal: Option<f64>,
}

impl Sizing {
    pub(super) fn new(limits: Bounds, lower: f64, upper: f64, rules: &Rules, initial: &Design) -> Option<Self> {
        if limits.stress.is_none() && limits.displacement.is_none() {
            return None;
        }
        let resolution = rules
            .groups
            .iter()
            .filter(|g| g.free && initial.enabled(g))
            .map(|g| g.mass)
            .reduce(|a, b| smaller_exact(a, b, "smallest independent mass change"))?;
        Some(Self {
            initial: Arc::new(initial.clone()),
            lower,
            upper,
            resolution,
            candidate: None,
            removal: None,
        })
    }

    fn improves(progress: &Progress, best: Option<&Accepted>) -> bool {
        let Some(old) = best else {
            return true;
        };
        let tolerance = MEASURE_ACCURACY * old.progress.mass;
        match compare_with_tolerance(progress.mass, old.progress.mass, tolerance) {
            Comparison::Less => true,
            Comparison::Greater => false,
            Comparison::Within => matches!(
                compare_with_tolerance(
                    progress.compliance,
                    old.progress.compliance,
                    MEASURE_ACCURACY * old.progress.compliance
                ),
                Comparison::Less
            ),
        }
    }

    /// Probe a common ordered field. Reconstruction may change the volume
    /// and feasibility discontinuously. Only a distinct interior decision
    /// can narrow the bracket. Test the inclusive cap before reporting failure.
    fn bracket(&mut self, problem: &Problem, design: &Design, error: Option<Failure>) -> Option<Design> {
        let mass = design.mass;
        if error.is_none() || error == Some(Failure::Mass) {
            self.upper = smaller_exact(self.upper, mass, "feasible or overweight trial");
        } else {
            self.lower = larger_exact(self.lower, mass, "trial did not carry its loads");
        }
        let width = self.upper - self.lower;
        let tol = MEASURE_ACCURACY * self.upper;
        if matches!(compare_with_tolerance(width, self.resolution, tol), Comparison::Greater) {
            let next = problem.extract(&self.initial, design.field(), self.lower + 0.5 * width);
            if next.above(self.lower) && matches!(compare_with_tolerance(next.mass, self.upper, tol), Comparison::Less)
            {
                return Some(next);
            }
        }
        if self.candidate.is_none()
            && error != Some(Failure::Mass)
            && matches!(
                compare_with_tolerance(self.upper, problem.target, tol),
                Comparison::Within
            )
            && matches!(compare_with_tolerance(width, 0.0, tol), Comparison::Greater)
        {
            let endpoint = problem.extract(&self.initial, design.field(), self.upper);
            if endpoint.above(self.lower) {
                return Some(endpoint);
            }
        }
        None
    }

    /// A failed cut halves the requested decrement. An accepted one
    /// releases the next larger move, bounded by the initial exchange.
    fn reduce(&mut self, problem: &Problem, best: &Accepted, improved: bool) -> Option<Design> {
        let mass = best.design.mass;
        let maximum = larger_exact(
            mass * EXCHANGE_FRACTION,
            self.resolution,
            "at least one removable group",
        );
        let delta = match self.removal {
            None => maximum,
            Some(step) if improved => smaller_exact(maximum, 2.0 * step, "regrow the removal allowance"),
            Some(step) => {
                if !matches!(
                    compare_with_tolerance(step, self.resolution, MEASURE_ACCURACY * mass),
                    Comparison::Greater
                ) {
                    return None;
                }
                larger_exact(self.resolution, 0.5 * step, "last reduction tests the smallest group")
            }
        };
        self.removal = Some(delta);
        let rank = problem.ranking(&best.design, &best.response);
        problem
            .change(&best.design, &rank, 0, mass - delta)
            .filter(|next| best.design.above(next.mass))
    }
}

impl Job {
    /// Compare a sharp trial with every user limit on its actual CAD
    /// boundary. A failed trial never displaces a verified Body.
    pub(super) fn size(&mut self, mut sizing: Sizing) -> Result<Progress, Failure> {
        let problem = &self.problem;
        let design = &self.design;
        let measured = problem.reconstruct(design).and_then(|solid| {
            let candidate = problem.connect(design, solid)?;
            let (response, progress) = self.evaluate(&candidate)?;
            Ok((candidate, response, progress))
        });
        let (mut progress, error, improved) = match measured {
            Ok((candidate, response, progress)) => {
                let error = problem.limits.check(&progress).err();
                let descending = sizing.removal.is_some() && sizing.candidate.is_none();
                let admissible = error.is_none()
                    || (descending
                        && Bounds {
                            mass: None,
                            ..problem.limits
                        }
                        .check(&progress)
                        .is_ok());
                let improved = admissible && Sizing::improves(&progress, self.best.as_deref());
                if improved {
                    let response = if problem.verification.is_some() {
                        problem.system.solve(&design.material)?
                    } else {
                        response
                    };
                    self.best = Some(Arc::new(Accepted {
                        design: design.clone(),
                        response,
                        progress,
                    }));
                    if error.is_none() {
                        sizing.candidate = Some(Arc::new(candidate));
                    }
                }
                (progress, error, improved)
            }
            Err(error) => {
                // A failed boundary has no physical measurements. Display
                // the equilibrium of the discrete proposal for this step.
                let response = problem.system.solve(&design.material)?;
                (
                    self.progress(&response, design.mass, &design.material),
                    Some(error),
                    false,
                )
            }
        };
        let mut next = None;
        if sizing.removal.is_none() {
            next = sizing.bracket(problem, design, error);
        }
        if next.is_none()
            && let Some(best) = &self.best
        {
            next = sizing.reduce(problem, best, improved);
            while next.as_ref().is_some_and(|d| d.material == design.material) {
                next = sizing.reduce(problem, best, false);
            }
        }
        // The contour order can admit no design between the response
        // bound and the mass cap. A full, uniform field has no preferred
        // cut. Use strain energy to order its removals independently.
        if next.is_none() && self.best.is_none() && sizing.removal.is_none() && sizing.initial.above(problem.target) {
            let mut start = (*sizing.initial).clone();
            start
                .set_level(&problem.rules, |_| Some(1.0))
                .expect("unit density is a valid field");
            sizing.removal = Some(start.mass * EXCHANGE_FRACTION);
            next = Some(start);
        }
        self.latest = Some(Preview::Solid(design.clone()));
        if let Some(next) = next {
            if self.trials >= TRIAL_LIMIT {
                return Err(Failure::Convergence);
            }
            self.trials += 1;
            self.design = Arc::new(next);
            self.total = progress.iteration + 1;
            self.sizing = Some(sizing);
        } else if let Some(candidate) = sizing.candidate {
            self.pending = Some(candidate);
            self.latest = self.best.as_ref().map(|b| Preview::Solid(b.design.clone()));
            self.total = progress.iteration;
        } else if error == Some(Failure::Unsupported) {
            self.restart_support(progress.iteration)?;
        } else {
            return Err(if self.best.is_some() {
                Failure::Mass
            } else {
                error.expect("a feasible design installs a verified candidate")
            });
        }
        progress.total = self.total + 1;
        self.history.push(progress);
        Ok(progress)
    }
}
