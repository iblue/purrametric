//! A smooth control net for the filtered density layout. The layout is rounded at a
//! fixed radius, a quad net of the same topology settles on it with even curvature
//! and the trimmed solid is measured. The smoothest net within the allowed loss of
//! stiffness wins.

mod coverage;

use super::{Candidate, Job, Problem, Progress, Response, Stage};
use crate::{
    domain::Domain,
    positive,
    surface::{
        Boundary,
        distance::{Sdf, Seeds},
        net_fit::Quadrature,
    },
};
use pm_numerics::{
    Comparison, LINEAR_RESOLUTION, MEASURE_ACCURACY, clamp_exact, classify, compare_with_tolerance, larger_exact,
    total_order_key,
};
use pm_subd::{Cage, CageBuilder};
use std::sync::Arc;

/// Rounding radii of the layout in mm at unit scale of the net, the smoothest first.
/// The largest is three quarters of the feature size and spans four cells of the finest
/// mesh, the last one a single cell.
const RADII: [f64; 3] = [6.0, 3.0, 1.5];
/// The first starting net has twenty intervals along the reference length whatever the size
/// of the features, and the fit halves them. A coarse start has few irregular controls and
/// gives a smooth net. A rejected net is followed by one with a fifth more, which also moves
/// every control relative to the stock. Small features raise the density only until a net
/// has the topology of the layout and its deviation.
const START: f64 = 20.0;
const DENSER: f64 = 1.2;
/// Largest deviation of a net from the rounded layout in mm at unit scale of the net.
/// It equals a fifth of the interval of the first fitted net and is little more than one
/// fold costs, so a net with two folds never passes.
const DEVIATION: f64 = 1.0;
/// Nets beyond this deviation that are measured if none is within it.
const SPARES: usize = 3;
/// A gap narrower than the largest rounding radius does not survive the rounding of its
/// walls and is filled, in mm at unit scale of the net.
const GAP: f64 = RADII[0];
/// Samples by which the members of a layout grow at most, if it is in pieces or no net of it
/// bounds a sound solid. Together they span the default feature size, and a wider gap is no
/// lost skin.
const THICKENING: usize = 3;
/// A target under a hard mass cap leaves headroom for the last secant
/// step on the measured CAD surface.
const MASS_MARGIN: f64 = 0.001;
const PERCENT: f64 = 100.0;
/// Reference seconds of the work budget for one net with its fit, trims and equilibrium.
const NET_COST: f64 = 5.0;

fn below(a: f64, b: f64) -> bool {
    matches!(
        compare_with_tolerance(a, b, MEASURE_ACCURACY * b.abs()),
        Comparison::Less
    )
}

/// A net that passed the stock trim, the contact checks and all limits.
#[derive(Clone, Debug)]
pub(super) struct Trial {
    pub(super) candidate: Candidate,
    pub(super) response: Response,
    pub(super) progress: Progress,
}

/// The search for the final net. One request builds a net, the next one measures it.
/// Trials are ordered from the largest to the smallest rounding radius.
/// The layout and the accepted trials are shared by all snapshots of a job.
#[derive(Clone, Debug)]
pub(super) struct Fitting {
    layout: Arc<Sdf>,
    /// Samples by which the members of the layout have grown for want of a sound solid.
    grown: usize,
    volume: f64,
    work: f64,
    /// What the layout leaves of the budget in reference seconds. Every measured net uses
    /// its share, and the search ends with the next accepted one once nothing is left.
    left: f64,
    /// Index of the radius and the rounded layout at this radius.
    rung: usize,
    target: Option<Arc<Sdf>>,
    intervals: usize,
    net: Option<Boundary>,
    /// Nets beyond the admissible deviation, the closest last.
    spare: Vec<(f64, Arc<Boundary>)>,
    trials: Vec<Arc<Trial>>,
}

impl Fitting {
    /// Convert the nodal densities at a threshold to distances. If the contour
    /// falls apart under the least rounding, the least thickening that joins it and the skins
    /// along the walls or the connected material
    /// of the design replaces it.
    /// `work` is the compliance of the layout and `elapsed` its share of the budget in
    /// reference seconds.
    pub(super) fn new(
        p: &Problem,
        density: (&[f64], f64),
        material: &[bool],
        mass: f64,
        elapsed: f64,
        work: f64,
    ) -> Self {
        let loss = p.study.stiffness_loss;
        let volume = mass / p.domain.kg_per_volume;
        let gap = GAP * p.domain.grid.net_scale();
        let sampled = |skins| Sdf::from_density(&p.domain, loss, density, volume, gap, skins);
        let mut layout = sampled(false);
        let radius = RADII[RADII.len() - 1] * p.domain.grid.net_scale();
        let whole = |field: &Sdf| Seeds::new(&p.domain, &field.smoothed(radius, gap, volume)).is_some();
        if !whole(&layout) {
            let skinned = sampled(true);
            let sharp = Sdf::from_material(&p.domain, loss, material);
            layout = (0..=THICKENING)
                .flat_map(|samples| [&skinned, &sharp].map(|field| field.thickened(samples, volume)))
                .find(whole)
                .unwrap_or(sharp);
        }
        Self {
            layout: Arc::new(layout),
            grown: 0,
            volume,
            work,
            left: p.seconds - elapsed,
            rung: 0,
            target: None,
            intervals: Self::first(&p.domain),
            net: None,
            spare: Vec::new(),
            trials: Vec::new(),
        }
    }

    pub(super) fn stage(&self) -> Stage {
        if self.net.is_some() { Stage::Trim } else { Stage::Fit }
    }

    /// The net under test or the one of the last accepted trial.
    pub(super) fn preview(&self) -> Option<&Cage> {
        self.net
            .as_ref()
            .map(|net| &net.cage)
            .or_else(|| self.trials.last().map(|t| t.candidate.solid.cage.as_ref()))
    }

    /// Intervals of the coarsest starting net along the reference length in the scale of the net.
    fn first(domain: &Domain) -> usize {
        let grid = &domain.grid;
        (START * grid.net_scale() / grid.reference_scale()).ceil() as usize
    }

    fn soften(&mut self, domain: &Domain) {
        self.rung += 1;
        self.target = None;
        self.intervals = Self::first(domain);
    }

    /// Fit the next net. A layout held together by films thinner than its features has no net
    /// within the admissible deviation. The closest ones follow then, and the measured solid
    /// decides on them. Without a sound solid both sides of a film may have met, so its members
    /// grow by another sample. Returns false once all of this is exhausted.
    ///
    /// # Cost
    /// One smoothed field per radius and one nonlinear fit per net that is not close enough.
    fn propose(&mut self, p: &Problem) -> bool {
        loop {
            if self.descend(p) {
                return true;
            }
            // A print has the height field left for its solid.
            let most = if p.contour { THICKENING } else { 0 };
            if !self.trials.is_empty() || self.grown == most {
                return false;
            }
            self.grown += 1;
            self.layout = Arc::new(self.layout.thickened(1, self.volume));
            self.rung = 0;
        }
    }

    /// The next net of the layout with its present thickness, false if none is left.
    fn descend(&mut self, p: &Problem) -> bool {
        let domain = &p.domain;
        let scale = domain.grid.net_scale();
        while let Some(&radius) = RADII.get(self.rung) {
            let target = self
                .target
                .get_or_insert_with(|| {
                    let round = self.layout.smoothed(radius * scale, GAP * scale, self.volume);
                    Arc::new(match domain.grid.support {
                        Some(print) => round.propped(print.drop(), self.volume),
                        None => round,
                    })
                })
                .clone();
            // No seeds if the radius breaks the part. The smoother field may close
            // holes below the radius. The measured stiffness judges the loss of a strut.
            let mut seeds = Seeds::new(domain, &target);
            while let Some((start, n)) = seeds.as_mut().and_then(|s| s.start(self.intervals)) {
                self.intervals = (n as f64 * DENSER).ceil() as usize;
                let Some((net, error)) = start.fit(domain, &target) else {
                    continue;
                };
                if matches!(
                    compare_with_tolerance(error, DEVIATION * scale, LINEAR_RESOLUTION),
                    Comparison::Less
                ) {
                    self.net = Some(net);
                    return true;
                }
                self.spare.push((error, Arc::new(net)));
            }
            self.soften(domain);
        }
        if !self.trials.is_empty() {
            return false;
        }
        self.spare
            .sort_by_key(|&(error, _)| std::cmp::Reverse(total_order_key(error)));
        self.spare.drain(..self.spare.len().saturating_sub(SPARES));
        self.net = self.spare.pop().map(|(_, net)| Arc::unwrap_or_clone(net));
        self.net.is_some()
    }

    /// The smoothest trial within the allowed loss relative to the stiffest one.
    fn choice(&self, loss: f64) -> Option<&Arc<Trial>> {
        let least = self
            .trials
            .iter()
            .map(|t| t.progress.compliance)
            .min_by_key(|&c| pm_numerics::total_order_key(c))?;
        self.trials
            .iter()
            .find(|t| !below(least * (1.0 + loss / PERCENT), t.progress.compliance))
    }
}

impl Boundary {
    /// The volume beyond a stock contact cannot carry load. Estimate it
    /// on the ray grid before computing a normal step on the closed net.
    /// The exact CAD trim supplies the last correction.
    fn match_stock(&mut self, p: &Problem, quadrature: &Quadrature, volume: f64) -> Option<()> {
        const RAYS: usize = 3;
        let grid = &p.domain.grid;
        let quads = self.quads(coverage::COVERAGE_LEVEL)?;
        let inside = grid
            .coverage(&quads, RAYS)
            .into_iter()
            .enumerate()
            .filter(|&(i, _)| p.domain.inside[i] && !p.domain.excluded[i])
            .map(|(i, f)| p.system.volume(i) * f)
            .sum::<f64>();
        let extra = larger_exact(
            quadrature.volume(&self.cage) - inside,
            0.0,
            "nonnegative material beyond the trim",
        );
        self.match_volume(&p.domain, quadrature, volume + extra)
    }

    /// Estimate area once per offset direction. Fit a normal probe and
    /// use a safeguarded secant in that direction to invert volume.
    fn match_volume(&mut self, domain: &Domain, quadrature: &Quadrature, volume: f64) -> Option<()> {
        const PROBES: usize = 6;
        const SECANTS: usize = 8;
        // Limit a probe to two reference millimetres. A twentieth of a
        // millimetre gives a usable derivative near the target.
        const PROBE_MAX: f64 = 2.0;
        const PROBE_MIN: f64 = 0.05;
        // Extrapolate by at most four times the probe or reverse it once.
        const EXTENT: f64 = 4.0;
        let scale = domain.grid.net_scale();
        let mut current = quadrature.volume(&self.cage);
        let tolerance = MEASURE_ACCURACY * volume;
        for _ in 0..PROBES {
            let direction = match compare_with_tolerance(volume, current, 100.0 * tolerance) {
                Comparison::Less => -1.0,
                Comparison::Greater => 1.0,
                Comparison::Within => break,
            };
            let samples = self.samples(domain, quadrature)?;
            let area = samples.iter().filter(|s| !s.rim).map(|s| s.area).sum::<f64>();
            if !positive(area) {
                break;
            }
            let probe = direction
                * clamp_exact(
                    (volume - current).abs() / area,
                    PROBE_MIN * scale,
                    PROBE_MAX * scale,
                    "lower and upper probe lengths",
                );
            let distances: Vec<_> = samples.iter().map(|s| if s.rim { 0.0 } else { probe }).collect();
            let shifted = self.displaced(domain, quadrature, &distances)?;
            let mix = |t: f64| {
                let mut builder = CageBuilder::new(&self.cage);
                for ((id, v), (_, w)) in self.cage.vertices().zip(shifted.cage.vertices()) {
                    let delta = w.position() - v.position();
                    let raw = v.position() + delta * t;
                    // Extended contact rows stay beyond the source. Bound the
                    // remaining controls by the original side of each mirror.
                    let local = domain.grid.frame.local(raw);
                    let old = domain.grid.frame.local(v.position());
                    let value = std::array::from_fn(|a| {
                        if matches!(classify(local[a] - old[a], LINEAR_RESOLUTION), Comparison::Within) {
                            return old[a];
                        }
                        let [mut lo, mut hi] = domain.grid.clear_span(a);
                        if domain.grid.mirror[a] {
                            match classify(old[a], LINEAR_RESOLUTION) {
                                Comparison::Less => hi = 0.0,
                                Comparison::Greater => lo = 0.0,
                                Comparison::Within => return 0.0,
                            }
                        }
                        clamp_exact(local[a], lo, hi, "free motion in the stock")
                    });
                    builder.set_position(id, domain.grid.frame.global(value.into()));
                }
                Boundary::edited(&builder.finish().cage)
            };
            let (mut a, mut b) = (0.0, 1.0);
            let (mut va, mut vb) = (current, quadrature.volume(&shifted.cage));
            for _ in 0..SECANTS {
                if matches!(classify(vb - volume, 10.0 * tolerance), Comparison::Within)
                    || matches!(classify(vb - va, tolerance), Comparison::Within)
                {
                    break;
                }
                let next = clamp_exact(
                    b + (volume - vb) * (b - a) / (vb - va),
                    -1.0,
                    EXTENT,
                    "safeguarded probe multiplier",
                );
                (a, va) = (b, vb);
                b = next;
                vb = quadrature.volume(&mix(b).cage);
            }
            if !matches!(
                compare_with_tolerance((vb - volume).abs(), (current - volume).abs(), tolerance),
                Comparison::Less
            ) {
                break;
            }
            *self = mix(b);
            current = vb;
        }
        Some(())
    }
}

impl Job {
    /// Build or measure one net. Returns whether the search has ended.
    ///
    /// # Cost
    /// A fit, or at most six stock trims and one equilibrium.
    pub(super) fn fit(&self, fitting: &mut Fitting, limit: f64) -> bool {
        let p = &self.problem;
        let Some(mut net) = fitting.net.take() else {
            return !fitting.propose(p);
        };
        // All steps below move the controls of the net and keep its structure.
        let trial = Quadrature::new(&net.cage)
            .and_then(|quadrature| {
                net.match_stock(p, &quadrature, fitting.volume)?;
                self.adjust(&mut net, &quadrature, limit)
            })
            .filter(|candidate| candidate.solid.separate())
            .and_then(|candidate| {
                let (response, progress) = self.evaluate(&candidate).ok()?;
                p.limits.check(&progress).ok()?;
                Some(Trial {
                    candidate,
                    response,
                    progress,
                })
            });
        fitting.left -= NET_COST;
        let late = !positive(fitting.left);
        if let Some(trial) = trial {
            let loss = 1.0 + p.study.stiffness_loss / PERCENT;
            let close = !below(fitting.work * loss, trial.progress.compliance);
            fitting.trials.push(Arc::new(trial));
            fitting.soften(&p.domain);
            return close || late;
        }
        late && !fitting.trials.is_empty()
    }

    /// The result of a finished search.
    pub(super) fn fitted(&self, fitting: &Fitting) -> Option<Trial> {
        fitting
            .choice(self.problem.study.stiffness_loss)
            .map(|t| Trial::clone(t))
    }

    /// Trim a net at the prescribed mass and integrate the solid. None if no
    /// correction gives a regular solid with all its contacts.
    fn adjust(&self, selected: &mut Boundary, quadrature: &Quadrature, limit: f64) -> Option<Candidate> {
        // Bound the number of costly Boolean intersections per trial.
        const CORRECTIONS: usize = 6;
        let p = &self.problem;
        let domain = &p.domain;
        let amount = limit * (1.0 - MASS_MARGIN);

        let mut best = None;
        for _ in 0..CORRECTIONS {
            if selected.mend(domain).is_none() {
                break;
            }
            let solid = match selected.trim_trial(domain, &p.masks) {
                Ok(solid) => solid,
                Err(_) => break,
            };
            let mass = solid.mass;
            if !matches!(
                compare_with_tolerance(mass, limit, MEASURE_ACCURACY * limit),
                Comparison::Greater
            ) {
                // An offset by the small mass error restores no lost contact.
                let Ok((system, material)) = p.integrate(&solid) else {
                    break;
                };
                let candidate = Candidate {
                    solid,
                    system,
                    material,
                };
                if best.as_ref().is_none_or(|old: &Candidate| below(old.solid.mass, mass)) {
                    best = Some(candidate);
                }
                if !below(mass, limit * (1.0 - 2.0 * MASS_MARGIN)) {
                    break;
                }
            }
            let nominal = quadrature.volume(&selected.cage) + (amount - mass) / domain.kg_per_volume;
            if !positive(nominal) || selected.match_volume(domain, quadrature, nominal).is_none() {
                break;
            }
        }
        best
    }
}

#[cfg(test)]
mod tests {
    use crate::{
        Action, Elasticity, Limit, Resolution, Shape,
        tests::{bar, block, planar},
    };
    use pm_geometry::Frame;
    use pm_numerics::Vec3;

    #[test]
    fn the_wall_bracket_has_a_fitted_mirror_cage_and_a_measured_mass() {
        let (mut world, mut study) = bar();
        let body = block(&mut world, -Vec3::Z * 25., Vec3::new(200., 200., 50.));
        study.source = body;
        study.material.elasticity = Elasticity::Isotropic {
            young: 70000.,
            poisson: 0.33,
        };
        study.material.density = 2700.;
        study.fixed = vec![planar(&world, body, -Vec3::X)];
        study.loads = vec![(vec![planar(&world, body, Vec3::Y)], Action::Force(-Vec3::Y * 10000.))];
        study.resolution = Resolution::Automatic(1);
        study.shapes = vec![Shape::Mirror(Frame::WORLD)];
        study.limits = vec![Limit::MassFraction(0.30)];
        let mut job = study.start(&world).unwrap();
        while job.search.is_some() {
            job.advance().unwrap();
        }
        assert_eq!(job.preview_stage().0, crate::Stage::Fit);
        let count = job.history.len();
        assert_eq!(job.advance().unwrap().iteration, count);
        let (stage, net) = job.preview_stage();
        assert_eq!(stage, crate::Stage::Trim);
        assert!(net.is_some() && job.preview_mesh().is_some());
        while !job.advance().unwrap().done {}
        let step = *job.history.last().unwrap();
        let cage = job.solution.as_ref().unwrap().report.cage.clone();
        let points = cage.positions();
        for p in &points {
            assert!(points.iter().any(|q| q.coincides(Vec3::new(p.x, p.y, -p.z), 1e-8)));
        }
        assert!(
            step.mass <= job.problem.target && step.mass >= job.problem.target * 0.99,
            "{step:?}"
        );
        assert!(step.compliance.is_finite() && step.compliance > job.history[0].compliance);
    }
}
