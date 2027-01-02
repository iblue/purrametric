//! Normal shooting, tangential fairing and a damped least-squares solve
//! on a fixed set of Catmull-Clark limit stencils.

use super::*;
use pm_numerics::{
    ANGULAR_RESOLUTION, Box3, BoxTree, ConjugateGradient, EQUILIBRIUM_RESIDUAL, exp, larger_exact, largest_exact, ln,
    smaller_exact, sqrt, total_order_key,
};
use pm_trace::{Counter, Member, Trace};

use crate::shared::Triples;

/// A whole-grid smoothing step starts at 55% and falls towards 10%
/// over the first twenty-five surface projections.
const WRAP_STEPS: usize = 25;
const SMOOTH_START: f64 = 0.45;
const SMOOTH_END: f64 = 0.1;
/// Move four fifths of the normal distance to the first zero crossing.
const WRAP_SHARE: f64 = 0.8;
/// Distances in mm at unit reference scale. A normal ray may reach
/// seven percent of the stock length during wrapping and less during fitting.
const WRAP_REACH: f64 = 14.0;
const WRAP_RAYS: usize = 10;
const FIT_RAYS: usize = 12;
/// The wrapping stop and final motion cutoff are 1/4000 of the stock length.
/// Normal fitting uses the finer 1/10000 sampling increment.
const MOVE_FLOOR: f64 = 0.05;
const RAY_FLOOR: f64 = 0.02;
/// Maximum movement of one coordinate per linearization, in reference mm.
const MAX_MOVE: f64 = 12.0;
/// Keep both sides of a mirrored web at least 0.4% of stock length off its plane.
const SEPARATION: f64 = 0.8;
/// Least cosine between the normals of the net and of the contour at the end of a ray.
const FACING: f64 = 0.4;
/// An area floor prevents vanishing weights on a shrinking quad.
const MIN_AREA: f64 = 0.001;
/// Limit the weight of samples on very thin members to four regular samples.
const GAIN_LIMIT: f64 = 4.0;
/// Remove 97% of the normal component in the fairing operator.
const TANGENTIAL: f64 = 0.97;
/// Every control gets at least two percent of the mean sample weight.
const REGULARIZATION: f64 = 0.02;
/// Stop after forty conjugate directions or five orders of reduction
/// in squared residual, whichever comes first.
const ROUNDS: usize = 40;
const RESIDUAL_SQUARED: f64 = 10.0 * EQUILIBRIUM_RESIDUAL;
/// Samples or controls that a thread takes at a time in a product. They take some microseconds.
const GRAIN: usize = 128;
/// Samples for each further thread of a solve: a product with them takes some fifty
/// microseconds, several times what the threads need to meet.
const SAMPLES_PER_THREAD: usize = 1024;
/// The most threads of a solve. Each one also repeats the work on the controls alone, which
/// more threads do not shorten.
const THREADS: usize = 4;
/// The normal at a sample must form a positive dot product with adjacent
/// quads. Below 0.4 the deviation score also penalizes a near-fold.
const SOFT_FOLD: f64 = 0.4;
/// One folded quad costs 0.8 reference mm. A near-fold adds a twentieth
/// of that cost to distinguish candidates with equal hard fold counts.
const FOLD_COST: f64 = 0.8;
const NEAR_COST: f64 = FOLD_COST / 20.0;
/// Measure two-sided deviation without the last two or three percent
/// of samples. Permit tails one and a half times the requested error.
const FORWARD: f64 = 0.98;
const REVERSE: f64 = 0.97;
const TAIL: f64 = 1.5;
/// A target farther than one twentieth of the stock from any sample
/// pays the entire distance instead of only its normal component.
const NEAR: f64 = 10.0;
/// Sample the backing at seven tenths of one protected cell's depth.
/// Only moving skin within one eighth of the stock length is relevant.
const BACKING_DEPTH: f64 = 0.7;
const BACKING_BAND: f64 = 25.0;
/// Allocate up to 30% of total fitting weight to uncovered backing.
const BACKING_WEIGHT: f64 = 0.3;
/// The mean loss of contact backing may use 0.45 reference mm.
const BACKING_ALLOWANCE: f64 = 0.45;

/// The weight of the squared fourth differences falls geometrically over these
/// steps. A stiff net first spreads evenly over the shape and then settles on it.
const FIT_STEPS: usize = 12;
const STIFF: f64 = 3.0;
const FAIR: f64 = 0.02;
/// Steps at the final weight, among which the closest iterate wins.
const SETTLE_STEPS: usize = 4;
/// Each round halves the offset of a folded quad from its neighbours.
const UNFOLD_ROUNDS: usize = 8;
/// Rings of quads around a persistent fold that relax with it at most, less than the width
/// of a member at the final density of a net.
const UNFOLD_RINGS: usize = 4;
/// Distance in mm at unit scale at which a normal ray may still find the contour.
const FIT_REACH: f64 = 6.0;

/// Fractions of the mean support area for smoothing, isotropic damping,
/// suppression of tangential drift and an even spacing, respectively.
#[derive(Clone, Copy)]
struct Penalty {
    fair: f64,
    damp: f64,
    tangent: f64,
    bend: f64,
    /// Fairness of the shape itself, which evens out waves of a few quads.
    ripple: f64,
    rounds: usize,
    /// Smooth the updated coordinates instead of the update.
    positions: bool,
    /// Pull the skin over uncovered backing.
    guard: bool,
}

impl Penalty {
    /// Parts of the mean sample weight in a surface fit: a slight evening of the spacing, a
    /// quarter of it to damp all motion, and the full weight against sliding.
    const EVENING: f64 = 0.06;
    const DAMPING: f64 = Self::EVENING / 4.0;
    const NO_SLIDING: f64 = 1.0;
    /// Half the ripple of a fit without it, for a hundredth of a feature size of deviation.
    /// Five times as much presses the connectivity of the net, a staircase along inclined
    /// members, into the shape.
    const RIPPLE: f64 = 0.1;
    /// Surface fitting at a given weight on an even spacing. The full damping of the
    /// tangential update keeps controls from sliding along the shape. The fourth-order
    /// operator needs five times the directions of the plain fit.
    fn surface(bend: f64) -> Self {
        Self {
            fair: Self::EVENING,
            damp: Self::DAMPING,
            tangent: Self::NO_SLIDING,
            bend,
            ripple: Self::RIPPLE,
            rounds: 5 * ROUNDS,
            positions: true,
            guard: true,
        }
    }
    /// A volume probe permits nearly uniform normal motion.
    const OFFSET: Self = Self {
        fair: 0.004,
        damp: 0.003,
        tangent: 0.3,
        bend: 0.0,
        ripple: 0.0,
        rounds: ROUNDS,
        positions: false,
        guard: false,
    };
}

/// The limit samples are independent of positions. Their fixed supports
/// and incident face loops survive all movements of the same cage.
pub(super) struct Fitter {
    rows: Arc<Rows>,
    /// The threads of a linear solve. The result does not depend on their number.
    pub(super) threads: usize,
    /// Consecutive facets of one quad.
    facets: usize,
    fixed: Vec<[bool; 3]>,
    rim: Vec<bool>,
    crease: Vec<bool>,
    backing: Vec<Vec3>,
    band: f64,
}

impl Model {
    pub(super) fn normals(&self) -> Vec<Vec3> {
        let mut normals = vec![Vec3::ZERO; self.points.len()];
        for q in &self.faces {
            let area = Vec3::area_vector(q.ids.map(|v| self.points[v]));
            for v in q.ids {
                normals[v] = normals[v] + area;
            }
        }
        normals
            .into_iter()
            .map(|n| n.normalized().unwrap_or(Vec3::ZERO))
            .collect()
    }

    /// The ring of a crease control contains just its two sharp neighbours.
    fn laplace(&self, x: &[Vec3], i: usize) -> Vec3 {
        let ring = &self.rings[i];
        if ring.is_empty() {
            return Vec3::ZERO;
        }
        x[i] - Vec3::centroid(ring.iter().map(|&j| x[j]))
    }

    pub(super) fn wrap(&mut self, grid: &Grid, sdf: &Sdf) {
        let scale = sdf.scale();
        for step in 0..WRAP_STEPS {
            let w = SMOOTH_END + SMOOTH_START * (1.0 - step as f64 / WRAP_STEPS as f64);
            let normals = self.normals();
            let delta = self
                .points
                .iter()
                .enumerate()
                .map(|(i, &p)| {
                    let free =
                        |v: Vec3| Vec3::from(array::from_fn(|a| if self.vertices[i].fixed[a] { 0.0 } else { v[a] }));
                    let shift = free(self.laplace(&self.points, i)) * (-w);
                    let Some(normal) = free(normals[i]).normalized() else {
                        return shift;
                    };
                    let distance = Sample {
                        point: p + shift,
                        normal,
                        area: 0.0,
                        rim: false,
                    }
                    .trace(grid, sdf, WRAP_REACH, true);
                    shift + normal * (WRAP_SHARE * distance)
                })
                .collect();
            self.apply(grid, delta, SEPARATION * scale);
        }
    }
}

impl Model {
    /// Move the free corners of the given quads halfway towards the mean
    /// of their neighbours. Returns the largest travel of any coordinate.
    pub(super) fn relax(&mut self, grid: &Grid, quads: impl IntoIterator<Item = usize>) -> f64 {
        const SHARE: f64 = 0.5;
        let mut motion = vec![Vec3::ZERO; self.points.len()];
        for q in quads {
            for i in self.faces[q].ids {
                motion[i] = self.laplace(&self.points, i) * -SHARE;
            }
        }
        self.apply(grid, motion, SEPARATION * grid.net_scale())
    }
}

impl Sample {
    /// Signed length of the normal ray ending on the free Surface. Zero if the ray
    /// misses it or meets a wall across the net, so that a net bridging a gap stays in place.
    fn trace(&self, grid: &Grid, sdf: &Sdf, reach: f64, wrap: bool) -> f64 {
        let p = grid.frame.global(self.point);
        let n = grid.frame.global_vector(self.normal);
        let max = reach * sdf.scale();
        let cutoff = if wrap { MOVE_FLOOR } else { RAY_FLOOR } * sdf.scale();
        let steps = if wrap { WRAP_RAYS } else { FIT_RAYS };
        let initial = sdf.at(p);
        let sign = match classify(initial, cutoff) {
            Comparison::Within => return 0.0,
            Comparison::Less => -1.0,
            Comparison::Greater => 1.0,
        };
        let mut t = 0.0;
        let mut d = initial;
        for _ in 0..steps {
            if matches!(classify(d, cutoff), Comparison::Within) {
                break;
            }
            t += sign * d.abs();
            if matches!(
                compare_with_tolerance(t.abs(), max, LINEAR_RESOLUTION),
                Comparison::Greater
            ) {
                return 0.0;
            }
            d = sdf.at(p + n * t);
            if matches!(classify(d * sign, LINEAR_RESOLUTION), Comparison::Less) {
                if !wrap {
                    t -= sign * d.abs();
                }
                break;
            }
        }
        // A wall across the net belongs to a gap that the net spans.
        let facing = sdf.inward(p + n * t).is_some_and(|inward| {
            matches!(
                compare_with_tolerance(-inward.dot(n), FACING, ANGULAR_RESOLUTION),
                Comparison::Greater
            )
        });
        if wrap || facing { t } else { 0.0 }
    }
}

impl Fitter {
    /// # Preconditions
    /// `rows` belongs to a cage of the structure of the model.
    pub(super) fn new(model: &Model, domain: &Domain, rows: Arc<Rows>) -> Self {
        let limit = &rows.limit;
        let mut fixed = Vec::with_capacity(limit.points.len());
        let mut rim = Vec::with_capacity(limit.points.len());
        let mut crease = Vec::with_capacity(limit.points.len());
        for row in &limit.points {
            let mut sharp = true;
            let mut hold = [true; 3];
            let mut edge = false;
            for &(v, _) in row.terms() {
                let i = v as usize;
                let flags = model.vertices[i].fixed;
                for a in 0..3 {
                    hold[a] &= flags[a];
                }
                sharp &= model.sharp[i] > 0;
                edge |= model.sharp[i] > 0 || flags == [true; 3];
            }
            // The distance field continues through attachments. Points of
            // the extended net beyond the trim have no target crossing.
            let p = row.apply(&model.points);
            if (0..3).any(|a| Model::beyond(&domain.grid, p, a)) {
                hold = [true; 3];
                edge = true;
            }
            fixed.push(hold);
            rim.push(edge);
            crease.push(sharp);
        }
        let backing = domain
            .contacts
            .iter()
            .filter(|contact| contact.guard)
            .map(|contact| {
                let inward = domain.centers[contact.cell] - contact.point;
                domain.grid.frame.local(contact.point + inward * (2.0 * BACKING_DEPTH))
            })
            .collect();
        let band = domain.grid.net_scale() * BACKING_BAND;
        Self {
            facets: limit.faces.len() / model.faces.len(),
            threads: (1 + limit.points.len() / SAMPLES_PER_THREAD).min(THREADS),
            rows,
            fixed,
            rim,
            crease,
            backing,
            band,
        }
    }

    /// A quad shares its area equally between its four corners. At a
    /// constraint the free normal is tangent to every fixed coordinate plane.
    pub(super) fn geometry(&self, model: &Model) -> Vec<Sample> {
        let mut samples: Vec<_> = self
            .rows
            .limit
            .points
            .iter()
            .zip(&self.rim)
            .map(|(row, &rim)| Sample {
                point: row.apply(&model.points),
                normal: Vec3::ZERO,
                area: 0.0,
                rim,
            })
            .collect();
        for q in &self.rows.limit.faces {
            let area = Vec3::area_vector(q.map(|i| samples[i].point));
            let share = area.length() / SIDES as f64;
            for &i in q {
                samples[i].normal = samples[i].normal + area;
                samples[i].area += share;
            }
        }
        for (s, fixed) in samples.iter_mut().zip(&self.fixed) {
            let n = Vec3::from(array::from_fn(|a| if fixed[a] { 0.0 } else { s.normal[a] }));
            s.normal = n.normalized().unwrap_or(Vec3::ZERO);
        }
        samples
    }

    /// The least cosine between a facet and the normals at its free corners. A facet
    /// without area counts as folded.
    fn opening(&self, samples: &[Sample], q: &[usize; SIDES]) -> f64 {
        let Some(normal) = Vec3::area_vector(q.map(|i| samples[i].point)).normalized() else {
            return -1.0;
        };
        q.iter()
            .filter(|&&v| !self.crease[v] && self.fixed[v] != [true; 3])
            .map(|&v| normal.dot(samples[v].normal))
            .min_by_key(|&dot| total_order_key(dot))
            .unwrap_or(1.0)
    }

    /// The numbers of folded and of nearly folded facets.
    pub(super) fn folds(&self, samples: &[Sample]) -> (usize, usize) {
        let mut hard = 0;
        let mut soft = 0;
        for q in &self.rows.limit.faces {
            let opening = self.opening(samples, q);
            if !crate::positive(opening) {
                hard += 1;
            } else if matches!(
                compare_with_tolerance(opening, SOFT_FOLD, ANGULAR_RESOLUTION),
                Comparison::Less
            ) {
                soft += 1;
            }
        }
        (hard, soft)
    }

    /// Relax the quads with folded facets until all open. In a sharp notch the two
    /// walls pull the net across itself, so there evenness replaces the distance.
    /// Around a fold that persists, the relaxed patch grows by a ring of quads.
    fn unfold(&self, model: &mut Model, grid: &Grid) {
        let mut around = vec![Vec::new(); model.points.len()];
        for (f, q) in model.faces.iter().enumerate() {
            for v in q.ids {
                around[v].push(f);
            }
        }
        for rings in 0..UNFOLD_RINGS {
            for _ in 0..UNFOLD_ROUNDS {
                let samples = self.geometry(model);
                // Every refinement replaces a quad by four in place.
                let mut quads: BTreeSet<_> = (self.rows.limit.faces.iter().enumerate())
                    .filter(|(_, q)| !crate::positive(self.opening(&samples, q)))
                    .map(|(f, _)| f / self.facets)
                    .collect();
                if quads.is_empty() {
                    return;
                }
                for _ in 0..rings {
                    quads = quads
                        .iter()
                        .flat_map(|&f| model.faces[f].ids)
                        .flat_map(|v| around[v].iter().copied())
                        .collect();
                }
                model.relax(grid, quads);
            }
        }
    }

    /// Find a nearest sample using only candidates closer than the best
    /// distance seen so far. Restrict contact probes to moving skin.
    fn nearest(&self, index: &BoxTree, samples: &[Sample], point: Vec3, contact: bool) -> Option<(usize, f64)> {
        let mut best = None;
        let mut d = if contact { self.band } else { f64::INFINITY };
        index.visit_near(point, d, |i| {
            if self.fixed[i] == [true; 3] || (contact && self.crease[i]) {
                return d;
            }
            let distance = samples[i].point.dist(point);
            if distance.is_finite()
                && (!d.is_finite()
                    || matches!(compare_with_tolerance(distance, d, LINEAR_RESOLUTION), Comparison::Less))
            {
                best = Some(i);
                d = distance;
            }
            d
        });
        best.map(|i| (i, d))
    }

    /// Positive normal gaps put protected backing outside the cage.
    /// Their mean contributes to the fit score and the gaps themselves
    /// supply lower bounds on individual outward displacement requests.
    fn guard(&self, samples: &[Sample], index: &BoxTree, mut correct: impl FnMut(usize, f64)) -> f64 {
        let mut sum = 0.0;
        for &p in &self.backing {
            let Some((i, _)) = self.nearest(index, samples, p, true) else {
                continue;
            };
            let gap = (p - samples[i].point).dot(samples[i].normal);
            if matches!(classify(gap, LINEAR_RESOLUTION), Comparison::Greater) {
                sum += gap;
                correct(i, gap);
            }
        }
        sum / self.backing.len().max(1) as f64
    }

    /// Samples to target and target to samples. The latter pass detects
    /// unsupported spans even if every remaining sample has a small residual.
    fn error(&self, grid: &Grid, sdf: &Sdf, samples: &[Sample]) -> f64 {
        let percentile = |values: &mut [f64], fraction: f64| {
            if values.is_empty() {
                return 0.0;
            }
            let i = (fraction * (values.len() - 1) as f64) as usize;
            *values.select_nth_unstable_by_key(i, |&v| total_order_key(v)).1
        };
        let mut errors: Vec<_> = samples
            .iter()
            .enumerate()
            .filter(|(i, _)| self.fixed[*i] != [true; 3])
            .map(|(_, s)| sdf.at(grid.frame.global(s.point)).abs())
            .collect();
        let rms = sqrt(errors.iter().map(|d| d * d).sum::<f64>() / errors.len().max(1) as f64);
        let forward = percentile(&mut errors, FORWARD);
        let index = BoxTree::new(samples.iter().map(|s| Box3::from_point(s.point)).collect());
        let lost = self.guard(samples, &index, |_, _| {});
        let guard = sdf.tolerance() * lost / (BACKING_ALLOWANCE * sdf.scale());
        let reverse = if !sdf.points().is_empty() {
            errors.clear();
            let band = NEAR * sdf.scale();
            for &world in sdf.points() {
                let point = grid.frame.local(world);
                let Some((closest, d)) = self.nearest(&index, samples, point, false) else {
                    return f64::INFINITY;
                };
                let sample = samples[closest];
                let dev = match compare_with_tolerance(d, band, LINEAR_RESOLUTION) {
                    Comparison::Greater => d,
                    Comparison::Within | Comparison::Less => (sample.point - point).dot(sample.normal).abs(),
                };
                errors.push(dev);
            }
            percentile(&mut errors, REVERSE)
        } else {
            0.0
        };
        let (hard, soft) = self.folds(samples);
        largest_exact(
            [2.0 * rms, forward / TAIL, reverse / TAIL, guard],
            0.0,
            "largest two-sided fit error",
        ) + sdf.scale() * (FOLD_COST * hard as f64 + NEAR_COST * soft as f64)
    }

    /// Follow the contour with falling stiffness. A `settled` net starts with the final
    /// weight. Returns the deviation of the closest iterate among those with the final weight.
    pub(super) fn fit(&self, model: &mut Model, grid: &Grid, sdf: &Sdf, settled: bool) -> Option<f64> {
        let ratio = ln(FAIR / STIFF) / (FIT_STEPS - 1) as f64;
        let mut best = f64::INFINITY;
        let mut points = Vec::new();
        let first = if settled { FIT_STEPS - 1 } else { 0 };
        for step in first..FIT_STEPS + SETTLE_STEPS {
            let settled = step + 1 >= FIT_STEPS;
            let bend = if settled {
                FAIR
            } else {
                STIFF * exp(ratio * step as f64)
            };
            let samples = self.geometry(model);
            let gain: Vec<_> = samples.iter().map(|s| sdf.gain(grid.frame.global(s.point))).collect();
            let mut distance: Vec<_> = samples.iter().map(|s| s.trace(grid, sdf, FIT_REACH, false)).collect();
            let penalty = Penalty::surface(bend);
            let travel = self.step(model, grid, &samples, &mut distance, Some(&gain), penalty)?;
            if !settled {
                continue;
            }
            let error = self.error(grid, sdf, &self.geometry(model));
            if matches!(compare_with_tolerance(error, best, LINEAR_RESOLUTION), Comparison::Less) {
                best = error;
                points.clone_from(&model.points);
            }
            if matches!(classify(travel, MOVE_FLOOR * sdf.scale()), Comparison::Within) {
                break;
            }
        }
        if !best.is_finite() {
            return None;
        }
        model.points = points;
        self.unfold(model, grid);
        Some(self.error(grid, sdf, &self.geometry(model)))
    }

    /// Move the net along its normals by the prescribed vector.
    pub(super) fn displace(&self, model: &mut Model, grid: &Grid, distances: &[f64]) -> Option<()> {
        if distances.len() != self.rows.limit.points.len() || distances.iter().any(|d| !d.is_finite()) {
            return None;
        }
        let samples = self.geometry(model);
        self.step(model, grid, &samples, &mut distances.to_vec(), None, Penalty::OFFSET)?;
        Some(())
    }

    /// Solve the projected normal equations without forming the Gram
    /// matrix. The Laplacian and its transpose use the same directed ring.
    fn step(
        &self,
        model: &mut Model,
        grid: &Grid,
        samples: &[Sample],
        distance: &mut [f64],
        gain: Option<&[f64]>,
        mode: Penalty,
    ) -> Option<f64> {
        let n = model.points.len();
        let scale = grid.net_scale();
        let mut weights: Vec<_> = samples
            .iter()
            .enumerate()
            .map(|(i, s)| {
                if self.fixed[i] == [true; 3] {
                    return 0.0;
                }
                let crease = if self.crease[i] { 2.0 } else { 1.0 };
                let multiplier = gain.map_or(1.0, |g| smaller_exact(GAIN_LIMIT, g[i], "bounded thin-web weight"));
                (s.area + MIN_AREA * scale * scale) * crease * multiplier
            })
            .collect();
        let total = weights.iter().sum::<f64>();
        if mode.guard && !self.backing.is_empty() {
            let index = BoxTree::new(samples.iter().map(|s| Box3::from_point(s.point)).collect());
            let minimum = BACKING_WEIGHT * total / self.backing.len() as f64;
            self.guard(samples, &index, |i, gap| {
                weights[i] = larger_exact(weights[i], minimum, "minimum backing support");
                distance[i] = larger_exact(distance[i], gap, "requested outward backing displacement");
            });
        }
        let mean = total / n as f64;
        if !crate::positive(mean) {
            return Some(0.0);
        }
        let mut fair = vec![REGULARIZATION * mean; n];
        let mut rhs = vec![Vec3::ZERO; n];
        for (s, row) in self.rows.limit.points.iter().enumerate() {
            let g = samples[s].normal * (weights[s] * distance[s]);
            for &(i, w) in row.terms() {
                fair[i as usize] += weights[s] * w;
                rhs[i as usize] = rhs[i as usize] + g * w;
            }
        }
        let normals = model.normals();
        let tangent = |i: usize, v: Vec3| v - normals[i] * (TANGENTIAL * normals[i].dot(v));
        let smooth = |x: &[Vec3], out: &mut [Vec3], sign: f64| {
            for (i, ring) in model.rings.iter().enumerate() {
                if ring.is_empty() {
                    continue;
                }
                let value = tangent(i, tangent(i, model.laplace(x, i))) * (sign * mode.fair * fair[i]);
                out[i] = out[i] + value;
                let other = value * (1.0 / ring.len() as f64);
                for &j in ring {
                    out[j] = out[j] - other;
                }
            }
        };
        // Second differences of the net and the transpose of the same operator.
        let differences = |x: &[Vec3]| (0..n).map(|i| model.laplace(x, i)).collect::<Vec<_>>();
        let transposed = |x: &[Vec3]| {
            let mut out = vec![Vec3::ZERO; n];
            for (i, ring) in model.rings.iter().enumerate().filter(|(_, ring)| !ring.is_empty()) {
                out[i] = out[i] + x[i];
                let share = x[i] * (1.0 / ring.len() as f64);
                for &j in ring {
                    out[j] = out[j] - share;
                }
            }
            out
        };
        // Even spacing along the surface and, with its own small weight, even curvature.
        let bend = |x: &[Vec3], out: &mut [Vec3], sign: f64| {
            if !crate::positive(mode.bend) {
                return;
            }
            let mut value = differences(&differences(x));
            for (i, v) in value.iter_mut().enumerate() {
                let across = normals[i] * (mode.ripple * normals[i].dot(*v));
                *v = (tangent(i, tangent(i, *v)) * mode.bend + across) * (sign * fair[i]);
            }
            for (o, v) in out.iter_mut().zip(transposed(&transposed(&value))) {
                *o = *o + v;
            }
        };
        if mode.positions {
            smooth(&model.points, &mut rhs, -1.0);
            bend(&model.points, &mut rhs, -1.0);
        }
        // Freeze coordinates at the box if the projected descent points outwards.
        model.project(&mut rhs);
        let mut fixed = Vec::with_capacity(n);
        for (&p, &g) in model.points.iter().zip(&rhs) {
            fixed.push(array::from_fn::<_, 3, _>(|a| {
                let [lo, hi] = grid.clear_span(a);
                let sense = classify(g[a], LINEAR_RESOLUTION * mean);
                match sense {
                    Comparison::Within => false,
                    Comparison::Greater => matches!(
                        classify(p[a] - hi, LINEAR_RESOLUTION),
                        Comparison::Within | Comparison::Greater
                    ),
                    Comparison::Less => matches!(
                        classify(p[a] - lo, LINEAR_RESOLUTION),
                        Comparison::Within | Comparison::Less
                    ),
                }
            }));
        }
        let project = |v: &mut [Vec3]| {
            for (p, fix) in v.iter_mut().zip(&fixed) {
                *p = Vec3::from(array::from_fn(|a| if fix[a] { 0.0 } else { p[a] }));
            }
            model.project(v);
        };
        project(&mut rhs);
        let rhs = Vec3::flatten(rhs);
        // Every thread takes the same rounds on vectors of its own. They share the products with
        // the samples, which are most of the work.
        let pulls = Triples::new(samples.len());
        let forces = Triples::new(n);
        let solve = |member: &Member<'_>| {
            let mut x = vec![Vec3::ZERO; n];
            let normal = |input: &[f64], out: &mut [f64]| {
                for (v, &a) in x.iter_mut().zip(input.as_chunks::<3>().0) {
                    *v = Vec3::from(a);
                }
                member.each(samples.len(), GRAIN, |range| {
                    for s in range {
                        let normal = samples[s].normal;
                        let pull = normal * (weights[s] * normal.dot(self.rows.limit.points[s].apply(&x)));
                        pulls.set(s, pull.into());
                    }
                });
                member.each(n, GRAIN, |range| {
                    for v in range {
                        let sum = self
                            .rows
                            .of(v)
                            .iter()
                            .fold(Vec3::ZERO, |sum, &(s, w)| sum + Vec3::from(pulls.get(s as usize)) * w);
                        forces.set(v, sum.into());
                    }
                });
                let mut y: Vec<_> = (0..n).map(|v| Vec3::from(forces.get(v))).collect();
                smooth(&x, &mut y, 1.0);
                bend(&x, &mut y, 1.0);
                for i in 0..n {
                    let tangent = x[i] - normals[i] * x[i].dot(normals[i]);
                    y[i] = y[i] + x[i] * (mode.damp * mean) + tangent * (mode.tangent * mean);
                }
                project(&mut y);
                for (v, &a) in out.as_chunks_mut::<3>().0.iter_mut().zip(&y) {
                    *v = a.into();
                }
            };
            ConjugateGradient::solve_with(
                normal,
                &rhs,
                &vec![0.0; rhs.len()],
                sqrt(RESIDUAL_SQUARED),
                |r, z| z.copy_from_slice(r),
                mode.rounds,
            )
        };
        let answer = pm_trace::team(self.threads, solve).ok()?;
        // The members of a team work unrecorded.
        Trace::count(Counter::ConjugateGradientRounds, answer.rounds as u64);
        let travel = MAX_MOVE * scale;
        if answer.x.iter().any(|v| !v.is_finite()) {
            return None;
        }
        let motion = answer
            .x
            .as_chunks::<3>()
            .0
            .iter()
            .map(|p| Vec3::from(p.map(|x| clamp_exact(x, -travel, travel, "limit one coordinate step"))))
            .collect();
        Some(model.apply(grid, motion, SEPARATION * scale))
    }
}
