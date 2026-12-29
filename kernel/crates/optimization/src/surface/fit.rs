//! A regular cubic crease is a uniform spline. Fit its actual limit points
//! to subcell observations, with a penalty on squared second differences.
//! Fixed endpoints use the linear continuation of the crease past a corner.

use pm_geometry::KnotVector;
use pm_numerics::{SymmetricEnvelope, Vec2};
use std::f64::consts::FRAC_PI_3;

use crate::positive;

/// A uniform cubic has at most four active functions, giving three
/// subdiagonals and three wrap-around rows on a periodic run.
const DEGREE: usize = 3;
/// In a straight part one span covers four analysis intervals. Turns
/// receive an extra span per sixty degrees of direction change.
const STRAIGHT: f64 = 4.0;
/// A second difference equal to the positional error of four sample
/// spacings contributes the same cost as the observations of one span.
const BENDING: f64 = 1.0 / 16.0;
/// Two convolutions with the quadratic averaging mask give a unit
/// standard deviation in sample units for the parameter estimate.
const PASSES: usize = 2;

/// A sequence of crossings. For an open run the first and last points
/// are the exact ends of an adjoining interface.
pub(super) struct Run {
    pub(super) points: Vec<Vec2>,
    pub(super) cyclic: bool,
}

impl Run {
    /// Accumulate arc length and turning on a low-pass estimate. The
    /// observations themselves enter the fit at their original positions.
    fn metric(&self, pitch: f64) -> (Vec<f64>, f64) {
        let n = self.points.len();
        let mut points = self.points.clone();
        let mut next = points.clone();
        let count = if self.cyclic { n } else { n - 1 };
        let start = usize::from(!self.cyclic);
        for _ in 0..PASSES {
            for i in start..count {
                next[i] = points[i] * 0.5 + (points[(i + n - 1) % n] + points[(i + 1) % n]) * 0.25;
            }
            std::mem::swap(&mut points, &mut next);
        }
        let mut angles = vec![0.0; n];
        for i in start..count {
            let a = points[i] - points[(i + n - 1) % n];
            let b = points[(i + 1) % n] - points[i];
            angles[i] = a.angle(b).abs();
        }
        let mut arc = vec![0.0; n];
        let mut total = 0.0;
        for i in 0..count {
            let j = (i + 1) % n;
            let length = (points[j] - points[i]).length();
            let turn = (angles[i] + angles[j]) / (2.0 * FRAC_PI_3);
            total += length / (STRAIGHT * pitch)
                + pm_numerics::smaller_exact(turn, 0.4, "resolve at most two fifths of a turn per observation");
            if j != 0 {
                arc[j] = total;
            }
        }
        (arc, total)
    }

    /// Least squares smoothing on a prescribed set of parameters, one
    /// control per sample. Endpoints of an open run are fixed exactly.
    pub(super) fn smooth(&self, weight: f64) -> Option<Vec<Vec2>> {
        let n = self.points.len();
        let ends = (!self.cyclic).then_some([self.points[0], self.points[n - 1]]);
        let mut fit = Equations::new(n, ends);
        for (i, &p) in self.points.iter().enumerate() {
            fit.add([(i, 1.0)], p, 1.0);
        }
        fit.bend(weight);
        fit.solve()
    }

    /// O(n) work and storage for a run of n crossings. The last three
    /// unknowns of a cycle are the border of an otherwise banded system.
    pub(super) fn fit(self, pitch: f64, refinement: usize) -> Option<Vec<Vec2>> {
        let (arc, total) = self.metric(pitch);
        if !positive(total) {
            return None;
        }
        let cyclic = self.cyclic;
        let samples = self.points.len();
        let spans = ((total * refinement as f64).ceil() as usize)
            .max(if cyclic { DEGREE + 1 } else { 1 })
            .min(samples - usize::from(!cyclic));
        let n = spans + usize::from(!cyclic);
        let ends = (!cyclic).then_some([self.points[0], self.points[samples - 1]]);
        let mut fit = Equations::new(n, ends);
        // Keep a full knot on either side. The first active control at
        // parameter u is floor(u) - 1, including the two ghost controls.
        let knots = KnotVector::new(DEGREE, (0..=spans + 2 + DEGREE).map(|i| i as f64).collect(), true).ok()?;
        for (i, p) in self.points.into_iter().enumerate() {
            if !cyclic && (i == 0 || i + 1 == samples) {
                continue;
            }
            let at = 1.0 + spans as f64 * (arc[i] / total);
            let basis = knots.basis(at, 0);
            let mut row = [(0, 0.0); DEGREE + 1];
            let mut rhs = p;
            for (j, pair) in row.iter_mut().enumerate() {
                let k = basis.first() + j as isize + 1;
                let w = basis.at(0, j);
                *pair = if let Some([a, b]) = ends {
                    if k < 0 {
                        rhs = rhs - a * (2.0 * w);
                        (1, -w)
                    } else if k >= n as isize {
                        rhs = rhs - b * (2.0 * w);
                        (n - 2, -w)
                    } else {
                        (k as usize, w)
                    }
                } else {
                    (k.rem_euclid(n as isize) as usize, w)
                };
            }
            fit.add(row, rhs, 1.0);
        }
        let weight = BENDING * (samples as f64 / spans as f64);
        fit.bend(weight);
        fit.solve()
    }
}

/// Normal equations for the two coordinates. One factorization suffices.
/// The two prescribed controls are eliminated before the rank-one update.
struct Equations {
    matrix: SymmetricEnvelope,
    ends: Option<[Vec2; 2]>,
    x: Vec<f64>,
    y: Vec<f64>,
}

impl Equations {
    fn new(n: usize, ends: Option<[Vec2; 2]>) -> Self {
        let first = (0..n)
            .map(|i| {
                if ends.is_none() && i + DEGREE >= n {
                    0
                } else {
                    i.saturating_sub(DEGREE)
                }
            })
            .collect();
        let mut result = Self {
            matrix: SymmetricEnvelope::zeros(first),
            ends,
            x: vec![0.0; n],
            y: vec![0.0; n],
        };
        if let Some([a, b]) = ends {
            for (i, p) in [(0, a), (n - 1, b)] {
                result.matrix.add(i, i, 1.0);
                result.x[i] = p.x;
                result.y[i] = p.y;
            }
        }
        result
    }

    fn add<const N: usize>(&mut self, mut row: [(usize, f64); N], mut observation: Vec2, weight: f64) {
        if let Some([a, b]) = self.ends {
            for (i, w) in &mut row {
                if *i == 0 || *i + 1 == self.x.len() {
                    let fixed = if *i == 0 { a } else { b };
                    observation = observation - fixed * *w;
                    *w = 0.0;
                }
            }
        }
        for (i, w) in row {
            self.x[i] += w * weight * observation.x;
            self.y[i] += w * weight * observation.y;
            for (j, v) in row {
                if i >= j {
                    self.matrix.add(i, j, w * weight * v);
                }
            }
        }
    }

    fn bend(&mut self, weight: f64) {
        let n = self.x.len();
        let start = usize::from(self.ends.is_some());
        for i in start..n - start {
            self.add(
                [((i + n - 1) % n, 1.0), (i, -2.0), ((i + 1) % n, 1.0)],
                Vec2::ZERO,
                weight,
            );
        }
    }

    fn solve(mut self) -> Option<Vec<Vec2>> {
        let cholesky = self.matrix.cholesky().ok()?;
        cholesky.solve_in_place(&mut self.x);
        cholesky.solve_in_place(&mut self.y);
        Some(self.x.into_iter().zip(self.y).map(|(x, y)| Vec2::new(x, y)).collect())
    }
}
