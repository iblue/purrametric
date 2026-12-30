//! Hierarchical cubic B-splines for the implicit material boundary. Both
//! directions of the projection use the same local basis. Element volumes
//! provide the measure, including the entire depth of a swept section.

mod relax;
pub(crate) use relax::{Layout, Phase, SWEEP};

use std::array;

use pm_geometry::KnotVector;
use pm_numerics::{largest_exact, part_bounds};

use crate::grid::Grid;
use crate::positive;
use crate::structure::Structure;

/// A cubic field is twice continuously differentiable across simple knots.
const DEGREE: usize = 3;
/// The local support covers four successive coefficients.
const WIDTH: usize = DEGREE + 1;
/// The indices and values of the basis functions touching one coordinate.
/// Indices include the stride of the axis in the tensor, in coefficient units.
#[derive(Clone, Copy, Debug, Default)]
struct Stencil {
    indices: [usize; WIDTH],
    weights: [f64; WIDTH],
    len: usize,
}

impl Stencil {
    #[inline]
    fn gather(&self, line: &[f64]) -> f64 {
        let mut value = 0.0;
        for i in 0..self.len {
            value += line[self.indices[i]] * self.weights[i];
        }
        value
    }

    /// Transpose of gather, applied to the energy and volume terms together.
    #[inline]
    fn scatter(&self, line: &mut [(f64, f64)], (s, v): (f64, f64)) {
        for i in 0..self.len {
            let pair = &mut line[self.indices[i]];
            pair.0 += s * self.weights[i];
            pair.1 += v * self.weights[i];
        }
    }
}

/// A constant direction or a univariate grid with a row of basis weights per
/// analysis interval. Periodic angular coordinates identify seam coefficients.
#[derive(Debug)]
struct Axis {
    knots: Option<KnotVector>,
    stride: usize,
    samples: Vec<Stencil>,
}

impl Axis {
    fn knots(grid: &Grid, axis: usize, spans: usize) -> Option<KnotVector> {
        let n = grid.n[axis];
        if spans == 0 {
            None
        } else {
            let a = grid.at(axis, 0);
            let b = grid.at(axis, n);
            let basis = if grid.polar() && axis == 1 {
                KnotVector::new(DEGREE, part_bounds(a, b, spans).collect(), true)
            } else {
                // Three extra spans on either side leave the entire design
                // domain in the uniform part of the clamped vector.
                let margin = DEGREE as f64 * (b - a) / spans as f64;
                let breaks: Vec<_> = part_bounds(a - margin, b + margin, spans + 2 * DEGREE).collect();
                KnotVector::clamped(DEGREE, &breaks)
            };
            Some(basis.expect("positive resolved spans, simple interior knots and at least four periodic spans"))
        }
    }

    fn bisected(&self) -> Option<KnotVector> {
        let knots = self.knots.as_ref()?;
        let mut finer = knots.knots().to_vec();
        finer.extend(knots.intervals().map(|(_, a, b)| (a + b) * 0.5));
        finer.sort_by_key(|&u| pm_numerics::total_order_key(u));
        Some(
            KnotVector::new(DEGREE, finer, knots.is_periodic())
                .expect("simple midpoints of the evenly spaced design spans"),
        )
    }

    fn new(grid: &Grid, axis: usize, knots: Option<KnotVector>, stride: usize) -> Self {
        let n = grid.n[axis];
        let mut result = Self {
            knots,
            stride,
            samples: Vec::new(),
        };
        result.samples = (0..n)
            .map(|i| result.at((grid.at(axis, i) + grid.at(axis, i + 1)) * 0.5))
            .collect();
        result
    }

    fn at(&self, p: f64) -> Stencil {
        let Some(knots) = &self.knots else {
            return Stencil {
                weights: [1., 0., 0., 0.],
                len: 1,
                ..Stencil::default()
            };
        };
        let basis = knots.basis(p, 0);
        let count = knots.count() as isize;
        Stencil {
            indices: array::from_fn(|j| (basis.first() + j as isize).rem_euclid(count) as usize * self.stride),
            weights: array::from_fn(|j| basis.at(0, j)),
            len: WIDTH,
        }
    }
}

/// One tensor product. A single section has no coefficient variation along
/// the sweep. The transpose therefore integrates the full 3D sensitivities.
#[derive(Debug)]
struct Level {
    axes: [Axis; 3],
    count: usize,
}

impl Level {
    fn new(grid: &Grid, knots: impl Fn(usize) -> Option<KnotVector>) -> Self {
        let mut count = 1;
        let axes = array::from_fn(|a| {
            let axis = Axis::new(grid, a, knots(a), count);
            count *= axis.knots.as_ref().map_or(1, KnotVector::count);
            axis
        });
        Self { axes, count }
    }

    /// One task per transverse layer. Reductions visit layers in the
    /// same order at every thread count. Small problems run in place.
    fn layers<T: Send>(&self, work: impl Fn(usize, &Stencil) -> T + Sync) -> Vec<T> {
        let [xs, ys, zs] = &self.axes;
        let size = xs.samples.len() * ys.samples.len() * zs.samples.len();
        // One task amortizes worker startup over at least 32k samples.
        const GRAIN: usize = 1 << 15;
        let workers = pm_trace::threads().min(size.div_ceil(GRAIN)).min(zs.samples.len());
        if workers < 2 {
            zs.samples.iter().enumerate().map(|(i, z)| work(i, z)).collect()
        } else {
            pm_trace::map_parallel(&zs.samples, workers, work)
        }
    }

    /// Diagonal mass projection. Values have the same units as the samples.
    /// Unsupported coefficients have no effect on any centre.
    fn project(&self, system: &Structure, samples: &[f64]) -> Vec<f64> {
        self.integrate(system, |i| Some((samples[i], 1.0)))
            .into_iter()
            .map(|(f, v)| if positive(v) { f / v } else { 0.0 })
            .collect()
    }

    /// The volume integral of each basis function against a field and
    /// against unity over the domain where that field is defined.
    fn integrate(&self, system: &Structure, sample: impl Fn(usize) -> Option<(f64, f64)> + Sync) -> Vec<(f64, f64)> {
        let [xs, ys, zs] = &self.axes;
        let planes = self.layers(|k, _| {
            let mut plane = vec![(0.0, 0.0); zs.stride];
            let mut row = vec![(0.0, 0.0); ys.stride];
            let mut i = k * xs.samples.len() * ys.samples.len();
            for y in &ys.samples {
                row.fill((0.0, 0.0));
                for x in &xs.samples {
                    if let Some((s, weight)) = sample(i) {
                        let volume = system.volume(i) * weight;
                        x.scatter(&mut row, (s * volume, volume));
                    }
                    i += 1;
                }
                for (j, &pair) in row.iter().enumerate() {
                    y.scatter(&mut plane[j..], pair);
                }
            }
            plane
        });
        let mut sums = vec![(0.0, 0.0); self.count];
        for (z, plane) in zs.samples.iter().zip(planes) {
            for (j, pair) in plane.into_iter().enumerate() {
                z.scatter(&mut sums[j..], pair);
            }
        }
        sums
    }

    /// Evaluate the tensor by contracting one coordinate at a time.
    /// The intermediate plane has one entry per transverse control pair.
    fn add(&self, coefficients: &[f64], samples: &mut [f64]) {
        let [xs, ys, zs] = &self.axes;
        let n = xs.samples.len() * ys.samples.len();
        let layers = self.layers(|_, z| {
            let plane: Vec<_> = (0..zs.stride).map(|i| z.gather(&coefficients[i..])).collect();
            let mut row = vec![0.0; ys.stride];
            let mut layer = Vec::with_capacity(n);
            for y in &ys.samples {
                for (i, c) in row.iter_mut().enumerate() {
                    *c = y.gather(&plane[i..]);
                }
                layer.extend(xs.samples.iter().map(|x| x.gather(&row)));
            }
            layer
        });
        for (dst, layer) in samples.chunks_exact_mut(n).zip(layers) {
            for (v, w) in dst.iter_mut().zip(layer) {
                *v += w;
            }
        }
    }
}

/// Primary controls and the nested half spans used to resolve variation.
/// The number of controls depends on physical extents and is bounded on
/// under-resolved axes by the available element samples.
#[derive(Debug)]
pub(crate) struct Space {
    coarse: Level,
    fine: Level,
}

impl Space {
    pub(crate) fn new(grid: &Grid) -> Self {
        let [nx, ny, nz] = grid.n;
        let mut lengths = [
            grid.at(0, nx) - grid.at(0, 0),
            grid.at(1, ny) - grid.at(1, 0),
            grid.at(2, nz) - grid.at(2, 0),
        ];
        if grid.extrude {
            lengths[2] = 0.0;
        }
        let size = if grid.polar() {
            lengths[1] *= grid.at(0, nx);
            largest_exact([2.0 * grid.at(0, nx), lengths[2]], 0.0, "fitted diameter and height")
        } else {
            largest_exact(lengths, 0.0, "fitted lengths")
        };
        let spans: [usize; 3] = array::from_fn(|axis| {
            let n = grid.n[axis];
            if (grid.extrude && axis == 2) || n == 1 {
                return 0;
            }
            let longest = grid.n.into_iter().max().expect("three axes");
            let target = (longest as f64 * lengths[axis] / (WIDTH as f64 * size)).ceil() as usize;
            if axis == 1 && grid.polar() {
                let per = (target / grid.sectors)
                    .min(n / (2 * grid.sectors))
                    .max(WIDTH.div_ceil(grid.sectors));
                return per * grid.sectors;
            }
            target.max(1).min(n.div_ceil(4))
        });
        let coarse = Level::new(grid, |a| Axis::knots(grid, a, spans[a]));
        let fine = Level::new(grid, |a| coarse.axes[a].bisected());
        Self { coarse, fine }
    }

    /// Knot insertion, one axis at a time. Sample values, volume and
    /// stiffness are unchanged at the instant a new level is introduced.
    fn refine(&self, mut values: Vec<f64>) -> Vec<f64> {
        for (original, refined) in self.coarse.axes.iter().zip(&self.fine.axes) {
            let (Some(a), Some(b)) = (&original.knots, &refined.knots) else {
                continue;
            };
            let stride = refined.stride;
            let block = a.count() * stride;
            let mut line = Vec::with_capacity(a.count());
            let mut next = vec![0.0; values.len() / a.count() * b.count()];
            for (j, part) in values.chunks_exact(block).enumerate() {
                for i in 0..stride {
                    line.clear();
                    line.extend(part[i..].iter().step_by(stride).copied());
                    let at = j * b.count() * stride + i;
                    for (dst, x) in next[at..]
                        .iter_mut()
                        .step_by(stride)
                        .zip(pm_geometry::refined_points(a, &line, b))
                    {
                        *dst = x;
                    }
                }
            }
            values = next;
        }
        values
    }

    /// Recover the material driving field. The positive primary projection
    /// damps unresolved modes. Only controls with a large local energy error
    /// contribute a correction, on the nested basis.
    pub(crate) fn driving(&self, system: &Structure, values: &[f64]) -> Vec<f64> {
        let coarse = self.coarse.project(system, values);
        let mut sampled = vec![0.0; values.len()];
        self.coarse.add(&coarse, &mut sampled);
        let residual: Vec<_> = values.iter().zip(&sampled).map(|(x, y)| x - y).collect();
        let predicted = self.fine.project(system, &sampled);
        let mut fine = self.fine.project(system, &residual);
        for (detail, forecast) in fine.iter_mut().zip(predicted) {
            let error = detail.abs();
            let scale = error + forecast.abs();
            if positive(scale) {
                *detail *= error / scale;
            }
        }
        self.fine.add(&fine, &mut sampled);
        sampled
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{Resolution, domain::Domain};

    #[test]
    fn layer_contractions_are_volume_adjoints() {
        let (world, mut study) = crate::tests::bar();
        study.resolution = Resolution::Volume(0.0025);
        let domain = Domain::new(&world, &study).unwrap();
        let system = Structure::new(&domain, study.material.law().unwrap()).unwrap();
        let space = Space::new(&domain.grid);
        for level in [&space.coarse, &space.fine] {
            let coefficients: Vec<_> = (0..level.count).map(|i| (i % 7) as f64 / 7.0).collect();
            let mut field = vec![0.0; domain.grid.count()];
            level.add(&coefficients, &mut field);
            let weight = |i: usize| (i % 13) as f64 / 13.0;
            let sample = |i: usize| (i % 11) as f64;
            let integral = level.integrate(&system, |i| Some((sample(i), weight(i))));
            let direct: f64 = field
                .iter()
                .enumerate()
                .map(|(i, f)| f * sample(i) * weight(i) * system.volume(i))
                .sum();
            let adjoint: f64 = integral.iter().zip(&coefficients).map(|((v, _), c)| v * c).sum();
            assert!((direct - adjoint).abs() < 1e-10 * direct);
        }
    }
}
