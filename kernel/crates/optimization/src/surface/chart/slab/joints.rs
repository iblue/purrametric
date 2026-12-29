//! Joint conditions on the regular part of a paired thickness fit.
//! A shared run is continuous through its section, including where a
//! neighboring column separates into two distant sheets.

use super::{Chart, Columns, JOINT_LAP, STRIDE, Stack};
use pm_geometry::KnotVector;
use pm_numerics::{Comparison, Vec3, compare_parameters, larger_exact, smaller_exact};

/// The regular subdivision sheet is a tensor product of cubic splines.
/// Each parameter touches four successive controls.
const DEGREE: usize = 3;
const WIDTH: usize = DEGREE + 1;

/// A closed band has two equal grids of control heights. The lower
/// sheet starts at offset and the upper sheet follows it immediately.
#[derive(Clone, Copy)]
pub(super) struct Layer {
    pub(super) offset: usize,
    pub(super) count: usize,
    pub(super) width: usize,
    pub(super) padding: usize,
}

impl Layer {
    /// Local row zero is the first ghost row of the common cubic support.
    ///
    /// # Preconditions
    /// Both indices lie on the shared sheet, including its first ghost row.
    pub(super) fn lower(&self, x: usize, y: usize) -> usize {
        let start = self.padding - 1;
        self.offset + (y + start) * self.width + (x + start)
    }
}

/// A control row on the common regular part of the sheets. Each row
/// samples a column centre in the uniform projected lattice.
pub(super) struct Sample {
    pub(super) first: usize,
    pub(super) weights: [f64; WIDTH],
}

impl Sample {
    /// Evaluate the common cubic basis at all cell centres in order.
    ///
    /// # Preconditions
    /// The axis contains at least one cell and the rows are uniform.
    pub(super) fn axis(cells: usize) -> Vec<Self> {
        let spans = cells.div_ceil(STRIDE);
        let knots = KnotVector::new(DEGREE, (0..=spans + DEGREE).map(|k| k as f64).collect(), true)
            .expect("simple uniform knots spanning at least one full cubic support");
        (0..cells)
            .map(|i| {
                let t = DEGREE as f64 + (i as f64 + 0.5) * spans as f64 / cells as f64;
                let basis = knots.basis(t, 0);
                Self {
                    first: basis.first() as usize,
                    weights: std::array::from_fn(|j| basis.at(0, j)),
                }
            })
            .collect()
    }
}

/// One opposing pair of control points, with the maximum symmetric
/// adjustment that keeps the ordering of both sheet families intact.
#[derive(Clone, Copy, Default)]
struct Pair {
    left: usize,
    right: usize,
    weight: f64,
    room: f64,
}

impl Pair {
    /// The minimum-norm correction of a single sample is proportional
    /// to the row of basis weights. A saturated control leaves the
    /// projection and the remaining controls share the residual.
    fn project(pairs: &mut [Self], mut needed: f64, motion: &mut [f64]) {
        loop {
            let norm = pairs.iter().map(|p| p.weight * p.weight).sum::<f64>();
            match compare_parameters(norm, 0.0) {
                Comparison::Greater => {}
                Comparison::Within | Comparison::Less => return,
            }
            let scale = needed / norm;
            let mut saturated = false;
            for p in &mut *pairs {
                match compare_parameters(scale * p.weight, p.room) {
                    Comparison::Less | Comparison::Within => {}
                    Comparison::Greater => {
                        p.move_by(p.room, motion);
                        needed -= p.room * p.weight;
                        p.weight = 0.0;
                        saturated = true;
                    }
                }
            }
            if !saturated {
                for p in &*pairs {
                    p.move_by(scale * p.weight, motion);
                }
                return;
            }
        }
    }

    /// The cubic basis is nonnegative. Taking the largest requested
    /// displacement at each control satisfies all feasible rows together.
    fn move_by(&self, amount: f64, motion: &mut [f64]) {
        for i in [self.left, self.right] {
            motion[i] = larger_exact(
                motion[i],
                amount,
                "largest requested increase in overlap at this control",
            );
        }
    }
}

impl Chart {
    /// Check duplicate bands at the centre of each occupied column.
    /// A separated joint is extended to half a layer of overlap, bounded
    /// by the available thickness. The two exterior sheets never move.
    ///
    /// # Preconditions
    /// Uniform projection axes. Control positions are in the projection
    /// frame with depths measured in layers.
    ///
    /// # Cost
    /// One control displacement per position, two axis tables and one
    /// fixed-size stencil per visited column. Linear in band count times
    /// footprint size, without heap allocation inside the traversal.
    pub(super) fn close_joints(&self, layers: &[Layer], columns: &Columns, positions: &mut [Vec3]) {
        let [nx, ny, _] = self.frame.count;
        let xs = Sample::axis(nx);
        let ys = Sample::axis(ny);
        let mut motion = vec![0.0; positions.len()];
        for (k, bands) in layers.windows(2).enumerate() {
            let (a, b) = (bands[0], bands[1]);
            for (i, span) in self.spans.iter().enumerate() {
                if !span.present() {
                    continue;
                }
                let count = columns.at(i).len();
                if Stack::run(layers.len(), k, count) != Stack::run(layers.len(), k + 1, count) {
                    continue;
                }
                let (u, v) = (&xs[i % nx], &ys[i / nx]);
                let mut pairs = [Pair::default(); WIDTH * WIDTH];
                let mut overlap = 0.0;
                for (j, p) in pairs.iter_mut().enumerate() {
                    let (x, y) = (j % WIDTH, j / WIDTH);
                    let (c, r) = (u.first + x, v.first + y);
                    let left = a.lower(c, r) + a.count;
                    let right = b.lower(c, r);
                    let weight = u.weights[x] * v.weights[y];
                    let la = positions[left].z;
                    let rb = positions[right].z;
                    overlap += weight * (la - rb);
                    let room = smaller_exact(
                        positions[right + b.count].z - la,
                        rb - positions[left - a.count].z,
                        "both opposing controls move by the same amount",
                    );
                    *p = Pair {
                        left,
                        right,
                        weight,
                        room: larger_exact(0.0, room * 0.5, "stay within half of the distance to the next sheet"),
                    };
                }
                match compare_parameters(overlap, 0.0) {
                    Comparison::Greater => {}
                    Comparison::Within | Comparison::Less => {
                        Pair::project(&mut pairs, (JOINT_LAP - overlap) * 0.5, &mut motion);
                    }
                }
            }
        }
        for band in layers {
            for i in band.offset..band.offset + band.count {
                positions[i].z -= motion[i];
                positions[i + band.count].z += motion[i + band.count];
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn sample_weights_reproduce_the_cell_centres_for_odd_and_even_span_counts() {
        for cells in [1usize, 2, 5, 6, 62, 94] {
            let spans = cells.div_ceil(STRIDE);
            for (i, sample) in Sample::axis(cells).into_iter().enumerate() {
                let t = sample.weights.into_iter().enumerate().fold(0.0, |sum, (j, weight)| {
                    sum + (sample.first as f64 + j as f64 - 1.) * weight
                });
                assert!((sample.weights.iter().sum::<f64>() - 1.).abs() < 1e-12);
                assert!((t * cells as f64 / spans as f64 - (i as f64 + 0.5)).abs() < 1e-12);
                assert!(sample.first + WIDTH <= spans + DEGREE);
            }
        }
    }

    #[test]
    fn projection_redistributes_the_residual_after_a_control_reaches_its_depth_limit() {
        let stencil = [
            Pair {
                left: 0,
                right: 1,
                weight: 0.75,
                room: 0.25,
            },
            Pair {
                left: 2,
                right: 3,
                weight: 0.25,
                room: 0.75,
            },
        ];
        for (residual, expected) in [(0.125, [0.15, 0.05]), (0.3125, [0.25, 0.5]), (1., [0.25, 0.75])] {
            let mut motion = [0.; 4];
            let mut pairs = stencil;
            Pair::project(&mut pairs, residual, &mut motion);
            for (p, value) in stencil.iter().zip(expected) {
                assert!((motion[p.left] - value).abs() < 1e-12);
                assert_eq!(motion[p.left], motion[p.right]);
            }
        }
    }
}
