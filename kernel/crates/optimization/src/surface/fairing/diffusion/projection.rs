//! Overlapping local quadric fits to the smooth SubD limit of a closed
//! Cartesian net. All patches observe the same sheet before any control moves.

use std::sync::Arc;

use pm_geometry::Frame;
use pm_numerics::{Comparison, LINEAR_RESOLUTION, Vec3, classify, equal_exact, solve_small, sqrt};
use pm_subd::{FanShape, LimitWeights, VertexKind};

use super::{Control, Net};
use crate::grid::SIDES;

/// A Cartesian node has at most one neighbour in each signed axis direction.
const MAX_DEGREE: usize = SIDES.len();
/// Quadratic graph in the tangent plane plus a squared height term.
const TERMS: usize = 7;
/// The radial weight (1 - r²/R²)⁴ has variance R²/12 along each tangent.
/// An eight-pitch deviation covers half a sixteen-column stair period.
const WIDTH: f64 = 8.0;
/// Squared radius divided by the variance of the radial kernel.
const VARIANCE_RATIO: f64 = 12.0;
/// Half the weight of a squared height excursion of one pitch. This
/// regularizes the last term even for a perfectly planar patch.
const HEIGHT_PENALTY: f64 = 0.5;
/// A half-voxel RMS residual contributes one unit to the confidence denominator.
const HALF_STEP: f64 = 0.5;
/// On a regular sheet without clipping, two corrections square the
/// remaining fraction of each error mode and remove a constant offset.
const CORRECTIONS: usize = 2;

/// A limit stencil and accumulated target for a free control. Each incident quad supplies one
/// opposite node. Smooth stencils are symmetric within each ring of nodes.
struct Sample {
    weights: Arc<LimitWeights>,
    opposite: [usize; MAX_DEGREE],
    count: usize,
    point: Vec3,
    sum: f64,
    weight: f64,
}

impl Sample {
    /// A closed Cartesian quad ring has between three and six spokes.
    fn new(control: &Control<'_>) -> Self {
        let fan = FanShape::new(VertexKind::Smooth, control.ring.adjacent.len());
        Self {
            weights: LimitWeights::of(fan),
            opposite: [0; MAX_DEGREE],
            count: 0,
            point: Vec3::ZERO,
            sum: 0.0,
            weight: 0.0,
        }
    }

    /// The diagonal nodes must have been collected from every incident quad.
    fn limit(&self, control: &Control<'_>, positions: &[Vec3]) -> Vec3 {
        let ring = control.ring;
        self.weights.combine(
            &positions[ring.at],
            ring.adjacent.iter().map(|&i| &positions[i]),
            self.opposite[..self.count].iter().map(|&i| &positions[i]),
        )
    }

    /// The blended target is a normal displacement of the limit point.
    /// A sample covered only by singular patches has no target.
    fn correct(&self, control: &Control<'_>, positions: &[Vec3]) -> Vec3 {
        if equal_exact(&self.weight, &0.0, "an empty sum of strictly positive patch weights") {
            return control.origin;
        }
        let current = positions[control.ring.at] - control.origin;
        let error = self.point - self.limit(control, positions);
        control.displaced(self.sum / self.weight + (error + current).dot(control.normal))
    }
}

/// One accepted sample in support coordinates, also an entry in the
/// breadth-first queue. Indices address the compact list of free controls.
struct Row {
    at: usize,
    kernel: f64,
    terms: [f64; TERMS],
    height: f64,
}

impl Row {
    /// A point outside the support or facing away ends this path through the net.
    fn new(at: usize, point: Vec3, normal: Vec3, frame: &Frame, reach: f64) -> Option<Self> {
        let offset = (point - frame.origin()) * (1.0 / reach);
        let d = 1.0 - offset.dot(offset);
        // The derivative of the squared normalized distance at
        // the support boundary is twice the inverse radius.
        match classify(d, 2.0 * LINEAR_RESOLUTION / reach) {
            Comparison::Less | Comparison::Within => return None,
            Comparison::Greater => {}
        }
        match frame.z().side_within(normal, reach, LINEAR_RESOLUTION) {
            Comparison::Less | Comparison::Within => return None,
            Comparison::Greater => {}
        }
        let cosine = frame.z().dot(normal);
        let Vec3 { x: u, y: v, z: h } = frame.local_vector(offset);
        Some(Self {
            at,
            kernel: d * d * d * d * cosine * cosine,
            terms: [1.0, u, v, u * u, u * v, v * v, h * h],
            height: h,
        })
    }
}

/// Normal equations for h = a + bu + cv + du² + euv + fv² + gh².
/// All rows have positive weights and use the same local coordinate frame.
#[derive(Default)]
struct Quadric {
    matrix: [[f64; TERMS]; TERMS],
    rhs: [f64; TERMS],
    squared: f64,
}

impl Quadric {
    /// Accumulate the lower triangle in breadth-first order.
    fn add(&mut self, row: &Row, area: f64) {
        let weight = row.kernel * area;
        self.squared += weight * row.height * row.height;
        for (i, term) in row.terms.iter().enumerate() {
            let weighted = weight * term;
            self.rhs[i] += weighted * row.height;
            for (entry, other) in self.matrix[i][..=i].iter_mut().zip(row.terms) {
                *entry += weighted * other;
            }
        }
    }

    /// Scatter the fitted height residual to every sample in the patch.
    /// Sparse support and high residual both attenuate the contribution.
    fn distribute(mut self, rows: &[Row], samples: &mut [Sample], area: f64, pitch: f64, reach: f64) {
        for i in 0..TERMS {
            for j in 0..i {
                self.matrix[j][i] = self.matrix[i][j];
            }
        }
        let total = self.matrix[0][0];
        let ratio = reach / pitch;
        let squared = ratio * ratio;
        self.matrix[TERMS - 1][TERMS - 1] += total * HEIGHT_PENALTY / (squared * squared);
        let Some(fit) = solve_small(self.matrix, self.rhs) else {
            return;
        };
        let predict = |terms: [f64; TERMS]| fit.iter().zip(terms).map(|(x, t)| x * t).sum::<f64>();
        // At the minimum the penalized residual sum is hᵀWh - fitᵀrhs.
        let error = (self.squared - predict(self.rhs)) * squared / (total * HALF_STEP * HALF_STEP);
        // A regular node counts all four incident quads. A square one
        // deviation wide contributes one unit to the denominator.
        const REGULAR_DEGREE: f64 = 4.0;
        let sparse = REGULAR_DEGREE * WIDTH * WIDTH * pitch * pitch / total;
        let confidence = 1.0 / (1.0 + sparse * sparse * sparse * sparse + error * error * error * error);
        for row in rows {
            let sample = &mut samples[row.at];
            let weight = row.kernel * area;
            sample.sum += confidence * weight * (predict(row.terms) - row.height) * reach;
            sample.weight += weight;
        }
    }
}

impl Net {
    /// Fit the connected part of the free sheet in each control's support,
    /// then move the control cage towards the blended limit targets.
    ///
    /// # Preconditions
    /// The net consists of closed smooth Cartesian quads. Each free control
    /// has its compact index, normal and remaining travel at the current fit.
    /// Both position buffers address the same grid nodes.
    ///
    /// # Cost
    /// Linear storage in the free controls. Each control visits its support
    /// and one ring beyond it, with a fixed size solve and no allocations.
    pub(super) fn fit_limits(
        &self,
        controls: &[Control<'_>],
        index: &[Option<usize>],
        positions: &mut [Vec3],
        next: &mut [Vec3],
        pitch: f64,
    ) {
        let mut samples: Vec<_> = controls.iter().map(Sample::new).collect();
        for (face, _) in &self.faces {
            for (&i, &j) in face.iter().zip(face.iter().cycle().skip(2)) {
                if let Some(at) = index[i] {
                    let sample = &mut samples[at];
                    sample.opposite[sample.count] = j;
                    sample.count += 1;
                }
            }
        }
        for (sample, control) in samples.iter_mut().zip(controls) {
            sample.point = sample.limit(control, positions);
        }

        let reach = WIDTH * sqrt(VARIANCE_RATIO) * pitch;
        let mut rows = Vec::with_capacity(controls.len());
        let mut seen = vec![usize::MAX; controls.len()];
        for (centre, control) in controls.iter().enumerate() {
            let origin = samples[centre].point;
            let n = control.normal;
            let x = n.any_perpendicular();
            let frame = Frame::from_axes(origin, x, n.cross(x), n);
            let mut fit = Quadric::default();
            rows.clear();
            let mut visit = |at: usize, rows: &mut Vec<Row>| {
                if seen[at] == centre {
                    return;
                }
                seen[at] = centre;
                let other = &controls[at];
                if let Some(row) = Row::new(at, samples[at].point, other.normal, &frame, reach) {
                    fit.add(&row, other.projected());
                    rows.push(row);
                }
            };
            visit(centre, &mut rows);
            let mut head = 0;
            while head < rows.len() {
                for &j in &controls[rows[head].at].ring.adjacent {
                    if let Some(at) = index[j] {
                        visit(at, &mut rows);
                    }
                }
                head += 1;
            }
            fit.distribute(&rows, &mut samples, control.projected(), pitch, reach);
        }

        for _ in 0..CORRECTIONS {
            for (sample, control) in samples.iter().zip(controls) {
                next[control.ring.at] = sample.correct(control, positions);
            }
            for control in controls {
                let i = control.ring.at;
                positions[i] = next[i];
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn only_a_resolved_part_of_the_same_side_can_extend_a_patch() {
        let row = |point, normal| Row::new(0, point, normal, &Frame::WORLD, 1.0);
        let centre = row(Vec3::ZERO, Vec3::Z).unwrap();
        assert_eq!(centre.kernel, 1.0);
        let inside = row(Vec3::X * 0.5, Vec3::Z).unwrap();
        assert!(inside.kernel > 0.0 && inside.kernel < centre.kernel);
        for point in [Vec3::X, Vec3::X * 2.0, Vec3::X * (1.0 - 0.5 * LINEAR_RESOLUTION)] {
            assert!(row(point, Vec3::Z).is_none());
        }
        for normal in [Vec3::X, -Vec3::Z] {
            assert!(row(Vec3::ZERO, normal).is_none());
        }
    }
}
