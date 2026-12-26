//! How evenly the control points of a net run, and the net that runs most evenly.
//!
//! **Measure.** The unevenness of a net is Σ |Δ²|² over the second differences Δ² of its control points along both
//! directions. The second difference at control point i of a line of the net is
//! h · ((P_{i+1} − P_i) / (g_{i+1} − g_i) − (P_i − P_{i−1}) / (g_i − g_{i−1})), g the Greville places of the direction
//! and h half of g_{i+1} − g_{i−1}. With evenly spaced Greville places, as a net of one span has them, that is
//! P_{i+1} − 2 P_i + P_{i−1}. It vanishes on every net that maps the square bilinearly, whatever its spans.
//!
//! The measure is a square of the control points, so the net with the least of it among those that hold some control
//! points is the solution of one linear system ([`fairest_net`]), and it can be weighed against another square, such as
//! the distance from a Surface ([`FairNet::add_to`]).

use std::sync::Arc;

use pm_geometry::{KnotVector, greville_abscissae};
use pm_numerics::{SolveError, SymmetricEnvelope, Vec3};

/// The control points a second difference reads along its line.
const DIFFERENCE_POINTS: usize = 3;

/// The neighbours of a control point the measure couples it with, to each side of a line: a second difference reaches
/// from one control point to the second next.
pub(crate) const FAIR_REACH: usize = DIFFERENCE_POINTS - 1;

/// The unevenness of the nets of a space, as the coefficients of its second differences.
///
/// Invariant: `differences[d]` has one entry per inner control point of the direction d. Established by
/// [`FairNet::new`].
///
/// # Cost
/// 24 bytes per inner control point of a line of each direction.
pub(crate) struct FairNet {
    counts: [usize; 2],
    differences: [Vec<[f64; DIFFERENCE_POINTS]>; 2],
}

impl FairNet {
    /// The measure for the nets of the space of `knots`.
    ///
    /// # Preconditions
    /// The knots are clamped, with at most degree-fold inner knots, so that no two Greville places coincide.
    pub(crate) fn new(knots: &[Arc<KnotVector>; 2]) -> FairNet {
        let differences = [0, 1].map(|d| {
            greville_abscissae(knots[d].degree(), knots[d].knots(), false)
                .windows(DIFFERENCE_POINTS)
                .map(|g| {
                    let h = 0.5 * (g[2] - g[0]);
                    let (before, after) = (h / (g[1] - g[0]), h / (g[2] - g[1]));
                    [before, -(before + after), after]
                })
                .collect()
        });
        FairNet {
            counts: [knots[0].count(), knots[1].count()],
            differences,
        }
    }

    /// Calls `visit` with every second difference: the indices of its control points, row by row, and their
    /// coefficients.
    fn differences(&self, mut visit: impl FnMut([usize; DIFFERENCE_POINTS], [f64; DIFFERENCE_POINTS])) {
        let [nu, nv] = self.counts;
        for (i, &c) in self.differences[0].iter().enumerate() {
            for j in 0..nv {
                visit([i * nv + j, (i + 1) * nv + j, (i + 2) * nv + j], c);
            }
        }
        for (j, &c) in self.differences[1].iter().enumerate() {
            for i in 0..nu {
                visit([i * nv + j, i * nv + j + 1, i * nv + j + 2], c);
            }
        }
    }

    /// Adds `weight` times the normal equations of the measure in the unknown control points to `matrix` and `rhs`: the
    /// control points without a number keep their place in `net` and go to the right side.
    ///
    /// # Preconditions
    /// `number` has one entry per control point, the row of the unknown or `usize::MAX`, rising row by row; the envelope
    /// of `matrix` reaches [`FAIR_REACH`] control points along both directions.
    ///
    /// # Cost
    /// O(control points).
    pub(crate) fn add_to(
        &self,
        matrix: &mut SymmetricEnvelope,
        rhs: &mut [Vec3],
        number: &[usize],
        net: &[Vec3],
        weight: f64,
    ) {
        self.differences(|points, c| {
            for (a, &p) in points.iter().enumerate() {
                let row = number[p];
                if row == usize::MAX {
                    continue;
                }
                for (b, &q) in points.iter().enumerate() {
                    let value = weight * c[a] * c[b];
                    match number[q] {
                        usize::MAX => rhs[row] = rhs[row] - net[q] * value,
                        column if column <= row => matrix.add(row, column, value),
                        _ => {}
                    }
                }
            }
        });
    }
}

/// The rows of the unknowns `free` of a net of `counts` control points in the order row by row (`usize::MAX` for the
/// others), the control points of the unknowns, and the envelope of a matrix that couples control points at most
/// `reach` apart along each direction.
///
/// # Preconditions
/// `free` has one entry per control point.
pub(crate) fn unknowns_of(
    counts: [usize; 2],
    free: impl Fn(usize) -> bool,
    reach: [usize; 2],
) -> (Vec<usize>, Vec<usize>, Vec<usize>) {
    let [nu, nv] = counts;
    let unknowns: Vec<usize> = (0..nu * nv).filter(|&k| free(k)).collect();
    let mut number = vec![usize::MAX; nu * nv];
    for (row, &k) in unknowns.iter().enumerate() {
        number[k] = row;
    }
    let first = unknowns
        .iter()
        .enumerate()
        .map(|(row, &k)| {
            let lowest = (k / nv).saturating_sub(reach[0]) * nv + (k % nv).saturating_sub(reach[1]);
            unknowns.partition_point(|&other| other < lowest).min(row)
        })
        .collect();
    (number, unknowns, first)
}

/// The net with the least unevenness (see the module) among those that differ from `net` only in the control points
/// `free`. The four corners of the net are held in any case, so that there is one such net.
///
/// # Errors
/// [`SolveError`] where the system has no unique solution within rounding.
///
/// # Preconditions
/// `net` and `free` have one entry per control point of the space of `knots`, row by row; the knots as for
/// [`FairNet::new`].
///
/// # Cost
/// A Cholesky decomposition of one row per free control point and a half bandwidth of [`FAIR_REACH`] rows of the net.
pub(crate) fn fairest_net(knots: &[Arc<KnotVector>; 2], net: &[Vec3], free: &[bool]) -> Result<Vec<Vec3>, SolveError> {
    let fair = FairNet::new(knots);
    let [nu, nv] = fair.counts;
    let corner = |k: usize| [0, nu - 1].contains(&(k / nv)) && [0, nv - 1].contains(&(k % nv));
    let (number, unknowns, first) = unknowns_of(fair.counts, |k| free[k] && !corner(k), [FAIR_REACH; 2]);
    let mut result = net.to_vec();
    if unknowns.is_empty() {
        return Ok(result);
    }
    let mut matrix = SymmetricEnvelope::zeros(first);
    let mut rhs = vec![Vec3::ZERO; unknowns.len()];
    fair.add_to(&mut matrix, &mut rhs, &number, net, 1.0);
    for (&k, point) in unknowns.iter().zip(matrix.cholesky()?.solve_points(&rhs)) {
        result[k] = point;
    }
    Ok(result)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::NetSpace;

    fn knots(degree: [usize; 2], spans: [usize; 2]) -> [Arc<KnotVector>; 2] {
        NetSpace { degree, spans }.knots().expect("a space of the kernel")
    }

    /// The net of the bilinear map of the square onto a skew quadrilateral.
    fn bilinear(knots: &[Arc<KnotVector>; 2]) -> Vec<Vec3> {
        let [gu, gv] = [0, 1].map(|d| greville_abscissae(knots[d].degree(), knots[d].knots(), false));
        gu.iter()
            .flat_map(|&s| {
                gv.iter()
                    .map(move |&t| Vec3::new(4.0 * s, 3.0 * t + s * t, 2.0 * s - t + 5.0 * s * t))
            })
            .collect()
    }

    #[test]
    fn a_net_of_one_span_with_one_point_pulled_out_is_brought_back() {
        let knots = knots([5, 3], [1, 1]);
        let even = bilinear(&knots);
        let mut net = even.clone();
        net[2 * 4 + 1] = net[2 * 4 + 1] + Vec3::new(0.0, 0.0, 3.0);
        let mut free = vec![false; net.len()];
        free[2 * 4 + 1] = true;
        let fair = fairest_net(&knots, &net, &free).expect("one net");
        for (a, b) in fair.iter().zip(&even) {
            assert!(a.dist(*b) < 1e-12, "{a:?} against {b:?}");
        }
    }

    #[test]
    fn with_every_point_free_the_corners_hold_and_the_net_is_bilinear_on_any_spans() {
        let knots = knots([3, 4], [4, 2]);
        let even = bilinear(&knots);
        let net: Vec<Vec3> = even
            .iter()
            .enumerate()
            .map(|(k, &p)| {
                p + Vec3::new(
                    0.0,
                    0.0,
                    if [0, 5, 36, 41].contains(&k) {
                        0.0
                    } else {
                        (k % 3) as f64
                    },
                )
            })
            .collect();
        let fair = fairest_net(&knots, &net, &vec![true; net.len()]).expect("one net");
        for (a, b) in fair.iter().zip(&even) {
            assert!(a.dist(*b) < 1e-9, "{a:?} against {b:?}");
        }
    }

    #[test]
    fn a_net_without_inner_rows_and_a_net_without_free_points_stay() {
        let knots = knots([1, 1], [1, 1]);
        let net = bilinear(&knots);
        assert_eq!(fairest_net(&knots, &net, &[true; 4]).expect("one net"), net);
        let knots = self::knots([3, 3], [1, 1]);
        let net = bilinear(&knots);
        assert_eq!(fairest_net(&knots, &net, &[false; 16]).expect("one net"), net);
    }
}
