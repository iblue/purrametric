//! The scatter of weighted points about their centre: its principal axes, the directions in which the points spread
//! least and most, e.g. the normal of the plane that fits points along curves best in least squares (the points
//! weighted by the length each stands for).

use crate::{Mat3, Vec3};

/// The scatter of weighted points: their weighted centre and the eigen decomposition of their weighted second moment
/// about it, divided by the sum of the weights.
///
/// Invariant: `spreads` ascend, each at least 0 up to rounding; `axes` are orthonormal, `axes[k]` the direction of
/// `spreads[k]`. Established by [`Scatter::of`].
///
/// # Cost
/// 15 numbers.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Scatter {
    /// The weighted centre of the points.
    pub centre: Vec3,
    /// The mean squared distance of the points from the plane through `centre` normal to each axis, in mm²,
    /// ascending.
    pub spreads: [f64; 3],
    /// The axes, `axes[0]` the direction the points spread least in: the normal of the plane that fits them best in
    /// least squares, through `centre`.
    pub axes: [Vec3; 3],
}

impl Scatter {
    /// The scatter of `points`, each with its weight (e.g. the length of the piece of a curve it stands for).
    ///
    /// # Preconditions
    /// At least one point; the weights are finite and not negative, and their sum is positive; the points are finite.
    ///
    /// # Cost
    /// O(n) for n points, one eigen decomposition of a symmetric 3 × 3 matrix ([`Mat3::symmetric_eigen`]); no
    /// allocation.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::{Scatter, Vec3};
    ///
    /// // The corners of a rectangle 4 by 2 in the plane z = 1: the plane fits them exactly, its normal is z, and the
    /// // points spread most along x.
    /// let corners = [(0.0, 0.0), (4.0, 0.0), (4.0, 2.0), (0.0, 2.0)].map(|(x, y)| (Vec3::new(x, y, 1.0), 1.0));
    /// let scatter = Scatter::of(corners);
    /// assert!(scatter.centre.dist(Vec3::new(2.0, 1.0, 1.0)) < 1e-12);
    /// assert!(scatter.spreads[0].abs() < 1e-12);
    /// assert!(scatter.axes[0].cross(Vec3::Z).length() < 1e-12);
    /// assert!(scatter.axes[2].cross(Vec3::X).length() < 1e-12);
    /// ```
    pub fn of(points: impl IntoIterator<Item = (Vec3, f64)> + Clone) -> Scatter {
        let (mut sum, mut weight, mut count) = (Vec3::ZERO, 0.0, 0_usize);
        for (p, w) in points.clone() {
            assert!(
                w.is_finite() && !w.is_sign_negative() && p.is_finite(),
                "a scatter takes finite points with finite weights of at least 0, got {p:?} with {w}"
            );
            sum = sum + p * w;
            weight += w;
            count += 1;
        }
        assert!(
            count > 0 && weight.is_finite() && weight > 0.0,
            "a scatter takes at least one point and weights of a positive sum, got {count} of the sum {weight}"
        );
        let centre = sum * (1.0 / weight);
        let mut moment = [[0.0; 3]; 3];
        for (p, w) in points {
            let d = p - centre;
            let q = [d.x, d.y, d.z];
            for (i, row) in moment.iter_mut().enumerate() {
                for (j, entry) in row.iter_mut().enumerate() {
                    *entry += w * q[i] * q[j] / weight;
                }
            }
        }
        let row = |i: usize| Vec3::new(moment[i][0], moment[i][1], moment[i][2]);
        let (spreads, axes) = Mat3::from_rows(row(0), row(1), row(2)).symmetric_eigen();
        Scatter { centre, spreads, axes }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn points_on_a_tilted_line_spread_along_it_alone() {
        let along = Vec3::new(1.0, 2.0, 2.0) * (1.0 / 3.0);
        let points = (0..5).map(|k| (Vec3::new(1.0, 1.0, 1.0) + along * f64::from(k), 1.0));
        let scatter = Scatter::of(points);
        assert!(scatter.spreads[0].abs() < 1e-12 && scatter.spreads[1].abs() < 1e-12);
        // Five points 1 apart about the middle one: (4 + 1 + 0 + 1 + 4) / 5.
        assert!((scatter.spreads[2] - 2.0).abs() < 1e-12, "{:?}", scatter.spreads);
        assert!(scatter.axes[2].cross(along).length() < 1e-12);
        assert!(scatter.centre.dist(Vec3::new(1.0, 1.0, 1.0) + along * 2.0) < 1e-12);
    }

    #[test]
    fn weights_move_the_centre_and_a_weight_of_zero_counts_nothing() {
        let points = [
            (Vec3::ZERO, 3.0),
            (Vec3::new(4.0, 0.0, 0.0), 1.0),
            (Vec3::new(0.0, 0.0, 9.0), 0.0),
        ];
        let scatter = Scatter::of(points);
        assert!(scatter.centre.dist(Vec3::new(1.0, 0.0, 0.0)) < 1e-12);
        // Weighted squared distances from the centre along x: (3 · 1 + 1 · 9) / 4.
        assert!((scatter.spreads[2] - 3.0).abs() < 1e-12, "{:?}", scatter.spreads);
        assert!(scatter.spreads[1].abs() < 1e-12);
    }

    #[test]
    fn a_saddle_fits_the_plane_of_its_mean_height() {
        // Four corners of a square, up and down by 0.1 in turn: the plane z = 0 fits them, each 0.1 off it, while
        // they spread across x and y by (1 + 0 + 1 + 0) / 4 each.
        let points = [(1.0, 0.0, 0.1), (0.0, 1.0, -0.1), (-1.0, 0.0, 0.1), (0.0, -1.0, -0.1)]
            .map(|(x, y, z)| (Vec3::new(x, y, z), 1.0));
        let scatter = Scatter::of(points);
        assert!(scatter.centre.length() < 1e-12);
        assert!(scatter.axes[0].cross(Vec3::Z).length() < 1e-12);
        assert!((scatter.spreads[0] - 0.01).abs() < 1e-12, "{:?}", scatter.spreads);
        assert!((scatter.spreads[1] - 0.5).abs() < 1e-12 && (scatter.spreads[2] - 0.5).abs() < 1e-12);
    }

    #[test]
    #[should_panic(expected = "a scatter takes at least one point")]
    fn no_points_are_a_bug() {
        let _ = Scatter::of(std::iter::empty());
    }
}
