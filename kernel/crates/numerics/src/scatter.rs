//! The scatter of weighted points about their centre: its principal axes, the directions in which the points spread
//! least and most, e.g. the normal of the plane that fits points along curves best in least squares (the points
//! weighted by the length each stands for).

use crate::{Comparison, LINEAR_RESOLUTION, Mat3, Vec3, compare_with_tolerance, sqrt};

/// The factor between the resolution of a spread and that of the distance it is the mean square of: a spread is σ², so
/// a distance known to the linear resolution δ makes it known to 2 σ δ (the derivative of σ²).
const SPREAD_RESOLUTION_FACTOR: f64 = 2.0;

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

    /// The normal of the plane that fits the points best in least squares, if the points decide it: the direction of
    /// the least spread, when its spread is smaller than that of the next direction by more than the resolution of a
    /// spread ([`Scatter::spread_differs`]). Empty for points that coincide, lie on a line (every plane through the
    /// line fits as well) or spread equally in all directions.
    ///
    /// # Returns
    /// The unit normal, in the sense of [`Scatter::axes`]`[0]`; the plane passes through [`Scatter::centre`].
    ///
    /// # Cost
    /// O(1).
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::{Scatter, Vec3};
    ///
    /// let square = [(0.0, 0.0), (2.0, 0.0), (2.0, 2.0), (0.0, 2.0)].map(|(x, y)| (Vec3::new(x, y, 5.0), 1.0));
    /// let normal = Scatter::of(square).plane_normal().expect("four points of a plane");
    /// assert!(normal.cross(Vec3::Z).length() < 1e-12);
    ///
    /// // Points on a line fit every plane through it.
    /// let line = [0.0, 1.0, 2.0].map(|x| (Vec3::new(x, 0.0, 0.0), 1.0));
    /// assert_eq!(Scatter::of(line).plane_normal(), None);
    /// ```
    pub fn plane_normal(&self) -> Option<Vec3> {
        Scatter::spread_differs(self.spreads[0], self.spreads[1]).then_some(self.axes[0])
    }

    /// The direction of the line that fits the points best in least squares, if the points decide it: the direction of
    /// the greatest spread, when its spread exceeds that of the next direction by more than the resolution of a
    /// spread ([`Scatter::spread_differs`]). Empty for points that coincide or spread equally in two directions (a
    /// circle, a square: no direction is the line).
    ///
    /// # Returns
    /// The unit direction, in the sense of [`Scatter::axes`]`[2]`; the line passes through [`Scatter::centre`].
    ///
    /// # Cost
    /// O(1).
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::{Scatter, Vec3};
    ///
    /// let rod = [0.0, 1.0, 2.0, 3.0].map(|x| (Vec3::new(x, 1.0, 1.0), 1.0));
    /// let direction = Scatter::of(rod).line_direction().expect("points of a line");
    /// assert!(direction.cross(Vec3::X).length() < 1e-12);
    ///
    /// // The corners of a square spread equally along both diagonals and both sides.
    /// let square = [(0.0, 0.0), (2.0, 0.0), (2.0, 2.0), (0.0, 2.0)].map(|(x, y)| (Vec3::new(x, y, 0.0), 1.0));
    /// assert_eq!(Scatter::of(square).line_direction(), None);
    /// ```
    pub fn line_direction(&self) -> Option<Vec3> {
        Scatter::spread_differs(self.spreads[1], self.spreads[2]).then_some(self.axes[2])
    }

    /// True if the spread `high` exceeds the spread `low` by more than the resolution of a spread. A spread is the mean
    /// square σ² of a distance, so a distance known to [`LINEAR_RESOLUTION`] δ makes it known to 2 σ δ, at the σ of
    /// `high`.
    ///
    /// # Parameters
    /// - `low`: the smaller spread, in mm².
    /// - `high`: the larger spread, in mm²; at least 0.
    ///
    /// # Cost
    /// O(1), one square root.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::Scatter;
    ///
    /// // 1 mm² against 0: far above the resolution. Two spreads that differ by a millionth of a square millimetre at
    /// // a σ of 1 mm are equal for the fit.
    /// assert!(Scatter::spread_differs(0.0, 1.0));
    /// assert!(!Scatter::spread_differs(1.0, 1.0 + 1e-9));
    /// ```
    pub fn spread_differs(low: f64, high: f64) -> bool {
        let tolerance = SPREAD_RESOLUTION_FACTOR * sqrt(high.abs()) * LINEAR_RESOLUTION;
        compare_with_tolerance(high, low, tolerance) == Comparison::Greater
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_plane_is_decided_by_points_that_spread_in_two_directions_only() {
        let tilted = |x: f64, y: f64| (Vec3::new(x, y, 0.5 * x + 1.0), 1.0);
        let points = [(0.0, 0.0), (3.0, 0.0), (3.0, 2.0), (0.0, 2.0), (1.0, 1.0)].map(|(x, y)| tilted(x, y));
        let normal = Scatter::of(points).plane_normal().expect("points of one plane");
        assert!(
            normal
                .cross(Vec3::new(-0.5, 0.0, 1.0).normalized().expect("a direction"))
                .length()
                < 1e-12
        );
        // One point, a line, a ball: no plane.
        assert_eq!(Scatter::of([(Vec3::new(1.0, 1.0, 1.0), 1.0)]).plane_normal(), None);
        let line = (0..5).map(|k| (Vec3::new(f64::from(k), 2.0, 0.0), 1.0));
        assert_eq!(Scatter::of(line).plane_normal(), None);
        let cube = [
            (0, 0, 0),
            (1, 0, 0),
            (0, 1, 0),
            (0, 0, 1),
            (1, 1, 0),
            (1, 0, 1),
            (0, 1, 1),
            (1, 1, 1),
        ]
        .map(|(x, y, z)| Vec3::new(f64::from(x), f64::from(y), f64::from(z)));
        assert_eq!(Scatter::of(cube.map(|p| (p, 1.0))).plane_normal(), None);
    }

    #[test]
    fn a_line_is_decided_by_the_one_direction_of_greatest_spread() {
        let along = Vec3::new(1.0, 2.0, 2.0) * (1.0 / 3.0);
        let rod = (0..5).map(|k| (Vec3::new(1.0, 1.0, 1.0) + along * f64::from(k), 1.0));
        let direction = Scatter::of(rod).line_direction().expect("points of a line");
        assert!(direction.cross(along).length() < 1e-12);
        // A slightly thick rod still has its direction.
        let thick = [(0.0, 0.0), (4.0, 0.1), (8.0, -0.1), (12.0, 0.0)].map(|(x, y)| (Vec3::new(x, y, 0.0), 1.0));
        assert!(Scatter::of(thick).line_direction().is_some());
        // Coinciding points, and points spread equally in a plane: no line.
        assert_eq!(
            Scatter::of([(Vec3::new(1.0, 1.0, 1.0), 1.0), (Vec3::new(1.0, 1.0, 1.0), 1.0)]).line_direction(),
            None
        );
        let ring = [Vec3::X, Vec3::Y, -Vec3::X, -Vec3::Y].map(|p| (p, 1.0));
        assert_eq!(Scatter::of(ring).line_direction(), None);
    }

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
