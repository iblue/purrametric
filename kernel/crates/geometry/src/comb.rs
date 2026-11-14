//! The curvature comb of a curve: its curvature vectors at points spread along it by length, one run per span, so that
//! a jump of the curvature where two spans join shows as two teeth at one point. One sampler for every curve that is
//! inspected this way: an edge, an entity of a sketch carried into space, and a parameter line of a face, which is a
//! curve on its surface.

use std::cmp::Ordering;

use pm_numerics::{Vec3, compare_exact};

use crate::curve::Curve;
use crate::eval::CurveEval;

/// The fewest teeth a span gets, however short it is: enough to show how the curvature runs over it, a rise, a fall
/// or a turn of its sign, and a tooth at each end to compare with the neighbouring span.
pub const COMB_MIN_TEETH_PER_SPAN: usize = 5;

/// The number of chords per span whose lengths estimate the length of the span, which shares the teeth out. An
/// estimate: it only decides how many teeth a span gets, never where a tooth lies or how long it is. Eight chords meet
/// the length of a quarter circle to within 0.3 %, more than the rounding of a count of teeth needs.
pub const COMB_LENGTH_CHORDS: usize = 8;

/// How far the first and last tooth of a span are pulled inside it, as a share of the width of the span: so little
/// that the tooth stands at the joint for every drawing, enough that the derivatives are those of the span itself and
/// not of its neighbour, which a type may deliver exactly at a knot. A thousand parameter resolutions of a span of
/// width 1.
pub const COMB_END_INSET: f64 = 1e-9;

/// A tooth of a curvature comb.
///
/// # Cost
/// 56 bytes, `Copy`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CombTooth {
    /// The parameter on the curve.
    pub t: f64,
    /// The point of the curve.
    pub point: Vec3,
    /// The curvature vector there ([`crate::CurveDerivatives::curvature`]): towards the centre of curvature, of
    /// length 1/r in 1/mm, zero where the curve is straight.
    pub curvature: Vec3,
}

impl Curve {
    /// The curvature comb of the curve over [t0, t1]: per span of the curve ([`CurveEval::spans`]) a run of teeth,
    /// evenly spaced in the parameter of the span from its start to its end (pulled inside by [`COMB_END_INSET`]), as
    /// many as the span's share of the length of [t0, t1] gives of `density`, at least
    /// [`COMB_MIN_TEETH_PER_SPAN`]. A point where the curve stands still (C′ = 0) has no curvature and no tooth.
    ///
    /// Decision: one run per span, not one run over the range. Inside a span every curve here is smooth; at a joint the
    /// curvature may jump (a NURBS with a knot of multiplicity two, the curve on a surface across a knot of the
    /// surface), and the envelope through the tips must break there instead of drawing the jump as a slope.
    ///
    /// # Parameters
    /// - `t0`: the start of the range.
    /// - `t1`: the end of the range, above `t0`.
    /// - `density`: the number of teeth over the whole range, shared out by length.
    ///
    /// # Returns
    /// The runs in the order of the spans, each with its teeth by rising parameter; a span on which the curve stands
    /// still everywhere has an empty run.
    ///
    /// # Preconditions
    /// t0 < t1, both finite and in the domain of the curve; `density` ≥ 1.
    ///
    /// # Cost
    /// Per span [`COMB_LENGTH_CHORDS`] + 1 evaluations for the length, and one evaluation with the second derivatives
    /// per tooth; one allocation per run.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Circle, Curve, Frame};
    /// use pm_numerics::Vec3;
    ///
    /// // A circle of radius 4 has the curvature 1/4 everywhere, towards its centre.
    /// let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    /// let circle = Curve::Circle(Circle::new(frame, 4.0));
    /// let runs = circle.comb(0.0, std::f64::consts::PI, 20);
    /// let teeth: Vec<_> = runs.iter().flatten().collect();
    /// assert!(teeth.len() >= 20);
    /// for tooth in teeth {
    ///     assert!((tooth.curvature.length() - 0.25).abs() < 1e-12);
    ///     assert!(tooth.curvature.dot(tooth.point) < 0.0, "towards the centre");
    /// }
    /// ```
    pub fn comb(&self, t0: f64, t1: f64, density: usize) -> Vec<Vec<CombTooth>> {
        assert!(
            t0.is_finite()
                && t1.is_finite()
                && compare_exact(t0, t1, "the ends of a range as given, checked as the precondition") == Ordering::Less,
            "a comb needs a finite range of rising parameter, got [{t0}, {t1}]"
        );
        assert!(density >= 1, "a comb needs at least one tooth");
        let spans = self.spans(t0, t1);
        let lengths: Vec<f64> = spans.windows(2).map(|w| self.chord_length(w[0], w[1])).collect();
        let total: f64 = lengths.iter().sum();
        spans
            .windows(2)
            .zip(&lengths)
            .map(|(w, &length)| {
                let share = if total.is_normal() {
                    length / total
                } else {
                    1.0 / lengths.len() as f64
                };
                // A count of teeth: the rounded share of the density, never below the minimum.
                let teeth = ((density as f64 * share).round() as usize).max(COMB_MIN_TEETH_PER_SPAN);
                self.comb_run(w[0], w[1], teeth)
            })
            .collect()
    }

    /// The teeth of one span [a, b], `teeth` of them evenly spaced, the ends pulled inside by [`COMB_END_INSET`].
    fn comb_run(&self, a: f64, b: f64, teeth: usize) -> Vec<CombTooth> {
        let inset = (b - a) * COMB_END_INSET;
        let (first, last) = (a + inset, b - inset);
        (0..teeth)
            .filter_map(|k| {
                let t = first + (last - first) * k as f64 / (teeth - 1) as f64;
                let d = self.derivatives(t, 2);
                d.curvature().map(|curvature| CombTooth {
                    t,
                    point: d.at(0),
                    curvature,
                })
            })
            .collect()
    }

    /// The length of the polygon through [`COMB_LENGTH_CHORDS`] + 1 evenly spaced points of [a, b]: an estimate of
    /// the length of the span from below.
    fn chord_length(&self, a: f64, b: f64) -> f64 {
        let points: Vec<Vec3> = (0..=COMB_LENGTH_CHORDS)
            .map(|k| self.eval(a + (b - a) * k as f64 / COMB_LENGTH_CHORDS as f64))
            .collect();
        points.windows(2).map(|w| w[0].dist(w[1])).sum()
    }
}

#[cfg(test)]
mod tests {
    use std::f64::consts::{FRAC_PI_2, TAU};
    use std::sync::Arc;

    use pm_numerics::{Vec2, Vec3};

    use super::*;
    use crate::{Circle, Cylinder, Frame, Line, Line2, PCurve, Surface, SurfaceCurve};

    fn frame() -> Frame {
        Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel")
    }

    #[test]
    fn a_circle_has_teeth_of_its_inverse_radius_towards_its_centre() {
        let circle = Curve::Circle(Circle::new(frame(), 2.5));
        let runs = circle.comb(0.0, TAU, 50);
        let teeth: Vec<&CombTooth> = runs.iter().flatten().collect();
        assert!(teeth.len() >= 50, "{} teeth", teeth.len());
        for tooth in teeth {
            assert!((tooth.curvature.length() - 0.4).abs() < 1e-12);
            let towards = -tooth.point.normalized().expect("off the centre");
            assert!(tooth.curvature.normalized().expect("curved").dist(towards) < 1e-12);
        }
    }

    #[test]
    fn a_line_has_teeth_of_no_length() {
        let line = Curve::Line(Line::new(Vec3::ZERO, Vec3::X));
        let runs = line.comb(0.0, 10.0, 12);
        assert_eq!(runs.len(), 1);
        assert_eq!(runs[0].len(), 12);
        assert!(runs[0].iter().all(|tooth| tooth.curvature == Vec3::ZERO));
        // The ends stand at the ends of the range, pulled inside by a tiny share only.
        assert!((runs[0][0].t - 0.0).abs() < 1e-6 && (runs[0][11].t - 10.0).abs() < 1e-6);
    }

    #[test]
    fn a_short_range_gets_the_least_number_of_teeth() {
        let circle = Curve::Circle(Circle::new(frame(), 1.0));
        let runs = circle.comb(0.0, 0.1, 1);
        assert_eq!(runs.iter().flatten().count(), COMB_MIN_TEETH_PER_SPAN);
    }

    #[test]
    fn the_parameter_line_of_a_cylinder_around_its_axis_combs_like_its_circle() {
        // The special case of a circle against the general curve on a surface: a v line of the cylinder of radius 3
        // at height 1, around the axis, is the circle of radius 3 there.
        let cylinder = Surface::Cylinder(Cylinder::new(frame(), 3.0));
        let around = PCurve::Line2(Line2::new(Vec2::new(0.0, 1.0), Vec2::new(1.0, 0.0)));
        let on_surface = Curve::Surface(Arc::new(SurfaceCurve::new(cylinder, around)));
        let circle_frame = Frame::new(Vec3::Z, Vec3::Z, Vec3::X).expect("not parallel");
        let circle = Curve::Circle(Circle::new(circle_frame, 3.0));
        let general: Vec<CombTooth> = on_surface.comb(0.0, FRAC_PI_2, 10).into_iter().flatten().collect();
        let special: Vec<CombTooth> = circle.comb(0.0, FRAC_PI_2, 10).into_iter().flatten().collect();
        assert_eq!(general.len(), special.len());
        for (g, s) in general.iter().zip(&special) {
            assert!(
                g.point.dist(s.point) < 1e-12 && g.curvature.dist(s.curvature) < 1e-12,
                "{g:?} {s:?}"
            );
        }
    }
}
