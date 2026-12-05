//! Lengths in a metric of the plane: a field of symmetric positive definite forms g(p) that measures a step d at the
//! point p as √(dᵀ·g(p)·d), as a Surface Sketch measures lengths on its Faces in the coordinates of its flat.
//!
//! **The length of a curve** c over [t0, t1] is ∫ √(c′ᵀ·g(c)·c′) dt. Its derivative by an unknown θ that defines the
//! curve is the integral of (2·c′ᵀ·g·∂c′/∂θ + c′ᵀ·(∂g/∂x·∂c_x/∂θ + ∂g/∂y·∂c_y/∂θ)·c′) / (2·√(c′ᵀ·g·c′)), taken over
//! the same pieces as the length, so that a solver gets the length and its gradient from one integration. A segment
//! is the curve a + t·(b − a) over [0, 1] with the coordinates of its ends as unknowns.
//!
//! **The flat's own metric** ([`FlatMetric`]) is the identity everywhere: its lengths are those of the plane. On Faces
//! that unroll without strain the metric of the sketch is that one, so that its lengths are the special case of the
//! general integral, and the planar formulas give them.

use std::cmp::Ordering;
use std::fmt;

use pm_numerics::{
    InnerProductSpace, Integrand, Quadrature, QuadratureTarget, SolveError, Vec2, compare_exact, larger_exact, max_abs,
    sqrt,
};

/// A symmetric form of the plane (a 2 × 2 symmetric matrix): xx, xy = yx and yy.
///
/// # Cost
/// 24 bytes, `Copy`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SymmetricForm2 {
    /// The entry at (x, x).
    pub xx: f64,
    /// The entries at (x, y) and (y, x).
    pub xy: f64,
    /// The entry at (y, y).
    pub yy: f64,
}

impl SymmetricForm2 {
    /// The identity: the flat's own metric.
    pub const IDENTITY: SymmetricForm2 = SymmetricForm2 {
        xx: 1.0,
        xy: 0.0,
        yy: 1.0,
    };

    /// The zero form: the derivative of a metric that does not change.
    pub const ZERO: SymmetricForm2 = SymmetricForm2 {
        xx: 0.0,
        xy: 0.0,
        yy: 0.0,
    };

    /// The form of the two directions `a` and `b`: aᵀ·G·b.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::SymmetricForm2;
    /// use pm_numerics::Vec2;
    ///
    /// let g = SymmetricForm2 { xx: 4.0, xy: 1.0, yy: 9.0 };
    /// assert_eq!(g.between(Vec2::X, Vec2::Y), 1.0);
    /// assert_eq!(g.between(Vec2::new(1.0, 1.0), Vec2::new(1.0, 1.0)), 15.0);
    /// ```
    pub fn between(&self, a: Vec2, b: Vec2) -> f64 {
        a.x * (self.xx * b.x + self.xy * b.y) + a.y * (self.xy * b.x + self.yy * b.y)
    }

    /// The form pulled back through the linear map with the columns `columns` = (k₀, k₁): Kᵀ·g·K, whose entries are
    /// g between the columns. E.g. the metric of a surface in the coordinates of a map of it, K the inverse of the
    /// map's derivatives; or g turned by a rotation, K its inverse.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::SymmetricForm2;
    /// use pm_numerics::Vec2;
    ///
    /// // A map that halves x: lengths along x count twice as much, so the form there is four times as large.
    /// let g = SymmetricForm2 { xx: 1.0, xy: 0.5, yy: 2.0 };
    /// let pulled = g.pulled([Vec2::new(2.0, 0.0), Vec2::Y]);
    /// assert_eq!(pulled, SymmetricForm2 { xx: 4.0, xy: 1.0, yy: 2.0 });
    /// ```
    pub fn pulled(&self, columns: [Vec2; 2]) -> SymmetricForm2 {
        let [k0, k1] = columns;
        SymmetricForm2 {
            xx: self.between(k0, k0),
            xy: self.between(k0, k1),
            yy: self.between(k1, k1),
        }
    }

    /// The form times `factor`, entry by entry.
    pub fn scaled(&self, factor: f64) -> SymmetricForm2 {
        SymmetricForm2 {
            xx: self.xx * factor,
            xy: self.xy * factor,
            yy: self.yy * factor,
        }
    }

    /// The sum with `other`, entry by entry.
    pub fn plus(&self, other: &SymmetricForm2) -> SymmetricForm2 {
        SymmetricForm2 {
            xx: self.xx + other.xx,
            xy: self.xy + other.xy,
            yy: self.yy + other.yy,
        }
    }

    /// The form of the two vectors `a` and `b` (their Gram matrix): a·a, a·b and b·b, e.g. the first fundamental form
    /// of a surface from S_u and S_v, or JᵀJ of a map of the plane from its derivatives.
    pub fn gram<V: InnerProductSpace>(a: V, b: V) -> SymmetricForm2 {
        SymmetricForm2 {
            xx: a.dot(a),
            xy: a.dot(b),
            yy: b.dot(b),
        }
    }

    /// The square roots of the eigenvalues of this form against `other`, the larger first: √λ with det(self − λ·other)
    /// = 0. With `self` = JᵀJ of a map and `other` the metric of its domain, the principal stretches of the map: the
    /// largest and the smallest factor by which it changes a length.
    ///
    /// # Preconditions
    /// `other` is positive definite and `self` positive semidefinite.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::SymmetricForm2;
    ///
    /// // A map that doubles x and keeps y, against the identity: stretches 2 and 1.
    /// let map = SymmetricForm2 { xx: 4.0, xy: 0.0, yy: 1.0 };
    /// assert_eq!(map.stretches(&SymmetricForm2::IDENTITY), (2.0, 1.0));
    /// ```
    pub fn stretches(&self, other: &SymmetricForm2) -> (f64, f64) {
        // det(C − λ g) = det g · λ² − (g_xx C_yy + g_yy C_xx − 2 g_xy C_xy) · λ + det C.
        let det_g = other.xx * other.yy - other.xy * other.xy;
        assert!(
            compare_exact(det_g, 0.0, "a determinant, positive for a positive definite form") == Ordering::Greater,
            "the form stretches are taken against is positive definite, got {other:?}"
        );
        let b = other.xx * self.yy + other.yy * self.xx - 2.0 * other.xy * self.xy;
        let c = self.xx * self.yy - self.xy * self.xy;
        let (half, product) = (b / (2.0 * det_g), c / det_g);
        let spread = sqrt(larger_exact(
            half * half - product,
            0.0,
            "a discriminant of a symmetric pair, not negative but for rounding",
        ));
        let root = |lambda: f64| {
            sqrt(larger_exact(
                lambda,
                0.0,
                "an eigenvalue of a semidefinite pair, not negative",
            ))
        };
        (root(half + spread), root(half - spread))
    }
}

/// A metric of the plane at a point: the form g and its derivatives by x and by y there.
///
/// Invariant: `value` is positive definite. Established by whoever implements [`PlaneMetric`].
///
/// # Cost
/// 72 bytes, `Copy`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MetricForm {
    /// g at the point.
    pub value: SymmetricForm2,
    /// ∂g/∂x at the point.
    pub by_x: SymmetricForm2,
    /// ∂g/∂y at the point.
    pub by_y: SymmetricForm2,
}

impl MetricForm {
    /// The flat's own metric at every point: the identity, without change.
    pub const FLAT: MetricForm = MetricForm {
        value: SymmetricForm2::IDENTITY,
        by_x: SymmetricForm2::ZERO,
        by_y: SymmetricForm2::ZERO,
    };

    /// The derivative of g along the step `step`: ∂g/∂x·step.x + ∂g/∂y·step.y.
    pub fn along(&self, step: Vec2) -> SymmetricForm2 {
        self.by_x.scaled(step.x).plus(&self.by_y.scaled(step.y))
    }
}

/// A curve at one parameter as its length in a metric needs it: its point and its tangent, and their derivatives by
/// the `N` unknowns that define the curve (e.g. the coordinates of its points).
///
/// # Cost
/// 32 + 32·N bytes, `Copy`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CurveJet<const N: usize> {
    /// The point c(t).
    pub point: Vec2,
    /// The tangent c′(t).
    pub tangent: Vec2,
    /// ∂c/∂θ_k per unknown θ_k.
    pub point_by: [Vec2; N],
    /// ∂c′/∂θ_k per unknown θ_k.
    pub tangent_by: [Vec2; N],
}

/// A length in a metric with its derivatives by the `N` unknowns of what it measures.
///
/// # Cost
/// 8 + 8·N bytes, `Copy`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MeasuredLength<const N: usize> {
    /// The length.
    pub length: f64,
    /// ∂length/∂θ_k per unknown θ_k.
    pub gradient: [f64; N],
}

impl<const N: usize> Integrand for MeasuredLength<N> {
    const ZERO: MeasuredLength<N> = MeasuredLength {
        length: 0.0,
        gradient: [0.0; N],
    };

    fn plus(self, other: MeasuredLength<N>) -> MeasuredLength<N> {
        MeasuredLength {
            length: self.length + other.length,
            gradient: std::array::from_fn(|k| self.gradient[k] + other.gradient[k]),
        }
    }

    fn times(self, factor: f64) -> MeasuredLength<N> {
        MeasuredLength {
            length: self.length * factor,
            gradient: self.gradient.map(|g| g * factor),
        }
    }

    /// The worst of the length and its derivatives, so that the integration reaches its target in all of them.
    fn magnitude(self) -> f64 {
        max_abs(&[self.length, max_abs(&self.gradient)])
    }
}

/// A metric of the plane (module doc): a symmetric positive definite form at every point, with its derivatives. The
/// lengths it measures are those of [`MetricLength`], which every metric has.
pub trait PlaneMetric: fmt::Debug + Send + Sync {
    /// The form and its derivatives at `p`.
    ///
    /// # Preconditions
    /// `p` is finite.
    fn form(&self, p: Vec2) -> MetricForm;
}

/// The lengths a metric of the plane measures (module doc), for every [`PlaneMetric`], also one behind a pointer.
pub trait MetricLength: PlaneMetric {
    /// The length of the curve `jet` over [t0, t1] in this metric, with its derivatives by the unknowns of the curve
    /// (module doc).
    ///
    /// # Parameters
    /// - `jet`: the curve at a parameter, with the derivatives by its unknowns.
    /// - `t0`, `t1`: the range of the parameter.
    /// - `target`: the error the integration may leave, in the units of the length.
    ///
    /// # Returns
    /// The length and its derivatives. Where the tangent of the curve vanishes, its measure has no derivative; the
    /// integrand of the derivatives is taken as 0 there, the mean of the derivatives of the measure over all
    /// directions of the step.
    ///
    /// # Errors
    /// [`SolveError::NotConverged`] where the adaptive integration does not reach `target`
    /// ([`Quadrature::integrate`]).
    ///
    /// # Preconditions
    /// t0 ≤ t1, both finite; the curve is finite over the range.
    ///
    /// # Cost
    /// 15 evaluations of `jet` and of [`PlaneMetric::form`] per piece of the adaptive integration, one piece for a
    /// curve over which the metric changes slowly.
    fn length_of_curve<const N: usize>(
        &self,
        jet: impl Fn(f64) -> CurveJet<N>,
        t0: f64,
        t1: f64,
        target: impl Into<QuadratureTarget>,
    ) -> Result<MeasuredLength<N>, SolveError> {
        Quadrature::integrate(
            |t| {
                let c = jet(t);
                let form = self.form(c.point);
                let measure = sqrt(form.value.between(c.tangent, c.tangent));
                let vanishes = compare_exact(
                    measure,
                    0.0,
                    "the measure of a step in a positive definite form, 0 exactly for the zero step",
                )
                .is_eq();
                let gradient = std::array::from_fn(|k| {
                    if vanishes {
                        return 0.0;
                    }
                    let change = 2.0 * form.value.between(c.tangent, c.tangent_by[k])
                        + form.along(c.point_by[k]).between(c.tangent, c.tangent);
                    change / (2.0 * measure)
                });
                MeasuredLength {
                    length: measure,
                    gradient,
                }
            },
            t0,
            t1,
            target,
        )
    }

    /// The length of the segment from `a` to `b` in this metric, with its derivatives by (a.x, a.y, b.x, b.y)
    /// ([`MetricLength::length_of_curve`] of a + t·(b − a) over [0, 1]).
    ///
    /// # Errors
    /// As for [`MetricLength::length_of_curve`].
    ///
    /// # Preconditions
    /// `a` and `b` are finite.
    ///
    /// # Cost
    /// As for [`MetricLength::length_of_curve`].
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{FlatMetric, MetricLength};
    /// use pm_numerics::Vec2;
    ///
    /// let measured = FlatMetric.length_of_segment(Vec2::ZERO, Vec2::new(3.0, 4.0), 1e-12).expect("converges");
    /// assert!((measured.length - 5.0).abs() < 1e-12);
    /// // Moving b along the segment lengthens it at the rate 1.
    /// assert!((measured.gradient[2] * 0.6 + measured.gradient[3] * 0.8 - 1.0).abs() < 1e-12);
    /// ```
    fn length_of_segment(
        &self,
        a: Vec2,
        b: Vec2,
        target: impl Into<QuadratureTarget>,
    ) -> Result<MeasuredLength<SEGMENT_UNKNOWNS>, SolveError> {
        let d = b - a;
        let jet = |t: f64| CurveJet {
            point: a + d * t,
            tangent: d,
            point_by: [
                Vec2::new(1.0 - t, 0.0),
                Vec2::new(0.0, 1.0 - t),
                Vec2::new(t, 0.0),
                Vec2::new(0.0, t),
            ],
            tangent_by: [-Vec2::X, -Vec2::Y, Vec2::X, Vec2::Y],
        };
        self.length_of_curve(jet, 0.0, 1.0, target)
    }
}

impl<M: PlaneMetric + ?Sized> MetricLength for M {}

/// The number of unknowns of a segment: the two coordinates of each end, (a.x, a.y, b.x, b.y).
pub const SEGMENT_UNKNOWNS: usize = 4;

/// The flat's own metric: the identity everywhere, which measures the lengths of the plane.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct FlatMetric;

impl PlaneMetric for FlatMetric {
    fn form(&self, _p: Vec2) -> MetricForm {
        MetricForm::FLAT
    }
}

#[cfg(test)]
mod tests {
    use std::f64::consts::{FRAC_PI_2, PI};

    use pm_numerics::{cos, sin};

    use super::*;

    const TARGET: f64 = 1e-12;

    /// The metric λ(p)²·I with λ = 1 + x/4 + y²/8: conformal, so that a step is λ times as long as in the plane,
    /// and changing over the plane, so that its derivatives matter.
    #[derive(Debug)]
    struct Stretched;

    impl Stretched {
        fn scale(p: Vec2) -> (f64, Vec2) {
            (1.0 + p.x / 4.0 + p.y * p.y / 8.0, Vec2::new(0.25, p.y / 4.0))
        }
    }

    impl PlaneMetric for Stretched {
        fn form(&self, p: Vec2) -> MetricForm {
            let (lambda, by) = Stretched::scale(p);
            MetricForm {
                value: SymmetricForm2::IDENTITY.scaled(lambda * lambda),
                by_x: SymmetricForm2::IDENTITY.scaled(2.0 * lambda * by.x),
                by_y: SymmetricForm2::IDENTITY.scaled(2.0 * lambda * by.y),
            }
        }
    }

    /// An arc about `center` of radius `radius` from the angle `from` over `sweep`, with the unknowns (centre x, centre
    /// y, radius): c(t) = centre + r·(cos θ, sin θ), θ = from + t·sweep, t in [0, 1].
    fn arc(center: Vec2, radius: f64, from: f64, sweep: f64) -> impl Fn(f64) -> CurveJet<3> {
        move |t| {
            let theta = from + t * sweep;
            let (c, s) = (cos(theta), sin(theta));
            CurveJet {
                point: center + Vec2::new(c, s) * radius,
                tangent: Vec2::new(-s, c) * (radius * sweep),
                point_by: [Vec2::X, Vec2::Y, Vec2::new(c, s)],
                tangent_by: [Vec2::ZERO, Vec2::ZERO, Vec2::new(-s, c) * sweep],
            }
        }
    }

    #[test]
    fn the_flat_metric_measures_the_lengths_of_the_plane() {
        let (a, b) = (Vec2::new(1.0, -2.0), Vec2::new(4.0, 2.0));
        let segment = FlatMetric.length_of_segment(a, b, TARGET).expect("converges");
        assert!((segment.length - 5.0).abs() < 1e-12);
        // The planar formula: ∂|b − a|/∂a = −(b − a)/|b − a|, ∂/∂b the opposite.
        let unit = (b - a) * (1.0 / 5.0);
        let expected = [-unit.x, -unit.y, unit.x, unit.y];
        for (got, want) in segment.gradient.iter().zip(expected) {
            assert!((got - want).abs() < 1e-12, "{:?}", segment.gradient);
        }
        // An arc: r·sweep, by the radius the sweep, by the centre nothing.
        let measured = FlatMetric
            .length_of_curve(arc(Vec2::new(2.0, 1.0), 3.0, 0.3, 2.0), 0.0, 1.0, TARGET)
            .expect("converges");
        assert!((measured.length - 6.0).abs() < 1e-12);
        assert!(measured.gradient[0].abs() < 1e-12 && measured.gradient[1].abs() < 1e-12);
        assert!((measured.gradient[2] - 2.0).abs() < 1e-12);
    }

    #[test]
    fn a_conformal_metric_lengthens_by_its_scale() {
        // Along y = 0 from x = 0 to x = 4, λ = 1 + x/4: the length is ∫ (1 + x/4) dx = 4 + 2 = 6.
        let segment = Stretched
            .length_of_segment(Vec2::ZERO, Vec2::new(4.0, 0.0), TARGET)
            .expect("converges");
        assert!((segment.length - 6.0).abs() < 1e-12);
        // A quarter of the circle of radius 2 about the origin: ∫ (1 + cos θ / 2 + sin² θ / 2)·2 dθ over [0, π/2]
        // = π + 2·(1/2) + (π/4)·(1/2)·2 = π + 1 + π/4.
        let quarter = Stretched
            .length_of_curve(arc(Vec2::ZERO, 2.0, 0.0, FRAC_PI_2), 0.0, 1.0, TARGET)
            .expect("converges");
        assert!(
            (quarter.length - (PI + 1.0 + PI / 4.0)).abs() < 1e-10,
            "{}",
            quarter.length
        );
    }

    #[test]
    fn the_derivatives_are_those_of_the_length() {
        // Against central difference quotients of the length, for a segment and an arc in a metric that changes.
        let step = 1e-6;
        let (a, b) = (Vec2::new(0.5, -1.0), Vec2::new(3.0, 2.0));
        let measured = Stretched.length_of_segment(a, b, TARGET).expect("converges");
        let ends = [a.x, a.y, b.x, b.y];
        for k in 0..SEGMENT_UNKNOWNS {
            let at = |delta: f64| {
                let mut e = ends;
                e[k] += delta;
                Stretched
                    .length_of_segment(Vec2::new(e[0], e[1]), Vec2::new(e[2], e[3]), TARGET)
                    .expect("converges")
                    .length
            };
            let quotient = (at(step) - at(-step)) / (2.0 * step);
            assert!(
                (measured.gradient[k] - quotient).abs() < 1e-7,
                "{k}: {measured:?} against {quotient}"
            );
        }
        let (center, radius) = (Vec2::new(1.0, 0.5), 2.0);
        let measured = Stretched
            .length_of_curve(arc(center, radius, 0.2, 1.5), 0.0, 1.0, TARGET)
            .expect("converges");
        let unknowns = [center.x, center.y, radius];
        for k in 0..3 {
            let at = |delta: f64| {
                let mut u = unknowns;
                u[k] += delta;
                Stretched
                    .length_of_curve(arc(Vec2::new(u[0], u[1]), u[2], 0.2, 1.5), 0.0, 1.0, TARGET)
                    .expect("converges")
                    .length
            };
            let quotient = (at(step) - at(-step)) / (2.0 * step);
            assert!(
                (measured.gradient[k] - quotient).abs() < 1e-7,
                "{k}: {measured:?} against {quotient}"
            );
        }
    }

    #[test]
    fn a_segment_of_no_length_has_no_derivative_and_measures_zero() {
        let p = Vec2::new(1.0, 2.0);
        let measured = Stretched.length_of_segment(p, p, TARGET).expect("converges");
        assert_eq!(measured.length, 0.0);
        assert_eq!(measured.gradient, [0.0; SEGMENT_UNKNOWNS]);
    }

    #[test]
    fn a_form_scales_adds_and_changes_along_a_step() {
        let g = SymmetricForm2 {
            xx: 4.0,
            xy: 1.0,
            yy: 9.0,
        };
        assert_eq!(
            g.scaled(2.0).plus(&SymmetricForm2::IDENTITY),
            SymmetricForm2 {
                xx: 9.0,
                xy: 2.0,
                yy: 19.0
            }
        );
        assert_eq!(
            g.between(Vec2::new(1.0, 2.0), Vec2::new(3.0, -1.0)),
            4.0 * 3.0 - 1.0 + 6.0 - 18.0
        );
        let form = MetricForm {
            value: SymmetricForm2::IDENTITY,
            by_x: g,
            by_y: SymmetricForm2::IDENTITY,
        };
        assert_eq!(
            form.along(Vec2::new(0.5, 2.0)),
            SymmetricForm2 {
                xx: 4.0,
                xy: 0.5,
                yy: 6.5
            }
        );
        assert_eq!(MetricForm::FLAT.along(Vec2::new(3.0, 4.0)), SymmetricForm2::ZERO);
    }

    #[test]
    fn the_sizes_of_the_forms_and_the_jets() {
        // The bytes the costs of the types name (64-bit targets). A tripwire for the costs in the doc comments.
        assert_eq!(
            (
                size_of::<SymmetricForm2>(),
                size_of::<MetricForm>(),
                size_of::<CurveJet<SEGMENT_UNKNOWNS>>(),
                size_of::<MeasuredLength<SEGMENT_UNKNOWNS>>()
            ),
            (24, 72, 32 + 32 * SEGMENT_UNKNOWNS, 8 + 8 * SEGMENT_UNKNOWNS)
        );
    }

    #[test]
    fn the_stretches_against_a_form_are_those_of_the_map_in_its_metric() {
        // A map of the plane with the singular values 3 and 0.5, against the identity.
        let (c, s) = (0.6, 0.8);
        let rotate = |v: Vec2| Vec2::new(c * v.x - s * v.y, s * v.x + c * v.y);
        let (ju, jv) = (rotate(Vec2::new(3.0, 0.0)), rotate(Vec2::new(0.0, 0.5)));
        let (a, b) = SymmetricForm2::gram(ju, jv).stretches(&SymmetricForm2::IDENTITY);
        assert!((a - 3.0).abs() < 1e-12 && (b - 0.5).abs() < 1e-12, "{a} {b}");
        // Against a metric g = Lᵀ L the stretches are those of J L⁻¹: here the metric of a scaled and sheared plane.
        let l = [[2.0, 0.5], [0.0, 1.5]];
        let g = SymmetricForm2 {
            xx: l[0][0] * l[0][0],
            xy: l[0][0] * l[0][1],
            yy: l[0][1] * l[0][1] + l[1][1] * l[1][1],
        };
        // J = (the map of singular values 3 and 0.5) · L, so that J L⁻¹ has them.
        let column = |k: usize| {
            let (x, y) = (Vec2::new(3.0 * c, 3.0 * s), Vec2::new(-0.5 * s, 0.5 * c));
            x * l[0][k] + y * l[1][k]
        };
        let (a, b) = SymmetricForm2::gram(column(0), column(1)).stretches(&g);
        assert!((a - 3.0).abs() < 1e-12 && (b - 0.5).abs() < 1e-12, "{a} {b}");
        // A map that keeps every length.
        let (a, b) = g.stretches(&g);
        assert!((a - 1.0).abs() < 1e-14 && (b - 1.0).abs() < 1e-14);
    }
}
