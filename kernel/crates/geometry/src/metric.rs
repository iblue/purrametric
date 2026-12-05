//! Lengths in a metric of the plane: a field of symmetric positive definite forms g(p) that measures a step d at the
//! point p as √(dᵀ·g(p)·d), as a Surface Sketch measures lengths on its Faces in the coordinates of its flat.
//!
//! **The length of a curve** c over [t0, t1] is ∫ √(c′ᵀ·g(c)·c′) dt. Its derivative by an unknown θ that defines the
//! curve is the integral of (2·c′ᵀ·g·∂c′/∂θ + c′ᵀ·(∂g/∂x·∂c_x/∂θ + ∂g/∂y·∂c_y/∂θ)·c′) / (2·√(c′ᵀ·g·c′)), taken over
//! the same pieces as the length, so that a solver gets the length and its gradient from one integration. A segment
//! is the curve a + t·(b − a) over [0, 1] with the coordinates of its ends as unknowns.
//!
//! **The signed length of a segment** along a direction u is the integral of ⟨c′, u⟩_g / |u|_g: ± its length where it
//! runs along u, and smooth where its ends meet, where the length has no derivative; for a length that keeps a side.
//!
//! **The flat's own metric** ([`FlatMetric`]) is the identity everywhere: its lengths are those of the plane. On Faces
//! that unroll without strain the metric of the sketch is that one, so that its lengths are the special case of the
//! general integral, and the planar formulas give them.

use std::cmp::Ordering;
use std::fmt;

use pm_numerics::{
    InnerProductSpace, Integrand, Quadrature, QuadratureTarget, SolveError, Vec2, compare_exact, larger_exact, sin_cos,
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

impl CurveJet<SEGMENT_UNKNOWNS> {
    /// The segment a + t·(b − a) at `t`, with the coordinates of its ends (a.x, a.y, b.x, b.y) as its unknowns.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::CurveJet;
    /// use pm_numerics::Vec2;
    ///
    /// let jet = CurveJet::segment(Vec2::ZERO, Vec2::new(4.0, 2.0), 0.25);
    /// assert_eq!((jet.point, jet.tangent), (Vec2::new(1.0, 0.5), Vec2::new(4.0, 2.0)));
    /// // Moving b.x moves the point at t = 1/4 by a quarter of it.
    /// assert_eq!(jet.point_by[2], Vec2::new(0.25, 0.0));
    /// ```
    pub fn segment(a: Vec2, b: Vec2, t: f64) -> CurveJet<SEGMENT_UNKNOWNS> {
        let d = b - a;
        CurveJet {
            point: a + d * t,
            tangent: d,
            point_by: [
                Vec2::new(1.0 - t, 0.0),
                Vec2::new(0.0, 1.0 - t),
                Vec2::new(t, 0.0),
                Vec2::new(0.0, t),
            ],
            tangent_by: [-Vec2::X, -Vec2::Y, Vec2::X, Vec2::Y],
        }
    }
}

impl CurveJet<ARC_UNKNOWNS> {
    /// The arc about `center` that starts at `center + start` and turns by `sweep` (counterclockwise where positive),
    /// at `t` in [0, 1]: c(t) = center + R(t·sweep)·start for the rotation R, with (center.x, center.y, start.x,
    /// start.y, sweep) as its unknowns. A circle of radius r is the arc with `start` (r, 0) and `sweep` 2π.
    ///
    /// With J the rotation by a quarter turn, c′ = sweep·J·R·start, ∂c/∂sweep = t·J·R·start and ∂c′/∂sweep =
    /// J·R·start − t·sweep·R·start.
    ///
    /// # Examples
    /// ```
    /// use std::f64::consts::PI;
    ///
    /// use pm_geometry::CurveJet;
    /// use pm_numerics::Vec2;
    ///
    /// // A half turn of radius 2 about (1, 0), from (3, 0): at its middle (1, 2), running in −x at the speed 2π.
    /// let jet = CurveJet::arc(Vec2::new(1.0, 0.0), Vec2::new(2.0, 0.0), PI, 0.5);
    /// assert!((jet.point - Vec2::new(1.0, 2.0)).length() < 1e-12);
    /// assert!((jet.tangent - Vec2::new(-2.0 * PI, 0.0)).length() < 1e-12);
    /// ```
    pub fn arc(center: Vec2, start: Vec2, sweep: f64, t: f64) -> CurveJet<ARC_UNKNOWNS> {
        let (s, c) = sin_cos(t * sweep);
        let rotated = |v: Vec2| Vec2::new(c * v.x - s * v.y, s * v.x + c * v.y);
        let (r, rx, ry) = (rotated(start), rotated(Vec2::X), rotated(Vec2::Y));
        CurveJet {
            point: center + r,
            tangent: r.perpendicular() * sweep,
            point_by: [Vec2::X, Vec2::Y, rx, ry, r.perpendicular() * t],
            tangent_by: [
                Vec2::ZERO,
                Vec2::ZERO,
                rx.perpendicular() * sweep,
                ry.perpendicular() * sweep,
                r.perpendicular() - r * (t * sweep),
            ],
        }
    }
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

    /// The length: the integration reaches its target in the length, which a solver holds to its resolution. The
    /// derivatives, which only steer its steps, come from the same pieces: as accurate where the metric is smooth,
    /// and as far as the pieces resolve them where its derivatives jump (at the lines of the grid of a map that is C¹
    /// only), which would otherwise cut the pieces down to the target there at many times the cost.
    fn magnitude(self) -> f64 {
        self.length.abs()
    }
}

/// A metric of the plane (module doc): a symmetric positive definite form at every point, with its derivatives. The
/// lengths it measures are those of [`MetricLength`], which every metric has.
///
/// Invariant: the form and its derivatives are finite at every finite point, the form is positive definite there and
/// bounded with its derivatives over every bounded region, and it is continuous but for jumps across finitely many
/// curves; so the adaptive integration of a length reaches every target above the rounding of the length. Established
/// by the implementor.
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
        self.length_of_curve(|t| CurveJet::segment(a, b, t), 0.0, 1.0, target)
    }

    /// The length of the segment from `a` to `b` that runs along the direction `along`, signed: positive where b − a
    /// points along `along`, negative where against it; with its derivatives by (a.x, a.y, b.x, b.y), `along` held.
    ///
    /// It is the integral over the segment c(t) = a + t·(b − a), t in [0, 1], of the component of the step along
    /// `along` in this metric, ⟨b − a, u⟩_g / |u|_g with u = `along` and g at c(t). For b − a = s·u that is s·|u|_g,
    /// so the integral is ±[`MetricLength::length_of_segment`], and unlike the length it is smooth where the ends
    /// meet: its derivative there is that of the length from the side of `along`. Where the segment runs along
    /// `along` its derivatives are also those of the signed length when `along` turns with the ends, because turning
    /// u changes the integrand only to second order. For a segment across `along` it is the extent of its steps along
    /// `along` in this metric, not its length.
    ///
    /// # Parameters
    /// - `a`, `b`: the ends of the segment.
    /// - `along`: the direction the segment runs along, of any length; of no length it has no extent, and the
    ///   integral is 0 without derivatives.
    /// - `target`: the error the integration may leave, in the units of the length.
    ///
    /// # Errors
    /// As for [`MetricLength::length_of_curve`].
    ///
    /// # Preconditions
    /// `a`, `b` and `along` are finite.
    ///
    /// # Cost
    /// As for [`MetricLength::length_of_curve`].
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{FlatMetric, MetricLength};
    /// use pm_numerics::Vec2;
    ///
    /// // In the flat: the extent along the direction, negative against it.
    /// let measured = FlatMetric
    ///     .signed_length_of_segment(Vec2::new(5.0, 1.0), Vec2::new(2.0, 1.0), Vec2::X, 1e-12)
    ///     .expect("converges");
    /// assert!((measured.length + 3.0).abs() < 1e-12);
    /// // Where the ends meet, moving b along x lengthens it at the rate 1.
    /// let met = FlatMetric.signed_length_of_segment(Vec2::X, Vec2::X, Vec2::X, 1e-12).expect("converges");
    /// assert!((met.gradient[2] - 1.0).abs() < 1e-12);
    /// ```
    fn signed_length_of_segment(
        &self,
        a: Vec2,
        b: Vec2,
        along: Vec2,
        target: impl Into<QuadratureTarget>,
    ) -> Result<MeasuredLength<SEGMENT_UNKNOWNS>, SolveError> {
        Quadrature::integrate(
            |t| {
                let c = CurveJet::segment(a, b, t);
                let form = self.form(c.point);
                // w = |u|_g, and the integrand P / w with P = ⟨c′, u⟩_g. By an unknown θ: (∂P/∂θ) / w − P·∂(w²)/∂θ
                // / (2·w³), where g changes with the point and c′ with θ.
                let w = sqrt(form.value.between(along, along));
                let no_extent = compare_exact(
                    w,
                    0.0,
                    "the measure of a direction in a positive definite form, 0 exactly for the zero direction",
                )
                .is_eq();
                if no_extent {
                    return MeasuredLength::ZERO;
                }
                let p = form.value.between(c.tangent, along);
                let gradient = std::array::from_fn(|k| {
                    let change = form.along(c.point_by[k]);
                    let dp = form.value.between(c.tangent_by[k], along) + change.between(c.tangent, along);
                    dp / w - p * change.between(along, along) / (2.0 * w * w * w)
                });
                MeasuredLength {
                    length: p / w,
                    gradient,
                }
            },
            0.0,
            1.0,
            target,
        )
    }
}

impl<M: PlaneMetric + ?Sized> MetricLength for M {}

/// The number of unknowns of a segment: the two coordinates of each end, (a.x, a.y, b.x, b.y).
pub const SEGMENT_UNKNOWNS: usize = 4;

/// The number of unknowns of an arc ([`CurveJet::arc`]): the two coordinates of its centre and of its start relative
/// to the centre, and the angle it turns by, (center.x, center.y, start.x, start.y, sweep).
pub const ARC_UNKNOWNS: usize = 5;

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
    fn the_signed_length_is_the_length_with_its_side_and_smooth_where_the_ends_meet() {
        let (a, u) = (Vec2::new(0.5, -1.0), Vec2::new(0.6, 0.8));
        let b = a + u * 3.0;
        let length = Stretched.length_of_segment(a, b, TARGET).expect("converges");
        for (along, side) in [(u, 1.0), (u * -2.5, -1.0)] {
            let signed = Stretched
                .signed_length_of_segment(a, b, along, TARGET)
                .expect("converges");
            assert!((signed.length - side * length.length).abs() < 1e-11, "{signed:?}");
            for k in 0..SEGMENT_UNKNOWNS {
                assert!(
                    (signed.gradient[k] - side * length.gradient[k]).abs() < 1e-11,
                    "{k}: {signed:?} against {length:?}"
                );
            }
        }
        // Where the ends meet: 0, and moving b along u lengthens it at |u|_g / |u| per unit, from either side.
        let met = Stretched.signed_length_of_segment(a, a, u, TARGET).expect("converges");
        assert_eq!(met.length, 0.0);
        let rate = sqrt(Stretched.form(a).value.between(u, u));
        let along_b = met.gradient[2] * u.x + met.gradient[3] * u.y;
        assert!((along_b - rate).abs() < 1e-12, "{met:?}");
        let along_a = met.gradient[0] * u.x + met.gradient[1] * u.y;
        assert!((along_a + rate).abs() < 1e-12, "{met:?}");
        // In the flat: the extent along the direction, with any length of the direction.
        let flat = FlatMetric
            .signed_length_of_segment(Vec2::new(1.0, 2.0), Vec2::new(4.0, -2.0), Vec2::new(0.0, -3.0), TARGET)
            .expect("converges");
        assert!((flat.length - 4.0).abs() < 1e-12);
        for (got, want) in flat.gradient.iter().zip([0.0, 1.0, 0.0, -1.0]) {
            assert!((got - want).abs() < 1e-12, "{flat:?}");
        }
        // A direction of no length has no extent.
        let none = Stretched
            .signed_length_of_segment(a, b, Vec2::ZERO, TARGET)
            .expect("converges");
        assert_eq!((none.length, none.gradient), (0.0, [0.0; SEGMENT_UNKNOWNS]));
    }

    #[test]
    fn the_derivatives_of_the_signed_length_are_those_of_the_integral() {
        // Against central difference quotients, for a segment across the direction and for one whose ends meet.
        let step = 1e-6;
        let along = Vec2::new(1.0, 0.5);
        for (a, b) in [
            (Vec2::new(0.5, -1.0), Vec2::new(3.0, 2.0)),
            (Vec2::new(1.0, 1.0), Vec2::new(1.0, 1.0)),
        ] {
            let measured = Stretched
                .signed_length_of_segment(a, b, along, TARGET)
                .expect("converges");
            let ends = [a.x, a.y, b.x, b.y];
            for k in 0..SEGMENT_UNKNOWNS {
                let at = |delta: f64| {
                    let mut e = ends;
                    e[k] += delta;
                    Stretched
                        .signed_length_of_segment(Vec2::new(e[0], e[1]), Vec2::new(e[2], e[3]), along, TARGET)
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
    }

    #[test]
    fn the_jet_of_an_arc_is_the_arc_with_its_derivatives() {
        let step = 1e-6;
        let unknowns = [1.0, -0.5, 2.0, 1.0, 2.5];
        let jet = |u: [f64; ARC_UNKNOWNS], t: f64| CurveJet::arc(Vec2::new(u[0], u[1]), Vec2::new(u[2], u[3]), u[4], t);
        let close = |a: Vec2, b: Vec2| (a - b).length() < 1e-8;
        for t in [0.0, 0.3, 1.0] {
            let at = jet(unknowns, t);
            // The tangent is the derivative of the point by t.
            let by_t = (jet(unknowns, t + step).point - jet(unknowns, t - step).point) * (1.0 / (2.0 * step));
            assert!(close(at.tangent, by_t), "{t}: {at:?}");
            for k in 0..ARC_UNKNOWNS {
                let shifted = |delta: f64| {
                    let mut u = unknowns;
                    u[k] += delta;
                    jet(u, t)
                };
                let (plus, minus) = (shifted(step), shifted(-step));
                let quotient = |p: Vec2, m: Vec2| (p - m) * (1.0 / (2.0 * step));
                assert!(close(at.point_by[k], quotient(plus.point, minus.point)), "{t} {k}");
                assert!(
                    close(at.tangent_by[k], quotient(plus.tangent, minus.tangent)),
                    "{t} {k}"
                );
            }
        }
        // It starts at centre + start and ends turned by the sweep; in the flat it is |start| · |sweep| long, and a
        // circle of radius 3 is 6π long.
        let start = jet(unknowns, 0.0).point;
        assert!(close(start, Vec2::new(3.0, 0.5)));
        let measured = FlatMetric
            .length_of_curve(|t| jet(unknowns, t), 0.0, 1.0, TARGET)
            .expect("converges");
        assert!((measured.length - sqrt(5.0) * 2.5).abs() < 1e-12);
        let circle = FlatMetric
            .length_of_curve(
                |t| CurveJet::arc(Vec2::ZERO, Vec2::new(3.0, 0.0), 2.0 * PI, t),
                0.0,
                1.0,
                TARGET,
            )
            .expect("converges");
        assert!((circle.length - 6.0 * PI).abs() < 1e-12);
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
