//! Bounds for the differential geometry of two Surfaces along corresponding PCurves.
//! Each second fundamental form acts on the orthogonal projection of a spatial vector
//! onto its tangent plane. This gives both forms the same arguments in world coordinates.

use super::SurfaceCurve;
use crate::approximation::composed_rates;
use crate::{NormalSide, PCurveEval, SurfaceEval};
use pm_numerics::{ContactBudget, Jet, Jet3, LowerBound, Range, UpperBound, Vec3, largest_exact};

/// An interval where a Curve and its PCurve image have not been proved to agree.
///
/// Invariant: the check of the two Curves records the same parameter interval and tolerance
/// for the point measurement and the bound. Only a measured excess proves disagreement.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct UnverifiedInterval {
    /// The remaining parameter interval.
    pub range: Range,
    /// The Curve point at the middle of the interval.
    pub point: Vec3,
    /// Separation at the middle of the interval.
    pub measured: f64,
    /// Bound over the interval, empty where derivative bounds were unavailable.
    pub upper: Option<f64>,
    /// Required agreement at corresponding parameters.
    pub tolerance: f64,
}

/// A remaining obligation on two corresponding Surface Curves. The bounds
/// are those on the first unverified interval. A loose bound alone does
/// not establish disagreement.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum UnverifiedContact {
    /// The two positions could not be proved close enough.
    Position(UnverifiedInterval),
    /// The requested differential agreement could not be proved.
    Differential {
        /// Interval that still needs a proof.
        range: Range,
        /// Available bounds. Empty if derivatives or regularity could not be enclosed.
        bounds: Option<ContactBounds>,
        /// Allowances of the original span, including its unchanged lever.
        budget: ContactBudget,
    },
}

/// Bounds at corresponding parameters, in world coordinates. The two
/// unit normals have the orientations requested by the caller. No agreement
/// of positions is implied. Established by [`SurfaceCurve::contact_bounds`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ContactBounds {
    /// Length of the normal difference. Bounds the sine of the angle and
    /// distinguishes opposite normals from coincident ones.
    pub normal: UpperBound,
    /// Operator norm of the difference of the two second fundamental forms,
    /// extended by zero on their respective normals. In inverse length.
    pub curvature: UpperBound,
    /// Lower bound on the normal difference throughout the interval.
    pub least_normal: LowerBound,
    /// Lower bound on the operator norm. A unit coordinate vector
    /// maps to one column, so the norm is at least each column norm.
    pub least_curvature: LowerBound,
}

/// Normal and columns of the extended second form. The zeroth entry is
/// the value, higher entries are rates along the PCurve. Constructed only
/// where the area of the parameter basis is bounded away from zero.
pub(crate) struct Form<const N: usize> {
    pub(crate) normal: Jet3<Range, N>,
    pub(crate) columns: [Jet3<Range, N>; 3],
}

impl<const N: usize> Form<N> {
    /// With unit normal n, a = S_u and b = S_v the reciprocal basis is
    /// b × n and n × a divided by the oriented area. Its two vectors give
    /// the parameter components of the tangent projection by dot products.
    pub(crate) fn from_partials([a, b, aa, ab, bb]: [Jet3<Range, N>; 5], side: NormalSide) -> Option<Self> {
        let area = a.cross(b);
        let inverse = area.reciprocal_length()?;
        let unit = area.times(inverse);
        let normal = unit.times(Jet::constant(Range::point(side.sign())));
        let u = b.cross(unit).times(inverse);
        let v = unit.cross(a).times(inverse);
        let (l, m, n) = (normal.dot(aa), normal.dot(ab), normal.dot(bb));
        let su = u.times(l).plus(v.times(m));
        let sv = u.times(m).plus(v.times(n));
        let columns = std::array::from_fn(|i| su.times(u.coordinate(i)).plus(sv.times(v.coordinate(i))));
        Some(Self { normal, columns })
    }
}

/// A Surface partial along one PCurve. Both jets enclose the value and rate,
/// at the middle and on the whole interval respectively. Set by [`SurfaceCurve::contact`].
#[derive(Clone, Copy)]
struct Partial {
    middle: Jet3<Range, 2>,
    whole: Jet3<Range, 2>,
}

/// The forms and the unnormalized area vector at corresponding parameters.
/// [`SurfaceCurve::contact`] supplies one more derivative for the area, which
/// uses only the first partials. The requested orientation is in the forms.
struct Contact {
    middle: Form<1>,
    whole: Form<2>,
    area_at_middle: Jet3<Range, 2>,
    area_over_interval: Jet3<Range, 3>,
}

impl Contact {
    /// For unit normals n and m and area vectors A and B,
    /// |n − m| |n + m| = 2 |A × B| / (|A| |B|). Enclose A × B
    /// by its linear term at the middle and its second derivative
    /// on the interval. This keeps changes of scale along a tangent
    /// out of the first-order error in the angle.
    ///
    /// # Preconditions
    /// Both contacts refer to the same parameter interval with half-width
    /// bounded by `reach`. Returns infinity for an unresolved denominator,
    /// including opposite normals.
    fn normal_difference(&self, other: &Self, reach: UpperBound) -> UpperBound {
        let middle = self.area_at_middle.cross(other.area_at_middle);
        let whole = self.area_over_interval.cross(other.area_over_interval);
        let value = middle.ranges(0);
        let rate = middle.ranges(1);
        let acceleration = whole.ranges(2);
        let step = Range::around(0.0, reach.value());
        let quadratic = Range::new(0.0, (reach * reach).value()).scaled(0.5);
        let cross: [Range; 3] = std::array::from_fn(|i| {
            value[i]
                .plus(step.times(rate[i]))
                .plus(quadratic.times(acceleration[i]))
        });
        let sum = self.whole.normal.plus(other.whole.normal);
        let divisor = LowerBound::length_over(self.area_over_interval.ranges(0))
            .times(LowerBound::length_over(other.area_over_interval.ranges(0)))
            .times(LowerBound::length_over(sum.ranges(0)));
        UpperBound::length_over(cross).scaled(2.0).over(divisor)
    }
}

impl SurfaceCurve {
    /// Upper bounds for the lengths of the two Surface tangents
    /// scaled by parameter increments, evaluated along this PCurve.
    ///
    /// # Parameters
    /// - `interval` is the part of the PCurve on which the tangents are taken.
    /// - `steps` bounds the absolute increments in u and v, respectively.
    ///
    /// # Returns
    /// Bounds on the scaled partials along the boundary. An integral of
    /// speed over a different path requires bounds over that path.
    ///
    /// # Preconditions
    /// The PCurve is defined on the ordered interval.
    ///
    /// # Errors
    /// Returns `None` if no enclosing region or derivative bounds are available.
    ///
    /// # Cost
    /// One [`Self::bounds_region`] and one [`SurfaceEval::derivative_bounds`].
    ///
    /// # Examples
    /// ```
    /// # use pm_geometry::SurfaceCurve;
    /// # use pm_numerics::{Range, UpperBound};
    /// # fn lengths(boundary: &SurfaceCurve, span: Range) {
    /// let steps = [span.reach_from(span.lo()), UpperBound::new(1.0)];
    /// let lengths = boundary.tangent_lengths(span, steps).unwrap();
    /// assert!(lengths[0].is_finite());
    /// # }
    /// ```
    pub fn tangent_lengths(&self, interval: Range, steps: [UpperBound; 2]) -> Option<[UpperBound; 2]> {
        let region = self.bounds_region(interval.lo(), interval.hi()).ok()?;
        let speed = self.surface().derivative_bounds(region)?;
        Some([UpperBound::new(speed.x) * steps[0], UpperBound::new(speed.y) * steps[1]])
    }

    /// Bounds the oriented normal and curvature mismatches with `other` over
    /// the parameter interval. The first Surface uses its own normal, the
    /// second its normal with the sign of `side`. Includes the mixed curvature
    /// and the conditioning of both parameter bases. Evaluate position separately.
    ///
    /// The upper bound on the normal difference uses both the oriented
    /// unit normals and the cross product of the area vectors. The direct
    /// difference also bounds the mismatch from below near opposite normals.
    ///
    /// The point derivatives at the middle station are taken as given. The
    /// enclosures of their variation and the arithmetic on them round outwards.
    ///
    /// # Parameters
    /// - `other` is the corresponding Curve on the second Surface.
    /// - `side` orients the normal of the second Surface.
    /// - `interval` specifies the common range of the two PCurves.
    ///
    /// # Returns
    /// Upper and lower bounds on the normal and curvature differences, when resolved.
    ///
    /// # Preconditions
    /// Both PCurves cover the finite interval in the same parameter and lie in
    /// their Surface domains. Both Surfaces are C2 over the respective regions,
    /// both PCurves C1. At a boundary take derivatives from the retained span.
    ///
    /// # Errors
    /// Returns `None` if derivative bounds or a regular parameter basis cannot
    /// be established on either side. Narrower intervals can give tighter bounds.
    ///
    /// # Cost
    /// Two derivative evaluations through order three and bounds on the parts
    /// crossed on both Surfaces and PCurves, plus constant work and storage.
    ///
    /// # Examples
    /// ```
    /// # use pm_geometry::{Frame, Plane, Surface};
    /// # use pm_numerics::Vec3;
    /// # let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("perpendicular axes");
    /// let plane = Surface::Plane(Plane::new(frame));
    /// # use pm_geometry::{Line2, PCurve, SurfaceCurve};
    /// # use pm_numerics::Vec2;
    /// let path = PCurve::Line2(Line2::new(Vec2::Y, Vec2::X));
    /// let image = SurfaceCurve::new(plane, path);
    /// use pm_geometry::NormalSide;
    /// use pm_numerics::Range;
    ///
    /// let span = Range::new(0.0, 1.0);
    /// let bounds = image.contact_bounds(&image, NormalSide::Negative, span).expect("regular");
    /// // Opposite unit normals differ by two, even at identical positions.
    /// assert!(bounds.least_normal.value() > 1.0 && bounds.normal.value() >= 2.0);
    /// ```
    pub fn contact_bounds(&self, other: &Self, side: NormalSide, interval: Range) -> Option<ContactBounds> {
        let t = interval.middle();
        let reach = interval.reach_from(t);
        let a = self.contact(interval, NormalSide::Positive)?;
        let b = other.contact(interval, side)?;
        let bound = |mid: Jet3<Range, 1>, over: Jet3<Range, 2>| {
            let value = mid.ranges(0);
            let slope = over.ranges(1);
            let step = Range::around(0.0, reach.value());
            std::array::from_fn(|i| value[i].plus(step.times(slope[i])))
        };
        let normal = bound(
            a.middle.normal.minus(b.middle.normal),
            a.whole.normal.minus(b.whole.normal),
        );
        let form = std::array::from_fn(|j| {
            bound(
                a.middle.columns[j].minus(b.middle.columns[j]),
                a.whole.columns[j].minus(b.whole.columns[j]),
            )
        });
        Some(ContactBounds {
            normal: UpperBound::length_over(normal).smaller(a.normal_difference(&b, reach)),
            curvature: UpperBound::matrix_norm_over(form),
            least_normal: LowerBound::length_over(normal),
            least_curvature: LowerBound::new(largest_exact(
                form.map(|column| LowerBound::length_over(column).value()),
                0.0,
                "the strongest lower bound on the operator norm, equal bounds are interchangeable",
            )),
        })
    }

    /// Enclose each partial along the PCurve by the mean value theorem,
    /// and its rate by the same theorem one order higher. The tangent
    /// partials are C1 with Lipschitz first derivatives. Their bounded
    /// second derivatives suffice for the Taylor remainder across joins.
    fn contact(&self, interval: Range, side: NormalSide) -> Option<Contact> {
        let (a, b) = interval.ends();
        let mid = interval.middle();
        let reach = interval.reach_from(mid);
        let [speed, acceleration, ..] = self.pcurve.derivative_bounds_to_fourth(a, b)?;
        let region = self.bounds_region(a, b).ok()?;
        let higher = self.surface.tight_higher_derivative_bounds(region)?;
        let [uu, uv, vv] = self.surface.second_partial_bounds(region, None)?;
        let second = [vv, uv, uu];
        let q = self.pcurve.eval(mid);
        let dq = self.pcurve.derivative(mid);
        let at = self.surface.derivatives(q.x, q.y, 3);
        let step = Range::around(0.0, reach.value());
        let partial = |i: usize, j: usize| {
            let (first, next) = if i + j == 1 {
                (&second[i..i + 2], &higher.third[i..i + 3])
            } else {
                (&higher.third[i..i + 2], &higher.fourth[i..i + 3])
            };
            let (one, two) = composed_rates(first, next, speed, acceleration);
            let value = Range::coordinates_of(at.at(i, j));
            let u = Range::coordinates_of(at.at(i + 1, j));
            let v = Range::coordinates_of(at.at(i, j + 1));
            let rate = std::array::from_fn(|k| u[k].scaled(dq.x).plus(v[k].scaled(dq.y)));
            let slope = Range::centred_enclosure(Some(rate), one, two, reach);
            let over = std::array::from_fn(|k| value[k].plus(step.times(slope[k])));
            Partial {
                middle: Jet3::of_ranges([value, rate]),
                whole: Jet3::of_ranges([over, slope]),
            }
        };
        let data = [
            partial(1, 0),
            partial(0, 1),
            partial(2, 0),
            partial(1, 1),
            partial(0, 2),
        ];
        let middle = Form::from_partials(data.map(|p| Jet3::constant(p.middle.ranges(0))), side)?;
        let whole = Form::from_partials(data.map(|p| p.whole), side)?;

        // Differentiate T' = T_u u' + T_v v' using the signed rates of
        // the second partials. The acceleration of the PCurve may jump.
        let velocity = |at, bound| {
            let spread = UpperBound::new(bound) * reach;
            Jet::new([Range::around(at, spread.value()), Range::around(0.0, bound)])
        };
        let du = velocity(dq.x, acceleration.x);
        let dv = velocity(dq.y, acceleration.y);
        let tangent = |t: Partial, u: Partial, v: Partial| {
            let rate = u.whole.times(du).plus(v.whole.times(dv));
            Jet3::of_ranges([t.whole.ranges(0), t.whole.ranges(1), rate.ranges(1)])
        };
        let [a, b, aa, ab, bb] = data;
        let area_at_middle = a.middle.cross(b.middle);
        let area_over_interval = tangent(a, aa, ab).cross(tangent(b, ab, bb));
        Some(Contact {
            middle,
            whole,
            area_at_middle,
            area_over_interval,
        })
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    use crate::{Cylinder, Frame, KnotVector, Line2, NurbsSurface, PCurve, Plane, Surface};
    use NormalSide::{Negative, Positive};
    use pm_numerics::{Vec2, Vec3};
    use std::sync::Arc;

    fn along(surface: Surface, direction: Vec2) -> SurfaceCurve {
        SurfaceCurve::new(surface, PCurve::Line2(Line2::new(Vec2::ZERO, direction)))
    }

    #[test]
    fn the_orientation_and_curvature_of_a_cylinder_at_a_tangent_plane() {
        let cylinder = along(
            Surface::Cylinder(Cylinder::new(
                Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame"),
                2.0,
            )),
            Vec2::Y,
        );
        for (facing, side) in [(Vec3::X, Positive), (-Vec3::X, Negative)] {
            let frame = Frame::new(Vec3::X * 2.0, facing, Vec3::Y).expect("a frame");
            let plane = along(Surface::Plane(Plane::new(frame)), Vec2::Y * side.sign());
            for interval in [Range::new(0.0, 1.0), Range::new(-2.0, 3.0)] {
                for (a, b) in [(&plane, &cylinder), (&cylinder, &plane)] {
                    let bound = a.contact_bounds(b, side, interval).expect("regular");
                    assert!(bound.normal.value() < 1e-12, "{bound:?}");
                    assert!(bound.least_curvature.value() <= 0.5 && bound.least_curvature.value() > 0.5 - 1e-12);
                    assert!(
                        bound.curvature.value() >= 0.5 && bound.curvature.value() < 0.5 + 1e-12,
                        "{bound:?}"
                    );
                }
            }
        }
        let opposite = cylinder
            .contact_bounds(&cylinder, Negative, Range::new(0.0, 1.0))
            .expect("regular");
        assert!(opposite.normal.value() >= 2.0 && opposite.curvature.value() >= 1.0);
    }

    fn patch(points: Vec<Vec3>) -> Surface {
        let k = Arc::new(KnotVector::new(1, vec![0.0, 0.0, 1.0, 1.0], false).expect("linear knots"));
        Surface::Nurbs(Arc::new(
            NurbsSurface::new(k.clone(), k, points, Vec::new()).expect("bilinear"),
        ))
    }

    #[test]
    fn the_mixed_term_is_detected_even_when_both_coordinate_curvatures_vanish() {
        // (u,v,uv) on v=0 has unit normal (0,−u,1)/√(1+u²).
        // At the origin II has zeros on the diagonal and ones off it.
        let s = along(
            patch(vec![Vec3::ZERO, Vec3::Y, Vec3::X, Vec3::new(1.0, 1.0, 1.0)]),
            Vec2::X,
        );
        let plane = along(
            Surface::Plane(Plane::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame"))),
            Vec2::X,
        );
        for h in [0.125, 0.0625, 0.03125] {
            let m = s.contact_bounds(&plane, Positive, Range::new(0.0, h)).expect("regular");
            let z = s.surface().normal(h, 0.0);
            assert!(
                m.normal.value() >= z.dist(Vec3::Z) && m.normal.value() < 2.0 * h,
                "{m:?}"
            );
            assert!(m.curvature.value() >= 1.0 && m.curvature.value() < 2.0, "{m:?}");
        }
    }

    #[test]
    fn matching_normals_and_rates_at_the_middle_leave_a_quadratic_difference() {
        // On (u,v,uv) compare v = 0 with v = 1 − cos(t) for u = 1/2 + t.
        // At t = 0 the normal and its rate agree. Only acceleration of
        // the second PCurve separates the normals near the middle.
        let s = patch(vec![Vec3::ZERO, Vec3::Y, Vec3::X, Vec3::new(1.0, 1.0, 1.0)]);
        let mid = Vec2::new(0.5, 0.0);
        let line = SurfaceCurve::new(s.clone(), PCurve::Line2(Line2::new(mid, Vec2::X)));
        let wave = SurfaceCurve::new(
            s.clone(),
            PCurve::Sinusoid2(crate::Sinusoid2::new(mid + Vec2::Y, 1.0, -1.0, 0.0)),
        );
        for h in [0.1, 0.01, 0.001] {
            let interval = Range::new(-h, h);
            for (a, b) in [(&line, &wave), (&wave, &line)] {
                let bound = a.contact_bounds(b, Positive, interval).unwrap();
                assert!(bound.normal.value() < h * h, "{bound:?}");
                for t in [-h, 0.0, h] {
                    let normal = |curve: &SurfaceCurve| {
                        let p = curve.pcurve().eval(t);
                        s.normal(p.x, p.y)
                    };
                    let actual = normal(a).dist(normal(b));
                    assert!(bound.least_normal.value() <= actual && actual <= bound.normal.value());
                }
                let reversed = a.contact_bounds(b, Negative, interval).unwrap();
                assert!(reversed.normal.value() >= 2.0 && reversed.least_normal.value() > 1.0);
            }
        }
    }

    #[test]
    fn a_degenerate_parameter_basis_has_no_contact_bound() {
        let s = along(patch(vec![Vec3::ZERO, Vec3::ZERO, Vec3::X, Vec3::X + Vec3::Y]), Vec2::X);
        assert!(s.contact_bounds(&s, Positive, Range::new(0.0, 0.5)).is_none());
        assert!(s.contact_bounds(&s, Positive, Range::new(0.875, 1.0)).is_some());
    }
}
