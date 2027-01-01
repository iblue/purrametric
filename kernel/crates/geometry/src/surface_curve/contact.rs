//! Bounds for the differential geometry of two Surfaces along corresponding PCurves.
//! Each second fundamental form acts on the orthogonal projection of a spatial vector
//! onto its tangent plane. This gives both forms the same arguments in world coordinates.

use std::cmp::Ordering;

use super::SurfaceCurve;
use crate::approximation::composed_rates;
use crate::closed_form::{PlaneCurveMap, SurfaceMap, SurfaceSource};
use crate::{NormalSide, PCurveEval, SurfaceEval};
use pm_numerics::{
    Box2, ContactBudget, Jet, Jet3, LowerBound, QuinticNodes, Range, UpperBound, Vec2, Vec3, compare_exact,
    largest_exact, parameter_resolution_at,
};

/// The orders of the jets over an interval in the bound by nodes: the value and six derivatives, the last of which
/// bounds what the nodes do not see ([`QuinticNodes::remainder`]).
const NODE_ORDERS: usize = 7;

/// The components of the difference of two forms: three of the normal, then three of each of the three columns.
const FORM_COMPONENTS: usize = 12;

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

impl ContactBounds {
    /// The bounds from enclosures of the normal difference and of the columns of the difference of the forms.
    fn over(normal: [Range; 3], columns: [[Range; 3]; 3]) -> Self {
        Self {
            normal: UpperBound::length_over(normal),
            curvature: UpperBound::matrix_norm_over(columns),
            least_normal: LowerBound::length_over(normal),
            least_curvature: LowerBound::new(largest_exact(
                columns.map(|column| LowerBound::length_over(column).value()),
                0.0,
                "the strongest lower bound on the operator norm, equal bounds are interchangeable",
            )),
        }
    }

    /// The bounds from enclosures of the components of [`Form::difference`].
    fn of_components(difference: [Range; FORM_COMPONENTS]) -> Self {
        let normal = [difference[0], difference[1], difference[2]];
        let columns = std::array::from_fn(|j| std::array::from_fn(|i| difference[3 + 3 * j + i]));
        Self::over(normal, columns)
    }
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

    /// The components of this form less `other`: the normal, then the columns in their order.
    fn difference(&self, other: &Self) -> [Jet<Range, N>; FORM_COMPONENTS] {
        let normal = self.normal.minus(other.normal);
        let columns = std::array::from_fn::<_, 3, _>(|j| self.columns[j].minus(other.columns[j]));
        std::array::from_fn(|c| match c / 3 {
            0 => normal.coordinate(c),
            k => columns[k - 1].coordinate(c % 3),
        })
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
    /// Where each Surface is one polynomial piece or has a closed form along its PCurve over the interval and each
    /// PCurve is a polynomial piece or a conic in the plane, all derivative orders are at hand: every component of the
    /// two differences is bounded by its values at twelve nodes of the interval and its sixth derivative over it
    /// ([`QuinticNodes::enclosed`]), so the bounds shrink with the true mismatch.
    ///
    /// Otherwise each partial is enclosed by the mean value theorem from the middle station. The upper bound on the
    /// normal difference then uses both the oriented unit normals and the cross product of the area vectors. The direct
    /// difference also bounds the mismatch from below near opposite normals. The point derivatives at the middle
    /// station are taken as given. The enclosures of their variation and the arithmetic on them round outwards.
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
    /// By nodes: the polynomial pieces of both Surfaces (O(mn(m² + n²)) for degrees m and n), twelve evaluations of
    /// both forms at a point and one on jets of order seven. Otherwise: two derivative evaluations through order three
    /// and bounds on the parts crossed on both Surfaces and PCurves, plus constant work and storage.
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
        self.contact_at_nodes(other, side, interval)
            .or_else(|| self.contact_by_mean_value(other, side, interval))
    }

    /// [`Self::contact_bounds`] for any two Surfaces and PCurves: each partial by the mean value theorem about the
    /// middle of the interval, its rate by the same theorem one order higher.
    fn contact_by_mean_value(&self, other: &Self, side: NormalSide, interval: Range) -> Option<ContactBounds> {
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
        let bounds = ContactBounds::over(normal, form);
        Some(ContactBounds {
            normal: bounds.normal.smaller(a.normal_difference(&b, reach)),
            ..bounds
        })
    }

    /// The mismatches of [`Self::contact_bounds`] at one parameter, from the derivatives of both Surfaces there, which
    /// are taken as given. Only the rounding of the formula widens the bounds, so they measure the contact at a
    /// station; what lies between two stations they do not see.
    ///
    /// # Parameters
    /// - `other` and `side` as for [`Self::contact_bounds`].
    /// - `t` is the common parameter of the two PCurves.
    ///
    /// # Returns
    /// The bounds at the one place.
    ///
    /// # Preconditions
    /// Both PCurves cover `t` and lie in their Surface domains there, where both Surfaces are C2.
    ///
    /// # Errors
    /// `None` where a parameter basis is singular.
    ///
    /// # Cost
    /// One evaluation of the derivatives through order two on each Surface.
    ///
    /// # Examples
    /// ```
    /// # use pm_geometry::{Frame, Plane, Surface};
    /// # use pm_numerics::Vec3;
    /// # let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("perpendicular axes");
    /// let plane = Surface::Plane(Plane::new(frame));
    /// # use pm_geometry::{Line2, NormalSide, PCurve, SurfaceCurve};
    /// # use pm_numerics::Vec2;
    /// let image = SurfaceCurve::new(plane, PCurve::Line2(Line2::new(Vec2::Y, Vec2::X)));
    /// let same = image.contact_at(&image, NormalSide::Positive, 0.5).expect("a regular basis");
    /// assert!(same.normal.value() < 1e-15 && same.curvature.value() < 1e-15);
    /// ```
    pub fn contact_at(&self, other: &Self, side: NormalSide, t: f64) -> Option<ContactBounds> {
        let form = |on: &Self, side| {
            let at = on.pcurve.eval(t);
            let derivatives = on.surface.derivatives(at.x, at.y, 2);
            let partials = [(1, 0), (0, 1), (2, 0), (1, 1), (0, 2)]
                .map(|(i, j)| Jet3::constant(Range::coordinates_of(derivatives.at(i, j))));
            Form::<1>::from_partials(partials, side)
        };
        let difference = form(self, NormalSide::Positive)?.difference(&form(other, side)?);
        Some(ContactBounds::of_components(difference.map(|jet| jet.value())))
    }

    /// The surface along the curve over `interval` with every derivative order: where the surface is one polynomial
    /// piece or has a closed form over the curve there and the curve in the plane has one ([`crate::closed_form`]); the
    /// source of the map of the surface, which is made only once the other surface has one too. A line along a
    /// parameter direction has a box without width across it; the piece that holds it is the one that holds the box
    /// grown across by the parameter resolution at its coordinate, to the side of rising parameter, as a piece that
    /// starts on a knot holds it there.
    fn closed_form(&self, interval: Range) -> Option<(SurfaceSource, PlaneCurveMap)> {
        let held = self.pcurve.reached_box(interval.lo(), interval.hi());
        let across = |lo: f64, hi: f64| match compare_exact(lo, hi, "the ends of the box of a curve as computed") {
            Ordering::Equal => lo + parameter_resolution_at(lo),
            Ordering::Less | Ordering::Greater => hi,
        };
        let region = Box2::new(
            held.min,
            Vec2::new(across(held.min.x, held.max.x), across(held.min.y, held.max.y)),
        );
        if !region.is_finite() || !self.surface.domain(region).is_whole(region) {
            return None;
        }
        Some((
            SurfaceSource::of(&self.surface, region)?,
            PlaneCurveMap::over(&self.pcurve, interval)?,
        ))
    }

    /// The form of the surface along the curve at the jet `t` of its parameter, its normal with the sign of `side`.
    fn form_along<const N: usize>(
        (surface, curve): &(SurfaceMap, PlaneCurveMap),
        t: Jet<Range, N>,
        side: NormalSide,
    ) -> Option<Form<N>> {
        let (_, partials) = surface.at(curve.at(t));
        Form::from_partials(partials, side)
    }

    /// [`Self::contact_bounds`] where both curves have every derivative order over the interval
    /// ([`Self::closed_form`]): each component of the difference of the normals and of the forms by its values at the
    /// nodes of the interval and its sixth derivative over it ([`QuinticNodes::enclosed`]). At the nodes the difference
    /// is the true one; over the interval the sixth derivatives of both forms add up, as two enclosures do not cancel,
    /// but enter times the sixth power of the half width over 23,040, where the mean value theorem takes the second
    /// derivatives times the square. None where a map, the nodes or a parameter basis is not resolved.
    ///
    /// # Cost
    /// The sources of both maps ([`SurfaceSource::of`]); where both have one, the two maps ([`SurfaceSource::map`]),
    /// twelve evaluations of both forms at a point and one on jets of order seven.
    fn contact_at_nodes(&self, other: &Self, side: NormalSide, interval: Range) -> Option<ContactBounds> {
        interval.resolved_middle()?;
        let (a, b) = (self.closed_form(interval)?, other.closed_form(interval)?);
        let [a, b] = [a, b].map(|(surface, curve)| (surface.map(), curve));
        let mut values = [[Range::point(0.0); QuinticNodes::COUNT]; FORM_COMPONENTS];
        for (k, t) in QuinticNodes::over(interval).into_iter().enumerate() {
            let at = Jet::<Range, 1>::constant(Range::point(t));
            let difference =
                Self::form_along(&a, at, NormalSide::Positive)?.difference(&Self::form_along(&b, at, side)?);
            for (component, jet) in values.iter_mut().zip(difference) {
                component[k] = jet.value();
            }
        }
        let over = Jet::<Range, NODE_ORDERS>::variable(interval);
        let sixth = Self::form_along(&a, over, NormalSide::Positive)?
            .difference(&Self::form_along(&b, over, side)?)
            .map(|jet| jet.derivative(NODE_ORDERS - 1));
        let enclosed: [Range; FORM_COMPONENTS] =
            std::array::from_fn(|c| QuinticNodes::enclosed(values[c], sixth[c], interval));
        Some(ContactBounds::of_components(enclosed))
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
    fn a_surface_without_a_closed_form_takes_both_sides_to_the_mean_value() {
        // A polynomial patch has a closed form along its curve, a guided loft has none: whichever comes first, the
        // bounds are those of the mean value theorem on both.
        let s = along(
            patch(vec![Vec3::ZERO, Vec3::Y, Vec3::X, Vec3::new(1.0, 1.0, 1.0)]),
            Vec2::X,
        );
        let guided = SurfaceCurve::new(
            Surface::GuidedLoft(Arc::new(crate::approximation_tests::tilted_segment())),
            PCurve::Line2(Line2::new(Vec2::new(0.0, 0.5), Vec2::X)),
        );
        let span = Range::new(0.35, 0.45);
        assert!(s.closed_form(span).is_some() && guided.closed_form(span).is_none());
        for (a, b) in [(&s, &guided), (&guided, &s)] {
            let bounds = a.contact_bounds(b, Positive, span).expect("regular");
            assert_eq!(Some(bounds), a.contact_by_mean_value(b, Positive, span));
        }
    }

    /// A loft between two equal circles is a cylinder, and touches it along a helix without a gap. By the values at the
    /// nodes the bounds on a sixteenth of a radian are far below the spread of both surfaces, which the mean value
    /// theorem takes for a gap.
    #[test]
    fn a_ruled_loft_is_compared_with_its_cylinder_by_the_nodes() {
        use crate::{Circle, Curve, LoftBlend, LoftSection, LoftSurface, SectionMap, SurfaceEval};
        let frame = |z: f64| Frame::new(Vec3::Z * z, Vec3::Z, Vec3::X).expect("a frame");
        let map = SectionMap::Affine {
            t_start: 0.0,
            t_end: 1.0,
        };
        let section = |z: f64| LoftSection::new(Curve::Circle(Circle::new(frame(z), 2.0)), map);
        let loft = LoftSurface::new(vec![section(0.0), section(4.0)], LoftBlend::new(&[0.0, 1.0]));
        let on_loft = along(Surface::Loft(Arc::new(loft)), Vec2::new(1.0, 0.5));
        let on_cylinder = along(Surface::Cylinder(Cylinder::new(frame(0.0), 2.0)), Vec2::new(1.0, 2.0));
        let span = Range::new(0.5, 0.5625);
        for (a, b) in [(&on_loft, &on_cylinder), (&on_cylinder, &on_loft)] {
            let p = a.pcurve().eval(0.5);
            let q = b.pcurve().eval(0.5);
            assert!(a.surface().eval(p.x, p.y).dist(b.surface().eval(q.x, q.y)) < 1e-14);
            let bounds = a.contact_bounds(b, Positive, span).expect("regular");
            let general = a.contact_by_mean_value(b, Positive, span).expect("regular");
            // At least a hundred times nearer to the true difference, zero.
            assert!(
                bounds.normal.value() < general.normal.value() / 100.0,
                "{bounds:?} {general:?}"
            );
            assert!(
                bounds.curvature.value() < general.curvature.value() / 100.0,
                "{bounds:?} {general:?}"
            );
        }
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
    fn the_contact_at_a_place_lies_within_the_bounds_around_it_and_needs_a_regular_basis() {
        // The saddle (u, v, uv) along v = 0 beside the plane it touches at the origin: there the normals are the same,
        // and the second forms differ by the two ones off the diagonal.
        let rounding = 1e-12;
        let saddle = along(
            patch(vec![Vec3::ZERO, Vec3::Y, Vec3::X, Vec3::new(1.0, 1.0, 1.0)]),
            Vec2::X,
        );
        let plane = along(
            Surface::Plane(Plane::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame"))),
            Vec2::X,
        );
        let touch = saddle.contact_at(&plane, Positive, 0.0).expect("regular");
        assert!(touch.normal.value() < rounding, "{touch:?}");
        assert!((touch.curvature.value() - 1.0).abs() < rounding, "{touch:?}");
        assert!((touch.least_curvature.value() - 1.0).abs() < rounding, "{touch:?}");
        for t in [0.125, 0.5, 1.0] {
            let at = saddle.contact_at(&plane, Positive, t).expect("regular");
            let turned = saddle.surface().normal(t, 0.0).dist(Vec3::Z);
            assert!((at.normal.value() - turned).abs() < rounding, "{t}: {at:?}");
            assert!((at.least_normal.value() - turned).abs() < rounding, "{t}: {at:?}");
            let around = saddle
                .contact_bounds(&plane, Positive, Range::new(t - 0.125, t))
                .expect("regular");
            assert!(at.normal.value() <= around.normal.value() + rounding, "{t}: {around:?}");
            assert!(
                around.least_normal.value() <= at.least_normal.value() + rounding,
                "{t}: {around:?}"
            );
            assert!(
                at.curvature.value() <= around.curvature.value() + rounding,
                "{t}: {around:?}"
            );
        }
        // From the other side the same plane turns its normal around.
        let opposite = plane.contact_at(&plane, Negative, 0.5).expect("regular");
        assert!((opposite.normal.value() - 2.0).abs() < rounding, "{opposite:?}");
        // A fan whose side u = 0 is one point has no tangent plane there, and one beside it.
        let fan = along(
            patch(vec![Vec3::ZERO, Vec3::ZERO, Vec3::X, Vec3::new(1.0, 1.0, 0.0)]),
            Vec2::X,
        );
        assert_eq!(fan.contact_at(&plane, Positive, 0.0), None);
        assert!(fan.contact_at(&plane, Positive, 0.5).is_some());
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

    /// The special case against the general one: where both Surfaces and PCurves are polynomial pieces, the bounds by
    /// nodes hold the normal differences sampled along the interval from above and from below, as those by the mean
    /// value theorem do, and lie below them. Against itself the bound by nodes falls with the sixth power of the width
    /// and that by the mean value theorem with its square; against a copy moved by 10⁻⁴ only the bound by nodes
    /// separates the normals from below.
    #[test]
    fn the_bounds_by_nodes_hold_the_mismatch_and_fall_with_the_sixth_power_of_the_width() {
        let cubic = Arc::new(KnotVector::new(3, vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0], false).unwrap());
        let graph = |lift: f64| {
            let points = (0..4)
                .flat_map(|i| {
                    (0..4).map(move |j| {
                        let (x, y) = (i as f64 / 3.0, j as f64 / 3.0);
                        let bump = if (i, j) == (1, 2) { lift } else { 0.0 };
                        Vec3::new(x, y, 0.4 * x * x - 0.3 * x * y + 0.2 * y * y * y + bump)
                    })
                })
                .collect();
            Surface::Nurbs(Arc::new(
                NurbsSurface::new(cubic.clone(), cubic.clone(), points, Vec::new()).unwrap(),
            ))
        };
        let quadratic = Arc::new(KnotVector::new(2, vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0], false).unwrap());
        let path = PCurve::Nurbs2(Arc::new(
            crate::NurbsCurve2::new(
                quadratic,
                vec![Vec2::new(0.1, 0.2), Vec2::new(0.5, 0.7), Vec2::new(0.9, 0.4)],
                Vec::new(),
            )
            .unwrap(),
        ));
        let a = SurfaceCurve::new(graph(0.0), path.clone());
        let halved = [Range::new(0.0, 1.0), Range::new(0.25, 0.5), Range::new(0.25, 0.375)];
        for lift in [0.0, 1e-4] {
            let b = SurfaceCurve::new(graph(lift), path.clone());
            let bounds = halved.map(|interval| {
                let nodes = a.contact_at_nodes(&b, Positive, interval).expect("polynomial pieces");
                let mean = a.contact_by_mean_value(&b, Positive, interval).expect("regular");
                for t in pm_numerics::part_bounds(interval.lo(), interval.hi(), 64) {
                    let p = path.eval(t);
                    let actual = a.surface().normal(p.x, p.y).dist(b.surface().normal(p.x, p.y));
                    for bound in [nodes, mean] {
                        assert!(
                            bound.least_normal.value() <= actual && actual <= bound.normal.value(),
                            "{bound:?}"
                        );
                    }
                }
                assert!(nodes.normal.value() < mean.normal.value() && nodes.curvature.value() < mean.curvature.value());
                (nodes, mean)
            });
            for (wide, narrow) in bounds[1..].iter().zip(&bounds[2..]) {
                if lift == 0.0 {
                    assert!(narrow.0.normal.value() < wide.0.normal.value() / 32.0, "{bounds:?}");
                    assert!(narrow.1.normal.value() > wide.1.normal.value() / 8.0, "{bounds:?}");
                } else {
                    assert!(narrow.0.least_normal.value() > 0.0 && narrow.1.least_normal.value() == 0.0);
                }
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
