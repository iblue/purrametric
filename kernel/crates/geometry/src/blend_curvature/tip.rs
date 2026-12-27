//! Close a curvature strip in the point where its supports touch at an end of the Edge.
//!
//! Towards such a point the cross sections shrink to it with the opening of the supports, and their shape tends to a
//! limit: every place of the section keeps its share of the chord. So the row between the last section and the point
//! is known from that section alone, as a path that leads into the point and the offsets from it, which vanish there
//! with the order of the opening. The net gets a pole at the point: its row of controls there is one point.

use std::sync::Arc;

use super::{CurvatureBoundary, CurvatureFit, CurvatureStrip, SpringOrder};
use crate::{Join, NurbsCurve2, Pieces, SectionFit, SectionRejection, Surface, SurfaceEval, SurfaceSide};
use pm_numerics::{Comparison, Range, SolveError, Vec2, Vec3, VectorSpace, compare_with_tolerance, solve_small};

/// The highest order to which the width of a section may vanish at a tip: with the distance or with its square, the
/// orders of the poles whose normal a [`crate::NurbsSurface`] knows. The supports of an Edge open to the first order where
/// their curvatures across it differ at the point, to the second where only the rates of their curvatures do.
const HIGHEST_TIP_ORDER: u32 = 2;

/// The least share of the width that its leading order keeps at the tip, against that at the last section: with less,
/// the order told by that section is not the one to which the width vanishes. A width c₁ d + c₂ d² with c₁, c₂ > 0
/// keeps at least a half of it where the order rounds to the first. Half of that leaves room for the error of the
/// derivatives.
const LEAST_LEADING_SHARE: f64 = 0.25;

/// How far the relative rate of the chord may lie from the order it tells: the half of their distance.
const ORDER_REACH: f64 = 0.5;

/// The point in which a band closes where its supports touch at an end of the Edge.
///
/// A record without an invariant of its own; the solve of the ball supplies it.
///
/// # Cost
/// 80 bytes and two references.
#[derive(Clone, Copy, Debug)]
pub struct StripTip<'a> {
    /// The longitudinal parameter of the end.
    pub u: f64,
    /// The supports, left and right, in the coordinates of the solve.
    pub supports: [&'a Surface; 2],
    /// The places of the point on them, in the charts of the springs.
    pub places: [Vec2; 2],
    /// The centre of the ball that touches both supports there.
    pub centre: Vec3,
}

/// The derivatives at d = 0 of the function dᵐ · g(d), g the quadratic for which it has the value and the first two
/// derivatives `at` at the signed distance `d`: how a quantity vanishes at the tip to the order m = `order`.
///
/// # Preconditions
/// `d` is not 0 and `order` at least 1.
///
/// # Cost
/// O(1).
fn vanishing<P: VectorSpace>(at: Join<P>, d: f64, order: u32) -> Join<P> {
    let m = f64::from(order);
    let scale = 1.0 / (0..order).fold(1.0, |power, _| power * d);
    let [p, dp, ddp] = at.map(|x| x * scale);
    let g = p;
    let dg = dp - p * (m / d);
    let ddg = ddp - dp * (2.0 * m / d) + p * (m * (m + 1.0) / (d * d));
    let leading = g - dg * d + ddg * (d * d / 2.0);
    let next = dg - ddg * d;
    match order {
        1 => [P::ZERO, leading, next * 2.0],
        2 => [P::ZERO, P::ZERO, leading * 2.0],
        _ => [P::ZERO; 3],
    }
}

/// The sum of two jets.
fn sum<P: VectorSpace>(a: Join<P>, b: Join<P>) -> Join<P> {
    std::array::from_fn(|k| a[k] + b[k])
}

/// The difference of two jets.
fn difference<P: VectorSpace>(a: Join<P>, b: Join<P>) -> Join<P> {
    std::array::from_fn(|k| a[k] - b[k])
}

impl StripTip<'_> {
    /// The point on the support of the side `i` that the curve with the jet `on` in its parameters runs through, with
    /// the first two derivatives of that curve in space.
    fn lifted(&self, i: usize, on: Join<Vec2>) -> Join<Vec3> {
        let [at, rate, bend] = on;
        let d = self.supports[i].derivatives(at.x, at.y, 2);
        let turned =
            d.at(2, 0) * (rate.x * rate.x) + d.at(1, 1) * (2.0 * rate.x * rate.y) + d.at(0, 2) * (rate.y * rate.y);
        [
            d.at(0, 0),
            d.at(1, 0) * rate.x + d.at(0, 1) * rate.y,
            d.at(1, 0) * bend.x + d.at(0, 1) * bend.y + turned,
        ]
    }

    /// The curve in the parameters of the support of the side `i` whose image has the derivatives of `path` at the
    /// tip, as far as the tangent plane there holds them: the inverse of [`Self::lifted`].
    ///
    /// # Errors
    /// [`SolveError::Singular`] where the support has no two directions at the tip.
    fn flattened(&self, i: usize, path: Join<Vec3>) -> Result<Join<Vec2>, SolveError> {
        let at = self.places[i];
        let d = self.supports[i].derivatives(at.x, at.y, 1);
        let (du, dv) = (d.at(1, 0), d.at(0, 1));
        let gram = [[du.dot(du), du.dot(dv)], [du.dot(dv), dv.dot(dv)]];
        let within = |along: Vec3| {
            solve_small(gram, [along.dot(du), along.dot(dv)])
                .map(|[x, y]| Vec2::new(x, y))
                .ok_or(SolveError::Singular)
        };
        let rate = within(path[1])?;
        let [_, _, turned] = self.lifted(i, [at, rate, Vec2::ZERO]);
        Ok([at, rate, within(path[2] - turned)?])
    }
}

impl CurvatureStrip {
    /// Continue an open end into the point where the supports touch. The row between the last section and that point
    /// starts with the section and its first two derivatives and ends in one point, a pole of the net.
    ///
    /// The left spring runs on its support into the tip, and every control keeps its offset from it as a quadratic
    /// times the power of the distance to which the chord of the section vanishes, the first or the second. The offsets
    /// so shrink alike and the sections keep their shape. The right spring on its support follows from that of the net.
    ///
    /// # Parameters
    /// - `end` selects the lower (0) or upper (1) end.
    /// - `tip` is the point, on both supports, beyond that end.
    ///
    /// # Returns
    /// The joined strip on the same transverse basis, without motion bounds. It is a candidate: the springs on the row
    /// still need their check against the supports.
    ///
    /// # Preconditions
    /// An open strip of [`Self::interpolate`] or [`Self::of_conic`] without a pole at `end`, and a tip at a resolved distance beyond it.
    ///
    /// # Errors
    /// [`SectionRejection::Fit`] over the row with [`SolveError::NotConverged`] where the last section does not tell
    /// the order to which the chord vanishes, or tells a higher one than the second; with [`SolveError::Singular`]
    /// where a support is singular at the tip. [`SectionRejection::Interpolation`] where the net on the row is not
    /// regular up to its pole.
    ///
    /// # Cost
    /// One row of controls and the cost of [`Self::continued_by`].
    ///
    /// # Examples
    /// ```
    /// # use pm_geometry::{CurvatureStrip, DomainLimit, StripTip, SurfaceEval, SurfaceSide};
    /// # fn close(strip: &CurvatureStrip, tip: StripTip) {
    /// let whole = strip.closed_at(1, tip).unwrap();
    /// let at = whole.net.knot_range();
    /// assert_eq!(whole.net.domain(at).limit(SurfaceSide::UMax), Some(DomainLimit::Pole));
    /// # }
    /// ```
    pub fn closed_at(&self, end: usize, tip: StripTip<'_>) -> Result<Self, SectionRejection> {
        let last = self.boundary(end);
        let d = last.u - tip.u;
        let ts = if end == 0 { [tip.u, last.u] } else { [last.u, tip.u] };
        let reject = |error| SectionRejection::Fit {
            interval: (ts[0], ts[1]),
            error,
            deviation: None,
        };
        // The weights change only across v: a point at a fixed v is one combination of the controls of every row.
        let across = |v: f64| -> Join<Vec3> {
            let basis = last.basis.basis(v, 0);
            let first = usize::try_from(basis.first()).expect("a clamped basis starts at its first control");
            let share = |c: usize| basis.at(0, c) * last.weights.get(first + c).copied().unwrap_or(1.0);
            let whole: f64 = (0..=last.basis.degree()).map(share).sum();
            last.rows
                .each_ref()
                .map(|row| (0..=last.basis.degree()).fold(Vec3::ZERO, |p, c| p + row[first + c] * (share(c) / whole)))
        };
        let [left, right] = [-1.0, 1.0].map(across);
        let chord = difference(right, left);
        let order = Self::tip_order(chord, d).ok_or_else(|| reject(SolveError::NotConverged))?;

        let away = [last.images[0][0] - tip.places[0], last.images[0][1], last.images[0][2]];
        let on_left = sum([tip.places[0], Vec2::ZERO, Vec2::ZERO], vanishing(away, d, 1));
        let path = tip.lifted(0, on_left);
        let on_right = tip
            .flattened(1, sum(path, vanishing(chord, d, order)))
            .map_err(reject)?;
        let width = last.basis.count();
        let mut rows: Join<Vec<Vec3>> = std::array::from_fn(|_| Vec::with_capacity(width));
        for j in 0..width {
            let offset = difference(last.rows.each_ref().map(|row| row[j]), left);
            for (row, p) in rows.iter_mut().zip(sum(path, vanishing(offset, d, order))) {
                row.push(p);
            }
        }
        let away = [last.centre[0] - tip.centre, last.centre[1], last.centre[2]];
        let centre = sum([tip.centre, Vec3::ZERO, Vec3::ZERO], vanishing(away, d, 1));
        let closing = CurvatureBoundary {
            u: tip.u,
            basis: last.basis.clone(),
            weights: last.weights.clone(),
            rows,
            centre,
            images: [on_left, on_right],
        };
        let ends = if end == 0 { [&closing, &last] } else { [&last, &closing] };
        let row = Self::between(ends, self.order)?;
        self.continued_by(&row, end)
    }

    /// The order to which the chord of a section vanishes at a tip, from the chord and its derivatives at the signed
    /// distance `d` from it: its relative rate times the distance, rounded. None where that is no order up to
    /// [`HIGHEST_TIP_ORDER`], or the chord loses its direction on the way ([`LEAST_LEADING_SHARE`]).
    fn tip_order(chord: Join<Vec3>, d: f64) -> Option<u32> {
        let size = chord[0].dot(chord[0]);
        let told = d * chord[0].dot(chord[1]) / size;
        // Two orders differ by one: half of that tells them apart, and at the half either describes the width.
        let order = (1..=HIGHEST_TIP_ORDER)
            .find(|&m| compare_with_tolerance(told, f64::from(m), ORDER_REACH) == Comparison::Within)?;
        let [_, rate, bend] = vanishing(chord, d, order);
        // dᵐ times the leading coefficient, against the chord itself.
        let leading = if order == 1 { rate * d } else { bend * (d * d / 2.0) };
        let share = leading.dot(chord[0]) / size;
        (compare_with_tolerance(share, 1.0, 1.0 - LEAST_LEADING_SHARE) != Comparison::Less).then_some(order)
    }

    /// The strip of one row between two end sections on one transverse basis, each held with its first two
    /// derivatives.
    ///
    /// # Errors
    /// [`SectionRejection::Interpolation`] where the net or a spring is not regular.
    fn between(ends: [&CurvatureBoundary; 2], order: SpringOrder) -> Result<Self, SectionRejection> {
        let ts = ends.map(|b| b.u);
        let held = ends.map(|b| Some(b.rows.each_ref().map(Vec::as_slice)));
        let blank = vec![Vec3::ZERO; ends[0].basis.count()];
        let rows = [[blank.clone(), blank.clone()], [blank.clone(), blank]];
        let transverse = (ends[0].basis.clone(), ends[0].weights.as_slice());
        let net = CurvatureFit::weighted_surface(&ts, transverse, &rows, false, held)?;
        let unread = |_: usize| unreachable!("both ends of the row are held");
        let spring = |i: usize| {
            let pieces = SectionFit::interpolate(&ts, None, ends.map(|b| Some(b.images[i])), unread)?;
            let curve = NurbsCurve2::from_c2_quintics(&ts, &pieces, None).map_err(SectionRejection::Interpolation)?;
            let curve = curve.bounded([crate::DomainLimit::EndOfData; 2]);
            Ok::<_, SectionRejection>(Arc::new(curve.on_knots(net.u_knots())))
        };
        let path = SectionFit::interpolate(&ts, None, ends.map(|b| Some(b.centre)), |_| {
            unreachable!("both ends of the row are held")
        })?;
        Ok(Self {
            order,
            motion: None,
            contacts: Arc::default(),
            centres: Arc::new(Pieces::from_bezier(ts.to_vec(), &path)),
            springs: [spring(0)?, spring(1)?],
            net: Arc::new(net),
        })
    }

    /// The rows of the net that end in a pole, where the supports touch ([`Self::closed_at`]): at the lower and at the
    /// upper end, the interval of the row between the pole and the last section.
    ///
    /// # Cost
    /// O(1).
    ///
    /// # Examples
    /// ```
    /// # fn whole(strip: &pm_geometry::CurvatureStrip) {
    /// // A strip whose ends both stand open has none.
    /// assert_eq!(strip.closing_rows(), [None; 2]);
    /// # }
    /// ```
    pub fn closing_rows(&self) -> [Option<Range>; 2] {
        let breaks = self.centres.breaks();
        let n = breaks.len();
        [
            (SurfaceSide::UMin, [breaks[0], breaks[1]]),
            (SurfaceSide::UMax, [breaks[n - 2], breaks[n - 1]]),
        ]
        .map(|(side, [lo, hi])| self.net.pole(side.index()).then(|| Range::new(lo, hi)))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{DomainLimit, Frame, KnotVector, NurbsError, Plane};
    use pm_numerics::CORRECTOR_TARGET;

    /// The place of the tip of [`wedge`].
    const TIP: f64 = 0.0;

    /// The plane z = 0 with the coordinates x, y as its parameters.
    fn floor() -> Surface {
        Surface::Plane(Plane::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).unwrap()))
    }

    /// uᵐ, multiplied out.
    fn power(u: f64, m: u32) -> f64 {
        (0..m).fold(1.0, |product, _| product * u)
    }

    /// The flat strip S(u, v) = (u, v · uᵐ, 0) over u from `a` to `b`, which closes in the origin with the order m.
    fn wedge(m: u32, a: f64, b: f64, order: SpringOrder) -> CurvatureStrip {
        let basis: Arc<KnotVector> = KnotVector::new(5, [[-1.0; 6], [1.0; 6]].concat(), false)
            .unwrap()
            .into();
        let weights = match order {
            SpringOrder::Curvature => Vec::new(),
            SpringOrder::Normal => vec![1.0, 0.8, 0.7, 0.7, 0.8, 1.0],
        };
        let end = |u: f64| {
            let width = [
                power(u, m),
                f64::from(m) * power(u, m.saturating_sub(1)),
                f64::from(m * m.saturating_sub(1)) * power(u, m.saturating_sub(2)),
            ];
            let along = [u, 1.0, 0.0];
            let at = |v: f64| -> Join<Vec3> { std::array::from_fn(|k| Vec3::new(along[k], v * width[k], 0.0)) };
            CurvatureBoundary {
                u,
                basis: basis.clone(),
                weights: weights.clone(),
                rows: std::array::from_fn(|k| (0..6).map(|j| at(f64::from(j) / 2.5 - 1.0)[k]).collect()),
                centre: [Vec3::new(u, 0.0, 1.0), Vec3::X, Vec3::ZERO],
                images: [-1.0, 1.0].map(|v| at(v).map(|p| Vec2::new(p.x, p.y))),
            }
        };
        let (a, b) = (end(a), end(b));
        CurvatureStrip::between([&a, &b], order).unwrap()
    }

    /// The origin as the tip of [`wedge`] on `floor`.
    fn tip(floor: &Surface) -> StripTip<'_> {
        StripTip {
            u: TIP,
            supports: [floor; 2],
            places: [Vec2::ZERO; 2],
            centre: Vec3::Z,
        }
    }

    #[test]
    fn a_strip_goes_on_into_its_tip_as_it_came_and_ends_in_a_pole() {
        let floor = floor();
        for order in [SpringOrder::Curvature, SpringOrder::Normal] {
            for (m, side) in [(1, 1.0), (2, 1.0), (1, -1.0)] {
                // The tip below the strip, or above it at negative u.
                let (end, a, b) = if side > 0.0 { (0, 0.5, 1.5) } else { (1, -1.5, -0.5) };
                let open = wedge(m, a, b, order);
                assert_eq!(open.closing_rows(), [None; 2]);
                let whole = open.closed_at(end, tip(&floor)).unwrap();
                let mut rows = [None; 2];
                rows[end] = Some(Range::spanning(TIP, [a, b][end]));
                assert_eq!(whole.closing_rows(), rows, "order {m}");
                let limits = whole.net.domain(whole.net.knot_range());
                let ends = [SurfaceSide::UMin, SurfaceSide::UMax].map(|side| limits.limit(side));
                assert_eq!(ends[end], Some(DomainLimit::Pole));
                assert_eq!(ends[1 - end], Some(DomainLimit::EndOfData));
                for share in [0.0, 0.01, 0.3, 0.9, 1.7, 3.0] {
                    let u = 0.5 * share * side;
                    for (i, v) in [-1.0, 1.0].into_iter().enumerate() {
                        let expected = Vec3::new(u, v * power(u, m), 0.0);
                        assert!(
                            whole.net.eval(u, v).dist(expected) < CORRECTOR_TARGET,
                            "order {m} at {u}, {v}"
                        );
                        let on = whole.springs[i].eval(u);
                        assert!((on - Vec2::new(expected.x, expected.y)).length() < CORRECTOR_TARGET);
                    }
                    assert!(whole.net.eval(u, 0.0).dist(Vec3::X * u) < CORRECTOR_TARGET);
                    assert!(
                        whole.net.normal(u, 0.4).cross(Vec3::Z).length() < CORRECTOR_TARGET,
                        "order {m} at {u}"
                    );
                    assert!(whole.centre(u).dist(Vec3::new(u, 0.0, 1.0)) < CORRECTOR_TARGET);
                }
            }
        }
    }

    #[test]
    fn a_strip_that_does_not_close_to_the_first_or_second_order_has_no_tip() {
        let floor = floor();
        // The third order has no pole of a net, and a width that stays does not close at all.
        for m in [3, 0] {
            let why = wedge(m, 0.5, 1.5, SpringOrder::Curvature).closed_at(0, tip(&floor));
            assert!(
                matches!(
                    why,
                    Err(SectionRejection::Fit {
                        error: SolveError::NotConverged,
                        ..
                    })
                ),
                "order {m}: {why:?}"
            );
        }
    }

    #[test]
    fn a_quantity_vanishes_with_its_order_and_keeps_its_jet() {
        // 3 d² − d³ at d = −0.5, from its jet there.
        let d: f64 = -0.5;
        let at = [3.0 * d * d - d * d * d, 6.0 * d - 3.0 * d * d, 6.0 - 6.0 * d];
        let start = vanishing(at, d, 2);
        for (value, expected) in start.into_iter().zip([0.0, 0.0, 6.0]) {
            assert!((value - expected).abs() < CORRECTOR_TARGET, "{start:?}");
        }
        // d · (1 + d) to the first order.
        let start = vanishing([d * (1.0 + d), 1.0 + 2.0 * d, 2.0], d, 1);
        for (value, expected) in start.into_iter().zip([0.0, 1.0, 2.0]) {
            assert!((value - expected).abs() < CORRECTOR_TARGET, "{start:?}");
        }
    }

    #[test]
    fn a_net_limited_to_its_data_keeps_a_pole_and_has_one_inverse() {
        let floor = floor();
        let net = wedge(2, 0.5, 1.5, SpringOrder::Curvature)
            .closed_at(0, tip(&floor))
            .unwrap()
            .net;
        let mut data = net.knot_range();
        data.max.y = 0.5;
        let limited = (*net).clone().limited_to_data(data);
        let sides = SurfaceSide::ALL.map(|side| limited.domain(data).limit(side));
        let open = Some(DomainLimit::EndOfData);
        assert_eq!(sides, [Some(DomainLimit::Pole), open, open, open]);
        assert!(net.closes_over(Range::new(TIP, 0.5)) && !net.closes_over(Range::new(0.5, 1.5)));
        // Two places of the net are one point only in the pole.
        let [along, across] = crate::NurbsSurface::inverse_bounds(&[&*net]).unwrap();
        assert!(along.is_finite() && across.is_finite());
        // Collapsing the last section too leaves no direction across anywhere.
        let flat = crate::NurbsSurface::new(
            net.u_knots().clone(),
            net.v_knots().clone(),
            net.points().iter().map(|p| Vec3::X * p.x).collect(),
            Vec::new(),
        );
        assert!(matches!(flat, Err(NurbsError::Singular(_))));
    }
}
