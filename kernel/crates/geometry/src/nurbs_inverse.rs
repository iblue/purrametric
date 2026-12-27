//! Bounds for the inverse of a polynomial Surface over a sequence of
//! consecutive knot domains, including across a periodic seam.

use std::cmp::Ordering;

use crate::{DomainLimit, SurfaceEval, SurfaceSide};
use crate::{NurbsSurface, Patch};
use pm_numerics::{
    Box2, Box3, BoxTree, LINEAR_RESOLUTION, LowerBound, Range, UpperBound, compare_exact, cross_of_ranges, equal_exact,
};

/// Coordinate bounds on the partials over one or more complete spans.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Tangents(pub(crate) [[Range; 3]; 2]);

impl Tangents {
    fn over(span: &Patch) -> Self {
        Self([true, false].map(|u| span.partial_ranges(u)))
    }

    pub(crate) fn union(self, other: Self) -> Self {
        Self(std::array::from_fn(|i| {
            std::array::from_fn(|j| self.0[i][j].union(other.0[i][j]))
        }))
    }

    /// On a segment between two parameters the displacement is
    /// Δu A + Δv B where A and B are averages of the two partials.
    /// Crossing with B isolates Δu, crossing with A isolates Δv.
    fn inverse(self) -> [UpperBound; 2] {
        let [a, b] = self.0;
        let area = LowerBound::length_over(cross_of_ranges(a, b));
        [b, a].map(|x| UpperBound::length_over(x).over(area))
    }
}

/// A rectangle within one span of a net.
type Part<'a> = (&'a NurbsSurface, Box2);

/// The most pairs of parts that [`inverse_of_parts`] compares for one pair of
/// spans. Each cut of a pair gives four, of which about two still touch, so
/// this follows the common side of two neighbours through hundreds of parts,
/// and ends a pair that never settles.
const INVERSE_MAX_PAIRS: usize = 1 << 12;

/// Whether a rectangle cut from others has a width in both directions.
fn is_wide(part: &Box2) -> bool {
    let less = |a, b| compare_exact(a, b, "the ends of a cut from the same knots") == Ordering::Less;
    less(part.min.x, part.max.x) && less(part.min.y, part.max.y)
}

/// The direction, 0 for u and 1 for v, in which the patch is longer by the
/// least length of the partial there, or by the largest where both can
/// vanish. A wedge is cut along its course by it, until its parts are as
/// long as they are wide at the thin end and the width of each changes
/// little.
fn longer_at_the_thinnest(span: &Patch) -> usize {
    let (r, Tangents(partials)) = (span.region(), Tangents::over(span));
    let size = r.max - r.min;
    let least = partials.map(|p| LowerBound::length_over(p).value());
    let most = partials.map(|p| UpperBound::length_over(p).value());
    let order = |[a, b]: [f64; 2]| {
        compare_exact(
            b * size.y,
            a * size.x,
            "either direction gives parts that hold the same points",
        )
    };
    usize::from(order(least).then(order(most)) == Ordering::Greater)
}

/// The bounds of the inverse ([`NurbsSurface::inverse_bounds`]) for the two
/// spans `pair` from their parts, where the partials over both and all spans
/// between them leave too much room. So they do on a band that gets thin: the
/// partial across it changes by a large factor from one end of two spans to
/// the other. Both spans are halved, each in the direction in which the part
/// is longer at its thinnest place ([`longer_at_the_thinnest`]), until the
/// parts of a pair lie apart or the partials over the rectangle around both
/// settle.
///
/// # Preconditions
/// `between` holds the spans of the rectangle around the pair, both with it.
///
/// # Returns
/// The largest bounds over all pairs of parts within linear resolution of one
/// another; none if [`INVERSE_MAX_PAIRS`] pairs do not settle it, or a part
/// is too small to be cut.
///
/// # Cost
/// Per pair of parts two subdivisions of a span and one per span between.
fn inverse_of_parts<'a>(between: &[Part<'a>], pair: [Part<'a>; 2]) -> Option<[UpperBound; 2]> {
    let mut maximum = [UpperBound::ZERO; 2];
    let mut pending = vec![pair];
    let mut compared = 0;
    while let Some([a, b]) = pending.pop() {
        compared += 1;
        if compared > INVERSE_MAX_PAIRS {
            return None;
        }
        let [near, far] = [a, b].map(|(net, r)| net.exact_patch(r));
        let (near, far) = (near?, far?);
        let reach = Box3::from_points(near.hull()).expanded(LINEAR_RESOLUTION);
        if !reach.intersects(&Box3::from_points(far.hull())) {
            continue;
        }
        let around = a.1.union(&b.1);
        let bounds = between
            .iter()
            .map(|(net, r)| (net, r.intersection(&around)))
            .filter(|(_, part)| is_wide(part))
            .map(|(net, part)| net.exact_patch(part))
            .try_fold(None, |all: Option<Tangents>, part| {
                let part = Tangents::over(&part?);
                Some(Some(all.map_or(part, |all| all.union(part))))
            })??
            .inverse();
        if bounds.into_iter().all(UpperBound::is_finite) {
            for (bound, value) in maximum.iter_mut().zip(bounds) {
                *bound = bound.larger(value);
            }
            continue;
        }
        let halves = |(net, r): Part<'a>, span: &Patch| {
            let axis = longer_at_the_thinnest(span);
            let middle = r.center();
            let (lower, upper) = r.split(axis, [middle.x, middle.y][axis]);
            [(net, lower), (net, upper)]
        };
        let (first, second) = (halves(a, &near), halves(b, &far));
        if !first.iter().chain(&second).all(|(_, part)| is_wide(part)) {
            return None;
        }
        pending.extend(first.iter().flat_map(|&a| second.iter().map(move |&b| [a, b])));
    }
    Some(maximum)
}

impl NurbsSurface {
    /// Prove that the ordered polynomial Surfaces have a single inverse
    /// on the union of their knot rectangles, modulo one possible period.
    ///
    /// # Parameters
    /// `nets` are ordered along u. All share the same open v basis.
    ///
    /// # Returns
    /// Upper bounds for |Δu| and |Δv| per unit spatial distance for
    /// any two points within linear resolution of one another. Across
    /// a period these apply to the shortest parameter distance.
    ///
    /// # Preconditions
    /// One polynomial net or a nonempty sequence of open polynomial
    /// nets with consecutive longitudinal domains and identical shared
    /// control rows. Only a single net may be periodic, in u. A row that
    /// ends in a pole at an end of u is left out: all v name one point
    /// there. The bounds and the indices are those of the other rows, of
    /// which there is one at least.
    ///
    /// # Errors
    /// Returns the first unresolved pair of patch indices, numbering
    /// v spans first within each row, from zero across all nets. A pair
    /// can repeat one patch when even its local inverse is unresolved.
    /// An inconclusive enclosure alone gives no proof of a crossing.
    ///
    /// # Cost
    /// For n patches, k candidate pairs and r intervening patches across
    /// all pairs, O((n+k) log n + r) work for well-separated boxes and
    /// O(n) storage. Reuse one buffer for the box searches. A pair of an
    /// open net that this leaves open is cut into parts, up to
    /// `INVERSE_MAX_PAIRS` pairs of them.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{KnotVector, NurbsSurface};
    /// use pm_numerics::Vec3;
    ///
    /// let basis = KnotVector::clamped_uniform(1, 1).unwrap();
    /// let sheet = NurbsSurface::new(basis.clone().into(), basis.into(),
    ///     vec![Vec3::ZERO, Vec3::Y, Vec3::X, Vec3::X + Vec3::Y], vec![]).unwrap();
    /// let [u, v] = NurbsSurface::inverse_bounds(&[&sheet]).unwrap();
    /// assert!(u.is_finite() && v.is_finite());
    /// ```
    pub fn inverse_bounds(nets: &[&NurbsSurface]) -> Result<[UpperBound; 2], (usize, usize)> {
        assert!(!nets.is_empty(), "at least one Surface supplies the transverse basis");
        assert!(
            nets.iter().all(|n| !n.is_rational()),
            "polynomial partials bound the mean tangents"
        );
        let v = nets[0].v_knots();
        assert!(!v.is_periodic(), "the transverse direction is open");
        let periodic = nets[0].u_knots().is_periodic();
        assert!(!periodic || nets.len() == 1, "a full period is a single net");
        for two in nets.windows(2) {
            let (a, b) = (two[0], two[1]);
            assert!(!b.u_knots().is_periodic(), "adjacent nets are open");
            assert_eq!(b.v_knots(), v, "a shared transverse basis");
            assert!(
                equal_exact(
                    &a.u_knots().range().1,
                    &b.u_knots().range().0,
                    "the same prescribed boundary knot"
                ),
                "the longitudinal intervals must be consecutive"
            );
            assert!(
                equal_exact(
                    &a.points()[a.points().len() - v.count()..],
                    &b.points()[..v.count()],
                    "the same shared control row"
                ),
                "adjacent nets share their boundary Curve"
            );
        }
        let width = v.intervals().count();
        // The rows between the poles, by a parameter of each.
        let rows: Vec<(&NurbsSurface, f64)> = nets
            .iter()
            .flat_map(|&net| {
                let limits = net.domain(net.knot_range());
                let pole = |side| limits.limit(side) == Some(DomainLimit::Pole);
                let count = net.u_knots().intervals().count();
                let inner = usize::from(pole(SurfaceSide::UMin))..count - usize::from(pole(SurfaceSide::UMax));
                net.u_knots()
                    .intervals()
                    .enumerate()
                    .filter(move |(i, _)| inner.contains(i))
                    .map(move |(_, (_, u, _))| (net, u))
            })
            .collect();
        let height = rows.len();
        let mut boxes = Vec::with_capacity(width * height);
        let mut directions = Vec::with_capacity(width * height);
        let mut spans = Vec::with_capacity(width * height);
        for (net, u) in rows {
            for span in net.patch_row(u) {
                boxes.push(Box3::from_points(span.hull()));
                directions.push(Tangents::over(&span));
                spans.push((net, span.region()));
            }
        }
        let tree = BoxTree::new(boxes);

        let mut maximum = [UpperBound::ZERO; 2];
        let mut hits = Vec::new();
        for i in 0..tree.len() {
            tree.query_into(&tree.bounds_of(i).expanded(LINEAR_RESOLUTION), &mut hits);
            for &j in &hits {
                if j < i {
                    continue;
                }
                // Include every span between the two patches. On a closed
                // net use the lift crossing fewer longitudinal spans.
                let (ua, ub) = (i / width, j / width);
                let va = (i % width).min(j % width);
                let vb = (i % width).max(j % width);
                let rows = if periodic && ub - ua > height - (ub - ua) {
                    ub..=height + ua
                } else {
                    ua..=ub
                };
                let range = rows.flat_map(|r| (va..=vb).map(move |c| (r % height) * width + c));
                let bounds = range
                    .clone()
                    .map(|k| directions[k])
                    .reduce(Tangents::union)
                    .expect("the rectangle contains both patches")
                    .inverse();
                let bounds = if bounds.into_iter().all(UpperBound::is_finite) {
                    bounds
                } else if periodic {
                    return Err((i, j));
                } else {
                    let between: Vec<_> = range.map(|k| spans[k]).collect();
                    inverse_of_parts(&between, [spans[i], spans[j]]).ok_or((i, j))?
                };
                for (bound, value) in maximum.iter_mut().zip(bounds) {
                    *bound = bound.larger(value);
                }
            }
        }
        Ok(maximum)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::KnotVector;
    use pm_numerics::{Box2, CORRECTOR_TARGET, Vec2, Vec3};
    use std::sync::Arc;

    #[test]
    fn an_affine_map_has_the_same_inverse_across_a_join() {
        let v = Arc::new(KnotVector::clamped_uniform(1, 1).unwrap());
        let strip = |a: f64, b: f64| {
            let u = Arc::new(KnotVector::new(1, vec![a, a, b, b], false).unwrap());
            let points = [a, b]
                .into_iter()
                .flat_map(|x| [0.0, 1.0].map(|y| Vec3::new(2.0 * x, 0.5 * y, 1.0)))
                .collect();
            NurbsSurface::new(u, v.clone(), points, vec![]).unwrap()
        };
        let (a, b, whole) = (strip(0.0, 1.0), strip(1.0, 2.0), strip(0.0, 2.0));
        for bounds in [
            NurbsSurface::inverse_bounds(&[&a, &b]),
            NurbsSurface::inverse_bounds(&[&whole]),
        ] {
            for (bound, exact) in bounds.unwrap().into_iter().zip([0.5, 2.0]) {
                assert!(bound.value() >= exact && bound.value() - exact < CORRECTOR_TARGET);
            }
        }
    }

    #[test]
    fn a_wedge_whose_width_grows_a_thousandfold_over_one_row_is_settled_in_parts() {
        // (u, u v, u v / 8) for v from −1 to 1 and u from 1/1024 to 1, turned about z so that no partial lies along an
        // axis. The partials (1, v, v / 8) and (0, u, u / 8) enclose directions far apart over the whole row.
        let knots = |a: f64, b: f64, degree| {
            Arc::new(KnotVector::new(degree, [vec![a; degree + 1], vec![b; degree + 1]].concat(), false).unwrap())
        };
        let sheet = {
            let points = [1.0 / 1024.0, 1.0]
                .into_iter()
                .flat_map(|u| {
                    [-1.0, 1.0].map(|v| {
                        let (x, y) = (u, u * v);
                        Vec3::new(0.6 * x - 0.8 * y, 0.8 * x + 0.6 * y, y / 8.0)
                    })
                })
                .collect();
            NurbsSurface::new(knots(1.0 / 1024.0, 1.0, 1), knots(-1.0, 1.0, 1), points, vec![]).unwrap()
        };
        let whole = sheet.exact_patch(sheet.knot_range()).unwrap();
        assert!(!Tangents::over(&whole).inverse().into_iter().all(UpperBound::is_finite));
        let [u, v] = NurbsSurface::inverse_bounds(&[&sheet]).expect("the wedge does not meet itself");
        // At the thin end a step of v alone moves the point by u √(1 + 1/64).
        let thin = 1024.0 / pm_numerics::sqrt(1.0 + 1.0 / 64.0);
        assert!(u.is_finite() && u.value() >= 1.0, "{u:?}");
        assert!(v.is_finite() && v.value() >= thin, "{v:?}");
    }

    #[test]
    fn a_strip_that_meets_itself_within_one_row_is_not_settled_in_parts() {
        // A cubic loop drawn along z: 10 u² − 10 u + 1 = 0 gives the two places of u with the same point.
        let u = Arc::new(KnotVector::clamped_uniform(3, 1).unwrap());
        let v = Arc::new(KnotVector::clamped_uniform(1, 1).unwrap());
        let points = [(0.0, 0.0), (2.0, 2.0), (-1.0, 2.0), (1.0, 0.0)]
            .into_iter()
            .flat_map(|(x, y)| [0.0, 1.0].map(|z| Vec3::new(x, y, z)))
            .collect();
        let looped = NurbsSurface::new(u, v, points, vec![]).unwrap();
        assert_eq!(NurbsSurface::inverse_bounds(&[&looped]), Err((0, 0)));
    }

    #[test]
    fn a_row_that_ends_in_a_pole_is_left_out() {
        // The sector (u, u v) over two rows, at either end of u the point u = 0.
        let v = Arc::new(KnotVector::clamped_uniform(1, 1).unwrap());
        let net = |us: &[f64], sign: f64| {
            let knots = [vec![us[0]; 3], us.to_vec(), vec![us[us.len() - 1]; 3]].concat();
            let greville = crate::greville_abscissae(3, &knots, false);
            let u = KnotVector::new(3, knots, false).unwrap();
            let points = greville
                .into_iter()
                .flat_map(|u| [0.0, 1.0].map(|t| Vec3::new(u, sign * u * t, 0.0)))
                .collect();
            NurbsSurface::new(Arc::new(u), v.clone(), points, vec![]).unwrap()
        };
        for (whole, rest) in [([0.0, 1.0, 2.0], [1.0, 2.0]), ([-2.0, -1.0, 0.0], [-2.0, -1.0])] {
            let sign = whole[0] + whole[2];
            let [whole, rest] = [net(&whole, sign), net(&rest, sign)];
            let bounds = NurbsSurface::inverse_bounds(&[&whole]).expect("a sector is injective beside its tip");
            for (bound, alone) in bounds.into_iter().zip(NurbsSurface::inverse_bounds(&[&rest]).unwrap()) {
                assert!(
                    (bound.value() - alone.value()).abs() < CORRECTOR_TARGET,
                    "{bound:?} {alone:?}"
                );
            }
        }
    }

    #[test]
    fn a_regular_strip_can_return_to_itself() {
        // Extrude (3t², 3t³ − 3t), −1 ≤ t ≤ 1. The derivative never
        // vanishes, but the two ends of this open net have the same image.
        let u = Arc::new(KnotVector::clamped_uniform(3, 1).unwrap());
        let v = Arc::new(KnotVector::clamped_uniform(1, 1).unwrap());
        let controls = [(3.0, 0.0), (-1.0, 4.0), (-1.0, -4.0), (3.0, 0.0)];
        let points = controls
            .into_iter()
            .flat_map(|(x, y)| [Vec3::new(x, y, 0.0), Vec3::new(x, y, 1.0)])
            .collect();
        let net = NurbsSurface::new(u, v.clone(), points, vec![]).unwrap();
        // Bisect each quarter so that the hull next to the return
        // excludes both the midpoint and the shared end.
        let knots = Arc::new(KnotVector::clamped_uniform(3, 8).unwrap());
        let strips = net.refined(knots, v).unwrap();
        for (_, a, b) in strips.u_knots().intervals() {
            let span = strips
                .exact_patch(Box2::new(Vec2::new(a, 0.0), Vec2::new(b, 1.0)))
                .unwrap();
            let local = Tangents::over(&span);
            assert!(local.inverse().into_iter().all(|bound| bound.is_finite()));
        }
        let end = strips.u_knots().intervals().count() - 1;
        assert_eq!(NurbsSurface::inverse_bounds(&[&strips]), Err((0, end)));
    }
}
