//! Bounds for the inverse of a polynomial Surface over a sequence of
//! consecutive knot domains, including across a periodic seam.

use crate::{NurbsSurface, Patch};
use pm_numerics::{Box3, BoxTree, LINEAR_RESOLUTION, LowerBound, Range, UpperBound, cross_of_ranges, equal_exact};

/// Coordinate bounds on the partials over one or more complete spans.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Tangents(pub(crate) [[Range; 3]; 2]);

impl Tangents {
    fn over(span: &Patch) -> Self {
        Self([true, false].map(|u| span.partial_directions(u)))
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
    /// Where the net closes in a pole at an end in u, two parameters of
    /// the pole are one point, and the second bound holds for |Δv| times
    /// the share, from 0 to 1, that the width of the net keeps between
    /// the two points.
    ///
    /// # Preconditions
    /// One polynomial net or a nonempty sequence of open polynomial
    /// nets with consecutive longitudinal domains and identical shared
    /// control rows. Only a single net may be periodic, in u.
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
    /// O(n) storage. Reuse one buffer for the box searches.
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
        let height: usize = nets.iter().map(|n| n.u_knots().intervals().count()).sum();
        let mut boxes = Vec::with_capacity(width * height);
        let mut directions = Vec::with_capacity(width * height);
        for &net in nets {
            for (_, u, _) in net.u_knots().intervals() {
                for span in net.patch_row(u) {
                    boxes.push(Box3::from_points(span.hull()));
                    directions.push(Tangents::over(&span));
                }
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
                    .map(|k| directions[k])
                    .reduce(Tangents::union)
                    .expect("the rectangle contains both patches");
                for (bound, value) in maximum.iter_mut().zip(bounds.inverse()) {
                    if !value.is_finite() {
                        return Err((i, j));
                    }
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
