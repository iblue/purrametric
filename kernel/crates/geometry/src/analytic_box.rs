//! Ranges of coordinates for the boxes of the analytic types, in closed form.
//!
//! Every analytic box is assembled per coordinate of space from two kinds of pieces: a conic arc c + p·cos t + q·sin t
//! over a range of t (a circle or an ellipse, also the rim of a surface of revolution), and a straight piece f·[a, b]
//! along a direction (the line of a cylinder, a plane spanned by two axes). Unbounded ranges are allowed for the
//! straight pieces; a zero factor contributes nothing even over an infinite range.

use pm_numerics::{Box2, Box3, Range, Vec2, Vec3};

use crate::wave::Wave;

/// The largest absolute value of each coordinate of the derivative of the conic arc c + cos t · p + sin t · q over
/// [t0, t1], exact up to rounding: the derivative −sin t · p + cos t · q is the arc cos t · q + sin t · (−p) about the
/// origin, whose coordinates range as [`Wave::range`] gives them. In space or in the parameter plane (N = 3 or 2) or
/// for a single coordinate (N = 1).
///
/// # Preconditions
/// t0 ≤ t1.
///
/// # Cost
/// O(N), as N calls of [`Wave::range`].
pub(crate) fn conic_derivative_extent<const N: usize>(
    p: impl Into<[f64; N]>,
    q: impl Into<[f64; N]>,
    t0: f64,
    t1: f64,
) -> [f64; N] {
    let (p, q) = (p.into(), q.into());
    std::array::from_fn(|k| Wave::new(0.0, q[k], -p[k]).range(t0, t1).largest_magnitude())
}

/// The box of the coordinate ranges of space.
pub(crate) fn box3(ranges: [Range; 3]) -> Box3 {
    Box3::new(
        Vec3::new(ranges[0].lo(), ranges[1].lo(), ranges[2].lo()),
        Vec3::new(ranges[0].hi(), ranges[1].hi(), ranges[2].hi()),
    )
}

/// The box of the coordinate ranges of the plane.
pub(crate) fn box2(ranges: [Range; 2]) -> Box2 {
    Box2::new(
        Vec2::new(ranges[0].lo(), ranges[1].lo()),
        Vec2::new(ranges[0].hi(), ranges[1].hi()),
    )
}

/// The coordinate ranges of the conic arc `center + cos t · p + sin t · q` over [t0, t1], exact; in space or in the
/// parameter plane (N = 3 or 2, from the type of the vectors).
///
/// # Preconditions
/// t0 ≤ t1.
pub(crate) fn conic_box<const N: usize>(
    center: impl Into<[f64; N]>,
    p: impl Into<[f64; N]>,
    q: impl Into<[f64; N]>,
    t0: f64,
    t1: f64,
) -> [Range; N] {
    let (center, p, q) = (center.into(), p.into(), q.into());
    std::array::from_fn(|k| Wave::new(center[k], p[k], q[k]).range(t0, t1))
}

/// The coordinate ranges of the segment `origin + s · direction` for s in [a, b], also unbounded; in space or in the
/// parameter plane (N = 3 or 2, from the type of the vectors).
pub(crate) fn segment<const N: usize>(
    origin: impl Into<[f64; N]>,
    direction: impl Into<[f64; N]>,
    a: f64,
    b: f64,
) -> [Range; N] {
    let (origin, direction) = (origin.into(), direction.into());
    std::array::from_fn(|k| Range::point(origin[k]).plus(Range::spanning(a, b).scaled(direction[k])))
}

/// The coordinate ranges of the segment `direction · s` for s in [a, b] (without an origin), also unbounded.
pub(crate) fn sweep3(direction: Vec3, a: f64, b: f64) -> [Range; 3] {
    std::array::from_fn(|k| Range::spanning(a, b).scaled(direction.component(k)))
}

/// The componentwise Minkowski sum of two sets of coordinate ranges.
pub(crate) fn plus3(a: [Range; 3], b: [Range; 3]) -> [Range; 3] {
    std::array::from_fn(|k| a[k].plus(b[k]))
}

/// The componentwise union of two sets of coordinate ranges.
pub(crate) fn union3(a: [Range; 3], b: [Range; 3]) -> [Range; 3] {
    std::array::from_fn(|k| a[k].union(b[k]))
}

/// The coordinate ranges of a box, the inverse of [`box3`].
///
/// # Preconditions
/// The box is not empty.
pub(crate) fn ranges3(b: &Box3) -> [Range; 3] {
    std::array::from_fn(|k| Range::new(b.min.component(k), b.max.component(k)))
}

/// The coordinate ranges of the products f · x for f in `factor` and x in `ranges`, rounded outward ([`Range::times`]).
pub(crate) fn times3(factor: Range, ranges: [Range; 3]) -> [Range; 3] {
    ranges.map(|r| factor.times(r))
}

/// The range of d · x for x in the coordinate ranges `ranges`, rounded outward: the sum of the coordinates scaled by
/// those of `d`.
pub(crate) fn dot3(d: Vec3, ranges: [Range; 3]) -> Range {
    ranges[0]
        .scaled(d.x)
        .plus(ranges[1].scaled(d.y))
        .plus(ranges[2].scaled(d.z))
}

#[cfg(test)]
mod tests {
    use pm_numerics::sin_cos;

    use super::*;

    #[test]
    fn conic_box_takes_its_dimension_from_the_vectors() {
        let (t0, t1) = (-0.4, 2.0);
        let planar = conic_box(Vec2::new(1.0, 2.0), Vec2::new(3.0, 0.5), Vec2::new(-0.5, 2.0), t0, t1);
        let spatial = conic_box(
            Vec3::new(1.0, 2.0, 7.0),
            Vec3::new(3.0, 0.5, 0.0),
            Vec3::new(-0.5, 2.0, 0.0),
            t0,
            t1,
        );
        assert_eq!(planar[..], spatial[..2]);
        assert_eq!(spatial[2], Range::point(7.0));
        assert_eq!(planar[0], Wave::new(1.0, 3.0, -0.5).range(t0, t1));
    }

    #[test]
    fn segment_takes_its_dimension_from_the_vectors() {
        let planar = segment(Vec2::new(1.0, 2.0), Vec2::new(-2.0, 0.5), 1.0, 3.0);
        // Each holds the exact range, rounded outward by a step at most.
        for (r, (lo, hi)) in planar.iter().zip([(-5.0, -1.0), (2.5, 3.5)]) {
            assert_eq!(r.union(Range::new(lo, hi)), *r, "{r:?}");
            assert!(r.lo() >= f64::next_down(lo) && r.hi() <= f64::next_up(hi), "{r:?}");
        }
        let spatial = segment(Vec3::new(1.0, 2.0, 0.0), Vec3::new(-2.0, 0.5, 0.0), 1.0, 3.0);
        assert_eq!(spatial[..2], planar[..]);
        let unbounded = segment(Vec2::ZERO, Vec2::new(0.0, 1.0), f64::NEG_INFINITY, 0.0);
        assert_eq!(unbounded, [Range::point(0.0), Range::new(f64::NEG_INFINITY, 0.0)]);
    }

    #[test]
    fn the_extent_of_the_derivative_of_an_arc_is_that_of_sampled_derivatives() {
        let (p, q) = ([2.0, -1.0, 0.5], [0.3, 1.5, -2.0]);
        for (t0, t1) in [(0.0, 0.5), (-1.0, 2.5), (0.0, 7.0)] {
            let extent = conic_derivative_extent(p, q, t0, t1);
            let mut sampled = [0.0_f64; 3];
            for k in 0..=1000 {
                let t = t0 + (t1 - t0) * k as f64 / 1000.0;
                let (s, c) = sin_cos(t);
                for i in 0..3 {
                    sampled[i] = sampled[i].max((-s * p[i] + c * q[i]).abs());
                }
            }
            for i in 0..3 {
                assert!(extent[i] >= sampled[i] - 1e-15, "{extent:?} against {sampled:?}");
                assert!(extent[i] <= sampled[i] * (1.0 + 1e-5), "{extent:?} against {sampled:?}");
            }
        }
    }
}
