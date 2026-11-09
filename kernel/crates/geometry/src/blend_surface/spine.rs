//! The place on the curve M of the centres of the circles of a blend surface nearest to a point
//! ([`BlendSurface::spine_foot`]), the foot of the distance from M by which a blend of constant radius enters a search
//! as a signed distance of space ([`BlendSurface::tube_distance`]).
//!
//! Over a span of the fit M is a quintic polynomial in u with its Bézier points B₀ … B₅, so the squared distance
//! s(u) = |M(u) − q|² from a point q is a polynomial of degree ten, whose Bernstein coefficients over the span follow
//! from the scalar products of the differences Dᵢ = Bᵢ − q alone ([`squared_distance`]). Their least bounds s over the
//! span from below, the first and the last are its values at the ends, and the differences of neighbouring ones are
//! the coefficients of s′: where they change their sign once, from below zero to above, s has a single minimum inside,
//! which Newton on s′ finds; where they do not change it, the minimum lies at an end. The search is exact on the fit
//! and needs no evaluation of the cross sections but at the foot found.

use std::cmp::Ordering;

use pm_numerics::{
    Range, Roots, Vec3, bernstein_split_left, bernstein_split_right, bernstein_value_and_slope, compare_exact,
    larger_exact, largest_exact, same_parameter, smaller_exact, smallest_exact, sqrt,
};

use super::BlendSurface;
use super::nearest::SpanIndex;
use crate::pieces::{PIECE_DEGREE, PIECE_POINTS};

/// The degree of the squared distance of a point from a piece of the centres: twice that of the piece.
const SQUARED_DEGREE: usize = 2 * PIECE_DEGREE;

/// The number of Bernstein coefficients of [`SQUARED_DEGREE`].
const SQUARED_POINTS: usize = SQUARED_DEGREE + 1;

/// A bound of the rounding of a Bernstein coefficient of the squared distance over a part of a span, in units of
/// ε · max |Dᵢ|² (ε the spacing of `f64` at 1): each coefficient sums up to six scalar products of three products each
/// with their binomial weights, about twenty roundings, and every halving of a part adds the rounding of the convex
/// combinations of de Casteljau, ten levels each, which never amplify; a part found after some forty halvings has
/// gathered about four hundred. The next power of two above that count.
const SQUARED_ROUNDING: f64 = 512.0;

/// A part of a span of the centres in the search for the foot: the Bernstein coefficients `c` of the squared distance
/// over it, its range [t0, t1] in the parameter τ ∈ [0, 1] of the span it was cut from.
#[derive(Clone, Copy, Debug)]
struct Part {
    c: [f64; SQUARED_POINTS],
    t0: f64,
    t1: f64,
}

/// The search of [`BlendSurface::spine_foot`] for one point: the point q in the space of the definition, the target
/// accuracy, and the best candidate so far, (u, squared distance).
struct Foot {
    q: Vec3,
    accuracy: f64,
    best: Option<(f64, f64)>,
}

impl BlendSurface {
    /// The place u over the range `us` where the centre M(u) of the circle of the cross section lies nearest to `p`,
    /// and that distance, exact on the fit (see the module).
    ///
    /// The spans of the fit over the range are taken by the distance of the box of their centres from the point,
    /// nearest first ([`pm_numerics::BoxTree::nearest_first`]), until a box lies beyond the best candidate plus
    /// `accuracy`. A span (cut to the range where the range ends inside it) is searched on the Bernstein coefficients
    /// of the squared distance over it ([`squared_distance`]): left out where their least lies beyond the best plus
    /// `accuracy` (and the bound of their rounding, [`SQUARED_ROUNDING`]); its ends are candidates; where the
    /// coefficients of s′ change their sign once from below zero to above, the root of s′ found by Newton, safeguarded
    /// by bisection ([`Roots::find_in`]), to `accuracy` times the speed of M along the part, is a candidate; where they
    /// change it more often, the part is halved by de Casteljau and both halves searched alike, until the end nearer to
    /// the point lies within `accuracy` of the least coefficient or the part is no wider than the parameter resolution,
    /// where its middle is a candidate. The smallest distance wins, on equal distances the smallest u, so that the
    /// order of the spans does not matter. A range without width has its one centre. Where the range meets no span (it
    /// lies beyond the fit, whose evaluation clamps to the cross section at its end), the ends of the range are the
    /// candidates.
    ///
    /// Decision: the polynomial squared distance on the Bézier points of the centres, not the search over the arcs of
    /// [`BlendSurface::nearest`] with the distance from the centre. That search bounds a span by the distance at its
    /// middle less the speed times half its width and decides it by samples of the slope at the ends and up to seven
    /// halvings, each an evaluation of all thirteen coordinates of the fit with their derivatives: on the rounds of
    /// crossed revolved arc segments and of a spindle it was a quarter of all instructions, called for every value of
    /// the tube distance along the rims of the way along the cross sections. The distance from an arc is no polynomial,
    /// the one from the centres is, and its Bernstein form bounds it from below and isolates its minima exactly.
    /// Rejected: a foot warm-started from the previous point of a rim, which needs the same bounds of every other span
    /// to be the nearest.
    ///
    /// # Preconditions
    /// `us` is finite; `accuracy` > 0.
    ///
    /// # Cost
    /// The chunks over the range (an allocation) and a walk over the tree of the boxes of the centres of their spans (a
    /// queue each), typically the spans within about a radius of the point; per span searched 21 scalar products, and
    /// per halving two steps of de Casteljau on eleven numbers; a root search of a few evaluations of the degree-nine
    /// slope per minimum; one evaluation of the fit at the foot. The first search over a chunk builds its spans
    /// ([`SpanIndex::new`]).
    pub fn spine_foot(&self, p: Vec3, us: Range, accuracy: f64) -> (f64, f64) {
        let q = self.placement.inverse().apply_point(p);
        let (u, centre) = self.spine_centre(q, us, accuracy);
        (u, q.dist(centre))
    }

    /// The place u of [`BlendSurface::spine_foot`] for the point `q` in the space of the definition, and the centre
    /// M(u) there, exact on the fit: what the foot and the tube distance ([`BlendSurface::tube_distance`]) take.
    ///
    /// # Preconditions
    /// As for [`BlendSurface::spine_foot`].
    ///
    /// # Cost
    /// As for [`BlendSurface::spine_foot`].
    pub(super) fn spine_centre(&self, q: Vec3, us: Range, accuracy: f64) -> (f64, Vec3) {
        let (u0, u1) = us.ends();
        assert!(
            u0.is_finite() && u1.is_finite(),
            "the foot on the centres of a blend surface is sought in a finite range, got {us:?}"
        );
        assert!(
            compare_exact(accuracy, 0.0, "an accuracy as given, checked as the precondition") == Ordering::Greater,
            "the accuracy of the foot on the centres is positive, got {accuracy}"
        );
        if compare_exact(u0, u1, "the bounds of the range of u as given") == Ordering::Equal {
            // A range without width (a cross section): its one centre.
            return (u0, self.local_circle(u0).centre);
        }
        let mut foot = Foot {
            q,
            accuracy,
            best: None,
        };
        for (fit, shift) in self.chunks_over(u0, u1) {
            let index = fit.spans.get_or_build(|| SpanIndex::new(fit, self.is_chord()));
            for k in index.centre_tree.nearest_first(q) {
                let span = &index.spans[k];
                if foot.excludes_distance(span.centres.distance_to(q)) {
                    break;
                }
                foot.span(index, k, shift, us);
            }
        }
        if foot.best.is_none() {
            // The range of u lies wholly beyond the fit, whose evaluation clamps to the cross section at its end.
            for u in [u0, u1] {
                let d = q.dist(self.local_circle(u).centre);
                foot.consider(u, d * d);
            }
        }
        let (u, _) = foot.best.expect("a span of the range or its ends give a candidate");
        (u, self.local_circle(u).centre)
    }
}

/// [lo, hi] cut to the range `us`, of the same parameter; empty where the cut has no width: its place belongs to the
/// span beside it.
fn cut(lo: f64, hi: f64, us: Range) -> Option<(f64, f64)> {
    let (u0, u1) = us.ends();
    let a = larger_exact(
        lo,
        u0,
        "a span cut to the range of u, of the same parameter; a tie changes nothing",
    );
    let b = smaller_exact(
        hi,
        u1,
        "a span cut to the range of u, of the same parameter; a tie changes nothing",
    );
    (compare_exact(a, b, "the ends of a span cut to the range of u, of the same parameter") == Ordering::Less)
        .then_some((a, b))
}

/// The binomial coefficient n over k, for the weights of [`PAIR_WEIGHTS`] at compile time.
const fn choose(n: usize, k: usize) -> u64 {
    let mut out: u64 = 1;
    let mut i = 0;
    while i < k {
        // Exact: the product of i + 1 consecutive numbers is divisible by (i + 1)!.
        out = out * (n - i) as u64 / (i + 1) as u64;
        i += 1;
    }
    out
}

/// The weights of the products Dᵢ · Dⱼ in the coefficient i + j of the squared distance ([`squared_distance`]):
/// binom(5, i) · binom(5, j) / binom(10, i + j), twice for i ≠ j, where (i, j) and (j, i) give the same term, zero below
/// the diagonal.
const PAIR_WEIGHTS: [[f64; PIECE_POINTS]; PIECE_POINTS] = {
    let mut w = [[0.0; PIECE_POINTS]; PIECE_POINTS];
    let mut i = 0;
    while i < PIECE_POINTS {
        let mut j = i;
        while j < PIECE_POINTS {
            let pairs = if i == j { 1 } else { 2 };
            w[i][j] = (pairs * choose(PIECE_DEGREE, i) * choose(PIECE_DEGREE, j)) as f64
                / choose(SQUARED_DEGREE, i + j) as f64;
            j += 1;
        }
        i += 1;
    }
    w
};

/// The Bernstein coefficients over [0, 1] of the squared distance |B(τ) − q|² of the point `q` from the quintic with
/// the Bézier points `points`, and the largest |Bᵢ − q|²: with Dᵢ = Bᵢ − q, the product of the polynomial with itself
/// has the coefficients c_k = Σ_{i+j=k} binom(5, i) · binom(5, j) / binom(10, k) · Dᵢ · Dⱼ ([`PAIR_WEIGHTS`]).
///
/// # Cost
/// 21 scalar products and weighted sums, no allocation.
fn squared_distance(points: &[Vec3; PIECE_POINTS], q: Vec3) -> ([f64; SQUARED_POINTS], f64) {
    let d = points.map(|b| b - q);
    let mut c = [0.0; SQUARED_POINTS];
    for i in 0..PIECE_POINTS {
        for j in i..PIECE_POINTS {
            c[i + j] += d[i].dot(d[j]) * PAIR_WEIGHTS[i][j];
        }
    }
    let largest = largest_exact(
        d.iter().map(|x| x.dot(*x)),
        0.0,
        "squared lengths of one net, the largest of which bounds them; a tie changes nothing",
    );
    (c, largest)
}

impl Foot {
    /// Keeps the better of the best candidate and (`u`, `squared`): the smaller squared distance, on equal ones the
    /// smaller u, compared exactly, so that the winner does not depend on the order of the candidates; a value rounded
    /// below zero counts as zero.
    fn consider(&mut self, u: f64, squared: f64) {
        // A value of the Bernstein form rounds below zero where the point lies on the centres.
        let squared = larger_exact(squared, 0.0, "a squared length is not negative; a tie changes nothing");
        let replace = self.best.is_none_or(|(b, bs)| {
            compare_exact(
                squared,
                bs,
                "the nearer of candidates, a total order with u so that their order does not matter",
            )
            .then(compare_exact(
                u,
                b,
                "candidates at equal distances, ordered by u so that their order does not matter",
            )) == Ordering::Less
        });
        if replace {
            self.best = Some((u, squared));
        }
    }

    /// True if a lower bound `reach` of the distance over a part lies beyond the best candidate plus the accuracy, so
    /// that the part holds no candidate that could win.
    fn excludes_distance(&self, reach: f64) -> bool {
        self.best.is_some_and(|(_, bs)| {
            compare_exact(
                reach,
                sqrt(bs) + self.accuracy,
                "a bound of the distance against the best candidate with the accuracy as margin for the rounding of \
                 the bound: only a part beyond it holds no better candidate",
            ) == Ordering::Greater
        })
    }

    /// True if a lower bound `least` of the squared distance over a part, rounded by at most `rounding`, lies beyond
    /// the square of the best candidate plus the accuracy.
    fn excludes_squared(&self, least: f64, rounding: f64) -> bool {
        self.best.is_some_and(|(_, bs)| {
            let reach = sqrt(bs) + self.accuracy;
            compare_exact(
                least - rounding,
                reach * reach,
                "a bound of the squared distance less its rounding against the best candidate with the accuracy as \
                 margin: only a part beyond it holds no better candidate",
            ) == Ordering::Greater
        })
    }

    /// Searches span `k` of `index`, whose parameter is that of the surface moved by `shift`, cut to `us`.
    fn span(&mut self, index: &SpanIndex, k: usize, shift: f64, us: Range) {
        let bound = &index.spans[k];
        let (lo, hi) = (bound.lo + shift, bound.hi + shift);
        let Some((a, b)) = cut(lo, hi, us) else {
            return;
        };
        let mut points = index.centre_points[k];
        // A span cut to the range: de Casteljau at both cuts, in the parameter of the span.
        if compare_exact(a, lo, "a span cut to the range: an equal end is the end of the span") == Ordering::Greater {
            bernstein_split_right(&mut points, (a - lo) / (hi - lo));
        }
        if compare_exact(b, hi, "a span cut to the range: an equal end is the end of the span") == Ordering::Less {
            bernstein_split_left(&mut points, (b - a) / (hi - a));
        }
        let (c, largest) = squared_distance(&points, self.q);
        // A bound of |dB/dτ| over the cut span: the degree times the longest difference of its Bézier points.
        let speed = PIECE_DEGREE as f64
            * sqrt(largest_exact(
                points.windows(2).map(|w| (w[1] - w[0]).dot(w[1] - w[0])),
                0.0,
                "squared differences of one net, the largest of which bounds them; a tie changes nothing",
            ));
        let rounding = SQUARED_ROUNDING * f64::EPSILON * largest;
        self.part(&Part { c, t0: 0.0, t1: 1.0 }, (a, b), speed, rounding);
    }

    /// Searches the part `part` of a span cut to [a, b] (`range`), over which |dB/dτ| ≤ `speed` in the parameter of the
    /// span, its coefficients rounded by at most `rounding`; see [`BlendSurface::spine_foot`].
    fn part(&mut self, part: &Part, range: (f64, f64), speed: f64, rounding: f64) {
        let (a, b) = range;
        let at = |t: f64| a + (b - a) * t;
        let c = &part.c;
        self.consider(at(part.t0), c[0]);
        self.consider(at(part.t1), c[SQUARED_DEGREE]);
        let least = smallest_exact(
            c.iter().copied(),
            f64::INFINITY,
            "coefficients of one polynomial, the least of which bounds it; a tie changes nothing",
        );
        if self.excludes_squared(least, rounding) {
            return;
        }
        // The coefficients of s′ up to the factor of the degree: their signs, zeros left out.
        let mut slope = [0.0; SQUARED_DEGREE];
        for (k, s) in slope.iter_mut().enumerate() {
            *s = c[k + 1] - c[k];
        }
        let mut changes = 0;
        let mut last = Ordering::Equal;
        for &s in &slope {
            let sign = Roots::sign(s);
            if sign != Ordering::Equal {
                if last != Ordering::Equal && sign != last {
                    changes += 1;
                }
                last = sign;
            }
        }
        if changes == 0 {
            // Monotone over the part: the minimum lies at an end, a candidate already.
            return;
        }
        if changes == 1 {
            let falls = slope.iter().map(|&s| Roots::sign(s)).find(|&s| s != Ordering::Equal) == Some(Ordering::Less);
            if !falls {
                // A maximum inside: the minimum lies at an end.
                return;
            }
            // s′ = SQUARED_DEGREE · Σ slope_k B_k; |s′| = 2 |(B − q) · dB/dτ| below 2 · accuracy · speed over the part
            // places the foot within the accuracy along M.
            let width = part.t1 - part.t0;
            let target = 2.0 * self.accuracy * speed * width / SQUARED_DEGREE as f64;
            let ends = (slope[0], slope[SQUARED_DEGREE - 1]);
            if Roots::brackets(ends.0, ends.1)
                && let Ok(t) = Roots::find_in(|t| bernstein_value_and_slope(&slope, t), 0.0, 1.0, target)
            {
                let (value, _) = bernstein_value_and_slope(c, t);
                self.consider(at(part.t0 + width * t), value);
                return;
            }
        }
        let middle = (part.t0 + part.t1) / 2.0;
        let nearer = smallest_exact(
            [c[0], c[SQUARED_DEGREE]],
            f64::INFINITY,
            "the values at the ends of a part, the smaller of which is a candidate; a tie changes nothing",
        );
        // Known within the accuracy: no point of the part lies nearer than its least coefficient, and an end within
        // the accuracy of that is a candidate.
        let known = compare_exact(
            sqrt(nearer) - sqrt(larger_exact(least - rounding, 0.0, "a squared length is not negative")),
            self.accuracy,
            "the gap between a candidate and the bound of a part against the accuracy the foot is sought to",
        ) != Ordering::Greater;
        if known || same_parameter(at(part.t0), at(part.t1)) {
            if !known {
                let (value, _) = bernstein_value_and_slope(c, 0.5);
                self.consider(at(middle), value);
            }
            return;
        }
        let (mut left, mut right) = (part.c, part.c);
        bernstein_split_left(&mut left, 0.5);
        bernstein_split_right(&mut right, 0.5);
        self.part(
            &Part {
                c: left,
                t0: part.t0,
                t1: middle,
            },
            range,
            speed,
            rounding,
        );
        self.part(
            &Part {
                c: right,
                t0: middle,
                t1: part.t1,
            },
            range,
            speed,
            rounding,
        );
    }
}

#[cfg(test)]
mod tests {
    use std::f64::consts::PI;

    use super::super::tests::{closed_rim, folding, growing, rim_round};
    use super::*;
    use crate::eval::SurfaceEval;
    use crate::surface::Surface;
    use crate::test_support::motion;

    /// The accuracy of the feet compared: a thousandth of the linear resolution.
    const ACCURACY: f64 = 1e-9;

    /// The distance from the centres by brute force: the least over a fine grid of u, refined by golden sections in
    /// the cell of the least sample.
    fn sampled(s: &BlendSurface, p: Vec3, us: Range) -> f64 {
        let steps = 4000;
        let (u0, u1) = us.ends();
        let d = |u: f64| p.dist(s.circle(u).centre);
        let mut best = (u0, d(u0));
        for i in 0..=steps {
            let u = u0 + (u1 - u0) * f64::from(i) / f64::from(steps);
            let x = d(u);
            if x < best.1 {
                best = (u, x);
            }
        }
        let h = (u1 - u0) / f64::from(steps);
        let (mut a, mut b) = ((best.0 - h).max(u0), (best.0 + h).min(u1));
        for _ in 0..100 {
            let (m1, m2) = (a + (b - a) * 0.382, a + (b - a) * 0.618);
            if d(m1) < d(m2) {
                b = m2;
            } else {
                a = m1;
            }
        }
        best.1.min(d((a + b) / 2.0))
    }

    /// Points about the centres of `s` over `us`: on them, off them by less and by more than the radius, and far away.
    fn points_about(s: &BlendSurface, us: Range) -> Vec<Vec3> {
        let (u0, u1) = us.ends();
        let mut out = Vec::new();
        for i in 0..=6 {
            let u = u0 + (u1 - u0) * f64::from(i) / 6.0;
            let c = s.circle(u);
            out.push(c.centre);
            for (k, scale) in [0.3, 1.0, 2.5, 40.0].into_iter().enumerate() {
                let v = f64::from(i as u32 + k as u32) * 0.9;
                out.push(c.at(v) + (c.at(v) - c.centre) * (scale - 1.0) + Vec3::new(0.1, -0.2, 0.05) * scale);
            }
        }
        out
    }

    #[test]
    fn the_foot_on_the_centres_is_the_nearest_of_fine_samples() {
        for s in [growing(), rim_round(), closed_rim(), folding()] {
            let (t0, t1) = s.range();
            for us in [
                Range::new(t0, t1),
                Range::new(t0 + 0.3 * (t1 - t0), t0 + 0.55 * (t1 - t0)),
            ] {
                for p in points_about(&s, us) {
                    let (u, d) = s.spine_foot(p, us, ACCURACY);
                    assert!(us.lo() <= u && u <= us.hi(), "{u} in {us:?}");
                    assert!(
                        (d - p.dist(s.circle(u).centre)).abs() < 1e-12,
                        "the distance at the foot"
                    );
                    let general = sampled(&s, p, us);
                    assert!(
                        d <= general + 1e-9,
                        "{d} against the samples {general} at {p:?} over {us:?}"
                    );
                }
            }
        }
    }

    #[test]
    fn a_closed_blend_has_its_foot_beyond_its_first_period_and_a_range_without_width_its_place() {
        let s = closed_rim();
        let (t0, t1) = s.range();
        let period = t1 - t0;
        let us = Range::new(t0 + 0.8 * period, t0 + 1.6 * period);
        for p in points_about(&s, us) {
            let (u, d) = s.spine_foot(p, us, ACCURACY);
            assert!(us.lo() <= u && u <= us.hi(), "{u} in {us:?}");
            assert!(d <= sampled(&s, p, us) + 1e-9);
        }
        let at = t0 + 0.25 * period;
        let p = s.circle(at).at(PI / 3.0);
        let (u, d) = s.spine_foot(p, Range::new(at, at), ACCURACY);
        assert_eq!(u, at);
        assert!((d - p.dist(s.circle(at).centre)).abs() < 1e-12);
    }

    #[test]
    fn a_placed_blend_has_the_foot_of_the_unplaced_one_moved() {
        let s = rim_round();
        let moved = s.transformed(&motion());
        let Surface::Blend(placed) = &moved else {
            unreachable!("a transformed blend stays a blend")
        };
        let us = Range::new(s.range().0, s.range().1);
        for p in points_about(&s, us) {
            let (u, d) = s.spine_foot(p, us, ACCURACY);
            let (w, e) = placed.spine_foot(motion().apply_point(p), us, ACCURACY);
            assert!((d - e).abs() < 1e-9, "{d} against {e}");
            assert!((u - w).abs() < 1e-6 || (d - p.dist(s.circle(w).centre)).abs() < 1e-9);
        }
    }

    #[test]
    fn the_squared_distance_of_a_net_is_that_of_its_curve() {
        // The special case against the general one: the Bernstein form against the distance of the de Casteljau point.
        let points = [
            Vec3::new(0.0, 0.0, 0.0),
            Vec3::new(1.0, 2.0, 0.5),
            Vec3::new(2.0, -1.0, 1.0),
            Vec3::new(3.0, 0.5, -1.0),
            Vec3::new(4.0, 1.0, 0.0),
            Vec3::new(5.0, 0.0, 2.0),
        ];
        let q = Vec3::new(2.5, 3.0, -1.0);
        let (c, largest) = squared_distance(&points, q);
        for i in 0..=20 {
            let t = f64::from(i) / 20.0;
            let (value, _) = bernstein_value_and_slope(&c, t);
            let (point, _) = bernstein_value_and_slope(&points, t);
            assert!((value - point.dist(q) * point.dist(q)).abs() < 1e-12, "{t}");
            assert!(c.iter().copied().fold(f64::INFINITY, f64::min) <= value + 1e-12);
        }
        assert_eq!(largest, points.iter().map(|b| (*b - q).dot(*b - q)).fold(0.0, f64::max));
    }
}
