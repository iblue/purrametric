//! What the sides of a grid do over lengths as long as the fill is wide: the part of them that the surface they span
//! carries from one side to the opposite one (see `spanned`).
//!
//! A side may have detail that is short against the width of the fill: the jump of the curvature where a line runs into
//! an arc, the change of curvature at a knot of a profile, a small round. The spanned surface runs along both sides at
//! every place between them, so it would show such detail across the whole fill. Detail of the length l belongs to the
//! fill only down to a depth of about l below its side, and that is how the energy of the fill lets it fade when what the
//! energy counts from is without it. So the rule has one length, the width of the fill at a place, the way to the
//! opposite side:
//!
//! 1. The *course* of a side is the curve between its ends whose second derivative is that of the side, smoothed
//!    [`PASSES`] times: each pass takes f to the solution g of g − (a² g')' = f with g' = 0 at the ends, where the length
//!    a is a fixed part of the width ([`SMOOTHED`]). Such a pass weighs f with a kernel that is positive and falls off to
//!    both sides, exp(−|x| / a) / 2a where a is constant, so that g never has more turning points than f and stays
//!    between its extremes: **the curvature of the course has no wave that the side does not have**. Of a wave on the
//!    side the course keeps nearly all where it is long against the width, half where it is as long, so that each of its
//!    two bumps is as long as the fill is deep, and less with the sixth power where it is shorter. A side that is a
//!    parabola is its own course.
//! 2. The *detail*, what the side has beyond its course, stays out of the spanned surface, except where the opposite side
//!    has the same: then it belongs to the shape (an extruded profile, the edges of a prism), and the surface keeps it.
//!    Two details are the same as far as their second derivatives are proportional ([`SAME`]) and of comparable size
//!    against the length of their sides ([`AGREEMENT`]), so that a section that tapers is the same, over the width of the
//!    fill about a place, in space or once one is turned as the sides turn along the two others.
//!
//! Whether two details are the same is judged by the points of the boundary itself at the same places of both sides, not
//! by the splines of the grid that follow it, which miss each side in their own way. The width, the course and the agreement follow the sides
//! without a jump, so the spanned surface does, too.

use std::cmp::Ordering;
use std::f64::consts::TAU;

use pm_numerics::{
    LINEAR_RESOLUTION, Mat3, SolveError, Vec3, compare_exact, equal_exact, larger_exact, largest_exact, sqrt,
};

use super::spanned::{AGREEMENT, Turns, from_to};
use super::spline_ls::{Axis, Grid, Rule, folded};
use super::support::{Banded, V3};

/// How often the second derivative of a side is smoothed. Three passes take a wave of the wave number k down by
/// (1 + a² k²)³, with the sixth power of k as the energy of the third derivatives does.
const PASSES: usize = 3;

/// The square of the length a of a pass over that of width / 2π: the third root of 2 less 1, with which the passes keep
/// half of a wave as long as the fill is wide.
const SMOOTHED: f64 = 0.259_921_049_894_873_2;

/// The proportion of the details of two opposite sides from which on they are the same, not at all below the first value
/// and in full from the second: the sum of the products of their second derivatives over the root of the product of the
/// sums of their squares, 1 where one is a multiple of the other. The first value is what two equal jumps of the
/// curvature a hundredth of the width of the fill apart have in common, once their courses are taken off (1 − 11.6 m for
/// jumps m of the width apart). Carried, two jumps farther apart would lie across the whole fill as two lines beside each
/// other; two nearer ones are one line, a little less sharp than on its side.
const SAME: (f64, f64) = (0.89, 1.0);

/// Of the second derivatives of two details at a place, times what the place weighs: the squares of the first and of the
/// second, their product, and their product with the first one turned to the second.
type Products = [f64; 4];

/// A place along the sides: a point of a rule for the integrals along them.
struct Place {
    /// Its parameter.
    at: f64,
    /// How much of the axis it stands for, above 0.
    weight: f64,
    /// Its number in the rule.
    point: usize,
    /// The way from one side to the other there, in the parameter of the axis.
    width: f64,
}

/// Two opposite sides of a grid along one of its axes.
///
/// Invariant: the places ascend, and there are some; every list per side has one entry per place. Established by
/// [`Sides::new`].
struct Sides<'a> {
    grid: &'a Grid,
    axis: usize,
    /// The functions of the axis at the points of a rule that integrates the product of two of them exactly.
    rule: Axis,
    places: Vec<Place>,
    /// Per side its length.
    lengths: [f64; 2],
    /// Per side its points at the places less the chord between its ends, round a closed axis the points themselves.
    departures: [Vec<Vec3>; 2],
}

impl<'a> Sides<'a> {
    /// The sides of a grid along the axis 0 (u) or 1 (v) through the points `of` gives for the side at the start of the
    /// other axis (0) and the one at its end (1), at a parameter of the axis; none where both have no length.
    fn new(grid: &'a Grid, axis: usize, of: &dyn Fn(usize, f64) -> Vec3) -> Option<Sides<'a>> {
        let rule = grid.axis(axis, Rule::whole(grid.p + 1, 2));
        let closed = axis == 0 && grid.period.is_some();
        let knots = grid.range_knots(axis);
        let (start, end) = (knots[0], knots[knots.len() - 1]);
        // (between equal knots lies an interval of no length, whose points stand for nothing)
        let places = rule
            .weights()
            .into_iter()
            .enumerate()
            .filter(|(_, weight)| *weight > 0.0);
        let mut places: Vec<Place> = places
            .map(|(point, weight)| Place {
                at: rule.x[point],
                weight,
                point,
                width: 0.0,
            })
            .collect();
        let ends = [0, 1].map(|side| [of(side, start), of(side, end)]);
        let points = [0, 1].map(|side| places.iter().map(|place| of(side, place.at)).collect::<Vec<Vec3>>());
        let lengths = [0, 1].map(|side| {
            let mut last = ends[side][0];
            let steps = points[side].iter().chain([&ends[side][1]]).map(|&point| {
                let step = (point - last).length();
                last = point;
                step
            });
            steps.sum::<f64>()
        });
        let mean = 0.5 * (lengths[0] + lengths[1]);
        if equal_exact(&mean, &0.0, "a sum of lengths, exactly 0 where every one is") {
            return None;
        }
        for (place, (&from, &to)) in places.iter_mut().zip(points[0].iter().zip(&points[1])) {
            place.width = (to - from).length() * (end - start) / mean;
        }
        let departures = [0, 1].map(|side| {
            let chord = |place: &Place| {
                let share = (place.at - start) / (end - start);
                if closed {
                    Vec3::ZERO
                } else {
                    ends[side][0] * (1.0 - share) + ends[side][1] * share
                }
            };
            places
                .iter()
                .zip(&points[side])
                .map(|(place, &point)| point - chord(place))
                .collect()
        });
        Some(Sides {
            grid,
            axis,
            rule,
            places,
            lengths,
            departures,
        })
    }

    /// The distinct functions of the axis.
    fn count(&self) -> usize {
        if self.axis == 0 {
            self.grid.functions_u()
        } else {
            self.grid.cv
        }
    }

    /// Where function i stands in the systems along the axis ([`Grid::folded`]).
    fn index(&self, i: usize) -> usize {
        if self.axis == 0 { self.grid.folded(i) } else { i }
    }

    fn closed(&self) -> bool {
        self.axis == 0 && self.grid.period.is_some()
    }

    /// The parameter `off` less a place of the axis, round a closed one the short way.
    fn apart(&self, off: f64) -> f64 {
        if self.closed() {
            self.grid.unwrap_near(off, 0.0).abs()
        } else {
            off.abs()
        }
    }

    /// The derivative of an order at a place, of the spline with the control points `points`.
    fn value(&self, place: &Place, points: &[Vec3], order: usize) -> Vec3 {
        let functions = &self.rule.d[place.point][order][..=self.grid.p];
        let first = self.rule.first[place.point];
        functions.iter().enumerate().fold(Vec3::ZERO, |sum, (r, function)| {
            sum + points[self.index(first + r)] * *function
        })
    }

    /// The second derivative of the detail of each of the two splines with the control points `sides` at the places: that of
    /// the spline less that of its course (step 1 of the module).
    ///
    /// A pass is laid between the places as finite volumes: what a place stands for exchanges with that of its neighbours
    /// by a² over their distance. The matrix has no positive entry beside its diagonal and its rows sum up to what the
    /// places stand for, so that the smoothed values are means of those before with positive weights.
    fn details(&self, sides: &[Vec<Vec3>; 2]) -> Result<[Vec<Vec3>; 2], SolveError> {
        let (n, closed) = (self.places.len(), self.closed());
        let index = |q: usize| if closed { folded(q, n) } else { q };
        let squared = |place: &Place| {
            let wave = place.width / TAU;
            SMOOTHED * wave * wave
        };
        let mut system = Banded::new(n, if closed { 2 } else { 1 });
        for (q, place) in self.places.iter().enumerate() {
            system.add(index(q), index(q), place.weight);
            let next = (q + 1) % n;
            if next > q || closed {
                let beside = &self.places[next];
                let exchange = 0.5 * (squared(place) + squared(beside)) / self.apart(beside.at - place.at);
                let (i, j) = (index(q), index(next));
                system.add(i, i, exchange);
                system.add(j, j, exchange);
                system.add(i.max(j), i.min(j), -exchange);
            }
        }
        system.factor()?;
        Ok(sides.each_ref().map(|points| {
            let bends: Vec<Vec3> = self.places.iter().map(|place| self.value(place, points, 2)).collect();
            let smoothed = [|v: &Vec3| v.x, |v: &Vec3| v.y, |v: &Vec3| v.z].map(|part| {
                let mut values: Vec<f64> = bends.iter().map(part).collect();
                for _ in 0..PASSES {
                    let mut load = vec![0.0; n];
                    for (q, place) in self.places.iter().enumerate() {
                        load[index(q)] = place.weight * values[q];
                    }
                    system.solve(&mut load);
                    values
                        .iter_mut()
                        .enumerate()
                        .for_each(|(q, value)| *value = load[index(q)]);
                }
                values
            });
            let course = |q: usize| Vec3::new(smoothed[0][q], smoothed[1][q], smoothed[2][q]);
            bends.iter().enumerate().map(|(q, &bend)| bend - course(q)).collect()
        }))
    }

    /// How far the two sides have the same detail about a place, over the width of the fill there (step 2 of the module),
    /// from 0 to 1: the nearer another place, the more it counts, by a bump that is smooth where it ends.
    fn agreement(&self, about: &Place, products: &[Products], turned: f64) -> f64 {
        // sides that meet have no detail over the width there
        if equal_exact(&about.width, &0.0, "the distance of two points that are the same") {
            return 1.0;
        }
        let mut sums: Products = [0.0; 4];
        for (place, product) in self.places.iter().zip(products) {
            let share = self.apart(place.at - about.at) / about.width;
            let near = larger_exact(1.0 - share * share, 0.0, "a bump and the 0 beyond it");
            for (sum, value) in sums.iter_mut().zip(product) {
                *sum += near * near * near * value;
            }
        }
        // (each against the length of its side, multiplied out)
        let [one, other] = self.lengths;
        let [first, second, alike, once_turned] = sums;
        let [first, second] = [first * other * other, second * one * one];
        let [alike, once_turned] = [alike, once_turned].map(|product| product * one * other);
        let squares = first + second;
        if equal_exact(&squares, &0.0, "a sum of squares, exactly 0 where every one is") {
            return 1.0;
        }
        let both = sqrt(first * second);
        if equal_exact(&both, &0.0, "a product, exactly 0 where one side has no detail") {
            return 0.0;
        }
        let same = larger_exact(
            from_to(alike / both, SAME),
            turned * from_to(once_turned / both, SAME),
            "shares of one detail",
        );
        same * from_to(2.0 * both / squares, AGREEMENT)
    }

    /// The splines whose derivative of the order `order`, 0 or 2, comes nearest to `values` at the places, by least squares
    /// over the axis, and that are 0 at its ends. Round a closed axis it has none, and where the derivative leaves a
    /// constant open the mean is 0. As control points, by [`Sides::index`].
    fn nearest(&self, order: usize, values: &[Vec<Vec3>; 2]) -> Result<[Vec<Vec3>; 2], SolveError> {
        let (p, count, closed) = (self.grid.p, self.count(), self.closed());
        let open = closed && order > 0;
        let held = |i: usize| {
            if closed {
                open && i == 0
            } else {
                i == 0 || i == count - 1
            }
        };
        let mut system = Banded::new(count, if closed { 2 * p } else { p });
        let mut loads = [0, 1].map(|_| vec![Vec3::ZERO; count]);
        let mut shares = vec![0.0; count];
        for (q, place) in self.places.iter().enumerate() {
            let first = self.rule.first[place.point];
            let (functions, bent) = (&self.rule.d[place.point][0], &self.rule.d[place.point][order]);
            for a in 0..=p {
                let i = self.index(first + a);
                shares[i] += place.weight * functions[a];
                if held(i) {
                    continue;
                }
                for (load, value) in loads.iter_mut().zip(values) {
                    load[i] = load[i] + value[q] * (place.weight * bent[a]);
                }
                for b in 0..=p {
                    let j = self.index(first + b);
                    if j <= i && !held(j) {
                        system.add(i, j, place.weight * bent[a] * bent[b]);
                    }
                }
            }
        }
        for i in (0..count).filter(|&i| held(i)) {
            system.add(i, i, 1.0);
        }
        system.factor()?;
        let whole = shares.iter().sum::<f64>();
        Ok(loads.map(|load| {
            let [x, y, z] = [|v: &Vec3| v.x, |v: &Vec3| v.y, |v: &Vec3| v.z].map(|part| {
                let mut solved: Vec<f64> = load.iter().map(part).collect();
                system.solve(&mut solved);
                if open {
                    let mean = solved
                        .iter()
                        .zip(&shares)
                        .map(|(value, share)| value * share)
                        .sum::<f64>()
                        / whole;
                    solved.iter_mut().for_each(|value| *value -= mean);
                }
                solved
            });
            (0..count).map(|i| Vec3::new(x[i], y[i], z[i])).collect()
        }))
    }

    /// The detail each of the two splines `sides`, which follow the two sides, has and the opposite side has not; none where
    /// both are carried as they are, within the linear resolution. Both as control points by [`Sides::index`].
    fn left_out(&self, sides: &[Vec<Vec3>; 2], turn: &(Mat3, f64)) -> Result<Option<[Vec<Vec3>; 2]>, SolveError> {
        let details = self.details(&self.nearest(0, &self.departures)?)?;
        let products: Vec<Products> = (self.places.iter().enumerate())
            .map(|(q, place)| {
                let [a, b] = [details[0][q], details[1][q]];
                [a.len2(), b.len2(), a.dot(b), (turn.0 * a).dot(b)].map(|product| product * place.weight)
            })
            .collect();
        let mut details = self.details(sides)?;
        for (q, place) in self.places.iter().enumerate() {
            let left_out = 1.0 - self.agreement(place, &products, turn.1);
            for detail in &mut details {
                detail[q] = detail[q] * left_out;
            }
        }
        let off = self.nearest(2, &details)?;
        let largest = largest_exact(
            off.iter().flatten().map(|point| point.length()),
            0.0,
            "lengths of the parts of one detail",
        );
        let reason = "a part of the sides against the length below which nothing is modelled";
        let some = compare_exact(largest, LINEAR_RESOLUTION, reason) == Ordering::Greater;
        Ok(some.then_some(off))
    }
}

/// The net `x`, whose border follows the boundary of a fill, with the sides on it as far as the surface they span carries
/// them (see the module); none where it carries them whole. The corners stay. Round a closed u only the sides along u
/// exist.
///
/// # Parameters
/// - `border`: the point of the boundary on a side along an axis, 0 for u and 1 for v, at the start of the other axis (0)
///   or at its end (1), at a parameter of the axis.
/// - `turns`: how the sides along u and those along v turn from the one at the start of the other axis to the one at its
///   end.
///
/// # Errors
/// [`SolveError::Singular`] where knot intervals of a side are so short against the others that `f64` does not determine
/// a spline by its second derivatives.
///
/// # Cost
/// Per axis of n control points O(n) points of the boundary, three banded systems of the size n and, for the agreement,
/// O(n²) products.
pub(super) fn carried(
    grid: &Grid,
    x: &[f64],
    border: &dyn Fn(usize, usize, f64) -> Vec3,
    turns: &Turns,
) -> Result<Option<Vec<f64>>, SolveError> {
    let mut net: Option<Vec<f64>> = None;
    let axes = if grid.period.is_some() { 1 } else { 2 };
    for (axis, turn) in turns.iter().enumerate().take(axes) {
        let Some(sides) = Sides::new(grid, axis, &|side, at| border(axis, side, at)) else {
            continue;
        };
        let last = if axis == 0 { grid.cv } else { grid.cu } - 1;
        let unknown = |i: usize, across: usize| {
            let (iu, iv) = if axis == 0 { (i, across) } else { (across, i) };
            grid.idx(iu, iv, 0)
        };
        let points = [0, last].map(|across| {
            let mut points = vec![Vec3::ZERO; sides.count()];
            for i in 0..sides.count() {
                let k = unknown(i, across);
                points[sides.index(i)] = Vec3::new(x[k], x[k + 1], x[k + 2]);
            }
            points
        });
        let Some(off) = sides.left_out(&points, turn)? else {
            continue;
        };
        let net = net.get_or_insert_with(|| x.to_vec());
        for (off, across) in off.iter().zip([0, last]) {
            for i in 0..sides.count() {
                let (k, less) = (unknown(i, across), off[sides.index(i)]);
                for (value, less) in net[k..k + 3].iter_mut().zip([less.x, less.y, less.z]) {
                    *value -= less;
                }
            }
        }
    }
    Ok(net)
}

#[cfg(test)]
#[path = "course_tests.rs"]
mod tests;
