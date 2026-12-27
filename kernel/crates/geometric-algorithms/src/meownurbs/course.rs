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
//!    ([`AGREEMENT`]) over the width of the fill about a place, in space or once one is turned as the sides turn along the
//!    two others.
//!
//! The width, the course and the agreement follow the sides without a jump, so the spanned surface does, too.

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
/// sums of their squares, 1 where one is a multiple of the other. Two jumps of the curvature that lie apart by a tenth of
/// the length over which their courses take them up have 0.9 in common; carried, they would lie side by side across the
/// whole fill.
const SAME: (f64, f64) = (0.9, 1.0);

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
/// Invariant: the places ascend, and there are some. Established by [`Sides::new`].
struct Sides<'a> {
    grid: &'a Grid,
    axis: usize,
    /// The functions of the axis at the points of a rule that integrates the products of their second derivatives
    /// exactly.
    rule: Axis,
    /// Per side its control points, by [`Sides::index`].
    points: [Vec<Vec3>; 2],
    places: Vec<Place>,
}

impl<'a> Sides<'a> {
    /// The sides of the net `x` along the axis 0 (u) or 1 (v); none where they have no length.
    fn new(grid: &'a Grid, x: &[f64], axis: usize) -> Option<Sides<'a>> {
        let rule = grid.axis(axis, Rule::whole(grid.p - 1, 2));
        let last = if axis == 0 { grid.cv } else { grid.cu } - 1;
        // (between equal knots lies an interval of no length, whose points stand for nothing)
        let places = rule
            .weights()
            .into_iter()
            .enumerate()
            .filter(|(_, weight)| *weight > 0.0);
        let places = places.map(|(point, weight)| Place {
            at: rule.x[point],
            weight,
            point,
            width: 0.0,
        });
        let mut sides = Sides {
            grid,
            axis,
            points: [0, 1].map(|_| Vec::new()),
            places: places.collect(),
            rule,
        };
        sides.points = [0, last].map(|across| {
            let mut points = vec![Vec3::ZERO; sides.count()];
            for i in 0..sides.count() {
                let k = sides.unknown(i, across);
                points[sides.index(i)] = Vec3::new(x[k], x[k + 1], x[k + 2]);
            }
            points
        });
        let speed = |place: &Place| {
            let speeds = sides.points.iter().map(|p| sides.value(place, p, 1).length());
            0.5 * speeds.sum::<f64>()
        };
        let length = sides.places.iter().map(|q| q.weight * speed(q)).sum::<f64>();
        if equal_exact(&length, &0.0, "a sum of lengths, exactly 0 where every one is") {
            return None;
        }
        let knots = grid.range_knots(axis);
        let per_length = (knots[knots.len() - 1] - knots[0]) / length;
        let between = |q: &Place| (sides.value(q, &sides.points[1], 0) - sides.value(q, &sides.points[0], 0)).length();
        let widths: Vec<f64> = sides.places.iter().map(|q| between(q) * per_length).collect();
        for (place, width) in sides.places.iter_mut().zip(widths) {
            place.width = width;
        }
        Some(sides)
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

    /// The first unknown of the control point i along the axis and `across` along the other one.
    fn unknown(&self, i: usize, across: usize) -> usize {
        if self.axis == 0 {
            self.grid.idx(i, across, 0)
        } else {
            self.grid.idx(across, i, 0)
        }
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

    /// The second derivative of the detail of each side at the places: that of the side less that of its course (step 1
    /// of the module).
    ///
    /// A pass is laid between the places as finite volumes: what a place stands for exchanges with that of its neighbours
    /// by a² over their distance. The matrix has no positive entry beside its diagonal and its rows sum up to what the
    /// places stand for, so that the smoothed values are means of those before with positive weights.
    fn details(&self) -> Result<[Vec<Vec3>; 2], SolveError> {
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
        Ok(self.points.each_ref().map(|points| {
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
        let [first, second, alike, once_turned] = sums;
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

    /// The splines with the second derivatives `bends` at the places, as near as the functions of the axis come, and 0 at
    /// its ends; round a closed axis of the mean 0. As control points, by [`Sides::index`].
    fn bent(&self, bends: &[Vec<Vec3>; 2]) -> Result<[Vec<Vec3>; 2], SolveError> {
        let (p, count, closed) = (self.grid.p, self.count(), self.closed());
        // (a closed spline is determined by its second derivatives up to a constant)
        let held = |i: usize| i == 0 || (!closed && i == count - 1);
        let mut system = Banded::new(count, if closed { 2 * p } else { p });
        let mut loads = [0, 1].map(|_| vec![Vec3::ZERO; count]);
        let mut shares = vec![0.0; count];
        for (q, place) in self.places.iter().enumerate() {
            let (first, functions) = (self.rule.first[place.point], &self.rule.d[place.point]);
            for a in 0..=p {
                let i = self.index(first + a);
                shares[i] += place.weight * functions[0][a];
                if held(i) {
                    continue;
                }
                for (load, bend) in loads.iter_mut().zip(bends) {
                    load[i] = load[i] + bend[q] * (place.weight * functions[2][a]);
                }
                for b in 0..=p {
                    let j = self.index(first + b);
                    if j <= i && !held(j) {
                        system.add(i, j, place.weight * functions[2][a] * functions[2][b]);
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
                if closed {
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

    /// The control points of both sides without the detail that only one of them has, by [`Sides::index`]; none where both
    /// are carried as they are, within the linear resolution.
    fn carried(&self, turn: &(Mat3, f64)) -> Result<Option<[Vec<Vec3>; 2]>, SolveError> {
        let mut details = self.details()?;
        let products: Vec<Products> = (self.places.iter().enumerate())
            .map(|(q, place)| {
                let [a, b] = [details[0][q], details[1][q]];
                [a.len2(), b.len2(), a.dot(b), (turn.0 * a).dot(b)].map(|product| product * place.weight)
            })
            .collect();
        for (q, place) in self.places.iter().enumerate() {
            let left_out = 1.0 - self.agreement(place, &products, turn.1);
            for detail in &mut details {
                detail[q] = detail[q] * left_out;
            }
        }
        let off = self.bent(&details)?;
        let largest = largest_exact(
            off.iter().flatten().map(|point| point.length()),
            0.0,
            "lengths of the parts of one detail",
        );
        let reason = "a part of the sides against the length below which nothing is modelled";
        if compare_exact(largest, LINEAR_RESOLUTION, reason) != Ordering::Greater {
            return Ok(None);
        }
        let less = |side: usize| self.points[side].iter().zip(&off[side]).map(|(&p, &d)| p - d).collect();
        Ok(Some([less(0), less(1)]))
    }
}

/// The net `x` with the sides on its border as far as the surface they span carries them (see the module); none where it
/// carries them whole. The corners stay. Round a closed u only the sides along u exist.
///
/// # Parameters
/// - `turns`: how the sides along u and those along v turn from the one at the start of the other axis to the one at its
///   end.
///
/// # Errors
/// [`SolveError::Singular`] where knot intervals of a side are so short against the others that `f64` does not determine
/// a spline by its second derivatives.
///
/// # Cost
/// Per axis of n control points two banded systems of the size n and, for the agreement, O(n²) products.
pub(super) fn carried(grid: &Grid, x: &[f64], turns: &Turns) -> Result<Option<Vec<f64>>, SolveError> {
    let mut net: Option<Vec<f64>> = None;
    let axes = if grid.period.is_some() { 1 } else { 2 };
    for (axis, turn) in turns.iter().enumerate().take(axes) {
        let Some(sides) = Sides::new(grid, x, axis) else {
            continue;
        };
        let Some(points) = sides.carried(turn)? else {
            continue;
        };
        let last = if axis == 0 { grid.cv } else { grid.cu } - 1;
        let net = net.get_or_insert_with(|| x.to_vec());
        for (points, across) in points.iter().zip([0, last]) {
            for i in 0..sides.count() {
                let (k, p) = (sides.unknown(i, across), points[sides.index(i)]);
                net[k..k + 3].copy_from_slice(&[p.x, p.y, p.z]);
            }
        }
    }
    Ok(net)
}

#[cfg(test)]
#[path = "course_tests.rs"]
mod tests;
