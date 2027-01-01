//! The surface the sides of a grid span, from which the energy of a fill counts (see `meow`): opposite sides carried
//! along the two others, turning with them.
//!
//! The bilinear blend of the sides ([`Grid::blended`]) carries what a side departs from its chord through space without
//! turning it. It is exact where a side moves along the two others or is ruled between them, and cuts across the inside
//! of a turn. What a turn adds to it is found from the sides alone:
//!
//! 1. Two opposite sides are the *sections*, the two others the *rails*. The *chord* runs from rail to rail. At a place
//!    along the rails the section departs from the chord by the mean of the departures of both sections, weighted by
//!    how near each is, each turned from its end to that place. Its size grows with the chord, measured against a chord
//!    that changes evenly between the ends.
//! 2. The section turns with the chord, by the least turn from place to place, and about the chord by a *twist* that
//!    grows evenly along the rails: the one by which the first section, carried to the other end, comes to lie on the
//!    second one best. Of the twists that differ by whole turns it is the one nearest to the turn of the rails about
//!    the chord, so that a section may turn by half a turn and more.
//! 3. What this adds to the blend counts as far as the sections show that they turn ([`Turn::weight`]).
//! 4. The same is done with sections and rails exchanged, and each way counts by the share of the other one in what
//!    both add: where one of them adds nothing, the blend is the surface.
//!
//! So the surface is the blend where the sections have no shape in common (every ruled patch between two different
//! curves), where the rails are straight or run alike, and it is the surface of revolution where the sides are of one,
//! for a turn of any size. It holds the sides, it does not depend on which of them is named first or which way they
//! run, and it follows them without a jump.

use std::f64::consts::{PI, TAU};

use pm_numerics::{
    Mat3, Transform, Vec3, atan2, clamp_exact, equal_exact, largest_exact, smaller_exact, smallest_exact, smoothstep,
    sqrt,
};

use super::domain::greville;
use super::spline_ls::Grid;
use super::support::{Banded, MAX_DERS, MAX_ORDER, V3, ders_basis_funs, find_span, v2};

/// Places at which the turn of the chord is followed per place of a control value along the rails. The turn from place
/// to place is the least one, which is that of the chord up to the square of the step; the twist between the ends
/// takes up the rest.
const TURN_STEPS: usize = 4;

/// The agreement of two sections from which on they count as one shape, not at all below the first value and in full
/// from the second: the length of the sum of their products, once turned onto each other, over the mean of their
/// squares. It is 1 for equal sections and 2r / (1 + r²) for one r times the other, 0 where they have nothing in
/// common or one is straight. So a section of half the size of the other (0.8) counts in full and one of an
/// eighth (0.25) not at all.
pub(super) const AGREEMENT: (f64, f64) = (0.25, 0.75);

/// The difference between the twist of the sections and the turn of the rails about the chord, in rad, up to which the
/// sections count in full, and from which on not at all. Half a turn is the end because there turning on and turning
/// back are equally far and the number of whole turns changes. The way down begins at a quarter of a turn: the later,
/// the steeper the surface follows its sides there, and the sides of a surface of revolution differ by less.
const TWIST_APART: (f64, f64) = (0.5 * PI, PI);

/// The share of the mean speed of the rails with which they run across the chord together, everywhere and without
/// turning back within a step, from which on their turn about the chord counts in full: a half, where they run at 30
/// degrees to the chord. At 0 their direction is lost for a moment and their turn changes by a whole one.
const STEADY: f64 = 0.5;

/// The cosine of half the turn of the chord in one step, not at all below the first value and in full from the second:
/// at 0 the chord turns back and has no least turn. From steps of about 60° (0.87) down in full, from 150° (0.26) not.
const CHORD_STEP: (f64, f64) = (0.25, 0.85);

/// The shortest chord over the largest departure of a section from its own chord, not at all below the first value and
/// in full from the second. A chord shorter than its section is high turns far with a small move of the rails and
/// swings the section by more than they move; a chord of no length has no direction. A half of it is in full because an
/// arc that turns by 300 degrees is 1.9 times as high as its chord is long.
const LEVER: (f64, f64) = (0.1, 0.5);

/// How the sides along u and those along v turn from the one at the start of the other axis to the one at its end, and
/// how far they show that they do, from 0 to 1.
pub(super) type Turns = [(Mat3, f64); 2];

/// The turns of sides that show none.
pub(super) const UNTURNED: Turns = [(Mat3::IDENTITY, 0.0); 2];

/// 0 up to the first of `limits`, 1 from the second on, smooth between them.
pub(super) fn from_to(value: f64, (none, full): (f64, f64)) -> f64 {
    let share = (value - none) / (full - none);
    smoothstep(clamp_exact(share, 0.0, 1.0, "a share of the way, at most all of it"))
}

/// The part of `v` across the unit vector `axis`.
fn across(v: Vec3, axis: Vec3) -> Vec3 {
    v - axis * v.dot(axis)
}

/// A side of the grid at the places of the axis it runs along: every [`TURN_STEPS`]-th is that of a control value (the
/// mean of the knots inside the support of its function), the others lie evenly between.
///
/// Invariant: the three lists have one length, a multiple of [`TURN_STEPS`] and one; the shares ascend from 0 to 1.
/// Established by [`Side::new`].
struct Side {
    /// The places as shares of the range of the axis.
    shares: Vec<f64>,
    points: Vec<Vec3>,
    /// The derivatives along the axis.
    along: Vec<Vec3>,
}

impl Side {
    /// The side of the net `x` along the axis 0 (u) or 1 (v), at the start of the other axis or at its end.
    ///
    /// # Preconditions
    /// The grid is clamped both ways.
    fn new(grid: &Grid, x: &[f64], axis: usize, at_end: bool) -> Side {
        let ranges = grid.rectangle();
        let ((start, end), other) = (ranges[axis], ranges[1 - axis]);
        let fixed = if at_end { other.1 } else { other.0 };
        let places = places(grid, axis);
        let mut params: Vec<f64> = places
            .windows(2)
            .flat_map(|pair| (0..TURN_STEPS).map(|k| pair[0] + (pair[1] - pair[0]) * k as f64 / TURN_STEPS as f64))
            .collect();
        params.push(end);
        let derivative = |t: f64, order: usize| {
            if axis == 0 {
                grid.point(x, &grid.at(v2(t, fixed), order), order, 0)
            } else {
                grid.point(x, &grid.at(v2(fixed, t), order), 0, order)
            }
        };
        Side {
            shares: params.iter().map(|t| (t - start) / (end - start)).collect(),
            points: params.iter().map(|&t| derivative(t, 0)).collect(),
            along: params.iter().map(|&t| derivative(t, 1)).collect(),
        }
    }

    /// The shares at the places of the control values.
    fn control_shares(&self) -> Vec<f64> {
        self.shares.iter().step_by(TURN_STEPS).copied().collect()
    }

    /// What the side departs from its chord, at the places of the control values.
    fn departures(&self) -> Vec<Vec3> {
        let (first, last) = (self.points[0], self.points[self.points.len() - 1]);
        let places = self.shares.iter().zip(&self.points).step_by(TURN_STEPS);
        places
            .map(|(&share, &point)| point - (first * (1.0 - share) + last * share))
            .collect()
    }
}

/// The parameters of the control values along an axis: the mean of the knots inside the support of each function, the
/// first and the last at the ends of the range.
fn places(grid: &Grid, axis: usize) -> Vec<f64> {
    let (knots, count) = if axis == 0 {
        (&grid.ku, grid.cu)
    } else {
        (&grid.kv, grid.cv)
    };
    (0..count).map(|i| greville(knots, grid.p, i)).collect()
}

/// The part of the range each place stands for: half the way to its neighbours.
fn widths(shares: &[f64]) -> Vec<f64> {
    let last = shares.len() - 1;
    (0..=last)
        .map(|i| 0.5 * (shares[(i + 1).min(last)] - shares[i.saturating_sub(1)]))
        .collect()
}

/// How a section turns along the rails.
struct Turn {
    /// The unit vectors from rail to rail, at every place.
    chords: Vec<Vec3>,
    /// Their lengths over those of a chord that changes evenly between the ends.
    growth: Vec<f64>,
    /// The departures of the first section turned with the chord from the start on, per place of a control value.
    from_start: Vec<Vec<Vec3>>,
    /// Those of the second one, from the end back.
    from_end: Vec<Vec<Vec3>>,
    /// The turn of the section about the chord over the whole length, in rad.
    twist: f64,
    /// The turn of the chord and that about it, from the start to the end.
    whole: Mat3,
    /// How far the sections show that they turn, from 0 (the blend stands) to 1. The product of five parts, each 0
    /// where what it judges by is lost: the agreement of the sections ([`AGREEMENT`]), the difference of their twist
    /// from the turn of the rails ([`TWIST_APART`]), the turn of the chord in a step ([`CHORD_STEP`]) and its length
    /// ([`LEVER`]). The turn of the rails itself counts as far as it is steady ([`STEADY`]).
    weight: f64,
}

impl Turn {
    /// The turn of the two `sections` with their departures `ends` along the `rails`; none where they show none.
    fn new(sections: [&Side; 2], ends: &[Vec<Vec3>; 2], rails: [&Side; 2]) -> Option<Turn> {
        let between: Vec<Vec3> = rails[0]
            .points
            .iter()
            .zip(&rails[1].points)
            .map(|(&from, &to)| to - from)
            .collect();
        let last = between.len() - 1;
        let lengths: Vec<f64> = between.iter().map(|c| c.length()).collect();
        let highest = largest_exact(
            ends.iter().flatten().map(|d| d.length()),
            0.0,
            "lengths of one side's departures",
        );
        let shortest = smallest_exact(
            lengths.iter().copied(),
            lengths[0],
            "lengths of the chords of one pair of rails",
        );
        // straight sections have nothing to turn
        if equal_exact(&highest, &0.0, "a side equal to its chord departs by exactly nothing") {
            return None;
        }
        let lever = from_to(shortest / highest, LEVER);
        if equal_exact(&lever, &0.0, "a weight that is exactly 0 up to its limit") {
            return None;
        }
        let chords: Vec<Vec3> = between.iter().zip(&lengths).map(|(&c, &l)| c * (1.0 / l)).collect();
        let step =
            |from: usize, to: usize| Transform::from_turn_between(Vec3::ZERO, chords[from], chords[to], None).linear();
        let (by_rails, smallest_cosine) = Turn::of_rails(rails, &chords, &step);
        let carried = |section: &[Vec3], order: &mut dyn Iterator<Item = usize>| {
            let mut at = order.next().expect("a side has places");
            let mut now = section.to_vec();
            let mut kept = vec![now.clone()];
            for next in order {
                let turn = step(at, next);
                now.iter_mut().for_each(|d| *d = turn * *d);
                at = next;
                if at.is_multiple_of(TURN_STEPS) {
                    kept.push(now.clone());
                }
            }
            kept
        };
        let from_start = carried(&ends[0], &mut (0..=last));
        let chord_turn = (0..last).fold(Mat3::IDENTITY, |turn, k| step(k, k + 1) * turn);
        let mut from_end = carried(&ends[1], &mut (0..=last).rev());
        from_end.reverse();
        // the first section at the far end against the second one, about the chord there
        let (axis, larger) = (chords[last], lengths[last] / lengths[0]);
        let (mut aside, mut alike, mut squares) = (0.0, 0.0, 0.0);
        let arrived = from_start[from_start.len() - 1].iter().zip(&ends[1]);
        for ((&first, &second), width) in arrived.zip(widths(&sections[0].control_shares())) {
            let (first, second) = (across(first, axis) * larger, across(second, axis));
            aside += width * first.cross(second).dot(axis);
            alike += width * first.dot(second);
            squares += width * 0.5 * (first.len2() + second.len2());
        }
        if equal_exact(&squares, &0.0, "sums of squares, exactly 0 where every one is") {
            return None;
        }
        let apart = atan2(aside, alike) - by_rails;
        let apart = apart - TAU * (apart / TAU).round();
        let weight = lever
            * from_to(smallest_cosine, CHORD_STEP)
            * from_to(sqrt(aside * aside + alike * alike) / squares, AGREEMENT)
            * (1.0 - from_to(apart.abs(), TWIST_APART));
        if equal_exact(
            &weight,
            &0.0,
            "a product of weights that are exactly 0 up to their limits",
        ) {
            return None;
        }
        let growth = rails[0]
            .shares
            .iter()
            .zip(&lengths)
            .map(|(share, length)| length / (lengths[0] * (1.0 - share) + lengths[last] * share))
            .collect();
        let whole = Mat3::rotation(axis * (by_rails + apart)) * chord_turn;
        Some(Turn {
            chords,
            growth,
            from_start,
            from_end,
            twist: by_rails + apart,
            whole,
            weight,
        })
    }

    /// The turn of the rails about the chord between them, in rad, as far as it is steady ([`STEADY`]), and the cosine
    /// of half the largest turn of the chord in a step.
    fn of_rails(rails: [&Side; 2], chords: &[Vec3], step: &dyn Fn(usize, usize) -> Mat3) -> (f64, f64) {
        let count = chords.len();
        let speeds = (0..count).map(|k| rails[0].along[k].length() + rails[1].along[k].length());
        let speed = speeds.sum::<f64>() / count as f64;
        let running = |k: usize| across(rails[0].along[k] + rails[1].along[k], chords[k]);
        let reason = "lengths of one pair of rails, compared among themselves";
        let (mut turn, mut slowest, mut smallest_cosine) = (0.0, running(0).length(), 1.0);
        for k in 1..count {
            let (before, now) = (step(k - 1, k) * running(k - 1), running(k));
            turn += atan2(before.cross(now).dot(chords[k]), before.dot(now));
            let together = 0.5 * (before + now).length();
            slowest = smaller_exact(slowest, smaller_exact(now.length(), together, reason), reason);
            let cosine = 0.5 * (chords[k - 1] + chords[k]).length();
            smallest_cosine = smaller_exact(smallest_cosine, cosine, "the turns of one chord");
        }
        // rails that stand still do not turn
        if equal_exact(&speed, &0.0, "a sum of lengths, exactly 0 where every one is") {
            return (0.0, smallest_cosine);
        }
        (turn * from_to(slowest / speed, (0.0, STEADY)), smallest_cosine)
    }

    /// The departure of the section at the control value `i` along the rails and `j` along the sections, at the share
    /// `along` of the way.
    fn departure(&self, i: usize, j: usize, along: f64) -> Vec3 {
        let place = i * TURN_STEPS;
        let turned = |d: Vec3, angle: f64| Mat3::rotation(self.chords[place] * angle) * d;
        let first = turned(self.from_start[i][j], along * self.twist);
        let second = turned(self.from_end[i][j], (along - 1.0) * self.twist);
        (first * (1.0 - along) + second * along) * self.growth[place]
    }
}

/// What carrying the two `sections` along the two `rails` adds to the bilinear blend of the four, per control value
/// along the rails and along the sections; none where the sections show no turn.
fn added(sections: [&Side; 2], rails: [&Side; 2]) -> Option<Vec<Vec<Vec3>>> {
    let ends = sections.map(Side::departures);
    let turn = Turn::new(sections, &ends, rails)?;
    let row = |(i, along): (usize, f64)| {
        let blended = |j: usize| ends[0][j] * (1.0 - along) + ends[1][j] * along;
        (0..ends[0].len())
            .map(|j| (turn.departure(i, j, along) - blended(j)) * turn.weight)
            .collect()
    };
    Some(rails[0].control_shares().into_iter().enumerate().map(row).collect())
}

/// The control values of the splines of degree `p` over `knots` through given values at `places`, for several `columns`
/// of values, in place.
///
/// # Preconditions
/// `places` are those of the control values ([`places`]): each lies inside the support of its function, so that the
/// values determine a spline.
///
/// # Cost
/// O(n p²) for n places, O(n p) per column.
fn lay_through(knots: &[f64], p: usize, places: &[f64], columns: &mut [Vec<f64>]) {
    let n = places.len();
    let rows: Vec<(usize, [f64; MAX_ORDER + 1])> = places
        .iter()
        .map(|&t| {
            let span = find_span(n - 1, p, t, knots);
            let mut functions = [[0.0; MAX_ORDER + 1]; MAX_DERS + 1];
            ders_basis_funs(span, t, p, 0, knots, &mut functions);
            (span - p, functions[0])
        })
        .collect();
    let mut normal = Banded::new(n, p);
    for (first, row) in &rows {
        for a in 0..=p {
            for b in 0..=a {
                normal.add(first + a, first + b, row[a] * row[b]);
            }
        }
    }
    normal
        .factor()
        .expect("values at places inside the supports of the functions determine a spline");
    for column in columns {
        let mut solved = vec![0.0; n];
        for ((first, row), value) in rows.iter().zip(column.iter()) {
            for (to, function) in solved[*first..].iter_mut().zip(&row[..=p]) {
                *to += function * value;
            }
        }
        normal.solve(&mut solved);
        *column = solved;
    }
}

/// How the sides along u (0) and v (1) turn from the one at the start of the other axis to the one at its end, and how
/// far the two show that they do, from 0 to 1.
///
/// # Preconditions
/// The grid is clamped both ways.
///
/// # Cost
/// O([`TURN_STEPS`] n m) turns of a vector for n × m control points.
pub(super) fn turns(grid: &Grid, x: &[f64]) -> Turns {
    let sides = [0, 1].map(|axis| [false, true].map(|at_end| Side::new(grid, x, axis, at_end)));
    [0, 1].map(|axis| {
        let ([from, to], [start, end]) = (&sides[axis], &sides[1 - axis]);
        let ends = [from.departures(), to.departures()];
        Turn::new([from, to], &ends, [start, end]).map_or((Mat3::IDENTITY, 0.0), |turn| (turn.whole, turn.weight))
    })
}

/// The surface the sides of the net `x` span (see the module), as a net of the same grid with the border of `x`. Round
/// a closed u only the sides of v exist, and it is ruled between them.
///
/// It depends on the control points on the border of `x` only and is its own spanned surface.
///
/// # Cost
/// The blend ([`Grid::blended`]). For n × m control points and sections that turn besides O([`TURN_STEPS`] n m) turns
/// of a vector and two banded systems of the sizes n and m.
pub(super) fn spanned(grid: &Grid, x: &[f64]) -> Vec<f64> {
    let mut net = grid.blended(x);
    if grid.period.is_some() {
        return net;
    }
    let [[u0, u1], [v0, v1]] = [0, 1].map(|axis| [false, true].map(|at_end| Side::new(grid, x, axis, at_end)));
    let (Some(along_u), Some(along_v)) = (added([&v0, &v1], [&u0, &u1]), added([&u0, &u1], [&v0, &v1])) else {
        return net;
    };
    let (in_u, in_v) = (widths(&u0.control_shares()), widths(&v0.control_shares()));
    let size = |of: &dyn Fn(usize, usize) -> Vec3| {
        let row = |i: usize| in_v.iter().enumerate().map(|(j, w)| w * of(i, j).len2()).sum::<f64>();
        in_u.iter().enumerate().map(|(i, w)| w * row(i)).sum::<f64>()
    };
    let (by_u, by_v) = (size(&|i, j| along_u[i][j]), size(&|i, j| along_v[j][i]));
    let both = by_u + by_v;
    if equal_exact(&both, &0.0, "a sum of squares, exactly 0 where every one is") {
        return net;
    }
    let sum = |i: usize, j: usize| along_u[i][j] * (by_v / both) + along_v[j][i] * (by_u / both);
    let (places_u, places_v) = (places(grid, 0), places(grid, 1));
    for c in 0..3 {
        let component = |p: Vec3| [p.x, p.y, p.z][c];
        // through the points along u at every place of v, then through these along v
        let mut columns: Vec<Vec<f64>> = (0..grid.cv)
            .map(|j| (0..grid.cu).map(|i| component(sum(i, j))).collect())
            .collect();
        lay_through(&grid.ku, grid.p, &places_u, &mut columns);
        let mut rows: Vec<Vec<f64>> = (0..grid.cu)
            .map(|i| columns.iter().map(|column| column[i]).collect())
            .collect();
        lay_through(&grid.kv, grid.p, &places_v, &mut rows);
        // nothing is added along the border
        for (i, row) in rows.iter().enumerate().take(grid.cu - 1).skip(1) {
            for (j, value) in row.iter().enumerate().take(grid.cv - 1).skip(1) {
                net[grid.idx(i, j, c)] += value;
            }
        }
    }
    net
}
