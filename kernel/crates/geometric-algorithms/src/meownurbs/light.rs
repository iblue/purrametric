//! The light net: a fill of a few control points that takes the place of the refined one where it is as good.
//!
//! The grid of a fill is as fine as its hardest boundary asks for, and it starts fine. Many boundaries with four corners
//! ask for much less: between two straight sides and two that are one curve moved, a net of two rows is the exact
//! surface. So beside the refined fill a fixed list of light nets is looked at ([`WAYS`]), from few control points to
//! many, and the first that is good is taken. It is good where it
//!
//! 1. runs along the four sides within the tolerance of the fill,
//! 2. is regular everywhere (proven when the surface is built),
//! 3. meets each side in all that is asked for there, up to its order, within [`JOINT_LIMITS`],
//! 4. lies within [`SAME_FILL`] of the refined fill at the same U and V, so that no turn of this choice moves the surface
//!    visibly, nor what is placed on it by its parameters,
//! 5. changes its curvature by no more than [`CALM_ALLOWED`] times what the refined fill does.
//!
//! A value too near to its limit to be told from it is not within it. A net that is not good is dropped and never bent
//! further: every net is solved once, with a fixed number of rounds, and none gets more knots than the list gives it.
//!
//! ## Algorithm
//! 1. For each entry of the list and each direction, the two sides along it are fitted by curves over its knots, at the
//!    parameters the refined fill has there. At a corner with a held side a curve has the derivatives of its own side up
//!    to the order held there: it runs across the held side, which no inner control point can turn at the corner.
//! 2. For each pair of entries whose curves run along the sides, the inner control points follow from a linear system:
//!    the least integral of the squared third derivatives with rows for the derivatives across the held sides.
//! 3. The net is judged by the points above.

use std::sync::Arc;

use pm_geometry::{
    Basis, Continuity, CurveDerivatives, CurveEval, JOINT_LIMITS, JointSide, KnotVector, NurbsSurface, SQUARE_SIDES,
    SurfaceEval,
};
use pm_numerics::{
    Cholesky, Comparison, LINEAR_RESOLUTION, Matrix, Vec2, Vec3, clamp_exact, compare_exact, compare_with_tolerance,
    gauss_legendre, larger_exact, part_bounds, smaller_exact, sqrt, total_order_key,
};
use pm_trace::{Counter, Trace};

use super::domain::parameter_at;
use super::{MeowBeside, MeowFill, Over, Setup, height_jet, tan};

/// The knots a light net may have along a direction: its degree and the number of its even intervals, by rising number of
/// control points.
///
/// Degrees 1, 3 and 5 are the lowest that follow a straight side, one with an inflection and one with a free curvature
/// at both ends. Across the net 2, 4 and 6 control points hold the tangent plane and the curvature of two opposite
/// sides; with two and four intervals, 7 and 9 of them, one side and then both hold the rate of the curvature too. Eight
/// intervals follow a side whose curvature changes several times along it. Degree 3 has no inner
/// knots: its curvature would have a kink there.
const WAYS: [(usize, usize); 6] = [(1, 1), (3, 1), (5, 1), (5, 2), (5, 4), (5, 8)];

/// The most control points of a light net: 9 × 9, the fewest of [`WAYS`] that hold the rate of the curvature at all four
/// sides. No condition asks for more, and the refined fill starts at a few hundred.
const MOST_POINTS: usize = 81;

/// How many times as much as in the refined fill the curvature may change in a light net. This is a choice: the exact
/// surface between two straight sides and two alike is not the calmest one through them. A fine net bulges out of it by
/// less than a micrometre between its sides and gains a ten-thousandth, so an allowance of nothing would refuse the
/// exact surface. A hundredth shows in no reflection, and a net with a small part of the control points is worth it.
const CALM_ALLOWED: f64 = 1.01;

/// How far a point of a light net may lie from that of the refined fill at the same U and V, as a share of the width of
/// the fill (the shorter mean length of two opposite sides): as far as a fill may move where the choice between two nets
/// turns. A change of the outline by nothing, or a guide of hardly any strength, turns it too.
const SAME_FILL: f64 = 2e-3;

/// The least number of steps along each direction of the refined fill at whose ends that distance is taken; every knot
/// of the refined fill is one of them. Both nets meet the sides within the tolerance of the fill, far below what is
/// allowed here, so the two differ by the way they cross the fill: their difference swings a few times across it. Where
/// it swings five times, 32 steps miss the top of a swing by at most 3 % of it (1 - cos(5π/64)), which [`APART_KNOWN`]
/// covers.
const APART: usize = 32;
const APART_KNOWN: f64 = 0.05;

/// The nodes of Gauss per interval and direction for the change of the curvature of a light net, whose few intervals
/// turn far, and of the refined fill, whose many turn little.
pub(super) const LIGHT_NODES: usize = 16;
const REFINED_NODES: usize = 4;

/// How well the change of the curvature is known from these nodes, and a value of a joint from its places, as a share of
/// its limit.
const MEASURED: f64 = 1e-3;

/// The places per interval, for each control point that counts there, at which a side is fitted.
const FITTED: usize = 4;

/// The places per interval, for each control point that counts there, at which a held side is asked for its derivatives.
const HELD: usize = 2;

/// The intervals per interval of the knots, at whose ends a side is judged: enough that the difference of two smooth
/// curves of these degrees swings between none of them.
const JUDGED: usize = 24;

/// The weight of what is missed across the held sides against the energy, both without a unit. What it leaves missed is
/// asked for again in the next round, so its size decides only how fast that falls.
const HELD_WEIGHT: f64 = 1e4;

/// The rounds in which the derivatives asked for across the held sides follow those of the net: the second and the third
/// one depend on how fast and how oblique the net leaves the side.
const ROUNDS: usize = 12;

/// What the conditions across the held sides may miss for the rounds to end, in the mean and as the angle by which it
/// tilts the net across its width: a hundredth of the angle a joint may have.
const HELD_GOAL: f64 = 0.01 * JOINT_LIMITS.angle;

/// The order of the derivatives the energy takes, and how often each kind of them counts: (∂u + ∂v)³.
const ENERGY_ORDER: usize = 3;
const ENERGY_COUNTS: [f64; ENERGY_ORDER + 1] = [1.0, 3.0, 3.0, 1.0];

/// The sides of the rectangle along a direction of the net (0: u, 1: v), at the start of the other direction and at its
/// end: side 0 runs along +u at v = 0, the others follow counter-clockwise.
const SIDES_ALONG: [[usize; 2]; 2] = [[0, 2], [3, 1]];

/// Whether the parameter of the net rises against the chain along side `side`.
fn is_against(side: usize) -> bool {
    side >= 2
}

/// Whether `value` is surely below `limit`: a value nearer to it than what it is known by, the share `known` of the
/// limit, is not.
fn is_below(value: f64, limit: f64, known: f64) -> bool {
    match compare_with_tolerance(value, limit, known * limit) {
        Comparison::Less => true,
        Comparison::Within | Comparison::Greater => false,
    }
}

/// [`is_below`] for a value known by [`MEASURED`].
pub(super) fn is_within(value: f64, limit: f64) -> bool {
    is_below(value, limit, MEASURED)
}

/// A place on a side: the piece and the parameter of its curve.
#[derive(Clone, Copy)]
struct OnSide {
    piece: usize,
    t: f64,
}

/// The curves over one knot vector along the two sides of a direction.
pub(super) struct Rows {
    knots: Arc<KnotVector>,
    /// The control points, by rising parameter of the net.
    points: [Vec<Vec3>; 2],
    /// The largest distance from the curves of the pieces, in mm.
    deviation: f64,
}

/// The control points that count at a place of the net, by their place in it, each with the derivatives of its function
/// across a side, by their order.
type Across = Vec<(usize, [f64; ENERGY_ORDER + 1])>;

/// What a net has to continue at a place of a held side.
struct Held<'a> {
    beside: &'a MeowBeside,
    /// The parameters of the face beside.
    uv: Vec2,
    normal: Vec3,
    /// The order asked for.
    order: usize,
    /// The direction of the net along the side.
    runs_along: usize,
    across: Across,
    /// Per order from 1 on what the rounds so far missed, added up: asked for again until nothing is missed.
    owed: [f64; ENERGY_ORDER],
}

impl Held<'_> {
    /// By how much the net over `points` misses each order from 1 on: the height over the tangent plane of the face
    /// beside, by the derivatives across the side, that a curve on the face has with the same velocity and acceleration,
    /// less that of the net.
    fn missed(&self, points: &[Vec3]) -> [f64; ENERGY_ORDER] {
        let across = |order: usize| {
            self.across
                .iter()
                .fold(Vec3::ZERO, |sum, (k, by)| sum + points[*k] * by[order])
        };
        let (first, second) = (across(1), across(2));
        let n = self.normal;
        let (bend, rate) = height_jet(&self.beside.surface, self.uv, tan(first, n), tan(second, n), n);
        [-first.dot(n), bend - second.dot(n), rate - across(3).dot(n)]
    }
}

impl Setup<'_> {
    /// The first of the light nets that is good (see the module), with `refined` as the measure of the change of the
    /// curvature; none where none is, and where the fill is not over a rectangle.
    ///
    /// Two nets with as many control points are looked at together, and the calmer one is taken: which one comes first
    /// depends on where the chain starts. Where neither is calmer nothing but that would decide, and neither is taken.
    ///
    /// # Cost
    /// Per entry of [`WAYS`] and side one fit, per pair of them whose curves run along the sides one
    /// factorization of at most 147 unknowns and at most [`ROUNDS`] solutions; the change of the curvature of the refined fill,
    /// [`REFINED_NODES`]² places per pair of its intervals, only where a net passes all the rest; per net that joins its
    /// sides at least [`APART`]² points of both nets.
    pub(super) fn light_net(&self, refined: &MeowFill) -> Option<MeowFill> {
        let Over::Rectangle(sides) = &self.over else {
            return None;
        };
        let ways = |axis: usize, length: f64| -> Vec<Rows> {
            let rows = |&(degree, spans): &(usize, usize)| self.rows(axis, length, degree, spans);
            WAYS.iter().filter_map(rows).collect()
        };
        let (us, vs) = (ways(0, sides.w), ways(1, sides.h));
        let mut pairs: Vec<(&Rows, &Rows)> = us.iter().flat_map(|u| vs.iter().map(move |v| (u, v))).collect();
        let count = |(u, v): &(&Rows, &Rows)| u.knots.count() * v.knots.count();
        pairs.retain(|pair| count(pair) <= MOST_POINTS);
        pairs.sort_by_key(count);
        let mut limit = None;
        for alike in pairs.chunk_by(|a, b| count(a) == count(b)) {
            let mut good: Vec<(f64, MeowFill)> = Vec::new();
            for &(u, v) in alike {
                Trace::count(Counter::LightNets, 1);
                let Some(fill) = self.light_fill(u, v, refined.tolerance) else {
                    continue;
                };
                if !self.is_same_fill(&fill.surface, &refined.surface) {
                    continue;
                }
                let limit = *limit.get_or_insert_with(|| self.calm_limit(refined));
                let Some(change) = fill.surface.curvature_variation(LIGHT_NODES) else {
                    continue;
                };
                if limit.is_some_and(|limit| is_within(change, limit)) {
                    good.push((change, fill));
                }
            }
            good.sort_by_key(|&(change, _)| total_order_key(change));
            let is_told = match &good[..] {
                [] => false,
                [_] => true,
                [first, second, ..] => is_within(first.0, second.0),
            };
            if is_told {
                return good.into_iter().next().map(|(_, fill)| fill);
            }
        }
        None
    }

    /// Whether every point of the net `light` lies within [`SAME_FILL`] of that of the refined fill at the same U and V.
    /// So neither the surface nor its lines move: a place kept by its parameters stays where it is.
    pub(super) fn is_same_fill(&self, light: &NurbsSurface, refined: &NurbsSurface) -> bool {
        let Over::Rectangle(sides) = &self.over else {
            return false;
        };
        let limit = SAME_FILL * smaller_exact(sides.w, sides.h, "two lengths, the shorter one is the width");
        let (own, region) = (refined.knot_range(), light.knot_range());
        let places = |knots: &KnotVector| -> Vec<f64> {
            let mut breaks = knots.knots().to_vec();
            breaks.dedup();
            let parts = APART.div_ceil(breaks.len() - 1);
            breaks
                .windows(2)
                .flat_map(|ends| part_bounds(ends[0], ends[1], parts).skip(1))
                .collect()
        };
        let (us, vs) = (places(refined.u_knots()), places(refined.v_knots()));
        let share =
            |x: f64, (from, to): (f64, f64), (start, end): (f64, f64)| start + (end - start) * (x - from) / (to - from);
        us.iter().all(|&u| {
            vs.iter().all(|&v| {
                let on = light.eval(
                    share(u, (own.min.x, own.max.x), (region.min.x, region.max.x)),
                    share(v, (own.min.y, own.max.y), (region.min.y, region.max.y)),
                );
                is_below(on.dist(refined.eval(u, v)), limit, APART_KNOWN)
            })
        })
    }

    /// What the change of the curvature of a light net has to stay below. A surface that waves by the linear resolution
    /// over its whole size is as calm as a flat one, so no limit is below the change of that.
    pub(super) fn calm_limit(&self, refined: &MeowFill) -> Option<f64> {
        let wave = LINEAR_RESOLUTION / (self.size * self.size);
        let change = refined.surface.curvature_variation(REFINED_NODES)?;
        Some(CALM_ALLOWED * change + wave * wave)
    }

    /// The place at the share `x` of side `side`, from the start of its direction of the net on.
    fn on_side(&self, side: usize, x: f64) -> OnSide {
        let Over::Rectangle(sides) = &self.over else {
            unreachable!("only a rectangle has sides");
        };
        let share = if is_against(side) { 1.0 - x } else { x };
        let reason = "a share of a side against those its pieces were given; a joint belongs to either";
        let own = || (0..self.chain.len()).filter(|&piece| sides.side[piece] == side);
        let piece = own()
            .filter(|&piece| compare_exact(sides.along[piece].0, share, reason).is_le())
            .max_by_key(|&piece| total_order_key(sides.along[piece].0))
            .or_else(|| own().min_by_key(|&piece| total_order_key(sides.along[piece].0)))
            .expect("a side has a piece");
        let (from, to) = sides.along[piece];
        let within = clamp_exact(
            (share - from) / (to - from),
            0.0,
            1.0,
            "a share rounded beyond its piece",
        );
        OnSide {
            piece,
            t: parameter_at(&sides.table[piece], within),
        }
    }

    /// The curves of `degree` with `spans` even intervals along the two sides of direction `axis`, over parameters from 0
    /// to `length`; none where one of them lies off its side by the tolerance of the fill or more.
    pub(super) fn rows(&self, axis: usize, length: f64, degree: usize, spans: usize) -> Option<Rows> {
        let breaks: Vec<f64> = part_bounds(0.0, length, spans).collect();
        let knots = Arc::new(KnotVector::clamped(degree, &breaks).ok()?);
        let shares: Vec<f64> = part_bounds(0.0, 1.0, FITTED * (degree + 1) * spans).collect();
        // the orders the crossing sides are held in, at the start of this direction and at its end
        let crossing = SIDES_ALONG[1 - axis];
        let settled = crossing.map(|side| {
            [0.0, 1.0]
                .map(|end| self.held_order(side, end))
                .into_iter()
                .max()
                .unwrap_or(0)
        });
        let fit = CurveFit::new(&knots, shares.iter().map(|share| share * length), settled)?;
        let mut deviation = 0.0;
        let mut row = |side: usize| {
            let (points, gap, off) = self.row(&fit, side, &shares, length)?;
            deviation = larger_exact(deviation, off, "distances of two sides, the larger one counts");
            is_within(gap, self.tol).then_some(points)
        };
        let [start, end] = SIDES_ALONG[axis].map(&mut row);
        Some(Rows {
            points: [start?, end?],
            knots,
            deviation,
        })
    }

    /// The order side `side` is held in at its share `x`: 0 without a face beside.
    fn held_order(&self, side: usize, x: f64) -> usize {
        let fe = &self.chain[self.on_side(side, x).piece];
        self.src.beside(fe.edge).map_or(0, |_| fe.continuity.order())
    }

    /// The derivatives of side `side` at its share `x`, up to [`ENERGY_ORDER`], by the parameter of a net that runs along it
    /// evenly from 0 to `length`; none where its curve stands still.
    fn along_side(&self, side: usize, x: f64, length: f64) -> Option<CurveDerivatives> {
        let Over::Rectangle(sides) = &self.over else {
            unreachable!("only a rectangle has sides");
        };
        let OnSide { piece, t } = self.on_side(side, x);
        let fe = &self.chain[piece];
        let mut by_length = self.src.curve(fe.edge).derivatives(t, ENERGY_ORDER).by_length()?;
        let whole: f64 = (0..self.chain.len())
            .filter(|&piece| sides.side[piece] == side)
            .map(|piece| self.src.whole_length(&self.chain[piece]))
            .sum();
        let forward = fe.forward != is_against(side);
        let speed = if forward { whole / length } else { -whole / length };
        let mut power = 1.0;
        for order in 1..=ENERGY_ORDER {
            power *= speed;
            by_length.set(order, by_length.at(order) * power);
        }
        Some(by_length)
    }

    /// The curve `fit` lays along side `side` through its places at `shares`, how far it lies at most from the closed chain
    /// at these, and how far from the curves of its pieces, both square to the side: how far its points lie along it is
    /// judged with the net ([`Setup::is_same_fill`]). Its parameter runs from 0 to `length`. None where the side stands
    /// still at an end.
    fn row(&self, fit: &CurveFit, side: usize, shares: &[f64], length: f64) -> Option<(Vec<Vec3>, f64, f64)> {
        let places: Vec<OnSide> = shares.iter().map(|&x| self.on_side(side, x)).collect();
        let through: Vec<Vec3> = places.iter().map(|at| self.point(at.piece, at.t)).collect();
        let ends = [self.along_side(side, 0.0, length)?, self.along_side(side, 1.0, length)?];
        let points = fit.through(&through, &ends);
        let reason = "distances of one curve, the largest one counts";
        let (mut gap, mut off) = (0.0, 0.0);
        for (k, (&OnSide { piece, t }, &closed)) in places.iter().zip(&through).enumerate() {
            let on = fit.point(&points, k);
            let edge = self.chain[piece].edge;
            let along = self.src.tangent(edge, t);
            let square = |to: Vec3| {
                let apart = on - to;
                (apart - along * (apart.dot(along) / along.dot(along))).length()
            };
            gap = larger_exact(gap, square(closed), reason);
            off = larger_exact(off, square(self.src.curve(edge).eval(t)), reason);
        }
        Some((points, gap, off))
    }

    /// The light net between the curves `u` and `v` as a fill; none where it folds or misses what is asked for along a
    /// side.
    pub(super) fn light_fill(&self, u: &Rows, v: &Rows, tolerance: f64) -> Option<MeowFill> {
        let points = self.light_points(u, v)?;
        let surface = NurbsSurface::new(u.knots.clone(), v.knots.clone(), points, Vec::new()).ok()?;
        let joins = |side: usize| self.joins(&surface, side, [u, v][side % 2]);
        (0..SQUARE_SIDES).all(joins).then(|| MeowFill {
            surface,
            deviation: larger_exact(
                u.deviation,
                v.deviation,
                "distances of four sides, the largest one counts",
            ),
            tolerance,
            // (the chain runs counter-clockwise about the rectangle)
            outward: true,
        })
    }

    /// The control points of the net between the curves `u` and `v`: the border from these, the inner ones by the least
    /// integral of the squared third derivatives with what is asked for across the held sides; none where the system is
    /// singular or the conditions cannot be held together.
    fn light_points(&self, u: &Rows, v: &Rows) -> Option<Vec<Vec3>> {
        let (nu, nv) = (u.knots.count(), v.knots.count());
        let mut points = vec![Vec3::ZERO; nu * nv];
        for (k, row) in v.points.iter().enumerate() {
            points[k * (nu - 1) * nv..][..nv].copy_from_slice(row);
        }
        for (k, row) in u.points.iter().enumerate() {
            for (i, &point) in row.iter().enumerate() {
                points[i * nv + k * (nv - 1)] = point;
            }
        }
        let inner: Vec<usize> = (1..nu - 1).flat_map(|i| (1..nv - 1).map(move |j| i * nv + j)).collect();
        if inner.is_empty() {
            return Some(points);
        }
        let mut unknown = vec![None; points.len()];
        inner.iter().enumerate().for_each(|(k, &at)| unknown[at] = Some(k));
        let energy = Energy::new(&u.knots, &v.knots);
        let mut held: Vec<Held> = (0..SQUARE_SIDES).flat_map(|side| self.held(side, [u, v])).collect();
        // Per direction across a side what makes the square of an order a number without a unit.
        let (width, height) = (u.knots.range().1, v.knots.range().1);
        let share = HELD_WEIGHT / held.len().max(1) as f64;
        let scale = |held: &Held, order: usize| {
            let across = if held.runs_along == 0 { height } else { width };
            share * (1..order).fold(1.0, |scale, _| scale * across * across)
        };
        let mut system = Matrix::zeros(3 * inner.len(), 3 * inner.len());
        for (a, &p) in inner.iter().enumerate() {
            for (b, &q) in inner.iter().enumerate() {
                let value = energy.between(p, q);
                (0..3).for_each(|c| system[(3 * a + c, 3 * b + c)] += value);
            }
        }
        for place in &held {
            let n = [place.normal.x, place.normal.y, place.normal.z];
            for order in 1..=place.order {
                let scale = scale(place, order);
                let own: Vec<(usize, f64)> = place
                    .across
                    .iter()
                    .filter_map(|&(k, by)| Some((unknown[k]?, by[order])))
                    .collect();
                for &(a, x) in &own {
                    for &(b, y) in &own {
                        for (c, d) in (0..3).flat_map(|c| (0..3).map(move |d| (c, d))) {
                            system[(3 * a + c, 3 * b + d)] += scale * x * y * n[c] * n[d];
                        }
                    }
                }
            }
        }
        let system = system.cholesky().ok()?;
        let mut before = None;
        for round in 0..if held.is_empty() { 1 } else { ROUNDS } {
            let missed: Vec<_> = held.iter().map(|place| place.missed(&points)).collect();
            // (what the points before the first solution miss says nothing about the solutions)
            if round > 0 && !held.is_empty() {
                let squares = held.iter().zip(&missed).flat_map(|(place, missed)| {
                    (1..=place.order).map(|order| scale(place, order) * missed[order - 1] * missed[order - 1])
                });
                let left = sqrt(squares.sum::<f64>() / HELD_WEIGHT);
                if compare_with_tolerance(left, HELD_GOAL, 0.0) != Comparison::Greater {
                    break;
                }
                // Conditions that can be held are missed by less from round to round; these contradict each other.
                if before.is_some_and(|before| compare_with_tolerance(left, before, 0.0) != Comparison::Less) {
                    return None;
                }
                before = Some(left);
            }
            Trace::count(Counter::LightNetSolves, 1);
            // The change of the inner points at which the energy and what is missed balance.
            let mut right = vec![Vec3::ZERO; inner.len()];
            for (right, &p) in right.iter_mut().zip(&inner) {
                *right = points
                    .iter()
                    .enumerate()
                    .fold(Vec3::ZERO, |sum, (q, &point)| sum - point * energy.between(p, q));
            }
            for (place, missed) in held.iter_mut().zip(missed) {
                for order in 1..=place.order {
                    if round > 0 {
                        place.owed[order - 1] += missed[order - 1];
                    }
                    let asked = scale(place, order) * (missed[order - 1] + place.owed[order - 1]);
                    for &(k, by) in &place.across {
                        if let Some(k) = unknown[k] {
                            right[k] = right[k] + place.normal * (asked * by[order]);
                        }
                    }
                }
            }
            let mut change: Vec<f64> = right.iter().flat_map(|p| [p.x, p.y, p.z]).collect();
            system.solve_in_place(&mut change);
            for (&at, by) in inner.iter().zip(change.as_chunks::<3>().0) {
                points[at] = points[at] + Vec3::new(by[0], by[1], by[2]);
            }
        }
        Some(points)
    }

    /// What a net between the curves `rows` has to continue along side `side`, at [`HELD`] places per interval and control
    /// point that counts there: at the middles of even parts, since the ends are the corners, where the net is settled by
    /// the curves.
    fn held(&self, side: usize, rows: [&Rows; 2]) -> Vec<Held<'_>> {
        let axis = side % 2;
        let (own, other) = (&rows[axis].knots, &rows[1 - axis].knots);
        let is_at_end = SIDES_ALONG[axis][1] == side;
        let edge = if is_at_end { other.range().1 } else { 0.0 };
        let across = other.basis(edge, ENERGY_ORDER);
        let stride = rows[1].knots.count();
        let parts = HELD * (own.degree() + 1) * (own.count() - own.degree());
        (0..parts)
            .filter_map(|part| {
                let x = (part as f64 + 0.5) / parts as f64;
                let along = own.basis(own.range().1 * x, 0);
                let OnSide { piece, t } = self.on_side(side, x);
                let fe = &self.chain[piece];
                let beside = self.src.beside(fe.edge).filter(|_| fe.continuity > Continuity::G0)?;
                let uv = beside.place(t, fe.continuity.order());
                let functions = (0..=own.degree()).flat_map(|r| (0..=other.degree()).map(move |s| (r, s)));
                let across = functions.map(|(r, s)| {
                    let (i, j) = (along.first() as usize + r, across.first() as usize + s);
                    let at = if axis == 0 { i * stride + j } else { j * stride + i };
                    (at, std::array::from_fn(|order| along.at(0, r) * across.at(order, s)))
                });
                Some(Held {
                    beside,
                    uv,
                    normal: beside.normal(uv),
                    order: fe.continuity.order(),
                    runs_along: axis,
                    across: across.collect(),
                    owed: [0.0; ENERGY_ORDER],
                })
            })
            .collect()
    }

    /// Whether the net `surface` meets side `side`, along which its curves are `rows`, in all that is asked for there
    /// ([`JOINT_LIMITS`]).
    fn joins(&self, surface: &NurbsSurface, side: usize, rows: &Rows) -> bool {
        let axis = side % 2;
        let (from, to) = rows.knots.range();
        let across = if SIDES_ALONG[axis][0] == side {
            0.0
        } else {
            let other = if axis == 0 {
                surface.v_knots()
            } else {
                surface.u_knots()
            };
            other.range().1
        };
        let parts = JUDGED * (rows.knots.count() - rows.knots.degree());
        part_bounds(0.0, 1.0, parts).all(|x| {
            let along = from + (to - from) * x;
            let [u, v] = if axis == 0 { [along, across] } else { [across, along] };
            let d = surface.derivatives(u, v, ENERGY_ORDER);
            let OnSide { piece, t } = self.on_side(side, x);
            let fe = &self.chain[piece];
            let point = self.src.curve(fe.edge).eval(t);
            let Some(beside) = self.src.beside(fe.edge).filter(|_| fe.continuity > Continuity::G0) else {
                return is_within(d.at(0, 0).dist(point), JOINT_LIMITS.gap);
            };
            // The fill lies to the left of the chain about its normal, the face to the right.
            let tangent = self.src.tangent(fe.edge, t) * if fe.forward { 1.0 } else { -1.0 };
            let uv = beside.place(t, fe.continuity.order());
            let theirs = beside.surface.derivatives(uv.x, uv.y, ENERGY_ORDER);
            let sides = d.normal().and_then(|normal| {
                let own = JointSide {
                    point: d.at(0, 0),
                    normal,
                    bend: d.normal_curvature_rate(normal, normal.cross(tangent).normalized()?),
                };
                let facing = self.facing(piece, beside, beside.normal(uv), normal);
                let away = tangent.cross(facing).normalized()?;
                let other = JointSide {
                    point,
                    normal: facing,
                    bend: theirs.normal_curvature_rate(facing, away),
                };
                Some((own, other))
            });
            sides.is_some_and(|(own, other)| {
                let asked = Continuity::ALL.into_iter().filter(|&level| level <= fe.continuity);
                asked.into_iter().all(|level| {
                    own.mismatch(&other, level)
                        .is_some_and(|value| is_within(value, JOINT_LIMITS.of(level)))
                })
            })
        })
    }

    /// The normal `normal` of the face beside a piece, turned to the outward side of the fill: against the face's own where
    /// both run along the edge the same way, and to that of the fill, `own`, where the fill need not face as it does.
    fn facing(&self, piece: usize, beside: &MeowBeside, normal: Vec3, own: Vec3) -> Vec3 {
        let fe = &self.chain[piece];
        let is_turned = if fe.joins {
            beside.along == fe.forward
        } else {
            compare_exact(
                normal.dot(own),
                0.0,
                "either sign of a normal is taken, a tie misses the tangent plane",
            )
            .is_lt()
        };
        if is_turned { -normal } else { normal }
    }
}

/// The point of the curve with the control points `points` where its functions are `basis`.
fn combined(basis: &Basis, degree: usize, points: &[Vec3]) -> Vec3 {
    let first = basis.first() as usize;
    (0..=degree).fold(Vec3::ZERO, |sum, r| sum + points[first + r] * basis.at(0, r))
}

/// The fits of curves over one knot vector to points at the same parameters, by least squares, with the points and the
/// first derivatives given at the ends.
struct CurveFit {
    bases: Vec<Basis>,
    /// The functions at the start and at the end, with their derivatives.
    ends: [Basis; 2],
    /// The control points the ends settle, from each: one more than the order of the derivatives given there.
    settled: [usize; 2],
    degree: usize,
    count: usize,
    /// The normal equations of the other control points; none where there are none.
    normal: Option<Cholesky>,
}

impl CurveFit {
    /// The fits over `knots` at `places`, the first and the last one the ends, with the derivatives up to the orders `orders`
    /// given there: fewer where there are not control points for all. None where the places do not settle the control
    /// points.
    fn new(knots: &KnotVector, places: impl Iterator<Item = f64>, orders: [usize; 2]) -> Option<CurveFit> {
        let bases: Vec<Basis> = places.map(|x| knots.basis(x, 0)).collect();
        let (degree, count) = (knots.degree(), knots.count());
        // (the derivatives at an end up to the degree belong to as many control points, half of all at the most)
        let settled = orders.map(|order| 1 + order.min(count / 2 - 1).min(degree));
        let (from, to) = knots.range();
        let mut fit = CurveFit {
            bases,
            ends: [from, to].map(|x| knots.basis(x, ENERGY_ORDER)),
            settled,
            degree,
            count,
            normal: None,
        };
        let free = fit.free();
        if !free.is_empty() {
            let mut normal = Matrix::zeros(free.len(), free.len());
            for basis in &fit.bases {
                for (i, x) in fit.free_functions(basis) {
                    fit.free_functions(basis).for_each(|(j, y)| normal[(i, j)] += x * y);
                }
            }
            fit.normal = Some(normal.cholesky().ok()?);
        }
        Some(fit)
    }

    /// The control points the ends do not settle.
    fn free(&self) -> std::ops::Range<usize> {
        self.settled[0]..self.count - self.settled[1]
    }

    /// The functions of `basis` that belong to free control points, by their place among these, with their values.
    fn free_functions<'a>(&self, basis: &'a Basis) -> impl Iterator<Item = (usize, f64)> + use<'a> {
        let (first, free) = (basis.first() as usize, self.free());
        (0..=self.degree)
            .filter({
                let free = free.clone();
                move |r| free.contains(&(first + r))
            })
            .map(move |r| (first + r - free.start, basis.at(0, r)))
    }

    /// The control points of the curve from the first to the last of `through` that lies nearest to the others, with the
    /// derivatives `ends` at these.
    fn through(&self, through: &[Vec3], ends: &[CurveDerivatives; 2]) -> Vec<Vec3> {
        let last = self.count - 1;
        let mut points = vec![Vec3::ZERO; self.count];
        // Each derivative at an end belongs to one control point more than the one before.
        for (end, (basis, given)) in self.ends.iter().zip(ends).enumerate() {
            let at = |k: usize| if end == 0 { (k, k) } else { (last - k, self.degree - k) };
            let ends_at = [through[0], through[through.len() - 1]][end];
            for order in 0..self.settled[end] {
                let asked = if order == 0 { ends_at } else { given.at(order) };
                let rest = (0..order).fold(asked, |rest, k| rest - points[at(k).0] * basis.at(order, at(k).1));
                let (point, function) = at(order);
                points[point] = rest * (1.0 / basis.at(order, function));
            }
        }
        if let Some(normal) = &self.normal {
            let mut right = vec![Vec3::ZERO; self.free().len()];
            for (basis, &point) in self.bases.iter().zip(through) {
                let rest = point - combined(basis, self.degree, &points);
                self.free_functions(basis)
                    .for_each(|(i, x)| right[i] = right[i] + rest * x);
            }
            points[self.free()].copy_from_slice(&normal.solve_points(&right));
        }
        points
    }

    /// The point at place `k` of the curve over `points`.
    fn point(&self, points: &[Vec3], k: usize) -> Vec3 {
        combined(&self.bases[k], self.degree, points)
    }
}

/// The integral of the squared third derivatives of a net by its parameters, times the area of the rectangle: a number
/// without a unit, as a quadratic form of the control points.
struct Energy {
    /// Per direction and order the integrals of the products of the derivatives of two functions.
    products: [[Matrix; ENERGY_ORDER + 1]; 2],
    area: f64,
    stride: usize,
}

impl Energy {
    fn new(u: &KnotVector, v: &KnotVector) -> Energy {
        Energy {
            products: [products(u), products(v)],
            area: u.range().1 * v.range().1,
            stride: v.count(),
        }
    }

    /// The row and the column of the control point at the place `at` of the net.
    fn place(&self, at: usize) -> [usize; 2] {
        [at / self.stride, at % self.stride]
    }

    /// The entry of the control points at the places `p` and `q` of the net.
    fn between(&self, p: usize, q: usize) -> f64 {
        let ([i, j], [k, l]) = (self.place(p), self.place(q));
        let [along, across] = &self.products;
        let sum: f64 = (0..=ENERGY_ORDER)
            .map(|a| ENERGY_COUNTS[a] * along[a][(i, k)] * across[ENERGY_ORDER - a][(j, l)])
            .sum();
        sum * self.area
    }
}

/// Per order up to [`ENERGY_ORDER`] the integrals of the products of the derivatives of two functions over `knots`.
fn products(knots: &KnotVector) -> [Matrix; ENERGY_ORDER + 1] {
    let count = knots.count();
    let mut products = std::array::from_fn(|_| Matrix::zeros(count, count));
    // (exact for the square of a polynomial of the degree)
    let (x, w) = gauss_legendre(knots.degree() + 1);
    let mut breaks = knots.knots().to_vec();
    breaks.dedup();
    for ends in breaks.windows(2) {
        let (middle, half) = ((ends[0] + ends[1]) / 2.0, (ends[1] - ends[0]) / 2.0);
        for (x, w) in x.iter().zip(&w) {
            let basis = knots.basis(middle + half * x, ENERGY_ORDER);
            let first = basis.first() as usize;
            for (order, product) in products.iter_mut().enumerate() {
                for (r, s) in (0..=knots.degree()).flat_map(|r| (0..=knots.degree()).map(move |s| (r, s))) {
                    product[(first + r, first + s)] += half * w * basis.at(order, r) * basis.at(order, s);
                }
            }
        }
    }
    products
}
