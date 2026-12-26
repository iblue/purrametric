//! The band of a ring: the cylinder of parameters [0, l) × [0, w], closed round u, over which two closed chains are
//! filled where the plane of the chains does not hold the ring. Chain a lies on the line v = 0 and runs along +u,
//! chain b on the line v = w and runs along −u, so that both have the fill on their left about its outward side
//! S_u × S_v. Each chain lies on its line by length. Chain b is laid so that its anchors, vertices that are each other's
//! nearest points with vertices of chain a, lie at the u of their partners, by length between them; without anchors
//! it is turned round its line to where the band twists least.

use std::cmp::Ordering;

use pm_geometry::CurveEval;
use pm_numerics::{Comparison, LINEAR_RESOLUTION, Vec2, Vec3, compare_exact, compare_with_tolerance, same_parameter};

use super::domain::{length_table, table_at};
use super::support::V3;
use super::{FillEdge, MeowFailure, MeowSource};

/// Points of a chain among which the nearest to a vertex of the other chain is sought. Their nearest distance is an
/// upper bound of the true one, which a vertex at the true nearest point never exceeds; so many keep the bound within a
/// small share of a piece of the chain.
const NEAREST_SAMPLES: usize = 4096;

/// Points of chain a at which the turn of chain b of the least twist is sought first, against
/// `TWIST_COARSE` · `TWIST_REFINE` turns of chain b.
const TWIST_COARSE: usize = 64;

/// Turns of chain b tried per point of chain a in the first search for the least twist.
const TWIST_REFINE: usize = 12;

/// Points of chain a over which the twist is summed where the turn of chain b is settled between the two turns beside
/// the best of the first search. Between those turns the sum is smooth in the turn, and the minimum is found by golden
/// section to the parameter resolution.
const TWIST_SAMPLES: usize = 2048;

/// Points round the ring at which the band's width is the mean distance of the two chains.
const WIDTH_SAMPLES: usize = 64;

/// A chain by length: per piece its parameter against its share of the piece's length, where the piece starts along
/// the chain (as a share of the chain's length) and its share of the chain.
///
/// Invariant: the shares are not negative and add up to one, the starts are their sums before each piece; each table
/// runs from the piece's start to its end, its shares rising from 0 to 1. Established by [`ByLength::new`].
struct ByLength {
    /// The pieces' indices in the row of all chains.
    pieces: Vec<usize>,
    tables: Vec<Vec<(f64, f64)>>,
    starts: Vec<f64>,
    shares: Vec<f64>,
    length: f64,
}

impl ByLength {
    /// The chain of the pieces `pieces` of the row `chain`.
    ///
    /// # Preconditions
    /// The pieces are not empty and their lengths add up to more than zero.
    fn new(src: &MeowSource, chain: &[FillEdge], pieces: std::ops::Range<usize>) -> ByLength {
        let (tables, lengths): (Vec<_>, Vec<f64>) = pieces.clone().map(|i| length_table(src, &chain[i])).unzip();
        let length: f64 = lengths.iter().sum();
        assert!(
            compare_exact(length, 0.0, "a sum of lengths, checked against the precondition") == Ordering::Greater,
            "a chain of a band has a length"
        );
        let shares: Vec<f64> = lengths.iter().map(|l| l / length).collect();
        let starts = shares
            .iter()
            .scan(0.0, |sum, share| {
                let start = *sum;
                *sum += share;
                Some(start)
            })
            .collect();
        ByLength {
            pieces: pieces.collect(),
            tables,
            starts,
            shares,
            length,
        }
    }

    /// The piece (its index among the chain's pieces) and its parameter at the share x of the chain, taken modulo one.
    fn at(&self, x: f64) -> (usize, f64) {
        let x = x.rem_euclid(1.0);
        let k = self
            .starts
            .partition_point(|&s| {
                compare_exact(s, x, "shares of one chain by length, which rise from piece to piece")
                    != Ordering::Greater
            })
            .saturating_sub(1);
        let within = match compare_exact(self.shares[k], 0.0, "the share of a piece as computed: none is a point") {
            Ordering::Greater => ((x - self.starts[k]) / self.shares[k]).clamp(0.0, 1.0),
            Ordering::Less | Ordering::Equal => 0.0,
        };
        (k, parameter_at(&self.tables[k], within))
    }

    /// The point at the share x of the chain, taken modulo one.
    fn point(&self, src: &MeowSource, chain: &[FillEdge], x: f64) -> Vec3 {
        let (k, t) = self.at(x);
        src.curve(chain[self.pieces[k]].edge).eval(t)
    }

    /// The vertices: the share and the point where each piece starts, with the tolerance of the joint there.
    fn vertices(&self, src: &MeowSource, chain: &[FillEdge]) -> Vec<(f64, Vec3, f64)> {
        (0..self.pieces.len())
            .map(|k| {
                let fe = &chain[self.pieces[k]];
                (
                    self.starts[k],
                    src.curve(fe.edge).eval(self.tables[k][0].0),
                    fe.joint_tolerance,
                )
            })
            .collect()
    }

    /// The distance from p to the nearest of [`NEAREST_SAMPLES`] points of the chain: an upper bound of its distance
    /// from the chain.
    fn nearest(&self, src: &MeowSource, chain: &[FillEdge], p: Vec3) -> f64 {
        (0..NEAREST_SAMPLES)
            .map(|i| self.point(src, chain, i as f64 / NEAREST_SAMPLES as f64).dist3(p))
            .fold(f64::INFINITY, |m, d| {
                smaller(
                    m,
                    d,
                    "distances measured the same way; of equal ones either is the nearest",
                )
            })
    }
}

/// The parameter at the share `share` of a piece's table of (parameter, share), linear between its entries.
///
/// # Preconditions
/// The table has at least two entries and its shares rise from 0 to 1; `share` lies in [0, 1].
fn parameter_at(table: &[(f64, f64)], share: f64) -> f64 {
    let n = table.len();
    let i = table
        .partition_point(|q| {
            compare_exact(q.1, share, "shares of one table, which rise from entry to entry") == Ordering::Less
        })
        .clamp(1, n - 1);
    let ((t0, s0), (t1, s1)) = (table[i - 1], table[i]);
    match compare_exact(s1, s0, "two shares of one table as computed: equal ones are no step") {
        Ordering::Greater => t0 + (t1 - t0) * (share - s0) / (s1 - s0),
        Ordering::Less | Ordering::Equal => t0,
    }
}

/// The smaller of a and b, the first of equal ones.
fn smaller(a: f64, b: f64, reason: &'static str) -> f64 {
    match compare_exact(b, a, reason) {
        Ordering::Less => b,
        Ordering::Equal | Ordering::Greater => a,
    }
}

/// How chain b's places correspond to chain a's. A place of chain a is its share x of chain a's length from its start;
/// one of chain b its share y of chain b's length from its start, run against chain b's direction (so that both run
/// the same way round the ring).
#[derive(Clone, Debug, PartialEq)]
enum Correspondence {
    /// x = y − the turn.
    Turned(f64),
    /// By length between anchors: the (x, y) of each, in chain a's order, chain b's in the same order round the ring.
    Anchored(Vec<(f64, f64)>),
}

impl Correspondence {
    /// Chain a's place x at chain b's place y, not taken modulo one: continuous in y except where y passes the first
    /// anchor, where it moves by one.
    fn to_a(&self, y: f64) -> f64 {
        match self {
            Correspondence::Turned(turn) => y - turn,
            Correspondence::Anchored(anchors) => {
                let swapped: Vec<(f64, f64)> = anchors.iter().map(|&(x, y)| (y, x)).collect();
                by_anchors(&swapped, y)
            }
        }
    }

    /// Chain b's place y at chain a's place x, as [`Correspondence::to_a`] the other way.
    fn to_b(&self, x: f64) -> f64 {
        match self {
            Correspondence::Turned(turn) => x + turn,
            Correspondence::Anchored(anchors) => by_anchors(anchors, x),
        }
    }
}

/// The place that corresponds to `z` by the pairs (from, to), linear between them round the ring: from the first pair
/// on, the pairs' places rise round the ring on both sides.
///
/// # Preconditions
/// At least one pair; the pairs' places on either side lie in the same order round the ring.
fn by_anchors(pairs: &[(f64, f64)], z: f64) -> f64 {
    let n = pairs.len();
    let (from0, to0) = pairs[0];
    let reason = "places round the ring taken modulo one, in the order of the anchors";
    let from = |k: usize| {
        if k == n {
            1.0
        } else {
            (pairs[k].0 - from0).rem_euclid(1.0)
        }
    };
    let to = |k: usize| {
        if k == n {
            1.0
        } else {
            (pairs[k].1 - to0).rem_euclid(1.0)
        }
    };
    let zz = (z - from0).rem_euclid(1.0);
    let k = (0..n)
        .rfind(|&k| compare_exact(from(k), zz, reason) != Ordering::Greater)
        .unwrap_or(0);
    let f = match compare_exact(from(k + 1), from(k), reason) {
        Ordering::Greater => (zz - from(k)) / (from(k + 1) - from(k)),
        Ordering::Less | Ordering::Equal => 0.0,
    };
    to0 + to(k) + (to(k + 1) - to(k)) * f
}

/// The anchors of two chains: vertices of each that are each other's nearest points on the other chain (a rim and its
/// offset: the ends of their pieces), each vertex of chain b at most once, as (x, y) in chain a's order; none unless
/// chain b's lie in the same order round the ring. A vertex is the nearest point where it lies no farther than the
/// nearest of the chain's samples, within the sum of the two vertices' tolerances.
fn anchors(src: &MeowSource, chain: &[FillEdge], a: &ByLength, b: &ByLength) -> Option<Vec<(f64, f64)>> {
    let (va, vb) = (a.vertices(src, chain), b.vertices(src, chain));
    let nearest_within = |d: f64, nearest: f64, tol: f64| match compare_with_tolerance(d, nearest, tol) {
        Comparison::Less | Comparison::Within => true,
        Comparison::Greater => false,
    };
    let mut out: Vec<(f64, f64)> = Vec::new();
    let mut taken: Vec<usize> = Vec::new();
    for &(x, pa, ta) in &va {
        let to_b = b.nearest(src, chain, pa);
        let Some((kb, &(sb, pb, tb))) = vb
            .iter()
            .enumerate()
            .filter(|(_, (_, q, tb))| nearest_within(q.dist3(pa), to_b, ta + tb))
            .min_by(|(_, (_, p, _)), (_, (_, q, _))| {
                compare_exact(
                    p.dist3(pa),
                    q.dist3(pa),
                    "distances measured the same way; the first of equal ones",
                )
            })
        else {
            continue;
        };
        if nearest_within(pa.dist3(pb), a.nearest(src, chain, pb), ta + tb) && !taken.contains(&kb) {
            taken.push(kb);
            out.push((x, (1.0 - sb).rem_euclid(1.0)));
        }
    }
    if out.is_empty() {
        return None;
    }
    // (chain b's places of the anchors rise round the ring: they fall back at most once)
    let falls = (0..out.len())
        .filter(|&k| {
            compare_exact(
                out[(k + 1) % out.len()].1,
                out[k].1,
                "places of the vertices of one chain as computed",
            ) != Ordering::Greater
        })
        .count();
    (falls <= 1).then_some(out)
}

/// The turn of chain b at which the band twists least: the sum of the squared distances of the two chains' points at
/// the same place is least ([`Correspondence::Turned`]).
fn least_twist(src: &MeowSource, chain: &[FillEdge], a: &ByLength, b: &ByLength) -> f64 {
    let point_b = |y: f64| b.point(src, chain, 1.0 - y);
    let reason = "sums of squared distances of the same points; of equal ones either is the least";
    let (n, m) = (TWIST_COARSE, TWIST_COARSE * TWIST_REFINE);
    let pa: Vec<Vec3> = (0..n).map(|j| a.point(src, chain, j as f64 / n as f64)).collect();
    let pb: Vec<Vec3> = (0..m).map(|j| point_b(j as f64 / m as f64)).collect();
    let coarse = |k: usize| -> f64 { (0..n).map(|j| pa[j].dist2(pb[(j * TWIST_REFINE + k) % m])).sum() };
    let costs: Vec<f64> = (0..m).map(coarse).collect();
    let best = (0..m)
        .min_by(|&i, &j| compare_exact(costs[i], costs[j], reason))
        .expect("the first search tries turns");
    let fine: Vec<Vec3> = (0..TWIST_SAMPLES)
        .map(|j| a.point(src, chain, (j as f64 + 0.5) / TWIST_SAMPLES as f64))
        .collect();
    let twist = |turn: f64| -> f64 {
        (0..TWIST_SAMPLES)
            .map(|j| fine[j].dist2(point_b((j as f64 + 0.5) / TWIST_SAMPLES as f64 + turn)))
            .sum()
    };
    let step = 1.0 / m as f64;
    let (mut lo, mut hi) = ((best as f64 - 1.0) * step, (best as f64 + 1.0) * step);
    let golden = 0.5 * (pm_numerics::sqrt(5.0) - 1.0);
    let (mut x1, mut x2) = (hi - golden * (hi - lo), lo + golden * (hi - lo));
    let (mut f1, mut f2) = (twist(x1), twist(x2));
    while !same_parameter(lo, hi) {
        match compare_exact(f1, f2, reason) {
            Ordering::Less => {
                (hi, x2, f2) = (x2, x1, f1);
                x1 = hi - golden * (hi - lo);
                f1 = twist(x1);
            }
            Ordering::Equal | Ordering::Greater => {
                (lo, x1, f1) = (x1, x2, f2);
                x2 = lo + golden * (hi - lo);
                f2 = twist(x2);
            }
        }
    }
    0.5 * (lo + hi)
}

/// A ring laid onto its band: the cylinder [0, l) × [0, w], closed round u.
///
/// Invariant: `l` and `w` lie above the linear resolution; per piece of the two chains (in the row of
/// `chain_order`, chain a's pieces first) whether it lies on the line v = w (chain b) or v = 0 (chain a), and a table
/// of (t, u) from the piece's start to its end in the chain's direction, u rising along chain a and falling along chain
/// b, continuous from piece to piece along each chain except from its last piece back to its first, where it moves by
/// l. Established by [`Band::new`].
pub(super) struct Band {
    /// The length of the band round the ring: the mean of the chains' lengths.
    pub(super) l: f64,
    /// Its width across: the mean distance of the chains' points at the same u.
    pub(super) w: f64,
    of_b: Vec<bool>,
    tables: Vec<Vec<(f64, f64)>>,
}

impl Band {
    /// The band of the ring whose chains are the first `first` pieces of `chain` (chain a) and the rest (chain b).
    ///
    /// # Preconditions
    /// 0 < `first` < the number of pieces; both chains run with the fill on their left about its outward side.
    ///
    /// # Errors
    /// [`MeowFailure::NoDomain`] where the chains lie on each other: the band's length or width is not above the linear
    /// resolution.
    ///
    /// # Cost
    /// A table of lengths per piece; per vertex the nearest of [`NEAREST_SAMPLES`] points of the other chain, and back;
    /// without anchors the twist at about a hundred turns of [`TWIST_SAMPLES`] points each.
    pub(super) fn new(src: &MeowSource, chain: &[FillEdge], first: usize) -> Result<Band, MeowFailure> {
        assert!(
            0 < first && first < chain.len(),
            "a ring has two chains of at least one piece each, got {first} of {}",
            chain.len()
        );
        let a = ByLength::new(src, chain, 0..first);
        let b = ByLength::new(src, chain, first..chain.len());
        let l = 0.5 * (a.length + b.length);
        let correspondence = match anchors(src, chain, &a, &b) {
            Some(anchors) => Correspondence::Anchored(anchors),
            None => Correspondence::Turned(least_twist(src, chain, &a, &b)),
        };
        let w = (0..WIDTH_SAMPLES)
            .map(|j| {
                let x = (j as f64 + 0.5) / WIDTH_SAMPLES as f64;
                let y = correspondence.to_b(x);
                a.point(src, chain, x).dist3(b.point(src, chain, 1.0 - y))
            })
            .sum::<f64>()
            / WIDTH_SAMPLES as f64;
        let thin = |x: f64| match compare_with_tolerance(x, 0.0, LINEAR_RESOLUTION) {
            Comparison::Less | Comparison::Within => true,
            Comparison::Greater => false,
        };
        if thin(l) || thin(w) {
            return Err(MeowFailure::NoDomain);
        }
        let mut tables = Vec::with_capacity(chain.len());
        let mut of_b = Vec::with_capacity(chain.len());
        for (by, on_b) in [(&a, false), (&b, true)] {
            // (each entry's u, then moved by whole lengths of the band to lie by the entry before it along the chain)
            let mut before: Option<f64> = None;
            for k in 0..by.pieces.len() {
                let table: Vec<(f64, f64)> = by.tables[k]
                    .iter()
                    .map(|&(t, share)| {
                        let x = by.starts[k] + by.shares[k] * share;
                        let u = l * if on_b { correspondence.to_a(1.0 - x) } else { x };
                        let u = before.map_or(u, |near| near + (u - near + 0.5 * l).rem_euclid(l) - 0.5 * l);
                        before = Some(u);
                        (t, u)
                    })
                    .collect();
                tables.push(table);
                of_b.push(on_b);
            }
        }
        Ok(Band { l, w, of_b, tables })
    }

    /// Piece pi's point at its parameter t over the band.
    pub(super) fn uv(&self, pi: usize, t: f64) -> Vec2 {
        Vec2::new(table_at(&self.tables[pi], t), if self.of_b[pi] { self.w } else { 0.0 })
    }

    /// The length of piece pi per share of the period of u, at its start or at its end: the speed of its curve over the
    /// slope of the parabola through the three places of its table there.
    ///
    /// # Preconditions
    /// The table of the piece has three places.
    pub(super) fn stretch(&self, src: &MeowSource, fe: &FillEdge, pi: usize, at_end: bool) -> f64 {
        let table = &self.tables[pi];
        let last = table.len() - 1;
        let [(t0, u0), (t1, u1), (t2, u2)] = [0, 1, 2].map(|k| table[if at_end { last - k } else { k }]);
        let (near, far) = ((u1 - u0) / (t1 - t0), (u2 - u0) / (t2 - t0));
        let slope = near + (near - far) * (t1 - t0) / (t2 - t1);
        src.curve(fe.edge).derivatives(t0, 1).at(1).length() / slope.abs() * self.l
    }

    /// Whether piece pi lies on chain b (the line v = w).
    pub(super) fn of_b(&self, pi: usize) -> bool {
        self.of_b[pi]
    }

    /// The table of piece pi: its parameter against its place u round the ring, from the piece's start to its end in
    /// the chain's direction, u rising along chain a and falling along chain b (see the invariant).
    pub(super) fn table(&self, pi: usize) -> &[(f64, f64)] {
        &self.tables[pi]
    }
}

#[cfg(test)]
#[path = "band_tests.rs"]
mod tests;
