//! The band of a function g of one variable: the closed set where |g| ≤ τ, decided by enclosures of g over parts of
//! its range, and the result of each connected part of it. For the intersection of a curve with a surface, g the
//! signed distance of the curve from the surface along its parameter and τ the tolerance: where the curve comes within
//! the tolerance of the surface, it lies on it by the tolerance model, and what is left to decide is the structure of
//! each part of the band, never a side of the noise.
//!
//! **Parts.** The range is halved, the left half first, until the caller's enclosure proves for a part ([`Verdict`])
//! that g lies above τ or below −τ over it (no band there), within [−τ, τ] (band), that g is monotone over it, or that
//! g″ keeps its sign over it (at most one extremum, the root of g′, which splits the part into two monotone ones). A
//! monotone part is resolved by the exact values of g at its ends: each end lies below, in or above the band, and
//! where the ends lie on different levels, the borders of the band between them are the roots of g ∓ τ. A part that
//! nothing proves when it is no wider than the width asked is undecided, and so is the band: the search fails there
//! ([`BandError::Undecided`]).
//!
//! **The borders belong to the band.** A value of g within the accuracy of ±τ counts as in the band, the closed set:
//! the explicit treatment of a value that does not lie clearly on one side of the bound. Both readings describe the
//! same set within the tolerance, and the rule fixes which one holds, so that a sweep of g across the bound changes the
//! result once.
//!
//! **Beyond the range.** A part of the band that reaches an end of the range is followed beyond it, as far as g is
//! defined (the outer range), until it meets a border: its result is a property of g, not of where the range ends (a
//! curve that ends on a surface it touches touches it there, and one that ends where it crosses it crosses it). The
//! search beyond an end grows by doubling from the length of the last piece; where it cannot decide a part there, the
//! part of the band ends at the end of what was decided, as it would at an end of the outer range. The caller keeps
//! what lies in its range.
//!
//! **Result per connected part of the band** ([`BandPart`]). A border is where g crosses −τ or +τ; an end of the range
//! searched is no border.
//!
//! - Borders of both signs: a crossing, at the zero of g between them.
//! - Otherwise, where g is proven monotone over the part (a passage through the band at an end of the range): a
//!   crossing at its zero in the part, at the end where g lies there within the accuracy of zero; nothing where g ends
//!   within the band before it reaches zero.
//! - Otherwise, where g″ is proven not to vanish over the part: a touch at the extremum of g where g′ changes its sign
//!   over the part, else the passage above.
//! - Otherwise, and for a part that covers the whole range asked for, wherever its borders lie beyond it: the function
//!   lies within the band over the part, a lying part.
//!
//! Nothing here compares a size of the band against a bound: what a part is follows from its borders and from what is
//! proven of g over it.
//!
//! Decision: the result of a part from the borders and the proofs over the whole part, not from its length or from the
//! depth of g. A short part of the band may be a lying part (a curve that leaves a surface where its curvature
//! vanishes), a long one a touch (a flat curve along a curved surface whose curvatures differ). Rejected: a lying part
//! only where the part is longer than a bound, which makes the result of a sweep jump at a bound that names nothing.

use std::cmp::Ordering;

use pm_trace::{Counter, Trace};

use crate::compare::{Comparison, classify};
use crate::range::Range;
use crate::roots::Roots;

/// What an enclosure of g proves over a part [a, b] of the range, for [`Band::find`]; the first that holds where
/// several do (a part above the band may also be monotone).
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Verdict {
    /// g > τ over the whole part.
    Above,
    /// g < −τ over the whole part.
    Below,
    /// −τ ≤ g ≤ τ over the whole part, and g lies in the range given there.
    Within(Range),
    /// g′ does not vanish over the part: g is strictly monotone there.
    Monotone,
    /// g″ does not vanish over the part: g′ is strictly monotone, so g has at most one extremum there.
    Curved,
    /// Nothing proven: the part is halved.
    Open,
}

/// The result of a connected part of the band, see the module.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum BandPart {
    /// g crosses zero at `t`; `zone` is the part of the band about it.
    Crossing {
        /// The zero of g.
        t: f64,
        /// The part of the band that holds the crossing.
        zone: (f64, f64),
    },
    /// g has its extremum at `t`, of the value `gap`, within the band; `zone` is the part of the band about it.
    Touch {
        /// The extremum of g.
        t: f64,
        /// The part of the band that holds the touch.
        zone: (f64, f64),
        /// g at the extremum.
        gap: f64,
    },
    /// g lies within the band over [t0, t1], in the range `gap`.
    Lying {
        /// The start of the part.
        t0: f64,
        /// The end of the part.
        t1: f64,
        /// A range that holds g over the part.
        gap: Range,
    },
}

/// Why the band could not be decided.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum BandError {
    /// No enclosure decides the part [t0, t1], which is no wider than the width asked.
    Undecided {
        /// The start of the part.
        t0: f64,
        /// The end of the part.
        t1: f64,
    },
    /// The search visited more than [`BAND_MAX_PARTS`] parts; `t` is the start of the part it stopped at.
    PartLimit {
        /// Where the search stopped.
        t: f64,
    },
    /// A root search did not converge in [t0, t1] (only for values that are not numbers).
    NotConverged {
        /// The start of the bracket.
        t0: f64,
        /// The end of the bracket.
        t1: f64,
    },
}

/// The most parts one search of the band visits before it gives up ([`BandError::PartLimit`]): 4,096. A part is cut
/// where its enclosure cannot decide it; along a stretch that lies within the band the parts are as long as the
/// enclosure stays within τ over them, about the length over which the enclosure of g gains τ, and about a crossing or
/// a touch of the band they shrink with log₂ of the range over the width asked. A search that needs more cuts g into
/// parts much shorter than its enclosures promise, a sign of an enclosure that does not converge; the limit bounds the
/// work at some milliseconds. The same order as the places of one clip of a curve against a patch.
pub const BAND_MAX_PARTS: usize = 4096;

/// Where a value of g lies against the band.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Level {
    /// Below −τ.
    Below,
    /// In [−τ, τ], its borders included within the accuracy.
    In,
    /// Above τ.
    Above,
}

/// What lies beside a part of the band where it ends: a border at −τ or +τ, or an end of the range.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Border {
    /// g crosses −τ there.
    Below,
    /// g crosses +τ there.
    Above,
    /// The range ends there.
    End,
    /// The part goes on into the next piece.
    Open,
}

/// A piece of the range as the halving decides it, in ascending order.
#[derive(Clone, Copy, Debug)]
enum Piece {
    /// g lies beyond the band over the part.
    Out,
    /// g lies within the band over [t0, t1], in the range.
    In { t0: f64, t1: f64, range: Range },
    /// g is monotone over [a.0, b.0], with its values at both ends.
    Monotone { a: (f64, f64), b: (f64, f64) },
}

/// A stretch of the band within one piece, with what lies beside it and whether g is monotone over it.
#[derive(Clone, Copy, Debug)]
struct Stretch {
    t0: f64,
    t1: f64,
    before: Border,
    after: Border,
    gap: Range,
    /// The direction of g over the stretch where it is monotone there: `Greater` rising, `Less` falling.
    monotone: Option<Ordering>,
    /// The crossing of a monotone piece that passes the whole band, found with the piece: its zero and zone.
    crossing: Option<(f64, (f64, f64))>,
}

/// The search of the band of a function of one variable.
pub enum Band {}

impl Band {
    /// The connected parts of the band {|g| ≤ τ} of g over [lo, hi], each with its result, ascending (see the module);
    /// a part that reaches an end of the range followed beyond it within `outer`.
    ///
    /// # Parameters
    /// - `range`: (lo, hi), the range of the parameter.
    /// - `outer`: the range over which g is defined, at least `range`; a part of the band that reaches an end of
    ///   `range` is followed into it. Equal to `range` where nothing lies beyond.
    /// - `bounds`: (τ, the accuracy, the width): τ the half width of the band, in the unit of g; the accuracy to which
    ///   `g` gives g and its roots are refined, a value within it of ±τ counts as in the band; the width of a part
    ///   below which an undecided part is not halved any more, in the unit of the parameter.
    /// - `verdict`: what an enclosure of g proves over a part [a, b] ([`Verdict`]). Called once per part.
    /// - `g`: g at t with its slope g′(t), exactly as far as the accuracy goes.
    /// - `slope`: g′ at t with its slope g″(t); the slope only proposes Newton steps of the search of an extremum, so a
    ///   rough one costs steps, not correctness.
    /// - `curved`: the sign of g″ where it is proven over the whole of [a, b], `Equal` where nothing is proven; asked
    ///   for the parts of the band that need it, halved down to the width.
    ///
    /// # Returns
    /// The parts of the band in ascending order; empty where g stays beyond τ over the whole range. A part that was
    /// followed beyond the range may lie partly or wholly outside it.
    ///
    /// # Preconditions
    /// lo < hi, both finite; `outer` holds [lo, hi], its ends finite or infinite; τ > 0, accuracy ≥ 0, width > 0;
    /// every verdict holds for g (a verdict that does not is a bug of the caller, and a part of the band may be lost).
    ///
    /// # Errors
    /// [`BandError::Undecided`] where no verdict decides a part of at most the width; [`BandError::PartLimit`] beyond
    /// [`BAND_MAX_PARTS`] parts within the range; [`BandError::NotConverged`] where a root search fails, only for values
    /// that are not numbers. Beyond the range none: the part of the band ends where the search there stops.
    ///
    /// # Cost
    /// One verdict per part visited; two values of g per monotone part (one shared with its neighbour), a search of a
    /// root of g′ per curved part, of g per crossing and of g ∓ τ per border of another part; per part of the band
    /// without a border of each sign the proofs of `curved`, from the whole part down to the width; beyond an end of the
    /// range, the parts of about log₂ of the reach of the band beyond it over the last piece. A few allocations for the
    /// pieces and the result.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::{Band, BandPart, Range, Verdict};
    ///
    /// // g(t) = t² − 0.25 over [−1, 1] with τ = 0.5: a parabola that dips 0.25 below zero, within the band from
    /// // −√0.75 to √0.75 and above it beyond. g″ = 2 everywhere: one touch at t = 0 with the gap −0.25.
    /// let tau = 0.5;
    /// let g = |t: f64| (t * t - 0.25, 2.0 * t);
    /// let verdict = |a: f64, b: f64| {
    ///     // The least t² over [a, b]: 0 where the part holds 0, else the smaller square. g″ = 2 > 0 everywhere.
    ///     let low = if a <= 0.0 && b >= 0.0 { 0.0 } else { (a * a).min(b * b) };
    ///     if low - 0.25 > tau { Verdict::Above } else { Verdict::Curved }
    /// };
    /// let parts = Band::find(
    ///     (-1.0, 1.0),
    ///     (-1.0, 1.0),
    ///     (tau, 1e-12, 1e-6),
    ///     verdict,
    ///     g,
    ///     |t| (2.0 * t, 2.0),
    ///     |_, _| std::cmp::Ordering::Greater,
    /// )
    /// .expect("g is decided everywhere");
    /// assert_eq!(parts.len(), 1);
    /// let BandPart::Touch { t, gap, zone } = parts[0] else { panic!("a touch") };
    /// assert!(t.abs() < 1e-9 && (gap + 0.25).abs() < 1e-12);
    /// assert!((zone.0 + 0.75f64.sqrt()).abs() < 1e-9 && (zone.1 - 0.75f64.sqrt()).abs() < 1e-9);
    /// ```
    pub fn find(
        range: (f64, f64),
        outer: (f64, f64),
        bounds: (f64, f64, f64),
        mut verdict: impl FnMut(f64, f64) -> Verdict,
        g: impl Fn(f64) -> (f64, f64),
        slope: impl Fn(f64) -> (f64, f64),
        curved: impl FnMut(f64, f64) -> Ordering,
    ) -> Result<Vec<BandPart>, BandError> {
        let (lo, hi) = range;
        let (tau, accuracy, width) = bounds;
        assert!(
            lo < hi && lo.is_finite() && hi.is_finite(),
            "a band is sought over a finite range lo < hi, got [{lo}, {hi}]"
        );
        assert!(
            outer.0 <= lo && hi <= outer.1,
            "the outer range of a band holds its range, got {outer:?} and [{lo}, {hi}]"
        );
        assert!(
            tau > 0.0 && accuracy >= 0.0 && width > 0.0,
            "a band needs τ > 0, an accuracy ≥ 0 and a width > 0, got {tau}, {accuracy} and {width}"
        );
        let mut search = Search {
            range,
            lo,
            hi,
            tau,
            accuracy,
            width,
        };
        let mut pieces = search.pieces((lo, hi), &mut verdict, &g, &slope)?;
        search.beyond(&mut pieces, outer, &mut verdict, &g, &slope);
        let stretches = search.stretches(&pieces, &g)?;
        search.parts(&stretches, &g, &slope, curved)
    }
}

/// The constants of one search.
struct Search {
    /// The range asked for.
    range: (f64, f64),
    /// The range searched: the range asked for, grown where a part of the band was followed beyond it.
    lo: f64,
    hi: f64,
    tau: f64,
    accuracy: f64,
    width: f64,
}

impl Search {
    /// Where the value `value` of g lies against the band, its borders in it within the accuracy.
    fn level(&self, value: f64) -> Level {
        match classify(value - self.tau, self.accuracy) {
            Comparison::Greater => Level::Above,
            Comparison::Less | Comparison::Within => match classify(value + self.tau, self.accuracy) {
                Comparison::Less => Level::Below,
                Comparison::Within | Comparison::Greater => Level::In,
            },
        }
    }

    /// True if the band goes on beyond the start (`at_end` false) or the end of the pieces `pieces`: the piece there
    /// lies within the band, or is monotone with its value there in it.
    fn open_at(&self, pieces: &[Piece], at_end: bool) -> bool {
        let piece = if at_end { pieces.last() } else { pieces.first() };
        match piece {
            Some(Piece::In { .. }) => true,
            Some(Piece::Monotone { a, b }) => self.level(if at_end { b.1 } else { a.1 }) == Level::In,
            Some(Piece::Out) | None => false,
        }
    }

    /// The length of the piece at the start (`at_end` false) or the end of `pieces`; the whole range where it is beyond
    /// the band.
    fn length_at(&self, pieces: &[Piece], at_end: bool) -> f64 {
        let piece = if at_end { pieces.last() } else { pieces.first() };
        match piece {
            Some(Piece::In { t0, t1, .. }) => t1 - t0,
            Some(Piece::Monotone { a, b }) => b.0 - a.0,
            Some(Piece::Out) | None => self.hi - self.lo,
        }
    }

    /// The pieces `pieces` of the range extended beyond its ends into `outer` while the band goes on there (see the
    /// module): by steps that double from the length of the last piece, each searched alone; a step that cannot be
    /// decided ends the extension. The range of the search becomes what was searched.
    fn beyond(
        &mut self,
        pieces: &mut Vec<Piece>,
        outer: (f64, f64),
        verdict: &mut impl FnMut(f64, f64) -> Verdict,
        g: &impl Fn(f64) -> (f64, f64),
        slope: &impl Fn(f64) -> (f64, f64),
    ) {
        for at_end in [false, true] {
            let mut step = self.length_at(pieces, at_end);
            loop {
                let (from, to) = if at_end {
                    (self.hi, (self.hi + step).min(outer.1))
                } else {
                    ((self.lo - step).max(outer.0), self.lo)
                };
                if from >= to || !self.open_at(pieces, at_end) {
                    break;
                }
                let Ok(more) = self.pieces((from, to), verdict, g, slope) else {
                    break;
                };
                if at_end {
                    pieces.extend(more);
                    self.hi = to;
                } else {
                    pieces.splice(0..0, more);
                    self.lo = from;
                }
                step *= 2.0;
            }
        }
    }

    /// The pieces of [lo, hi] in ascending order, each decided by a verdict; a curved part split at the extremum of g
    /// into monotone pieces.
    fn pieces(
        &self,
        (lo, hi): (f64, f64),
        verdict: &mut impl FnMut(f64, f64) -> Verdict,
        g: &impl Fn(f64) -> (f64, f64),
        slope: &impl Fn(f64) -> (f64, f64),
    ) -> Result<Vec<Piece>, BandError> {
        let mut pieces = Vec::new();
        // The value of g at the end of the last monotone piece, which the next one starts at where they meet.
        let mut last: Option<(f64, f64)> = None;
        let value = |last: Option<(f64, f64)>, t: f64| match last {
            Some((s, v)) if s == t => v,
            _ => g(t).0,
        };
        let mut stack = vec![(lo, hi)];
        let mut visited = 0usize;
        while let Some((a, b)) = stack.pop() {
            visited += 1;
            if visited > BAND_MAX_PARTS {
                return Err(BandError::PartLimit { t: a });
            }
            Trace::count(Counter::BandParts, 1);
            match verdict(a, b) {
                Verdict::Above | Verdict::Below => pieces.push(Piece::Out),
                Verdict::Within(range) => pieces.push(Piece::In { t0: a, t1: b, range }),
                Verdict::Monotone => {
                    let (va, vb) = (value(last, a), g(b).0);
                    last = Some((b, vb));
                    pieces.push(Piece::Monotone { a: (a, va), b: (b, vb) });
                }
                Verdict::Curved => {
                    let (sa, sb) = (slope(a), slope(b));
                    let va = value(last, a);
                    let vb = g(b).0;
                    last = Some((b, vb));
                    let extremum = if Roots::brackets(sa.0, sb.0) {
                        let t = Roots::find_in_from(slope, (a, sa), (b, sb), 0.0)
                            .map_err(|_| BandError::NotConverged { t0: a, t1: b })?;
                        (t > a && t < b).then_some(t)
                    } else {
                        None
                    };
                    match extremum {
                        Some(t) => {
                            let vt = g(t).0;
                            pieces.push(Piece::Monotone { a: (a, va), b: (t, vt) });
                            pieces.push(Piece::Monotone { a: (t, vt), b: (b, vb) });
                        }
                        None => pieces.push(Piece::Monotone { a: (a, va), b: (b, vb) }),
                    }
                }
                Verdict::Open => {
                    if b - a <= self.width {
                        return Err(BandError::Undecided { t0: a, t1: b });
                    }
                    let m = a + (b - a) / 2.0;
                    stack.push((m, b));
                    stack.push((a, m));
                }
            }
        }
        Ok(pieces)
    }

    /// The root of g − `level` in [a, b], where g − level changes its sign between the values `va` and `vb` of g at
    /// the ends.
    fn border(
        &self,
        g: &impl Fn(f64) -> (f64, f64),
        (a, va): (f64, f64),
        (b, vb): (f64, f64),
        level: f64,
    ) -> Result<f64, BandError> {
        let shifted = |t: f64| {
            let (v, s) = g(t);
            (v - level, s)
        };
        // The ends are on different sides of the level by the decision of the levels; within the rounding of the
        // shift an end is the border itself.
        if !Roots::brackets(va - level, vb - level) {
            return Ok(if (va - level).abs() <= (vb - level).abs() { a } else { b });
        }
        Roots::find_in(shifted, a, b, self.accuracy).map_err(|_| BandError::NotConverged { t0: a, t1: b })
    }

    /// The stretches of the band of the pieces `pieces`, in ascending order, with what lies beside each.
    fn stretches(&self, pieces: &[Piece], g: &impl Fn(f64) -> (f64, f64)) -> Result<Vec<Stretch>, BandError> {
        let mut out: Vec<Stretch> = Vec::new();
        let tau = self.tau;
        for piece in pieces {
            match *piece {
                Piece::Out => {}
                Piece::In { t0, t1, range } => out.push(Stretch {
                    t0,
                    t1,
                    before: Border::Open,
                    after: Border::Open,
                    gap: range,
                    monotone: None,
                    crossing: None,
                }),
                Piece::Monotone { a, b } => {
                    let (la, lb) = (self.level(a.1), self.level(b.1));
                    let direction = if b.1 > a.1 { Ordering::Greater } else { Ordering::Less };
                    if let (Level::Below, Level::Above) | (Level::Above, Level::Below) = (la, lb) {
                        out.push(self.passing(g, a, b, (la, lb))?);
                        continue;
                    }
                    let side = |level: Level| match level {
                        Level::Below => -tau,
                        Level::Above | Level::In => tau,
                    };
                    let (t0, before) = match la {
                        Level::In => (a.0, Border::Open),
                        Level::Below | Level::Above if la == lb => continue,
                        Level::Below => (self.border(g, a, b, side(la))?, Border::Below),
                        Level::Above => (self.border(g, a, b, side(la))?, Border::Above),
                    };
                    let (t1, after) = match lb {
                        Level::In => (b.0, Border::Open),
                        Level::Below => (self.border(g, a, b, side(lb))?, Border::Below),
                        Level::Above => (self.border(g, a, b, side(lb))?, Border::Above),
                    };
                    let clip = |v: f64| v.clamp(-tau, tau);
                    out.push(Stretch {
                        t0,
                        t1,
                        before,
                        after,
                        gap: Range::spanning(clip(a.1), clip(b.1)),
                        monotone: Some(direction),
                        crossing: None,
                    });
                }
            }
        }
        Ok(out)
    }

    /// The stretch of a monotone piece from one side of the band to the other, levels `levels` at its ends `a` and `b`
    /// (with the values of g there): a crossing by itself, at the zero of g, found by one search. Its zone reaches τ /
    /// |g′| to each side of the zero, the first order of the borders, clipped to the piece: the uncertainty of the place
    /// of a crossing, without a search for each border.
    fn passing(
        &self,
        g: &impl Fn(f64) -> (f64, f64),
        a: (f64, f64),
        b: (f64, f64),
        levels: (Level, Level),
    ) -> Result<Stretch, BandError> {
        let t = Roots::find_in(g, a.0, b.0, self.accuracy).map_err(|_| BandError::NotConverged { t0: a.0, t1: b.0 })?;
        let slope = g(t).1.abs();
        let reach = if slope > 0.0 { self.tau / slope } else { f64::INFINITY };
        let zone = ((t - reach).max(a.0), (t + reach).min(b.0));
        let border = |level: Level| {
            if level == Level::Below {
                Border::Below
            } else {
                Border::Above
            }
        };
        Ok(Stretch {
            t0: zone.0,
            t1: zone.1,
            before: border(levels.0),
            after: border(levels.1),
            gap: Range::new(-self.tau, self.tau),
            monotone: Some(if b.1 > a.1 { Ordering::Greater } else { Ordering::Less }),
            crossing: Some((t, zone)),
        })
    }

    /// The parts of the band from its stretches: those that meet where both go on joined, an open side at an end of
    /// the range its end, and each part decided as the module describes.
    fn parts(
        &self,
        stretches: &[Stretch],
        g: &impl Fn(f64) -> (f64, f64),
        slope: &impl Fn(f64) -> (f64, f64),
        mut curved: impl FnMut(f64, f64) -> Ordering,
    ) -> Result<Vec<BandPart>, BandError> {
        let mut joined: Vec<Stretch> = Vec::new();
        for s in stretches {
            match joined.last_mut() {
                Some(last) if last.after == Border::Open && s.before == Border::Open && last.t1 == s.t0 => {
                    last.t1 = s.t1;
                    last.after = s.after;
                    last.gap = last.gap.union(s.gap);
                    last.monotone = match (last.monotone, s.monotone) {
                        (Some(x), Some(y)) if x == y => Some(x),
                        _ => None,
                    };
                }
                _ => joined.push(*s),
            }
        }
        let mut parts = Vec::with_capacity(joined.len());
        for mut part in joined {
            // An open side that meets nothing is an end of the range or lies beside a piece beyond the band, whose
            // side the enclosure proved: g crosses that bound there.
            if part.before == Border::Open {
                part.before = if part.t0 == self.lo {
                    Border::End
                } else {
                    self.beside(g, part.t0)
                };
            }
            if part.after == Border::Open {
                part.after = if part.t1 == self.hi {
                    Border::End
                } else {
                    self.beside(g, part.t1)
                };
            }
            if let Some(decided) = self.decided(&part, g, slope, &mut curved)? {
                parts.push(decided);
            }
        }
        Ok(parts)
    }

    /// The border at t where a part of the band meets a piece beyond it without a monotone piece between: on the side
    /// of g there.
    fn beside(&self, g: &impl Fn(f64) -> (f64, f64), t: f64) -> Border {
        if g(t).0 < 0.0 { Border::Below } else { Border::Above }
    }

    /// The result of the part of the band `part`, see the module; empty where g passes the band without reaching
    /// zero in the range.
    fn decided(
        &self,
        part: &Stretch,
        g: &impl Fn(f64) -> (f64, f64),
        slope: &impl Fn(f64) -> (f64, f64),
        curved: &mut impl FnMut(f64, f64) -> Ordering,
    ) -> Result<Option<BandPart>, BandError> {
        let zone = (part.t0, part.t1);
        let lying = BandPart::Lying {
            t0: part.t0,
            t1: part.t1,
            gap: part.gap,
        };
        if part.t0 <= self.range.0 && part.t1 >= self.range.1 {
            // The function lies within the band over the whole range asked for: whatever it does beyond, over the
            // range it lies, as the borders of the part lie outside it.
            return Ok(Some(lying));
        }
        if part.t0 >= part.t1 {
            // A part of no width: g reaches a border at its extremum and turns back, a touch with the gap ±τ; the
            // borders belong to the band.
            return Ok(match (part.before, part.after) {
                (Border::Below, Border::Below) | (Border::Above, Border::Above) => Some(BandPart::Touch {
                    t: part.t0,
                    zone,
                    gap: g(part.t0).0,
                }),
                _ => None,
            });
        }
        if let Some((t, zone)) = part.crossing {
            return Ok(Some(BandPart::Crossing { t, zone }));
        }
        match (part.before, part.after) {
            (Border::Below, Border::Above) | (Border::Above, Border::Below) => {
                return self.crossing(g, zone).map(Some);
            }
            (Border::End, Border::End) => return Ok(Some(lying)),
            _ => {}
        }
        if part.monotone.is_some() {
            return self.passage(g, zone);
        }
        let sign = self.curved_over(part.t0, part.t1, curved);
        if sign == Ordering::Equal {
            return Ok(Some(lying));
        }
        let (sa, sb) = (slope(part.t0), slope(part.t1));
        if Roots::brackets(sa.0, sb.0) {
            let t =
                Roots::find_in_from(slope, (part.t0, sa), (part.t1, sb), 0.0).map_err(|_| BandError::NotConverged {
                    t0: part.t0,
                    t1: part.t1,
                })?;
            return Ok(Some(BandPart::Touch { t, zone, gap: g(t).0 }));
        }
        self.passage(g, zone)
    }

    /// The crossing of a part of the band whose borders lie on both sides: the zero of g between them.
    fn crossing(&self, g: &impl Fn(f64) -> (f64, f64), zone: (f64, f64)) -> Result<BandPart, BandError> {
        let (a, b) = zone;
        let (va, vb) = (g(a), g(b));
        let t = if Roots::brackets(va.0, vb.0) {
            Roots::find_in_from(g, (a, va), (b, vb), self.accuracy)
                .map_err(|_| BandError::NotConverged { t0: a, t1: b })?
        } else if va.0.abs() <= vb.0.abs() {
            a
        } else {
            b
        };
        Ok(BandPart::Crossing { t, zone })
    }

    /// A part of the band over which g is monotone and that reaches an end of the range: a crossing where g changes
    /// its sign over it or lies within the accuracy of zero at an end of it, nothing otherwise.
    fn passage(&self, g: &impl Fn(f64) -> (f64, f64), zone: (f64, f64)) -> Result<Option<BandPart>, BandError> {
        let (a, b) = zone;
        let (va, vb) = (g(a), g(b));
        if Roots::brackets(va.0, vb.0) {
            let t = Roots::find_in_from(g, (a, va), (b, vb), self.accuracy)
                .map_err(|_| BandError::NotConverged { t0: a, t1: b })?;
            return Ok(Some(BandPart::Crossing { t, zone }));
        }
        let at_zero = |v: f64| classify(v, self.accuracy) == Comparison::Within;
        Ok(match (at_zero(va.0), at_zero(vb.0)) {
            (true, _) => Some(BandPart::Crossing { t: a, zone }),
            (false, true) => Some(BandPart::Crossing { t: b, zone }),
            (false, false) => None,
        })
    }

    /// The sign of g″ where `curved` proves it over the whole of [a, b], the interval halved down to the width where a
    /// part is not proven; `Equal` where a part at the width is not proven or two parts have different signs.
    fn curved_over(&self, a: f64, b: f64, curved: &mut impl FnMut(f64, f64) -> Ordering) -> Ordering {
        let mut sign = Ordering::Equal;
        let mut stack = vec![(a, b)];
        let mut visited = 0usize;
        while let Some((c, d)) = stack.pop() {
            visited += 1;
            if visited > BAND_MAX_PARTS {
                return Ordering::Equal;
            }
            match curved(c, d) {
                Ordering::Equal if d - c <= self.width => return Ordering::Equal,
                Ordering::Equal => {
                    let m = c + (d - c) / 2.0;
                    stack.push((m, d));
                    stack.push((c, m));
                }
                s if sign == Ordering::Equal || s == sign => sign = s,
                _ => return Ordering::Equal,
            }
        }
        sign
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The verdicts of g over [a, b] from its exact range there (`range` of a part) and the slope and bend ranges: the
    /// enclosure of a test that knows g in closed form.
    fn verdict_of(
        tau: f64,
        range: impl Fn(f64, f64) -> Range,
        slope: impl Fn(f64, f64) -> Range,
        bend: impl Fn(f64, f64) -> Range,
    ) -> impl FnMut(f64, f64) -> Verdict {
        move |a, b| {
            let r = range(a, b);
            if r.lo() > tau {
                Verdict::Above
            } else if r.hi() < -tau {
                Verdict::Below
            } else if r.lo() >= -tau && r.hi() <= tau {
                Verdict::Within(r)
            } else if slope(a, b).lo() > 0.0 || slope(a, b).hi() < 0.0 {
                Verdict::Monotone
            } else if bend(a, b).lo() > 0.0 || bend(a, b).hi() < 0.0 {
                Verdict::Curved
            } else {
                Verdict::Open
            }
        }
    }

    /// The parabola g = t² + c over [−1, 1] with τ, searched with exact enclosures.
    fn parabola(c: f64, tau: f64) -> Result<Vec<BandPart>, BandError> {
        let squares = |a: f64, b: f64| {
            let low = if a <= 0.0 && b >= 0.0 { 0.0 } else { (a * a).min(b * b) };
            Range::new(low, (a * a).max(b * b))
        };
        Band::find(
            (-1.0, 1.0),
            (-1.0, 1.0),
            (tau, 1e-13, 1e-9),
            verdict_of(
                tau,
                move |a, b| {
                    let s = squares(a, b);
                    Range::new(s.lo() + c, s.hi() + c)
                },
                |a, b| Range::new(2.0 * a, 2.0 * b),
                |_, _| Range::point(2.0),
            ),
            move |t| (t * t + c, 2.0 * t),
            |t| (2.0 * t, 2.0),
            |_, _| Ordering::Greater,
        )
    }

    #[test]
    fn a_parabola_beyond_the_band_has_none_and_one_reaching_it_touches() {
        let tau = 1e-3;
        assert_eq!(parabola(2.0 * tau, tau).expect("decided"), Vec::new());
        for c in [tau, 0.5 * tau, 0.0, -0.5 * tau, -tau] {
            let parts = parabola(c, tau).expect("decided");
            assert_eq!(parts.len(), 1, "{c}: {parts:?}");
            let BandPart::Touch { t, gap, .. } = parts[0] else {
                panic!("{c}: {parts:?}")
            };
            assert!(t.abs() < 1e-9 && (gap - c).abs() < 1e-12, "{c}: {parts:?}");
        }
    }

    #[test]
    fn a_parabola_through_the_band_crosses_twice() {
        let tau = 1e-3;
        let parts = parabola(-0.25, tau).expect("decided");
        assert_eq!(parts.len(), 2, "{parts:?}");
        for (part, root) in parts.iter().zip([-0.5, 0.5]) {
            let BandPart::Crossing { t, zone } = *part else {
                panic!("{parts:?}")
            };
            assert!((t - root).abs() < 1e-9, "{parts:?}");
            // The zone reaches from g = −τ to g = τ: τ / |g′| to each side, |g′| = 1 there.
            assert!((zone.1 - zone.0 - 2.0 * tau).abs() < 1e-5, "{zone:?}");
        }
    }

    #[test]
    fn the_sweep_of_a_parabola_across_the_band_changes_its_result_twice() {
        // The general case of the band: c from −2τ to 2τ in steps of τ/8 gives two crossings, then a touch, then
        // nothing, each change once, and the borders ±τ belong to the touch.
        let tau = 1e-3;
        let mut kinds = Vec::new();
        for k in -16..=16 {
            let c = f64::from(k) * tau / 8.0;
            let parts = parabola(c, tau).expect("decided");
            let kind = match parts.as_slice() {
                [] => 0,
                [BandPart::Touch { .. }] => 1,
                [BandPart::Crossing { .. }, BandPart::Crossing { .. }] => 2,
                other => panic!("{c}: {other:?}"),
            };
            kinds.push((c, kind));
        }
        let changes = kinds.windows(2).filter(|w| w[0].1 != w[1].1).count();
        assert_eq!(changes, 2, "{kinds:?}");
        assert!(kinds.iter().all(|&(c, kind)| match kind {
            1 => c.abs() <= tau,
            2 => c < -tau,
            _ => c > tau,
        }));
    }

    #[test]
    fn a_line_through_the_band_crosses_once_and_one_ending_in_it_crosses_at_its_end_or_not() {
        let tau = 1e-3;
        let line = |offset: f64| {
            Band::find(
                (0.0, 1.0),
                (0.0, 1.0),
                (tau, 1e-13, 1e-9),
                verdict_of(
                    tau,
                    move |a, b| Range::new(a + offset, b + offset),
                    |_, _| Range::point(1.0),
                    |_, _| Range::point(0.0),
                ),
                move |t| (t + offset, 1.0),
                |_| (1.0, 0.0),
                |_, _| Ordering::Equal,
            )
            .expect("decided")
        };
        // From −0.5 to 0.5: one crossing at 0.5.
        let parts = line(-0.5);
        assert!(matches!(parts.as_slice(), [BandPart::Crossing { t, .. }] if (t - 0.5).abs() < 1e-12));
        // Ending at 0 exactly: a crossing at the end.
        let parts = line(-1.0);
        assert!(
            matches!(parts.as_slice(), [BandPart::Crossing { t, .. }] if *t == 1.0),
            "{parts:?}"
        );
        // Ending within the band below zero: nothing.
        assert_eq!(line(-1.0 - tau / 2.0), Vec::new());
        // Starting within the band above zero and rising: nothing either.
        assert_eq!(line(tau / 2.0), Vec::new());
    }

    #[test]
    fn a_touch_or_a_crossing_at_an_end_of_the_range_is_followed_beyond_it() {
        // g = t² over [−1, 0]: the extremum lies at the end. Followed into [−1, 1] it is a touch there; without room
        // beyond, the band ends at the end of the range, where g is zero: a crossing, as for a line ending on zero.
        let tau = 1e-3;
        let find = |outer: (f64, f64)| {
            Band::find(
                (-1.0, 0.0),
                outer,
                (tau, 1e-13, 1e-9),
                verdict_of(
                    tau,
                    |a: f64, b: f64| {
                        let low = if a <= 0.0 && b >= 0.0 { 0.0 } else { (a * a).min(b * b) };
                        Range::new(low, (a * a).max(b * b))
                    },
                    |a, b| Range::new(2.0 * a, 2.0 * b),
                    |_, _| Range::point(2.0),
                ),
                |t| (t * t, 2.0 * t),
                |t| (2.0 * t, 2.0),
                |_, _| Ordering::Greater,
            )
            .expect("decided")
        };
        let followed = find((-1.0, 1.0));
        assert!(
            matches!(followed.as_slice(), [BandPart::Touch { t, .. }] if t.abs() < 1e-9),
            "{followed:?}"
        );
        let cut = find((-1.0, 0.0));
        assert!(
            matches!(cut.as_slice(), [BandPart::Crossing { t, .. }] if *t == 0.0),
            "{cut:?}"
        );
        // g = t over [−1, 0] ends on zero and crosses it beyond: a crossing at the end either way.
        let line = Band::find(
            (-1.0, 0.0),
            (-1.0, 1.0),
            (tau, 1e-13, 1e-9),
            verdict_of(tau, Range::new, |_, _| Range::point(1.0), |_, _| Range::point(0.0)),
            |t| (t, 1.0),
            |_| (1.0, 0.0),
            |_, _| Ordering::Equal,
        )
        .expect("decided");
        assert!(
            matches!(line.as_slice(), [BandPart::Crossing { t, .. }] if t.abs() < 1e-12),
            "{line:?}"
        );
    }

    #[test]
    fn a_function_within_the_band_over_the_whole_range_lies_in_it() {
        let tau = 1e-3;
        let parts = Band::find(
            (0.0, 1.0),
            (0.0, 1.0),
            (tau, 1e-13, 1e-9),
            |_, _| Verdict::Within(Range::new(-1e-4, 1e-4)),
            |_| (0.0, 0.0),
            |_| (0.0, 0.0),
            |_, _| Ordering::Equal,
        )
        .expect("decided");
        assert_eq!(
            parts,
            vec![BandPart::Lying {
                t0: 0.0,
                t1: 1.0,
                gap: Range::new(-1e-4, 1e-4)
            }]
        );
    }

    #[test]
    fn a_function_leaving_the_band_where_its_curvature_vanishes_lies_in_it_up_to_there() {
        // g = 0 for t ≤ 0 and t³ beyond, over [−1, 1], τ = 10⁻³: within the band up to t = 0.1, where g″ = 6t does not
        // keep away from zero: a lying part, no touch.
        let tau = 1e-3;
        let g = |t: f64| if t <= 0.0 { (0.0, 0.0) } else { (t * t * t, 3.0 * t * t) };
        let cube = |t: f64| if t <= 0.0 { 0.0 } else { t * t * t };
        let parts = Band::find(
            (-1.0, 1.0),
            (-1.0, 1.0),
            (tau, 1e-13, 1e-9),
            verdict_of(
                tau,
                move |a, b| Range::new(cube(a), cube(b)),
                |a, b| {
                    Range::new(
                        if a <= 0.0 { 0.0 } else { 3.0 * a * a },
                        if b <= 0.0 { 0.0 } else { 3.0 * b * b },
                    )
                },
                |a, b| {
                    Range::new(
                        if a <= 0.0 { 0.0 } else { 6.0 * a },
                        if b <= 0.0 { 0.0 } else { 6.0 * b },
                    )
                },
            ),
            g,
            move |t| if t <= 0.0 { (0.0, 0.0) } else { (3.0 * t * t, 6.0 * t) },
            |a, _| if a > 0.0 { Ordering::Greater } else { Ordering::Equal },
        )
        .expect("decided");
        assert_eq!(parts.len(), 1, "{parts:?}");
        let BandPart::Lying { t0, t1, .. } = parts[0] else {
            panic!("{parts:?}")
        };
        assert!(t0 == -1.0 && (t1 - 0.1).abs() < 1e-9, "{parts:?}");
    }

    #[test]
    fn an_undecided_part_fails_the_band() {
        let err = Band::find(
            (0.0, 1.0),
            (0.0, 1.0),
            (1e-3, 0.0, 0.25),
            |_, b| if b <= 0.5 { Verdict::Above } else { Verdict::Open },
            |_| (1.0, 0.0),
            |_| (0.0, 0.0),
            |_, _| Ordering::Equal,
        );
        assert_eq!(err, Err(BandError::Undecided { t0: 0.5, t1: 0.75 }));
    }
}
