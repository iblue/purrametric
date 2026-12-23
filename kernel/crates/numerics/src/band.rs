//! The band of a function g of one variable over a range: the closed set where |g| ≤ τ, decided by enclosures of g
//! over parts of the range, and the result of each connected part of it. For the intersection of a curve with a
//! surface, g the signed distance of the curve from the surface along its parameter and τ the tolerance: where the
//! curve comes within the tolerance of the surface, it lies on it by the tolerance model, and what is left to decide is
//! the structure of each part of the band, never a side of the noise.
//!
//! **Parts.** The range is halved, the left half first, until the caller's enclosure proves for a part ([`Verdict`])
//! that g lies above τ or below −τ over it (no band there), within [−τ, τ] (band), that g is monotone over it, or that
//! g″ keeps its sign over it (at most one extremum, the root of g′, which splits the part into two monotone ones). A
//! monotone part is resolved by the exact values of g at its ends: g lies between them, so the part lies wholly in the
//! band exactly where both values do; otherwise the borders of the band in it are the roots of g ∓ τ. A part that
//! nothing proves when it is no wider than the width asked is undecided, and so is the band: the search fails there
//! ([`BandError::Undecided`]), as it fails beyond [`BAND_MAX_PARTS`] parts and where a root search fails. A failure is
//! never an empty result.
//!
//! **The borders belong to the band.** A value of g within the accuracy of ±τ counts as in the band, the closed set:
//! the explicit treatment of a value that does not lie clearly on one side of the bound. Both readings describe the
//! same set within the tolerance, and the rule fixes which one holds, so that a sweep of g across the bound changes the
//! result once.
//!
//! **Result per connected part of the band** ([`BandPart`]). A border is where g crosses −τ or +τ inside the range; an
//! end of the range is no border. Only g over the range counts: nothing beyond it is evaluated.
//!
//! - The part covers the whole range: g lies within the band over it, a lying part.
//! - Borders of both signs: a crossing, at the zero of g between them.
//! - Borders of one sign: a touch at the extremum of g where g″ is proven not to vanish over the part, a lying part
//!   otherwise. Proven over the part means here and below but for at most two pieces of the width asked: what g does
//!   over less than the width is not resolved.
//! - One border, the other side the end of the range (g within the band there): never nothing. A crossing at the zero
//!   of g where g changes its sign over the part; otherwise, where g is proven monotone over the part, a crossing at
//!   the end of the range (the curve ends on the surface within the tolerance); otherwise, where g″ is proven not to
//!   vanish and the extremum lies in the part (g′ changes its sign over it, or vanishes at the end within the accuracy
//!   over the width), a touch at the extremum; otherwise a lying part. So a sweep of the value of g at the end changes
//!   the result exactly where it crosses ±τ.
//!
//! Nothing here compares a size of the band against a bound: what a part is follows from its borders and from what is
//! proven of g over it. A part is not followed beyond an end of the range, where g may not be defined.

use std::cmp::Ordering;

use pm_trace::{Counter, Trace};

use crate::compare::{Comparison, classify, compare_exact};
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
    /// g″ does not vanish over the part and has the sign given (`Greater` or `Less`): g′ is strictly monotone, so g
    /// has at most one extremum there.
    Curved(Ordering),
    /// Nothing proven: the part is halved.
    Open,
}

impl Verdict {
    /// What an enclosure of g over a part proves by itself against the band [−τ, τ]: `Above`, `Below` or `Within` the
    /// band as a whole. A bound of the enclosure at ±τ counts as within.
    ///
    /// # Parameters
    /// - `enclosure`: a range that holds g over the whole part.
    /// - `tau`: τ, half the width of the band, in the unit of g.
    ///
    /// # Returns
    /// The verdict, `Within` with the enclosure; empty where the enclosure reaches over a side of the band, so that only
    /// the derivatives of g may decide the part.
    ///
    /// # Preconditions
    /// `tau` ≥ 0.
    ///
    /// # Cost
    /// O(1), at most four comparisons.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::{Range, Verdict};
    ///
    /// assert_eq!(Verdict::of(Range::new(0.2, 0.3), 0.1), Some(Verdict::Above));
    /// let inside = Range::new(-0.05, 0.1);
    /// assert_eq!(Verdict::of(inside, 0.1), Some(Verdict::Within(inside)));
    /// // Partly above the band and partly within it.
    /// assert_eq!(Verdict::of(Range::new(0.0, 0.3), 0.1), None);
    /// ```
    #[inline]
    pub fn of(enclosure: Range, tau: f64) -> Option<Verdict> {
        let against = |bound: f64, side: f64| {
            compare_exact(
                bound,
                side,
                "a certified bound of g against a side of the band: the bound is the decision",
            )
        };
        let (lo, hi) = enclosure.ends();
        if against(lo, tau) == Ordering::Greater {
            Some(Verdict::Above)
        } else if against(hi, -tau) == Ordering::Less {
            Some(Verdict::Below)
        } else if against(lo, -tau) != Ordering::Less && against(hi, tau) != Ordering::Greater {
            Some(Verdict::Within(enclosure))
        } else {
            None
        }
    }
}

/// The result of a connected part of the band, see the module. A zone is the part of the band that holds the point,
/// between its borders or an end of the range, found by root searches of g ∓ τ: a proven enclosure of where g lies
/// within the band about the point.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum BandPart {
    /// g crosses zero at `t`, or the range ends at `t` within the band where g is monotone towards zero.
    Crossing {
        /// The zero of g to the accuracy, as the root search ends: a place with |g| < accuracy, so within accuracy /
        /// min |g′| over the zone of the zero of g, or a place within the parameter resolution of a change of sign of
        /// g; or the end of the range.
        t: f64,
        /// The part of the band that holds the crossing.
        zone: (f64, f64),
    },
    /// g has its extremum at `t` within the band; `zone` is the part of the band about it.
    Touch {
        /// The extremum of g.
        t: f64,
        /// The part of the band that holds the touch.
        zone: (f64, f64),
        /// A range that holds g at the extremum: its value widened by the accuracy.
        gap: Range,
    },
    /// g lies within the band over [t0, t1], in the range `gap`.
    Lying {
        /// The start of the part.
        t0: f64,
        /// The end of the part.
        t1: f64,
        /// A range that holds g over the part: the hull of the enclosures of its pieces.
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
    /// g or g′ is no number at a place of [t0, t1] by which the search decides (t0 = t1 for a single place), or a root
    /// search did not converge in [t0, t1], which happens only on such values.
    NotConverged {
        /// The start of the bracket.
        t0: f64,
        /// The end of the bracket.
        t1: f64,
    },
}

/// The most parts one search of the band visits, and the most it halves to prove the sign of g″ over one part of the
/// band, before it gives up ([`BandError::PartLimit`]): 4,096. A part is cut where its enclosure cannot decide it;
/// along a stretch that lies within the band the parts are as long as the enclosure stays within τ over them, and
/// about a crossing or a touch of the band they shrink with log₂ of the range over the width asked. A search that needs
/// more cuts g into parts much shorter than its enclosures promise, a sign of an enclosure that does not converge; the
/// limit bounds the work at some milliseconds. The same order as the places of one clip of a curve against a patch.
pub const BAND_MAX_PARTS: usize = 4096;

/// How many widths of a part of the band may stay without the sign of g″ that the rest of it has: 2. The proof halves a
/// piece down to the width, so what changes the sign over less than the width leaves one piece at the width open, or
/// two where it lies across the border between them. A stretch that lies on the surface is a chain of open pieces, and
/// the third of them ends the proof.
const OPEN_WIDTHS: f64 = 2.0;

/// The bounds of one search of the band.
///
/// Invariant: `tau` > 0, `accuracy` ≥ 0, `width` > 0, all finite; `cuts` ascending and finite. Checked by
/// [`Band::find`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BandBounds<'c> {
    /// τ, the half width of the band, in the unit of g.
    pub tau: f64,
    /// The accuracy to which the caller's g gives g and its roots are refined: a value within it of ±τ counts as in the
    /// band, of 0 as a zero.
    pub accuracy: f64,
    /// The width of a part below which an undecided part is not halved any more, in the unit of the parameter.
    pub width: f64,
    /// The parameters, ascending, across which the caller's enclosures do not reach (where a derivative of g may jump,
    /// the joins of the pieces of a curve): an undecided part that holds one inside is cut there first, at the one
    /// nearest its middle, instead of at its middle, whatever its width, so that the parts of the band lie in one
    /// piece each; a far stretch over many pieces falls in O(log pieces) parts. Empty where g is smooth.
    pub cuts: &'c [f64],
}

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

/// What lies beside a part of the band where it ends: a border at −τ or +τ, an end of the range, or (while the
/// stretches are joined) the next stretch.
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
    /// g lies beyond the band over the piece.
    Out,
    /// g lies within the band over [t0, t1], in the range.
    In { t0: f64, t1: f64, range: Range },
    /// g is monotone over [a.0, b.0], with its values at both ends, and the sign of g″ over it where a verdict proved
    /// one.
    Monotone {
        a: (f64, f64),
        b: (f64, f64),
        curved: Option<Ordering>,
    },
}

impl Piece {
    /// The range of the parameter of a piece within the band; empty for one beyond it.
    fn span(&self) -> Option<(f64, f64)> {
        match *self {
            Piece::Out => None,
            Piece::In { t0, t1, .. } => Some((t0, t1)),
            Piece::Monotone { a, b, .. } => Some((a.0, b.0)),
        }
    }
}

/// A stretch of the band within one piece, or several joined, with what lies beside it, whether g is monotone over it,
/// and the pieces it was made of.
#[derive(Clone, Copy, Debug)]
struct Stretch {
    t0: f64,
    t1: f64,
    before: Border,
    after: Border,
    gap: Range,
    /// The direction of g over the stretch where a verdict proved g′ ≠ 0 over all of it: `Greater` rising, `Less`
    /// falling.
    monotone: Option<Ordering>,
    /// The indices of the first and the last piece of the stretch.
    pieces: (usize, usize),
}

/// The search of the band of a function of one variable.
pub enum Band {}

impl Band {
    /// The connected parts of the band {|g| ≤ τ} of g over [lo, hi], each with its result, ascending (see the module).
    ///
    /// # Parameters
    /// - `range`: (lo, hi), the range of the parameter. Nothing outside it is evaluated.
    /// - `bounds`: τ, the accuracy of g and the width below which an undecided part is not halved.
    /// - `verdict`: what an enclosure of g proves over a part [a, b] ([`Verdict`]). Called once per part.
    /// - `g`: g at t with its slope g′(t), exactly as far as the accuracy goes.
    /// - `slope`: g′ at t with its slope g″(t); the slope only proposes Newton steps of the search of an extremum, so a
    ///   rough one costs steps, not correctness.
    /// - `curved`: the sign of g″ where it is proven over the whole of [a, b], `Equal` where nothing is proven; asked
    ///   for the pieces of a part of the band whose verdict did not prove it, halved down to the width.
    ///
    /// # Returns
    /// The parts of the band in ascending order; empty where g stays beyond τ over the whole range.
    ///
    /// # Preconditions
    /// lo < hi, both finite; the bounds hold their invariant; every verdict holds for g (a verdict that does not is a
    /// bug of the caller, and a part of the band may be lost).
    ///
    /// # Errors
    /// [`BandError::Undecided`] where no verdict decides a part of at most the width; [`BandError::PartLimit`] beyond
    /// [`BAND_MAX_PARTS`] parts, also in the proof of the sign of g″ over a part of the band;
    /// [`BandError::NotConverged`] where g or g′ is no number at a place the search decides by (an end of a part, a
    /// border, an extremum), or a root search fails, which it does only on such values: a function that cannot be
    /// evaluated somewhere says so with a value that is no number, and the band fails there instead of being decided
    /// by it.
    ///
    /// # Cost
    /// One verdict per part visited; two values of g per monotone part (one shared with its neighbour), a search of a
    /// root of g′ per curved part, of g ∓ τ per border and of g or g′ per point; the proofs of `curved` over the pieces
    /// of a part of the band without borders of both signs where no verdict proved it. A few allocations for the pieces
    /// and the result.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::{Band, BandBounds, BandPart, Verdict};
    ///
    /// // g(t) = t² − 0.25 over [−1, 1] with τ = 0.5: a parabola that dips 0.25 below zero, within the band from
    /// // −√0.75 to √0.75 and above it beyond. g″ = 2 everywhere: one touch at t = 0.
    /// let tau = 0.5;
    /// let verdict = |a: f64, b: f64| {
    ///     // The least t² over [a, b]: 0 where the part holds 0, else the smaller square.
    ///     let low = if a <= 0.0 && b >= 0.0 { 0.0 } else { (a * a).min(b * b) };
    ///     if low - 0.25 > tau { Verdict::Above } else { Verdict::Curved(std::cmp::Ordering::Greater) }
    /// };
    /// let bounds = BandBounds { tau, accuracy: 1e-12, width: 1e-6, cuts: &[] };
    /// let parts = Band::find(
    ///     (-1.0, 1.0),
    ///     bounds,
    ///     verdict,
    ///     |t| (t * t - 0.25, 2.0 * t),
    ///     |t| (2.0 * t, 2.0),
    ///     |_, _| std::cmp::Ordering::Greater,
    /// )
    /// .expect("g is decided everywhere");
    /// assert_eq!(parts.len(), 1);
    /// let BandPart::Touch { t, gap, zone } = parts[0] else { panic!("a touch") };
    /// assert!(t.abs() < 1e-9 && gap.lo() <= -0.25 && gap.hi() >= -0.25);
    /// assert!((zone.0 + 0.75f64.sqrt()).abs() < 1e-9 && (zone.1 - 0.75f64.sqrt()).abs() < 1e-9);
    /// ```
    pub fn find(
        range: (f64, f64),
        bounds: BandBounds<'_>,
        mut verdict: impl FnMut(f64, f64) -> Verdict,
        g: impl Fn(f64) -> (f64, f64),
        slope: impl Fn(f64) -> (f64, f64),
        mut curved: impl FnMut(f64, f64) -> Ordering,
    ) -> Result<Vec<BandPart>, BandError> {
        let (lo, hi) = range;
        let BandBounds {
            tau,
            accuracy,
            width,
            cuts,
        } = bounds;
        assert!(
            lo < hi && lo.is_finite() && hi.is_finite(),
            "a band is sought over a finite range lo < hi, got [{lo}, {hi}]"
        );
        assert!(
            tau > 0.0 && accuracy >= 0.0 && width > 0.0 && tau.is_finite() && accuracy.is_finite() && width.is_finite(),
            "a band needs a finite τ > 0, accuracy ≥ 0 and width > 0, got {bounds:?}"
        );
        assert!(
            cuts.iter().all(|c| c.is_finite()) && cuts.windows(2).all(|w| w[0] <= w[1]),
            "the cuts of a band are finite and ascending, got {cuts:?}"
        );
        let search = Search {
            lo,
            hi,
            tau,
            accuracy,
            width,
            cuts,
        };
        let pieces = search.pieces(&mut verdict, &g, &slope)?;
        let stretches = search.stretches(&pieces, &g)?;
        search.parts(&stretches, &pieces, &g, &slope, &mut curved)
    }
}

/// The constants of one search.
struct Search<'c> {
    lo: f64,
    hi: f64,
    tau: f64,
    accuracy: f64,
    width: f64,
    cuts: &'c [f64],
}

impl Search<'_> {
    /// The cut strictly inside (a, b) nearest its middle, where there is one ([`BandBounds::cuts`]).
    fn cut_in(&self, a: f64, b: f64) -> Option<f64> {
        let from = self.cuts.partition_point(|&c| c <= a);
        let to = self.cuts.partition_point(|&c| c < b);
        let middle = a + (b - a) / 2.0;
        self.cuts[from..to]
            .iter()
            .copied()
            .min_by(|x, y| (x - middle).abs().total_cmp(&(y - middle).abs()))
    }

    /// `f` at `t` for a decision of the search, `f` being g or g′ with its slope: what it returns where its first
    /// component, the one decided by, is a number. The second only proposes steps of a root search.
    ///
    /// # Errors
    /// [`BandError::NotConverged`] at `t` where the first component is no number.
    fn at(f: &impl Fn(f64) -> (f64, f64), t: f64) -> Result<(f64, f64), BandError> {
        let found = f(t);
        if found.0.is_nan() {
            return Err(BandError::NotConverged { t0: t, t1: t });
        }
        Ok(found)
    }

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

    /// The pieces of the range in ascending order, each decided by a verdict; a curved part split at the extremum of
    /// g into monotone pieces.
    fn pieces(
        &self,
        verdict: &mut impl FnMut(f64, f64) -> Verdict,
        g: &impl Fn(f64) -> (f64, f64),
        slope: &impl Fn(f64) -> (f64, f64),
    ) -> Result<Vec<Piece>, BandError> {
        let mut pieces = Vec::new();
        // The value of g at the end of the last monotone piece, which the next one starts at where they meet.
        let mut last: Option<(f64, f64)> = None;
        let value = |last: Option<(f64, f64)>, t: f64| match last {
            Some((s, v)) if s == t => Ok(v),
            _ => Self::at(g, t).map(|found| found.0),
        };
        let mut stack = vec![(self.lo, self.hi)];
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
                    let (va, vb) = (value(last, a)?, Self::at(g, b)?.0);
                    last = Some((b, vb));
                    pieces.push(Piece::Monotone {
                        a: (a, va),
                        b: (b, vb),
                        curved: None,
                    });
                }
                Verdict::Curved(sign) => {
                    let (sa, sb) = (Self::at(slope, a)?, Self::at(slope, b)?);
                    let va = value(last, a)?;
                    let vb = Self::at(g, b)?.0;
                    last = Some((b, vb));
                    let curved = Some(sign);
                    let extremum = if Roots::brackets(sa.0, sb.0) {
                        let t = Roots::find_in_from(slope, (a, sa), (b, sb), 0.0)
                            .map_err(|_| BandError::NotConverged { t0: a, t1: b })?;
                        (t > a && t < b).then_some(t)
                    } else {
                        None
                    };
                    match extremum {
                        Some(t) => {
                            let vt = Self::at(g, t)?.0;
                            pieces.push(Piece::Monotone {
                                a: (a, va),
                                b: (t, vt),
                                curved,
                            });
                            pieces.push(Piece::Monotone {
                                a: (t, vt),
                                b: (b, vb),
                                curved,
                            });
                        }
                        None => pieces.push(Piece::Monotone {
                            a: (a, va),
                            b: (b, vb),
                            curved,
                        }),
                    }
                }
                Verdict::Open => {
                    let m = match self.cut_in(a, b) {
                        Some(cut) => cut,
                        None if b - a <= self.width => return Err(BandError::Undecided { t0: a, t1: b }),
                        None => a + (b - a) / 2.0,
                    };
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

    /// The stretches of the band of the pieces `pieces`, in ascending order, with what lies beside each: a monotone
    /// piece lies wholly in the band where both its values do, and otherwise between its borders.
    fn stretches(&self, pieces: &[Piece], g: &impl Fn(f64) -> (f64, f64)) -> Result<Vec<Stretch>, BandError> {
        let mut out: Vec<Stretch> = Vec::new();
        let tau = self.tau;
        for (k, piece) in pieces.iter().enumerate() {
            match *piece {
                Piece::Out => {}
                Piece::In { t0, t1, range } => out.push(Stretch {
                    t0,
                    t1,
                    before: Border::Open,
                    after: Border::Open,
                    gap: range,
                    monotone: None,
                    pieces: (k, k),
                }),
                Piece::Monotone { a, b, curved } => {
                    let (la, lb) = (self.level(a.1), self.level(b.1));
                    if la == lb && la != Level::In {
                        continue;
                    }
                    let direction = if b.1 > a.1 { Ordering::Greater } else { Ordering::Less };
                    let bound = |level: Level| if level == Level::Below { -tau } else { tau };
                    let (t0, before, v0) = match la {
                        Level::In => (a.0, Border::Open, a.1),
                        Level::Below => (self.border(g, a, b, -tau)?, Border::Below, -tau),
                        Level::Above => (self.border(g, a, b, tau)?, Border::Above, tau),
                    };
                    let (t1, after, v1) = match lb {
                        Level::In => (b.0, Border::Open, b.1),
                        Level::Below | Level::Above => {
                            let level = bound(lb);
                            let border = if lb == Level::Below {
                                Border::Below
                            } else {
                                Border::Above
                            };
                            (self.border(g, a, b, level)?, border, level)
                        }
                    };
                    out.push(Stretch {
                        t0,
                        t1,
                        before,
                        after,
                        gap: Range::spanning(v0, v1)
                            .union(Range::around(v0, self.accuracy))
                            .union(Range::around(v1, self.accuracy)),
                        // Proven monotone only where a verdict said so: a piece cut at an extremum has g′ = 0 there.
                        monotone: curved.is_none().then_some(direction),
                        pieces: (k, k),
                    });
                }
            }
        }
        Ok(out)
    }

    /// The parts of the band from its stretches: those that meet where both go on joined, an open side at an end of
    /// the range its end, and each part decided as the module describes.
    fn parts(
        &self,
        stretches: &[Stretch],
        pieces: &[Piece],
        g: &impl Fn(f64) -> (f64, f64),
        slope: &impl Fn(f64) -> (f64, f64),
        curved: &mut impl FnMut(f64, f64) -> Ordering,
    ) -> Result<Vec<BandPart>, BandError> {
        let mut joined: Vec<Stretch> = Vec::new();
        for s in stretches {
            match joined.last_mut() {
                Some(last) if last.after == Border::Open && s.before == Border::Open && last.t1 == s.t0 => {
                    last.t1 = s.t1;
                    last.after = s.after;
                    last.gap = last.gap.union(s.gap);
                    last.pieces.1 = s.pieces.1;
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
                    Self::beside(g, part.t0)?
                };
            }
            if part.after == Border::Open {
                part.after = if part.t1 == self.hi {
                    Border::End
                } else {
                    Self::beside(g, part.t1)?
                };
            }
            if let Some(decided) = self.decided(&part, pieces, g, slope, curved)? {
                parts.push(decided);
            }
        }
        Ok(parts)
    }

    /// The border at t where a part of the band meets a piece beyond it without a monotone piece between: on the side
    /// of g there.
    fn beside(g: &impl Fn(f64) -> (f64, f64), t: f64) -> Result<Border, BandError> {
        Ok(if Self::at(g, t)?.0 < 0.0 {
            Border::Below
        } else {
            Border::Above
        })
    }

    /// The result of the part of the band `part`, see the module; empty only for a part of no width between borders
    /// of both signs, which the pieces beside it decide.
    fn decided(
        &self,
        part: &Stretch,
        pieces: &[Piece],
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
        if part.t0 == self.lo && part.t1 == self.hi {
            return Ok(Some(lying));
        }
        if part.t0 >= part.t1 {
            // A part of no width: g reaches a border at its extremum and turns back, a touch with the gap ±τ (the
            // borders belong to the band); or it reaches the band just at an end of the range, a part at the end.
            return match (part.before, part.after) {
                (Border::Below, Border::Below) | (Border::Above, Border::Above) => {
                    self.touch(g, part.t0, zone).map(Some)
                }
                (Border::End, _) | (_, Border::End) => self.at_end(part, pieces, g, slope, curved).map(Some),
                _ => Ok(None),
            };
        }
        match (part.before, part.after) {
            (Border::Below, Border::Above) | (Border::Above, Border::Below) => self.crossing(g, zone).map(Some),
            (Border::Below, Border::Below) | (Border::Above, Border::Above) => {
                if self.curved_over(part, pieces, curved)? == Ordering::Equal {
                    return Ok(Some(lying));
                }
                Ok(Some(match self.extremum(slope, zone, None)? {
                    Some(t) => self.touch(g, t, zone)?,
                    None => lying,
                }))
            }
            (Border::End, _) | (_, Border::End) => self.at_end(part, pieces, g, slope, curved).map(Some),
            (Border::Open, _) | (_, Border::Open) => {
                unreachable!("every open side of a part is closed before it is decided")
            }
        }
    }

    /// The result of a part of the band with a border on one side and the end of the range on the other (see the
    /// module): never nothing.
    fn at_end(
        &self,
        part: &Stretch,
        pieces: &[Piece],
        g: &impl Fn(f64) -> (f64, f64),
        slope: &impl Fn(f64) -> (f64, f64),
        curved: &mut impl FnMut(f64, f64) -> Ordering,
    ) -> Result<BandPart, BandError> {
        let zone = (part.t0, part.t1);
        let end = if part.after == Border::End { part.t1 } else { part.t0 };
        let (va, vb) = (Self::at(g, part.t0)?, Self::at(g, part.t1)?);
        if Roots::brackets(va.0, vb.0) {
            return self.crossing(g, zone);
        }
        if part.monotone.is_some() {
            return Ok(BandPart::Crossing { t: end, zone });
        }
        let sign = self.curved_over(part, pieces, curved)?;
        if sign == Ordering::Equal {
            return Ok(BandPart::Lying {
                t0: part.t0,
                t1: part.t1,
                gap: part.gap,
            });
        }
        match self.extremum(slope, zone, Some(end))? {
            Some(t) => self.touch(g, t, zone),
            // g″ keeps its sign and g′ does not change it over the part: g is monotone over it.
            None => Ok(BandPart::Crossing { t: end, zone }),
        }
    }

    /// The crossing of a part of the band whose borders lie on both sides, or of a part at an end of the range over
    /// which g changes its sign: the zero of g in it, to the accuracy ([`Roots::find_in`] with it as the target). As
    /// the root search ends, a place with |g| < accuracy, so within accuracy / min |g′| over the zone of the zero of
    /// g, or a place within the parameter resolution of a change of sign of g.
    fn crossing(&self, g: &impl Fn(f64) -> (f64, f64), zone: (f64, f64)) -> Result<BandPart, BandError> {
        let (a, b) = zone;
        let (va, vb) = (Self::at(g, a)?, Self::at(g, b)?);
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

    /// The touch at the extremum t of a part of the band, with the value of g there widened by the accuracy.
    fn touch(&self, g: &impl Fn(f64) -> (f64, f64), t: f64, zone: (f64, f64)) -> Result<BandPart, BandError> {
        Ok(BandPart::Touch {
            t,
            zone,
            gap: Range::around(Self::at(g, t)?.0, self.accuracy),
        })
    }

    /// The extremum of g in the part `zone` over which g″ keeps its sign: the root of g′ where it changes its sign
    /// over the part; at `end`, an end of the range, where g′ vanishes there within the accuracy over the width (the
    /// change of g over the narrowest part is below the accuracy); empty otherwise.
    fn extremum(
        &self,
        slope: &impl Fn(f64) -> (f64, f64),
        (a, b): (f64, f64),
        end: Option<f64>,
    ) -> Result<Option<f64>, BandError> {
        let (sa, sb) = (Self::at(slope, a)?, Self::at(slope, b)?);
        if Roots::brackets(sa.0, sb.0) {
            let t = Roots::find_in_from(slope, (a, sa), (b, sb), 0.0)
                .map_err(|_| BandError::NotConverged { t0: a, t1: b })?;
            return Ok(Some(t));
        }
        let Some(end) = end else {
            return Ok(None);
        };
        let flat = classify(Self::at(slope, end)?.0 * self.width, self.accuracy) == Comparison::Within;
        Ok(flat.then_some(end))
    }

    /// The sign of g″ over the part `part` where it is proven over all of it but for at most [`OPEN_WIDTHS`] widths in
    /// total, from the verdicts of its pieces where they proved it and from `curved` over the others, each halved down
    /// to the width where it is not proven; `Equal` where more than that is not proven or has the other sign.
    ///
    /// What g does over a stretch no wider than the width is not resolved, here as in the search of the band: a fitted
    /// curve can have a span that short whose second derivative is the error of the fit over the square of its length,
    /// e.g. at an end where the curve touches the surface. Its value there stays within the band, so the rest of the
    /// part decides. Counted in total, not per piece: a stretch that lies on the surface is a chain of such pieces.
    ///
    /// # Errors
    /// [`BandError::PartLimit`] beyond [`BAND_MAX_PARTS`] proofs.
    fn curved_over(
        &self,
        part: &Stretch,
        pieces: &[Piece],
        curved: &mut impl FnMut(f64, f64) -> Ordering,
    ) -> Result<Ordering, BandError> {
        // The lengths over which g″ is proven positive, proven negative and not proven.
        let (mut rising, mut falling, mut open) = (0.0, 0.0, 0.0);
        let most = OPEN_WIDTHS * self.width;
        let mut visited = 0usize;
        for piece in &pieces[part.pieces.0..=part.pieces.1] {
            let Some((p0, p1)) = piece.span() else {
                continue;
            };
            let (c0, c1) = (p0.max(part.t0), p1.min(part.t1));
            if c0 >= c1 {
                continue;
            }
            let proven = match piece {
                Piece::Monotone { curved, .. } => *curved,
                Piece::In { .. } | Piece::Out => None,
            };
            let mut stack = vec![(c0, c1)];
            while let Some((c, d)) = stack.pop() {
                visited += 1;
                if visited > BAND_MAX_PARTS {
                    return Err(BandError::PartLimit { t: c });
                }
                match proven.unwrap_or_else(|| curved(c, d)) {
                    Ordering::Greater => rising += d - c,
                    Ordering::Less => falling += d - c,
                    Ordering::Equal => match self.cut_in(c, d) {
                        Some(cut) => stack.extend([(cut, d), (c, cut)]),
                        None if d - c <= self.width => open += d - c,
                        None => {
                            let m = c + (d - c) / 2.0;
                            stack.extend([(m, d), (c, m)]);
                        }
                    },
                }
                if rising.min(falling) + open > most {
                    return Ok(Ordering::Equal);
                }
            }
        }
        Ok(if rising > falling && falling + open <= most {
            Ordering::Greater
        } else if falling > rising && rising + open <= most {
            Ordering::Less
        } else {
            Ordering::Equal
        })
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
            } else if bend(a, b).lo() > 0.0 {
                Verdict::Curved(Ordering::Greater)
            } else if bend(a, b).hi() < 0.0 {
                Verdict::Curved(Ordering::Less)
            } else {
                Verdict::Open
            }
        }
    }

    #[test]
    fn an_enclosure_decides_the_band_where_it_lies_on_one_side_of_it_or_in_it() {
        let tau = 0.5;
        let of = |lo: f64, hi: f64| Verdict::of(Range::new(lo, hi), tau);
        let within = |lo: f64, hi: f64| Some(Verdict::Within(Range::new(lo, hi)));
        assert_eq!(of(0.75, 1.0), Some(Verdict::Above));
        assert_eq!(of(-1.0, -0.75), Some(Verdict::Below));
        assert_eq!(of(-0.25, 0.25), within(-0.25, 0.25));
        // A bound on a side of the band is within it, a point on it as well.
        assert_eq!(of(-0.5, 0.5), within(-0.5, 0.5));
        assert_eq!(of(0.5, 0.5), within(0.5, 0.5));
        assert_eq!(of(-0.5, -0.5), within(-0.5, -0.5));
        // Over one side, the other and both.
        assert_eq!(of(0.5, 1.0), None);
        assert_eq!(of(-1.0, -0.5), None);
        assert_eq!(of(-1.0, 1.0), None);
        // A band without a width holds zero alone.
        assert_eq!(
            Verdict::of(Range::point(0.0), 0.0),
            Some(Verdict::Within(Range::point(0.0)))
        );
    }

    /// The bounds of most tests: τ = 10⁻³, an accuracy far below it and a fine width.
    fn bounds(tau: f64) -> BandBounds<'static> {
        BandBounds {
            tau,
            accuracy: 1e-13,
            width: 1e-9,
            cuts: &[],
        }
    }

    /// The squares of [a, b]: from 0 where it holds 0, else from the smaller square, to the larger.
    fn squares(a: f64, b: f64) -> Range {
        let low = if a <= 0.0 && b >= 0.0 { 0.0 } else { (a * a).min(b * b) };
        Range::new(low, (a * a).max(b * b))
    }

    /// The parabola g = s · (t² + c) over [lo, hi] with τ, searched with exact enclosures: s = 1 a minimum, s = −1 a
    /// maximum.
    fn parabola(c: f64, s: f64, tau: f64, (lo, hi): (f64, f64)) -> Result<Vec<BandPart>, BandError> {
        Band::find(
            (lo, hi),
            bounds(tau),
            verdict_of(
                tau,
                move |a, b| {
                    let q = squares(a, b);
                    Range::spanning(s * (q.lo() + c), s * (q.hi() + c))
                },
                move |a, b| Range::spanning(s * 2.0 * a, s * 2.0 * b),
                move |_, _| Range::point(2.0 * s),
            ),
            move |t| (s * (t * t + c), s * 2.0 * t),
            move |t| (s * 2.0 * t, s * 2.0),
            move |_, _| if s > 0.0 { Ordering::Greater } else { Ordering::Less },
        )
    }

    #[test]
    fn a_parabola_beyond_the_band_has_none_and_one_reaching_it_touches() {
        let tau = 1e-3;
        assert_eq!(parabola(2.0 * tau, 1.0, tau, (-1.0, 1.0)).expect("decided"), Vec::new());
        for c in [tau, 0.5 * tau, 0.0, -0.5 * tau, -tau] {
            for s in [1.0, -1.0] {
                // s = −1: the same as a maximum, the touch from below.
                let parts = parabola(c, s, tau, (-1.0, 1.0)).expect("decided");
                assert_eq!(parts.len(), 1, "{c} {s}: {parts:?}");
                let BandPart::Touch { t, gap, .. } = parts[0] else {
                    panic!("{c} {s}: {parts:?}")
                };
                assert!(
                    t.abs() < 1e-9 && gap.lo() <= s * c && s * c <= gap.hi(),
                    "{c} {s}: {parts:?}"
                );
            }
        }
    }

    /// The parabola g = t² over [0, 1] with τ = 10⁻³ and the width w = 10⁻⁵, whose g″ is taken as unknown over each of
    /// the stretches `unknown`: the band found.
    fn parabola_with_unknown_bends(unknown: &'static [(f64, f64)]) -> Vec<BandPart> {
        let tau = 1e-3;
        let known = move |a: f64, b: f64| unknown.iter().all(|&(from, to)| b <= from || a >= to);
        Band::find(
            (0.0, 1.0),
            BandBounds {
                width: 1e-5,
                ..bounds(tau)
            },
            verdict_of(
                tau,
                squares,
                |a, b| Range::new(2.0 * a, 2.0 * b),
                move |a, b| {
                    if known(a, b) {
                        Range::point(2.0)
                    } else {
                        Range::new(-1.0, 2.0)
                    }
                },
            ),
            |t| (t * t, 2.0 * t),
            |t| (2.0 * t, 2.0),
            move |a, b| {
                if known(a, b) {
                    Ordering::Greater
                } else {
                    Ordering::Equal
                }
            },
        )
        .expect("decided")
    }

    #[test]
    fn a_touch_stays_one_where_its_bend_is_unknown_over_less_than_the_width() {
        // The touch at the end t = 0, whose band reaches to √τ ≈ 0.0316, as of a fitted curve that ends on a surface it
        // touches there: a last span shorter than the width says nothing of the bend, the rest of the part does.
        for unknown in [&[][..], &[(0.0, 4e-6)], &[(0.01, 0.010_004)]] {
            let parts = parabola_with_unknown_bends(unknown);
            assert!(
                matches!(parts[..], [BandPart::Touch { t, .. }] if t < 1e-6),
                "{unknown:?}: {parts:?}"
            );
        }
    }

    #[test]
    fn a_part_whose_bend_is_unknown_over_more_than_two_widths_lies() {
        // In one stretch and in several, each shorter than the width: their lengths count together.
        for unknown in [
            &[(0.0, 1e-4)][..],
            &[(0.01, 0.010_1)],
            &[
                (0.004, 0.004_004),
                (0.01, 0.010_004),
                (0.02, 0.020_004),
                (0.03, 0.030_004),
            ],
        ] {
            let parts = parabola_with_unknown_bends(unknown);
            assert!(matches!(parts[..], [BandPart::Lying { .. }]), "{unknown:?}: {parts:?}");
        }
    }

    #[test]
    fn a_parabola_through_the_band_crosses_twice_rising_and_falling() {
        let tau = 1e-3;
        for s in [1.0, -1.0] {
            let parts = parabola(-0.25, s, tau, (-1.0, 1.0)).expect("decided");
            assert_eq!(parts.len(), 2, "{parts:?}");
            for (part, root) in parts.iter().zip([-0.5, 0.5]) {
                let BandPart::Crossing { t, zone } = *part else {
                    panic!("{parts:?}")
                };
                assert!((t - root).abs() < 1e-9, "{parts:?}");
                // The zone reaches from g = −τ to g = τ, the borders found: τ / |g′| to each side, |g′| = 1 there.
                assert!((zone.1 - zone.0 - 2.0 * tau).abs() < 1e-5, "{zone:?}");
            }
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
            let parts = parabola(c, 1.0, tau, (-1.0, 1.0)).expect("decided");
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
    fn a_flat_monotone_crossing_lies_only_in_its_borders() {
        // g = ε (t − ½) + 80 τ (t − ½)³ over [0, 1] with ε = τ / 100: g′ ≥ ε > 0, but |g| at the ends is about 10 τ.
        // A zone of the first order about the zero, τ / g′(½) = 100, would cover the range; the borders hold the zone
        // to where |g| = τ, about ½ ± 0.23, and the part is a crossing at ½.
        let tau = 1e-3;
        let eps = tau / 100.0;
        let g = move |t: f64| {
            let x = t - 0.5;
            (eps * x + 80.0 * tau * x * x * x, eps + 240.0 * tau * x * x)
        };
        let parts = Band::find(
            (0.0, 1.0),
            bounds(tau),
            verdict_of(
                tau,
                move |a, b| Range::new(g(a).0, g(b).0),
                |_, _| Range::point(eps),
                |_, _| Range::new(-1.0, 1.0),
            ),
            g,
            move |t| (g(t).1, 480.0 * tau * (t - 0.5)),
            |_, _| Ordering::Equal,
        )
        .expect("decided");
        assert_eq!(parts.len(), 1, "{parts:?}");
        let BandPart::Crossing { t, zone } = parts[0] else {
            panic!("{parts:?}")
        };
        // The root search of the crossing ends at a place with |g| < accuracy, within accuracy / min |g′| over the
        // zone of the zero, or within the parameter resolution of a change of sign of g. Here g′ ≥ ε over the whole
        // range, so the first lies within accuracy / ε of the zero, and the resolution is far below that.
        let reach = bounds(tau).accuracy / eps;
        assert!((t - 0.5).abs() < reach, "{parts:?}");
        for border in [zone.0, zone.1] {
            assert!((g(border).0.abs() - tau).abs() < 1e-12, "{zone:?}");
        }
    }

    /// A line ending at the value `c` over [0, 1]: g = c + (1 − t), falling towards its end.
    fn ending(c: f64, tau: f64) -> Vec<BandPart> {
        Band::find(
            (0.0, 1.0),
            bounds(tau),
            verdict_of(
                tau,
                move |a, b| Range::new(c + 1.0 - b, c + 1.0 - a),
                |_, _| Range::point(-1.0),
                |_, _| Range::point(0.0),
            ),
            move |t| (c + 1.0 - t, -1.0),
            |_| (-1.0, 0.0),
            |_, _| Ordering::Equal,
        )
        .expect("decided")
    }

    #[test]
    fn a_sweep_of_the_value_at_the_end_changes_the_result_where_it_crosses_the_band_and_never_gives_nothing_in_it() {
        // c > τ: the line ends above the band, nothing. c ≤ τ: one crossing, at the zero where the line reaches it
        // in the range, at the end of the range where it ends within the band above zero (the curve ends on the
        // surface within the tolerance).
        let tau = 1e-3;
        let mut kinds = Vec::new();
        for k in -16..=16 {
            let c = f64::from(k) * tau / 8.0;
            let parts = ending(c, tau);
            match parts.as_slice() {
                [] => assert!(c > tau, "{c}: nothing within the band"),
                [BandPart::Crossing { t, .. }] => {
                    assert!(c <= tau, "{c}: {parts:?}");
                    let expected = if c <= 0.0 { 1.0 + c } else { 1.0 };
                    assert!((t - expected).abs() < 1e-9, "{c}: {parts:?}");
                }
                other => panic!("{c}: {other:?}"),
            }
            kinds.push(parts.len());
        }
        assert_eq!(kinds.windows(2).filter(|w| w[0] != w[1]).count(), 1, "{kinds:?}");
    }

    #[test]
    fn a_line_ending_on_zero_crosses_at_its_end_and_lies_on_no_section() {
        let parts = ending(0.0, 1e-3);
        assert!(
            matches!(parts.as_slice(), [BandPart::Crossing { t, .. }] if *t == 1.0),
            "{parts:?}"
        );
    }

    #[test]
    fn a_touch_at_the_end_of_the_range_is_a_touch_there() {
        // g = t² + τ/2 over [−1, 0]: the extremum at the end, g′ = 0 there, within the band above zero.
        let parts = parabola(0.5e-3, 1.0, 1e-3, (-1.0, 0.0));
        let parts = parts.expect("decided");
        assert!(
            matches!(parts.as_slice(), [BandPart::Touch { t, .. }] if *t == 0.0),
            "{parts:?}"
        );
    }

    #[test]
    fn a_function_within_the_band_over_the_whole_range_lies_in_it() {
        let tau = 1e-3;
        let parts = Band::find(
            (0.0, 1.0),
            bounds(tau),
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
        let cube = |t: f64| if t <= 0.0 { 0.0 } else { t * t * t };
        let parts = Band::find(
            (-1.0, 1.0),
            bounds(tau),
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
            move |t| if t <= 0.0 { (0.0, 0.0) } else { (t * t * t, 3.0 * t * t) },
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
    fn a_part_over_several_pieces_is_cut_at_a_join_and_a_far_one_is_decided_whole() {
        // g = t − 0.37 over [0, 1] in 64 pieces, whose enclosures of the first order hold only within one piece: over
        // several pieces only the range of g decides. The crossing is found within one piece, in parts logarithmic in
        // the pieces; g = 10 beyond the band is decided over all pieces at once.
        let tau = 1e-3;
        let cuts: Vec<f64> = (1..64).map(|k| f64::from(k) / 64.0).collect();
        let bounds = BandBounds {
            tau,
            accuracy: 1e-13,
            width: 1e-9,
            cuts: &cuts,
        };
        let inside = |a: f64, b: f64| cuts.iter().any(|&c| a < c && c < b);
        let mut parts = 0;
        let mut verdict = |a: f64, b: f64| {
            parts += 1;
            let (lo, hi) = (a - 0.37, b - 0.37);
            if lo > tau {
                Verdict::Above
            } else if hi < -tau {
                Verdict::Below
            } else if inside(a, b) {
                Verdict::Open
            } else {
                Verdict::Monotone
            }
        };
        let found = Band::find(
            (0.0, 1.0),
            bounds,
            &mut verdict,
            |t| (t - 0.37, 1.0),
            |_| (1.0, 0.0),
            |_, _| Ordering::Equal,
        )
        .expect("decided");
        let [BandPart::Crossing { t, zone }] = found.as_slice() else {
            panic!("{found:?}")
        };
        assert!((t - 0.37).abs() < 1e-12 && !inside(zone.0, zone.1), "{found:?}");
        assert!(parts <= 2 * 7 + 1, "{parts} parts");
        let far = Band::find(
            (0.0, 1.0),
            bounds,
            |_, _| Verdict::Above,
            |_| (10.0, 0.0),
            |_| (0.0, 0.0),
            |_, _| Ordering::Equal,
        );
        assert_eq!(far, Ok(Vec::new()));
    }

    #[test]
    fn an_undecided_part_fails_the_band() {
        let err = Band::find(
            (0.0, 1.0),
            BandBounds {
                tau: 1e-3,
                accuracy: 0.0,
                width: 0.25,
                cuts: &[],
            },
            |_, b| if b <= 0.5 { Verdict::Above } else { Verdict::Open },
            |_| (1.0, 0.0),
            |_| (0.0, 0.0),
            |_, _| Ordering::Equal,
        );
        assert_eq!(err, Err(BandError::Undecided { t0: 0.5, t1: 0.75 }));
    }

    #[test]
    fn too_many_parts_fail_the_band_also_in_the_proof_of_the_curvature() {
        // A verdict that decides only parts of a ten-thousandth, some 16,000 of them.
        let parts = Band::find(
            (0.0, 1.0),
            BandBounds {
                tau: 1e-3,
                accuracy: 0.0,
                width: 1e-300,
                cuts: &[],
            },
            |a, b| if b - a > 1e-4 { Verdict::Open } else { Verdict::Above },
            |_| (1.0, 0.0),
            |_| (0.0, 0.0),
            |_, _| Ordering::Equal,
        );
        assert!(matches!(parts, Err(BandError::PartLimit { .. })), "{parts:?}");
        // Within the band over [0, ½], above it beyond: the proof of g″ over the part holds only on parts of a
        // ten-thousandth.
        let parts = Band::find(
            (0.0, 1.0),
            BandBounds {
                tau: 1e-3,
                accuracy: 0.0,
                width: 1e-300,
                cuts: &[],
            },
            |a, b| {
                if b <= 0.5 {
                    Verdict::Within(Range::point(0.0))
                } else if a >= 0.5 {
                    Verdict::Above
                } else {
                    Verdict::Open
                }
            },
            |t| (if t <= 0.5 { 0.0 } else { 1.0 }, 0.0),
            |_| (0.0, 0.0),
            |c, d| {
                if d - c > 1e-4 {
                    Ordering::Equal
                } else {
                    Ordering::Greater
                }
            },
        );
        assert!(matches!(parts, Err(BandError::PartLimit { .. })), "{parts:?}");
    }

    /// A function that cannot be evaluated at a place the search decides by says so with a value that is no number;
    /// the band fails there, whatever the verdict of the part: at the end of a monotone part, at the end of a curved
    /// one, and for the slope of a curved one.
    #[test]
    fn a_value_that_is_no_number_at_an_end_of_a_part_fails_the_band() {
        let tau = 1e-3;
        let lost_from = |from: f64| move |t: f64| if t >= from { (f64::NAN, 1.0) } else { (t - 0.5, 1.0) };
        for verdict in [Verdict::Monotone, Verdict::Curved(Ordering::Greater)] {
            let parts = Band::find(
                (0.0, 1.0),
                bounds(tau),
                |_, _| verdict,
                lost_from(1.0),
                |_| (1.0, 0.0),
                |_, _| Ordering::Equal,
            );
            assert_eq!(parts, Err(BandError::NotConverged { t0: 1.0, t1: 1.0 }), "{verdict:?}");
        }
        let parts = Band::find(
            (0.0, 1.0),
            bounds(tau),
            |_, _| Verdict::Curved(Ordering::Greater),
            |t| (t - 0.5, 1.0),
            |t| if t <= 0.0 { (f64::NAN, 0.0) } else { (1.0, 0.0) },
            |_, _| Ordering::Equal,
        );
        assert_eq!(parts, Err(BandError::NotConverged { t0: 0.0, t1: 0.0 }));
    }

    #[test]
    fn a_root_search_that_meets_no_number_fails_the_band() {
        // Monotone from below to above the band, but g is no number inside: the search of the border fails.
        let tau = 1e-3;
        let g = |t: f64| {
            if t <= 0.0 || t >= 1.0 {
                (t - 0.5, 1.0)
            } else {
                (f64::NAN, 1.0)
            }
        };
        let parts = Band::find(
            (0.0, 1.0),
            bounds(tau),
            |_, _| Verdict::Monotone,
            g,
            |_| (1.0, 0.0),
            |_, _| Ordering::Equal,
        );
        assert!(matches!(parts, Err(BandError::NotConverged { .. })), "{parts:?}");
    }
}
