//! The fit of the cross sections of a blend in chunks: the march through the breaks of the edge, the quintic fit
//! refined where a span deviates, the core over [t0, t1] and the chunks beyond it, each joined C2 to the one before.

use std::cell::RefCell;
use std::cmp::Ordering;
use std::collections::BTreeMap;
use std::sync::Arc;

use pm_geometry::{
    BlendStart, BlendSupport, DRAWN_CHORDS, DRAWN_STATIONS, DomainLimit, Join, Pieces, Place, Progress, SectionFit,
    SectionPoint, SectionProfile, SectionSolution, SplineEnds,
};
use pm_numerics::{
    Box2, Comparison, Placement, Range, SolveError, TracedPolyline, VectorSpace, compare_exact, compare_parameters,
    larger_exact, largest_exact, part_bounds, same_parameter, smaller_exact, total_order_key,
};
use pm_trace::{Counter, Module, Tagged, Trace, TraceValue};

use super::Build;
use super::system::BLEND_MARCH_HALVINGS;

/// How much the deviation of a span of the fit grows when it is merged with its neighbour of the same length into one
/// twice as long: 2⁶, since the error of the quintic interpolation of a span of length h is O(h⁶). Only the choice of
/// the nodes a round of the coarsening tries to take out rests on it ([`Build::coarsened`]); whether one goes, the
/// deviations at the exact cross sections decide.
const MERGED_GROWTH: f64 = 64.0;

/// A fit of the cross sections of a blend surface over a range of u, the parts of a [`SectionFit`] that the fit
/// gives: the spline with its winding, its largest deviation and that of the contact points it carries, per side.
struct Fitted {
    spline: Pieces<SectionPoint>,
    winding: SectionPoint,
    error: f64,
    contact_error: [f64; 2],
}

/// Why a march to a cross section that counts ended before it ([`Build::counted_march`]), and how far it came.
///
/// Invariant: `trail` holds every solution the march kept, in order, the last at its end; `settled` as for
/// [`Stopped`](super::system::Stopped), false where the march reached its aim and the cross section there does not
/// count.
#[derive(Debug)]
pub(super) struct Stop {
    pub(super) limit: DomainLimit,
    trail: Vec<SectionSolution>,
    settled: bool,
}

/// What the end of the cross sections of a range is wanted for ([`Build::bisected_section`]).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum EndFor {
    /// Where it lies: the last place of the bisection of the range that has a cross section that counts.
    Position,
    /// A fit up to it: where the cross sections end for want of one, the place of the bisection before that one.
    Fit,
}

/// The solution of `known` (keyed by [`total_order_key`] of their parameter) nearest to u; of several equally near the
/// one whose parameter has the smallest bits, the first a walk over all of them by the bits of their parameter meets.
/// Found from the neighbours of u in the map and those beside them at the same distance, not by that walk.
///
/// # Preconditions
/// `known` is not empty.
pub(crate) fn nearest_solution(known: &BTreeMap<i64, SectionSolution>, u: f64) -> SectionSolution {
    let key = total_order_key(u);
    let distance = |s: &SectionSolution| (s.u - u).abs();
    let below = known.range(..key).next_back().map(|(_, s)| distance(s));
    let above = known.range(key..).next().map(|(_, s)| distance(s));
    let least = match (below, above) {
        (Some(b), Some(a)) => smaller_exact(b, a, "distances from u, the least of which; a tie is resolved below"),
        (Some(d), None) | (None, Some(d)) => d,
        (None, None) => panic!("the march through the breaks starts with a solution"),
    };
    // Every solution at the least distance: on each side a run next to u, as the distance grows away from u.
    let at_least = |s: &SectionSolution| {
        compare_exact(
            distance(s),
            least,
            "distances computed the same way as the least: the same values are the same distance",
        ) == Ordering::Equal
    };
    let tied = known
        .range(..key)
        .rev()
        .take_while(|(_, s)| at_least(s))
        .chain(known.range(key..).take_while(|(_, s)| at_least(s)));
    *tied
        .min_by_key(|(_, s)| s.u.to_bits())
        .map(|(_, s)| s)
        .expect("the nearest solution lies next to u")
}

/// The place of the cell boundary `cell` of the 2ᴷ cells (K [`BLEND_MARCH_HALVINGS`]) from `from` to `to`, as the
/// bisection of the range reaches it: the middle of the bracket, kept at the bit of `cell` that says on which side the
/// place lies, K times. 0 is `from`, 2ᴷ is `to`.
///
/// # Preconditions
/// `cell` ≤ 2ᴷ.
///
/// # Cost
/// K middles.
fn cell_place(from: f64, to: f64, cell: u32) -> f64 {
    let (mut near, mut far) = (from, to);
    if cell == 1 << BLEND_MARCH_HALVINGS {
        return to;
    }
    for level in (0..BLEND_MARCH_HALVINGS).rev() {
        let middle = (near + far) / 2.0;
        if (cell >> level) & 1 == 1 {
            near = middle;
        } else {
            far = middle;
        }
    }
    near
}

impl Build<'_> {
    /// The unknowns of the cross section at u between the solutions of `known` on both sides of it, where there is one on
    /// each: the cubic Hermite interpolant of their unknowns and rates, on the sheet of `nearest`, the one of them
    /// nearer to u. A cross section between two known ones is far nearer to it than to the linear predictor from one:
    /// its error is that of the fourth derivative over the width of the gap, not of the second. Empty where u has a
    /// neighbour on one side only.
    ///
    /// # Preconditions
    /// `nearest` is the solution of `known` nearest to u ([`nearest_solution`]).
    ///
    /// # Cost
    /// Two lookups in the map and O(1).
    pub(super) fn interpolated(
        &self,
        known: &BTreeMap<i64, SectionSolution>,
        nearest: &SectionSolution,
        u: f64,
    ) -> Option<[f64; 4]> {
        let key = total_order_key(u);
        let below = known.range(..key).next_back().map(|(_, s)| s)?;
        let above = known.range(key..).next().map(|(_, s)| s)?;
        let nearer_below = below.u.to_bits() == nearest.u.to_bits();
        let other = if nearer_below { above } else { below };
        // The unknowns at both ends, those of the farther one on the sheet of the nearer.
        let (first, last) = if nearer_below {
            (nearest.x, self.on_sheet(other.x, nearest.x))
        } else {
            (self.on_sheet(other.x, nearest.x), nearest.x)
        };
        let width = above.u - below.u;
        let s = (u - below.u) / width;
        let (s2, s3) = (s * s, s * s * s);
        let (h00, h10, h01, h11) = (
            2.0 * s3 - 3.0 * s2 + 1.0,
            s3 - 2.0 * s2 + s,
            -2.0 * s3 + 3.0 * s2,
            s3 - s2,
        );
        Some(std::array::from_fn(|i| {
            h00 * first[i] + h10 * width * below.rate[i] + h01 * last[i] + h11 * width * above.rate[i]
        }))
    }

    /// The solutions at `breaks` marched from `start` towards the other end, each from the one before over one span,
    /// up to the first break without a cross section that counts ([`Self::section_end`]), which is returned with them
    /// with the reason and how far the march to it came ([`Stop`]); `start` comes first.
    ///
    /// A march over one span keeps Newton on the sheet of the periodic parameters of the supports that the solution
    /// before lies on. A march over a whole chunk may find the same ball with a parameter a period off, or another
    /// ball without a cross section; a fit through such solutions has no meaning in the parameters, which its
    /// deviation does not measure.
    ///
    /// # Preconditions
    /// `breaks` ascend (at least two), and `start` is the solution at the first or the last of them.
    ///
    /// # Cost
    /// A march and a cross section per break.
    pub(super) fn march_breaks(
        &self,
        breaks: &[f64],
        start: SectionSolution,
    ) -> (Vec<SectionSolution>, Option<(f64, Stop)>) {
        let (first, last) = (breaks[0], breaks[breaks.len() - 1]);
        assert!(
            compare_exact(
                start.u,
                first,
                "the parameter of the start as given, one of the breaks itself"
            ) == Ordering::Equal
                || compare_exact(
                    start.u,
                    last,
                    "the parameter of the start as given, one of the breaks itself"
                ) == Ordering::Equal,
            "the start of a march through breaks lies at one of their ends"
        );
        let mut order = breaks.to_vec();
        if compare_exact(
            start.u,
            last,
            "the parameter of the start as given, one of the breaks itself",
        ) == Ordering::Equal
        {
            order.reverse();
        }
        let mut marched = Vec::with_capacity(order.len());
        marched.push(start);
        for &b in &order[1..] {
            let before = marched[marched.len() - 1];
            match self.counted_march(&before, b) {
                Ok(s) => marched.push(s),
                Err(stop) => return (marched, Some((b, stop))),
            }
        }
        (marched, None)
    }

    /// The cross section at u marched from `from` ([`Self::march`]) where it counts ([`Self::section_end`]).
    ///
    /// # Errors
    /// Why there is none, and how far the march came ([`Stop`]): the reason of [`Self::section_end`] where the march
    /// reaches u, [`DomainLimit::NoSection`] where it fails.
    ///
    /// # Cost
    /// A march.
    fn counted_march(&self, from: &SectionSolution, u: f64) -> Result<SectionSolution, Stop> {
        let mut trail = Vec::new();
        match self.march_trailed(from, u, Some(&mut trail), None) {
            Ok(s) => self.section_end(&s).map_or(Ok(s), |limit| {
                Err(Stop {
                    limit,
                    trail,
                    settled: false,
                })
            }),
            Err(stopped) => Err(Stop {
                limit: DomainLimit::NoSection,
                trail,
                settled: stopped.settled,
            }),
        }
    }

    /// The solutions at `breaks` marched from `start`, which lies between two of them, towards both ends
    /// ([`Self::march_breaks`]); `start` comes first, and a march that stops ends the list.
    ///
    /// # Cost
    /// A march and a cross section per break.
    fn march_both_ways(&self, breaks: &[f64], start: SectionSolution) -> (Vec<SectionSolution>, Option<(f64, Stop)>) {
        let beyond = |b: &f64, sign: Ordering| {
            compare_exact(*b, start.u, "a break of the edge against the place of the start") == sign
        };
        let mut below: Vec<f64> = breaks.iter().copied().filter(|b| beyond(b, Ordering::Less)).collect();
        below.push(start.u);
        let mut above = vec![start.u];
        above.extend(breaks.iter().copied().filter(|b| beyond(b, Ordering::Greater)));
        let (mut marched, stop) = self.march_breaks(&below, start);
        if stop.is_some() {
            return (marched, stop);
        }
        let (upper, stop) = self.march_breaks(&above, start);
        marched.extend(upper.into_iter().skip(1));
        (marched, stop)
    }

    /// A fit over [lo, hi] through exact cross sections, joined at the end of `marched[0]` to `join` if given: the
    /// quintic spline C3 through the fitted points of the exact cross sections at its nodes and their derivatives by u
    /// ([`Pieces::interpolating`], [`Self::section_rate`]), with the nodes first at the spans of the edge. Each span is
    /// checked at its middle against the exact cross section there: by the deviation of the circle
    /// ([`Self::deviation`]) and by that of the contact points the fit carries ([`Self::contact_deviation`]), both at
    /// most [`pm_numerics::FIT_ACCURACY`]; a span above it is split at its middle, which becomes a node, and the spline
    /// is solved again. Once every span meets the accuracy, neighbouring spans are merged as long as the spline still
    /// meets it at every exact cross section known ([`Self::coarsened`]). The places are dyadic fractions of the spans
    /// of the edge ([`Place`]), so that an exact cross section of one round serves every later one. Every exact cross
    /// section is marched from the nearest one known, in the deterministic order of the fit; the solutions `marched`
    /// through the breaks ([`Self::march_breaks`]) are known from the start, so that no march goes further than to the
    /// nearest break.
    ///
    /// The error of the quintic interpolation of a span between two nodes is f⁽⁶⁾ / 720 · ((u − a)(u − b))³ inside,
    /// largest at the middle, so one check per span bounds it; the underestimation of a maximum measured at a place is
    /// carried by the margin of [`pm_numerics::FIT_ACCURACY`] to the linear resolution. Where the fit joins a chunk
    /// before it, the joined end takes the value and the first two derivatives of the chunk before, so that both join
    /// C2; a free end has a vanishing fourth derivative ([`SplineEnds`]). A closed fit is periodic over one period, its
    /// parameters on periodic supports wound by the march once around.
    ///
    /// With the fit, the largest distance of the contact points it carries from the exact ones
    /// ([`Self::contact_error`]), measured at the places of all its exact cross sections, which are at hand only here.
    ///
    /// The derivatives by u come in closed form from the second order of the system for the motion of the frame
    /// ([`Self::accelerations`]), not from differences. The radius of a linear course has a kink at each inner sample,
    /// where the cross section itself jumps: a range with such a sample does not converge and ends before it. Within a
    /// piece of the course r″ follows from the speed of the edge alone ([`Self::radius`]), and the samples at the ends
    /// of [t0, t1] are ends of the chunks.
    ///
    /// # Preconditions
    /// `marched` are solutions within [lo, hi], the first at lo or hi, each marched from the one before over at most a
    /// span (a march through breaks); for a closed fit through all breaks of [lo, hi], from lo.
    ///
    /// The end where the refinement stalls. A span whose deviation (the largest of the circle and the contact
    /// points) has not fallen over [`pm_geometry::FIT_STALLED_HALVINGS`] halvings in a row while it still misses the
    /// accuracy fails the fit at once ([`pm_geometry::Progress`]): beside a fold of the path of the centre the exact
    /// cross sections scatter by about [`pm_numerics::FIT_ACCURACY`] (the system is badly conditioned there), and the
    /// halving went on down to spans of 10⁻⁹ with deviations of 1 to 4 · 10⁻⁶ until [`pm_geometry::FIT_MAX_SPANS`]
    /// ended it, about 7,500 exact cross sections per fit. The fits that fail so are those beyond the end of an edge
    /// that [`Self::shortened`] moves back: on the rim of a blind hole beside the round of a block 8 of them, 94 % of
    /// phase B of the round; such a fit now ends after 92 to 725. The fits that converge are the same: none of them
    /// stalls that long (see the constant).
    ///
    /// # Errors
    /// [`SolveError::NotConverged`] if more than [`pm_geometry::FIT_MAX_SPANS`] spans would be needed, the halving
    /// brings two nodes within the parameter resolution or stalls at a span (see above); the error of an exact cross
    /// section or of its derivatives where they fail; [`SolveError::Singular`] where the system of the spline has no
    /// solution.
    ///
    /// # Cost
    /// Per node an exact cross section with its second order (a third derivative of both supports), per span and round
    /// one more at its middle; per round the tridiagonal system of the spline over 13 coordinates, O(n). Then per exact
    /// cross section an evaluation of the spline and of both supports. A fit that does not converge ends within a few
    /// rounds after its deviation stops falling.
    fn fit_over(
        &self,
        lo: f64,
        hi: f64,
        marched: &[SectionSolution],
        join: Option<(Join<SectionPoint>, bool)>,
        closed: bool,
    ) -> Result<Fitted, SolveError> {
        Trace::count(Counter::Fits, 1);
        let known: RefCell<BTreeMap<i64, SectionSolution>> = RefCell::new(BTreeMap::new());
        for s in marched {
            known.borrow_mut().insert(total_order_key(s.u), *s);
        }
        let exact = |u: f64| -> Result<SectionSolution, SolveError> {
            let cached = known.borrow().get(&total_order_key(u)).copied();
            match cached {
                Some(s) => Ok(s),
                None => {
                    let (nearest, predicted) = {
                        let known = known.borrow();
                        let nearest = nearest_solution(&known, u);
                        (nearest, self.interpolated(&known, &nearest, u))
                    };
                    let s = self
                        .march_trailed(&nearest, u, None, predicted)
                        .map_err(|stopped| stopped.error)?;
                    known.borrow_mut().insert(total_order_key(u), s);
                    Ok(s)
                }
            }
        };
        let mut nodes: BTreeMap<i64, [SectionPoint; 2]> = BTreeMap::new();
        let breaks = self.course().spans(lo, hi);
        let (start_join, end_join) = match join {
            Some((j, true)) => (Some(j), None),
            Some((j, false)) => (None, Some(j)),
            None => (None, None),
        };
        let winding = if closed {
            // The march once around gives the winding of the parameters on periodic supports.
            let first = self.fit_point(&exact(lo)?)?;
            let end = self.fit_point(&marched[marched.len() - 1])?;
            SectionPoint {
                left: end.left - first.left,
                right: end.right - first.right,
                ..SectionPoint::ZERO
            }
        } else {
            SectionPoint::ZERO
        };
        let ends = if closed {
            SplineEnds::Periodic(winding)
        } else {
            SplineEnds::Open([start_join.map(|j| j[2]), end_join.map(|j| j[2])])
        };
        let mut places: Vec<Place> = (0..breaks.len()).map(Place::start).collect();
        let mut progress = Progress::new(breaks.len() - 1);
        loop {
            let n = places.len() - 1;
            if n > pm_geometry::FIT_MAX_SPANS {
                return Err(SolveError::NotConverged);
            }
            let ts: Vec<f64> = places.iter().map(|p| p.t(&breaks)).collect();
            if ts.windows(2).any(|w| same_parameter(w[0], w[1])) {
                return Err(SolveError::NotConverged);
            }
            let count = if closed { n } else { n + 1 };
            let (mut values, mut rates) = (Vec::with_capacity(count), Vec::with_capacity(count));
            for (i, &u) in ts.iter().enumerate().take(count) {
                let joined = match (i, start_join, end_join) {
                    (0, Some(j), _) => Some(j),
                    (i, _, Some(j)) if i == n => Some(j),
                    _ => None,
                };
                let [value, rate] = match joined {
                    Some([value, rate, _]) => [value, rate],
                    None => match nodes.get(&total_order_key(u)) {
                        Some(&node) => node,
                        None => {
                            let s = exact(u)?;
                            let node = self.node(&s)?;
                            nodes.insert(total_order_key(u), node);
                            node
                        }
                    },
                };
                values.push(value);
                rates.push(rate);
            }
            let (spline, _) = Pieces::interpolating(&ts, &values, &rates, ends)?;
            let (mut error, mut bad) = (0.0_f64, Vec::with_capacity(n));
            let mut worst_of: Vec<f64> = Vec::with_capacity(n);
            for w in places.windows(2) {
                let u = w[0].middle(w[1]).t(&breaks);
                let s = exact(u)?;
                let fitted = spline.eval(u);
                let deviation = self.section_deviation(fitted, &s)?;
                let [left, right] = self.contact_deviation(&fitted, &s);
                error = larger_exact(
                    error,
                    deviation,
                    "deviations of one fit, the largest of which is its error; a tie changes nothing",
                );
                // A deviation at the accuracy meets it: the accuracy is the decision, and the refinement has no third
                // answer.
                let meets = |e: f64| {
                    compare_exact(
                        e,
                        pm_numerics::FIT_ACCURACY,
                        "a deviation against the accuracy of the fit, which is the decision: a deviation at it meets it",
                    ) != Ordering::Greater
                };
                let failed = !(meets(deviation) && meets(left) && meets(right));
                let worst = largest_exact(
                    [left, right],
                    deviation,
                    "deviations of one span, the largest of which is its error; a tie changes nothing",
                );
                if progress.stalled(bad.len(), worst) && failed {
                    return Err(SolveError::NotConverged);
                }
                bad.push(failed);
                worst_of.push(worst);
            }
            if bad.iter().all(|&b| !b) {
                let solve = |ts: &[f64]| -> Result<Pieces<SectionPoint>, SolveError> {
                    let last = ts.len() - 1;
                    let count = if closed { last } else { last + 1 };
                    let (mut values, mut rates) = (Vec::with_capacity(count), Vec::with_capacity(count));
                    for (i, &u) in ts.iter().enumerate().take(count) {
                        let [value, rate] = match (i, start_join, end_join) {
                            (0, Some([value, rate, _]), _) => [value, rate],
                            (i, _, Some([value, rate, _])) if i == last => [value, rate],
                            _ => *nodes
                                .get(&total_order_key(u))
                                .expect("every node kept by the coarsening was a node of the refined fit"),
                        };
                        values.push(value);
                        rates.push(rate);
                    }
                    Ok(Pieces::interpolating(ts, &values, &rates, ends)?.0)
                };
                let (spline, error) = self.coarsened(&ts, &worst_of, (spline, error), &solve, &known.borrow())?;
                let contact_error = self.contact_error(&spline, &known.borrow());
                return Ok(Fitted {
                    spline,
                    winding,
                    error,
                    contact_error,
                });
            }
            places = Place::halved(&places, |i| bad[i]);
            progress.halved(&bad);
        }
    }

    /// The fit `spline` (with its error) through the nodes `ts` with neighbouring spans merged while it still meets the
    /// accuracy at every exact cross section known (`known`): the refinement halves a span until it meets the
    /// accuracy, and its halves may meet it with a wide margin, as may the spans of the edge it starts from. A round
    /// takes out, from left to right, every inner node both of whose spans deviate by at most
    /// [`pm_numerics::FIT_ACCURACY`] / [`MERGED_GROWTH`] (`worst` per span) and whose left span the round has not
    /// merged already, solves the spline through the rest again (`solve`) and measures it at every exact cross section
    /// known, by the deviation of the circle and of the contact points as the refinement measures a span; a merged
    /// span that misses the accuracy at one of them gets its node back, and the spline is solved again, until none
    /// misses. A span the round did not merge that misses (the spline moves beside a merge) gives back the nodes taken
    /// out of its neighbours, and where they kept theirs, every node of the round. The rounds end when no node can be
    /// taken out. Every span of the result meets the accuracy at every exact cross section known within it: a merged
    /// span at least at three, its old node and the middles of its halves, where the refinement measured one.
    ///
    /// # Errors
    /// Those of `solve` and of the deviation of an exact cross section.
    ///
    /// # Cost
    /// Per round a solve of the spline and per exact cross section known an evaluation of it with the deviations,
    /// again after each return of nodes; about log₂ of the ratio between the accuracy and the error of the spans, by
    /// [`MERGED_GROWTH`] per round, rounds. No new exact cross section.
    fn coarsened(
        &self,
        ts: &[f64],
        worst: &[f64],
        (spline, error): (Pieces<SectionPoint>, f64),
        solve: &impl Fn(&[f64]) -> Result<Pieces<SectionPoint>, SolveError>,
        known: &BTreeMap<i64, SectionSolution>,
    ) -> Result<(Pieces<SectionPoint>, f64), SolveError> {
        let within = |e: f64| {
            compare_exact(
                e,
                pm_numerics::FIT_ACCURACY,
                "a deviation against the accuracy of the fit, which is the decision: a deviation at it meets it",
            ) != Ordering::Greater
        };
        let (mut ts, mut worst, mut spline, mut error) = (ts.to_vec(), worst.to_vec(), spline, error);
        loop {
            // The nodes to take out: both spans with room for the growth of a merge, the left one not merged already.
            let mut out: Vec<bool> = vec![false; ts.len()];
            let mut i = 1;
            while i + 1 < ts.len() {
                if within(worst[i - 1] * MERGED_GROWTH) && within(worst[i] * MERGED_GROWTH) {
                    out[i] = true;
                    i += 2;
                } else {
                    i += 1;
                }
            }
            if !out.iter().any(|&o| o) {
                return Ok((spline, error));
            }
            loop {
                let kept: Vec<f64> = ts.iter().zip(&out).filter(|(_, o)| !**o).map(|(&t, _)| t).collect();
                let trial = solve(&kept)?;
                // The largest deviation per span of the trial at the exact cross sections known within it.
                let mut per_span = vec![0.0_f64; kept.len() - 1];
                let mut circle = 0.0_f64;
                for s in known.values() {
                    let at = kept.partition_point(|&t| {
                        compare_exact(
                            t,
                            s.u,
                            "a node against the place of an exact cross section, both as computed",
                        ) != Ordering::Greater
                    });
                    let span = at.saturating_sub(1).min(kept.len() - 2);
                    let fitted = trial.eval(s.u);
                    let [left, right] = self.contact_deviation(&fitted, s);
                    let of_circle = self.section_deviation(fitted, s)?;
                    circle = larger_exact(
                        circle,
                        of_circle,
                        "deviations of one fit, the largest of which is its error; a tie changes nothing",
                    );
                    let deviation = largest_exact(
                        [left, right],
                        of_circle,
                        "deviations at one exact cross section, the largest of which counts; a tie changes nothing",
                    );
                    per_span[span] = larger_exact(
                        per_span[span],
                        deviation,
                        "deviations of one span, the largest of which is its error; a tie changes nothing",
                    );
                }
                // A span that misses gets back the node taken out of it and those taken out of its neighbours, whose
                // merges moved it; one that misses with neither gets them all back, the spline before the round.
                let mut inside: Vec<Option<usize>> = vec![None; kept.len() - 1];
                let mut span = 0;
                for (j, &o) in out.iter().enumerate().skip(1) {
                    if o {
                        inside[span] = Some(j);
                    } else {
                        span += 1;
                    }
                }
                let mut returned = false;
                for (k, &e) in per_span.iter().enumerate() {
                    if within(e) {
                        continue;
                    }
                    let near = [k.checked_sub(1), Some(k), (k + 1 < inside.len()).then_some(k + 1)];
                    let back: Vec<usize> = near.iter().flatten().filter_map(|&m| inside[m]).collect();
                    if back.is_empty() {
                        out.iter_mut().for_each(|o| *o = false);
                    }
                    for j in back {
                        out[j] = false;
                    }
                    returned = true;
                }
                if returned {
                    continue;
                }
                if out.iter().any(|&o| o) {
                    error = circle;
                    spline = trial;
                    ts = kept;
                    worst = per_span;
                }
                break;
            }
            if ts.len() == out.len() {
                return Ok((spline, error));
            }
        }
    }

    /// What the step of the fit draws: the path of the fitted centre, the contact points the fit carries and the
    /// fitted arc between them at stations along the range.
    fn drawn_fit(&self, spline: &Pieces<SectionPoint>) -> Vec<Arc<dyn TraceValue>> {
        let along = || part_bounds(self.definition.t0(), self.definition.t1(), DRAWN_CHORDS).map(|u| spline.eval(u));
        let carried = |p: &SectionPoint, side: usize| {
            let place = if side == 0 { p.left } else { p.right };
            self.definition.support_position(side, place)
        };
        let mut values = vec![
            Tagged::value("centre.path", TracedPolyline::new(along().map(|p| p.centre).collect())),
            Tagged::value(
                "contact",
                TracedPolyline::new(along().map(|p| carried(&p, 0)).collect()),
            ),
            Tagged::value(
                "contact",
                TracedPolyline::new(along().map(|p| carried(&p, 1)).collect()),
            ),
        ];
        for p in part_bounds(self.definition.t0(), self.definition.t1(), DRAWN_STATIONS).map(|u| spline.eval(u)) {
            let circle = self.definition.section_circle(&p);
            let (v0, v1) = (
                circle.nearest_place(carried(&p, 0)),
                circle.nearest_place(carried(&p, 1)),
            );
            values.push(match circle.profile {
                SectionProfile::Chord => Tagged::value("ball", TracedPolyline::new(vec![circle.at(v0), circle.at(v1)])),
                SectionProfile::Circle => {
                    Tagged::value("ball", TracedPolyline::arc(p.centre, p.x, p.y, (v0, v1), DRAWN_CHORDS))
                }
                SectionProfile::Conic { .. } => Tagged::value(
                    "ball",
                    TracedPolyline::new(part_bounds(v0, v1, DRAWN_CHORDS).map(|v| circle.at(v)).collect()),
                ),
            });
        }
        values
    }

    /// Per side the largest distance of the contact point that the fitted point `p` carries
    /// ([`BlendDefinition::carried_contact`](pm_geometry::BlendDefinition::carried_contact)) from the exact one of the
    /// solution `s`, on the support and on the blend; ∞ on a support by a curve where `p` carries a place outside the
    /// window of a search from the exact one ([`pm_geometry::CurveSupport::window`]), and on a support by a surface
    /// where it carries a place beyond the ends of its data ([`pm_geometry::Surface::held_at_ends`]).
    ///
    /// A place outside the window. A fit not yet refined can carry a place on a support by a curve far off
    /// the exact one, beyond where the curve ends, where the curve has no point. The support is evaluated within the
    /// window of a search from the exact place, which reaches a stride (the length of the range of the blend along the
    /// curve) beyond it or to where the curve ends; a place outside lies farther than that from the exact one along the
    /// curve or beyond its end, and its deviation is ∞, which no accuracy meets: the span is halved like every span
    /// that misses it. A converged fit that carries such a place at a known cross section has the contact error ∞
    /// ([`Self::contact_error`]), so that its contact curves are not taken from the places it carries.
    ///
    /// # Cost
    /// Per side an evaluation of the support and an arc tangent; on a support by a curve its window about the exact
    /// place, built by the search for it.
    pub(crate) fn contact_deviation(&self, p: &SectionPoint, s: &SectionSolution) -> [f64; 2] {
        std::array::from_fn(|side| {
            let place = if side == 0 { p.left } else { p.right };
            let evaluated = match self.definition.support_at(side) {
                BlendSupport::Curve(curve) => curve.window(s.x[2 * side]).holds(place.x) == Placement::Within,
                // A support by a surface has no point beyond the ends of its data ([`Surface::held_at_ends`]).
                BlendSupport::Surface(surface, _) => {
                    let held = surface.held_at_ends(Box2::unbounded());
                    !held.is_empty()
                        && Range::new(held.min.x, held.max.x).holds(place.x) == Placement::Within
                        && Range::new(held.min.y, held.max.y).holds(place.y) == Placement::Within
                }
            };
            if !evaluated {
                return f64::INFINITY;
            }
            let (carried, on_circle) = self.definition.carried_contact(p, side);
            let exact = s.contacts[side];
            larger_exact(
                carried.position.dist(exact),
                on_circle.dist(exact),
                "distances, the largest of which bounds all; a tie changes nothing",
            )
        })
    }

    /// Per side the largest distance of the contact point that `spline` carries ([`Self::contact_deviation`]) from the
    /// exact one, over the exact cross sections `known`.
    ///
    /// # Cost
    /// Per solution an evaluation of the spline, and per side one of the support.
    fn contact_error(&self, spline: &Pieces<SectionPoint>, known: &BTreeMap<i64, SectionSolution>) -> [f64; 2] {
        let mut worst = [0.0f64; 2];
        for s in known.values() {
            let deviation = self.contact_deviation(&spline.eval(s.u), s);
            for (w, d) in worst.iter_mut().zip(deviation) {
                *w = larger_exact(
                    *w,
                    d,
                    "distances, the largest of which bounds all; a tie changes nothing",
                );
            }
        }
        worst
    }

    /// The chunk over [t0, t1], or the parameter where it has no cross section.
    pub(super) fn core(&self) -> Result<SectionFit, f64> {
        let at = match *self.definition.start() {
            BlendStart::Edge(_) => self.definition.t0(),
            BlendStart::Section(u, _) => u,
            BlendStart::RunOuts(r) => r.start.at(),
        };
        let first = self.first().map_err(|_| at)?;
        self.cross_section(&first).map_err(|_| at)?;
        let breaks = self.course().spans(self.definition.t0(), self.definition.t1());
        let (marched, stop) = match *self.definition.start() {
            BlendStart::RunOuts(_) => self.march_both_ways(&breaks, first),
            BlendStart::Edge(_) | BlendStart::Section(..) => self.march_breaks(&breaks, first),
        };
        Trace::step(Module::GeometricAlgorithms, "procedural.march", || {
            let stride = (marched.len() / DRAWN_STATIONS).max(1);
            let mut values = vec![Tagged::value(
                "centre.path",
                TracedPolyline::new(marched.iter().map(|s| s.ball).collect()),
            )];
            for s in marched.iter().step_by(stride) {
                values.extend(self.drawn_solution(s));
            }
            (
                format!(
                    "{} cross sections through the spans of the edge, stopped {:?}",
                    marched.len(),
                    stop.as_ref().map(|(at, stop)| (at, stop.limit))
                ),
                values,
            )
        });
        if let Some(bad) = stop {
            let good = marched[marched.len() - 1];
            let end = self.bisected_section((good.u, good), bad, EndFor::Position);
            return Err(end.0.map_or(good.u, |(t, _)| t));
        }
        let closed = self.definition.is_closed();
        match self.fit_over(self.definition.t0(), self.definition.t1(), &marched, None, closed) {
            Ok(fitted) => {
                Trace::step(Module::GeometricAlgorithms, "procedural.fit", || {
                    (
                        format!(
                            "{} spans, deviation {:.3e}, of the contact points {:.3e}",
                            fitted.spline.spans(self.definition.t0(), self.definition.t1()).len() - 1,
                            fitted.error,
                            largest_exact(
                                fitted.contact_error,
                                0.0,
                                "two errors, the larger of which a report names"
                            ),
                        ),
                        self.drawn_fit(&fitted.spline),
                    )
                });
                Ok(SectionFit::new(
                    self.definition.t0(),
                    self.definition.t1(),
                    fitted.spline,
                    fitted.winding,
                    fitted.error,
                    fitted.contact_error,
                    None,
                ))
            }
            Err(_) => {
                let to = match compare_exact(at, self.definition.t0(), "the start as given, at t0 or t1 itself") {
                    Ordering::Equal => self.definition.t1(),
                    Ordering::Less | Ordering::Greater => self.definition.t0(),
                };
                Err(self.last_section(at, to, first).0.map_or(at, |(t, _)| t))
            }
        }
    }

    /// The last parameter from `from` (whose solution is `start`) towards `to` at which there is a cross section that
    /// counts ([`Self::counted_march`]): `to` itself where the march reaches it, otherwise as
    /// [`Self::bisected_section`] between `from` and `to`.
    ///
    /// # Cost
    /// A march to `to` and, where it fails, that of [`Self::bisected_section`].
    fn last_section(
        &self,
        from: f64,
        to: f64,
        start: SectionSolution,
    ) -> (Option<(f64, SectionSolution)>, DomainLimit) {
        match self.counted_march(&start, to) {
            Ok(s) => (Some((to, s)), DomainLimit::NoSection),
            Err(stop) => self.bisected_section((from, start), (to, stop), EndFor::Position),
        }
    }

    /// The end of the cross sections that count between `from` (with its solution) and `to`: the last of the
    /// 2ᴷ + 1 equidistant places from `from` to `to` (K [`BLEND_MARCH_HALVINGS`], the places the bisection of the range
    /// reaches, [`cell_place`]) with a cross section that counts, empty if there is none beyond `from`; and why the
    /// range ends after it, the reason at the nearest place found without. The end is known within a cell, 2⁻ᴷ of
    /// the way.
    ///
    /// The march that stopped on its way to `to` has kept its solutions ([`Stop`]), the cross sections of which count
    /// up to the first that does not: the end lies in the cells between that one and the one before it (or `from`).
    /// The places in that bracket are bisected, each level a march from the last place found; where all count and the
    /// march settled ([`Stop::settled`]) the end lies within the last step it tried, in the cell of the last solution
    /// it kept; where it used up its attempts, the bracket reaches on to `to`. The end is the place of a cell, as
    /// where the places are bisected from `from` alone, whatever the march found on its way.
    ///
    /// For a fit ([`EndFor::Fit`]) where the cross sections end for want of one ([`DomainLimit::NoSection`]) the range
    /// ends one cell before that, at a cross section marched there from the last solution before it. A fit up to the
    /// end runs into the fold or the closing of the band at which the cross sections end, where they change faster the
    /// nearer it comes, and takes up to ten times the exact cross sections of a fit that stops short of it, or fails
    /// and tries again. Where they end by leaving the model space the course is regular, and the range ends at the
    /// last place found. Whoever asks where the end lies ([`EndFor::Position`]) gets that place: a position that
    /// moves by a cell moves the places that are derived from it, the closing of a band among them.
    ///
    /// # Preconditions
    /// The march from the solution of `from` finds no cross section that counts at the place of `to`, for its reason
    /// ([`Self::counted_march`]), and has come as far as the trail of its stop.
    ///
    /// # Cost
    /// A cross section per solution of the trail; then a march per level of the bisection over the cells of the
    /// bracket, at most [`BLEND_MARCH_HALVINGS`], none where the march settled; and one march to the place of the end
    /// where the march did not reach it.
    fn bisected_section(
        &self,
        (from, start): (f64, SectionSolution),
        (to, stop): (f64, Stop),
        wanted: EndFor,
    ) -> (Option<(f64, SectionSolution)>, DomainLimit) {
        const CELLS: u32 = 1 << BLEND_MARCH_HALVINGS;
        let ahead =
            compare_exact(to, from, "the ends of a march as given, whose order is its direction") == Ordering::Greater;
        // `at` is no farther along the way than `u`.
        let reached = |at: f64, u: f64| {
            let order = compare_exact(
                at,
                u,
                "places of one way, a place of a cell against a solution of the march",
            );
            if ahead {
                order != Ordering::Greater
            } else {
                order != Ordering::Less
            }
        };
        // The cell a place lies in, rounded down to the places of the bisection.
        let cell_of = |u: f64| -> u32 {
            let cells = ((u - from) / (to - from) * f64::from(CELLS)).floor();
            // A place is on the way from `from` to `to`, so its cell is one of the 2ᴷ.
            (cells as u32).min(CELLS - 1)
        };
        // The solutions that count: `from`, then those of the trail up to the first that does not.
        let mut counted = vec![start];
        let mut bad = (to, stop.limit);
        let mut all_count = true;
        for s in &stop.trail {
            match self.section_end(s) {
                None => counted.push(*s),
                Some(why) => {
                    bad = (s.u, why);
                    all_count = false;
                    break;
                }
            }
        }
        let mut good = counted[counted.len() - 1];
        let mut low = cell_of(good.u);
        let mut high = if stop.settled && all_count {
            low + 1
        } else {
            let above = ((bad.0 - from) / (to - from) * f64::from(CELLS)).ceil();
            (above as u32).clamp(low + 1, CELLS)
        };
        let mut limit = bad.1;
        while high - low > 1 {
            let middle = (low + high) / 2;
            let at = cell_place(from, to, middle);
            match self.counted_march(&good, at) {
                Ok(s) => {
                    good = s;
                    low = middle;
                }
                Err(stop) => {
                    high = middle;
                    limit = stop.limit;
                }
            }
        }
        // A fit stops one cell short of where the cross sections end for want of one.
        let end = if wanted == EndFor::Fit && limit == DomainLimit::NoSection {
            low.saturating_sub(1)
        } else {
            low
        };
        let at = cell_place(from, to, end);
        let found = if end == 0 {
            None
        } else if compare_exact(
            good.u,
            at,
            "the last solution found against the place of the end, both places",
        ) == Ordering::Equal
        {
            Some((at, good))
        } else {
            // From the last solution before the place of the end; the march went on past it, so a failure leaves the
            // last solution it kept.
            counted
                .iter()
                .take_while(|s| reached(s.u, at))
                .last()
                .and_then(|base| self.counted_march(base, at).ok())
                .map(|s| (at, s))
                .or_else(|| (low > 0).then_some((good.u, good)))
        };
        (found, limit)
    }

    /// The chunk beyond the end of `previous` towards growing u (`ahead`) or before it, from that end, `inner`, up to
    /// `outer`, joined C2 to `previous` at `inner`; empty where the range ends at `inner`. The chunk ends early where
    /// the edge ends (with its limit), where the cross sections end ([`DomainLimit::NoSection`]) or leave the model
    /// space ([`DomainLimit::ModelExtent`], see [`Self::section_end`]), before an end at which its fit fails
    /// ([`DomainLimit::Singular`], see [`Self::shortened`]), and on a periodic edge where the blend has gone once
    /// around from the other end of [t0, t1] ([`DomainLimit::Loop`]); its limit says which.
    ///
    /// The end after a period. The ball on a periodic edge comes back to its cross section at the start
    /// after a period and would only repeat itself beyond, and it never leaves the model space: without the end, a
    /// window of many periods fitted it as many times around.
    ///
    /// # Preconditions
    /// `previous` is the outermost chunk on its side, `outer` lies beyond its end there and is finite.
    ///
    /// # Cost
    /// A march through the breaks of the edge and the fit of the chunk ([`Self::fit_over`]); where the fit fails, the
    /// fits of [`Self::shortened`].
    pub(super) fn chunk(&self, ahead: bool, previous: &SectionFit, mut outer: f64) -> Option<SectionFit> {
        let inner = if ahead { previous.hi() } else { previous.lo() };
        let outwards = if ahead { Ordering::Greater } else { Ordering::Less };
        assert!(
            outer.is_finite()
                && compare_exact(
                    outer,
                    inner,
                    "the end of a window against the end of the data, as given"
                ) == outwards,
            "a chunk reaches beyond the end of the data, got {outer} from {inner}"
        );
        let mut limit = None;
        let (lo, hi) = if ahead { (inner, outer) } else { (outer, inner) };
        let domain = self.course().domain(lo, hi);
        // Nothing of the range on the edge: the edge ended before it.
        let reach = domain.range?;
        // The domain is the range cut to the reach of the edge, so its ends are those of the range where the edge
        // does not end before them.
        if ahead
            && compare_exact(
                reach.hi(),
                hi,
                "an end of the domain, the end of the range itself where the edge does not end before it",
            ) == Ordering::Less
        {
            outer = reach.hi();
            limit = domain.end;
        } else if !ahead
            && compare_exact(
                reach.lo(),
                lo,
                "an end of the domain, the end of the range itself where the edge does not end before it",
            ) == Ordering::Greater
        {
            outer = reach.lo();
            limit = domain.start;
        }
        if let Some(period) = self.course().period() {
            // An end within the parameter resolution of a period on from the other end of the range is that end.
            let once_around = |end: f64| match compare_parameters(outer, end) {
                Comparison::Within => true,
                Comparison::Greater => ahead,
                Comparison::Less => !ahead,
            };
            if ahead && once_around(self.definition.t0() + period) {
                outer = self.definition.t0() + period;
                limit = Some(DomainLimit::Loop);
            } else if !ahead && once_around(self.definition.t1() - period) {
                outer = self.definition.t1() - period;
                limit = Some(DomainLimit::Loop);
            }
        }
        if same_parameter(outer, inner) {
            return None;
        }
        let at = previous.spline().derivatives_at(inner, 2);
        let seed = at[0];
        let start = self
            .solve(inner, [seed.left.x, seed.left.y, seed.right.x, seed.right.y])
            .ok()?;
        self.cross_section(&start).ok()?;
        let join = ([at[0], at[1], at[2]], ahead);
        let range = |o: f64| if ahead { (inner, o) } else { (o, inner) };
        let (a, b) = range(outer);
        let (mut marched, stop) = self.march_breaks(&self.course().spans(a, b), start);
        if let Some(bad) = stop {
            // The cross sections end in the span before `bad`: the chunk ends at the last of them. The march through
            // the breaks has just failed from the last of its solutions to `bad`.
            let good = marched[marched.len() - 1];
            let (last, why) = self.bisected_section((good.u, good), bad, EndFor::Fit);
            if let Some((_, at_end)) = last {
                marched.push(at_end);
            }
            outer = marched[marched.len() - 1].u;
            limit = Some(why);
            if compare_exact(
                outer,
                inner,
                "the parameter of the last solution, the start itself where none followed",
            ) == Ordering::Equal
            {
                return None;
            }
        }
        let (a, b) = range(outer);
        match self.fit_over(a, b, &marched, Some(join), false) {
            Ok(fitted) => Some(SectionFit::new(
                a,
                b,
                fitted.spline,
                fitted.winding,
                fitted.error,
                fitted.contact_error,
                limit,
            )),
            Err(_) => self.shortened(ahead, inner, outer, &marched, join),
        }
    }

    /// The chunk beyond `inner` towards `outer` whose fit over [inner, outer] failed: the fit up to an end moved back
    /// towards `inner`, first by 2⁻ᴷ of the chunk with K [`BLEND_MARCH_HALVINGS`], then by twice as much each time up
    /// to half of it, the first end at which the fit succeeds with [`DomainLimit::Singular`]; empty if none does.
    /// `marched` holds the solutions through the breaks from `inner` outwards, `join` the join to the chunk before.
    ///
    /// The end where the fit fails. A fit can fail even where there are cross sections: where the ball runs
    /// into a fold of the path of its centre (it reaches the end of its cross sections with an infinite speed, like
    /// √(u* − u)) or off to infinity (like 1 / (u* − u)²), its derivatives grow without bound towards the end and
    /// refinement does not reach [`pm_numerics::FIT_ACCURACY`] within [`pm_geometry::FIT_MAX_SPANS`] or the parameter
    /// resolution. The chunk then ends a little before, where the fit converges, and the range with it, as a branch of
    /// an intersection curve ends where tracing cannot go on. Before, the whole chunk was dropped and the range ended
    /// at the chunk before with [`DomainLimit::NoSection`] although there were cross sections up to the end.
    ///
    /// The ends tried follow from `inner`, `outer` and [`BLEND_MARCH_HALVINGS`] alone, and each fit is deterministic;
    /// so the shortened chunk is the same for the same window.
    ///
    /// # Cost
    /// At most [`BLEND_MARCH_HALVINGS`] fits more, only where a fit fails.
    fn shortened(
        &self,
        ahead: bool,
        inner: f64,
        outer: f64,
        marched: &[SectionSolution],
        join: (Join<SectionPoint>, bool),
    ) -> Option<SectionFit> {
        for depth in (1..=BLEND_MARCH_HALVINGS).rev() {
            let end = outer + (inner - outer) / f64::from(1u32 << depth);
            let before = |u: f64| {
                let order = compare_exact(
                    u,
                    end,
                    "a break against the end that shortens the chunk: a solution at the end is marched anew",
                );
                if ahead {
                    order == Ordering::Less
                } else {
                    order == Ordering::Greater
                }
            };
            let mut known: Vec<SectionSolution> = marched.iter().copied().take_while(|s| before(s.u)).collect();
            let last = known[known.len() - 1];
            let Ok(at_end) = self.march(&last, end) else {
                continue;
            };
            if self.section_end(&at_end).is_some() {
                continue;
            }
            known.push(at_end);
            let (lo, hi) = if ahead { (inner, end) } else { (end, inner) };
            if let Ok(fitted) = self.fit_over(lo, hi, &known, Some(join), false) {
                return Some(SectionFit::new(
                    lo,
                    hi,
                    fitted.spline,
                    fitted.winding,
                    fitted.error,
                    fitted.contact_error,
                    Some(DomainLimit::Singular),
                ));
            }
        }
        None
    }
}
