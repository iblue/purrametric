//! What lies between two neighbouring values of a scan of the general way ([`super::scan`]).
//!
//! A scan knows a curve at its values by the distance to the nearest place of the whole other curve. Between two values
//! it finds what the distances and their slopes tell of: a minimum, or a passing from one side to the other
//! ([`Passings`]). Where several branches of the other curve lie close to each other, as where a spline turns sharply,
//! the nearest place jumps from one branch to another between two values, and a crossing with a branch that is nearest
//! at neither of them leaves no trace in either scan. So every scan reports its gaps ([`Gap`]) with what it knows of
//! them, and the pairs of gaps of both curves that neither scan has seen ([`Gaps::sees`]) are scanned against each
//! other as curves of their own ([`Pair::unseen`]), where only the two branches are left.
//!
//! Two passings between two values leave no trace either, as the sides at both values are the same: a curve that
//! crosses its image three times where it runs nearly at a right angle to the axis has two of them on one side of a
//! value. The scan of the other curve has its values elsewhere and mostly finds one of the two; with it the sides tell
//! of the other one ([`Pair::beside_meetings`]).
//!
//! The sides at two values tell of a passing only if both are those of one part of the other curve. Past an end of it
//! they are not taken at the value but where the scanned curve passes that end ([`Passings::before_end`]); where the
//! nearest place jumps to another part between the values, or the curves meet there on another part, the gap does not
//! count as seen.

use std::cell::OnceCell;
use std::cmp::Ordering;

use pm_geometry::{Curve, CurveEval};
use pm_numerics::{
    Box3, BoxTree, Comparison, Placement, Range, Roots, Transform, Vec3, classify, compare_exact, compare_parameters,
    equal_exact, larger_exact, same_parameter, second_order_step, total_order_key,
};

use super::{PROBE_GROWTH, Pair, Reach, Scan, scan};
use crate::curve_distance::{PreparedCurve, Separation, separation};
use crate::{CurveOverlap, IntersectionError, PROJECTION_TARGET};

/// The tangent of the largest angle between the chord of a gap and the tangents at its ends up to which the curve is
/// taken to run along the chord: that of 45°. A curve that keeps to it turns by at most a right angle over the gap, so
/// it has one nearest place to a point beside it and does not come back; the start values of a circle, eight for a
/// quarter, stay at an eighth of it.
const BEND_LIMIT: f64 = 1.0;

/// How much longer than its chord the way of a curve over a gap may be, by its speeds at the ends, for the curve to be
/// taken to run along the chord: twice. Tangents of 45° against the chord make it √2 times as long; what is longer has
/// made a detour that its ends do not show.
const WAY_LIMIT: f64 = 2.0;

/// How often a pair of gaps that no scan has seen is scanned anew by its own gaps ([`Pair::unseen`]): four times. Every
/// scan divides a gap by at least the eight start values of a span ([`crate::DISTANCE_SAMPLES`]), so the last ones are
/// a 4096th of the gap of the first scan; what is still not told apart there are curves that touch, which the minima of
/// the distance find.
const UNSEEN_ROUNDS: usize = 4;

/// How often a gap is divided at a passing found in it to look for another one on either side ([`Passings::between`]):
/// eight times, far more passings than two curves have between two start values, so that the search ends whatever the
/// rounding of a touch does to the sides.
const PASSING_DEPTH: usize = 8;

/// The largest share of a gap at which the first place beside a touch at its end is looked for ([`Passings::apart`]):
/// an eighth. Where the curves bend alike at the touch their first two orders do not tell where they part, and the
/// search goes on from here to either side; any share would do.
const FIRST_SHARE: f64 = 0.125;

/// A value of a scan: the parameter of the scanned curve and its separation from the other one there.
pub(super) type Seen = (f64, Separation);

/// The stretch of a scanned curve between two neighbouring values, and what the scan knows of it.
///
/// Invariant: `range` ascends, `ends` are the points of the scanned curve there. Established by [`Gap::between`].
///
/// # Cost
/// 104 bytes, no allocation.
#[derive(Clone, Copy, Debug)]
pub(super) struct Gap {
    range: (f64, f64),
    ends: [Vec3; 2],
    /// The parameters on the other curve of the places nearest to the ends.
    feet: (f64, f64),
    /// How far the scanned curve bends away from its chord ([`bend`]), none if it does not run along it.
    bend: Option<f64>,
    /// Whether the other curve runs along the chord from foot to foot and the scan has found every passing the sides
    /// tell of ([`Passings::between`]): then no other branch lies between them.
    feet_run: bool,
}

impl Gap {
    /// The gap between two neighbouring values, `is_told` whether every passing between them is found
    /// ([`Passings::between`]).
    ///
    /// # Cost
    /// O(1), no evaluation of a curve.
    pub(super) fn between((t, x): &Seen, (u, y): &Seen, is_told: bool) -> Gap {
        let ends = [x.point, y.point];
        let feet = [x.point - x.offset, y.point - y.offset];
        Gap {
            range: (*t, *u),
            ends,
            feet: (x.s, y.s),
            bend: bend(ends, [x.tangents[0], y.tangents[0]], u - t),
            feet_run: is_told && bend(feet, [x.tangents[1], y.tangents[1]], y.s - x.s).is_some(),
        }
    }

    /// Where the scanned curve, `curve`, lies over the gap: around its chord by how far it bends away from it, or in
    /// its box where it does not run along the chord.
    ///
    /// # Cost
    /// O(1), or a box of the curve.
    fn region(&self, curve: &Curve) -> Box3 {
        match self.bend {
            // A curve whose tangents make at most the angle β with its chord of the length c lies in the triangle over
            // the chord whose sides rise by β, which is c / 2 · tan β high.
            Some(bend) => Box3::from_points(self.ends).expanded(bend * self.ends[0].dist(self.ends[1]) / 2.0),
            None => curve.part_box(self.range.0, self.range.1),
        }
    }

    /// Whether the gap is so short that every place in it lies within the tolerance `tol` of one of its ends: the curve
    /// runs along the chord, which is not longer than the tolerance, so its way is at most twice as long
    /// ([`WAY_LIMIT`]). Where the curves meet in such a gap they meet at that end already.
    fn is_short(&self, tol: f64) -> bool {
        self.bend.is_some() && self.ends[0].coincides(self.ends[1], tol)
    }

    /// Whether the curves meet inside the gap at a place of the other one outside its gap `other`, by the known places
    /// `known`: the feet beside that place lie on that part of the other curve, so what the scan knows of the gap is
    /// about that part and not about `other`. A meeting within the tolerance `tol` of an end of the gap has a value of
    /// the scan to itself.
    ///
    /// # Cost
    /// O(log n + k) for k of n places in the gap; where one of them lies outside `other`, once what [`Known::points`]
    /// costs.
    fn meets_beside(&self, other: &Gap, known: &Known, tol: f64) -> bool {
        let [range, beside] = [self, other].map(|gap| Range::new(gap.range.0, gap.range.1));
        let first = known
            .places
            .partition_point(|&(t, _)| range.holds(t) == Placement::Before);
        known.places[first..]
            .iter()
            .enumerate()
            .take_while(|(_, (t, _))| range.holds(*t) == Placement::Within)
            .filter(|(_, (_, s))| beside.holds(*s) != Placement::Within)
            .filter_map(|(k, _)| known.points(tol)[first + k])
            .any(|point| self.ends.iter().all(|end| !end.coincides(point, tol)))
    }

    /// Whether the scan has seen how the gap `other` of the other curve passes this one: both curves run along their
    /// chords, and the feet of this gap run over a part of the other one, or come to within the tolerance `tol` of it,
    /// as at an end both curves have in common.
    fn runs_beside(&self, other: &Gap, tol: f64) -> bool {
        let feet = Range::spanning(self.feet.0, self.feet.1);
        let (first, last) = other.range;
        // What lies between two parameters beside the other gap, at the speed the curve has over that gap at most.
        let is_within_tol = |between: f64| {
            let speed = WAY_LIMIT * other.ends[0].dist(other.ends[1]) / (last - first);
            other.bend.is_some() && classify(between * speed, tol) != Comparison::Greater
        };
        let apart = |hi: f64, lo: f64| match compare_parameters(hi, lo) {
            Comparison::Less => !is_within_tol(lo - hi),
            Comparison::Within | Comparison::Greater => false,
        };
        self.bend.is_some() && self.feet_run && !apart(feet.hi(), first) && !apart(last, feet.lo())
    }
}

/// How far a curve bends away from its chord between two of its points: the tangent of the largest angle between the
/// chord and the tangents `tangents` of the curve at the points `ends`, over `dt` of its parameter (negative against
/// its sense). None if the curve does not run along the chord, as far as its ends tell: the angle is beyond
/// [`BEND_LIMIT`], or the way at the speeds of the ends beyond [`WAY_LIMIT`] chords.
///
/// # Cost
/// O(1).
fn bend(ends: [Vec3; 2], tangents: [Vec3; 2], dt: f64) -> Option<f64> {
    let chord = ends[1] - ends[0];
    let way = (tangents[0].length() + tangents[1].length()) / 2.0 * dt.abs();
    if classify(way, PROJECTION_TARGET) == Comparison::Within {
        return Some(0.0);
    }
    let is_detour = compare_exact(
        way,
        WAY_LIMIT * chord.length(),
        "a limit of what counts as running along the chord; beyond it the stretch is only searched once more",
    ) == Ordering::Greater;
    if is_detour {
        return None;
    }
    let sense = if compare_exact(dt, 0.0, "the sense of a stretch longer than the target") == Ordering::Less {
        -1.0
    } else {
        1.0
    };
    let mut worst = 0.0;
    for tangent in tangents {
        let (along, across) = (tangent.dot(chord) * sense, tangent.cross(chord).length());
        let is_steep = compare_exact(
            across,
            BEND_LIMIT * along,
            "a limit of what counts as running along the chord; beyond it the stretch is only searched once more",
        ) == Ordering::Greater;
        if is_steep
            || compare_exact(along, 0.0, "a tangent that vanishes has no angle; it is the divisor") != Ordering::Greater
        {
            return None;
        }
        worst = larger_exact(
            worst,
            across / along,
            "the tangents of two angles, the larger of which bounds both",
        );
    }
    Some(worst)
}

/// The gaps of a scan, ascending.
///
/// # Cost
/// At most a [`Gap`] per value of the scan.
#[derive(Debug, Default)]
pub(super) struct Gaps {
    list: Vec<Gap>,
}

impl Gaps {
    /// Adds the next gap of the scan.
    pub(super) fn push(&mut self, gap: Gap) {
        self.list.push(gap);
    }

    /// Leaves out the gaps on which the curves lie on each other, inside one of `overlaps` of the scanned curve.
    ///
    /// # Cost
    /// O(gaps · overlaps).
    pub(super) fn leave_out(&mut self, overlaps: &[CurveOverlap]) {
        self.list.retain(|gap| {
            !overlaps.iter().any(|o| {
                let range = Range::new(o.t0, o.t1);
                [gap.range.0, gap.range.1]
                    .into_iter()
                    .all(|t| range.holds(t) == Placement::Within)
            })
        });
    }

    /// Whether the scan has seen how the gap `other` of the other curve passes the gap `i`: the gap itself runs beside
    /// it ([`Gap::runs_beside`], within the tolerance `tol`), or both curves run along their chords in the gap and in a
    /// neighbour of it that runs beside `other`: the feet then come to `other` in the neighbour, and before it lies
    /// another part.
    ///
    /// # Cost
    /// O(1).
    fn sees(&self, i: usize, other: &Gap, tol: f64) -> bool {
        let gap = &self.list[i];
        let meet = |lower: &Gap, upper: &Gap| {
            equal_exact(
                &lower.range.1,
                &upper.range.0,
                "the same value of a scan, the end of one gap and the start of the next",
            )
        };
        let before = i.checked_sub(1).map(|k| &self.list[k]).filter(|g| meet(g, gap));
        let after = self.list.get(i + 1).filter(|g| meet(gap, g));
        gap.bend.is_some()
            && gap.feet_run
            && [Some(gap), before, after]
                .into_iter()
                .flatten()
                .any(|g| g.runs_beside(other, tol))
    }
}

/// What the scans of a pair of curves have found, as the scan of one of them sees it.
struct Known<'c> {
    /// The scanned curve and the other one.
    curves: [&'c Curve; 2],
    /// The parameters on both, ascending by the first.
    places: Vec<(f64, f64)>,
    /// What [`Self::points`] has told.
    points: OnceCell<Vec<Option<Vec3>>>,
}

impl<'c> Known<'c> {
    fn new(curves: [&'c Curve; 2], places: impl Iterator<Item = (f64, f64)>) -> Known<'c> {
        Known {
            curves,
            places: by_first(places),
            points: OnceCell::new(),
        }
    }

    /// Per place the point where the curves meet there within the tolerance `tol`, none where they do not.
    ///
    /// # Cost
    /// Two evaluations per place, the first time alone.
    fn points(&self, tol: f64) -> &[Option<Vec3>] {
        let [scanned, onto] = self.curves;
        self.points.get_or_init(|| {
            let meeting = |&(t, s): &(f64, f64)| {
                let point = scanned.eval(t);
                point.coincides(onto.eval(s), tol).then_some(point)
            };
            self.places.iter().map(meeting).collect()
        })
    }
}

/// `places` ascending by their first parameter.
fn by_first(places: impl Iterator<Item = (f64, f64)>) -> Vec<(f64, f64)> {
    let mut places: Vec<(f64, f64)> = places.collect();
    places.sort_by_key(|&(t, _)| total_order_key(t));
    places
}

/// The candidates that only another scan than that of one curve has found, by the parameter on that curve, ascending:
/// those of `candidates` outside `own`, the ones of its scan, that none of `own` repeats ([`same_parameter`] in both
/// parameters). `seen_from` puts the parameter on that curve first.
///
/// # Cost
/// O(c log c) for c candidates, no evaluation of a curve.
fn only_by_others(
    candidates: &[(f64, f64)],
    own: &std::ops::Range<usize>,
    seen_from: impl Fn(&(f64, f64)) -> (f64, f64),
) -> Vec<(f64, f64)> {
    let others = candidates[..own.start].iter().chain(&candidates[own.end..]);
    let others: Vec<(f64, f64)> = others.map(&seen_from).collect();
    if others.is_empty() {
        return others;
    }
    let own = by_first(candidates[own.clone()].iter().map(&seen_from));
    let is_repeated = |&(t, s): &(f64, f64)| {
        let first = own.partition_point(|&(u, _)| compare_parameters(u, t) == Comparison::Less);
        own[first..]
            .iter()
            .take_while(|&&(u, _)| same_parameter(u, t))
            .any(|&(_, r)| same_parameter(r, s))
    };
    by_first(others.into_iter().filter(|place| !is_repeated(place)))
}

/// Adds to `found` the places where the curve `a` passes the other one, `b`, prepared as `onto`, in a gap of its scan
/// (`gaps`) beside a meeting that scan has not found: those of `places`, ascending parameters of `a` each with that of
/// `b`, at which the curves meet within the tolerance `tol` divide the gaps, and in every part the sides tell of a
/// passing ([`Passings::between`]). A meeting at an end of a gap is one the scan knows.
///
/// # Errors
/// Those of [`Passings::between`].
///
/// # Cost
/// O(gaps + places) and two evaluations per place in a gap; per gap with a meeting inside a separation at its ends and
/// one per meeting, and what [`Passings::between`] costs per part.
fn beside_meetings(
    (a, gaps): (&Curve, &Gaps),
    (b, onto): (&Curve, &PreparedCurve),
    places: &[(f64, f64)],
    tol: f64,
    found: &mut Vec<Seen>,
) -> Result<(), IntersectionError> {
    if places.is_empty() {
        return Ok(());
    }
    let separation = |t: f64| separation(a, onto, t);
    let passings = Passings {
        a,
        separation: &separation,
        tol,
    };
    let mut rest = places;
    for gap in &gaps.list {
        let range = Range::new(gap.range.0, gap.range.1);
        let before = rest
            .iter()
            .take_while(|&&(t, _)| range.holds(t) == Placement::Before)
            .count();
        rest = &rest[before..];
        let within = rest
            .iter()
            .take_while(|&&(t, _)| range.holds(t) == Placement::Within)
            .count();
        let (inside, beyond) = rest.split_at(within);
        rest = beyond;
        let is_new_meeting = |&&(t, s): &&(f64, f64)| {
            let point = a.eval(t);
            point.coincides(b.eval(s), tol) && gap.ends.iter().all(|end| !end.coincides(point, tol))
        };
        let mut parts = inside.iter().filter(is_new_meeting).map(|&(t, _)| t).peekable();
        if parts.peek().is_none() {
            continue;
        }
        let seen = |t: f64| (t, separation(t));
        let mut last = seen(gap.range.0);
        for t in parts.chain([gap.range.1]) {
            let next = seen(t);
            passings.between(last, next, found)?;
            last = next;
        }
    }
    Ok(())
}

/// The search for the places between two values of a scan where the scanned curve `a` passes the other one from one
/// side to the other. `separation` is that of `a` at a parameter, `tol` the tolerance within which the curves meet.
pub(super) struct Passings<'c, S> {
    pub(super) a: &'c Curve,
    pub(super) separation: &'c S,
    pub(super) tol: f64,
}

impl<S: Fn(f64) -> Separation> Passings<'_, S> {
    /// The places between the values `lo` and `hi` where the curves pass each other, appended to `found` in no order:
    /// where the sides at both values are opposite ([`Self::side`], one carried to the other along the other curve,
    /// [`carried`]; beside a value where they touch the side behind the touch, [`Self::apart`]), the place between them
    /// where the offset vanishes along the first side, and then the same between it and either value. Not over a way
    /// too short for a meeting ([`Self::is_too_short`]), nor where both halves of it are: there the foot jumps, e.g. to
    /// the next turn of a helix, or the other curve lies far away and its side turns around, as it does in space.
    ///
    /// # Returns
    /// Whether every passing the sides tell of is found. False where the search comes to a place at which the foot
    /// jumps to another branch: the sides on its two ends are those of two branches, and what they tell of lies
    /// elsewhere. False too where the curve is past both ends of the other one before it lies beside any of it.
    ///
    /// # Errors
    /// [`IntersectionError::NotConverged`] if a root search fails (only for values that are not numbers).
    ///
    /// # Cost
    /// No separation where the sides are the same and the curves do not touch at a value, mostly one or two per value
    /// at which they do ([`Self::apart`]). Otherwise one in the middle, then a root search per passing, and one or two
    /// separations at an end where the curves meet.
    pub(super) fn between(&self, lo: Seen, hi: Seen, found: &mut Vec<Seen>) -> Result<bool, IntersectionError> {
        let (first, last) = (self.before_end(lo, &hi)?, self.before_end(hi, &lo)?);
        match compare_parameters(first.0, last.0) {
            Comparison::Less => self.divide(first, last, 0, found),
            Comparison::Within | Comparison::Greater => Ok(false),
        }
    }

    /// The value `end`, or where the scanned curve has gone past an end of the other one there, the place between it
    /// and the value `from` where it passes that end. Past the end the nearest place is the end itself, and the offset
    /// from it tells of the side of the tangent carried on beyond it, which the scanned curve may cross as well. The
    /// value `end` too where the way between both is too short for a meeting ([`Self::is_too_short`]).
    ///
    /// # Errors
    /// [`IntersectionError::NotConverged`] if the root search fails (only for values that are not numbers).
    ///
    /// # Cost
    /// Nothing at a value whose foot lies inside the other curve, or where the scanned one is past its end at `from`
    /// too. Otherwise a root search in the points of the scanned curve and one separation.
    fn before_end(&self, end: Seen, from: &Seen) -> Result<Seen, IntersectionError> {
        let foot = end.1.point - end.1.offset;
        let Some(along) = end.1.tangents[1].normalized() else {
            return Ok(end);
        };
        // Inside a curve the offset is at a right angle to it.
        let outward = match classify(end.1.offset.dot(along), self.tol) {
            Comparison::Less => -along,
            Comparison::Within => return Ok(end),
            Comparison::Greater => along,
        };
        match classify((from.1.point - foot).dot(outward), self.tol) {
            Comparison::Within | Comparison::Greater => return Ok(end),
            Comparison::Less => {}
        }
        let is_first = compare_exact(end.0, from.0, "two values of a scan, neighbours in it") == Ordering::Less;
        let (lo, hi) = if is_first { (&end, from) } else { (from, &end) };
        if self.is_too_short(lo, hi) {
            return Ok(end);
        }
        let beyond = |t: f64| ((self.a.eval(t) - foot).dot(outward), self.a.derivative(t).dot(outward));
        let t = Roots::find_in(beyond, lo.0, hi.0, PROJECTION_TARGET)
            .map_err(|_| IntersectionError::NotConverged(end.1.point))?;
        Ok((t, (self.separation)(t)))
    }

    /// [`Self::between`] after `depth` divisions of the gap.
    fn divide(&self, lo: Seen, hi: Seen, depth: usize, found: &mut Vec<Seen>) -> Result<bool, IntersectionError> {
        let gap = hi.0 - lo.0;
        if depth == PASSING_DEPTH {
            return Ok(true);
        }
        let (from, to) = match (self.side(lo, 1.0, gap), self.side(hi, -1.0, gap)) {
            // The curves run on each other, or touch at two neighbouring places.
            (None, None) => return Ok(true),
            (from, to) => (from, to),
        };
        // Where they touch at one end only, they part behind the touch.
        let beside = |end: Seen, towards: f64| self.apart(&end, towards, gap).map(Side::at);
        let (Some(from), Some(to)) = (from.or_else(|| beside(lo, 1.0)), to.or_else(|| beside(hi, -1.0))) else {
            return Ok(true);
        };
        if !from.is_opposite(&to) || self.is_too_short(&lo, &hi) {
            return Ok(true);
        }
        let t = lo.0 + gap / 2.0;
        let middle = (t, (self.separation)(t));
        if self.is_too_short(&lo, &middle) && self.is_too_short(&middle, &hi) {
            return Ok(true);
        }
        let first = from.at.or_else(|| self.apart(&lo, 1.0, gap));
        let last = to.at.or_else(|| self.apart(&hi, -1.0, gap));
        let (Some(first), Some(last)) = (first, last) else {
            return Ok(true);
        };
        // Within the tolerance of each other nearly all the way from one end to the other: no place tells them apart.
        if compare_parameters(first.0, last.0) != Comparison::Less || !Side::at(first).is_opposite(&Side::at(last)) {
            return Ok(true);
        }
        let (towards, along) = (first.1.offset * (1.0 / first.1.distance), first.1.tangents[1]);
        let across = |t: f64| {
            let there = (self.separation)(t);
            let towards = carried(towards, along, there.tangents[1]);
            (there.offset.dot(towards), there.tangents[0].dot(towards))
        };
        let t = Roots::find_in(across, first.0, last.0, PROJECTION_TARGET)
            .map_err(|_| IntersectionError::NotConverged(lo.1.point))?;
        let place = (t, (self.separation)(t));
        match classify(place.1.distance, self.tol) {
            Comparison::Less | Comparison::Within => {
                found.push(place);
                // They meet there: what is left of the distance is the accuracy of the search and has no side.
                let met = Separation {
                    distance: 0.0,
                    offset: Vec3::ZERO,
                    ..place.1
                };
                let place = (t, met);
                let before = self.divide(lo, place, depth + 1, found)?;
                Ok(self.divide(place, hi, depth + 1, found)? && before)
            }
            Comparison::Greater => match classify(across(t).0, self.tol) {
                // The offset turned past the side without vanishing: the curves pass each other at a distance.
                Comparison::Within => {
                    found.push(place);
                    Ok(true)
                }
                // It changes from one side to the other at once.
                Comparison::Less | Comparison::Greater => Ok(false),
            },
        }
    }

    /// Whether the way of the scanned curve between two of its values is shorter than the distances from the other
    /// curve at both together, which it would take to a place where the curves meet and from there on. False where the
    /// way has no bound.
    fn is_too_short(&self, lo: &Seen, hi: &Seen) -> bool {
        self.a.derivative_bound(lo.0, hi.0).is_some_and(|speed| {
            compare_exact(
                lo.1.distance + hi.1.distance,
                speed * (hi.0 - lo.0),
                "two distances against a bound of the way between them; a tie is searched",
            ) == Ordering::Greater
        })
    }

    /// The side of the other curve on which the scanned one lies inside the gap of the length `gap` beside its end
    /// `end`, `towards` the inside (1 from the lower end, −1 from the upper one): the one it lies on at the end, or,
    /// where the curves meet there to the accuracy of the projection, the one to which they part by their tangents.
    /// None where they are within the tolerance at the end and their tangents do not part them: not beyond the
    /// tolerance over the gap, or the curves bend apart by as much where they do. Then the curves run on each other, or
    /// touch.
    ///
    /// Between the two they cross beside the end, before it or after it, and the end is no place of their meeting: the
    /// side at the end tells in which of the two gaps.
    fn side(&self, end: Seen, towards: f64, gap: f64) -> Option<Side> {
        if classify(end.1.distance, self.tol) == Comparison::Greater {
            return Some(Side::at(end));
        }
        let (parting, bend) = parting(&end.1)?;
        let rate = parting.length();
        // By the first order alone they are twice the tolerance apart after 2 · tol / rate, where the second order adds
        // or takes ½ · bend · (2 · tol / rate)², less than half of that where rate² > 2 · bend · tol.
        let is_told = compare_exact(
            rate * rate,
            2.0 * bend * self.tol,
            "which of two orders parts two curves: where the first does not, places beside the end are looked at",
        ) == Ordering::Greater;
        if !is_told || classify(rate * gap, 2.0 * self.tol) != Comparison::Greater {
            return None;
        }
        Some(match classify(end.1.distance, PROJECTION_TARGET) {
            Comparison::Greater => Side::at(end),
            Comparison::Less | Comparison::Within => Side {
                offset: parting * towards,
                along: end.1.tangents[1],
                at: None,
            },
        })
    }

    /// The first place inside a gap of the length `gap` beside its end `end`, where the curves meet (`towards` as for
    /// [`Self::side`]), at which they lie apart beyond the tolerance, of those by steps that grow by [`PROBE_GROWTH`]
    /// from where the first and the second order part them by about that. Where that is beyond [`FIRST_SHARE`] of the
    /// gap the search starts there, and goes back towards the end by the same steps as long as they are apart. None if
    /// they do not part before the other end of the gap.
    ///
    /// # Cost
    /// A separation per step: mostly one; where the two orders tell nothing, about log₂(gap / length over which the
    /// curves are within the tolerance).
    fn apart(&self, end: &Seen, towards: f64, gap: f64) -> Option<Seen> {
        let place = |step: f64| {
            let t = end.0 + towards * step;
            let there = (self.separation)(t);
            (classify(there.distance, self.tol) == Comparison::Greater).then_some((t, there))
        };
        let (parting, bend) = parting(&end.1)?;
        let told = second_order_step(PROBE_GROWTH * self.tol, -parting.length(), bend);
        let first = FIRST_SHARE * gap;
        let mut step = told;
        if compare_exact(told, first, "where a search starts, one of two steps") == Ordering::Greater {
            step = first;
            let mut nearest = None;
            while let Some(there) = place(step) {
                nearest = Some(there);
                step /= PROBE_GROWTH;
            }
            if nearest.is_some() {
                return nearest;
            }
            step *= PROBE_GROWTH;
        }
        while compare_exact(step, gap, "a step of a search against where it ends") == Ordering::Less {
            if let Some(there) = place(step) {
                return Some(there);
            }
            step *= PROBE_GROWTH;
        }
        None
    }
}

/// The side of the other curve on which the scanned one lies beside a place ([`Passings::side`]).
struct Side {
    /// Points from the other curve to the scanned one.
    offset: Vec3,
    /// The tangent of the other curve there.
    along: Vec3,
    /// The place the side is measured at; none where the curves meet there and their tangents tell it.
    at: Option<Seen>,
}

impl Side {
    /// The side at a place where the curves do not meet.
    fn at(place: Seen) -> Side {
        Side {
            offset: place.1.offset,
            along: place.1.tangents[1],
            at: Some(place),
        }
    }

    /// Whether this is another side of the other curve than `other`, at another of its places ([`is_opposite`]).
    fn is_opposite(&self, other: &Side) -> bool {
        is_opposite((self.offset, self.along), (other.offset, other.along))
    }
}

/// How the scanned curve parts from the other one where they meet, per unit of its parameter: the part of its tangent
/// across that of the other, and how fast that changes, the length of the part of A″ − B″ · s′² across it, where
/// s′ = A′ · B′ / B′² is how fast the foot moves. None where the other curve has no tangent.
fn parting(at: &Separation) -> Option<(Vec3, f64)> {
    let [tangent, along] = at.tangents;
    let direction = along.normalized()?;
    let across = |v: Vec3| v - direction * v.dot(direction);
    let foot_speed = tangent.dot(direction) / along.length();
    let bend = at.bends[0] - at.bends[1] * (foot_speed * foot_speed);
    Some((across(tangent), across(bend).length()))
}

/// Whether the offset `to` from the other curve, where that has the given tangent, points to the other side of it than
/// the offset `from` at another of its places.
fn is_opposite((from, along): (Vec3, Vec3), (to, there): (Vec3, Vec3)) -> bool {
    compare_exact(
        carried(from, along, there).dot(to),
        0.0,
        "the sign of the product of two offsets, each longer than the accuracy of a projection: a sign that rounding \
         turns lets a search between them run or not that has no meeting to find",
    ) == Ordering::Less
}

/// The offset `offset` across a curve with the tangent `from`, carried along the curve to where its tangent is `to`: by
/// the smallest turn that takes one direction to the other. In a plane it so stays on the same side of the curve
/// however far the curve turns, where the offsets themselves turn along with it. Where a tangent vanishes it stays as
/// it is.
fn carried(offset: Vec3, from: Vec3, to: Vec3) -> Vec3 {
    match (from.normalized(), to.normalized()) {
        (Some(from), Some(to)) => Transform::from_turn_between(Vec3::ZERO, from, to, None).apply_vector(offset),
        _ => offset,
    }
}

impl Pair<'_> {
    /// Adds to `candidates` the passings in the gaps of the scan of either curve beside the meetings that only the scan
    /// of the other one has found (see the module). `of_a` and `of_b` are the curves, prepared, with their gaps, `by_a`
    /// and `by_b` the places in `candidates` of what the scan of either has found.
    ///
    /// # Errors
    /// Those of [`Passings::between`].
    ///
    /// # Cost
    /// O(c log c + n + m) for c candidates and n and m gaps, without an evaluation of a curve where both scans have
    /// found the same; two evaluations per candidate that one of them lacks, and a few separations where it is a
    /// meeting.
    pub(super) fn beside_meetings(
        &self,
        (onto_a, of_a): (&PreparedCurve, &Gaps),
        (onto_b, of_b): (&PreparedCurve, &Gaps),
        [by_a, by_b]: [std::ops::Range<usize>; 2],
        candidates: &mut Vec<(f64, f64)>,
    ) -> Result<(), IntersectionError> {
        let mut found = Vec::new();
        let places = only_by_others(candidates, &by_a, |&(t, s)| (t, s));
        beside_meetings((self.a, of_a), (self.b, onto_b), &places, self.tol, &mut found)?;
        candidates.extend(found.drain(..).map(|(t, there)| (t, there.s)));
        let places = only_by_others(candidates, &by_b, |&(t, s)| (s, t));
        beside_meetings((self.b, of_b), (self.a, onto_a), &places, self.tol, &mut found)?;
        candidates.extend(found.drain(..).map(|(s, there)| (there.s, s)));
        Ok(())
    }

    /// Adds to `candidates` what the scans of both curves missed between their values: every gap of a (`of_a`) and gap
    /// of b (`of_b`) that come within the tolerance of each other and that neither scan has seen pass ([`Gaps::sees`])
    /// are scanned against each other as curves of their own, in both directions, and what those scans leave open in
    /// turn, up to [`UNSEEN_ROUNDS`] times. Only crossings can be missed: along a stretch where the curves lie on each
    /// other the distance is within the tolerance whatever other branch is near, so the first scans have its run.
    ///
    /// # Errors
    /// Those of [`scan`].
    ///
    /// # Cost
    /// O((n + m) log m) for n and m gaps where all pairs near each other are seen, which holds for curves that do not
    /// turn sharply between two values; two scans per pair that is not.
    pub(super) fn unseen(
        &self,
        (of_a, of_b): (&Gaps, &Gaps),
        candidates: &mut Vec<(f64, f64)>,
    ) -> Result<(), IntersectionError> {
        self.unseen_after((of_a, of_b), 0..candidates.len(), 0, candidates)
    }

    /// [`Self::unseen`] after `round` rounds of scans of gaps; `known` are the places in `candidates` of what the scans
    /// the gaps are from have found.
    fn unseen_after(
        &self,
        (of_a, of_b): (&Gaps, &Gaps),
        known: std::ops::Range<usize>,
        round: usize,
        candidates: &mut Vec<(f64, f64)>,
    ) -> Result<(), IntersectionError> {
        if round == UNSEEN_ROUNDS || of_a.list.is_empty() || of_b.list.is_empty() {
            return Ok(());
        }
        let found = &candidates[known];
        let known_a = Known::new([self.a, self.b], found.iter().copied());
        let known_b = Known::new([self.b, self.a], found.iter().map(|&(t, s)| (s, t)));
        let sees_b = |i: usize, gap_a: &Gap, gap_b: &Gap| {
            of_a.sees(i, gap_b, self.tol) && !gap_a.meets_beside(gap_b, &known_a, self.tol)
        };
        let sees_a = |j: usize, gap_a: &Gap, gap_b: &Gap| {
            of_b.sees(j, gap_a, self.tol) && !gap_b.meets_beside(gap_a, &known_b, self.tol)
        };
        let tree = BoxTree::new(of_b.list.iter().map(|gap| gap.region(self.b)).collect());
        let mut near = Vec::new();
        for (i, gap_a) in of_a.list.iter().enumerate() {
            if gap_a.is_short(self.tol) {
                continue;
            }
            tree.query_into(&gap_a.region(self.a).expanded(self.tol), &mut near);
            for &j in &near {
                let gap_b = &of_b.list[j];
                if gap_b.is_short(self.tol) || sees_b(i, gap_a, gap_b) || sees_a(j, gap_a, gap_b) {
                    continue;
                }
                let (onto_a, onto_b) = (
                    PreparedCurve::new(self.a, gap_a.range.0, gap_a.range.1),
                    PreparedCurve::new(self.b, gap_b.range.0, gap_b.range.1),
                );
                let (spans_a, spans_b) = (onto_a.span_boxes(), onto_b.span_boxes());
                let mut gaps = (Gaps::default(), Gaps::default());
                let before = candidates.len();
                scan(
                    spans_a,
                    (&onto_b, &Reach::near(spans_b, spans_a, self.tol), None),
                    (self.tol, Scan::Covered),
                    |t, s| candidates.push((t, s)),
                    |_, _| {},
                    |gap| gaps.0.push(gap),
                )?;
                let by_a = before..candidates.len();
                scan(
                    spans_b,
                    (&onto_a, &Reach::near(spans_a, spans_b, self.tol), None),
                    (self.tol, Scan::Covered),
                    |s, t| candidates.push((t, s)),
                    |_, _| {},
                    |gap| gaps.1.push(gap),
                )?;
                let by_b = by_a.end..candidates.len();
                self.beside_meetings((&onto_a, &gaps.0), (&onto_b, &gaps.1), [by_a, by_b], candidates)?;
                self.unseen_after((&gaps.0, &gaps.1), before..candidates.len(), round + 1, candidates)?;
            }
        }
        Ok(())
    }
}

/// `values` ascending by their parameter.
pub(super) fn ascending(mut values: Vec<Seen>) -> Vec<Seen> {
    values.sort_by_key(|&(t, _)| total_order_key(t));
    values
}

#[cfg(test)]
mod tests {
    use std::f64::consts::PI;
    use std::sync::Arc;

    use pm_geometry::{Circle, ConicArc, CubicEnds, Frame, KnotVector, Line, NurbsCurve};
    use pm_numerics::{LINEAR_RESOLUTION, SplitMix64, sqrt};
    use pm_trace::{Counter, Trace, TraceLevel, monotonic_clock};

    use super::*;
    use crate::GeometricAlgorithmsCurve;
    use crate::curve_distance::separation;

    const TOL: f64 = 1e-6;

    /// The closed spline through `points` over [0, 1], its nodes by the roots of the chords, as a sketch draws it. None
    /// for the few places of the points that leave it undetermined.
    fn closed_spline(points: &[Vec3]) -> Option<Curve> {
        let mut nodes = vec![0.0];
        for (i, p) in points.iter().enumerate() {
            nodes.push(nodes[i] + sqrt(p.dist(points[(i + 1) % points.len()])));
        }
        let total = nodes[points.len()];
        let nodes: Vec<f64> = nodes.iter().map(|t| t / total).collect();
        let spline = NurbsCurve::interpolating(&nodes, points, CubicEnds::Closed).ok()?;
        Some(Curve::Nurbs(spline.into()))
    }

    /// The points in which `a` over `ta` and `b` over `tb`, curves of the plane z = 0, meet.
    fn meetings(a: &Curve, ta: (f64, f64), b: &Curve, tb: (f64, f64)) -> Vec<Vec3> {
        let met = a.intersect_curve_in_plane(b, ta, tb, TOL, Vec3::Z).expect("converges");
        met.points.iter().map(|p| p.position).collect()
    }

    /// The same as [`meetings`] by the general case: every small piece of `a` against every one of `b`, on which no
    /// other branch is near.
    fn meetings_of_pieces(a: &Curve, ta: (f64, f64), b: &Curve, tb: (f64, f64)) -> Vec<Vec3> {
        const PIECES: usize = 32;
        let pieces = |curve: &Curve, (t0, t1): (f64, f64)| -> Vec<((f64, f64), Box3)> {
            let mut pieces = Vec::new();
            for span in curve.spans(t0, t1).windows(2) {
                let at = |k: usize| span[0] + (span[1] - span[0]) * k as f64 / PIECES as f64;
                for k in 0..PIECES {
                    let part = (at(k), at(k + 1));
                    pieces.push((part, curve.bounding_box(part.0, part.1).expanded(TOL)));
                }
            }
            pieces
        };
        let of_b = pieces(b, tb);
        let mut all: Vec<Vec3> = Vec::new();
        for (part_a, box_a) in pieces(a, ta) {
            for (part_b, _) in of_b.iter().filter(|(_, box_b)| box_a.intersects(box_b)) {
                for p in meetings(a, part_a, b, *part_b) {
                    if all.iter().all(|q| q.dist(p) > 3.0 * TOL) {
                        all.push(p);
                    }
                }
            }
        }
        all
    }

    /// `points` over the line y = `axis`.
    fn mirrored(points: &[Vec3], axis: f64) -> Vec<Vec3> {
        points.iter().map(|p| Vec3::new(p.x, 2.0 * axis - p.y, 0.0)).collect()
    }

    fn assert_the_same(found: &[Vec3], all: &[Vec3], case: &str) {
        // Curves that cross at a flat angle within the tolerance leave the place of the crossing open by far more.
        let near = |places: &[Vec3], p: &Vec3| places.iter().any(|q| q.dist(*p) <= 1000.0 * TOL);
        let lost: Vec<_> = all.iter().filter(|p| !near(found, p)).collect();
        let more: Vec<_> = found.iter().filter(|p| !near(all, p)).collect();
        assert!(
            lost.is_empty() && more.is_empty(),
            "{case}: lost {lost:?}, too many {more:?}"
        );
    }

    #[test]
    fn a_closed_spline_crosses_its_image_on_the_axis_twice_where_it_turns_sharply_there() {
        // The spline has a narrow turn around its last point, on the axis: it crosses the axis there and beside it,
        // and between the two its image is nearest on the other side of the turn.
        let points = [
            Vec3::new(2957.7689, -1959.0183, 0.0),
            Vec3::new(3030.2325, -1972.3355, 0.0),
            Vec3::ZERO,
            Vec3::new(2999.068, -2026.0827, 0.0),
        ];
        let axis = points[3].y;
        let [spline, image] = [&points[..], &mirrored(&points, axis)].map(|p| closed_spline(p).expect("determined"));
        let found = meetings(&spline, (0.0, 1.0), &image, (0.0, 1.0));
        assert_the_same(
            &found,
            &meetings_of_pieces(&spline, (0.0, 1.0), &image, (0.0, 1.0)),
            "the image",
        );
        assert_eq!(
            found.iter().filter(|p| (p.y - axis).abs() <= TOL).count(),
            2,
            "{found:?}"
        );
    }

    #[test]
    fn a_closed_spline_crosses_its_image_where_another_part_of_that_is_nearer() {
        // Splines through points, some of them far away, and their images over the line y = `axis`: between two start
        // values lie crossings with two parts of the image.
        type Case = (f64, usize, &'static [(f64, f64)]);
        let cases: [Case; 3] = [
            // The side changes where the nearest place jumps from one part to the other.
            (
                -47.5792,
                10,
                &[
                    (35.0036, -47.5792),
                    (-9.3663, 10.4966),
                    (1303.7434, -933.8453),
                    (-0.3005, -24.0677),
                ],
            ),
            // The scan finds the crossing with the other part only, once beside three on the axis at flat angles.
            (
                -17.1153,
                10,
                &[
                    (43.785, -17.1153),
                    (33.4121, -26.7187),
                    (101.7202, 290.1084),
                    (-34.6819, 23.2503),
                    (-30.6836, -4.27),
                    (-1417.5471, -722.3258),
                ],
            ),
            (
                1.16604,
                12,
                &[
                    (4.3758, -32.5282),
                    (9.5386, -12.8038),
                    (27.2951, 26.7715),
                    (2.7874, 18.7232),
                    (360.6638, 779.0645),
                    (1.7101, -21.6073),
                ],
            ),
        ];
        for (axis, crossings, points) in cases {
            let points: Vec<Vec3> = points.iter().map(|&(x, y)| Vec3::new(x, y, 0.0)).collect();
            let [spline, image] =
                [&points[..], &mirrored(&points, axis)].map(|p| closed_spline(p).expect("determined"));
            let found = meetings(&spline, (0.0, 1.0), &image, (0.0, 1.0));
            let all = meetings_of_pieces(&spline, (0.0, 1.0), &image, (0.0, 1.0));
            assert_the_same(&found, &all, &format!("over {axis}"));
            assert_eq!(found.len(), crossings, "over {axis}: {found:?}");
        }
    }

    #[test]
    fn a_conic_that_starts_beside_the_axis_crosses_its_image_there() {
        // It starts 3.8 mm beside the axis and crosses it at 0.23° to a right angle. Past the start of its image it
        // crosses the tangent of that carried on, so that the sides at the first two start values are the same.
        const RHO: f64 = 0.813;
        const AXIS: f64 = -7.9;
        let points =
            [(-4.1056, -12.4053), (-24.0102, -12.6034), (-19.7746, 10.1791)].map(|(x, y)| Vec3::new(x, y, 0.0));
        let [conic, image] =
            [points, points.map(|p| Vec3::new(2.0 * AXIS - p.x, p.y, 0.0))].map(|[start, apex, end]| {
                Curve::Nurbs(
                    NurbsCurve::conic(start, apex, end, RHO / (1.0 - RHO))
                        .expect("regular")
                        .into(),
                )
            });
        for (a, b) in [(&conic, &image), (&image, &conic)] {
            let found = meetings(a, (0.0, 1.0), b, (0.0, 1.0));
            assert_eq!(found.len(), 1, "{found:?}");
            assert!((found[0].x - AXIS).abs() <= TOL, "{found:?}");
        }
    }

    #[test]
    fn a_crossing_beside_a_value_within_the_tolerance_of_it_is_found() {
        // y = rate · (x − c) · x over the x axis: it crosses the axis at c, and the value at 1 lies behind that within
        // the tolerance. The distance grows from the value 0.5 to a place between and at the last one, so that its
        // slopes tell of no minimum. The same for a crossing just behind the first value.
        const RATE: f64 = 1e-3;
        let axis = Curve::Line(Line::new(Vec3::X * -1.0, Vec3::X));
        let onto = PreparedCurve::new(&axis, 0.0, 3.0);
        for c in [1.0 - 5e-4, 1.0 - 1e-4, 0.5 + 5e-4, 0.5 + 1e-4] {
            let points = [(0.0, 0.0), (0.5, -0.5 * c * RATE), (1.0, (1.0 - c) * RATE)];
            let points = points.map(|(x, y)| Vec3::new(x, y, 0.0)).to_vec();
            let knots = KnotVector::new(2, [[0.0; 3], [1.0; 3]].concat(), false).expect("one span");
            let curve = NurbsCurve::new(Arc::new(knots), points, vec![1.0; 3]).expect("regular");
            let curve = Curve::Nurbs(curve.into());
            let separation = |t: f64| separation(&curve, &onto, t);
            let passings = Passings {
                a: &curve,
                separation: &separation,
                tol: TOL,
            };
            let ends = [0.5, 1.0].map(|t| (t, separation(t)));
            assert!(ends.iter().any(|(_, there)| there.distance <= TOL), "{ends:?}");
            let mut found = Vec::new();
            assert!(passings.between(ends[0], ends[1], &mut found).expect("numbers"));
            assert_eq!(found.len(), 1, "{c}: {found:?}");
            assert!((found[0].0 - c).abs() < 1e-6, "{c}: {found:?}");
        }
    }

    #[test]
    fn two_closed_splines_hardly_apart_cross_wherever_they_change_sides() {
        // The second through places within 5·10⁻⁵ mm of those of the first: they are up to that far apart, cross at
        // angles of 10⁻⁵, and at one of the crossings lies a start value.
        let points = [
            (19.546487134128, 0.0),
            (6.235496510511, 7.819065309815),
            (-4.330584892921, 18.973532121749),
            (-10.775358457339, 5.189139141608),
            (-14.43070778063, -6.949462598579),
            (-3.606598129526, -15.801538857409),
            (7.361265615776, -9.230735117183),
        ];
        let others = [
            (19.546449119795, 0.000046290977),
            (6.235459363288, 7.819092257153),
            (-4.330602742539, 18.973495565847),
            (-10.775341582229, 5.189131005145),
            (-14.430673997786, -6.949506648662),
            (-3.606633922628, -15.80155453679),
            (7.361292010677, -9.230732207308),
        ];
        let [a, b] = [points, others].map(|points| {
            let points = points.map(|(x, y)| Vec3::new(x, y, 0.0));
            closed_spline(&points).expect("determined")
        });
        let onto = PreparedCurve::new(&a, 0.0, 1.0);
        // The side of `b` at so many places that it changes at most once between two of them.
        const PLACES: usize = 500;
        let sides: Vec<f64> = (0..=PLACES)
            .map(|k| {
                let there = separation(&b, &onto, k as f64 / PLACES as f64);
                there.tangents[1].cross(there.offset).z
            })
            .collect();
        let changes = sides.windows(2).filter(|pair| pair[0] * pair[1] < 0.0).count();
        assert_eq!(changes, 4);
        for (a, b) in [(&a, &b), (&b, &a)] {
            let found = a
                .intersect_curve_in_plane(b, (0.0, 1.0), (0.0, 1.0), 1e-5, Vec3::Z)
                .expect("converges");
            // Besides these the curves come within the tolerance at two places without changing sides.
            assert_eq!(found.points.len(), 6, "{found:?}");
        }
    }

    /// The conic from `start` over `shoulder` to `end` with the apex `apex`.
    fn conic([start, end, apex, shoulder]: [(f64, f64); 4]) -> Curve {
        let [start, end, apex, shoulder] = [start, end, apex, shoulder].map(|(x, y)| Vec3::new(x, y, 0.0));
        let middle = (start + end) * 0.5;
        let weight = ConicArc::weight_of(shoulder.dist(middle) / apex.dist(middle));
        Curve::Nurbs(NurbsCurve::conic(start, apex, end, weight).expect("regular").into())
    }

    #[test]
    fn two_conics_that_touch_at_a_common_end_cross_behind_it() {
        // They are 6·10⁻⁴ mm apart between the end and the crossing 11.5 mm from it.
        const END: (f64, f64) = (-1.6431142875408815, -24.670750190360117);
        let two = conic([
            END,
            (-0.9818675873450361, -11.669618452406812),
            (-31.531246102175242, 48.576346261460436),
            (-19.09627690616679, 21.110256172257625),
        ]);
        let three = conic([
            (-7.944724676814985, 11.858992543001715),
            END,
            (-14.883914894919094, 7.7785914146082105),
            (-12.998553573811579, 5.1281589363240085),
        ]);
        for (a, b) in [(&two, &three), (&three, &two)] {
            let mut found = meetings(a, (0.0, 1.0), b, (0.0, 1.0));
            found.sort_by(|p, q| p.y.total_cmp(&q.y));
            let expected = [END, (-5.98429, -13.98748), (-11.75801, 9.23392)];
            assert_eq!(found.len(), expected.len(), "{found:?}");
            for (p, (x, y)) in found.iter().zip(expected) {
                // Curves that cross at a flat angle are within the tolerance of each other for some hundredths.
                assert!(p.dist(Vec3::new(x, y, 0.0)) < 1e-2, "{found:?}");
            }
        }
    }

    #[test]
    fn two_conics_cross_beside_a_sharp_shoulder_and_where_they_are_nearly_equal() {
        type Place = (f64, f64);
        // A conic by its fullness: the share of the way from the middle of its ends to the apex at which it lies.
        let full = |start: Place, end: Place, apex: Place, fullness: f64| {
            let toward = |middle: f64, apex: f64| middle + (apex - middle) * fullness;
            let shoulder = (
                toward((start.0 + end.0) / 2.0, apex.0),
                toward((start.1 + end.1) / 2.0, apex.1),
            );
            conic([start, end, apex, shoulder])
        };
        // The second ends on the first, near the sharp shoulder of that, 0.0024 mm beside a crossing. In between they
        // are 3.9·10⁻⁶ mm apart: a meeting each for a finer tolerance, one at the end for a coarser one.
        let sharp = full(
            (0.0, 0.0),
            (0.748131115018844, 45.14747443774559),
            (-24.16570850894495, 8.588584396401767),
            0.9909091012809169,
        );
        let beside = conic([
            (-16.11929354077403, 11.712773348372002),
            (-23.942619908319514, 8.715722004280774),
            (-24.428562629594403, -38.73647559843131),
            (-20.865613731436948, 0.9234960578904507),
        ]);
        let at_the_shoulder = [(-23.94264, 8.71329), (-23.94262, 8.71572), (-17.47075, 6.21097)];
        let nearly_equal = [(-19.45444, 10.80023)];
        const FULLNESS: f64 = 0.707097162907558;
        let one = full(
            (47.76232660690412, 45.347221744802525),
            (-28.864144071683384, -34.18104870138171),
            (-24.44932982876703, 22.223092548242384),
            FULLNESS,
        );
        let another = full(
            (45.94678053043346, 46.690277771617964),
            (-27.830115796979545, -35.4883774687302),
            (-25.40531550445986, 21.03629040688319),
            FULLNESS,
        );
        let cases = [
            (TOL, &sharp, &beside, &at_the_shoulder[..]),
            (LINEAR_RESOLUTION, &sharp, &beside, &at_the_shoulder[1..]),
            (TOL, &one, &another, &nearly_equal[..]),
            (LINEAR_RESOLUTION, &one, &another, &nearly_equal[..]),
        ];
        for (tol, a, b, expected) in cases {
            for (a, b) in [(a, b), (b, a)] {
                let x = a.intersect_curve_in_plane(b, (0.0, 1.0), (0.0, 1.0), tol, Vec3::Z);
                let mut found: Vec<Vec3> = x.expect("converges").points.iter().map(|p| p.position).collect();
                found.sort_by(|p, q| p.x.total_cmp(&q.x));
                assert_eq!(found.len(), expected.len(), "{tol}: {found:?}");
                for (p, &(x, y)) in found.iter().zip(expected) {
                    assert!(p.dist(Vec3::new(x, y, 0.0)) < 2e-5, "{tol}: {found:?}");
                }
            }
        }
    }

    #[test]
    fn a_passing_behind_a_touch_at_an_end_of_a_gap_is_found_wherever_it_lies() {
        // y = bend · xⁿ · (1 − x / c) over the x axis: it touches the axis at the origin, to the first or to the second
        // order, and crosses it at c, from which it is at least twice the tolerance apart in between. The gap runs from
        // the origin to 1, or from 1 to it.
        const BEND: f64 = 2e-2;
        let axis = Curve::Line(Line::new(Vec3::X * -1.0, Vec3::X));
        for order in [2, 3] {
            for step in 1..10 {
                let c = f64::from(step) / 10.0;
                // Of a power xᵏ in [0, 1] the control point i of a quartic is binom(i, k) / binom(4, k).
                let share = |i: usize, k: usize| match k {
                    2 => [0.0, 0.0, 1.0, 3.0, 6.0][i] / 6.0,
                    3 => [0.0, 0.0, 0.0, 1.0, 4.0][i] / 4.0,
                    _ => [0.0, 0.0, 0.0, 0.0, 1.0][i],
                };
                let points: Vec<Vec3> = (0..5)
                    .map(|i| {
                        let y = BEND * (share(i, order) - share(i, order + 1) / c);
                        Vec3::new(i as f64 / 4.0, y, 0.0)
                    })
                    .collect();
                for reversed in [false, true] {
                    let mut points = points.clone();
                    if reversed {
                        points.reverse();
                    }
                    let knots = KnotVector::new(4, [[0.0; 5], [1.0; 5]].concat(), false).expect("one span");
                    let curve = NurbsCurve::new(Arc::new(knots), points, vec![1.0; 5]).expect("regular");
                    let curve = Curve::Nurbs(curve.into());
                    let onto = PreparedCurve::new(&axis, 0.0, 3.0);
                    let count = std::cell::Cell::new(0);
                    let separation = |t: f64| {
                        count.set(count.get() + 1);
                        separation(&curve, &onto, t)
                    };
                    let passings = Passings {
                        a: &curve,
                        separation: &separation,
                        tol: TOL,
                    };
                    let mut found = Vec::new();
                    let [lo, hi] = [0.0, 1.0].map(|t| (t, separation(t)));
                    assert!(passings.between(lo, hi, &mut found).expect("numbers"));
                    let case = format!("order {order}, crossing at {c}, reversed {reversed}: {found:?}");
                    assert_eq!(found.len(), 1, "{case}");
                    assert!((found[0].1.point.x - c).abs() < 1e-3, "{case}");
                }
            }
        }
    }

    #[test]
    fn a_touch_at_an_end_of_a_gap_costs_one_more_place() {
        // A circle on a line that touches it at the start of the gap: a place beside the touch tells that the circle
        // stays on its side. Where both ends lie on the other curve nothing is looked at.
        let circle = Curve::Circle(Circle::new(Frame::WORLD, 5.0));
        let line = PreparedCurve::new(&Curve::Line(Line::new(Vec3::X * 5.0, Vec3::Y)), 0.0, 20.0);
        let same = PreparedCurve::new(&circle, 0.0, 1.0);
        let count = std::cell::Cell::new(0);
        let on_line = |t: f64| {
            count.set(count.get() + 1);
            separation(&circle, &line, t)
        };
        let on_itself = |t: f64| {
            count.set(count.get() + 1);
            separation(&circle, &same, t)
        };
        let searched = |separation: &dyn Fn(f64) -> Separation| {
            let ends = [0.0, 0.5].map(|t| (t, separation(t)));
            count.set(0);
            let passings = Passings {
                a: &circle,
                separation: &separation,
                tol: TOL,
            };
            let mut found = Vec::new();
            assert!(passings.between(ends[0], ends[1], &mut found).expect("numbers"));
            assert!(found.is_empty(), "{found:?}");
            count.get()
        };
        assert_eq!(searched(&on_line), 1);
        assert_eq!(searched(&on_itself), 0);
    }

    #[test]
    fn curves_that_turn_sharply_beside_each_other_meet_where_their_pieces_do() {
        const SEEDS: u64 = 60;
        let whole = (0.0, 1.0);
        let mut compared = 0;
        for seed in 0..SEEDS {
            let mut random = SplitMix64::new(seed);
            let mut unit = || (random.next_u64() >> 11) as f64 / (1u64 << 53) as f64;
            // A third of the points far away: the spline turns sharply at the others.
            let mut point = || {
                let reach = if unit() < 1.0 / 3.0 { 3000.0 } else { 100.0 };
                Vec3::new((unit() - 0.5) * reach, (unit() - 0.5) * reach, 0.0)
            };
            let count = 3 + (seed % 4) as usize;
            let points: Vec<Vec3> = (0..count).map(|_| point()).collect();
            let mut others: Vec<Vec3> = (0..count).map(|_| point()).collect();
            let Some(spline) = closed_spline(&points) else {
                continue;
            };
            let other = closed_spline(&others);
            others[0] = points[0];
            let touching = closed_spline(&others);
            for (what, b) in [
                (
                    "its image over a line through a point of it",
                    closed_spline(&mirrored(&points, points[0].y)),
                ),
                (
                    "its image over another line",
                    closed_spline(&mirrored(&points, others[1].y / 30.0)),
                ),
                ("another spline", other),
                ("another spline through a point of it", touching),
            ] {
                let Some(b) = b else { continue };
                compared += 1;
                assert_the_same(
                    &meetings(&spline, whole, &b, whole),
                    &meetings_of_pieces(&spline, whole, &b, whole),
                    &format!("spline {seed} and {what}"),
                );
            }
            let along = (others[1] - points[0]).normalized().expect("the points lie apart");
            let line = Curve::Line(Line::new(points[0], along));
            let circle = Circle::new(
                Frame::new(points[0], Vec3::Z, Vec3::X).expect("two axes at a right angle"),
                40.0,
            );
            for (what, a, range) in [
                ("a line", line, (-5000.0, 5000.0)),
                ("a circle", Curve::Circle(circle), (0.0, std::f64::consts::TAU)),
            ] {
                assert_the_same(
                    &meetings(&a, range, &spline, whole),
                    &meetings_of_pieces(&a, range, &spline, whole),
                    &format!("spline {seed} and {what}"),
                );
            }
        }
        assert!(
            compared as u64 > 3 * SEEDS,
            "only {compared} pairs of splines could be drawn"
        );
    }

    #[test]
    fn a_conic_and_its_image_cross_on_the_axis_where_it_runs_nearly_at_a_right_angle_to_that() {
        // The conic runs over the axis at 0.55° to the right angle, so that it crosses its image twice more close by.
        // Of these three crossings two lie between two start values of either curve, not the same two.
        const RHO: f64 = 0.484_429_474_880_966_55;
        let axis = -1.257_612_017_187_323_6;
        let points = [
            Vec3::new(-3.735_151_561_691_040_5, 11.120_411_065_682_724, 0.0),
            Vec3::new(15.631_946_339_205_633, -12.459_648_916_594_954, 0.0),
            Vec3::new(-15.848_934_093_455_377, -0.738_900_132_597_734_7, 0.0),
        ];
        let [conic, image] =
            [points, points.map(|p| Vec3::new(2.0 * axis - p.x, p.y, 0.0))].map(|[start, apex, end]| {
                Curve::Nurbs(
                    NurbsCurve::conic(start, apex, end, RHO / (1.0 - RHO))
                        .expect("regular")
                        .into(),
                )
            });
        for (a, b) in [(&conic, &image), (&image, &conic)] {
            let found = meetings(a, (0.0, 1.0), b, (0.0, 1.0));
            assert_the_same(&found, &meetings_of_pieces(a, (0.0, 1.0), b, (0.0, 1.0)), "the image");
            assert_eq!(found.len(), 4, "{found:?}");
            assert_eq!(
                found.iter().filter(|p| (p.x - axis).abs() <= TOL).count(),
                2,
                "{found:?}"
            );
        }
    }

    #[test]
    fn an_offset_stays_on_its_side_of_a_curve_that_turns_by_more_than_a_right_angle() {
        // Around a circle of radius 1 a place outside at 0° and one at 150° lie on the same side, a place inside on
        // the other, although the offsets outside point against each other.
        let at = |degrees: f64| {
            let (sine, cosine) = pm_numerics::sin_cos(degrees.to_radians());
            (Vec3::new(cosine, sine, 0.0), Vec3::new(-sine, cosine, 0.0))
        };
        let ((out, along), (far_out, far_along)) = (at(0.0), at(150.0));
        assert!(out.dot(far_out) < 0.0);
        assert!(carried(out, along, far_along).dist(far_out) < 1e-12);
        assert!(!is_opposite((out, along), (far_out, far_along)));
        assert!(is_opposite((out, along), (-far_out, far_along)));
        assert_eq!(carried(out, Vec3::ZERO, far_along), out, "no tangent to turn from");
    }

    #[test]
    fn a_curve_runs_along_its_chord_up_to_half_a_right_angle_and_without_a_detour() {
        let ends = [Vec3::ZERO, Vec3::X * 2.0];
        let slanted = |rise: f64| Vec3::new(1.0, rise, 0.0);
        assert_eq!(bend(ends, [slanted(0.25), slanted(-0.5)], 2.0), Some(0.5));
        assert_eq!(bend(ends, [slanted(0.25), slanted(-1.5)], 2.0), None, "beyond 45°");
        assert_eq!(
            bend(ends, [slanted(0.0), slanted(0.0)], -2.0),
            None,
            "against the chord"
        );
        assert_eq!(
            bend(ends, [-slanted(0.0), -slanted(0.0)], -2.0),
            Some(0.0),
            "against its sense along the chord"
        );
        assert_eq!(
            bend(ends, [slanted(0.0), slanted(0.0)], 5.0),
            None,
            "a way of 5 for a chord of 2"
        );
        assert_eq!(
            bend(ends, [slanted(0.0), Vec3::ZERO], 2.0),
            None,
            "no direction at an end"
        );
        assert_eq!(bend([Vec3::X; 2], [Vec3::X; 2], 0.0), Some(0.0), "no way at all");
        assert_eq!(bend([Vec3::X; 2], [Vec3::X; 2], 1.0), None, "a loop back to its start");
    }

    #[test]
    fn a_gap_sees_what_its_feet_run_over_and_what_those_of_its_neighbours_do() {
        let gap = |range: (f64, f64), feet: (f64, f64), feet_run: bool| Gap {
            range,
            ends: [Vec3::X * range.0, Vec3::X * range.1],
            feet,
            bend: Some(0.0),
            feet_run,
        };
        let gaps = Gaps {
            list: vec![
                gap((0.0, 1.0), (0.0, 1.0), true),
                gap((1.0, 2.0), (1.0, 2.0), true),
                // The foot jumps to another branch.
                gap((2.0, 3.0), (2.0, 9.0), false),
                gap((4.0, 5.0), (9.5, 9.0), true),
            ],
        };
        let sees = |i: usize, other: (f64, f64)| gaps.sees(i, &gap(other, (0.0, 0.0), true), TOL);
        assert!(sees(0, (0.5, 0.7)) && sees(3, (9.2, 9.4)));
        assert!(sees(0, (1.5, 1.7)), "seen by the gap after it");
        assert!(!sees(0, (3.0, 4.0)), "a part no foot comes to");
        assert!(
            !sees(2, (2.1, 2.2)) && !sees(2, (1.5, 1.7)),
            "feet that jump see nothing"
        );
        assert!(!sees(3, (2.5, 2.7)), "the gap before it does not meet it");
        // A gap that starts beside the last foot, at a speed of 1.
        assert!(sees(3, (9.5 + 0.4 * TOL, 9.7)), "within the tolerance");
        assert!(!sees(3, (9.5 + 2.0 * TOL, 9.7)), "beyond it");
    }

    #[test]
    fn where_the_sides_change_far_from_the_other_curve_one_place_tells_that_they_do_not_meet() {
        // Two lines in space at an angle of 30°, `apart` from each other at their nearest places, in the middle of the
        // gap: from there on the offset turns to the other side of the one across.
        let a = Curve::Line(Line::new(Vec3::ZERO, Vec3::X));
        for (apart, searched, met) in [(25.0, false, false), (4.0, true, false), (0.0, true, true)] {
            let along = Vec3::new(sqrt(0.75), 0.5, 0.0);
            let b = PreparedCurve::new(&Curve::Line(Line::new(Vec3::Z * apart, along)), -500.0, 500.0);
            let places = std::cell::Cell::new(0);
            let separation = |t: f64| {
                places.set(places.get() + 1);
                separation(&a, &b, t)
            };
            let passings = Passings {
                a: &a,
                separation: &separation,
                tol: TOL,
            };
            // Off the middle, where a search would come upon the place at once.
            let [lo, hi] = [-60.0, 65.0].map(|t| (t, separation(t)));
            assert!(is_opposite(
                (lo.1.offset, lo.1.tangents[1]),
                (hi.1.offset, hi.1.tangents[1])
            ));
            places.set(0);
            let mut found = Vec::new();
            passings.between(lo, hi, &mut found).expect("numbers");
            assert_eq!(!found.is_empty(), searched, "{apart} apart");
            assert_eq!(places.get() == 1, !searched, "{apart} apart: {} places", places.get());
            let is_met = found.iter().any(|(t, there)| t.abs() <= TOL && there.distance <= TOL);
            assert_eq!(is_met, met, "{apart} apart: {found:?}");
        }
    }

    #[test]
    fn a_curve_that_is_past_both_ends_before_it_lies_beside_the_other_one_tells_nothing() {
        // The upper part of a circle, whose ends point down and outwards, and a line that passes below it: it goes past
        // the end on the left before it leaves the one on the right.
        const OPENING: f64 = 0.2;
        let circle = Circle::new(Frame::WORLD, 1.0);
        let arc = PreparedCurve::new(&Curve::Circle(circle), OPENING, PI - OPENING);
        let line = Curve::Line(Line::new(Vec3::new(3.0, -0.5, 0.0), -Vec3::X));
        let separation = |t: f64| separation(&line, &arc, t);
        let passings = Passings {
            a: &line,
            separation: &separation,
            tol: TOL,
        };
        let mut found = Vec::new();
        let [lo, hi] = [0.0, 6.0].map(|t| (t, separation(t)));
        assert!(!passings.between(lo, hi, &mut found).expect("numbers"));
        assert!(found.is_empty(), "{found:?}");
    }

    #[test]
    fn curves_that_meet_at_a_common_end_are_not_searched_there_again_and_again() {
        // A curve and its image over a line through its end, at which they meet at a right angle. The scans have
        // several values within the tolerance of that end, as it is wider than the way between two of them.
        const WIDE: f64 = 2e-5;
        // Some times the 14 of the scans of both curves, and far below those of one round of scans of gaps.
        const MANY: u64 = 100;
        let points = [(0.0, 0.0), (10.0, 4.0), (20.0, 5.0), (30.0, 0.0)].map(|(x, y)| Vec3::new(x, y, 0.0));
        let image = points.map(|p| Vec3::new(p.y + 30.0, p.x - 30.0, 0.0));
        let through = |points: &[Vec3]| {
            let nodes = [0.0, 11.0, 21.0, 32.0];
            Curve::Nurbs(
                NurbsCurve::interpolating(&nodes, points, CubicEnds::Open([None, None]))
                    .expect("four places apart")
                    .into(),
            )
        };
        let (a, b) = (through(&points), through(&image));
        for beyond in [0.0, 0.1 * WIDE, 0.3 * WIDE] {
            let range = (0.0, 32.0 - beyond);
            let (met, record) = Trace::record(TraceLevel::Spans, "Test".to_string(), monotonic_clock, || {
                a.intersect_curve_in_plane(&b, range, range, WIDE, Vec3::Z)
            });
            let met = met.expect("converges");
            assert_eq!(met.points.len(), 1, "{beyond}: {:?}", met.points);
            let projections = record.expect("recorded").counters.get(Counter::Projections);
            assert!(projections < MANY, "{beyond}: {projections} projections");
        }
    }
}
