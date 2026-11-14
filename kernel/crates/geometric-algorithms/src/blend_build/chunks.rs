//! The fit of the cross sections of a blend in chunks: the march through the breaks of the edge, the quintic fit
//! refined where a span deviates, the core over [t0, t1] and the chunks beyond it, each joined C2 to the one before.

use std::cell::RefCell;
use std::cmp::Ordering;
use std::collections::BTreeMap;
use std::sync::Arc;

use pm_geometry::{
    BlendStart, BlendSupport, DRAWN_CHORDS, DRAWN_STATIONS, DomainLimit, Join, Pieces, Place, Progress, SectionFit,
    SectionPoint, SectionSolution, SplineEnds,
};
use pm_numerics::{
    Comparison, Placement, SolveError, TracedPolyline, VectorSpace, compare_exact, compare_parameters, larger_exact,
    largest_exact, part_bounds, same_parameter, smaller_exact, total_order_key,
};
use pm_trace::{Counter, Module, Tagged, Trace, TraceValue};

use super::Build;
use super::system::BLEND_MARCH_HALVINGS;

/// A fit of the cross sections of a blend surface over a range of u, the parts of a [`SectionFit`] that the fit
/// gives: the spline with its winding, its largest deviation and that of the contact points it carries, per side.
struct Fitted {
    spline: Pieces<SectionPoint>,
    winding: SectionPoint,
    error: f64,
    contact_error: [f64; 2],
}

/// The solution of `known` (keyed by [`total_order_key`] of their parameter) nearest to u; of several equally near the
/// one whose parameter has the smallest bits, the first a walk over all of them by the bits of their parameter meets.
/// Found from the neighbours of u in the map and those beside them at the same distance, not by that walk.
///
/// Decision: a fit asks for an exact cross section at every sample, marched from the nearest one known; the walk over
/// all known ones made the fit quadratic in its samples, a sixth of the time of a round on a revolved part.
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
            "distances computed the same way as the least: the same bits are the same distance",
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

impl Build<'_> {
    /// The solutions at `breaks` marched from `start` towards the other end, each from the one before over one span,
    /// up to the first break without a cross section that counts ([`Self::section_end`]), which is returned with them
    /// with the reason; `start` comes first.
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
    ) -> (Vec<SectionSolution>, Option<(f64, DomainLimit)>) {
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
            match self.march(&before, b, 0).map(|s| (self.section_end(&s), s)) {
                Ok((None, s)) => marched.push(s),
                Ok((Some(why), _)) => return (marched, Some((b, why))),
                Err(_) => return (marched, Some((b, DomainLimit::NoSection))),
            }
        }
        (marched, None)
    }

    /// The solutions at `breaks` marched from `start`, which lies between two of them, towards both ends
    /// ([`Self::march_breaks`]); `start` comes first, and a march that stops ends the list.
    ///
    /// # Cost
    /// A march and a cross section per break.
    fn march_both_ways(
        &self,
        breaks: &[f64],
        start: SectionSolution,
    ) -> (Vec<SectionSolution>, Option<(f64, DomainLimit)>) {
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
    /// is solved again. The places are dyadic fractions of the spans of the edge ([`Place`]), so that an exact cross
    /// section of one round serves every later one. Every exact cross section is marched from the nearest one known, in
    /// the deterministic order of the fit; the solutions `marched` through the breaks ([`Self::march_breaks`]) are
    /// known from the start, so that no march goes further than to the nearest break.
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
    /// Decision: interpolation with exact derivatives instead of least squares. The least squares takes
    /// [`FIT_SAMPLES_PER_SPAN`] exact cross sections per span and measures at as many more, each a Newton solve of four
    /// unknowns; the interpolation takes one per node and one per check, and its quintic spans are about twice as long
    /// for the same accuracy. The derivatives by u come in closed form from the implicit function theorem, the second
    /// order of the system for the motion of the frame ([`Self::accelerations`]), not from differences, whose step
    /// decides the accuracy. Rejected: Hermite pieces from the value and the first two derivatives at every node, which
    /// needs the second derivatives of X and Y and so the third of the centre of the ball; the cubic spline through the
    /// points alone, which needs about 1.7 times the exact cross sections.
    ///
    /// Deviation: the radius of a linear course has a kink at each inner sample, where r′ jumps and with it the offset
    /// c = −r·r′ / |M′| of the circle: the cross section itself jumps there, which no fit holds, and a range with such
    /// a sample does not converge and ends before it (the same as for the least squares before). Within a piece of the
    /// course r″ follows from the speed of the edge alone ([`Self::radius`]), and the samples at the ends of [t0, t1]
    /// are ends of the chunks.
    ///
    /// # Preconditions
    /// `marched` are solutions within [lo, hi], the first at lo or hi, each marched from the one before over at most a
    /// span (a march through breaks); for a closed fit through all breaks of [lo, hi], from lo.
    ///
    /// Addition: the end where the refinement stalls. A span whose deviation (the largest of the circle and the contact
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
                    let nearest = nearest_solution(&known.borrow(), u);
                    let s = self.march(&nearest, u, 0)?;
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
            }
            if bad.iter().all(|&b| !b) {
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
            values.push(if circle.chord {
                Tagged::value("ball", TracedPolyline::new(vec![circle.at(v0), circle.at(v1)]))
            } else {
                Tagged::value("ball", TracedPolyline::arc(p.centre, p.x, p.y, (v0, v1), DRAWN_CHORDS))
            });
        }
        values
    }

    /// Per side the largest distance of the contact point that the fitted point `p` carries
    /// ([`BlendDefinition::carried_contact`](pm_geometry::BlendDefinition::carried_contact)) from the exact one of the
    /// solution `s`, on the support and on the blend; ∞ on a support by a curve where `p` carries a place outside the
    /// window of a search from the exact one ([`pm_geometry::CurveSupport::window`]).
    ///
    /// Addition: a place outside the window. A fit not yet refined can carry a place on a support by a curve far off
    /// the exact one, beyond where the curve ends: on the round of bug report 2026-11-09-211754 the spline of a span
    /// over [4.29, 4.64] between the rates 22.5 and 213 of s at its ends carried s = −218.7 at its middle, where the
    /// exact s was −85.5 and the continuation of the curve ended with a loop at −109.5. The curve has no point there,
    /// and its evaluation aborted. The support is evaluated within the window of a search from the exact place, which
    /// reaches a stride (the length of the range of the blend along the curve) beyond it or to where the curve ends; a
    /// place outside lies farther than that from the exact one along the curve or beyond its end, and its deviation is
    /// ∞, which no accuracy meets: the span is halved like every span that misses it (the circle of that span deviated
    /// by 176 as well). A converged fit that carries such a place at a known cross section has the contact error ∞
    /// ([`Self::contact_error`]), so that its contact curves are not taken from the places it carries. Rejected:
    /// holding the place in the window, which measures a point the fit does not carry; asking the curve whether it goes
    /// on to the place, which beyond the data builds its continuation up to wherever an unrefined fit puts it.
    ///
    /// # Cost
    /// Per side an evaluation of the support and an arc tangent; on a support by a curve its window about the exact
    /// place, built by the search for it.
    pub(crate) fn contact_deviation(&self, p: &SectionPoint, s: &SectionSolution) -> [f64; 2] {
        std::array::from_fn(|side| {
            if let BlendSupport::Curve(curve) = self.definition.support_at(side) {
                let carried = if side == 0 { p.left } else { p.right };
                if curve.window(s.x[2 * side]).holds(carried.x) != Placement::Within {
                    return f64::INFINITY;
                }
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
            BlendStart::RunOuts(r) => r.start.0,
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
                    "{} cross sections through the spans of the edge, stopped {stop:?}",
                    marched.len()
                ),
                values,
            )
        });
        if let Some((bad, _)) = stop {
            let good = marched[marched.len() - 1];
            return Err(self.last_section(good.u, bad, good).0.map_or(good.u, |(t, _)| t));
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
    /// counts ([`Self::section_end`]), by bisection over [`BLEND_MARCH_HALVINGS`] levels, with its solution, empty if
    /// there is none beyond `from`; and why the range ends after it, the reason at the nearest place found without.
    fn last_section(
        &self,
        from: f64,
        to: f64,
        start: SectionSolution,
    ) -> (Option<(f64, SectionSolution)>, DomainLimit) {
        let end = |u: f64, from: &SectionSolution| match self.march(from, u, 0) {
            Ok(s) => self.section_end(&s).map_or(Ok(s), Err),
            Err(_) => Err(DomainLimit::NoSection),
        };
        let mut good = (from, start);
        let mut bad = match end(to, &start) {
            Ok(s) => return (Some((to, s)), DomainLimit::NoSection),
            Err(why) => (to, why),
        };
        for _ in 0..BLEND_MARCH_HALVINGS {
            let middle = (good.0 + bad.0) / 2.0;
            match end(middle, &good.1) {
                Ok(s) => good = (middle, s),
                Err(why) => bad = (middle, why),
            }
        }
        let moved =
            compare_exact(good.0, from, "the start as kept, or a middle the bisection moved it to") != Ordering::Equal;
        (moved.then_some(good), bad.1)
    }

    /// The chunk beyond the end of `previous` towards growing u (`ahead`) or before it, from that end, `inner`, up to
    /// `outer`, joined C2 to `previous` at `inner`; empty where the range ends at `inner`. The chunk ends early where
    /// the edge ends (with its limit), where the cross sections end ([`DomainLimit::NoSection`]) or leave the model
    /// space ([`DomainLimit::ModelExtent`], see [`Self::section_end`]), before an end at which its fit fails
    /// ([`DomainLimit::Singular`], see [`Self::shortened`]), and on a periodic edge where the blend has gone once
    /// around from the other end of [t0, t1] ([`DomainLimit::Loop`]); its limit says which.
    ///
    /// Addition: the end after a period. The ball on a periodic edge comes back to its cross section at the start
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
        if let Some((bad, _)) = stop {
            // The cross sections end in the span before `bad`: the chunk ends at the last of them.
            let good = marched[marched.len() - 1];
            let (last, why) = self.last_section(good.u, bad, good);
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
    /// Addition: the end where the fit fails. A fit can fail even where there are cross sections: where the ball runs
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
            let Ok(at_end) = self.march(&last, end, 0) else {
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
