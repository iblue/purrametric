//! How far two blends reach beyond the Vertex at which both their chains end, for their mitre to begin there.

use super::*;

/// How much longer the way beyond the Vertex becomes with each search for the place where a mitre begins
/// ([`crossing_beyond`]): twice as long. The first search covers what the sheets reach anyway, and a way that is found
/// is at most twice as long as it has to be.
const SEARCH_GROWTH: f64 = 2.0;

/// The end of a chain whose blend meets that of another chain in a mitre at the Vertex there.
///
/// Invariant: `blend` is the blend of `edge`, whose chain ends at its end `end`, at a Vertex; `width` is that of the
/// widest strip there. Established by the caller of [`crossing_beyond`].
#[derive(Clone, Copy)]
pub(super) struct MitredEnd<'a> {
    pub(super) edge: EdgeRef<'a>,
    /// 0 at t0, 1 at t1.
    pub(super) end: usize,
    pub(super) blend: &'a EdgeBlended,
    pub(super) width: f64,
}

/// A contact curve about the end of a chain.
struct ContactAbout {
    curve: ContactCurve,
    range: (f64, f64),
    /// Whether it reaches past the end as far as it was asked to, and not only as far as the blend or the free part of a
    /// closed Edge.
    whole: bool,
}

impl MitredEnd<'_> {
    /// The parameter of the Edge at the end, and the sign of its change on the way out of the chain.
    fn outwards(&self) -> (f64, f64) {
        if self.end == 0 {
            (self.edge.t0(), -1.0)
        } else {
            (self.edge.t1(), 1.0)
        }
    }

    /// The contact point of `side` at the end, and the direction in which the Edge leaves the chain there. None where
    /// the blend has no cross section there or the Edge no direction.
    fn leaves(&self, side: SupportSide) -> Option<(Vec3, Vec3)> {
        let (t, inwards) = self.edge.leaving_end(self.end == 1);
        Some((self.blend.blended.contact_at(side, t).ok()?, -inwards.normalized()?))
    }

    /// The contact curve of `side` from `back` before the end to `beyond` past it, both as lengths along it. Before the
    /// end it stops at the other end of the Edge, past it at the far side of the free part of a closed one and where the
    /// blend has no cross sections any more. None where the side has no contact curve or no curve can be fitted.
    ///
    /// # Cost
    /// The blend over that range, and the fit of one contact curve.
    fn contact(&self, side: SupportSide, (back, beyond): (f64, f64)) -> Option<ContactAbout> {
        let (curve, (t, sign)) = (self.edge.curve(), self.outwards());
        let (t0, t1) = (self.edge.t0(), self.edge.t1());
        let blended = &self.blend.blended;
        if self.blend.apex.is_some_and(|a| a.side == side) || blended.touch(side).and_then(Touch::point).is_some() {
            return None;
        }
        let free = curve.period().map_or(f64::INFINITY, |period| rest_of_period(t0, t1, period));
        let past = contact_reach(blended, curve, t, sign, beyond);
        let within_period = compare_exact(
            past,
            free,
            "a way past the end against the free part of a closed curve: at a tie both ends are the same",
        ) != Ordering::Greater;
        let (lo, hi) = self.blend.holds(self.edge);
        let before = curve.parameter_reach(t, back);
        let past = if within_period { past } else { free };
        let held = |u: f64| clamp_exact(u, lo, hi, "a place before the end, held on the part of the Edge the blend holds");
        let range = if self.end == 0 {
            (t - past, held(t + before))
        } else {
            (held(t - before), t + past)
        };
        let window = sheet_window(curve, (t0, t1), range, self.width);
        let blended = blended.extended(window.0, window.1);
        let limits = blended.ends_within(range);
        let whole = within_period && limits[self.end].is_none();
        let range = (
            limits[0].map_or(range.0, |(_, u)| u),
            limits[1].map_or(range.1, |(_, u)| u),
        );
        Some(ContactAbout {
            curve: blended.contact(side, range.0, range.1).ok()?,
            range,
            whole,
        })
    }
}

/// How far before the Vertex the crossing of the two contact curves is sought on each of them, as a length, told by the
/// lines along which their contact points leave it: from one width before the place where the lines cross. None where
/// they cross before the Vertex on both, which needs no length beyond it, and where they go on along each other and
/// cross nowhere: the chains continue each other there.
///
/// # Cost
/// O(1).
fn sought_from([(p, along), (q, other)]: [(Vec3, Vec3); 2], width: f64) -> Option<[f64; 2]> {
    if along.is_parallel_within(other, width, LINEAR_RESOLUTION) {
        // Two Edges that leave the Vertex along each other, the outline turns back on itself: the contact curves cross
        // where the Edges bend apart, if they do.
        return along.is_same_direction_within(other, width, LINEAR_RESOLUTION).then_some([width; 2]);
    }
    let (s, t) = Vec3::nearest_on_lines(p, along, q, other);
    let beyond = [s, t].map(|way| classify(way, LINEAR_RESOLUTION));
    beyond.contains(&Comparison::Greater).then(|| {
        [s, t].map(|way| larger_exact(width - way, 0.0, "a way back from the Vertex, none where the search begins there"))
    })
}

/// How far beyond the Vertex, in the parameter of its Edge, each of two blends reaches the place where their contact
/// curves cross on a support they share: there their mitre begins, and both sheets have to reach it. Zero for an Edge on
/// which it lies before the Vertex. None where that is so on both, where they share no support, and where the contact
/// curves cross nowhere up to `longest` beyond the Vertex.
///
/// Where the outline of the support turns back at the Vertex (the tip of a notch, the neck between two columns that run
/// into each other), each contact curve goes on past the Vertex, inside the support, and they cross beyond it on both
/// Edges: w · tan(τ / 2) beyond it for two straight Edges whose outline turns by τ and two strips of the width w, 2.1
/// widths at a notch that opens by 50°, 5.7 at one that opens by 20°. On Edges that bend towards the inside of the
/// support it lies farther still. No tangent plane at the Vertex tells it, so both contact curves are followed: over
/// `first` beyond the Vertex, then over a way that grows by [`SEARCH_GROWTH`], up to `longest`.
///
/// # Parameters
/// - `first`, `longest`: lengths beyond the Vertex, the second asked for only where the first does not suffice.
///
/// # Cost
/// O(1) where the contact curves cross before the Vertex. Otherwise per search the fits of two contact curves and one
/// intersection of them, a search more for every doubling of `first` until the way is long enough.
pub(super) fn crossing_beyond(
    ends: [MitredEnd<'_>; 2],
    first: f64,
    longest: impl Fn() -> f64,
) -> Option<[f64; 2]> {
    let [a, b] = ends;
    const SIDES: [SupportSide; 2] = [SupportSide::Left, SupportSide::Right];
    let mut found: Option<[f64; 2]> = None;
    for (i, j) in [(0, 0), (0, 1), (1, 0), (1, 1)] {
        if a.blend.supports[i] != b.blend.supports[j] {
            continue;
        }
        let (Some(from_a), Some(from_b)) = (a.leaves(SIDES[i]), b.leaves(SIDES[j])) else {
            continue;
        };
        let Some(back) = sought_from([from_a, from_b], larger_exact(a.width, b.width, "the wider strip")) else {
            continue;
        };
        let mut length = first;
        let reached = loop {
            let (Some(on_a), Some(on_b)) = (
                a.contact(SIDES[i], (back[0], length)),
                b.contact(SIDES[j], (back[1], length)),
            ) else {
                break None;
            };
            let tol = larger_tolerance(on_a.curve.tolerance(), on_b.curve.tolerance());
            let (r, s) = (on_a.range, on_b.range);
            let Ok(met) = on_a.curve.curve.intersect_curve(&on_b.curve.curve, r.0, r.1, s.0, s.1, tol) else {
                break None;
            };
            let past = |end: &MitredEnd<'_>, u: f64| {
                let (t, sign) = end.outwards();
                (u - t) * sign
            };
            let nearest = met.points.iter().min_by(|p, q| {
                compare_exact(
                    past(&a, p.t),
                    past(&a, q.t),
                    "crossings along one contact curve, the first of which begins the mitre; at a tie they are one place",
                )
            });
            if let Some(p) = nearest {
                break Some([past(&a, p.t), past(&b, p.s)]);
            }
            let goes_on = (on_a.whole || on_b.whole)
                && compare_exact(
                    length,
                    longest(),
                    "a length searched against the longest there is: at a tie nothing is left to search",
                ) == Ordering::Less;
            if !goes_on {
                break None;
            }
            length *= SEARCH_GROWTH;
        };
        if let Some(reached) = reached {
            let so_far = found.unwrap_or_default();
            found = Some([0, 1].map(|n| {
                larger_exact(
                    so_far[n],
                    reached[n],
                    "ways beyond the Vertex, the longest of which the sheet needs, none for a place before it; a tie \
                     changes nothing",
                )
            }));
        }
    }
    found
}
