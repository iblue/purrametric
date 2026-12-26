//! The point of a blend surface nearest to a point over a region of its parameters ([`BlendSurface::nearest`]).
//!
//! The line of constant u is a circle ([`SectionCircle`]), whose point nearest to p over the range of v is closed
//! ([`SectionCircle::nearest_in`]). What is left is the distance f(u) from the arc at u, a function of one variable,
//! searched over the spans of the fit in u with bounds that leave out every span which cannot hold a nearer point, and
//! refined by Newton on its derivative g(u) = (S − p) · S_u at the nearest place of the arc, bracketed by a change of
//! sign of g. Where the place is free (not an end of the range of v), (S − p) · S_v vanishes there for a circle, so
//! g is the derivative of ½·f² and its root a foot; the fit has x and y perpendicular and of the same length only
//! within its accuracy, so the best candidate is refined once more by Newton in (u, v) on the surface itself. Where
//! the point lies on the axis of the circle at u, every place of the arc is nearest and f has a kink there: the slopes
//! from both sides are the extremes of g over the arc.

use std::cmp::Ordering;
use std::f64::consts::TAU;

use pm_numerics::{
    Box2, Box3, BoxTree, Comparison, Range, Roots, TrigPolynomial, UpperBound, Vec2, Vec3, clamp_exact, classify,
    compare_exact, larger_exact, largest_exact, smaller_exact, smallest_exact,
};

use super::{
    ARC_POINTS, BlendSurface, CHORD_PLACE_REACH, SectionCircle, SectionFit, SectionPoint, SectionProfile, SectionShape,
    section_derivatives,
};
use crate::bernstein::derivative_coefficient_ranges;
use crate::eval::SurfaceEval;
use crate::periodic::representative_in;
use crate::pieces::PIECE_POINTS;
use crate::surface::foot;
use crate::wave::Wave;

/// How often a span of the fit of a blend surface is halved at most in the search for the nearest point
/// ([`BlendSurface::nearest`]) while its bound does not leave it out and no change of sign of the slope of the
/// distance brackets a minimum in it: three times, down to parts an eighth of a span wide, the spacing of the start
/// values with which the projections of the geometric algorithms sample a span of any surface (eight per span).
///
/// A minimum of the distance whose basin lies between two maxima within such a part shows no change of sign at the
/// ends of the part and is not found: the assumption of that sampling, that a basin is wider than the spacing, made
/// here only where the bounds do not exclude the part. Depends on that spacing.
pub const BLEND_FOOT_HALVINGS: usize = 3;

/// The spans of a chunk of the fit of a blend surface (the parts of its pieces, [`crate::pieces::Pieces::spans`]) with
/// what the search for the nearest point needs of each, in the space of the definition and in the parameter of the
/// chunk, and a tree of their boxes to visit them nearest to a point first.
///
/// Invariant: `spans` ascend in u, share their ends and cover the range of the spline of the chunk; `boxes` holds the
/// box of the surface over each span and every v, at its index, and `tree` is built over `boxes`; `centre_points`
/// holds the Bézier points of the centres M over each span, at its index, `centre_rounding` a bound of their distance
/// from those of the datum ([`centre_rounding_of`]), and `centre_tree` is built over the boxes of the centres of the
/// spans ([`BlendSurface::spine_foot`]). Established by
/// [`SpanIndex::new`]; it depends only on the chunk, as the cache that holds it needs.
///
/// # Cost
/// Per span 104 bytes, its box (48 bytes) twice, in `boxes` and in the tree, which adds about two nodes of 64 bytes
/// per leaf of boxes, the 144 bytes of the Bézier points of its centres and their box in a second tree; eight
/// allocations.
#[derive(Debug)]
pub(super) struct SpanIndex {
    pub(super) spans: Vec<SpanBound>,
    boxes: Vec<Box3>,
    pub(super) tree: BoxTree,
    pub(super) centre_points: Vec<[Vec3; PIECE_POINTS]>,
    pub(super) centre_rounding: Vec<UpperBound>,
    pub(super) centre_tree: BoxTree,
}

/// A span of the fit with its bounds: [lo, hi] in the parameter of the chunk, a bound of the speed |S_u| over the span
/// and every v, the circle at its middle, the slab that holds the surface over the span: the range `along` of its
/// points along the unit `axis` of the middle circle (every range where the circle has no axis), and the box of the
/// centres of its circles.
#[derive(Clone, Copy, Debug)]
pub(super) struct SpanBound {
    pub(super) lo: f64,
    pub(super) hi: f64,
    speed: f64,
    middle: SectionCircle,
    axis: Vec3,
    along: Range,
    pub(super) centres: Box3,
}

impl SpanIndex {
    /// The spans of `fit` with their bounds, for the cross sections of the profile `profile`. A span lies in the convex
    /// hull of the Bézier points of the fit over it: on a circle the cross section of each a circle about its centre
    /// (an ellipse for its x and y), so its box is the union of the boxes of those circles
    /// ([`SectionPoint::circle_box`]); on a chord and a conic the hull of the patch of the span over the range of the
    /// profile, so its box is that of their control points. S_u = M′ + a(v) · X′ + b(v) · Y′ is a convex combination of
    /// the differences of the Bézier points times degree / width, so |S_u| ≤ that times the largest |ΔM| + reach ·
    /// [`SectionPoint::largest_radius`] of ΔX, ΔY ([`crate::bernstein::Segment::derivative_bound`] in that seminorm),
    /// reach the bound of √(a² + b²) over the range of the profile ([`SectionProfile::reaches`], 1 on a circle; on a
    /// chord |a| ≤ [`CHORD_PLACE_REACH`] times |ΔX|), for every v. Along the axis of the middle circle each of those
    /// circles reaches its centre ± the amplitude of its x and y along the axis ([`Wave::amplitude`]), so the surface
    /// lies in the slab of their union: thin where the circles of the span stand across the axis as the cross sections
    /// do, its width the length of the span along the spine and the tilt of the circles; a chord and a conic have no
    /// slab. The centres M of the span lie in the box of the centres of those points, which are the Bézier points of
    /// the centres.
    ///
    /// # Cost
    /// Per span a cut of its piece to it, a box and a slab of six circles (or the control points of a patch), a bound
    /// of the speed and an evaluation of the fit; the tree O(n log n).
    pub(super) fn new(fit: &SectionFit, profile: SectionProfile) -> SpanIndex {
        let (lo, hi) = fit.spline.range();
        let ends = fit.spline.spans(lo, hi);
        let mut spans = Vec::with_capacity(ends.len() - 1);
        let mut boxes = Vec::with_capacity(ends.len() - 1);
        let mut centre_points = Vec::with_capacity(ends.len() - 1);
        let mut centre_rounding = Vec::with_capacity(ends.len() - 1);
        // The pieces of a profile with a range over the whole of it, whose patches bound a span over every v, and the
        // bound of √(a² + b²) over every v by which the axes enter the speed (|a| on a chord).
        let pieces = profile
            .place_range()
            .map(|(lo, hi)| profile.pieces(lo, hi))
            .unwrap_or_default();
        let reach = match profile {
            SectionProfile::Circle => 1.0,
            SectionProfile::Chord => CHORD_PLACE_REACH,
            SectionProfile::Conic { .. } => profile
                .place_range()
                .map_or(f64::INFINITY, |(lo, hi)| profile.reaches(Range::new(lo, hi))[0].value()),
        };
        for w in ends.windows(2) {
            let segment = fit.spline.segment_over(w[0], w[1]);
            let mut centres = [Vec3::ZERO; PIECE_POINTS];
            for (slot, p) in centres.iter_mut().zip(segment.hull()) {
                *slot = p.centre;
            }
            centre_rounding.push(centre_rounding_of(fit, &centres, (w[0], w[1])));
            centre_points.push(centres);
            boxes.push(segment.hull().fold(Box3::empty(), |b, p| match profile {
                SectionProfile::Circle => b.union(&p.circle_box()),
                SectionProfile::Chord | SectionProfile::Conic { .. } => pieces.iter().fold(b, |b, piece| {
                    (0..ARC_POINTS).fold(b, |b, k| {
                        let point = piece.numerator((p.centre, p.x, p.y), k) * (1.0 / piece.weights[k]);
                        b.union(&Box3::from_point(point))
                    })
                }),
            }));
            let middle = fit.spline.eval((w[0] + w[1]) / 2.0);
            let (axis, along) = match middle.x.cross(middle.y).normalized().filter(|_| profile.is_circle()) {
                Some(axis) => {
                    let along = segment.hull().map(|p| {
                        let wave = Wave::new(p.centre.dot(axis), p.x.dot(axis), p.y.dot(axis));
                        Range::new(wave.center() - wave.amplitude(), wave.center() + wave.amplitude())
                    });
                    let along = along
                        .reduce(Range::union)
                        .expect("a piece of the fit has its Bézier points");
                    (axis, along)
                }
                None => (Vec3::Z, Range::ALL),
            };
            spans.push(SpanBound {
                lo: w[0],
                hi: w[1],
                speed: segment.derivative_bound(|d: SectionPoint| {
                    d.centre.length()
                        + reach
                            * if profile.reads_y() {
                                d.largest_radius()
                            } else {
                                d.x.length()
                            }
                }),
                middle: SectionCircle {
                    centre: middle.centre,
                    x: middle.x,
                    y: middle.y,
                    profile,
                },
                axis,
                along,
                centres: segment
                    .hull()
                    .fold(Box3::empty(), |b, p| b.union(&Box3::from_point(p.centre))),
            });
        }
        SpanIndex {
            tree: BoxTree::new(boxes.clone()),
            centre_tree: BoxTree::new(spans.iter().map(|s| s.centres).collect()),
            spans,
            boxes,
            centre_points,
            centre_rounding,
        }
    }
}

/// A bound of the distance of the Bézier points `centres` of the centres M over the span `span` of the fit, as computed,
/// from those of the datum: the piece of the fit that holds the span as ranges that hold its exact Bézier points
/// ([`crate::pieces::Pieces::bezier_ranges`]), cut to the span on ranges rounded outward
/// ([`derivative_coefficient_ranges`]), which hold the exact Bézier points of the centres over the span (over a range
/// that holds it, the ends of its fractions rounded outward); the largest length of the reach of those ranges from
/// the points. For the bounds of the rounding of the search of the foot ([`BlendSurface::spine_foot`]).
///
/// # Cost
/// A conversion of the piece to Bézier points with the sums of their magnitudes and a cut on midpoints, no allocation.
pub(super) fn centre_rounding_of(fit: &SectionFit, centres: &[Vec3; PIECE_POINTS], span: (f64, f64)) -> UpperBound {
    let piece = fit.piece_ranges((span.0 + span.1) / 2.0);
    let ranges: [[Range; 3]; PIECE_POINTS] = piece.points.map(|p| [p[0], p[1], p[2]]);
    let mut rounding = UpperBound::ZERO;
    derivative_coefficient_ranges::<3, 1>(&ranges, piece.range, span, |_, cut| {
        for (point, range) in centres.iter().zip(cut) {
            rounding = rounding.larger(reach_length(range, *point));
        }
    });
    rounding
}

/// The length of the largest offset from `point` to a point of the box `ranges`, rounded up.
pub(super) fn reach_length(ranges: &[Range; 3], point: Vec3) -> UpperBound {
    let r = [
        ranges[0].reach_from(point.x),
        ranges[1].reach_from(point.y),
        ranges[2].reach_from(point.z),
    ];
    (r[0] * r[0] + r[1] * r[1] + r[2] * r[2]).root()
}

/// A place of the search: u, the nearest place v on the arc at u ([`SectionCircle::nearest_in`]) and whether it is
/// free, the distance from the point, the slopes of ½·f² from below u and from above it, and the speed |S_u|. Both
/// slopes are g = (S − p) · S_u at v where the nearest place is determined; where the point lies on the axis of the
/// circle, every place of the arc is nearest, f has a kink at u, and they are the largest and the least of g over the
/// arc ([`Search::slopes_over_the_arc`]).
#[derive(Clone, Copy, Debug)]
struct Station {
    u: f64,
    v: f64,
    free: bool,
    distance: f64,
    before: f64,
    after: f64,
    speed: f64,
}

/// A span cut to the range of u, [a, b], screened by [`Search::screen`]: the bound `speed` of |S_u| over it and the
/// bound `reach` of the distance over it from its middle circle, f(m) − speed · (b − a) / 2.
#[derive(Clone, Copy, Debug)]
struct Screened {
    a: f64,
    b: f64,
    speed: f64,
    reach: f64,
}

/// The search of [`BlendSurface::nearest`] for one point: the point in the world and in the space of the definition,
/// the region, the accuracy and the best candidate so far; for [`BlendSurface::within`] the distance `cap` the search
/// only decides against. The search runs in the space of the definition: the accuracy, the distance of the candidate
/// and the cap are lengths there.
struct Search<'b> {
    blend: &'b BlendSurface,
    p: Vec3,
    q: Vec3,
    region: Box2,
    accuracy: f64,
    best: Option<(Vec2, f64)>,
    cap: Option<f64>,
}

impl BlendSurface {
    /// The point of the surface over `region` nearest to `p`: ((u, v), distance).
    ///
    /// Closed in v: the line of constant u is a circle, whose point nearest to p over the range of v is the nearest
    /// place of the circle or, outside the range, the end of it nearer in angle. In u, first a screening: the spans of
    /// the fit over the range are taken by the distance of their boxes from p, nearest first, until a box lies farther
    /// than the best candidate; a span whose slab ([`SpanIndex::new`]) holds p farther off than the best is left out,
    /// each other one gives the candidate on its middle circle and the bound of its distance from there: f(u), the
    /// distance from the arc at u, changes at most by the bound L of the speed |S_u| over the span (a Lipschitz
    /// constant of f), so f ≥ f(m) − L · w / 2 over the span of width w about its middle m. Then the spans screened are
    /// decided in the order of their bounds, as long as the bound does not lie beyond the best: the stations at both
    /// ends give f ≥ (f(a) + f(b) − L · (b − a)) / 2 between them, and the slope g = (S − p) · S_u of ½·f²; where it
    /// rises from below zero to above, a minimum lies between, which Newton on g finds, safeguarded by bisection in
    /// that bracket ([`Roots::find_in`]); without a bracket the part is halved, at most [`BLEND_FOOT_HALVINGS`] times,
    /// and each half bounded and decided alike. The middles, the stations and the roots are candidates; the smallest
    /// distance wins, on equal distances the smallest (u, v). The best is refined by Newton in (u, v) on the surface
    /// ([`crate::Surface::foot`]) where its place on the arc is free, because the fit has its circle only within its
    /// accuracy. A bound counts as beyond the best only beyond the best plus `accuracy`, so that the rounding of a
    /// bound never leaves out a candidate that wins.
    ///
    /// A range of u without width (a cross curve) has the nearest point of its arc, refined on the surface. Where the
    /// range of u reaches beyond the fit (beyond the domain, which the precondition of a distance forbids, but which
    /// the evaluation clamps to the cross section at the end), the part beyond adds nothing nearer than that end.
    ///
    /// # Parameters
    /// - `p`: the point in the world.
    /// - `region`: the range of (u, v) the point is sought in.
    /// - `accuracy`: the distance along the surface to which a foot is refined, also the margin of the bounds; the
    ///   target of a projection.
    ///
    /// # Returns
    /// (u, v) in `region`, cut to the data of the fit ([`BlendSurface::data_range`]), and the distance of `p` from the
    /// surface there.
    ///
    /// # Preconditions
    /// `region` is finite and not empty and meets the data of the fit in u; `accuracy` > 0.
    ///
    /// # Cost
    /// The chunks over the range of u (an allocation) and a walk over the tree of the boxes of their spans (a queue
    /// each) until a box lies beyond the best candidate, typically the spans within about a radius of the point along
    /// the edge, and the list of the spans screened (an allocation and a sort); per span taken a scalar product for
    /// its slab and an arc tangent and a sine and cosine on its middle circle, and for the spans decided (usually one
    /// to four) two evaluations of the fit with its first derivatives at the ends, up to 2^K − 1 more for K =
    /// [`BLEND_FOOT_HALVINGS`], and a bracketed search of a few evaluations with second derivatives per root; one
    /// Newton in (u, v) for the best. The first search over a chunk builds its spans with their bounds
    /// ([`SpanIndex::new`]).
    pub fn nearest(&self, p: Vec3, region: Box2, accuracy: f64) -> (Vec2, f64) {
        assert!(
            region.is_finite() && !region.is_empty(),
            "the nearest point of a blend surface is sought in a finite region, got {region:?}"
        );
        assert!(
            compare_exact(accuracy, 0.0, "an accuracy as given, checked as the precondition") == Ordering::Greater,
            "the accuracy of the nearest point is positive, got {accuracy}"
        );
        // A chord and a conic end at the range of their profile: the bounds of their spans hold up to there.
        let mut search = Search {
            blend: self,
            p,
            q: self.placement.inverse().apply_point(p),
            region: self.held_region(region),
            accuracy: self.length_in_definition(accuracy),
            best: None,
            cap: None,
        };
        let at = search.run();
        (at, p.dist(self.eval(at.x, at.y)))
    }

    /// True if a point of the surface over `region` lies within `distance` of `p`: the decision of
    /// [`BlendSurface::nearest`] against a distance, by the same search, which leaves out every part whose bound lies
    /// beyond the distance and stops at the first candidate within it. A candidate is a point of the fit; where none
    /// lies within the distance, every part was bounded beyond it or searched to its minima as the nearest point is,
    /// and the best candidate is refined on the surface as there. So it agrees with the distance of
    /// [`BlendSurface::nearest`] against `distance` up to the `accuracy` of the foot, also where the refinement leaves
    /// the minimum the search found for a nearer one.
    ///
    /// # Preconditions
    /// As for [`BlendSurface::nearest`]; `distance` is not NaN.
    ///
    /// # Cost
    /// At most that of [`BlendSurface::nearest`]; where a candidate within the distance comes early, the spans up to
    /// it, without the refinement.
    pub fn within(&self, p: Vec3, region: Box2, distance: f64, accuracy: f64) -> bool {
        assert!(
            region.is_finite() && !region.is_empty(),
            "a blend surface is searched in a finite region, got {region:?}"
        );
        assert!(
            compare_exact(accuracy, 0.0, "an accuracy as given, checked as the precondition") == Ordering::Greater,
            "the accuracy of the search is positive, got {accuracy}"
        );
        assert!(!distance.is_nan(), "a distance to decide against is a number");
        let mut search = Search {
            blend: self,
            p,
            q: self.placement.inverse().apply_point(p),
            region: self.held_region(region),
            accuracy: self.length_in_definition(accuracy),
            best: None,
            cap: Some(self.length_in_definition(distance)),
        };
        search.scan();
        if search.best.is_none() {
            // A range of u without width at the end of the data, which no span meets but at its end.
            let (u0, u1) = (search.region.min.x, search.region.max.x);
            for u in [u0, u1] {
                search.point(u);
            }
        }
        if !search.reached() {
            search.refine_best();
        }
        search.reached()
    }

    /// `region` cut in u to the data of the fit ([`BlendSurface::held_at_ends`]), beyond which the surface has no
    /// points, and with the range of v of a chord and a conic held to the range of the profile, where the bounds of
    /// their spans hold.
    ///
    /// # Preconditions
    /// `region` meets the data of the fit in u.
    fn held_region(&self, region: Box2) -> Box2 {
        let region = self.held_at_ends(region);
        assert!(
            compare_exact(
                region.min.x,
                region.max.x,
                "the ends of a range cut to the data, as given"
            ) != Ordering::Greater,
            "the region of a search on a blend surface meets its data {:?}, got {region:?}",
            self.data_range()
        );
        let Some((lo, hi)) = self.profile().place_range() else {
            return region;
        };
        let held = |v: f64| {
            clamp_exact(
                v,
                lo,
                hi,
                "a place held to the fixed ends of a profile, whose ends are the bounds",
            )
        };
        Box2::new(
            Vec2::new(region.min.x, held(region.min.y)),
            Vec2::new(region.max.x, held(region.max.y)),
        )
    }
}

impl Search<'_> {
    /// The search over the spans of the chunks over the range of u (see [`BlendSurface::nearest`]): the place of the
    /// best candidate, refined on the surface.
    fn run(&mut self) -> Vec2 {
        let (u0, u1) = (self.region.min.x, self.region.max.x);
        self.scan();
        if self.best.is_none() {
            // A range of u without width at the end of the data, which no span meets but at its end.
            for u in [u0, u1] {
                self.point(u);
            }
        }
        self.refine_best();
        let (at, _) = self
            .best
            .expect("a finite range of u within the data meets a span of the fit or ends on one");
        at
    }

    /// The spans of the chunks over the range of u, screened nearest bound first and decided (see
    /// [`BlendSurface::nearest`]), until the bounds leave out the rest or a candidate reaches the cap
    /// ([`Search::reached`]).
    fn scan(&mut self) {
        let blend = self.blend;
        let (u0, u1) = (self.region.min.x, self.region.max.x);
        let search = self;
        let chunks = blend.chunks_over(u0, u1);
        let indices: Vec<&SpanIndex> = chunks
            .iter()
            .map(|(fit, _)| fit.spans.get_or_build(|| SpanIndex::new(fit, blend.profile())))
            .collect();
        let q = search.q;
        let mut walks: Vec<_> = indices
            .iter()
            .map(|&index| {
                index
                    .tree
                    .nearest_first(q)
                    .map(move |k| (index.boxes[k].distance_to(q), k))
                    .peekable()
            })
            .collect();
        let mut screened = Vec::new();
        loop {
            let next = (0..walks.len())
                .filter_map(|e| walks[e].peek().map(|&(reach, k)| (reach, e, k)))
                .min_by(|x, y| {
                    compare_exact(
                        x.0,
                        y.0,
                        "distances of boxes, merged exactly with the chunk and the span as the tie break",
                    )
                    .then(x.1.cmp(&y.1))
                    .then(x.2.cmp(&y.2))
                });
            let Some((reach, e, k)) = next else {
                break;
            };
            walks[e].next();
            if search.excludes(reach) {
                break;
            }
            screened.extend(search.screen(&indices[e].spans[k], chunks[e].1));
            if search.reached() {
                return;
            }
        }
        screened.sort_by(|x: &Screened, y: &Screened| {
            compare_exact(
                x.reach,
                y.reach,
                "bounds of spans, sorted exactly with the start of the span as the tie break",
            )
            .then(compare_exact(
                x.a,
                y.a,
                "starts of spans cut to the range, distinct for distinct spans",
            ))
        });
        for part in screened {
            if search.excludes(part.reach) {
                break;
            }
            search.decide(part);
            if search.reached() {
                return;
            }
        }
    }

    /// True if a bound `reach` of the distance over a part of the surface lies beyond the best candidate plus the
    /// accuracy, so that the part holds no candidate that could win, or beyond the cap, so that it holds none within
    /// it.
    fn excludes(&self, reach: f64) -> bool {
        let beyond = |limit: f64| {
            compare_exact(
                reach,
                limit,
                "a bound of the distance against the best candidate with the accuracy as margin for the rounding of \
                 the bound, or against the cap: only a part beyond it holds no better candidate",
            ) == Ordering::Greater
        };
        self.best.is_some_and(|(_, best)| beyond(best + self.accuracy)) || self.cap.is_some_and(beyond)
    }

    /// True if the best candidate lies within the cap of [`BlendSurface::within`]; false without a cap.
    fn reached(&self) -> bool {
        self.cap.is_some_and(|cap| {
            self.best.is_some_and(|(_, best)| {
                compare_exact(best, cap, "the distance of a candidate against the cap as given") != Ordering::Greater
            })
        })
    }

    /// Keeps the better of the best candidate and (`uv`, `d`): the smaller distance, on equal distances the
    /// lexicographically smaller (u, v), compared exactly, so that the winner does not depend on the order of the
    /// candidates.
    fn consider(&mut self, uv: Vec2, d: f64) {
        let replace = match self.best {
            None => true,
            Some((b, bd)) => {
                compare_exact(
                    d,
                    bd,
                    "the nearer of candidates, a total order with (u, v) so that their order does not matter",
                )
                .then(compare_exact(
                    uv.x,
                    b.x,
                    "candidates at equal distances, ordered by (u, v) so that their order does not matter",
                ))
                .then(compare_exact(
                    uv.y,
                    b.y,
                    "candidates at equal distances, ordered by (u, v) so that their order does not matter",
                )) == Ordering::Less
            }
        };
        if replace {
            self.best = Some((uv, d));
        }
    }

    /// The nearest place on `circle` (in the space of the definition) within the range of v, and its distance.
    fn on_circle(&self, circle: &SectionCircle) -> (f64, f64) {
        let (v, _) = circle.nearest_in(self.q, self.region.min.y, self.region.max.y);
        (v, self.q.dist(circle.at(v)))
    }

    /// The station at u: the nearest place on the arc at u from the fit with its derivatives, see [`Station`].
    fn station(&self, u: f64) -> Station {
        let fitted = self.blend.shaped(u, 1);
        let circle = self.blend.definition.section_line(&fitted[0]);
        let (v, free) = circle.nearest_in(self.q, self.region.min.y, self.region.max.y);
        let d = section_derivatives(&fitted, v, 1, &circle.profile, |p| p, |d| d);
        let offset = d.at(0, 0) - self.q;
        let slope = offset.dot(d.at(1, 0));
        let (before, after) = self
            .slopes_over_the_arc(&fitted, &circle)
            .map_or((slope, slope), |(least, largest)| (largest, least));
        Station {
            u,
            v,
            free,
            distance: offset.length(),
            before,
            after,
            speed: d.at(1, 0).length(),
        }
    }

    /// The least and the largest slope g(v) = (S(v) − p) · S_u(v) of ½·f² over the arc at u where the point lies on
    /// the axis of the circle `circle` of the fitted cross section `fitted`, within the accuracy: there every place of
    /// the arc is nearest, and the slope of a minimum over a family is, from above u, the least of the slopes of its
    /// minimizers and, from below, the largest. With S = M + cos v · X + sin v · Y and S_u = M′ + cos v · X′ +
    /// sin v · Y′, g is a trigonometric polynomial of degree 2 in v, whose extremes over the arc lie at its ends or
    /// where its derivative vanishes. For a constant radius, whose surface is tangent to the ball along the circle,
    /// g = 0 on the whole circle. None where the point lies off the axis, and on a chord and a conic, whose nearest
    /// place is always determined: their curves have no axis from which every point lies equally far.
    ///
    /// # Cost
    /// O(1) and a test off the axis; on it the roots of a trigonometric polynomial of degree 2 and a few allocations.
    fn slopes_over_the_arc(&self, fitted: &[SectionShape; 4], circle: &SectionCircle) -> Option<(f64, f64)> {
        if !circle.profile.is_circle() {
            return None;
        }
        let axis = circle.x.cross(circle.y).normalized()?;
        let offset = self.q - circle.centre;
        match classify((offset - axis * axis.dot(offset)).length(), self.accuracy) {
            Comparison::Greater => return None,
            Comparison::Less | Comparison::Within => {}
        }
        let (shape, rate) = (&fitted[0], &fitted[1]);
        let to = shape.centre - self.q;
        let g = (0..3)
            .map(|k| {
                TrigPolynomial::sinusoid(to[k], shape.x[k], shape.y[k])
                    * TrigPolynomial::sinusoid(rate.centre[k], rate.x[k], rate.y[k])
            })
            .fold(TrigPolynomial::constant(0.0), |sum, part| sum + part);
        let (v0, v1) = (self.region.min.y, self.region.max.y);
        let turn = g.derivative();
        let inner: Vec<f64> = if turn.is_zero() {
            Vec::new()
        } else {
            turn.roots()
                .into_iter()
                .filter_map(|v| representative_in(v, v0, v1, Some(TAU)))
                .collect()
        };
        let values: Vec<f64> = [v0, v1].into_iter().chain(inner).map(|v| g.eval(v)).collect();
        Some((
            smallest_exact(
                values.iter().copied(),
                f64::INFINITY,
                "values of one polynomial, the smallest of which; a tie changes nothing",
            ),
            largest_exact(
                values,
                f64::NEG_INFINITY,
                "values of one polynomial, the largest of which; a tie changes nothing",
            ),
        ))
    }

    /// The slope g of ½·f² at u ([`Station`]) and its derivative for Newton on g: the Hessian of ½·|S − p|² at the
    /// nearest place reduced to u, H_uu − H_uv² / H_vv where v is free and follows u, H_uu where it is held at an end
    /// of the range of v.
    fn slope(&self, u: f64) -> (f64, f64) {
        let fitted = self.blend.shaped(u, 2);
        let circle = self.blend.definition.section_line(&fitted[0]);
        let (v, free) = circle.nearest_in(self.q, self.region.min.y, self.region.max.y);
        let ([slope, _], h) =
            section_derivatives(&fitted, v, 2, &circle.profile, |p| p, |d| d).squared_distance_derivatives(self.q);
        let curvature = if free {
            h[0][0] - h[0][1] * h[0][1] / h[1][1]
        } else {
            h[0][0]
        };
        (slope, curvature)
    }

    /// The span `bound` of a chunk whose parameter is that of the surface moved by `shift`, cut to the range of u and
    /// screened: left out where the point lies beyond the best outside its slab; otherwise the candidate on its middle
    /// circle and the bound of the span from there, for [`Search::decide`]. A cut of no width is a candidate only for a
    /// range of u without width, whose arc it is; otherwise its place belongs to the span beside it.
    fn screen(&mut self, bound: &SpanBound, shift: f64) -> Option<Screened> {
        let (u0, u1) = (self.region.min.x, self.region.max.x);
        let (lo, hi) = (bound.lo + shift, bound.hi + shift);
        let a = larger_exact(
            lo,
            u0,
            "a span cut to the range of u, of the same parameter; a tie changes nothing",
        );
        let b = smaller_exact(
            hi,
            u1,
            "a span cut to the range of u, of the same parameter; a tie changes nothing",
        );
        match compare_exact(a, b, "the ends of a span cut to the range of u, of the same parameter") {
            Ordering::Greater => return None,
            Ordering::Equal => {
                if compare_exact(u0, u1, "the bounds of the range of u as given") == Ordering::Equal {
                    self.point(a);
                }
                return None;
            }
            Ordering::Less => {}
        }
        // The slab of the span: no point of it lies nearer than the point lies outside the slab.
        if self.excludes(bound.along.distance_to(self.q.dot(bound.axis))) {
            return None;
        }
        let whole = compare_exact(
            a,
            lo,
            "a span cut to the range of u: an equal end is the end of the span",
        ) == Ordering::Equal
            && compare_exact(
                b,
                hi,
                "a span cut to the range of u: an equal end is the end of the span",
            ) == Ordering::Equal;
        let m = (a + b) / 2.0;
        let middle = if whole {
            bound.middle
        } else {
            self.blend.local_circle(m)
        };
        let (v, d) = self.on_circle(&middle);
        self.consider(Vec2::new(m, v), d);
        Some(Screened {
            a,
            b,
            speed: bound.speed,
            reach: d - bound.speed * (b - a) / 2.0,
        })
    }

    /// The span `part` screened before, decided from the stations at its ends ([`Search::part`]).
    fn decide(&mut self, part: Screened) {
        let (sa, sb) = (self.station(part.a), self.station(part.b));
        self.consider(Vec2::new(part.a, sa.v), sa.distance);
        self.consider(Vec2::new(part.b, sb.v), sb.distance);
        self.part(sa, sb, part.speed, BLEND_FOOT_HALVINGS);
    }

    /// The part of a span between the stations `a` and `b`, over which |S_u| ≤ `speed`: left out where the bound from
    /// both ends lies beyond the best; where the slope rises from at most zero at `a` to at least zero at `b`, the
    /// root between them ([`Search::root`]); otherwise halved while `halvings` remain.
    fn part(&mut self, a: Station, b: Station, speed: f64, halvings: usize) {
        if self.excludes((a.distance + b.distance - speed * (b.u - a.u)) / 2.0) {
            return;
        }
        if Roots::sign(a.after) != Ordering::Greater && Roots::sign(b.before) != Ordering::Less {
            self.root(a, b);
            return;
        }
        let m = (a.u + b.u) / 2.0;
        // A part so narrow that its middle rounds to an end has no halves.
        let inside = compare_exact(a.u, m, "the middle of a part against its ends, of the same parameter")
            == Ordering::Less
            && compare_exact(m, b.u, "the middle of a part against its ends, of the same parameter") == Ordering::Less;
        if halvings == 0 || !inside {
            return;
        }
        let sm = self.station(m);
        self.consider(Vec2::new(m, sm.v), sm.distance);
        self.part(a, sm, speed, halvings - 1);
        self.part(sm, b, speed, halvings - 1);
    }

    /// The root of the slope between the stations `a` and `b`, where it rises from at most zero to at least zero:
    /// Newton on g, safeguarded by bisection ([`Roots::find_in`]), to the accuracy times the larger speed at the ends;
    /// a candidate.
    fn root(&mut self, a: Station, b: Station) {
        let speed = larger_exact(
            a.speed,
            b.speed,
            "speeds at both ends of a bracket, the larger of which scales its target; a tie changes nothing",
        );
        // At the ends of the bracket the slopes towards its inside, which differ from that of an arbitrary nearest
        // place where the point lies on the axis of the circle there.
        let slope = |u: f64| {
            let (g, curvature) = self.slope(u);
            let at = |end: f64| compare_exact(u, end, "a place of the search against an end of its bracket, as given");
            match (at(a.u), at(b.u)) {
                (Ordering::Equal, _) => (a.after, curvature),
                (_, Ordering::Equal) => (b.before, curvature),
                _ => (g, curvature),
            }
        };
        let Ok(u) = Roots::find_in(slope, a.u, b.u, self.accuracy * speed) else {
            return;
        };
        let s = self.station(u);
        self.consider(Vec2::new(u, s.v), s.distance);
    }

    /// The candidate of a range of u without width at u: the nearest place of its arc.
    fn point(&mut self, u: f64) {
        let s = self.station(u);
        self.consider(Vec2::new(u, s.v), s.distance);
    }

    /// The refinement of the best candidate by Newton in (u, v) on the surface within the region ([`foot`]), where its
    /// place on the arc is free; the refined place a candidate where Newton converges.
    fn refine_best(&mut self) {
        let Some((at, _)) = self.best else {
            return;
        };
        if !self.station(at.x).free {
            return;
        }
        // The foot is sought on the surface in the world.
        let accuracy = self.blend.length_in_world(self.accuracy);
        if let Ok(uv) = foot(self.blend, self.p, at, self.region, accuracy) {
            let d = self.q.dist(self.blend.local_circle(uv.x).at(uv.y));
            self.consider(uv, d);
        }
    }
}

#[cfg(test)]
mod tests {
    use std::f64::consts::TAU;

    use super::*;

    #[test]
    fn the_bounds_of_a_span_hold_the_surface_over_it() {
        // The box, the slab and the bound of the speed of every span of the core of a curved and a growing blend
        // against points of the surface and its speed over the span.
        for s in [
            crate::test_support::blend_fixtures::rim_round(),
            crate::test_support::blend_fixtures::growing(),
        ] {
            let fit = s.core_fit();
            let index = SpanIndex::new(fit, SectionProfile::Circle);
            for (k, span) in index.spans.iter().enumerate() {
                for i in 0..=8 {
                    let u = span.lo + (span.hi - span.lo) * i as f64 / 8.0;
                    let fitted = fit.shape.derivatives_at(u, 1);
                    for j in 0..32 {
                        let v = TAU * j as f64 / 32.0;
                        let d = section_derivatives(&fitted, v, 1, &SectionProfile::Circle, |p| p, |d| d);
                        let p = d.at(0, 0);
                        assert!(
                            index.boxes[k].expanded(1e-12).contains(p),
                            "the box of span {k} at ({u}, {v})"
                        );
                        assert!(
                            span.along.distance_to(p.dot(span.axis)) < 1e-12,
                            "the slab of span {k} at ({u}, {v})"
                        );
                        assert!(
                            d.at(1, 0).length() <= span.speed + 1e-12,
                            "the speed of span {k} at ({u}, {v})"
                        );
                    }
                }
                let middle = fit.spline.eval((span.lo + span.hi) / 2.0);
                assert_eq!(span.middle.centre, middle.centre, "the middle circle of span {k}");
            }
        }
    }

    #[test]
    fn the_spans_of_a_chunk_cover_it_in_order() {
        let s = crate::test_support::blend_fixtures::rim_round();
        let fit = s.core_fit();
        let index = SpanIndex::new(fit, SectionProfile::Circle);
        let (lo, hi) = fit.spline.range();
        assert!(index.spans.len() > 2, "a curved edge has several spans");
        assert_eq!(index.spans[0].lo, lo);
        assert_eq!(index.spans[index.spans.len() - 1].hi, hi);
        for w in index.spans.windows(2) {
            assert_eq!(w[0].hi, w[1].lo, "neighbouring spans share their end");
        }
        assert_eq!(index.tree.len(), index.spans.len());
    }
}
