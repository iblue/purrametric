//! The search for start points of a pair in which one side enters by its signed distance d, the implicit way (see the
//! deviations of the module above): only the other side P is subdivided, and the start points are the zeros of
//! f = d ∘ S_P along the rims of the leaves of P, isolated by a Lipschitz constant, or in closed form where a rim line
//! has one against the implicit surface.

use pm_geometry::{Curve, CurveEval, DISTANCE_LIPSCHITZ, GuidePoint, Implicit, NormalCone, Side, Surface, SurfaceEval};
use std::cmp::Ordering;

use pm_numerics::{
    Box2, Box3, Comparison, Enclosure, Isolated, Lipschitz, MIN_FEATURE_FACTOR, Roots, SolveError, Vec2, Vec3,
    classify, compare_exact, larger_exact, largest_exact, parameter_resolution_at, smaller_exact,
};

use super::{
    Candidate, FoundTouches, KnownTouch, PieceOutcome, Rim, RimWay, SUBDIVISION_MAX_PAIRS,
    SUBDIVISION_MAX_WITH_TOUCHES, Search, below_minimum_size, halves, rims_on, swapped,
};
use crate::curve_surface::closed_form;
use crate::surface_surface::Raw;
use crate::{Contact, Hints, IntersectionError, PROJECTION_TARGET, surface_distance};

/// A signed distance d by which a side enters the search for start points: a function of space that vanishes on the
/// surface of the side and changes by at most [`DISTANCE_LIPSCHITZ`] times as much as the point moves, with its
/// gradient and a cone of its gradients over a box. The signed distance of an implicit surface
/// ([`Surface::implicit`]) is one; the way along the cross sections takes another (see the module [`super::sections`]).
pub(super) trait Level: Copy {
    /// d at `p` and its gradient there, a unit vector.
    fn signed_distance(&self, p: Vec3) -> (f64, Vec3);

    /// A cone that surely contains the gradient of d at every point of `bounds`; every direction where it makes no
    /// statement.
    ///
    /// # Preconditions
    /// `bounds` is finite and not empty.
    fn gradient_cone(&self, bounds: &Box3) -> NormalCone;
}

impl Level for Implicit<'_> {
    /// [`Implicit::signed_distance`].
    fn signed_distance(&self, p: Vec3) -> (f64, Vec3) {
        Implicit::signed_distance(self, p)
    }

    /// [`Implicit::gradient_cone`].
    fn gradient_cone(&self, bounds: &Box3) -> NormalCone {
        Implicit::gradient_cone(self, bounds)
    }
}

impl Search<'_> {
    /// The start points of the implicit way with the side `implicit`, the candidates for singular points from its
    /// suspicious leaves, and the touches along rims to `touches`, see the module. A list of pieces of the other side
    /// P starts with its parameter range; per piece, in the order of the list:
    ///
    /// - it falls away where its box, grown by the tolerance, misses the space of the region, or where the box lies
    ///   farther than the tolerance from the implicit surface over its range: D(centre) > h + tol, with D the distance
    ///   from that part of the surface (its projection in closed form) and h half the diagonal of the box
    ///   ([`Lipschitz::excludes`] with [`DISTANCE_LIPSCHITZ`] and the tolerance as the accuracy), since every point
    ///   within the tolerance of the box lies within h + tol of its centre; or where d stays beyond the tolerance by its first order along the gradients
    ///   over the box ([`Search::beyond_tolerance`]). These replace the overlap of the boxes of the general way and
    ///   the separation of their oriented boxes.
    /// - It falls away where its box lies in one of the zones `zones` (see [`KnownTouch`]): every point at which P
    ///   meets the implicit surface over the piece lies in the box, and in a strip the surfaces meet only on its known
    ///   curve, in a ball only along the half branches of its crossing, which the crossing traces itself, in a capsule
    ///   only in the touch about its point. The box of P alone decides, because the implicit side has no piece. So
    ///   does it in the strip about one of the touches `found`.
    /// - It is a leaf where its normal cone is separated from the cone of the gradients of d over its box
    ///   ([`Implicit::gradient_cone`]). ∇f = (∇d · S_u, ∇d · S_v) vanishes exactly where the normal of P is parallel to
    ///   the gradient of d at its point, so f has no critical point over a leaf: no closed branch, which would enclose
    ///   an extremum of f, and no singular point, where ∇f = 0 on f = 0; every branch over the leaf crosses its rim.
    ///   This is the guarantee of Sederberg and Meyers with the gradients of d over the box as the normal cone of the
    ///   other side.
    /// - It is a suspicious leaf where its box is below the minimum size: its candidate as in the general way
    ///   ([`Search::suspicious`]), from the centre of its box and the foot of that on the implicit side, and classified
    ///   at once where it is a touch along a curve ([`Search::bottom_touch`]).
    /// - Otherwise it is halved ([`halves`]), both halves at the end of the list. At [`SUBDIVISION_MAX_PAIRS`] pieces
    ///   the touches the geometry knows are looked for ([`Search::search_known_touches`]); with one, the strips about
    ///   them take away what lies along them, and the search goes on up to [`SUBDIVISION_MAX_WITH_TOUCHES`]. A long
    ///   touch spends the breadth long before a piece reaches the minimum size, and a fitted blend, whose curvature
    ///   along its contact curve is noise of 10⁻⁸, does not show its touch flat across the region at the bottom
    ///   either: a round against a plane that lies on its support, along a circle of 840 mm. Rejected: looking for
    ///   them before every subdivision, which every pair without a touch would pay for.
    ///
    /// Then the rims of the leaves are searched per line ([`Search::isolated_starts`]), and the bounds of the range of
    /// the implicit side where leaves reach them ([`Search::range_starts`]).
    ///
    /// Decision: the pieces of P are enclosed by the exact surface, not by the patches of the general way (see the
    /// module `patch_tree`), and the rims are isolated along the exact lines with their own bounds of the speed.
    /// Measured with the boxes, the cones and the extents along the gradient from the patches widened by their
    /// deviations: the part tests took 23.6 s against 24.2 s, within the noise of the machine, while 130 of them laid
    /// out more pieces and projections (up to four times), the extent of a patch along the gradient (of its oriented
    /// box) being looser than the hull of a NURBS or the closed form of an analytic P that decides `beyond_tolerance`.
    /// A Lipschitz constant of f along a rim from the patch would not lower the evaluations either: the isolation
    /// evaluates f on the exact line, and its count follows the constant only through the width of its leaves, which
    /// the bound of the speed of the line already gives. Rejected: the patches for P, for that.
    ///
    /// # Errors
    /// [`IntersectionError::NotConverged`] beyond the limits of the pieces above, and where a root along a rim is
    /// not found; those of a candidate at the bottom ([`Search::bottom_touch`]) and of the general intersection of a
    /// line ([`Search::line_starts`]).
    ///
    /// # Cost
    /// Per piece a box and a projection onto the implicit side in closed form, for those near it a signed distance,
    /// two cones and an extent; about log₂(size / piece)
    /// levels in one parameter plane where the general way takes 2 · log₂ in two. Then per line of rims the isolation
    /// of its intervals, and at most four general intersections for the bounds of the implicit range.
    pub(super) fn implicit_start_points(
        &self,
        implicit: Side,
        zones: &[KnownTouch],
        hints: &Hints,
        touches: &mut Vec<Raw>,
        found: &mut FoundTouches,
    ) -> Result<(Vec<GuidePoint>, Vec<Candidate>), IntersectionError> {
        let side = implicit.other();
        let surface = self.pair.surface(side);
        let distance = self
            .pair
            .surface(implicit)
            .implicit()
            .expect("the implicit side of a search has a signed distance");
        let min_size = MIN_FEATURE_FACTOR * self.tol;
        let mut pieces = vec![self.uv(side)];
        let mut rims: Vec<Rim> = Vec::new();
        // The leaves and the suspicious leaves with their boxes: where P comes near the implicit surface.
        let mut near: Vec<(Box2, Box3)> = Vec::new();
        let mut candidates = Vec::new();
        let mut next = 0;
        let recording = pm_trace::Trace::records_steps();
        let mut log: Vec<(u32, PieceOutcome, Box2)> = Vec::new();
        let mut level_ends: Vec<Option<u64>> = Vec::new();
        let (mut level, mut level_end) = (0u32, 1usize);
        while next < pieces.len() {
            if next == level_end {
                if recording {
                    level_ends.push(pm_trace::Trace::now());
                }
                level += 1;
                level_end = pieces.len();
            }
            let piece = pieces[next];
            next += 1;
            pm_trace::Trace::count(pm_trace::Counter::SubdivisionPairs, 1);
            let mut note = |outcome: PieceOutcome| {
                if recording {
                    log.push((level, outcome, piece));
                }
            };
            let space = surface.bounding_box(piece);
            let half = space.diagonal() / 2.0;
            let centre = space.center();
            let from_range = surface_distance::project(self.pair.surface(implicit), centre, self.uv(implicit)).1;
            if !space.expanded(self.tol).intersects(&self.region.space)
                || Lipschitz::excludes(from_range, DISTANCE_LIPSCHITZ, half, self.tol)
            {
                note(PieceOutcome::Away);
                continue;
            }
            let at_centre = distance.signed_distance(centre).0;
            let gradients = distance.gradient_cone(&space);
            if self.beyond_tolerance(surface, piece, &space, at_centre, &gradients) {
                note(PieceOutcome::Away);
                continue;
            }
            if zones.iter().any(|z| z.holds(&space)) || found.holds(&[space]) {
                note(PieceOutcome::Away);
                continue;
            }
            if surface.normal_cone(piece).is_separated(&gradients) {
                note(PieceOutcome::Leaf);
                rims.extend(rims_on(side, piece, self.uv(implicit)));
                near.push((piece, space));
                continue;
            }
            if below_minimum_size(space.diagonal(), min_size) {
                note(PieceOutcome::Suspicious);
                let foot = surface_distance::project(self.pair.surface(implicit), centre, self.uv(implicit)).0;
                let start = GuidePoint {
                    position: centre,
                    uv_a: piece.center(),
                    uv_b: foot,
                };
                if let Some(c) = self.suspicious(if side == Side::A { start } else { swapped(start) }) {
                    self.bottom_touch(&c.point, hints, zones, touches, found)?;
                    candidates.push(c);
                }
                near.push((piece, space));
                continue;
            }
            if pieces.len() + 2 > SUBDIVISION_MAX_PAIRS {
                self.search_known_touches(touches, found)?;
                if found.strips.is_empty() || pieces.len() + 2 > SUBDIVISION_MAX_WITH_TOUCHES {
                    return Err(IntersectionError::NotConverged(space.center()));
                }
            }
            note(PieceOutcome::Split);
            let (x, y) = halves(surface, piece);
            pieces.push(x);
            pieces.push(y);
        }
        if recording {
            level_ends.push(pm_trace::Trace::now());
        }
        self.trace_subdivision(side, &log, &level_ends);
        rims.sort_by(|x, y| {
            x.line.key().cmp(&y.line.key()).then(compare_exact(
                x.t0,
                y.t0,
                "the starts of rims on one line, ends of pieces of one subdivision, sorted exactly",
            ))
        });
        let mut starts = Vec::new();
        for group in rims.chunk_by(|x, y| x.line.key() == y.line.key()) {
            self.isolated_starts(distance, group, &mut starts, touches)?;
        }
        self.range_starts(implicit, &near, &mut starts, touches)?;
        self.trace_rims(side, &rims, &starts);
        Ok((starts, candidates))
    }

    /// True if the signed distance d stays beyond the tolerance over the piece `piece` of P (with its box `space`, d
    /// at the centre of the box `at_centre`, and the cone `gradients` of the gradients of d over the box, axis g and
    /// half angle γ): d(p) − d(c) = ∫ ∇d · (p − c) along the segment from the centre c to p, which lies in the box,
    /// and ∇d differs from g by at most the chord 2 · sin(γ / 2) ≤ γ there, so d(p) lies within γ · h (h half the
    /// diagonal of the box) of d(c) + g · (p − c), whose range over the piece is its extent along g
    /// ([`SurfaceEval::extent_along`]). False where the cone makes no statement.
    ///
    /// Decision: besides the distance at the centre less half the diagonal, not instead of it. Two surfaces side by
    /// side, with parallel normals a little farther apart than the tolerance (a swept circle along the crescent it
    /// touches), part by the distance at the centre only for pieces smaller than their gap, which along the whole
    /// curve where they come near costs more pieces than [`SUBDIVISION_MAX_PAIRS`]; along the gradient a flat piece
    /// is thin long before, as the general way parts its pairs along their normals. Rejected: that test of the
    /// general way on the boxes of both sides, where the implicit side has no piece.
    ///
    /// # Cost
    /// The extent of the piece along one direction, as much as its box.
    pub(super) fn beyond_tolerance(
        &self,
        surface: &Surface,
        piece: Box2,
        space: &Box3,
        at_centre: f64,
        gradients: &NormalCone,
    ) -> bool {
        if gradients.is_all() {
            return false;
        }
        let g = gradients.axis();
        let (lo, hi) = surface.extent_along(piece, g);
        let base = g.dot(space.center());
        let slack = gradients.half_angle() * space.diagonal() / 2.0;
        // The bounds of the distance over the piece beyond the tolerance on one side; within it the piece may meet
        // the implicit surface, and it stays.
        classify(at_centre + (hi - base) + slack, self.tol) == Comparison::Less
            || classify(at_centre + (lo - base) - slack, self.tol) == Comparison::Greater
    }

    /// The start points on the rims `rims` of leaves of P, which lie on one parameter line C of P, ascending: the
    /// intervals of the rims merged (a rim that two leaves share, or that continues along the line, is searched
    /// once), and over each interval the zeros of f(t) = d(C(t)): by the closed form of C against the implicit surface
    /// where it has one ([`closed_roots`]), otherwise isolated by [`Lipschitz::isolate`] ([`isolated_roots`]), span by
    /// span of C with the bound of the speed of C over the span as the Lipschitz constant (d is 1-Lipschitz in space,
    /// [`isolation_spans`]). A root is a start point ([`Search::push_start`]); a place where f may touch zero gives
    /// those of [`touch_crossings`].
    ///
    /// The leaves of the isolation are at most the minimum size long in space: their width in t is the minimum size
    /// over the bound of the speed. Decision: from that bound, not from the lengths of a unit step of the surface
    /// ([`SurfaceEval::parameter_scales`], sampled, not a bound) or from its spans (no relation to space); two zeros
    /// closer than that within one leaf are a cut below the minimum size, which [`touch_crossings`] still finds where
    /// f changes its sign twice.
    ///
    /// The general way of the line ([`Search::line_starts`]) instead: for the whole line where it may lie on the
    /// implicit surface (f within the tolerance at both ends of the range of P along it and at its middle), because
    /// only a section, which the general way decides over the whole line, yields a touch along the rim; and for an
    /// interval over which the speed of C has no finite bound, over which the leaves would fall below the parameter
    /// resolution, or over which the isolation gives up ([`pm_numerics::ISOLATION_MAX_PARTS`] parts: C runs along the
    /// implicit surface within the tolerance over a stretch of millions of leaves, which only the general way decides
    /// as a whole) or a refinement fails.
    ///
    /// # Preconditions
    /// `rims` is not empty, lies on one line of P, and is sorted by its start.
    ///
    /// # Errors
    /// Those of [`Search::line_starts`] and of the closed form.
    ///
    /// # Cost
    /// Per interval the closed form, O(1), or the evaluations of the isolation, about log₂(length / minimum size) per
    /// zero; a projection onto the implicit side per start point.
    pub(super) fn isolated_starts(
        &self,
        distance: impl Level,
        rims: &[Rim],
        starts: &mut Vec<GuidePoint>,
        touches: &mut Vec<Raw>,
    ) -> Result<(), IntersectionError> {
        let line = rims[0].line;
        let Some(curve) = self.pair.surface(line.side).parameter_line(line.axis, line.at) else {
            return Ok(());
        };
        let implicit = (self.pair.surface(line.side.other()), self.uv(line.side.other()));
        let own = self.uv(line.side);
        let axis = line.axis.index();
        let (t0, t1) = (own.min.component(axis), own.max.component(axis));
        let (f, bend) = distance_along(&curve, distance);
        if [t0, (t0 + t1) / 2.0, t1]
            .iter()
            .all(|&t| classify(f(t).0, self.tol) == Comparison::Within)
        {
            return self.line_starts(line, rims, self.uv(line.side.other()), starts, touches);
        }
        let min_size = MIN_FEATURE_FACTOR * self.tol;
        let mut general: Vec<Rim> = Vec::new();
        for (lo, hi) in merged(rims) {
            if let Some(roots) = closed_roots(&curve, implicit, (lo, hi), &f, &bend, self.tol) {
                let roots = roots?;
                self.step_rim(&curve, line, (lo, hi), &f, RimWay::ClosedForm, Some(&roots));
                for t in roots {
                    self.push_start(&curve, rims[0], t, starts);
                }
                continue;
            }
            let Some(spans) = isolation_spans(&curve, (lo, hi), min_size) else {
                general.push(Rim {
                    t0: lo,
                    t1: hi,
                    ..rims[0]
                });
                continue;
            };
            let constant = largest_exact(
                spans.iter().map(|s| s.constant),
                0.0,
                "bounds of the spans, the largest of which is shown for the whole rim; a tie changes nothing",
            );
            let way = RimWay::Lipschitz {
                constant,
                width: min_size / constant,
            };
            self.step_rim(&curve, line, (lo, hi), &f, way, None);
            // Where the isolation gives up (f near zero along a stretch, [`pm_numerics::ISOLATION_MAX_PARTS`]) or a
            // refinement fails, the interval takes the general way, which decides a stretch along the surface as a
            // whole.
            let Ok(roots) = pm_trace::Trace::detail(|| isolated_roots(&f, &bend, &spans, self.tol)) else {
                general.push(Rim {
                    t0: lo,
                    t1: hi,
                    ..rims[0]
                });
                continue;
            };
            pm_trace::Trace::step(pm_trace::Module::GeometricAlgorithms, "ssi.rim-done", || {
                let at: Vec<String> = roots.iter().map(|t| format!("{t:.6}")).collect();
                (format!("zeros at t = [{}]", at.join(", ")), Vec::new())
            });
            for t in roots {
                self.push_start(&curve, rims[0], t, starts);
            }
        }
        if !general.is_empty() {
            self.line_starts(line, &general, self.uv(line.side.other()), starts, touches)?;
        }
        Ok(())
    }

    /// The point at t of the rim line `curve` of `rim` as a start point: its parameters on P from the line, those on
    /// the implicit side from its foot there over the range of the region, if that foot lies within the tolerance (and
    /// the target of the refinement) of the point. That is the test that the point lies in the range of the implicit
    /// side, as [`Search::line_starts`] keeps only the points whose foot lies in the range of the other surface; the
    /// test against the piece of the other side in the leaf, which the general way also makes, falls away, because the
    /// implicit side has no piece.
    ///
    /// # Cost
    /// An evaluation of the line and a projection onto the implicit side, in closed form.
    fn push_start(&self, curve: &Curve, rim: Rim, t: f64, starts: &mut Vec<GuidePoint>) {
        let line = rim.line;
        let position = curve.eval(t);
        let implicit = self.pair.surface(line.side.other());
        let (foot, apart) = surface_distance::project(implicit, position, self.uv(line.side.other()));
        // A distance against the tolerance and the target of the projection that measured it.
        if classify(apart, self.tol + PROJECTION_TARGET) == Comparison::Greater {
            return;
        }
        let own = Vec2::ZERO
            .with_component(line.axis.index(), t)
            .with_component(line.axis.other().index(), line.at);
        let start = GuidePoint {
            position,
            uv_a: own,
            uv_b: foot,
        };
        starts.push(if line.side == Side::A { start } else { swapped(start) });
    }

    /// The start points where branches cross the bounds of the range of the implicit side: its parameter lines there
    /// ([`Search::range_rims`]), each intersected the general way ([`Search::line_starts`]) with P over the smallest
    /// range that holds the pieces of the leaves `near` (pieces with their boxes) whose boxes it comes within the
    /// tolerance of; none where it comes near no leaf. Every point where a branch crosses the bound lies in a leaf.
    ///
    /// Decision: the bounds of the implicit range, though the implicit side has no pieces. Over a leaf of P the zeros
    /// of f are the intersection with the whole implicit surface; a branch that enters its range and leaves it again
    /// within one leaf crosses the rims of the leaf only outside that range, where its points fall away
    /// ([`Search::push_start`]): a plane face small against a sheet of P that it cuts. The general way finds such a
    /// branch on the rims of the pieces of the implicit side at its bounds. Rejected: relying on the points of the
    /// hints, which a caller may not give; keeping start points outside the range, from which nothing is traced
    /// (see [`Search::within_ranges`]).
    ///
    /// # Errors
    /// Those of [`Search::line_starts`].
    ///
    /// # Cost
    /// At most four general intersections of a line of the implicit side with P, each over the leaves near it only, so
    /// that it probes only near them.
    pub(super) fn range_starts(
        &self,
        implicit: Side,
        near: &[(Box2, Box3)],
        starts: &mut Vec<GuidePoint>,
        touches: &mut Vec<Raw>,
    ) -> Result<(), IntersectionError> {
        let range = self.uv(implicit);
        let surface = self.pair.surface(implicit);
        for line in self.range_rims(implicit) {
            let axis = line.axis.index();
            let (t0, t1) = (range.min.component(axis), range.max.component(axis));
            let Some(curve) = surface.parameter_line(line.axis, line.at) else {
                continue;
            };
            let reach = curve.bounding_box(t0, t1).expanded(self.tol);
            let against = near
                .iter()
                .filter(|(_, b)| b.intersects(&reach))
                .fold(Box2::empty(), |all, (piece, _)| all.union(piece));
            if !against.is_empty() {
                let rim = Rim {
                    line,
                    t0,
                    t1,
                    other: against,
                };
                self.line_starts(line, &[rim], against, starts, touches)?;
            }
        }
        Ok(())
    }
}

/// f(t) = d(C(t)) along the curve `curve` C for the signed distance `distance` d, with its slope ∇d · C′; and its bend
/// ∇d · C″, the slope of the slope without the curvature of d, which the refinements of an extremum need only
/// approximately ([`Roots::find_in`] is safeguarded).
fn distance_along<'c, D: Level + 'c>(
    curve: &'c Curve,
    distance: D,
) -> (impl Fn(f64) -> (f64, f64) + 'c, impl Fn(f64) -> f64 + 'c) {
    let f = move |t: f64| {
        let d = curve.derivatives(t, 1);
        let (value, gradient) = distance.signed_distance(d.at(0));
        (value, gradient.dot(d.at(1)))
    };
    let bend = move |t: f64| {
        let d = curve.derivatives(t, 2);
        distance.signed_distance(d.at(0)).1.dot(d.at(2))
    };
    (f, bend)
}

/// A span of a rim line with what [`Lipschitz::isolate`] needs over it.
///
/// Invariants ([`isolation_spans`] establishes them): lo < hi; `constant` bounds the speed of the line over the span and
/// is finite; `width` lies above the parameter resolution at the ends of the span.
#[derive(Clone, Copy, Debug)]
struct IsolationSpan {
    /// The start of the span.
    lo: f64,
    /// The end of the span.
    hi: f64,
    /// The bound of |f′| over the span: the speed of the line, as the distance to a surface is 1-Lipschitz in space.
    constant: f64,
    /// The width of the leaves in the parameter of the line.
    width: f64,
}

/// How far the bounds of the speed of neighbouring spans of a rim line may differ for them to be isolated as one: a
/// factor of the evaluations that a shared bound may cost, against the additional decisions at each boundary between
/// isolations, where a zero or a touch is found from both sides. Two: the same number of evaluations within a factor of
/// two, so that a circle or a spline of even speed stays one isolation, and only a stretch much faster than the rest of
/// the line stands apart. Depends on nothing else.
const ISOLATION_BOUND_RATIO: f64 = 2.0;

/// The parts of `curve` over `range`, neighbouring spans whose bounds of the speed lie within [`ISOLATION_BOUND_RATIO`]
/// of each other as one, each with its own bound of the speed and with leaves at most `min_size` long in space. `None`
/// where the interval is empty, a span has no finite bound, or its leaves would fall below the parameter resolution:
/// the isolation has no hold there.
///
/// Decision: a bound per span, not one over the interval. The speed of a curve can peak in one short stretch: along a
/// parameter line of a round whose contact curve passes near the axis of a hole the foot on the rim turns about a
/// hundred times faster there than elsewhere. A single bound judged the whole line by that peak, and where the line
/// runs close to the other surface (the isolation halves a part until its reach falls below |f| / L) that took millions
/// of evaluations per line, seconds for one intersection. Rejected: passing a bound of f″ to
/// [`Lipschitz::isolate_curved`], which no curve here offers and which grows by the same peak.
///
/// # Preconditions
/// `range` is finite and ascending or empty; `min_size` > 0.
///
/// # Cost
/// A bound of the speed per span.
fn isolation_spans(curve: &Curve, (lo, hi): (f64, f64), min_size: f64) -> Option<Vec<IsolationSpan>> {
    if compare_exact(lo, hi, "the ends of merged rims, ascending; equal where empty") != Ordering::Less {
        return None;
    }
    let magnitude = larger_exact(
        lo.abs(),
        hi.abs(),
        "magnitudes of the ends of an interval, the larger of which sets its resolution; a tie changes nothing",
    );
    let resolution = parameter_resolution_at(magnitude);
    let mut parts: Vec<IsolationSpan> = Vec::new();
    for w in curve.spans(lo, hi).windows(2) {
        if compare_exact(w[0], w[1], "boundaries of spans, ascending; equal is no span") != Ordering::Less {
            continue;
        }
        let constant = curve.derivative_bound(w[0], w[1]).filter(|b| b.is_finite())?;
        // Exact: the ratio only decides how the line is cut into isolations; every cut holds its bound.
        let joins = |bound: f64| {
            compare_exact(
                larger_exact(
                    bound,
                    constant,
                    "two bounds, the larger of which holds for both; a tie the same",
                ),
                ISOLATION_BOUND_RATIO
                    * smaller_exact(
                        bound,
                        constant,
                        "two bounds, of which the ratio is taken; a tie the same",
                    ),
                "the ratio of two bounds, which only decides how the line is cut into isolations",
            ) != Ordering::Greater
        };
        match parts.last_mut() {
            Some(part) if joins(part.constant) => {
                part.hi = w[1];
                part.constant = larger_exact(part.constant, constant, "the bound of both spans; a tie the same");
            }
            _ => parts.push(IsolationSpan {
                lo: w[0],
                hi: w[1],
                constant,
                width: 0.0,
            }),
        }
    }
    for part in &mut parts {
        part.width = min_size / part.constant;
        // A width of the isolation, a parameter: within the parameter resolution it isolates nothing.
        match classify(part.width, resolution) {
            Comparison::Less | Comparison::Within => return None,
            Comparison::Greater => {}
        }
    }
    (!parts.is_empty()).then_some(parts)
}

/// The zeros of f (with its slope; `bend` the slope of the slope or an approximation of it) over the spans `spans`,
/// ascending, each isolated by [`Lipschitz::isolate`] with its own constant and leaves: the roots, and a place where f
/// may touch zero those of [`touch_crossings`], then those between which f stays within `tol` joined ([`joined`]), as
/// a zero on the boundary of two spans, which both report. The general way of [`Search::isolated_starts`].
///
/// # Preconditions
/// The spans ascend and hold the invariants of [`IsolationSpan`] for f.
///
/// # Errors
/// [`SolveError`] if the isolation or a refinement fails.
///
/// # Cost
/// The evaluations of the isolation, about log₂((hi − lo) / width) per zero, and the refinements.
fn isolated_roots(
    f: &impl Fn(f64) -> (f64, f64),
    bend: &impl Fn(f64) -> f64,
    spans: &[IsolationSpan],
    tol: f64,
) -> Result<Vec<f64>, SolveError> {
    let mut points = Vec::new();
    for s in spans {
        for place in Lipschitz::isolate(f, s.lo, s.hi, s.constant, s.width, PROJECTION_TARGET)? {
            match place {
                Isolated::Root { t, .. } => points.push(t),
                Isolated::Touch(e) => {
                    let crossings = touch_crossings(f, bend, &e)?;
                    pm_trace::Trace::step(pm_trace::Module::GeometricAlgorithms, "ssi.touch", || {
                        (
                            format!(
                                "touch over [{:.6}, {:.6}], f {:.3e} .. {:.3e}: {} crossings",
                                e.t0,
                                e.t1,
                                e.f0,
                                e.f1,
                                crossings.len()
                            ),
                            vec![pm_trace::Tagged::value(
                                "plot.root",
                                pm_numerics::TracedPoints::new(
                                    crossings.iter().map(|&t| pm_numerics::Vec3::new(t, 0.0, 0.0)).collect(),
                                ),
                            )],
                        )
                    });
                    points.extend(crossings);
                }
            }
        }
    }
    let result = joined(&points, f, bend, tol)?;
    if result.len() != points.len() {
        pm_trace::Trace::step(pm_trace::Module::GeometricAlgorithms, "ssi.joined", || {
            (
                format!(
                    "{} zeros joined into {}: f stays within the tolerance between them",
                    points.len(),
                    result.len()
                ),
                Vec::new(),
            )
        });
    }
    Ok(result)
}

/// The zeros of f = d ∘ C over [lo, hi] as [`isolated_roots`] gives them, from the closed form of the line `curve`
/// against the implicit surface over its range (`implicit`, see [`closed_form`]): its points, all crossings, joined as
/// the isolated roots are ([`joined`]). Empty where the pair has no closed form in its position, and where the closed
/// form reports a touch (a point `Tangential`) or a section: the special case of [`isolated_roots`].
///
/// Decision: the isolation decides a touch and a section. The closed forms decide by depth, a curve that cuts the
/// surface less deeply than the tolerance touches it once where it comes closest, whether or not it reaches it, while
/// the isolation keeps a start only where f changes its sign ([`touch_crossings`]); the side of zero on which the
/// extremum lies needs the second order of d along the curve, which the closed forms do not give. A section, where f
/// stays within the tolerance over the interval, is rarer still. Both are what the isolation is for; the crossings
/// are what a rim of a leaf has almost always. Rejected: taking the touch as a start point, the start of a branch
/// that grazes the rim (see [`touch_crossings`]); and the sign of the extremum from `bend`, which lacks the curvature
/// of the implicit surface (a line touching a cylinder has none).
///
/// Decision: per interval of the rims, not over the whole line as the general way of a line
/// ([`Search::line_starts`]), so that its roots are those of the isolation over the same interval, and its points
/// pass the same tests ([`Search::push_start`]). Rejected: [`Search::line_starts`] for every line with a closed form,
/// which reports the touches as start points.
///
/// # Errors
/// Those of the closed form; [`IntersectionError::NotConverged`] where the refinement of an extremum between two
/// points fails ([`joined`]).
///
/// # Cost
/// The closed form, O(1) (a curve × curve intersection for a cross section or a profile), and two evaluations of f
/// per pair of neighbouring points.
fn closed_roots(
    curve: &Curve,
    (surface, uv): (&Surface, Box2),
    (lo, hi): (f64, f64),
    f: &impl Fn(f64) -> (f64, f64),
    bend: &impl Fn(f64) -> f64,
    tol: f64,
) -> Option<Result<Vec<f64>, IntersectionError>> {
    let x = match closed_form(curve, surface, lo, hi, uv, tol)? {
        Ok(x) => x,
        Err(e) => return Some(Err(e)),
    };
    if !x.sections.is_empty() || x.points.iter().any(|p| p.contact == Contact::Tangential) {
        return None;
    }
    let points: Vec<f64> = x.points.iter().map(|p| p.t).collect();
    Some(joined(&points, f, bend, tol).map_err(|_| IntersectionError::NotConverged(curve.eval(lo))))
}

/// The intervals of `rims`, sorted by their start, with those that overlap or meet merged: for the isolation along
/// the rims of the implicit way and the local intersections of the rims of the general way.
pub(super) fn merged(rims: &[Rim]) -> Vec<(f64, f64)> {
    let mut out: Vec<(f64, f64)> = Vec::new();
    for r in rims {
        match out.last_mut() {
            Some(last)
                if compare_exact(
                    r.t0,
                    last.1,
                    "ends of rims on one line, ends of pieces of one subdivision: rims that meet share an end",
                ) != Ordering::Greater =>
            {
                last.1 = larger_exact(
                    last.1,
                    r.t1,
                    "ends of rims on one line, the farther of which; a tie changes nothing",
                )
            }
            _ => out.push((r.t0, r.t1)),
        }
    }
    out
}

/// The points `points` (ascending parameters) with those between which f stays within `tol` joined into one in the
/// middle of their chain, as the general way of a curve against a surface joins a cut shallower than the tolerance
/// into one touch: the curve passes the surface there within the tolerance, and the start point belongs to the
/// touch, not to two piercings. Between two neighbours f is checked at its extremum (the root of the slope, refined
/// with `bend`, where the slope changes sign between them; otherwise at their middle).
///
/// # Errors
/// [`SolveError::NotConverged`] if a refinement fails (see [`Roots::find_in`]).
///
/// # Cost
/// Two evaluations of f per pair of neighbours, and the refinement of the extremum between them.
fn joined(
    points: &[f64],
    f: impl Fn(f64) -> (f64, f64),
    bend: impl Fn(f64) -> f64,
    tol: f64,
) -> Result<Vec<f64>, SolveError> {
    let within = |a: f64, b: f64| -> Result<bool, SolveError> {
        if compare_exact(a, b, "zeros in the order of their isolation") != Ordering::Less {
            return Ok(true);
        }
        let (sa, sb) = (f(a).1, f(b).1);
        let m = if Roots::brackets(sa, sb) {
            Roots::find_in(|t| (f(t).1, bend(t)), a, b, 0.0)?
        } else {
            (a + b) / 2.0
        };
        Ok(classify(f(m).0, tol) == Comparison::Within)
    };
    let mut out = Vec::with_capacity(points.len());
    let mut chain: Option<(f64, f64)> = None;
    for &t in points {
        chain = match chain {
            Some((first, last)) if within(last, t)? => Some((first, t)),
            Some((first, last)) => {
                out.push((first + last) / 2.0);
                Some((t, t))
            }
            None => Some((t, t)),
        };
    }
    out.extend(chain.map(|(first, last)| (first + last) / 2.0));
    Ok(out)
}

/// The crossings at a place where f may vanish without a change of sign (an [`Isolated::Touch`] over the enclosure
/// `e`; `f` returns value and slope, `bend` the slope of the slope or an approximation of it): where the slope changes
/// sign over e and the extremum m of f there (refined as a root of the slope) lies beyond zero (of the other sign than
/// f at the start of e), the two roots beside it, which the isolation joined into one place because they lie within
/// half a leaf (an end of e within the target on the side of m is that root itself); and an end of e where f vanishes
/// within [`PROJECTION_TARGET`] (a root on the end, which the isolation counts as a touch where f lies within its
/// target there and on one side beside it). Otherwise none.
///
/// Decision: no start point where f only comes near zero, unlike the general way of a curve against a surface, which
/// reports a touch within the tolerance as a point. A branch that touches a rim of a leaf without crossing it lies on
/// one side of it there, in a leaf over which every branch crosses the rim (see [`Search::implicit_start_points`]):
/// it is found where it crosses. A start at the touch only adds a seed where the surfaces meet at a small angle, from
/// which a branch is traced that grazes the rim of a range (a cone touching a torus at the rim of both faces gave a
/// branch 3·10⁻⁵ long). Rejected: the touch points of the general way, for the same results on the same rims.
///
/// # Preconditions
/// e.t0 < e.t1; f is finite on e.
///
/// # Errors
/// [`SolveError::NotConverged`] if a refinement fails (see [`Roots::find_in`]).
///
/// # Cost
/// Two evaluations of f at the ends, and the refinements of the extremum and of up to two roots.
fn touch_crossings(
    f: impl Fn(f64) -> (f64, f64),
    bend: impl Fn(f64) -> f64,
    e: &Enclosure,
) -> Result<Vec<f64>, SolveError> {
    let ((v0, s0), (v1, s1)) = (f(e.t0), f(e.t1));
    if Roots::brackets(s0, s1) {
        let m = Roots::find_in(|t| (f(t).1, bend(t)), e.t0, e.t1, 0.0)?;
        let vm = f(m).0;
        // The value at the extremum against that at the start: of opposite sides, a root lies on each side of it (a
        // zero start counts as the positive side).
        let side =
            |v: f64| compare_exact(v, 0.0, "a value whose sign brackets a root for the solver") == Ordering::Less;
        if compare_exact(vm, 0.0, "a value whose zero brackets nothing") != Ordering::Equal && side(vm) != side(v0) {
            let mut roots = Vec::with_capacity(2);
            for (lo, vlo, hi, vhi) in [(e.t0, v0, m, vm), (m, vm, e.t1, v1)] {
                if compare_exact(lo, hi, "the ends of an enclosure and its extremum inside, ordered") != Ordering::Less
                {
                    continue;
                }
                if Roots::brackets(vlo, vhi) {
                    roots.push(Roots::find_in(&f, lo, hi, PROJECTION_TARGET)?);
                } else {
                    // The isolation samples f with the target as the band of its zeros, so an end of a touch may lie
                    // within the target with either sign (f comes back to zero at the end of the run without a
                    // passage through the band): that end is the root, as below.
                    let (t, v) = if side(vlo) == side(vm) { (hi, vhi) } else { (lo, vlo) };
                    if classify(v, PROJECTION_TARGET) == Comparison::Within {
                        roots.push(t);
                    }
                }
            }
            return Ok(roots);
        }
    }
    let (t, v) = match compare_exact(
        v0.abs(),
        v1.abs(),
        "values at the ends of an enclosure, the nearer to zero of which; on a tie the start",
    ) {
        Ordering::Less | Ordering::Equal => (e.t0, v0),
        Ordering::Greater => (e.t1, v1),
    };
    // A residual against the target of the projection: within it the end is a root.
    Ok(if classify(v, PROJECTION_TARGET) == Comparison::Within {
        vec![t]
    } else {
        Vec::new()
    })
}

#[cfg(test)]
mod tests {
    use std::f64::consts::{FRAC_1_SQRT_2, TAU};

    use std::sync::Arc;

    use pm_geometry::{Circle, Cylinder, KnotVector, Line, NurbsCurve, ParameterAxis, Plane, Sphere, Torus};
    use pm_numerics::Vec3;

    use super::*;
    use crate::surface_test_support::{TOL, frame, region};
    use crate::surface_traced::RimLine;

    /// The roots of f = d ∘ C over the range `range` of `curve` against the implicit surface `surface` over its whole
    /// range: by the closed form ([`closed_roots`]) and by the isolation ([`isolated_roots`]), with the spans as
    /// [`Search::isolated_starts`] takes them.
    fn both_roots(curve: &Curve, surface: &Surface, range: (f64, f64)) -> (Option<Vec<f64>>, Vec<f64>) {
        let distance = surface.implicit().expect("an implicit surface");
        let (f, bend) = distance_along(curve, distance);
        let uv = region(surface, surface).uv_a;
        let closed = closed_roots(curve, (surface, uv), range, &f, &bend, TOL).map(|r| r.expect("closed form"));
        let spans = isolation_spans(curve, range, MIN_FEATURE_FACTOR * TOL).expect("a line or a conic has a bound");
        let isolated = isolated_roots(&f, &bend, &spans, TOL).expect("the isolation converges");
        (closed, isolated)
    }

    #[test]
    fn a_line_is_isolated_span_by_span_with_the_speed_of_each() {
        // A cubic whose control points lie 1 apart at both ends and 100 apart in the middle: a curve that passes one
        // stretch fast.
        let knots = vec![0.0, 0.0, 0.0, 0.0, 1.0, 2.0, 3.0, 4.0, 5.0, 5.0, 5.0, 5.0];
        let knots = KnotVector::new(3, knots, false).expect("valid knots");
        let points = [0.0, 1.0, 2.0, 3.0, 103.0, 104.0, 105.0, 106.0].map(|x| Vec3::new(x, 0.0, 0.0));
        let curve = Curve::Nurbs(Arc::new(
            NurbsCurve::new(Arc::new(knots), points.to_vec(), Vec::new()).expect("regular"),
        ));
        let min_size = MIN_FEATURE_FACTOR * TOL;
        let spans = isolation_spans(&curve, (0.0, 5.0), min_size).expect("a bound per span");
        assert!((2..=5).contains(&spans.len()), "{spans:?}");
        // Each bound holds the speed of its span, and the ends are far below the bound of the whole.
        let whole = curve.derivative_bound(0.0, 5.0).expect("a NURBS has a bound");
        let (first, last) = (&spans[0], &spans[spans.len() - 1]);
        assert!(
            first.constant < whole / 10.0 && last.constant < whole / 10.0,
            "{spans:?} of {whole}"
        );
        for s in &spans {
            for k in 0..=8 {
                let t = s.lo + (s.hi - s.lo) * f64::from(k) / 8.0;
                assert!(
                    curve.derivatives(t, 1).at(1).length() <= s.constant + 1e-9,
                    "{s:?} at {t}"
                );
            }
            assert!((s.width * s.constant - min_size).abs() < 1e-12, "{s:?}");
        }
        assert!(
            isolation_spans(&curve, (1.0, 1.0), min_size).is_none(),
            "an empty interval"
        );
        // The general case: a plane across every part of the line, and one through a knot, on the boundary of two spans
        // that both report it, one root all the same.
        for x in [1.5, curve.eval(1.0).x, 50.0, curve.eval(3.0).x, 105.0] {
            let plane = Surface::Plane(Plane::new(frame(Vec3::new(x, 0.0, 0.0), Vec3::X)));
            let (f, bend) = distance_along(&curve, plane.implicit().expect("a plane is implicit"));
            let roots = isolated_roots(&f, &bend, &spans, TOL).expect("the isolation converges");
            assert_eq!(roots.len(), 1, "{x}: {roots:?}");
            assert!((curve.eval(roots[0]).x - x).abs() < 1e-6, "{x}: {roots:?}");
        }
    }

    #[test]
    fn the_closed_form_of_a_rim_gives_the_roots_of_the_isolation() {
        let plane = Surface::Plane(Plane::new(frame(Vec3::ZERO, Vec3::Z)));
        let cylinder = Surface::Cylinder(Cylinder::new(frame(Vec3::ZERO, Vec3::Z), 2.0));
        let torus = Surface::Torus(Torus::new(frame(Vec3::ZERO, Vec3::Z), 3.0, 1.0));
        let sphere = Surface::Sphere(Sphere::new(frame(Vec3::ZERO, Vec3::Z), 2.0));
        let oblique = Vec3::new(FRAC_1_SQRT_2, 0.0, FRAC_1_SQRT_2);
        let line = |origin: Vec3, direction: Vec3| Curve::Line(Line::new(origin, direction));
        let circle = |centre: Vec3, axis: Vec3, radius: f64| Curve::Circle(Circle::new(frame(centre, axis), radius));
        let turn = (0.0, TAU);
        // Per case the curve over its range, the surface and how many times the curve crosses it.
        let cases = [
            (line(Vec3::new(0.0, 0.0, -1.0), oblique), (-3.0, 3.0), &plane, 1),
            (circle(Vec3::new(0.0, 0.0, 0.5), oblique, 2.0), turn, &plane, 2),
            (circle(Vec3::new(0.0, 0.0, 5.0), Vec3::Z, 1.0), turn, &plane, 0),
            (line(Vec3::new(-5.0, 0.5, 0.0), Vec3::X), (0.0, 10.0), &cylinder, 2),
            (circle(Vec3::new(2.0, 0.0, 1.0), Vec3::Z, 1.5), turn, &cylinder, 2),
            (line(Vec3::new(-5.0, 0.0, 0.5), Vec3::X), (0.0, 10.0), &torus, 4),
            (circle(Vec3::new(1.0, 0.0, 0.0), Vec3::Y, 2.0), turn, &sphere, 2),
        ];
        for (curve, range, surface, crossings) in cases {
            let (closed, isolated) = both_roots(&curve, surface, range);
            let closed = closed.expect("a closed form");
            assert_eq!(
                (closed.len(), isolated.len()),
                (crossings, crossings),
                "{curve:?} on {surface:?}"
            );
            let (f, _) = distance_along(&curve, surface.implicit().expect("an implicit surface"));
            for (&c, &i) in closed.iter().zip(&isolated) {
                assert!(f(c).0.abs() <= PROJECTION_TARGET && f(i).0.abs() <= PROJECTION_TARGET);
                // Each root within the target of f, so within the target over the rate of f along the curve apart.
                let apart = 2.0 * PROJECTION_TARGET * curve.derivative(c).length() / f(c).1.abs();
                assert!(
                    curve.eval(c).dist(curve.eval(i)) <= apart,
                    "{c} against {i} on {surface:?}"
                );
            }
        }
    }

    #[test]
    fn a_touch_and_a_position_without_a_closed_form_are_isolated() {
        let plane = Surface::Plane(Plane::new(frame(Vec3::ZERO, Vec3::Z)));
        let cylinder = Surface::Cylinder(Cylinder::new(frame(Vec3::ZERO, Vec3::Z), 2.0));
        // A circle whose lowest point lies half the tolerance above the plane: the closed form reports a touch, the
        // isolation no root, since f does not change its sign.
        let touching = Curve::Circle(Circle::new(frame(Vec3::new(0.0, 0.0, 2.0 + TOL / 2.0), Vec3::X), 2.0));
        let (closed, isolated) = both_roots(&touching, &plane, (0.0, TAU));
        assert!(closed.is_none());
        assert!(isolated.is_empty());
        // A circle tilted against the axis of a cylinder: no closed form.
        let tilted = Vec3::new(1.0, 1.0, 1.0).normalized().expect("not zero");
        let oblique = Curve::Circle(Circle::new(frame(Vec3::new(2.0, 0.0, 0.0), tilted), 1.0));
        let (closed, isolated) = both_roots(&oblique, &cylinder, (0.0, TAU));
        assert!(closed.is_none());
        assert_eq!(isolated.len(), 2);
    }

    /// The parabola (t − at)² + lift with its slope, and its bend, the constant 2.
    fn parabola(at: f64, lift: f64) -> (impl Fn(f64) -> (f64, f64), impl Fn(f64) -> f64) {
        (move |t: f64| ((t - at) * (t - at) + lift, 2.0 * (t - at)), |_: f64| 2.0)
    }

    /// The enclosure [t0, t1] of `f` with its values at the ends.
    fn enclosure(f: &impl Fn(f64) -> (f64, f64), t0: f64, t1: f64) -> Enclosure {
        Enclosure {
            t0,
            t1,
            f0: f(t0).0,
            f1: f(t1).0,
        }
    }

    #[test]
    fn the_intervals_of_rims_on_one_line_are_merged_where_they_meet() {
        let line = RimLine {
            side: Side::A,
            axis: ParameterAxis::U,
            at: 0.5,
        };
        let rim = |t0: f64, t1: f64| Rim {
            line,
            t0,
            t1,
            other: Box2::new(Vec2::ZERO, Vec2::new(1.0, 1.0)),
        };
        let rims = [rim(0.0, 0.25), rim(0.25, 0.5), rim(0.3, 0.4), rim(0.75, 1.0)];
        assert_eq!(merged(&rims), vec![(0.0, 0.5), (0.75, 1.0)]);
    }

    #[test]
    fn a_place_that_dips_beyond_zero_gives_both_crossings_and_one_that_only_comes_near_none() {
        let (f, bend) = parabola(0.5, -1e-4);
        let crossings = touch_crossings(&f, &bend, &enclosure(&f, 0.4, 0.6)).expect("converges");
        assert_eq!(crossings.len(), 2, "{crossings:?}");
        // Refined until |f| is below the target, 10⁻⁸, where the slope is 0.02: within 5·10⁻⁷ of the roots.
        for (t, root) in crossings.iter().zip([0.49, 0.51]) {
            assert!((t - root).abs() < 5e-7, "{t} against {root}");
        }
        // Above zero by less than any tolerance: the curve only comes near, no crossing.
        let (f, bend) = parabola(0.5, 1e-9);
        assert!(
            touch_crossings(&f, &bend, &enclosure(&f, 0.4, 0.6))
                .expect("converges")
                .is_empty()
        );
        // Monotone over the enclosure: a root on its end, or none where the zero lies beyond.
        let (f, bend) = parabola(0.4, 0.0);
        assert_eq!(
            touch_crossings(&f, &bend, &enclosure(&f, 0.4, 0.6)).expect("converges"),
            vec![0.4]
        );
        let (f, bend) = parabola(0.3, 0.0);
        assert!(
            touch_crossings(&f, &bend, &enclosure(&f, 0.4, 0.6))
                .expect("converges")
                .is_empty()
        );
    }

    #[test]
    fn crossings_between_which_f_stays_within_the_tolerance_are_one_point_in_their_middle() {
        let tol = 1e-5;
        // 10⁻⁶ deep between its roots 0.499 and 0.501: within the tolerance, joined in the middle.
        let (shallow, bend) = parabola(0.5, -1e-6);
        let points = joined(&[0.499, 0.501], &shallow, &bend, tol).expect("converges");
        assert_eq!(points.len(), 1);
        assert!((points[0] - 0.5).abs() < 1e-12, "{points:?}");
        // 10⁻² deep between 0.4 and 0.6: two crossings.
        let (deep, bend) = parabola(0.5, -1e-2);
        assert_eq!(
            joined(&[0.4, 0.6], &deep, &bend, tol).expect("converges"),
            vec![0.4, 0.6]
        );
        assert!(joined(&[], &deep, &bend, tol).expect("nothing to join").is_empty());
    }
}
