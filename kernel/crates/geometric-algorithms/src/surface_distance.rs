//! The projection of a point onto a surface over a parameter range.
//!
//! The analytic surfaces project in closed form: their inverse `uv_of` gives the nearest point of the whole surface,
//! and the distance has no other local minimum (on a surface of revolution the nearest point of every circle about
//! the axis lies in the half plane of the point, and along the meridian there the distance grows with the angle or
//! is convex). So if that point lies in the range it is the answer; otherwise the answer lies on the rim of the range,
//! and every side of the rim is a line or a circle, where the same holds once more. The general way samples and
//! refines; the closed form is an optimization tested against it.
//!
//! A blend surface is a circle in v at every u: its projection is closed in v and searched in u only
//! ([`pm_geometry::BlendSurface::nearest`]), a special case of the general way tested against it.

use std::cell::{Cell, OnceCell};
use std::cmp::Ordering;
use std::f64::consts::TAU;

use pm_geometry::{
    AnalyticSurface, Curve, CurveEval, ExtrusionSurface, ParameterAxis, Surface, SurfaceEval, SweepSurface,
    representative_in,
};
use pm_numerics::{
    Box2, Box3, BoxTree, Comparison, Newton, Range, Vec2, Vec3, classify, compare_exact, larger_exact, smaller_exact,
};
use pm_trace::{Counter, Trace};

use crate::curve_distance::{Onto, distance_samples};
use crate::{DISTANCE_SAMPLES, DistanceCheck, PROJECTION_TARGET};

/// The projection of a point onto a surface over `uv`: ((u, v), distance).
///
/// # Preconditions
/// `uv` is finite for a NURBS and a loft surface, which have no closed form; for a sweep surface finite where its spine
/// or its profile is no line and not periodic (see [`project_sweep`]).
pub(crate) fn project(surface: &Surface, point: Vec3, uv: Box2) -> (Vec2, f64) {
    assert!(!uv.is_empty(), "a projection needs a range, got the empty box");
    Trace::count(Counter::Projections, 1);
    match surface {
        Surface::Plane(s) => project_analytic(s, point, uv),
        Surface::Cylinder(s) => project_analytic(s, point, uv),
        Surface::Cone(s) => project_analytic(s, point, uv),
        Surface::Sphere(s) => project_analytic(s, point, uv),
        Surface::Torus(s) => project_analytic(s, point, uv),
        Surface::Nurbs(_) | Surface::Loft(_) | Surface::GuidedLoft(_) => project_general(surface, point, uv),
        Surface::Sweep(sweep) => project_sweep(surface, sweep, point, uv),
        Surface::Blend(b) => b.nearest(point, uv, PROJECTION_TARGET),
        Surface::Extrusion(s) => project_extrusion(surface, s, point, uv),
    }
}

/// True if a point of the surface over `uv` lies within `distance` of `point`: for a blend surface its decision
/// ([`pm_geometry::BlendSurface::within`], to the target of a projection), which stops at the first point within it;
/// otherwise the distance of the projection ([`project`]) against it.
///
/// # Preconditions
/// As for [`project`]; `distance` is not NaN.
///
/// # Cost
/// At most that of [`project`].
pub(crate) fn within(surface: &Surface, point: Vec3, uv: Box2, distance: f64) -> bool {
    match surface {
        Surface::Blend(b) => {
            assert!(!uv.is_empty(), "a projection needs a range, got the empty box");
            Trace::count(Counter::Projections, 1);
            b.within(point, uv, distance, PROJECTION_TARGET)
        }
        _ => {
            compare_exact(
                project(surface, point, uv).1,
                distance,
                "a distance against the bound as given: within it, a point within",
            ) != Ordering::Greater
        }
    }
}

/// See [`crate::GeometricAlgorithmsSurface::max_distance`]: at [`DISTANCE_SAMPLES`]² start values per span area of
/// `uv` (the ends of the spans included), those for which `inside` holds, the distance of the point from `other` over
/// `other_uv`; the largest, or the first beyond `tol`.
///
/// Deviation: without refining a local maximum between the start values. Every pair whose largest distance the
/// boolean asks for (planes, coaxial cylinders, extrusions of the same profile) has a distance that is constant or
/// varies linearly between the start values; the refinement joins with surfaces whose distance curves within a span.
pub(crate) fn max_distance(
    surface: &Surface,
    other: &Surface,
    uv: Box2,
    other_uv: Box2,
    inside: impl Fn(Vec2) -> bool,
    tol: f64,
) -> DistanceCheck {
    assert!(
        compare_exact(tol, 0.0, "a tolerance as given, checked as the precondition") == Ordering::Greater,
        "a tolerance is positive, got {tol}"
    );
    assert!(
        uv.is_finite() && !uv.is_empty(),
        "the largest distance needs a finite range, got {uv:?}"
    );
    let (us, vs) = surface.spans(uv);
    let (us, vs) = (distance_samples(&us), distance_samples(&vs));
    let mut largest: f64 = 0.0;
    for &u in &us {
        for &v in &vs {
            let at = Vec2::new(u, v);
            if !inside(at) {
                continue;
            }
            let p = surface.eval(u, v);
            let (_, d) = project(other, p, other_uv);
            // A distance against the tolerance: within it the point lies on the other surface.
            match classify(d, tol) {
                Comparison::Greater => return DistanceCheck::Exceeds(p, d),
                Comparison::Less | Comparison::Within => {}
            }
            largest = larger_exact(
                largest,
                d,
                "distances of samples, the largest of which is the answer; a tie changes nothing",
            );
        }
    }
    DistanceCheck::Within(largest)
}

/// The best parameter on one side of the rim, a line or a circle along which the distance has a single minimum per
/// period at `foot`: the foot if a representative lies in [lo, hi], otherwise the nearer finite end (on equal
/// distances `lo`).
fn best_on_side(foot: f64, lo: f64, hi: f64, circle: bool, distance: impl Fn(f64) -> f64) -> f64 {
    if let Some(inside) = representative_in(foot, lo, hi, circle.then_some(TAU)) {
        return inside;
    }
    match (lo.is_finite(), hi.is_finite()) {
        (true, true) => match compare_exact(
            distance(hi),
            distance(lo),
            "the nearer of two candidates, on equal distances lo, so the answer does not depend on rounding",
        ) {
            Ordering::Less => hi,
            Ordering::Equal | Ordering::Greater => lo,
        },
        (true, false) => lo,
        (false, true) => hi,
        (false, false) => foot,
    }
}

/// A finite reference inside the range, for unrolling the inverse: the middle where both bounds are finite, else the
/// finite bound, else 0.
fn reference(lo: f64, hi: f64) -> f64 {
    match (lo.is_finite(), hi.is_finite()) {
        (true, true) => (lo + hi) / 2.0,
        (true, false) => lo,
        (false, true) => hi,
        (false, false) => 0.0,
    }
}

/// Keeps the better of two candidates: the smaller distance, on equal distances the lexicographically smaller (u, v).
/// Compared exactly, so that the winner does not depend on the order of the candidates.
fn better(best: &mut Option<(Vec2, f64)>, uv: Vec2, d: f64) {
    let replace = match best {
        None => true,
        Some((b, bd)) => {
            compare_exact(
                d,
                *bd,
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
        *best = Some((uv, d));
    }
}

/// The closed form for an analytic surface (see the module).
///
/// # Cost
/// O(1): one inverse and at most four feet on the sides of the rim.
fn project_analytic<S: AnalyticSurface + SurfaceEval>(s: &S, p: Vec3, uv: Box2) -> (Vec2, f64) {
    let (u0, u1, v0, v1) = (uv.min.x, uv.max.x, uv.min.y, uv.max.y);
    let near = Vec2::new(reference(u0, u1), reference(v0, v1));
    let foot = s.uv_of(p, near);
    let (pu, pv) = s.periods();
    if let (Some(u), Some(v)) = (
        representative_in(foot.x, u0, u1, pu),
        representative_in(foot.y, v0, v1, pv),
    ) {
        let at = Vec2::new(u, v);
        return (at, p.dist(s.eval(u, v)));
    }
    let mut best = None;
    for u in [u0, u1] {
        if u.is_finite() {
            let v = best_on_side(s.foot_on_u_line(p, u), v0, v1, S::U_LINES_ARE_CIRCLES, |v| {
                p.dist(s.eval(u, v))
            });
            better(&mut best, Vec2::new(u, v), p.dist(s.eval(u, v)));
        }
    }
    for v in [v0, v1] {
        if v.is_finite() {
            let u = best_on_side(s.foot_on_v_line(p, v), u0, u1, S::V_LINES_ARE_CIRCLES, |u| {
                p.dist(s.eval(u, v))
            });
            better(&mut best, Vec2::new(u, v), p.dist(s.eval(u, v)));
        }
    }
    best.expect("a range outside of which the nearest point lies has a finite side")
}

/// The extrusion by the general way, on a range made finite. In v the optimum at fixed u is the foot (p − P(u)) · d
/// clamped into [v0, v1]; the foot lies within the range of (p − q) · d over the box of the profile, so cutting [v0,
/// v1] to it (or to the end nearest to it) changes no clamped value. In u an unbounded range of a periodic profile is
/// cut to one period.
fn project_extrusion(surface: &Surface, e: &ExtrusionSurface, p: Vec3, uv: Box2) -> (Vec2, f64) {
    let (mut u0, mut u1) = (uv.min.x, uv.max.x);
    if !(u0.is_finite() && u1.is_finite()) {
        let period = e
            .profile()
            .period()
            .expect("the projection onto an extrusion needs a bounded range in u or a periodic profile");
        if u0.is_finite() {
            u1 = u0 + period;
        } else if u1.is_finite() {
            u0 = u1 - period;
        } else {
            (u0, u1) = (0.0, period);
        }
    }
    let profile = e.profile().bounding_box(u0, u1);
    let d = e.direction();
    let (mut lo, mut hi) = (f64::INFINITY, f64::NEG_INFINITY);
    for corner in profile.corners() {
        let foot = (p - corner).dot(d);
        lo = smaller_exact(
            lo,
            foot,
            "feet of the corners, the outermost of which bound them; a tie changes nothing",
        );
        hi = larger_exact(
            hi,
            foot,
            "feet of the corners, the outermost of which bound them; a tie changes nothing",
        );
    }
    // Cutting [v0, v1] to the range of the feet changes no clamped value, whichever way a tie goes.
    let (v0, v1) =
        if compare_exact(uv.max.y, lo, "a bound against the feet; a tie changes no clamped value") == Ordering::Less {
            (uv.max.y, uv.max.y)
        } else if compare_exact(uv.min.y, hi, "a bound against the feet; a tie changes no clamped value")
            == Ordering::Greater
        {
            (uv.min.y, uv.min.y)
        } else {
            (
                larger_exact(uv.min.y, lo, "a bound cut to the feet; a tie changes no clamped value"),
                smaller_exact(uv.max.y, hi, "a bound cut to the feet; a tie changes no clamped value"),
            )
        };
    project_general(surface, p, Box2::new(Vec2::new(u0, v0), Vec2::new(u1, v1)))
}

/// The projection onto a sweep surface over `uv`, a special case of the general way tested against it: a start from the
/// cross sections, polished by Newton ([`Surface::foot`]). A point of the surface lies in the plane across the spine at
/// its v, so v is a foot of the point on the spine ((p − P(v)) · T(v) = 0); at every foot over the range in v
/// ([`Onto::feet`], all of them: a spine that comes back near itself has several) the point is moved back by the
/// motion to where the profile lies at `at` and projected onto the profile over the range in u. The nearest of these
/// candidates starts Newton on the surface, bounded by `uv`; the nearer of start and foot wins. Without a start (a
/// range the cross sections cannot be searched over) or a foot, the general projection, where `uv` is finite.
///
/// The start is exact for a point of the surface with the profile across the spine; for an oblique profile on a
/// straight spine, or a point beside the surface, it lies near the foot, which Newton finds.
///
/// Decision: from the cross sections, not from the grid of the general way. The surface has no closed form, but its
/// cross sections reduce the search to two curves, the spine and the profile, which have closed forms where they are
/// lines and circles, and need no finite range there: the whole surface of an unbounded spine is searched, as the
/// inverse of a curve on the surface asks. Rejected: the general way over every range, which needs a finite one and
/// samples the whole range at each projection.
///
/// # Preconditions
/// `uv` is not empty; finite where the general projection is the answer (see [`project`]).
///
/// # Cost
/// The feet on the spine ([`Onto::feet`]), per foot a projection onto the profile and an evaluation; Newton on the
/// surface from the best.
pub(crate) fn project_sweep(surface: &Surface, s: &SweepSurface, p: Vec3, uv: Box2) -> (Vec2, f64) {
    let start = sweep_start(surface, s, p, uv);
    if let Some((start, d0)) = start {
        if let Ok(foot) = surface.foot(p, start, uv, PROJECTION_TARGET) {
            let d = p.dist(surface.eval(foot.x, foot.y));
            // Newton from the start ends at a minimum no farther, up to its target; on a tie the foot.
            return if compare_exact(
                d,
                d0,
                "the distances of the foot and its start, the nearer of which wins",
            ) == Ordering::Greater
            {
                (start, d0)
            } else {
                (foot, d)
            };
        }
        if !uv.is_finite() {
            return (start, d0);
        }
    }
    project_general(surface, p, uv)
}

/// The start of [`project_sweep`]: the nearest of the candidates from the cross sections at the feet of `p` on the
/// spine, on every run around a closed spine, ((u, v), distance); on equal distances the first foot. Empty where the
/// range of the spine or of the profile cannot be searched (unbounded, the curve neither a line nor periodic).
fn sweep_start(surface: &Surface, s: &SweepSurface, p: Vec3, uv: Box2) -> Option<(Vec2, f64)> {
    let (v0, v1) = searched_range(s.spine(), uv.min.y, uv.max.y, s.at())?;
    let (u0, u1) = searched_range(s.profile(), uv.min.x, uv.max.x, uv.min.x)?;
    let profile = Onto::new(s.profile(), u0, u1);
    let mut best: Option<(Vec2, f64)> = None;
    let range = Range::new(v0, v1);
    let feet = Onto::new(s.spine(), v0, v1).feet(p);
    for v in feet
        .into_iter()
        .flat_map(|(foot, _)| s.parameters_at_spine_point(foot, range))
    {
        let back = s.motion().transform(v).inverse().apply_point(p);
        let (u, _) = profile.project(back);
        let d = p.dist(surface.eval(u, v));
        if best.is_none_or(|(_, b)| {
            compare_exact(
                d,
                b,
                "distances of the candidates, the nearest of which starts Newton; a tie the first",
            ) == Ordering::Less
        }) {
            best = Some((Vec2::new(u, v), d));
        }
    }
    best
}

/// The range of a curve the cross sections search over [t0, t1]: the range itself where it is finite or the curve a
/// line (projected in closed form); otherwise the range of its domain within it where that is finite, or one period
/// from `anchor` (from the finite end, if any) on a periodic curve. Empty where none of these holds.
fn searched_range(curve: &Curve, t0: f64, t1: f64, anchor: f64) -> Option<(f64, f64)> {
    if (t0.is_finite() && t1.is_finite()) || matches!(curve, Curve::Line(_)) {
        return Some((t0, t1));
    }
    if let Some(range) = curve.domain(t0, t1).range
        && range.lo().is_finite()
        && range.hi().is_finite()
    {
        return Some((range.lo(), range.hi()));
    }
    let period = curve.period()?;
    Some(if t0.is_finite() {
        (t0, t0 + period)
    } else if t1.is_finite() {
        (t1 - period, t1)
    } else {
        (anchor, anchor + period)
    })
}

/// The general projection over a finite range: the distance at [`crate::DISTANCE_SAMPLES`] start values per span and
/// direction (a grid with the rim and the corners); along each side of the rim Newton in one unknown from every start
/// value whose distance is a local minimum along the side (not larger than its neighbours on it), inside Newton in two
/// unknowns on the gradient of ½·|S − p|², bounded by the range, from every start value whose distance is a local
/// minimum of the grid (not larger than its eight neighbours, of an inner value the inner ones). A start from which
/// Newton does not converge (also one that runs into the rim, which the sides cover) contributes only itself. The
/// smallest distance wins, on equal distances the smallest (u, v).
///
/// Decision (Newton started from every value of the grid before): a basin of the distance holds a local minimum of
/// the grid wherever the grid is fine enough to hit the basin at all, the assumption of
/// [`crate::DISTANCE_SAMPLES`]; Newton from its other values ends in the same minimum. A projection onto a cubic
/// periodic NURBS surface with eight spans around took about 15 ms with 585 Newton solves, and the intersection of a
/// line with it, which projects at every probe, seconds. An inner value is compared with its inner neighbours only:
/// where the distance falls towards the rim, a minimum just inside it lies between the rim and the first inner values,
/// and the rim, lower still, would hide it (a point below a torus, whose foot lies a little above the lower rim of
/// the range).
///
/// Decision: the span areas are visited by the distance of their boxes from the point, nearest first, and an area
/// whose box lies farther than the best candidate so far is left out, as the projection onto a curve leaves out its
/// spans. Every start value belongs to one area (a value on the side between two to the one before it in u and v,
/// those on the last side of the range to the last), lies in its box, and so does every candidate it gives that could
/// win: a value of a left-out area is farther than the best, and a minimum Newton would reach from it is reached from
/// the area that holds it. The grid is evaluated where an area or the neighbours of its local minima need it, so the
/// starts are those of the whole grid on the areas visited. On a blend surface over the band of a round (32 spans
/// along the edge, four quarters of the turn) the grid had 8481 values, and the intersection of a curve with it, which
/// projects at every probe, took a second; near the surface only the few areas around the foot remain.
///
/// # Preconditions
/// `uv` is finite.
///
/// # Cost
/// A box per span area, then O([`crate::DISTANCE_SAMPLES`]²) evaluations and a Newton solve per local minimum on
/// every area whose box comes within the best distance, usually a few; allocations for the spans, the areas and the
/// grid.
pub(crate) fn project_general(s: &Surface, p: Vec3, uv: Box2) -> (Vec2, f64) {
    General::new(s, uv).project(s, p, uv)
}

/// What the general projection onto a surface over a range needs of it besides the point: the start values per
/// direction, the number of spans per direction, the boxes of the span areas, u outer, v inner, and the points of the
/// surface at the start values, evaluated on first use and kept for every later projection.
///
/// Decision: the points at the start values do not depend on the point projected, and the many projections onto one
/// range (the probes of the intersection of a curve with the surface) visit mostly the same areas near the curve. Kept
/// per area, each allocated when the area is first touched, so that a single projection pays only for the areas it
/// visits. Each is the same evaluation as before, so every distance has the same bits. Rejected: one array over the
/// whole grid, which a single projection onto a blend surface (over a thousand by thirty start values) would allocate
/// and fill in full.
///
/// Decision: the areas are ordered for each point by a walk over a tree of their boxes ([`BoxTree::nearest_first`]),
/// which yields them in the order of a sort by (distance, index) and stops where the projection stops, instead of
/// sorting all of them for every point: on a blend surface over a thousand areas, of which a projection visits a few.
/// The areas the tree cannot hold (an empty box, outside the fit of a blend, or an unbounded one) are merged in at the
/// place the sort gave them.
struct General {
    starts: [Vec<f64>; 2],
    spans: [usize; 2],
    areas: NearestAreas,
    /// Per span area (u outer, v inner) the points at the start values it owns (see [`General::owned`]), u outer,
    /// each NaN until evaluated; the area unallocated until touched.
    points: Vec<OnceCell<Box<[Cell<Vec3>]>>>,
}

impl General {
    /// The surface `s` over `uv` prepared for [`project_general`].
    ///
    /// # Preconditions
    /// `uv` is finite.
    ///
    /// # Cost
    /// The spans, a box per span area and the tree of the boxes; seven allocations.
    fn new(s: &Surface, uv: Box2) -> General {
        assert!(
            uv.is_finite(),
            "the general projection onto a surface needs a finite range, got {uv:?}"
        );
        let (us, vs) = s.spans(uv);
        let spans = [(us.len() - 1).max(1), (vs.len() - 1).max(1)];
        let boxes = s.span_boxes(uv);
        assert_eq!(
            boxes.len(),
            spans[0] * spans[1],
            "a surface has a box per span area of its spans"
        );
        General {
            starts: [distance_samples(&us), distance_samples(&vs)],
            spans,
            points: (0..boxes.len()).map(|_| OnceCell::new()).collect(),
            areas: NearestAreas::new(boxes),
        }
    }

    /// The indices of the start values in direction `axis` that span `k` owns ([`owned_starts`]).
    fn owned(&self, axis: usize, k: usize) -> std::ops::Range<usize> {
        owned_starts(self.starts[axis].len(), self.spans[axis], k)
    }

    /// The point of `s` at the start values (i, j), evaluated on first use.
    fn point(&self, s: &Surface, i: usize, j: usize) -> Vec3 {
        let (a, b) = (
            (i / DISTANCE_SAMPLES).min(self.spans[0] - 1),
            (j / DISTANCE_SAMPLES).min(self.spans[1] - 1),
        );
        let (is, js) = (self.owned(0, a), self.owned(1, b));
        let area = self.points[a * self.spans[1] + b].get_or_init(|| {
            vec![Cell::new(Vec3::new(f64::NAN, f64::NAN, f64::NAN)); is.len() * js.len()].into_boxed_slice()
        });
        let cell = &area[(i - is.start) * js.len() + (j - js.start)];
        if cell.get().x.is_nan() {
            cell.set(s.eval(self.starts[0][i], self.starts[1][j]));
        }
        cell.get()
    }

    /// [`project_general`] of `p` onto `s` over `uv`, for which this was prepared.
    #[allow(
        clippy::too_many_lines,
        reason = "the walk over the areas with the sides of the rim and the inner minima of each, as one procedure"
    )]
    fn project(&self, s: &Surface, p: Vec3, uv: Box2) -> (Vec2, f64) {
        let starts = &self.starts;
        let [su, sv] = starts;
        let (nu, nv) = (su.len(), sv.len());
        let at = |i: usize, j: usize| p.dist(self.point(s, i, j));
        let rim = |i: usize, j: usize| i == 0 || j == 0 || i + 1 == nu || j + 1 == nv;
        // True if the value at (i, j) is not larger than those of its neighbours among `steps` within the grid; inside, the
        // rim does not count (see the decision).
        let lowest = |i: usize, j: usize, steps: &[(isize, isize)]| {
            steps
                .iter()
                .all(|&(di, dj)| match (i.checked_add_signed(di), j.checked_add_signed(dj)) {
                    (Some(k), Some(l)) if k < nu && l < nv && (rim(i, j) || !rim(k, l)) => {
                        compare_exact(
                            at(i, j),
                            at(k, l),
                            "distances of samples: a local minimum of the grid starts Newton, a tie from both",
                        ) != Ordering::Greater
                    }
                    _ => true,
                })
        };
        // The span areas by the distance of their boxes, nearest first, on equal distances by index.
        let spans_v = self.spans[1];
        let areas = self.areas.nearest_first(p).map(|(r, k)| (r, k / spans_v, k % spans_v));
        let mut best = None;
        let around = [(-1, -1), (-1, 0), (-1, 1), (0, -1), (0, 1), (1, -1), (1, 0), (1, 1)];
        for (reach, a, b) in areas {
            if best.is_some_and(|(_, d): (Vec2, f64)| farther_than_best(reach, d)) {
                break;
            }
            let (is, js) = (self.owned(0, a), self.owned(1, b));
            for i in is.clone() {
                for j in js.clone() {
                    better(&mut best, Vec2::new(su[i], sv[j]), at(i, j));
                }
            }
            let mut consider = |q: Vec2| better(&mut best, q, p.dist(s.eval(q.x, q.y)));
            // The sides of the rim in the area: the v lines at u0 and u1 (v free), then the u lines at v0 and v1 (u free).
            for line in [ParameterAxis::V, ParameterAxis::U] {
                let (axis, fixed) = (line.index(), line.other().index());
                let (lo, hi) = (uv.min.component(axis), uv.max.component(axis));
                let last = starts[fixed].len() - 1;
                let (own_fixed, own_axis) = match line {
                    ParameterAxis::V => (&is, &js),
                    ParameterAxis::U => (&js, &is),
                };
                for (side, index) in [(uv.min.component(fixed), 0), (uv.max.component(fixed), last)] {
                    if !own_fixed.contains(&index) {
                        continue;
                    }
                    for k in own_axis.clone() {
                        let (i, j, steps) = match line {
                            ParameterAxis::V => (index, k, [(0, -1), (0, 1)]),
                            ParameterAxis::U => (k, index, [(-1, 0), (1, 0)]),
                        };
                        if !lowest(i, j, &steps) {
                            continue;
                        }
                        if let Some(q) = side_foot(s, p, line, side, starts[axis][k], (lo, hi)) {
                            consider(q);
                        }
                    }
                }
            }
            for i in is.clone() {
                for j in js.clone() {
                    if lowest(i, j, &around)
                        && let Ok(foot) = s.foot(p, Vec2::new(su[i], sv[j]), uv, PROJECTION_TARGET)
                    {
                        consider(foot);
                    }
                }
            }
        }
        best.expect("a finite range has corners")
    }
}

/// The indices of the start values of a direction with `count` of them over `spans` spans that span `k` owns:
/// [`DISTANCE_SAMPLES`] from its start, the last span also its end.
fn owned_starts(count: usize, spans: usize, k: usize) -> std::ops::Range<usize> {
    let lo = k * DISTANCE_SAMPLES;
    let hi = if k + 1 == spans { count } else { lo + DISTANCE_SAMPLES };
    lo..hi.min(count)
}

/// The foot of `p` on a side of the rim of a range, the parameter line `line` at `side` (the u line at v = `side`
/// for [`ParameterAxis::U`]), by Newton in one unknown from `start`, bounded by [lo, hi] (`bounds`); empty where it
/// does not converge or the line does not move, and where `start` is an end of the bounds from which the distance
/// grows into the line (the slope of the squared distance points out of it beyond the target): the nearest point of
/// the line about the start is the start itself, which the projection has as a candidate already.
///
/// Decision: no Newton from an end where the distance rises into the line. Newton on the slope of the distance seeks
/// where it vanishes, also at a maximum: from the corner of a range of a guided loft beside the contact curve of a
/// round along it the steps ran to the farther side of the line or back and forth, about 130 evaluations of the
/// surface per foot that lost, and the projections of the contact curve took 170 µs each.
///
/// # Cost
/// A Newton solve in one unknown, no allocation.
fn side_foot(s: &Surface, p: Vec3, line: ParameterAxis, side: f64, start: f64, bounds: (f64, f64)) -> Option<Vec2> {
    let axis = line.index();
    let point = |x: f64| Vec2::new(side, side).with_component(axis, x);
    let q = point(start);
    let target = PROJECTION_TARGET * s.derivatives(q.x, q.y, 1).along(line).at(1).length();
    let along = |x: &[f64; 1]| {
        let q = point(x[0]);
        let (slope, curvature) = s.derivatives(q.x, q.y, 2).along(line).squared_distance_derivatives(p);
        ([slope], [[curvature]])
    };
    if compare_exact(
        target,
        0.0,
        "a target from a speed as computed: only 0 means the line does not move",
    ) != Ordering::Greater
    {
        return None;
    }
    let first = along(&[start]);
    // A start at an end of the line from which the distance grows into the line: the nearest point of the line
    // near it is that end, the start itself, a candidate already.
    let rises = |end: f64, inward: Comparison| {
        compare_exact(start, end, "a start value against an end of its line, both as given") == Ordering::Equal
            && classify(first.0[0], target) == inward
    };
    if rises(bounds.0, Comparison::Greater) || rises(bounds.1, Comparison::Less) {
        return None;
    }
    let [w] = Newton::minimize_from(along, first, [start], [bounds.0], [bounds.1], target).ok()?;
    Some(point(w))
}

/// True if a span area whose box lies at the distance `reach` from the point lies farther than the best candidate so
/// far, at the distance `best`: it holds no better candidate, and the visit stops. Exact: a box at the best distance
/// may hold a candidate that wins the tie by (u, v), so it is visited.
fn farther_than_best(reach: f64, best: f64) -> bool {
    compare_exact(
        reach,
        best,
        "the distance of a box against the best candidate: only a farther box holds no better one",
    ) == Ordering::Greater
}

/// The order of span areas as (distance of their box, index): nearest first, on equal distances by index, exactly, so
/// that the order of the visit does not depend on rounding.
fn nearer_area(x: (f64, usize), y: (f64, usize)) -> Ordering {
    compare_exact(
        x.0,
        y.0,
        "distances of boxes, sorted exactly with the index as the tie break",
    )
    .then(x.1.cmp(&y.1))
}

/// The span areas of a range by the boxes of the surface over them, to visit them nearest to a point first (see the
/// decisions of [`General`]).
///
/// Invariant: `tree` holds the finite, non-empty boxes of `boxes`, `tree_areas` the area of each, `loose` the other
/// areas ascending. Established by [`NearestAreas::new`].
struct NearestAreas {
    boxes: Vec<Box3>,
    tree: BoxTree,
    tree_areas: Vec<usize>,
    loose: Vec<usize>,
}

impl NearestAreas {
    /// The areas of the boxes `boxes`, one per area.
    ///
    /// # Cost
    /// The tree of the boxes, O(n log n); three allocations.
    fn new(boxes: Vec<Box3>) -> NearestAreas {
        let (tree_areas, loose): (Vec<usize>, Vec<usize>) =
            (0..boxes.len()).partition(|&k| !boxes[k].is_empty() && boxes[k].is_finite());
        NearestAreas {
            tree: BoxTree::new(tree_areas.iter().map(|&k| boxes[k]).collect()),
            tree_areas,
            loose,
            boxes,
        }
    }

    /// The areas as (distance of their box from `p`, area), nearest first, on equal distances by index; an empty box
    /// at distance 0. The areas the tree cannot hold are merged in at the place a sort gives them.
    ///
    /// # Cost
    /// That of [`BoxTree::nearest_first`] for the areas taken, and a sort of the loose areas.
    fn nearest_first(&self, p: Vec3) -> impl Iterator<Item = (f64, usize)> + '_ {
        let reach = move |k: usize| {
            let bounds = &self.boxes[k];
            if bounds.is_empty() { 0.0 } else { bounds.distance_to(p) }
        };
        let mut loose: Vec<(f64, usize)> = self.loose.iter().map(|&k| (reach(k), k)).collect();
        loose.sort_by(|x, y| nearer_area(*x, *y));
        let mut loose = loose.into_iter().peekable();
        let mut near = self
            .tree
            .nearest_first(p)
            .map(move |i| {
                let k = self.tree_areas[i];
                (reach(k), k)
            })
            .peekable();
        std::iter::from_fn(move || {
            let take_loose = match (loose.peek(), near.peek()) {
                (Some(x), Some(y)) => nearer_area(*x, *y).is_lt(),
                (Some(_), None) => true,
                (None, _) => false,
            };
            if take_loose { loose.next() } else { near.next() }
        })
    }
}

/// A surface over a range prepared for many projections, as [`crate::curve_distance::Onto`] prepares a curve: for the
/// general projection its start values and the boxes of its span areas, computed once, so that the many projections
/// onto the same range (the probes of the intersection of a curve with the surface) do not compute them again; the
/// other types need nothing (a blend surface keeps the bounds of its spans with its fit,
/// [`pm_geometry::BlendSurface::nearest`]).
///
/// Invariant: `general` holds the general projection for a NURBS surface and nothing for any other. Established by
/// [`OntoSurface::new`].
///
/// # Cost
/// For a NURBS surface that of preparing the general projection; nothing otherwise.
pub(crate) struct OntoSurface<'s> {
    surface: &'s Surface,
    uv: Box2,
    general: Option<General>,
}

impl<'s> OntoSurface<'s> {
    /// `surface` over `uv`, prepared.
    ///
    /// # Preconditions
    /// Those of [`project`]; `uv` is finite for a NURBS or a blend surface.
    pub(crate) fn new(surface: &'s Surface, uv: Box2) -> OntoSurface<'s> {
        assert!(!uv.is_empty(), "a projection needs a range, got the empty box");
        let general = match surface {
            Surface::Nurbs(_) | Surface::Sweep(_) | Surface::Loft(_) | Surface::GuidedLoft(_) => {
                Some(General::new(surface, uv))
            }
            Surface::Plane(_)
            | Surface::Cylinder(_)
            | Surface::Cone(_)
            | Surface::Sphere(_)
            | Surface::Torus(_)
            | Surface::Blend(_)
            | Surface::Extrusion(_) => None,
        };
        OntoSurface { surface, uv, general }
    }

    /// The surface it projects onto.
    pub(crate) fn surface(&self) -> &'s Surface {
        self.surface
    }

    /// The range of the surface it projects onto.
    pub(crate) fn uv(&self) -> Box2 {
        self.uv
    }

    /// The projection of `point`, as [`project`] gives it.
    pub(crate) fn project(&self, point: Vec3) -> (Vec2, f64) {
        match &self.general {
            Some(general) => {
                Trace::count(Counter::Projections, 1);
                general.project(self.surface, point, self.uv)
            }
            None => project(self.surface, point, self.uv),
        }
    }
}

#[cfg(test)]
mod tests {
    use std::f64::consts::{FRAC_PI_2, PI};

    use pm_geometry::{Cone, Curve, Cylinder, Ellipse, Frame, Plane, Sphere, Torus};

    use super::*;
    use crate::surface_test_support::{growing_blend, rim_blend};

    fn frame() -> Frame {
        Frame::new(Vec3::new(0.5, 1.0, -1.0), Vec3::new(-0.2, 0.4, 1.0), Vec3::Y).expect("not parallel")
    }

    fn points() -> Vec<Vec3> {
        let mut points = Vec::new();
        for i in 0..5 {
            for j in 0..4 {
                for k in 0..3 {
                    let (x, y, z) = (i as f64 - 2.0, j as f64 - 1.5, k as f64 - 1.0);
                    points.push(Vec3::new(x * 1.7 + 0.5, y * 1.9 + 1.0, z * 2.3 - 1.0));
                }
            }
        }
        points
    }

    fn compare(surface: &Surface, regions: &[Box2]) {
        for &region in regions {
            for p in points() {
                let (uv, d) = project(surface, p, region);
                let (uvg, dg) = project_general(surface, p, region);
                assert!(region.contains(uv), "{uv:?} lies outside {region:?}");
                assert!(
                    (d - dg).abs() < 1e-7,
                    "{p:?} over {region:?}: {d} at {uv:?} against {dg} at {uvg:?}"
                );
            }
        }
    }

    fn b(u0: f64, u1: f64, v0: f64, v1: f64) -> Box2 {
        Box2::new(Vec2::new(u0, v0), Vec2::new(u1, v1))
    }

    #[test]
    fn the_plane_in_closed_form_matches_the_general_way() {
        compare(
            &Surface::Plane(Plane::new(frame())),
            &[b(-1.0, 1.0, -0.5, 2.0), b(-5.0, 5.0, -5.0, 5.0)],
        );
    }

    #[test]
    fn the_cylinder_in_closed_form_matches_the_general_way() {
        let s = Surface::Cylinder(Cylinder::new(frame(), 1.5));
        compare(
            &s,
            &[b(0.0, TAU, -1.0, 1.0), b(0.5, 2.0, -0.5, 2.0), b(-3.0, -2.0, 0.0, 0.1)],
        );
    }

    #[test]
    fn the_cone_in_closed_form_matches_the_general_way() {
        let cone = Cone::new(frame(), 1.0, 0.5);
        let s = Surface::Cone(cone);
        let apex = cone.apex_v();
        compare(
            &s,
            &[b(0.0, TAU, apex, 2.0), b(0.5, 2.0, -0.5, 2.0), b(3.0, 4.0, apex, 0.0)],
        );
    }

    #[test]
    fn the_sphere_in_closed_form_matches_the_general_way() {
        let s = Surface::Sphere(Sphere::new(frame(), 1.5));
        compare(
            &s,
            &[
                b(0.0, TAU, -FRAC_PI_2, FRAC_PI_2),
                b(0.5, 2.0, -0.5, 1.0),
                b(-3.0, -2.0, 1.0, 1.5),
            ],
        );
    }

    #[test]
    fn the_torus_in_closed_form_matches_the_general_way() {
        let ring = Surface::Torus(Torus::new(frame(), 2.0, 0.7));
        compare(
            &ring,
            &[b(0.0, TAU, 0.0, TAU), b(0.5, 2.0, -0.5, 1.0), b(-3.0, -2.0, 2.0, 4.0)],
        );
        let apple = Torus::new(frame(), 0.5, 1.5);
        let end = apple.spindle_end();
        compare(
            &Surface::Torus(apple),
            &[b(0.0, TAU, -end, end), b(0.5, 2.0, -0.5, 1.0)],
        );
        let lemon = Torus::new(frame(), -0.5, 1.5);
        let end = lemon.spindle_end();
        compare(&Surface::Torus(lemon), &[b(0.0, TAU, -end, end), b(0.5, 2.0, 0.0, end)]);
    }

    #[test]
    fn an_unbounded_range_projects_in_closed_form() {
        let s = Surface::Cylinder(Cylinder::new(frame(), 1.5));
        let p = frame().global(Vec3::new(3.0, 0.0, 7.0));
        let (uv, d) = project(&s, p, b(-PI, PI, f64::NEG_INFINITY, f64::INFINITY));
        assert!((uv - Vec2::new(0.0, 7.0)).length() < 1e-12);
        assert!((d - 1.5).abs() < 1e-12);
        let (uv, _) = project(&s, p, b(-PI, PI, f64::NEG_INFINITY, 2.0));
        assert_eq!(uv.y, 2.0);
    }

    #[test]
    fn a_nurbs_cylinder_projects_as_the_cylinder() {
        // The general way on a NURBS surface against the closed form of the cylinder it is: a quarter of the cylinder
        // of radius 2 about z, z from 0 to 3, rational and quadratic in u, and the same quarter of the analytic one.
        let clamped = |degree: usize| {
            let mut knots = vec![0.0; degree + 1];
            knots.extend(std::iter::repeat_n(1.0, degree + 1));
            std::sync::Arc::new(pm_geometry::KnotVector::new(degree, knots, false).expect("valid knots"))
        };
        let arc = [
            Vec3::new(2.0, 0.0, 0.0),
            Vec3::new(2.0, 2.0, 0.0),
            Vec3::new(0.0, 2.0, 0.0),
        ];
        let (mut points, mut weights) = (Vec::new(), Vec::new());
        for (i, p) in arc.iter().enumerate() {
            for z in [0.0, 3.0] {
                points.push(*p + Vec3::new(0.0, 0.0, z));
                weights.push(if i == 1 { std::f64::consts::FRAC_1_SQRT_2 } else { 1.0 });
            }
        }
        let nurbs = pm_geometry::NurbsSurface::new(clamped(2), clamped(1), points, weights).expect("regular");
        let nurbs = Surface::Nurbs(std::sync::Arc::new(nurbs));
        let axis = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
        let cylinder = Surface::Cylinder(Cylinder::new(axis, 2.0));
        let onto = OntoSurface::new(&nurbs, b(0.0, 1.0, 0.0, 1.0));
        for p in points_around() {
            let (uv, d) = project(&nurbs, p, b(0.0, 1.0, 0.0, 1.0));
            let (_, expected) = project(&cylinder, p, b(0.0, FRAC_PI_2, 0.0, 3.0));
            assert!((d - expected).abs() < 1e-9, "{p:?}: {d} at {uv:?} against {expected}");
            assert_eq!(onto.project(p), (uv, d), "prepared once, the same at {p:?}");
        }
    }

    #[test]
    fn a_foot_on_a_side_is_not_sought_from_an_end_where_the_distance_grows_into_the_side() {
        // The flat patch over [0, 4] × [0, 3] in z = 0, its side v = 0 along x. A point beyond x = 0 is nearest to the
        // end u = 0 of the side: from there the distance grows into it, and no Newton runs; from the other end Newton
        // runs to the end u = 0, where the slope points out of the side but does not vanish.
        let linear =
            std::sync::Arc::new(pm_geometry::KnotVector::new(1, vec![0.0, 0.0, 1.0, 1.0], false).expect("knots"));
        let corners = vec![
            Vec3::new(0.0, 0.0, 0.0),
            Vec3::new(0.0, 3.0, 0.0),
            Vec3::new(4.0, 0.0, 0.0),
            Vec3::new(4.0, 3.0, 0.0),
        ];
        let patch = pm_geometry::NurbsSurface::new(std::sync::Arc::clone(&linear), linear, corners, Vec::new())
            .expect("a plane");
        let s = Surface::Nurbs(std::sync::Arc::new(patch));
        let beyond = Vec3::new(-1.0, -0.5, 0.2);
        assert_eq!(side_foot(&s, beyond, ParameterAxis::U, 0.0, 0.0, (0.0, 1.0)), None);
        let inside = Vec3::new(1.0, -0.5, 0.2);
        let foot = side_foot(&s, inside, ParameterAxis::U, 0.0, 1.0, (0.0, 1.0)).expect("a foot inside the side");
        assert!((foot.x - 0.25).abs() < 1e-9 && foot.y == 0.0, "{foot:?}");
        // The projection takes the corner all the same.
        let (uv, d) = project(&s, beyond, b(0.0, 1.0, 0.0, 1.0));
        assert!(
            uv.x.abs() < 1e-12 && uv.y.abs() < 1e-12 && (d - beyond.length()).abs() < 1e-12,
            "{uv:?} {d}"
        );
    }

    /// Points around the quarter of the cylinder of radius 2 about z between the x and the y axis, z from 0 to 3:
    /// inside and outside, beyond its ends and its rims.
    fn points_around() -> Vec<Vec3> {
        let mut points = Vec::new();
        for i in -1..=5 {
            for r in [0.5, 1.9, 2.0, 3.5] {
                for z in [-1.0, 0.0, 1.3, 3.0, 4.5] {
                    let (sin, cos) = pm_numerics::sin_cos(i as f64 * 0.4);
                    points.push(Vec3::new(r * cos, r * sin, z));
                }
            }
        }
        points
    }

    /// The points of the tests of a blend surface: around and on its band at u, near its supports and far off.
    fn points_near_a_blend(blend: &Surface, us: &[f64]) -> Vec<Vec3> {
        let mut points = Vec::new();
        for &u in us {
            for v in [-2.8, -1.0, 0.0, 0.6, 2.0] {
                let on = blend.eval(u, v);
                let n = blend.normal(u, v);
                for offset in [0.0, 0.3, -0.7, 2.5, -6.0] {
                    points.push(on + n * offset + Vec3::new(0.4, -0.2, 0.1) * offset.abs());
                }
            }
        }
        points.push(Vec3::new(40.0, -30.0, 25.0));
        points
    }

    #[test]
    fn a_blend_surface_closed_in_v_projects_as_the_general_way() {
        // Closed in v and searched in u against the grid in u and v of the general way: the same distance, the foot in
        // the range; prepared once, the same bits. The ranges: the band, beyond the edge into the continuation, a part
        // of the turn (the foot often at its rim), a little patch, and more than a turn in v.
        let cases = [
            (
                growing_blend(),
                vec![
                    b(0.0, 10.0, -PI, PI),
                    b(-3.0, 13.0, -PI, PI),
                    b(2.0, 6.0, -0.5, 0.8),
                    b(4.0, 4.5, 0.0, 0.3),
                ],
                vec![-2.0, 0.0, 3.3, 7.9, 10.0, 12.5],
            ),
            (
                rim_blend(),
                vec![b(0.5, 2.0, -PI, PI), b(0.0, 2.6, -4.0, 4.0), b(0.9, 1.4, -1.5, -0.2)],
                vec![0.2, 0.5, 1.1, 2.0, 2.4],
            ),
        ];
        for (blend, regions, us) in cases {
            for region in regions {
                let onto = OntoSurface::new(&blend, region);
                for p in points_near_a_blend(&blend, &us) {
                    let (uv, d) = project(&blend, p, region);
                    let (uvg, dg) = project_general(&blend, p, region);
                    assert!(region.contains(uv), "{uv:?} lies outside {region:?}");
                    assert!(
                        (p.dist(blend.eval(uv.x, uv.y)) - d).abs() < 1e-12,
                        "the distance at the foot"
                    );
                    assert!(
                        (d - dg).abs() < 1e-7,
                        "{p:?} over {region:?}: {d} at {uv:?} against {dg} at {uvg:?}"
                    );
                    assert_eq!(onto.project(p), (uv, d), "prepared once, the same at {p:?}");
                }
            }
        }
    }

    #[test]
    fn the_extrusion_projects_by_the_general_way_also_unbounded() {
        let d = Vec3::new(0.3, 0.1, 1.0).normalized().expect("not zero");
        let e = ExtrusionSurface::new(Curve::Ellipse(Ellipse::new(frame(), 2.0, 1.0)), d);
        let s = Surface::Extrusion(std::sync::Arc::new(e));
        for p in points() {
            let (uv, dist) = project(
                &s,
                p,
                b(f64::NEG_INFINITY, f64::INFINITY, f64::NEG_INFINITY, f64::INFINITY),
            );
            assert!((p.dist(s.eval(uv.x, uv.y)) - dist).abs() < 1e-12);
            for i in 0..40 {
                for j in -20..=20 {
                    let q = s.eval(TAU * i as f64 / 40.0, j as f64 * 0.5);
                    assert!(dist <= p.dist(q) + 1e-9);
                }
            }
        }
    }

    /// Sweeps of a circle of radius 0.5 off the spine, and of a line across it, along a line, a circle and an ellipse,
    /// without and with twist, and twisted by whole turns along the circle.
    fn sweeps() -> Vec<(Surface, Box2)> {
        use pm_geometry::{Circle, Line, SweepSurface, Twist};
        let line = Curve::Line(Line::new(Vec3::ZERO, Vec3::Y));
        let circle = Curve::Circle(Circle::new(
            Frame::new(Vec3::new(-6.0, 0.0, 0.0), Vec3::Z, Vec3::X).expect("not parallel"),
            6.0,
        ));
        let ellipse = Curve::Ellipse(Ellipse::new(
            Frame::new(Vec3::new(-6.0, 0.0, 0.0), Vec3::Z, Vec3::X).expect("not parallel"),
            6.0,
            4.0,
        ));
        // In the plane y = 0, across every spine at v = 0 (each starts at the origin along y).
        let round = Curve::Circle(Circle::new(
            Frame::new(Vec3::new(0.3, 0.0, 0.2), Vec3::Y, Vec3::X).expect("not parallel"),
            0.5,
        ));
        let across = Curve::Line(Line::new(Vec3::new(-1.0, 0.0, -1.0), Vec3::Z));
        let mut out = Vec::new();
        for (spine, v1) in [(line, 8.0), (circle, 2.5), (ellipse, 1.2)] {
            let at = 0.0;
            for twist in [Twist::Rate(0.0), Twist::Rate(0.3)] {
                for (profile, u) in [(round.clone(), (0.0, TAU)), (across.clone(), (0.0, 2.0))] {
                    let sweep = SweepSurface::new(profile, spine.clone(), Vec3::Z, at, twist);
                    out.push((Surface::Sweep(std::sync::Arc::new(sweep)), b(u.0, u.1, 0.0, v1)));
                }
            }
        }
        let whole = Curve::Circle(Circle::new(
            Frame::new(Vec3::new(-6.0, 0.0, 0.0), Vec3::Z, Vec3::X).expect("not parallel"),
            6.0,
        ));
        let band = SweepSurface::new(
            round.clone(),
            whole.clone(),
            Vec3::Z,
            0.0,
            Twist::Turns { turns: 1, runs: 2 },
        );
        out.push((Surface::Sweep(std::sync::Arc::new(band)), b(0.0, TAU, 0.0, 2.0 * TAU)));
        let turned = SweepSurface::new(round, whole, Vec3::Z, 0.0, Twist::Turns { turns: 1, runs: 1 });
        out.push((Surface::Sweep(std::sync::Arc::new(turned)), b(0.0, TAU, 0.0, TAU)));
        out
    }

    #[test]
    fn a_sweep_projects_from_its_cross_sections_as_the_general_way_does() {
        for (s, range) in sweeps() {
            let Surface::Sweep(sweep) = &s else {
                unreachable!("a sweep")
            };
            for i in 1..8 {
                for j in 1..8 {
                    let (u, v) = (
                        range.min.x + (range.max.x - range.min.x) * f64::from(i) / 8.0,
                        range.min.y + (range.max.y - range.min.y) * f64::from(j) / 8.0,
                    );
                    let on = s.eval(u, v);
                    for offset in [0.0, 0.05, -0.1] {
                        let p = on + s.normal(u, v) * offset;
                        let (uv, d) = project_sweep(&s, sweep, p, range);
                        let (_, general) = project_general(&s, p, range);
                        assert!((p.dist(s.eval(uv.x, uv.y)) - d).abs() < 1e-12);
                        assert!(
                            (d - general).abs() < 1e-7,
                            "{sweep} at ({u}, {v}) + {offset}: {d} against {general}"
                        );
                    }
                }
            }
        }
    }

    #[test]
    fn a_sweep_along_a_line_projects_over_the_whole_surface() {
        let (s, _) = sweeps().swap_remove(3);
        let Surface::Sweep(sweep) = &s else {
            unreachable!("a sweep")
        };
        let whole = b(f64::NEG_INFINITY, f64::INFINITY, f64::NEG_INFINITY, f64::INFINITY);
        for v in [-40.0, 3.0, 100.0] {
            let p = s.eval(0.7, v);
            let (uv, d) = project_sweep(&s, sweep, p, whole);
            assert!(d < 1e-9 && (uv - Vec2::new(0.7, v)).length() < 1e-9, "{uv:?} {d}");
        }
    }
}
