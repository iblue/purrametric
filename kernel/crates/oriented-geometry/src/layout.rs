//! Where a face lies in the parameter plane of its surface: the copy of each of its loops in which they bound the face
//! together, and the range the face covers there.
//!
//! Without seam edges a loop of a face on a periodic surface has infinitely many representations, shifted by
//! multiples of the periods, and aligning a loop puts each into [0, P) on its own, so that the representation is
//! unique. The region of the face is not always the region between the loops so aligned: a band around a torus from
//! below v = 2π to above it is bounded by a loop at v ≈ 2π − ε and one at v ≈ ε, whose own copies enclose the
//! complement of the band; the holes of a disc that straddles u = 0 lie a period off the disc; and a face may reach
//! beyond all of its loops, over a whole period (a torus with a hole) or to a pole (a cone up to its apex, a sphere
//! without a cap). The layout places the loops and bounds the face once, from the windings and the orientation of
//! its loops, for every algorithm that needs the region: the range of the face, its mesh and its mass.

use std::cmp::Ordering;

use pm_geometry::{DomainLimit, PCurve, PCurveEval, Surface, SurfaceEval, SurfaceSide, periods_from};
use pm_numerics::{
    Box2, Comparison, Integrand, LINEAR_RESOLUTION, MODEL_EXTENT, Quadrature, SolveError, TARGET_DIVISOR, Vec2,
    classify, compare_exact, larger_exact,
};
use pm_topology::{FaceRef, Facing, LaneRef, LoopRef};

use crate::sign;
use crate::{OrientedFaceRef, OrientedLoopRef};

/// The first accuracy of the area of a loop in the parameter plane, relative to the area of its box, when only its
/// sign is asked for ([`OrientedLoopRef::surrounds_face`]). Coarse, because a loop around a region that is not thin
/// encloses a large share of its box (a circle π/4 of it): one rule per span of a curve meets it, and the sign is
/// certain once the area exceeds the error the target allows. Depends on nothing else.
pub const LOOP_SIGN_FIRST_TARGET: f64 = 1e-3;

/// The factor by which the accuracy of the area of a loop is refined while its sign is not yet certain: three more
/// digits per round, so that a thin loop costs a few rounds, not one subdivision per digit. Depends on nothing else.
pub const LOOP_SIGN_REFINEMENT: f64 = 1e-3;

/// The finest accuracy of the area of a loop, relative to the area of its box, below which its sign is left
/// undecided: a strip of the width of the linear resolution along the diagonal of a box as large as the model space
/// covers about [`LINEAR_RESOLUTION`] / [`MODEL_EXTENT`] of its box, and the target lies [`TARGET_DIVISOR`] below
/// that. Depends on the linear resolution and the model space.
pub const LOOP_SIGN_LAST_TARGET: f64 = LINEAR_RESOLUTION / MODEL_EXTENT / TARGET_DIVISOR;

/// Where a face lies in the parameter plane (see the module).
///
/// Invariant: `shifts` has one entry per loop of the face, each a whole multiple of the period in each periodic
/// direction and 0 in the others; `range` is not empty. Established by [`OrientedFaceRef::uv_layout`].
#[derive(Clone, Debug, PartialEq)]
pub struct UvLayout {
    /// Per loop of the face, in its order: the shift of the curves of its lanes into the copy in which the loops bound
    /// the face together. Where the topology does not fix the copy (along the direction a band winds in, or for the
    /// holes of a face that lies inside no loop) the shift is 0: any copy serves, and whoever needs one (a mesh with
    /// a seam) chooses it.
    pub shifts: Vec<Vec2>,
    /// The range of the face in that copy: the box of its shifted loops, extended where the face reaches beyond
    /// them, over a whole period in a periodic direction and to the end of the domain in the others (a pole).
    pub range: Box2,
}

/// Whether a loop that winds `winding` times along the direction `along` (0 for u, 1 for v), counted with the face on
/// its left, bounds the face from below across that direction: the face lies on the side of the larger other
/// coordinate. Left of +u is +v, left of +v is −u.
pub fn bounds_from_below(along: usize, winding: i32) -> bool {
    (winding > 0) == (along == 0)
}

/// See [`OrientedLoopRef::uv_winding`].
pub(crate) fn uv_winding(l: LoopRef<'_>) -> (i32, i32) {
    let (u, v) = l.winding();
    if l.face().is_uv_mirrored() { (-u, -v) } else { (u, v) }
}

/// See [`OrientedLoopRef::surrounds_face`]: the sign of the area by Green's theorem, ∮ u dv ([`around_loop`]). Every
/// span is integrated to the target t ([`area_of_spans`]), so the error of the sum is at most t times the number of
/// spans; the sign is certain once the area exceeds that, otherwise the target is refined.
pub(crate) fn surrounds_face(l: LoopRef<'_>) -> Option<bool> {
    if l.winding() != (0, 0) {
        return None;
    }
    let bounds = l.uv_box();
    let size = bounds.area();
    // An unbounded box (an infinite or NaN size) decides nothing.
    if !size.is_finite() {
        return None;
    }
    // Translate the closed contour to keep a small Loop far from the
    // parameter origin at the scale of its own area.
    let origin = bounds.center().x;
    let mut target = LOOP_SIGN_FIRST_TARGET * size;
    // The targets are refined from the first to the last by the factor, all of the same origin: the last target is the
    // bound of the refinement, and a target at it is still tried. A box without area has no target.
    while compare_exact(
        target,
        LOOP_SIGN_LAST_TARGET * size,
        "targets of one refinement against its last: the last is the bound, a target at it is tried",
    ) != Ordering::Less
        && compare_exact(
            target,
            0.0,
            "a target is a factor times the area of the box, 0 for a box without area",
        ) == Ordering::Greater
    {
        let (area, spans) = around_loop(
            l,
            |pcurve, spans| area_of_spans(pcurve, spans, origin, target),
            |from, to| ((from.x - origin) + (to.x - origin)) / 2.0 * (to.y - from.y),
        )
        .ok()?;
        // The error of the area is at most the target per span: within it the sign is not certain yet, and the target
        // is refined.
        match classify(area, spans * target) {
            Comparison::Greater => return Some(true),
            Comparison::Less => return Some(false),
            Comparison::Within => {}
        }
        target *= LOOP_SIGN_REFINEMENT;
    }
    None
}

/// ∫ (u − origin) dv over the spans of `pcurve` between consecutive ones of `spans`. For a polynomial of degree p
/// on each span ([`PCurve::polynomial_degree`]), the integrand has degree at most 2p − 1. Its quadrature is exact
/// up to rounding ([`Quadrature::polynomial`]). Other spans use adaptive quadrature to `target`.
///
/// # Errors
/// [`SolveError::NotConverged`] if the adaptive quadrature does not converge.
///
/// # Cost
/// Per span, p evaluations of the curve with its first derivative for a polynomial of degree p, otherwise an adaptive
/// quadrature.
fn area_of_spans(pcurve: &PCurve, spans: &[f64], origin: f64, target: f64) -> Result<f64, SolveError> {
    let integrand = |t: f64| {
        let d = pcurve.derivatives(t, 1);
        (d.at(0).x - origin) * d.at(1).y
    };
    match pcurve.polynomial_degree() {
        Some(p) => Ok(Quadrature::polynomial(integrand, spans, 2 * p - 1)),
        None => integral_by_spans(integrand, spans, target),
    }
}

/// The integrals of `f` over the spans between consecutive ones of `spans`, each by the adaptive quadrature to `target`
/// so that it is smooth, summed.
///
/// # Errors
/// [`SolveError::NotConverged`] if the quadrature of a span does not converge.
///
/// # Cost
/// An adaptive quadrature per span.
fn integral_by_spans<T: Integrand>(f: impl Fn(f64) -> T, spans: &[f64], target: f64) -> Result<T, SolveError> {
    spans.windows(2).try_fold(T::ZERO, |sum, span| {
        Ok(sum.plus(Quadrature::integrate(&f, span[0], span[1], target)?))
    })
}

/// See [`OrientedLoopRef::uv_area_centroid`]: by Green's theorem ([`around_loop`]) the area ∮ u dv and the first
/// moments ∬ u dA = ∮ u²/2 dv and ∬ v dA = −∮ v²/2 du, in coordinates relative to the centre of the box of the loop
/// and in units of its diagonal, so that all three are of the size of the area, one target bounds them all, and a loop
/// far from the origin keeps its digits. On each joining chord the integrands are those of a segment in closed form.
pub(crate) fn uv_area_centroid(l: LoopRef<'_>, target: f64) -> Result<(f64, Vec2), SolveError> {
    assert!(
        l.winding() == (0, 0),
        "a loop that winds encloses no area, got the winding {:?}",
        l.winding()
    );
    let b = l.uv_box();
    let centre = (b.min + b.max) * 0.5;
    let size = (b.max - b.min).length();
    assert!(
        size.is_finite()
            && compare_exact(
                size,
                0.0,
                "the diagonal of a box as given, a precondition checked as given"
            ) == Ordering::Greater,
        "a loop that encloses an area has a box of a finite, positive diagonal, got {size}"
    );
    let scale = 1.0 / size;
    let local = |p: Vec2| (p - centre) * scale;
    let moments = |p: Vec2, d: Vec2| {
        let (q, dq) = (local(p), d * scale);
        [q.x * dq.y, q.x * q.x / 2.0 * dq.y, -(q.y * q.y) / 2.0 * dq.x]
    };
    let (sum, spans) = around_loop(
        l,
        |pcurve, spans| {
            let integrand = |t: f64| {
                let d = pcurve.derivatives(t, 1);
                moments(d.at(0), d.at(1))
            };
            integral_by_spans(integrand, spans, target)
        },
        |from, to| {
            let (a, c) = (local(from), local(to));
            let (du, dv) = (c.x - a.x, c.y - a.y);
            [
                (a.x + c.x) / 2.0 * dv,
                (a.x * a.x + a.x * c.x + c.x * c.x) / 6.0 * dv,
                -(a.y * a.y + a.y * c.y + c.y * c.y) / 6.0 * du,
            ]
        },
    )?;
    let [area, mu, mv] = sum;
    // The error of the area is at most the target per span: within it the loop encloses no area to divide by.
    match classify(area, spans * target) {
        Comparison::Within => panic!("a loop whose area lies within the accuracy of its integral has no centroid"),
        Comparison::Less | Comparison::Greater => {}
    }
    Ok((area * size * size, centre + Vec2::new(mu / area, mv / area) * size))
}

/// The integral around the loop `l` in the parameter plane, signed so that the loop runs with the face on its left: of
/// `along(curve, spans)` over the curve of every lane, with the bounds of its spans over the range of the lane
/// ([`PCurveEval::spans`]), which integrates span by span so that the integrand is smooth, and of `chord(from, to)` over
/// the segment at each Vertex from the end of one PCurve to the start of the next. This closes the aligned
/// non-winding Loop across jumps at poles and gaps inside Vertex tolerance. A ring has no Vertex and its PCurve
/// already repeats over the range. Returns the integral and the number of spans integrated.
///
/// One walk around the loop for every integral of Green's theorem, the sign of its area and its centroid.
///
/// # Errors
/// That of `along`.
///
/// # Cost
/// One traversal, with `along` over the spans of each Lane and two PCurve evaluations per Vertex visit.
fn around_loop<T: Integrand>(
    l: LoopRef<'_>,
    along: impl Fn(&PCurve, &[f64]) -> Result<T, SolveError>,
    chord: impl Fn(Vec2, Vec2) -> T,
) -> Result<(T, f64), SolveError> {
    let facing = l.face().facing();
    let (mut sum, mut spans) = (T::ZERO, 0.0);
    let following = l.lanes().skip(1).chain(l.lanes().take(1));
    for (lane, next) in l.lanes().zip(following) {
        let e = lane.edge();
        let pcurve = lane.pcurve();
        let bounds = pcurve.spans(e.t0(), e.t1());
        let integral = along(pcurve, &bounds)?;
        spans += bounds.windows(2).len() as f64;
        sum = sum.plus(integral.times(sign::uv_tangent(facing, lane.direction())));
        if lane.end_vertex().is_some() {
            let join = chord(lane.end_uv(), next.start_uv());
            sum = sum.plus(join.times(sign::normal(facing)));
        }
    }
    Ok((sum, spans))
}

/// Whether a face on `surface` whose loops do not wind surely lies inside one of them, as far as the domain over
/// `window` decides it: a face is bounded, and in a direction that is not periodic and in which the domain is unbounded
/// it cannot reach beyond its loops (a plane, the mantle of a cylinder or a cone). On a sphere, a torus or a bounded
/// patch it can (the face around a hole). True where the range is unbounded on a side of such a direction (the window
/// is, and the surface does not end there); false where the surface ends within the window on both sides of every
/// direction that is not periodic; empty otherwise, where the surface may end beyond the window. Over the whole plane
/// it always decides.
///
/// Where it decides, the answer is that over the whole plane: the domain is canonical, so an end within the window is
/// an end of the whole domain, and a side of an unbounded window without an end is one without an end at all.
fn lies_inside_a_loop(surface: &Surface, window: Box2) -> Option<bool> {
    let domain = surface.domain(window);
    if domain.range.is_empty() {
        return None;
    }
    let periods = surface.periods();
    let open = |d: usize| {
        if d == 0 {
            periods.0.is_none()
        } else {
            periods.1.is_none()
        }
    };
    let mut decided = true;
    for d in (0..2).filter(|&d| open(d)) {
        let (lo, hi) = if d == 0 {
            (SurfaceSide::UMin, SurfaceSide::UMax)
        } else {
            (SurfaceSide::VMin, SurfaceSide::VMax)
        };
        let range = domain.range;
        for (side, end) in [(lo, range.min.component(d)), (hi, range.max.component(d))] {
            if end.is_infinite() {
                return Some(true);
            }
            decided &= domain.limit(side).is_some();
        }
    }
    decided.then_some(false)
}

/// The window in which [`lies_inside_a_loop`] looks for the ends of the surface of a face: the window of a search
/// about the start of the first lane of `l`, a loop of the face ([`Surface::search_window`]); the whole plane for a
/// loop without lanes. Every window gives the answer of the whole plane where it decides; this one decides on a plane,
/// a cylinder, a cone and an extrusion, whose spans along a line are unbounded, and leaves a blend surface, whose range
/// ends far beyond its faces, to the area of the loop.
fn window(surface: &Surface, l: LoopRef<'_>) -> Box2 {
    l.lanes()
        .next()
        .map_or_else(Box2::unbounded, |lane| surface.search_window(lane.start_uv()))
}

/// Whether a face on `surface` with the loop `l` surely lies inside one of its loops ([`lies_inside_a_loop`]), over
/// the window about `l` and, where that decides nothing, over the whole plane.
fn surely_inside_a_loop(surface: &Surface, l: LoopRef<'_>) -> bool {
    lies_inside_a_loop(surface, window(surface, l))
        .or_else(|| lies_inside_a_loop(surface, Box2::unbounded()))
        .expect("over the whole plane every side of the domain ends or is unbounded")
}

/// See [`OrientedFaceRef::outer_loop`]. Where the face surely lies inside a loop ([`lies_inside_a_loop`]) the last
/// loop needs no test: if no other surrounds the face, it does. Where the window about the loop does not decide that,
/// the area of the last loop comes first and the whole domain after: both are pure, so the order does not change the
/// answer, but the area costs a few rules of quadrature per lane, the whole domain of a blend surface the fits of all
/// its chunks. On a surface whose domain is a proof over its extension even for a window
/// ([`Surface::proves_its_domain`]) the area comes before the window too.
pub(crate) fn outer_loop(face: FaceRef<'_>) -> Option<usize> {
    let loops: Vec<LoopRef<'_>> = face.loops().collect();
    if loops.iter().any(|l| l.winding() != (0, 0)) {
        return None;
    }
    let last = loops.len().checked_sub(1)?;
    let surface = face.surface();
    let last_surrounds = || surrounds_face(loops[last]) == Some(true);
    (0..last).find(|&i| surrounds_face(loops[i]) == Some(true)).or_else(|| {
        if surface.proves_its_domain() && last_surrounds() {
            return Some(last);
        }
        let inside = match lies_inside_a_loop(surface, window(surface, loops[last])) {
            Some(inside) => inside || last_surrounds(),
            None => last_surrounds() || lies_inside_a_loop(surface, Box2::unbounded()) == Some(true),
        };
        inside.then_some(last)
    })
}

/// See [`OrientedFaceRef::disc_loops`]: per loop of `face` whether the side of it away from the face is a disc of the
/// surface ([`bounds_disc_away`]).
pub(crate) fn disc_loops(face: FaceRef<'_>) -> Vec<usize> {
    let surface = face.surface();
    face.loops()
        .enumerate()
        .filter(|&(_, l)| bounds_disc_away(surface, l))
        .map(|(k, _)| k)
        .collect()
}

/// Whether the side of the loop `l` away from its face is a disc of `surface`, the surface of the face, by the topology
/// of the surface in its parameter plane: its periods, and per side of a direction that is not periodic whether its
/// domain ends there at a pole (the surface contracts to a point, [`DomainLimit::Pole`]).
///
/// | The loop | The side away from the face | A disc |
/// |---|---|---|
/// | does not wind, the face lies outside it ([`surrounds_face`] false) | the region it encloses in the parameter plane | always |
/// | does not wind, the face lies inside it | the rest of the surface | where the surface is closed: periodic in one direction and closed at a pole at both ends of the other (a sphere) |
/// | winds along one periodic direction | the band beyond it across that direction, up to the end of the domain | where the domain ends at a pole on that side (the apex of a cone, a pole of a sphere) |
/// | winds along both directions, or the surface is periodic across it (a torus) | – | never |
///
/// A loop whose area leaves its side undecided ([`surrounds_face`] empty) bounds no disc that is known. Where the
/// domain ends is asked over the box of the loop run on to infinity on that side only: the domain is canonical, so an
/// end there is the end of the whole domain, and a blend surface fits its chunks only on that side.
///
/// # Cost
/// The winding of the loop; for a loop that does not wind the sign of its area; the domain of the surface beyond the
/// loop on a side that matters.
fn bounds_disc_away(surface: &Surface, l: LoopRef<'_>) -> bool {
    let own = l.uv_box();
    let ends_at_pole = |side: SurfaceSide| {
        let beyond = match side {
            SurfaceSide::UMin => Box2::new(own.min.with_component(0, f64::NEG_INFINITY), own.max),
            SurfaceSide::UMax => Box2::new(own.min, own.max.with_component(0, f64::INFINITY)),
            SurfaceSide::VMin => Box2::new(own.min.with_component(1, f64::NEG_INFINITY), own.max),
            SurfaceSide::VMax => Box2::new(own.min, own.max.with_component(1, f64::INFINITY)),
        };
        surface.domain(beyond).limit(side) == Some(DomainLimit::Pole)
    };
    let (periods_u, periods_v) = surface.periods();
    match uv_winding(l) {
        (0, 0) => match surrounds_face(l) {
            Some(false) => true,
            Some(true) => match (periods_u, periods_v) {
                (Some(_), None) => ends_at_pole(SurfaceSide::VMin) && ends_at_pole(SurfaceSide::VMax),
                (None, Some(_)) => ends_at_pole(SurfaceSide::UMin) && ends_at_pole(SurfaceSide::UMax),
                (None, None) | (Some(_), Some(_)) => false,
            },
            None => false,
        },
        (winding, 0) if periods_v.is_none() => ends_at_pole(if bounds_from_below(0, winding) {
            SurfaceSide::VMin
        } else {
            SurfaceSide::VMax
        }),
        (0, winding) if periods_u.is_none() => ends_at_pole(if bounds_from_below(1, winding) {
            SurfaceSide::UMin
        } else {
            SurfaceSide::UMax
        }),
        _ => false,
    }
}

/// True if the chain of the curves of `l` in the parameter plane runs along a pole somewhere: at a junction (the last
/// lane with the first too) where the loop moves along a pole with its face on its side ([`Surface::pole_move`]).
/// Every value of the coordinate that contracts at a pole is the same point, so no curve covers that move.
///
/// # Cost
/// Two evaluations of curves in the parameter plane per lane; at a junction whose lanes lie apart by other than whole
/// periods the test for a pole and the derivatives of the surface at the middle of the lane before.
fn jumps_along_a_pole(l: LoopRef<'_>) -> bool {
    let face = l.face();
    let surface = face.surface();
    let left = face.facing() == Facing::Outward;
    let lanes: Vec<LaneRef<'_>> = l.lanes().collect();
    lanes.iter().enumerate().any(|(k, lane)| {
        let next = lanes[(k + 1) % lanes.len()];
        let tol = lane.end_vertex().map_or(LINEAR_RESOLUTION, |v| v.tolerance());
        let (t0, t1) = lane.range();
        let middle = lane.pcurve().eval((t0 + t1) / 2.0);
        surface
            .pole_move(lane.end_uv(), next.start_uv(), middle, tol, left)
            .is_some()
    })
}

/// See [`OrientedFaceRef::uv_layout`].
pub(crate) fn uv_layout(face: FaceRef<'_>) -> UvLayout {
    let layout = placed(face);
    UvLayout {
        range: face.surface().held_at_ends(layout.range),
        ..layout
    }
}

/// The first edge the loops `a` and `b` of one face both run along, as the point of the parameter plane at the start of
/// the edge on a lane of `a` and on one of `b`; empty where they share none.
///
/// # Cost
/// O(lanes of `a` · lanes of `b`), no allocation.
fn along_one_edge(a: LoopRef<'_>, b: LoopRef<'_>) -> Option<[Vec2; 2]> {
    a.lanes().find_map(|first| {
        let edge = first.edge();
        let second = b.lanes().find(|lane| lane.edge().id() == edge.id())?;
        Some([first, second].map(|lane| lane.pcurve().eval(edge.t0())))
    })
}

/// The shifts of the loops of `face` and the range they cover, the box of the curves of its lanes where they bound it.
fn placed(face: FaceRef<'_>) -> UvLayout {
    let surface = face.surface();
    let loops: Vec<LoopRef<'_>> = face.loops().collect();
    let mut boxes: Vec<Box2> = loops.iter().map(|l| l.uv_box()).collect();
    let mut shifts = vec![Vec2::ZERO; loops.len()];
    let union = |boxes: &[Box2]| boxes.iter().fold(Box2::empty(), |b, x| b.union(x));
    let periods = surface.periods();
    if loops.is_empty() {
        return UvLayout {
            shifts,
            range: surface.principal_region(Box2::unbounded()),
        };
    }
    // Without a period the loops need no placing; where the face lies inside its outer loop, whose box holds the
    // others (a plane), the range is their union without asking which loop that is. Where a loop surrounds the face and
    // its box holds the others, the union is the range on every surface, so the area spares the proof of the domain.
    if !surface.is_periodic() {
        let range = union(&boxes);
        let inside_by_area = || {
            loops
                .iter()
                .position(|&l| surrounds_face(l) == Some(true))
                .is_some_and(|k| boxes[k].contains_box(&range))
        };
        if (surface.proves_its_domain() && inside_by_area()) || surely_inside_a_loop(surface, loops[0]) {
            return UvLayout { range, shifts };
        }
    }
    let period = |d: usize| if d == 0 { periods.0 } else { periods.1 };
    // The range of the surface along `d`, for a face that reaches the end of the domain there (a pole): the domain over
    // the whole line along `d` and the loops `all` across it (the whole plane for loops without lanes), which is
    // canonical and so along `d` that of the whole plane. Asked only where a face reaches an end, because the whole
    // domain of a blend surface costs the fits of all its chunks up to the extent of the model.
    let ends = |d: usize, all: Box2| {
        let line = if all.is_empty() {
            Box2::unbounded()
        } else {
            Box2::new(
                all.min.with_component(d, f64::NEG_INFINITY),
                all.max.with_component(d, f64::INFINITY),
            )
        };
        let range = surface.domain(line).range;
        (range.min.component(d), range.max.component(d))
    };
    // Moves loop `i` by whole periods along `d` so that its place `at` lies in the period above `base`.
    let mut place_at = |i: usize, d: usize, at: f64, base: f64, boxes: &mut [Box2]| {
        if let Some(p) = period(d) {
            let by = periods_from(at, base, p) * p;
            let shift = Vec2::ZERO.with_component(d, by);
            shifts[i] = shifts[i] + shift;
            boxes[i] = Box2::new(boxes[i].min + shift, boxes[i].max + shift);
        }
    };
    // The place of a loop is the middle of its box, against the lower end of the box of the loop it is placed against.
    // The middle, not the end: the box of a curve may reach beyond the curve (that of a NURBS is the box of its control
    // points), and only the middle of a loop that lies inside the other surely lies above that end.
    let middle = |i: usize, d: usize, boxes: &[Box2]| (boxes[i].min.component(d) + boxes[i].max.component(d)) / 2.0;
    let windings: Vec<(i32, i32)> = loops.iter().map(|&l| uv_winding(l)).collect();
    let range = if let Some(w) = windings.iter().find(|w| **w != (0, 0)) {
        // A band: the loops that wind run along `d`; across it the face lies between a loop that bounds it from
        // below and one that bounds it from above, or reaches the end of the domain (a pole) where one is missing.
        let d = if w.0 != 0 { 0 } else { 1 };
        let o = 1 - d;
        let along = |w: (i32, i32)| if d == 0 { w.0 } else { w.1 };
        let lower = (0..loops.len()).find(|&i| along(windings[i]) != 0 && bounds_from_below(d, along(windings[i])));
        let upper = (0..loops.len()).find(|&i| along(windings[i]) != 0 && !bounds_from_below(d, along(windings[i])));
        if let Some(l) = lower {
            let base = boxes[l].min.component(o);
            for i in (0..loops.len()).filter(|&i| i != l) {
                let at = middle(i, o, &boxes);
                place_at(i, o, at, base, &mut boxes);
            }
            // Two loops along one edge bound the face from both sides of it: it goes around across them (a torus cut
            // open along a ring), so the upper one lies a period above the lower one, not on it.
            if let (Some(u), Some(p)) = (upper, period(o))
                && let Some([below, above]) = along_one_edge(loops[l], loops[u])
            {
                let moved = boxes[u].min.component(o) - loops[u].uv_box().min.component(o);
                place_at(
                    u,
                    o,
                    above.component(o) + moved,
                    below.component(o) + p / 2.0,
                    &mut boxes,
                );
            }
        }
        let all = union(&boxes);
        let low = lower.map_or_else(|| ends(o, all).0, |l| boxes[l].min.component(o));
        let high = upper.map_or_else(|| ends(o, all).1, |u| boxes[u].max.component(o));
        let low = if low.is_finite() { low } else { all.min.component(o) };
        let high = if high.is_finite() { high } else { all.max.component(o) };
        // Along `d` a band covers a whole period, also where a loop winds by its jumps along a pole, which no curve
        // covers: a hemisphere between two meridians half a turn apart, whose chain runs up one, jumps half a turn
        // along the pole and runs down the other, winds once; the band lies between the chain and the pole, which
        // the chain reaches only where it jumps, so the face is the half turn beyond the box of its curves.
        let (start, end) = (all.min.component(d), all.max.component(d));
        let end = match period(d) {
            Some(p)
                if windings
                    .iter()
                    .zip(&loops)
                    .any(|(w, &l)| *w != (0, 0) && jumps_along_a_pole(l)) =>
            {
                larger_exact(
                    end,
                    start + p,
                    "the end of the curves of the loops and that of the period from their start; a tie changes nothing",
                )
            }
            _ => end,
        };
        Box2::new(
            all.min.with_component(o, low),
            all.max.with_component(o, high).with_component(d, end),
        )
    } else {
        match outer_loop(face) {
            // A disc with holes: the face lies inside its outer loop, and every hole in its copy.
            Some(k) => {
                for d in 0..2 {
                    let base = boxes[k].min.component(d);
                    for i in (0..loops.len()).filter(|&i| i != k) {
                        let at = middle(i, d, &boxes);
                        place_at(i, d, at, base, &mut boxes);
                    }
                }
                boxes[k]
            }
            // Holes only: the face reaches beyond all of them, over a whole period or the whole domain.
            None => {
                let all = union(&boxes);
                let across = |d: usize| match period(d) {
                    Some(p) => (all.min.component(d), all.min.component(d) + p),
                    None => match ends(d, all) {
                        (lo, hi) if lo.is_finite() && hi.is_finite() => (lo, hi),
                        _ => (all.min.component(d), all.max.component(d)),
                    },
                };
                let ((u0, u1), (v0, v1)) = (across(0), across(1));
                Box2::new(Vec2::new(u0, v0), Vec2::new(u1, v1))
            }
        }
    };
    UvLayout { shifts, range }
}

#[cfg(test)]
mod tests {
    use std::f64::consts::PI;
    use std::sync::Arc;

    use pm_geometry::test_support::blend_fixtures;
    use pm_geometry::{Cone, Cylinder, Frame, KnotVector, Line2, NurbsCurve2, Plane, Sphere, Torus};
    use pm_numerics::Vec3;

    use super::*;

    fn axis() -> Frame {
        Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame")
    }

    /// The round of radius 2 of the edge x in [0, 10] of a box (front y = 0, top z = 10), not folded, as data.
    fn box_round() -> Surface {
        Surface::Blend(Arc::new(blend_fixtures::box_round()))
    }

    #[test]
    fn a_window_decides_where_a_face_lies_as_the_whole_plane_does() {
        // Unbounded along a line, a plane, a cylinder and a cone decide in any window; a sphere decides where the
        // window holds both poles, a torus always (periodic in both directions).
        let at = Vec2::new(0.4, 0.3);
        for (surface, inside) in [
            (Surface::Plane(Plane::new(axis())), true),
            (Surface::Cylinder(Cylinder::new(axis(), 2.0)), true),
            (Surface::Cone(Cone::new(axis(), 1.0, PI / 6.0)), true),
            (Surface::Torus(Torus::new(axis(), 3.0, 1.0)), false),
        ] {
            assert_eq!(
                lies_inside_a_loop(&surface, surface.search_window(at)),
                Some(inside),
                "{surface}"
            );
            assert_eq!(
                lies_inside_a_loop(&surface, Box2::unbounded()),
                Some(inside),
                "{surface}"
            );
        }
        let sphere = Surface::Sphere(Sphere::new(axis(), 2.0));
        assert_eq!(lies_inside_a_loop(&sphere, sphere.search_window(at)), None);
        let both_poles = Box2::new(Vec2::new(0.0, -2.0), Vec2::new(1.0, 2.0));
        assert_eq!(lies_inside_a_loop(&sphere, both_poles), Some(false));
        assert_eq!(lies_inside_a_loop(&sphere, Box2::unbounded()), Some(false));
    }

    #[test]
    fn the_area_of_polynomial_spans_is_that_of_the_adaptive_quadrature() {
        // A line, a quadratic, a cubic and a quintic NURBS curve, each over its spans from before its data to
        // beyond them (the transition and the ray of the continuation): the rule exact for the polynomial of a span
        // gives what the adaptive quadrature gives.
        const TARGET: f64 = 1e-12;
        let knots =
            |degree: usize, knots: &[f64]| Arc::new(KnotVector::new(degree, knots.to_vec(), false).expect("valid"));
        let nurbs = |knots: Arc<KnotVector>, points: &[(f64, f64)]| {
            let points = points.iter().map(|&(x, y)| Vec2::new(x, y)).collect();
            PCurve::Nurbs2(Arc::new(NurbsCurve2::new(knots, points, Vec::new()).expect("regular")))
        };
        let quadratic = nurbs(
            knots(2, &[0.0, 0.0, 0.0, 2.0, 2.0, 2.0]),
            &[(0.0, 0.0), (1.0, 2.0), (4.0, 3.0)],
        );
        let cubic = nurbs(
            knots(3, &[0.0, 0.0, 0.0, 0.0, 1.0, 2.0, 2.0, 2.0, 2.0]),
            &[(0.0, 0.0), (1.0, 0.5), (1.5, 2.0), (3.0, 2.5), (4.0, 4.0)],
        );
        let quintic = nurbs(
            knots(5, &[0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 2.0, 2.0, 2.0, 2.0, 2.0, 2.0]),
            &[(0.0, 0.0), (1.0, 0.5), (1.5, 2.0), (2.5, 2.2), (3.0, 3.5), (4.0, 4.0)],
        );
        let line = PCurve::Line2(Line2::new(Vec2::new(0.5, -1.0), Vec2::new(0.6, 0.8)));
        for curve in [line, quadratic, cubic, quintic] {
            assert!(curve.polynomial_degree().is_some());
            let spans = curve.spans(-1.5, 3.5);
            let integrand = |t: f64| {
                let d = curve.derivatives(t, 1);
                d.at(0).x * d.at(1).y
            };
            for span in spans.windows(2) {
                let area = area_of_spans(&curve, span, 0.0, TARGET).expect("exact");
                let adaptive = integral_by_spans(integrand, span, TARGET).expect("converges");
                assert!((area - adaptive).abs() <= 1e-10, "{span:?}: {area} against {adaptive}");
            }
        }
    }

    #[test]
    fn a_window_on_a_blend_surface_leaves_the_question_to_the_whole_plane() {
        // The round ends in u only at the extent of the model (or where its cross sections end): no window about its
        // face sees that end.
        let round = box_round();
        assert_eq!(
            lies_inside_a_loop(&round, round.search_window(Vec2::new(4.0, 0.2))),
            None
        );
        assert_eq!(lies_inside_a_loop(&round, Box2::unbounded()), Some(false));
    }
}
