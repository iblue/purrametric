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

use pm_geometry::{PCurveEval, Surface, SurfaceEval, SurfaceSide, periods_between, periods_from};
use pm_numerics::{
    Box2, Comparison, LINEAR_RESOLUTION, MODEL_EXTENT, Quadrature, TARGET_DIVISOR, Vec2, classify, compare_exact,
    larger_exact, same_parameter,
};
use pm_topology::{FaceRef, LaneRef, LoopRef};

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

/// See [`OrientedLoopRef::surrounds_face`]: the sign of the area by Green's theorem, ∮ u dv over the curves of the
/// lanes, each span of a curve integrated on its own, so that the integrand is smooth. Every span is integrated to the
/// target t, so the error of the sum is at most t times the number of spans; the sign is certain once the area
/// exceeds that, otherwise the target is refined.
pub(crate) fn surrounds_face(l: LoopRef<'_>) -> Option<bool> {
    if l.winding() != (0, 0) {
        return None;
    }
    let size = l.uv_box().area();
    let facing = l.face().facing();
    // An unbounded box (an infinite or NaN size) decides nothing.
    if !size.is_finite() {
        return None;
    }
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
        let (mut area, mut spans) = (0.0, 0.0);
        let lanes: Vec<LaneRef<'_>> = l.lanes().collect();
        for (k, &lane) in lanes.iter().enumerate() {
            let e = lane.edge();
            let pcurve = lane.pcurve();
            let mut along = 0.0;
            for span in pcurve.spans(e.t0(), e.t1()).windows(2) {
                let integrand = |t: f64| {
                    let d = pcurve.derivatives(t, 1);
                    d.at(0).x * d.at(1).y
                };
                along += Quadrature::integrate(integrand, span[0], span[1], target).ok()?;
                spans += 1.0;
            }
            area += along * sign::uv_tangent(facing, lane.direction());
            area += along_pole(lane, lanes[(k + 1) % lanes.len()]) * sign::normal(facing);
        }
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

/// The part of the integral of u dv around a loop on the way from the end of `lane` to the start of `next` along a pole
/// that contracts a parameter line, where they lie apart in (u, v) and the loop has no lane: the chord between them;
/// 0 where they meet. On the pole of a sphere or a cone v stays the same along it and so does the integral; a side of a
/// NURBS patch that is one point runs along v, and without it the area of the wedge came out negative.
fn along_pole(lane: LaneRef<'_>, next: LaneRef<'_>) -> f64 {
    let (from, to) = (lane.end_uv(), next.start_uv());
    let apart = !(same_parameter(from.x, to.x) && same_parameter(from.y, to.y));
    if apart && lane.face().surface().is_pole(from, LINEAR_RESOLUTION) {
        (from.x + to.x) / 2.0 * (to.y - from.y)
    } else {
        0.0
    }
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
///
/// Decision: asked over a window, with the whole plane only where the window and the area of a loop decide nothing
/// ([`outer_loop`]). The range of a blend surface in u ends only where its cross sections end or at the extent of the
/// model, and the whole domain cost the fits of all its chunks (40 for the round of a straight edge) to learn that it
/// ends. Rejected: deciding from the window alone that a face lies inside a loop where no end of the surface lies in
/// the window on either side of a direction that is not periodic, because a face reaching beyond its loops would need
/// the end of the surface as a loop, which would lie in a window about the loops. A face reaches a pole without a
/// loop: a sphere with one hole away from its poles has no end in the box of the loop, but the face lies outside it.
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
/// its chunks.
pub(crate) fn outer_loop(face: FaceRef<'_>) -> Option<usize> {
    let loops: Vec<LoopRef<'_>> = face.loops().collect();
    if loops.iter().any(|l| l.winding() != (0, 0)) {
        return None;
    }
    let last = loops.len().checked_sub(1)?;
    let surface = face.surface();
    let last_surrounds = || surrounds_face(loops[last]) == Some(true);
    (0..last).find(|&i| surrounds_face(loops[i]) == Some(true)).or_else(|| {
        let inside = match lies_inside_a_loop(surface, window(surface, loops[last])) {
            Some(inside) => inside || last_surrounds(),
            None => last_surrounds() || lies_inside_a_loop(surface, Box2::unbounded()) == Some(true),
        };
        inside.then_some(last)
    })
}

/// True if the chain of the curves of `l` in the parameter plane jumps along a pole somewhere: at a junction (the
/// last lane with the first too) whose lanes lie apart by other than whole periods in a periodic direction, at a pole
/// within the tolerance of the vertex there ([`Surface::is_pole`]). Every value of the coordinate that contracts at
/// a pole is the same point, so the chain may continue anywhere along it ([`LoopRef::is_aligned`]).
///
/// # Cost
/// Two evaluations of curves in the parameter plane per lane; the test for a pole at every junction whose lanes lie
/// apart by other than whole periods.
fn jumps_along_a_pole(l: LoopRef<'_>) -> bool {
    let surface = l.face().surface();
    let (pu, pv) = surface.periods();
    let whole = |g: f64, p: Option<f64>| p.is_none_or(|p| same_parameter(g, p * periods_between(0.0, g, p)));
    let lanes: Vec<LaneRef<'_>> = l.lanes().collect();
    lanes.iter().enumerate().any(|(k, lane)| {
        let next = lanes[(k + 1) % lanes.len()];
        let (end, gap) = (lane.end_uv(), next.start_uv() - lane.end_uv());
        let tol = lane.end_vertex().map_or(LINEAR_RESOLUTION, |v| v.tolerance());
        !(whole(gap.x, pu) && whole(gap.y, pv)) && surface.is_pole(end, tol)
    })
}

/// See [`OrientedFaceRef::uv_layout`].
pub(crate) fn uv_layout(face: FaceRef<'_>) -> UvLayout {
    let layout = placed(face);
    UvLayout {
        range: face.surface().held_at_poles(layout.range),
        ..layout
    }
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
    // others (a plane), the range is their union without asking which loop that is.
    if !surface.is_periodic() && surely_inside_a_loop(surface, loops[0]) {
        return UvLayout {
            range: union(&boxes),
            shifts,
        };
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
    // Moves loop `i` by whole periods along `d` so that the middle of its box lies in the period above `base`, the
    // lower end of the box of the loop it is placed against. The middle, not the end: the box of a curve may reach
    // beyond the curve (that of a NURBS is the box of its control points), and only the middle of a loop that lies
    // inside the other surely lies above that end.
    let mut place = |i: usize, d: usize, base: f64, boxes: &mut [Box2]| {
        if let Some(p) = period(d) {
            let middle = (boxes[i].min.component(d) + boxes[i].max.component(d)) / 2.0;
            let by = periods_from(middle, base, p) * p;
            let shift = Vec2::ZERO.with_component(d, by);
            shifts[i] = shifts[i] + shift;
            boxes[i] = Box2::new(boxes[i].min + shift, boxes[i].max + shift);
        }
    };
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
                place(i, o, base, &mut boxes);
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
        // Decision (the box of the curves along `d` was the range): the range was the other hemisphere, and no line
        // through it met the face. Rejected: winding numbers from the moves along the poles with the face on the
        // left, which no longer match the chain in the parameter plane that the area and the mesh of a face follow;
        // and growing every band whose box falls short of a period, which also grew the rings whose curves span it
        // up to the gaps at their vertices, a few 10⁻⁹, and changed the faces cut from them.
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
                        place(i, d, base, &mut boxes);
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

    use pm_geometry::{
        BlendSection, BlendStart, BlendSupport, BlendSurface, Cone, Curve, Cylinder, Frame, Law, Line, NormalSide,
        Plane, Sphere, Torus,
    };
    use pm_numerics::Vec3;

    use super::*;

    fn axis() -> Frame {
        Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame")
    }

    /// The round of radius 2 of the edge x in [0, 10] of a box (front y = 0, top z = 10), not folded.
    fn box_round() -> Surface {
        let top = Surface::Plane(Plane::new(
            Frame::new(Vec3::new(0.0, 0.0, 10.0), Vec3::Z, Vec3::X).expect("a frame"),
        ));
        let front = Surface::Plane(Plane::new(Frame::new(Vec3::ZERO, -Vec3::Y, Vec3::X).expect("a frame")));
        let edge = Curve::Line(Line::new(Vec3::new(0.0, 0.0, 10.0), Vec3::X));
        let seeds = [&front, &top].map(|s| s.uv_of(Vec3::new(0.0, 0.0, 10.0), Vec2::ZERO).expect("a plane"));
        let round = BlendSurface::new(
            BlendSupport::Surface(front, NormalSide::Negative),
            BlendSupport::Surface(top, NormalSide::Negative),
            Arc::new(BlendSection::Circular(Law::Constant(2.0))),
            edge,
            0.0,
            10.0,
            BlendStart::Edge(seeds),
        )
        .expect("a cross section everywhere");
        Surface::Blend(Arc::new(round))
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
