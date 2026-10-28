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

use pm_geometry::{PCurveEval, Surface, SurfaceEval, periods_from};
use pm_numerics::{Box2, LINEAR_RESOLUTION, MODEL_EXTENT, Quadrature, TARGET_DIVISOR, Vec2};
use pm_topology::{FaceRef, LoopRef};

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
    let mut target = LOOP_SIGN_FIRST_TARGET * size;
    // A NaN or infinite size (an unbounded box) fails the comparison and decides nothing.
    while target >= LOOP_SIGN_LAST_TARGET * size && target > 0.0 {
        let (mut area, mut spans) = (0.0, 0.0);
        for lane in l.lanes() {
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
        }
        if area.abs() > spans * target {
            return Some(area > 0.0);
        }
        target *= LOOP_SIGN_REFINEMENT;
    }
    None
}

/// Whether a face on `surface` whose loops do not wind surely lies inside one of them: a face is bounded, and in a
/// direction that is not periodic and in which the domain is unbounded it cannot reach beyond its loops (a plane, the
/// mantle of a cylinder or a cone). On a sphere, a torus or a bounded patch it can (the face around a hole).
fn lies_inside_a_loop(surface: &Surface) -> bool {
    let domain = surface.domain(Box2::unbounded()).range;
    let periods = surface.periods();
    let period = |d: usize| if d == 0 { periods.0 } else { periods.1 };
    (0..2).any(|d| period(d).is_none() && !(domain.min.component(d).is_finite() && domain.max.component(d).is_finite()))
}

/// See [`OrientedFaceRef::outer_loop`]. Where the face surely lies inside a loop ([`lies_inside_a_loop`]) the last
/// loop needs no test: if no other surrounds the face, it does.
pub(crate) fn outer_loop(face: FaceRef<'_>) -> Option<usize> {
    let loops: Vec<LoopRef<'_>> = face.loops().collect();
    if loops.iter().any(|l| l.winding() != (0, 0)) {
        return None;
    }
    let last = loops.len().checked_sub(1)?;
    (0..last)
        .find(|&i| surrounds_face(loops[i]) == Some(true))
        .or_else(|| (lies_inside_a_loop(face.surface()) || surrounds_face(loops[last]) == Some(true)).then_some(last))
}

/// See [`OrientedFaceRef::uv_layout`].
pub(crate) fn uv_layout(face: FaceRef<'_>) -> UvLayout {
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
    if periods == (None, None) && lies_inside_a_loop(surface) {
        return UvLayout {
            range: union(&boxes),
            shifts,
        };
    }
    let domain = surface.domain(Box2::unbounded()).range;
    let period = |d: usize| if d == 0 { periods.0 } else { periods.1 };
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
        let low = lower.map_or(domain.min.component(o), |l| boxes[l].min.component(o));
        let high = upper.map_or(domain.max.component(o), |u| boxes[u].max.component(o));
        let low = if low.is_finite() { low } else { all.min.component(o) };
        let high = if high.is_finite() { high } else { all.max.component(o) };
        Box2::new(all.min.with_component(o, low), all.max.with_component(o, high))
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
                    None if domain.min.component(d).is_finite() && domain.max.component(d).is_finite() => {
                        (domain.min.component(d), domain.max.component(d))
                    }
                    None => (all.min.component(d), all.max.component(d)),
                };
                let ((u0, u1), (v0, v1)) = (across(0), across(1));
                Box2::new(Vec2::new(u0, v0), Vec2::new(u1, v1))
            }
        }
    };
    UvLayout { shifts, range }
}
