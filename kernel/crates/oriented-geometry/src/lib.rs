//! Oriented geometry: geometry evaluated in the orientation of the topology. The only place that applies `facing`
//! and `direction` to geometry; every layer above asks for the oriented quantity and gets the right sign without
//! applying the orientation itself.
//!
//! # Rules
//!
//! 1. **No decision with a tolerance.** The layer delivers values: points, tangents, normals, ranges; never "equal",
//!    "convex" or "inside", which belong to the face algorithms.
//! 2. **No state.** The methods are extensions of the handles of the topology, which store nothing. What is expensive
//!    (`uv_box` runs over all lanes of a face) the caller computes once and keeps.
//! 3. **The sign rule stands once**, in [`sign`], and nowhere else; created and planned faces use the same functions.
//!
//! | `facing` | `direction` | `tangent` | `normal` | `uv_tangent` | `normal_curvature` |
//! |---|---|---|---|---|---|
//! | `Outward` | `Along` | +curve′ | +normal of the surface | +pcurve′ | +κ_n of the surface |
//! | `Outward` | `Against` | −curve′ | +normal of the surface | −pcurve′ | +κ_n of the surface |
//! | `Inward` | `Along` | +curve′ | −normal of the surface | −pcurve′ | −κ_n of the surface |
//! | `Inward` | `Against` | −curve′ | −normal of the surface | +pcurve′ | −κ_n of the surface |
//!
//! Why `uv_tangent` is negated once more for `Inward`: the normal of the surface is ∂u × ∂v. Seen from its side the
//! (u, v) plane appears in its usual orientation, and left on the surface is left in (u, v). For `Inward` the normal of
//! the face is the opposite, the view comes from the other side, and left and right swap; so that "the face lies left
//! of the lane" holds in (u, v) too, the direction of travel is reversed there. The point-in-face test relies on that
//! and need not know `facing`.
//!
//! `t` is everywhere the parameter of the curve of the edge, which holds for the curve in the parameter plane too.
//! Points are `Vec3`. The point of a vertex is the getter of the topology's handle, because reading the stored point
//! involves no orientation.

mod sign;

use pm_geometry::{CurveEval, PCurve, PCurveEval, Surface, SurfaceEval};
use pm_numerics::{Box2, Vec2, Vec3};
use pm_topology::{Direction, EdgeRef, FaceRef, FaceSpecRef, Facing, LaneRef, LaneSpec, LoopRef, LoopSpec, World};

/// The extension of [`FaceRef`].
pub trait OrientedFaceRef {
    /// The normal of the face at (u, v): out of the material, on a sheet to the front side. The normal of the surface,
    /// negated for `Inward`.
    fn normal(self, uv: Vec2) -> Vec3;

    /// The point of the surface at (u, v), without orientation.
    fn point(self, uv: Vec2) -> Vec3;

    /// The (u, v) range of the face: the union of the boxes of the curves of its lanes over their ranges, unrolled
    /// (the curves of a loop form a chain). Without a loop the domain of the surface, a periodic direction over
    /// [0, P].
    ///
    /// # Cost
    /// O(lanes of the face), one box per lane.
    fn uv_box(self) -> Box2;

    /// The (u, v) range the planned loops `loops` would have on this face: the union of the boxes of the curves of
    /// their lanes over the ranges of their edges, as [`OrientedFaceRef::uv_box`]; without loops the domain of the
    /// surface.
    ///
    /// # Cost
    /// O(lanes of `loops`), one box per lane.
    fn spec_uv_box(self, loops: &[LoopSpec]) -> Box2;

    /// As [`OrientedLaneRef::uv_tangent`] for a lane that is yet to be inserted into this face: with the direction and
    /// the curve of `lane` and the facing of this face.
    fn spec_uv_tangent(self, lane: &LaneSpec, t: f64) -> Vec2;

    /// As [`OrientedLaneRef::uv_curvature`] for a lane that is yet to be inserted into this face.
    fn spec_uv_curvature(self, lane: &LaneSpec, t: f64) -> Option<f64>;

    /// True if counterclockwise in (u, v) is clockwise seen from the side the normal of the face points to, i.e. the
    /// face is `Inward`. For whoever builds geometry in the parameter plane and needs it counterclockwise seen from
    /// outside, e.g. triangles of a mesh.
    fn is_uv_mirrored(&self) -> bool;
}

/// The extension of [`FaceSpecRef`]: the same methods for a planned face, with its surface and facing.
pub trait OrientedFaceSpecRef {
    /// See [`OrientedFaceRef::normal`].
    fn normal(self, uv: Vec2) -> Vec3;

    /// See [`OrientedFaceRef::point`].
    fn point(self, uv: Vec2) -> Vec3;

    /// See [`OrientedFaceRef::uv_box`], over the curves of the planned lanes.
    fn uv_box(self) -> Box2;

    /// See [`OrientedFaceRef::spec_uv_tangent`]; for a planned face it holds for its own lanes too.
    fn spec_uv_tangent(self, lane: &LaneSpec, t: f64) -> Vec2;
}

/// The extension of [`LoopRef`].
pub trait OrientedLoopRef {
    /// The (u, v) range of the loop: the union of the boxes of the curves of its lanes over their ranges, unrolled.
    ///
    /// # Cost
    /// O(lanes of the loop), one box per lane.
    fn uv_box(self) -> Box2;
}

/// The extension of [`LaneRef`].
pub trait OrientedLaneRef {
    /// The tangent of the curve in the direction of travel: C′(t), negated for `Against`. Not normalized.
    fn tangent(self, t: f64) -> Vec3;

    /// The tangent of the curve in the parameter plane such that the face lies left in (u, v): pcurve′(t), negated for
    /// `Against`, once more for `Inward`.
    fn uv_tangent(self, t: f64) -> Vec2;

    /// The signed curvature of the curve in the parameter plane run in the direction of
    /// [`OrientedLaneRef::uv_tangent`], positive where it bends to the left: towards the face. Where two lanes leave a
    /// vertex along the same tangent, it tells which lies left of the other. Empty where pcurve′ vanishes.
    fn uv_curvature(self, t: f64) -> Option<f64>;

    /// The parameters at the start and the end of the lane in the direction [`OrientedLaneRef::uv_tangent`] points
    /// to: the range of the lane in its direction of travel, swapped for `Inward`. Addition: whoever walks a loop in
    /// the parameter plane with the face on the left (e.g. a tessellation) needs the order of the parameters, not only
    /// the tangent, and must not derive it from the sign rule again.
    fn uv_range(self) -> (f64, f64);

    /// The direction into the face, in the surface perpendicular to the lane: normal × tangent, with the normal of the
    /// face at pcurve(t). Left of the tangent, seen from the normal, is normal × tangent, and the face lies left.
    fn inward(self, t: f64) -> Vec3;

    /// The normal curvature of the surface of the face at pcurve(t) in the direction of the lane, for the normal of
    /// the face: the normal curvature of the surface for S_u × S_v, negated for `Inward`. Positive where the surface
    /// bends towards the normal of the face; a sphere of radius r with the normal outwards has −1/r. Independent of
    /// the direction, because the normal curvature is quadratic in the direction. Empty where the fundamental forms
    /// are (at a pole).
    ///
    /// # Preconditions
    /// pcurve′(t) is not zero.
    fn normal_curvature(self, t: f64) -> Option<f64>;

    /// The start in the direction of travel: C(t0) along the edge, C(t1) against it.
    fn start_point(self) -> Vec3;

    /// The end in the direction of travel: C(t1) along the edge, C(t0) against it.
    fn end_point(self) -> Vec3;
}

/// The extension of [`EdgeRef`].
pub trait OrientedEdgeRef {
    /// The point of the curve at t.
    fn point(self, t: f64) -> Vec3;

    /// C′(t), in the direction of the edge (rising parameter), without orientation. Not normalized.
    fn tangent(self, t: f64) -> Vec3;

    /// The length of the curve over the range of the edge.
    ///
    /// # Cost
    /// Closed form for lines and circles, an adaptive quadrature otherwise.
    fn length(self) -> f64;
}

/// The normal of a face on `surface` with `facing` at (u, v); shared by created and planned faces.
fn face_normal(surface: &Surface, facing: Facing, uv: Vec2) -> Vec3 {
    surface.normal(uv.x, uv.y) * sign::normal(facing)
}

/// The tangent in the parameter plane with the face on the left; shared by lanes and planned lanes.
fn face_uv_tangent(pcurve: &PCurve, facing: Facing, direction: Direction, t: f64) -> Vec2 {
    pcurve.derivative(t) * sign::uv_tangent(facing, direction)
}

/// The signed curvature of a pcurve in the parameter plane, run as [`face_uv_tangent`] runs it: running a curve the
/// other way turns its bends to the other side, so the curvature takes the sign of the tangent.
fn face_uv_curvature(pcurve: &PCurve, facing: Facing, direction: Direction, t: f64) -> Option<f64> {
    pcurve
        .derivatives(t, 2)
        .curvature()
        .map(|k| k * sign::uv_tangent(facing, direction))
}

/// The (u, v) range of a face from the curves of its lanes over their ranges; the domain of the surface without
/// lanes.
fn face_uv_box(surface: &Surface, pieces: impl Iterator<Item = Box2>) -> Box2 {
    let mut any = false;
    let mut b = Box2::empty();
    for piece in pieces {
        any = true;
        b = b.union(&piece);
    }
    if any {
        b
    } else {
        surface.principal_region(Box2::unbounded())
    }
}

impl OrientedFaceRef for FaceRef<'_> {
    fn normal(self, uv: Vec2) -> Vec3 {
        face_normal(self.surface(), self.facing(), uv)
    }

    fn point(self, uv: Vec2) -> Vec3 {
        self.surface().eval(uv.x, uv.y)
    }

    fn uv_box(self) -> Box2 {
        face_uv_box(self.surface(), self.loops().map(|l| l.uv_box()))
    }

    fn spec_uv_box(self, loops: &[LoopSpec]) -> Box2 {
        spec_uv_box(self.world(), self.surface(), loops)
    }

    fn spec_uv_tangent(self, lane: &LaneSpec, t: f64) -> Vec2 {
        face_uv_tangent(&lane.pcurve, self.facing(), lane.direction, t)
    }

    fn spec_uv_curvature(self, lane: &LaneSpec, t: f64) -> Option<f64> {
        face_uv_curvature(&lane.pcurve, self.facing(), lane.direction, t)
    }

    fn is_uv_mirrored(&self) -> bool {
        sign::normal(self.facing()) < 0.0
    }
}

/// The (u, v) range of planned loops on `surface`; shared by planned faces and the loops planned for a created face.
fn spec_uv_box(world: &World, surface: &Surface, loops: &[LoopSpec]) -> Box2 {
    let pieces = loops.iter().flat_map(|l| l.lanes.iter()).map(|lane| {
        let e = world.edge(lane.edge);
        lane.pcurve.bounding_box(e.t0(), e.t1())
    });
    face_uv_box(surface, pieces)
}

impl OrientedLoopRef for LoopRef<'_> {
    fn uv_box(self) -> Box2 {
        self.lanes().fold(Box2::empty(), |b, l| {
            let e = l.edge();
            b.union(&l.pcurve().bounding_box(e.t0(), e.t1()))
        })
    }
}

impl OrientedFaceSpecRef for FaceSpecRef<'_> {
    fn normal(self, uv: Vec2) -> Vec3 {
        face_normal(self.surface(), self.facing(), uv)
    }

    fn point(self, uv: Vec2) -> Vec3 {
        self.surface().eval(uv.x, uv.y)
    }

    fn uv_box(self) -> Box2 {
        spec_uv_box(self.world(), self.surface(), self.loops())
    }

    fn spec_uv_tangent(self, lane: &LaneSpec, t: f64) -> Vec2 {
        face_uv_tangent(&lane.pcurve, self.facing(), lane.direction, t)
    }
}

impl OrientedLaneRef for LaneRef<'_> {
    fn tangent(self, t: f64) -> Vec3 {
        self.edge().tangent(t) * sign::tangent(self.direction())
    }

    fn uv_tangent(self, t: f64) -> Vec2 {
        face_uv_tangent(self.pcurve(), self.face().facing(), self.direction(), t)
    }

    fn uv_curvature(self, t: f64) -> Option<f64> {
        face_uv_curvature(self.pcurve(), self.face().facing(), self.direction(), t)
    }

    fn uv_range(self) -> (f64, f64) {
        let (start, end) = self.range();
        if sign::normal(self.face().facing()) < 0.0 {
            (end, start)
        } else {
            (start, end)
        }
    }

    fn inward(self, t: f64) -> Vec3 {
        let uv = self.pcurve().eval(t);
        self.face().normal(uv).cross(self.tangent(t))
    }

    fn normal_curvature(self, t: f64) -> Option<f64> {
        let d = self.pcurve().derivatives(t, 1);
        let (uv, direction) = (d.at(0), d.at(1));
        let forms = self.face().surface().derivatives(uv.x, uv.y, 2).fundamental_forms()?;
        Some(forms.normal_curvature(direction) * sign::curvature(self.face().facing()))
    }

    fn start_point(self) -> Vec3 {
        self.edge().point(self.range().0)
    }

    fn end_point(self) -> Vec3 {
        self.edge().point(self.range().1)
    }
}

impl OrientedEdgeRef for EdgeRef<'_> {
    fn point(self, t: f64) -> Vec3 {
        self.curve().eval(t)
    }

    fn tangent(self, t: f64) -> Vec3 {
        self.curve().derivative(t)
    }

    fn length(self) -> f64 {
        self.curve()
            .length(self.t0(), self.t1())
            .expect("the length of an analytic curve over a finite range converges")
    }
}

/// The extensions of this layer, to import with `use pm_oriented_geometry::prelude::*`.
pub mod prelude {
    pub use crate::{OrientedEdgeRef, OrientedFaceRef, OrientedFaceSpecRef, OrientedLaneRef, OrientedLoopRef};
}

#[cfg(test)]
mod tests;
