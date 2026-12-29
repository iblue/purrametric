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
//! `uv_tangent` is negated once more for `Inward`: the normal of the surface is ∂u × ∂v. Seen from its side the
//! (u, v) plane appears in its usual orientation, and left on the surface is left in (u, v). For `Inward` the normal of
//! the face is the opposite, the view comes from the other side, and left and right swap; so that "the face lies left
//! of the lane" holds in (u, v) too, the direction of travel is reversed there. The point-in-face test relies on that
//! and need not know `facing`.
//!
//! `t` is everywhere the parameter of the curve of the edge, which holds for the curve in the parameter plane too.
//! Points are `Vec3`. The point of a vertex is the getter of the topology's handle, because reading the stored point
//! involves no orientation.

#![cfg_attr(dylint_lib = "float_comparison", deny(float_comparison))]

mod closure;
mod layout;
mod planned;
mod sign;

use std::f64::consts::TAU;

use pm_geometry::{
    CurveEval, Frame, PCurve, PCurveEval, SidePiece, Surface, SurfaceDerivatives, SurfaceEval, representative_from,
};
use pm_numerics::{Box2, Box3, LINEAR_RESOLUTION, SolveError, Vec2, Vec3, larger_exact, part_bound, smaller_exact};
use pm_topology::{
    Direction, EdgeRef, FaceId, FaceRef, Facing, GenusError, LaneRef, LaneSpec, LoopRef, LoopSpec, ShellRef, World,
};

/// The places along an edge, besides its start, at which the normals of its faces are compared to decide whether they
/// join smoothly ([`OrientedLaneRef::meets_smoothly`]): the ends, the middle and the quarters, where two analytic
/// surfaces that agree at the ends and in the middle may still part. Depends on nothing else.
pub const NORMAL_PLACES: usize = 4;

pub use closure::SmoothNeighbours;
pub use planned::PlannedFace;

pub use layout::{LOOP_SIGN_FIRST_TARGET, LOOP_SIGN_LAST_TARGET, LOOP_SIGN_REFINEMENT, UvLayout, bounds_from_below};

/// The extension of [`Facing`]: the sign it gives to the normal. It exists for what has a facing but no face yet
/// (a planned piece of a face) and for whoever holds a facing and the normal of a surface.
pub trait OrientedFacing {
    /// +1 for `Outward`, −1 for `Inward`: the sign of the normal of the face against the normal of the surface, as
    /// the normal of [`OrientedFaceRef::normal`] takes it. Multiplying by it is exact.
    ///
    /// # Cost
    /// O(1).
    fn normal_sign(self) -> f64;
}

impl OrientedFacing for Facing {
    fn normal_sign(self) -> f64 {
        sign::normal(self)
    }
}

/// The extension of [`ShellRef`].
pub trait OrientedShellRef {
    /// A conservative box of the shell in space: the union of the boxes of its faces
    /// ([`OrientedFaceRef::space_box`]); empty for a shell without faces.
    ///
    /// # Cost
    /// O(lanes of the shell), no allocation besides that of the ranges of the faces.
    fn space_box(self) -> Box3;

    /// The genus of the shell: the Euler–Poincaré formula of the topology ([`ShellRef::genus_by`]) with the one
    /// decision whether a loop of winding (0, 0) bounds its face from outside, the sign of the area it encloses with
    /// the face on its left ([`OrientedLoopRef::surrounds_face`]).
    ///
    /// # Errors
    /// [`GenusError::UndecidedLoop`] for a loop whose sign [`OrientedLoopRef::surrounds_face`] leaves open (too thin,
    /// or a quadrature that does not converge); [`GenusError::Characteristic`] if the formula yields no genus.
    ///
    /// # Cost
    /// That of [`ShellRef::genus_by`], plus [`OrientedLoopRef::surrounds_face`] per loop of winding (0, 0) on a
    /// surface periodic in both directions.
    fn genus(self) -> Result<usize, GenusError>;
}

/// A conservative box in space of `faces` together, e.g. of the faces of a body: the union of their boxes
/// ([`OrientedFaceRef::space_box`]); empty without faces.
///
/// # Cost
/// O(lanes of `faces`), no allocation besides that of the ranges of the faces.
pub fn faces_space_box<'w>(faces: impl IntoIterator<Item = FaceRef<'w>>) -> Box3 {
    faces.into_iter().fold(Box3::empty(), |b, f| b.union(&f.space_box()))
}

/// Encloses a set of Faces in local coordinates by taking the extent of each Face
/// along each axis of the frame. The empty set has an empty box.
///
/// # Parameters
/// - `faces` supplies the Faces to enclose.
/// - `frame` gives the local origin and orthonormal directions.
///
/// # Preconditions
/// Each Face has a Loop or is bounded over its parameter box.
///
/// # Cost
/// Three calls of [`OrientedFaceRef::extent_along`] per Face and constant extra space.
///
/// # Examples
/// ```
/// use pm_geometry::Frame;
/// use pm_oriented_geometry::faces_box_in;
/// use pm_topology::BodyRef;
/// use pm_numerics::Box3;
///
/// fn local_bounds(body: BodyRef<'_>, frame: &Frame) -> Box3 {
///     faces_box_in(body.faces(), frame)
/// }
/// ```
pub fn faces_box_in<'w>(faces: impl IntoIterator<Item = FaceRef<'w>>, frame: &Frame) -> Box3 {
    let axes = [frame.x(), frame.y(), frame.z()];
    let origin = axes.map(|axis| frame.origin().dot(axis));
    faces.into_iter().fold(Box3::empty(), |bounds, face| {
        let spans = axes.map(|axis| face.extent_along(axis));
        let min = std::array::from_fn::<_, 3, _>(|i| spans[i].0 - origin[i]);
        let max = std::array::from_fn::<_, 3, _>(|i| spans[i].1 - origin[i]);
        bounds.union(&Box3::new(min.into(), max.into()))
    })
}

impl OrientedShellRef for ShellRef<'_> {
    fn space_box(self) -> Box3 {
        faces_space_box(self.faces())
    }

    fn genus(self) -> Result<usize, GenusError> {
        self.genus_by(|l| l.surrounds_face())
    }
}

/// The extension of [`FaceRef`].
pub trait OrientedFaceRef {
    /// The normal of the face at (u, v): out of the material, on a sheet to the front side. The normal of the surface,
    /// negated for `Inward`.
    fn normal(self, uv: Vec2) -> Vec3;

    /// The point of the surface at (u, v), without orientation.
    fn point(self, uv: Vec2) -> Vec3;

    /// The normal curvature of the surface of the face at (u, v) in the direction `direction` of space, for the
    /// normal of the face as for [`OrientedLaneRef::normal_curvature`]: positive where the surface bends towards the
    /// normal of the face. Only the part of `direction` in the tangent plane counts, as its change of the parameters
    /// ([`pm_geometry::SurfaceDerivatives::parameters_of`]). Of two faces tangent at a point it tells which one bends
    /// away from the other in that direction; [`OrientedLaneRef::normal_curvature_across`] is the same across a lane.
    /// Empty where the fundamental forms are (at a pole).
    ///
    /// # Preconditions
    /// `direction` has a part in the tangent plane at (u, v).
    ///
    /// # Cost
    /// One evaluation of the second derivatives of the surface.
    fn normal_curvature_in(self, uv: Vec2, direction: Vec3) -> Option<f64>;

    /// The (u, v) range of the face: the range of its layout ([`OrientedFaceRef::uv_layout`]), the box of its loops
    /// in the copy in which they bound it together, extended where it reaches beyond them (over a period, to a pole).
    /// Without a loop the domain of the surface, a periodic direction over [0, P].
    ///
    /// # Cost
    /// As [`OrientedFaceRef::uv_layout`].
    fn uv_box(self) -> Box2;

    /// Where the face lies in the parameter plane: per loop the shift by whole periods into the copy in which the
    /// loops bound the face together, and the range the face covers there. On a band (loops that wind) the loops are
    /// placed across it above the one that bounds the face from below, and the face reaches to the end of the domain
    /// where a bounding loop is missing; with loops that do not wind the face lies inside its outer loop
    /// ([`OrientedFaceRef::outer_loop`]), with the others in its copy, or, inside none, covers a whole period or
    /// the whole domain. Without a periodic direction the shifts are 0 and the range is the box of the loops.
    ///
    /// The region of a face in the parameter plane was decided by every algorithm that needs it; now once.
    ///
    /// # Cost
    /// O(lanes of the face), one box per lane; on a periodic or bounded surface with loops that do not wind, that of
    /// [`OrientedFaceRef::outer_loop`].
    fn uv_layout(self) -> UvLayout;

    /// The loop the face lies inside, as its place among the loops of the face ([`FaceRef::loops`]): on a face whose
    /// loops do not wind, the one that surrounds it ([`OrientedLoopRef::surrounds_face`]). Empty if a loop winds (a
    /// band lies between loops), if the face has no loop, and if it reaches beyond all of its loops (the face around a
    /// hole on a sphere, a torus or a bounded patch).
    ///
    /// # Cost
    /// The windings of the loops; then the sign of the area per loop until the outer one, except for the last loop
    /// where the face cannot reach beyond its loops (a plane, the mantle of a cylinder or a cone): a single loop there
    /// costs nothing more.
    fn outer_loop(self) -> Option<usize>;

    /// The loops each of which bounds a disc of the surface of the face on the side away from the face, as their places
    /// among the loops of the face ([`FaceRef::loops`]), ascending: once such a loop is gone, the face covers that
    /// disc. By the topology of the surface:
    ///
    /// | The face | Its loops that bound a disc away from it |
    /// |---|---|
    /// | lies inside one of its loops (a plane, a patch of a cylinder, a torus or a bounded patch) | every other loop that does not wind |
    /// | lies inside one of its loops on a closed surface (a patch of a sphere) | every loop: the rest of a sphere is a disc too |
    /// | reaches beyond all its loops, none of which winds (a ball or a torus with holes) | every loop |
    /// | lies beside a loop that winds around a pole (a sphere, the mantle of a cone) | that loop where the face lies on the far side of it from the pole: it bounds the cap at the pole |
    /// | lies between loops that wind on a surface open or periodic across them (the mantle of a cylinder, a band around a torus) | no loop that winds; a loop that does not wind and does not surround the face (a hole in the wall) |
    ///
    /// A loop whose area leaves undecided which side the face lies on ([`OrientedLoopRef::surrounds_face`]) is none.
    ///
    /// # Returns
    /// The places of those loops; empty for a face without loops.
    ///
    /// # Cost
    /// The windings of the loops; the sign of the area of every loop that does not wind; the domain of the surface over
    /// the whole plane for a loop that winds and for one that surrounds its face on a surface periodic in one
    /// direction.
    ///
    /// # Examples
    /// ```
    /// use std::f64::consts::TAU;
    ///
    /// use pm_geometry::{Circle, Circle2, Curve, Frame, Frame2, PCurve, Plane, Surface};
    /// use pm_naming::{Name, Token};
    /// use pm_numerics::{Vec2, Vec3};
    /// use pm_oriented_geometry::prelude::*;
    /// use pm_topology::{BodyKind, Direction, Facing, LaneSpec, LoopSpec, World};
    ///
    /// // An annulus on the ground plane between the circles of radius 3 and 1: its outer circle bounds the rest of the
    /// // plane, no disc; its inner circle bounds the disc of radius 1 away from it.
    /// let mut world = World::new();
    /// let body = world.add_body(BodyKind::Sheet, Name::numbered(None, Token::Extrude, 1));
    /// let shell = world.add_shell(body);
    /// let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame");
    /// let mut circle = |r: f64, direction: Direction| {
    ///     let edge = world.add_edge(Curve::Circle(Circle::new(frame, r)), 0.0, TAU, None, None, None, None);
    ///     let pcurve = PCurve::Circle2(Circle2::new(Frame2::new(Vec2::ZERO, Vec2::X, Vec2::Y), r));
    ///     LoopSpec { lanes: vec![LaneSpec { edge, direction, pcurve }] }
    /// };
    /// let loops = vec![circle(3.0, Direction::Along), circle(1.0, Direction::Against)];
    /// let plane = Surface::Plane(Plane::new(frame));
    /// let name = Name::numbered(None, Token::Extrude, 2);
    /// let annulus = world.add_face(shell, plane, Facing::Outward, name, None, loops);
    /// assert_eq!(world.face(annulus).disc_loops(), vec![1]);
    /// ```
    fn disc_loops(self) -> Vec<usize>;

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

    /// Whether the windings of the loops of the face ([`LoopRef::winding`]) add up to none on a surface that repeats
    /// along both parameters ([`pm_geometry::Surface::is_doubly_periodic`]), as those of the loops around any region of
    /// it do: a face on a torus with a single loop around its tube bounds nothing, the other end of its piece of tube
    /// is missing.
    /// True without a question on every other surface, whose poles, ends and open directions bound a region with
    /// what the loops leave open.
    ///
    /// # Preconditions
    /// The loops are aligned ([`LoopRef::is_aligned`]).
    ///
    /// # Cost
    /// That of the windings on a surface that repeats along both parameters, otherwise O(1).
    fn windings_cancel(self) -> bool;

    /// A conservative box of the face in space: the box of its surface over its (u, v) range
    /// ([`OrientedFaceRef::uv_box`]). It encloses the piece of the surface over the whole rectangle of the range,
    /// more than the face, and is deterministic, because the box of a surface is computed from its stored data.
    ///
    /// # Cost
    /// O(lanes of the face) for the range, O(1) for the box of an analytic surface.
    fn space_box(self) -> Box3;

    /// The least and the largest p · `d` over the points p of the face: those of its edges, where its surface is
    /// nowhere perpendicular to `d` and so has no extremum inside its loops; otherwise those of its surface over its
    /// box, which enclose them (exact for a plane perpendicular to `d`). Closer than the box of the face seen along
    /// `d` ([`OrientedFaceRef::space_box`]), whose corners lie beyond the face.
    ///
    /// # Preconditions
    /// `d` has length 1; the face has a loop, or a surface that is bounded over its box.
    ///
    /// # Cost
    /// A normal cone of the surface and per edge the extent of its curve; otherwise one extent of the surface.
    fn extent_along(self, d: Vec3) -> (f64, f64);
}

/// The extension of [`LoopRef`].
pub trait OrientedLoopRef {
    /// The (u, v) range of the loop: the union of the boxes of the curves of its lanes over their ranges, unrolled.
    ///
    /// # Cost
    /// O(lanes of the loop), one box per lane.
    fn uv_box(self) -> Box2;

    /// The winding numbers of the loop run with the face on its left in (u, v): those of [`LoopRef::winding`],
    /// negated where the face is seen mirrored ([`OrientedFaceRef::is_uv_mirrored`]).
    ///
    /// # Cost
    /// As [`LoopRef::winding`].
    fn uv_winding(self) -> (i32, i32);

    /// Whether the face lies inside the loop in (u, v): true for the outer loop of a disc, false for a hole, by the
    /// sign of the area the loop encloses run with the face on its left. Empty for a loop that winds, which encloses
    /// nothing, for a loop whose area is too small for a certain sign (below [`LOOP_SIGN_LAST_TARGET`] of its box,
    /// degenerate), and if a quadrature does not converge. The walk
    /// includes the chord between each pair of successive PCurve ends.
    ///
    /// # Cost
    /// Per span of each lane, where its curve is a polynomial of degree p (a line, a NURBS curve without weights), p
    /// evaluations of the curve and its derivative, which integrate it exactly; otherwise an adaptive quadrature to
    /// [`LOOP_SIGN_FIRST_TARGET`] of the area of the box of the loop, usually one rule per span. Again for every
    /// refinement by [`LOOP_SIGN_REFINEMENT`] while the sign is not certain.
    fn surrounds_face(self) -> Option<bool>;

    /// The area the loop encloses in (u, v), run with the face on its left, and the centroid of that area: positive
    /// for the outer loop of a disc, negative for a hole, by Green's theorem over the curves of its lanes and the
    /// chords joining them at Vertices and poles, as for [`OrientedLoopRef::surrounds_face`]. On a plane, whose parametrization
    /// is the frame of the plane, the point of the centroid is the centroid in space, e.g. of the section of a loft.
    ///
    /// # Parameters
    /// - `target`: the accuracy of each integral per span of a lane, relative to the square of the diagonal of the box
    ///   of the loop (the integrals are taken in units of that diagonal). The centroid is good to about that times
    ///   the number of spans, times the diagonal over the area in units of the diagonal.
    ///
    /// # Returns
    /// The signed area and the centroid, in the parameter plane.
    ///
    /// # Preconditions
    /// The loop does not wind ([`pm_topology::LoopRef::winding`] is (0, 0)) and encloses an area beyond the accuracy of
    /// its integral; `target` > 0.
    ///
    /// # Errors
    /// [`SolveError::NotConverged`] if the quadrature of a span does not converge.
    ///
    /// # Cost
    /// An adaptive quadrature over each span of each lane, three integrals per evaluation of a curve; one allocation.
    fn uv_area_centroid(self, target: f64) -> Result<(f64, Vec2), SolveError>;
}

/// The extension of [`LaneRef`].
pub trait OrientedLaneRef {
    /// The PCurve on the interval of the Edge, traversed in the direction of this Lane.
    ///
    /// # Cost
    /// One clone of the PCurve.
    fn side_piece(self) -> SidePiece;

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
    /// to: the range of the lane in its direction of travel, swapped for `Inward`. Whoever walks a loop in
    /// the parameter plane with the face on the left (e.g. a tessellation) needs the order of the parameters, not only
    /// the tangent, and must not derive it from the sign rule again.
    fn uv_range(self) -> (f64, f64);

    /// The normal of the face at pcurve(t): out of the material, as [`OrientedFaceRef::normal`]. Fills a gap: whoever
    /// looks at an edge from its faces (e.g. the direction between the two faces of an edge) needs the normal of each
    /// face at a point of the edge, and the parameter on the edge is the parameter of the lane's pcurve.
    fn normal(self, t: f64) -> Vec3;

    /// True if the faces of this lane and of `other`, a lane of the same edge, join smoothly along it for a lever of
    /// `lever`: the edge is stored as smooth, or the normals of both faces ([`OrientedLaneRef::normal`]) agree at
    /// [`NORMAL_PLACES`] + 1 places of it, ends included, within the linear resolution over the lever (angle times
    /// lever). Any two normals agree for a lever of zero. E.g. an offset by up to the lever moves a point on either
    /// face to one place, or a flat laid out across the edge over the lever bends there within the resolution.
    ///
    /// # Preconditions
    /// `other` is a lane of the edge of this lane.
    ///
    /// # Cost
    /// O(1) for an edge stored as smooth; otherwise two normals per place.
    fn meets_smoothly(self, other: LaneRef<'_>, lever: f64) -> bool;

    /// The direction into the face, in the surface perpendicular to the lane: normal × tangent, with the normal of the
    /// face at pcurve(t) ([`OrientedLaneRef::normal`]). Left of the tangent, seen from the normal, is normal × tangent,
    /// and the face lies left.
    fn inward(self, t: f64) -> Vec3;

    /// The angle about the lane at t from the face to the direction `d`, turning into the material of the face
    /// (against its normal): 0 along [`OrientedLaneRef::inward`], π/2 against the normal, in [0, 2π). Only the part of
    /// `d` perpendicular to the lane counts. Where several faces meet along one line, the face whose inward direction
    /// makes the smallest angle is the first that the material of this face reaches: both bound the same wedge.
    ///
    /// The boolean pairs the faces at a line where two solids touch by these wedges.
    ///
    /// # Preconditions
    /// The tangent of the lane at t is not zero.
    fn material_angle(self, t: f64, d: Vec3) -> f64;

    /// The normal curvature of the surface of the face at pcurve(t) in the direction of the lane, for the normal of
    /// the face: the normal curvature of the surface for S_u × S_v, negated for `Inward`. Positive where the surface
    /// bends towards the normal of the face; a sphere of radius r with the normal outwards has −1/r. Independent of
    /// the direction, because the normal curvature is quadratic in the direction. Empty where the fundamental forms
    /// are (at a pole).
    ///
    /// # Preconditions
    /// pcurve′(t) is not zero.
    fn normal_curvature(self, t: f64) -> Option<f64>;

    /// Whether the face lies to the left of the curve of the lane in the parameter plane, u to the right and v up, the
    /// curve run by rising parameter: where [`OrientedLaneRef::uv_tangent`] is pcurve′ itself, not its opposite.
    fn lies_left_in_uv(self) -> bool;

    /// The derivatives of the surface of the face at the place of the lane at `t`, up to `order`, as the face has them
    /// on its own side of the edge. Where the edge runs along a line across which a derivative of the surface jumps,
    /// the end of the knots of a NURBS or a knot inside it, the stored curve in the parameter plane wanders to both
    /// sides of that line by up to twice the tolerance of the edge; the derivatives are those of the side the face
    /// lies on at every `t` ([`Surface::beside_curve`]). Whoever compares or continues the derivatives of a face at its
    /// edge asks for them here, not at pcurve(t).
    ///
    /// # Parameters
    /// - `t`: the parameter of the edge.
    /// - `order`: the highest order of the derivatives.
    ///
    /// # Preconditions
    /// `t` lies in the range of the edge; 1 ≤ `order` ≤ [`pm_geometry::MAX_DERIVATIVE_ORDER`].
    ///
    /// # Cost
    /// The first derivatives at pcurve(t), the lines of the surface about it ([`Surface::joints_in`]), and the
    /// derivatives asked for.
    fn own_derivatives(self, t: f64, order: usize) -> SurfaceDerivatives;

    /// The normal curvature of the surface of the face at pcurve(t) across the lane, perpendicular to it in the
    /// surface, for the normal of the face as for [`OrientedLaneRef::normal_curvature`]. Of two faces tangent along an
    /// edge it tells which one bends away from the other.
    ///
    /// The boolean tells a wedge of no angle from one of a full turn by it, which tangent planes do not tell.
    ///
    /// # Preconditions
    /// pcurve′(t) is not zero.
    ///
    /// # Cost
    /// One evaluation of the second derivatives of the surface.
    fn normal_curvature_across(self, t: f64) -> Option<f64>;

    /// The start in the direction of travel: C(t0) along the edge, C(t1) against it.
    fn start_point(self) -> Vec3;

    /// The end in the direction of travel: C(t1) along the edge, C(t0) against it.
    fn end_point(self) -> Vec3;
}

/// The extension of [`World`].
pub trait OrientedWorld {
    /// The smooth closure of the faces `faces`: every face joined to them through a chain of edges along which their
    /// faces meet smoothly ([`OrientedLaneRef::meets_smoothly`]) for the lever of the diagonal of the box of the shells
    /// of `faces` ([`OrientedShellRef::space_box`]), the faces one edge away first, in the order of `faces` and of the
    /// lanes of each face. E.g. the rounds and walls a draft with propagation drafts along with the faces chosen, or
    /// the faces a sketch on faces can take next.
    ///
    /// # Parameters
    /// - `faces`: the faces to start from.
    ///
    /// # Returns
    /// The faces joined to `faces`, split into those one edge away and all ([`SmoothNeighbours`]); none for no faces.
    ///
    /// # Preconditions
    /// Every face of `faces` lives in the world.
    ///
    /// # Cost
    /// O(lanes of the shells of `faces`) for their box; O(lanes of the faces reached), each edge not stored as smooth
    /// with the normals of [`OrientedLaneRef::meets_smoothly`]; a set of the faces visited and a queue of them.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Curve, Frame, Line, Line2, PCurve, Plane, Surface};
    /// use pm_naming::{Name, Token};
    /// use pm_numerics::{Vec2, Vec3};
    /// use pm_oriented_geometry::prelude::*;
    /// use pm_topology::{BodyKind, Direction, Facing, LaneSpec, LoopSpec, World};
    ///
    /// // Two unit squares side by side on the ground plane, a sheet: each is the other's closure.
    /// let mut world = World::new();
    /// let body = world.add_body(BodyKind::Sheet, Name::numbered(None, Token::Extrude, 1));
    /// let shell = world.add_shell(body);
    /// let ground = Surface::Plane(Plane::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame")));
    /// let corner = |x: f64, y: f64| Vec3::new(x, y, 0.0);
    /// let v: Vec<_> = [(0.0, 0.0), (1.0, 0.0), (2.0, 0.0), (2.0, 1.0), (1.0, 1.0), (0.0, 1.0)]
    ///     .map(|(x, y)| world.add_vertex(corner(x, y), None, None))
    ///     .to_vec();
    /// let p: Vec<Vec3> = [(0.0, 0.0), (1.0, 0.0), (2.0, 0.0), (2.0, 1.0), (1.0, 1.0), (0.0, 1.0)]
    ///     .map(|(x, y)| corner(x, y))
    ///     .to_vec();
    /// // The edges from vertex i to vertex j, along the line between them over its length.
    /// let mut edge = |i: usize, j: usize| {
    ///     let line = Line::new(p[i], (p[j] - p[i]).normalized().expect("apart"));
    ///     world.add_edge(Curve::Line(line), 0.0, p[i].dist(p[j]), Some(v[i]), Some(v[j]), None, None)
    /// };
    /// let edges = [edge(0, 1), edge(1, 2), edge(2, 3), edge(3, 4), edge(4, 5), edge(5, 0), edge(1, 4)];
    /// let lane = |k: usize, i: usize, j: usize, direction: Direction| {
    ///     let d = p[j] - p[i];
    ///     let pcurve = PCurve::Line2(Line2::new(Vec2::new(p[i].x, p[i].y), Vec2::new(d.x, d.y) * (1.0 / d.length())));
    ///     LaneSpec { edge: edges[k], direction, pcurve }
    /// };
    /// use Direction::{Against, Along};
    /// let left = vec![lane(0, 0, 1, Along), lane(6, 1, 4, Along), lane(4, 4, 5, Along), lane(5, 5, 0, Along)];
    /// let right = vec![lane(1, 1, 2, Along), lane(2, 2, 3, Along), lane(3, 3, 4, Along), lane(6, 1, 4, Against)];
    /// let name = Name::numbered(None, Token::Extrude, 2);
    /// let a = world.add_face(shell, ground.clone(), Facing::Outward, name.clone(), None, vec![LoopSpec { lanes: left }]);
    /// let b = world.add_face(shell, ground, Facing::Outward, name, None, vec![LoopSpec { lanes: right }]);
    /// let closure = world.smooth_closure(&[a]);
    /// assert_eq!((closure.adjacent, closure.reachable), (vec![b], vec![b]));
    /// assert!(world.smooth_closure(&[a, b]).reachable.is_empty());
    /// ```
    fn smooth_closure(&self, faces: &[FaceId]) -> SmoothNeighbours;
}

impl OrientedWorld for World {
    fn smooth_closure(&self, faces: &[FaceId]) -> SmoothNeighbours {
        closure::smooth_closure(self, faces)
    }
}

/// The extension of [`EdgeRef`].
pub trait OrientedEdgeRef {
    /// The point of the curve at t.
    fn point(self, t: f64) -> Vec3;

    /// C′(t), in the direction of the edge (rising parameter), without orientation. Not normalized.
    fn tangent(self, t: f64) -> Vec3;

    /// The tangent of the curve at t in the direction of travel `direction`: C′(t), negated for `Against`. Not
    /// normalized. What [`OrientedLaneRef::tangent`] is for a lane, for a run through the edge that is no lane, e.g. a
    /// step of a contour of curves.
    ///
    /// # Parameters
    /// - `direction`: the direction in which the edge is run.
    /// - `t`: the parameter of the curve.
    ///
    /// # Returns
    /// The derivative of the curve at `t`, pointing the way of travel.
    ///
    /// # Cost
    /// One evaluation of the derivative.
    fn tangent_along(self, direction: Direction, t: f64) -> Vec3;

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

    fn normal_curvature_in(self, uv: Vec2, direction: Vec3) -> Option<f64> {
        let d = self.surface().derivatives(uv.x, uv.y, 2);
        let forms = d.fundamental_forms()?;
        let rate = d.parameters_of(direction)?;
        Some(forms.normal_curvature(rate) * sign::curvature(self.facing()))
    }

    fn uv_box(self) -> Box2 {
        self.uv_layout().range
    }

    fn outer_loop(self) -> Option<usize> {
        layout::outer_loop(self)
    }

    fn disc_loops(self) -> Vec<usize> {
        layout::disc_loops(self)
    }

    fn uv_layout(self) -> UvLayout {
        layout::uv_layout(self)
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
        self.facing() == Facing::Inward
    }

    fn windings_cancel(self) -> bool {
        !self.surface().is_doubly_periodic()
            || self
                .loops()
                .map(|l| l.winding())
                .fold((0, 0), |sum, w| (sum.0 + w.0, sum.1 + w.1))
                == (0, 0)
    }

    fn space_box(self) -> Box3 {
        self.surface().bounding_box(self.uv_box())
    }

    fn extent_along(self, d: Vec3) -> (f64, f64) {
        let (surface, region) = (self.surface(), self.uv_box());
        let cone = surface.normal_cone(region);
        if self.lanes().next().is_none() || cone.contains(d) || cone.contains(-d) {
            return surface.extent_along(region, d);
        }
        self.lanes()
            .map(|lane| {
                let edge = lane.edge();
                edge.curve().extent_along(edge.t0(), edge.t1(), d)
            })
            .reduce(|a, b| {
                (
                    smaller_exact(a.0, b.0, "the least of the extents of the edges of one face"),
                    larger_exact(a.1, b.1, "the largest of the extents of the edges of one face"),
                )
            })
            .expect("the face has a lane")
    }
}

/// The (u, v) range of planned loops on `surface`, the loops planned for a created face.
fn spec_uv_box(world: &World, surface: &Surface, loops: &[LoopSpec]) -> Box2 {
    let pieces = loops.iter().flat_map(|l| l.lanes.iter()).map(|lane| lane.uv_box(world));
    face_uv_box(surface, pieces)
}

impl OrientedLoopRef for LoopRef<'_> {
    fn uv_box(self) -> Box2 {
        self.lanes().fold(Box2::empty(), |b, l| b.union(&l.uv_box()))
    }

    fn uv_winding(self) -> (i32, i32) {
        layout::uv_winding(self)
    }

    fn surrounds_face(self) -> Option<bool> {
        layout::surrounds_face(self)
    }

    fn uv_area_centroid(self, target: f64) -> Result<(f64, Vec2), SolveError> {
        layout::uv_area_centroid(self, target)
    }
}

impl OrientedLaneRef for LaneRef<'_> {
    fn side_piece(self) -> SidePiece {
        let edge = self.edge();
        SidePiece {
            curve: self.pcurve().clone(),
            t0: edge.t0(),
            t1: edge.t1(),
            reversed: self.direction() == Direction::Against,
        }
    }

    fn tangent(self, t: f64) -> Vec3 {
        self.edge().tangent_along(self.direction(), t)
    }

    fn uv_tangent(self, t: f64) -> Vec2 {
        face_uv_tangent(self.pcurve(), self.face().facing(), self.direction(), t)
    }

    fn uv_curvature(self, t: f64) -> Option<f64> {
        face_uv_curvature(self.pcurve(), self.face().facing(), self.direction(), t)
    }

    fn uv_range(self) -> (f64, f64) {
        let (start, end) = self.range();
        if self.face().is_uv_mirrored() {
            (end, start)
        } else {
            (start, end)
        }
    }

    fn normal(self, t: f64) -> Vec3 {
        self.face().normal(self.pcurve().eval(t))
    }

    fn inward(self, t: f64) -> Vec3 {
        OrientedLaneRef::normal(self, t).cross(self.tangent(t))
    }

    fn meets_smoothly(self, other: LaneRef<'_>, lever: f64) -> bool {
        let edge = self.edge();
        assert!(other.edge().id() == edge.id(), "two lanes of one edge are compared");
        edge.is_smooth()
            || (0..=NORMAL_PLACES).all(|k| {
                let t = part_bound(edge.t0(), edge.t1(), NORMAL_PLACES, k);
                let (a, b) = (OrientedLaneRef::normal(self, t), OrientedLaneRef::normal(other, t));
                (a * lever.abs()).coincides(b * lever.abs(), LINEAR_RESOLUTION)
            })
    }

    fn material_angle(self, t: f64, d: Vec3) -> f64 {
        let normal = self.face().normal(self.pcurve().eval(t));
        let inward = normal.cross(self.tangent(t));
        let x = d.dot(inward) / inward.length();
        let y = -d.dot(normal) / normal.length();
        representative_from(Vec2::new(x, y).azimuth(), 0.0, TAU)
    }

    fn lies_left_in_uv(self) -> bool {
        (self.direction() == Direction::Along) != self.face().is_uv_mirrored()
    }

    fn own_derivatives(self, t: f64, order: usize) -> SurfaceDerivatives {
        let surface = self.face().surface();
        let uv = surface.beside_curve(self.pcurve(), t, self.lies_left_in_uv(), self.edge().tolerance(), order);
        surface.derivatives(uv.x, uv.y, order)
    }

    fn normal_curvature(self, t: f64) -> Option<f64> {
        let direction = self.pcurve().derivative(t);
        let forms = self.own_derivatives(t, 2).fundamental_forms()?;
        Some(forms.normal_curvature(direction) * sign::curvature(self.face().facing()))
    }

    fn normal_curvature_across(self, t: f64) -> Option<f64> {
        let along = self.pcurve().derivative(t);
        let forms = self.own_derivatives(t, 2).fundamental_forms()?;
        // Perpendicular to the direction along the lane in the first fundamental form.
        let across = Vec2::new(
            -(forms.f * along.x + forms.g * along.y),
            forms.e * along.x + forms.f * along.y,
        );
        Some(forms.normal_curvature(across) * sign::curvature(self.face().facing()))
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

    fn tangent_along(self, direction: Direction, t: f64) -> Vec3 {
        self.tangent(t) * sign::tangent(direction)
    }

    fn length(self) -> f64 {
        self.curve()
            .length(self.t0(), self.t1())
            .expect("the length of an analytic curve over a finite range converges")
    }
}

/// The extensions of this layer, to import with `use pm_oriented_geometry::prelude::*`.
pub mod prelude {
    pub use crate::{
        OrientedEdgeRef, OrientedFaceRef, OrientedFacing, OrientedLaneRef, OrientedLoopRef, OrientedShellRef,
        OrientedWorld,
    };
}

#[cfg(test)]
mod tests;
