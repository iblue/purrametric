//! The skin of faces: their offset along their normals, each face by its own distance d (one distance for all in the
//! offset of a sheet, the thickness on the kept faces and 0 on the open ones in a hollow), as a new body. The offset
//! keeps the topology and replaces the geometry, in the order of the dimension ([`planned`]):
//!
//! 1. **Points.** Every new vertex and every new sharp edge is first known by points, each a point at given distances
//!    from the surfaces of the faces ([`MeetingPoint`], [`LiftedCurve`]), found from a known point of the old geometry
//!    and with no offset as a surface: per sharp edge the points of its new curve beside the old one ([`beside`]), per
//!    corner of a face at a vertex the point it ends at ([`corner_point`]).
//! 2. **Faces.** Every face lies on the offset of its surface, the surface of the points S(u, v) + d · n(u, v)
//!    ([`GeometricAlgorithmsSurface::offset`]), with the parameters of the surface up to a fixed move; at d = 0 on
//!    the surface itself. The offset is taken over the box of the face, of the points of its vertices and of the
//!    curves of its edges moved as their points moved ([`Needed`]).
//! 3. **Edges.** Every edge lies where the offsets of its faces meet, on the branch through its points.
//! 4. **Vertices.** Every vertex lies at the point its corners end at, with the parameters of its new edges there.
//!
//! | Edge | Its new curve |
//! |---|---|
//! | on the boundary of the faces (one face) | its image: the curve with the same curve in the parameter plane on the offset of the surface |
//! | between two faces moved by one distance whose images of it agree: they are tangent along it, or the distance is 0 | its image, which is the same on both offsets |
//! | smooth, between two faces moved by different distances (a step) | its image on the offset of each, and between them the step face on the ruled surface along their common normal ([`crate::ruled`]) |
//! | between a face at rest and a face moved on steps ([`FaceImage::on_steps`]), where the side of what the face sweeps bounds the result | a step: the edge itself on the face at rest, its image on the other, and between them the step face on the ruled surface |
//! | sharp | the branch of the intersection of the two offsets through the points of it beside the old edge: towards the convex side the faces grow up to it, towards the concave side they are cut at it |
//!
//! | Vertex | Its new point |
//! |---|---|
//! | all its faces move by one distance and their images of it agree: one normal there, or the distance 0 | its image P + d · n |
//! | otherwise | the point the corners of its faces end at ([`corner_point`]), through which every new edge of it runs |
//! | at a step | per corner of a face at a step a point: an edge ends where it meets the image of the step on its face, and where the two edges of a corner end apart, the line between them is an edge of the face and of the step face ([`step_vertex_plan`]) |
//! | its corners end at different points | as many points as its corners have, with new edges between them ([`split`]) |
//! | the node of an annulus ([`gap`]) | per corner of a cycle around one ring the point where its edge meets a face around the other, with new edges between them; a loop of a face that lay wholly on a ring is replaced by new edges ([`split`]) |
//!
//! An edge that has to run on beyond its old end to its new vertex runs on along its curve, in the parameter plane as
//! far as the domain of the surface reaches: past a pole it fails. What does not work out fails ([`SkinError`]); the
//! topology changes only at steps, at vertices that split, where a face keeps no region on its offset (that face
//! vanishes, and the faces around it close the gap), where an edge collapses at a vertex that carries no shape (the
//! edge goes with that vertex, [`gap`]) or between two corners while each of its faces keeps a region (the edge is
//! drawn to a point, and two faces around it that were not neighbours become neighbours) and where two vertices of three faces have no point and are gone (their edges
//! close to rings, of which each face keeps those that still bound it, [`loop_sides`]). No face appears but the step
//! faces. Of a solid nothing is left where every
//! face vanishes or its image is turned inside out ([`solid_skin`]). The curves of the lanes of every new loop form a
//! chain in the parameter plane, whichever way it winds around the surface ([`chained`]).
//! Where it would have to, the plan finds it: an edge that turns around, two loops of a face that cross each other
//! ([`loop_sides`]), and for the offset of a solid two faces apart whose offsets cut each other.
//!
//! The plan of all new geometry is made before the world changes ([`planned`]), then the body is built from it: a
//! sheet of the faces given, or a solid of all faces of a solid.

use crate::product::separate_pinches;
use std::cmp::Ordering;
use std::collections::{BTreeMap, BTreeSet};
use std::sync::Arc;

use pm_analysis::DeepCheckError;
use pm_analysis::prelude::*;
use pm_face_algorithms::Convexity;
use pm_face_algorithms::prelude::*;
use pm_geometric_algorithms::prelude::*;
use pm_geometric_algorithms::{
    AtDistance, BranchEnds, BranchGuess, Contact, Hints, LiftedCurve, MeetingPoint, Orientation, PROJECTION_TARGET,
    PointKind, SearchRegion, SurfaceOffset,
};
use pm_geometry::{
    Carrier, Circle, Curve, CurveContinuation, CurveEval, Frame, Frame2, Line, PCurve, PCurveEval, ParameterAxis,
    Plane, Surface, SurfaceCurve, SurfaceEval, covers_period, periods_from,
};
use pm_naming::Name;
use pm_numerics::{
    ANGULAR_RESOLUTION, Box2, Box3, Comparison, DisjointSets, LINEAR_RESOLUTION, MAX_LOCAL_TOL, MODEL_EXTENT, Range,
    Transform, Vec2, Vec3, classify, compare_exact, compare_parameters, equal_exact, floored_tolerance, larger_exact,
    larger_tolerance, part_bound, same_parameter, second_order_step, smaller_exact,
};
use pm_oriented_geometry::prelude::*;
use pm_topology::{
    BlendEdge, BlendKind, BlendSide, BodyId, BodyKind, Direction, EdgeId, EdgeRef, FaceId, FaceRef, Facing, LaneId,
    LaneRef, LaneSpec, LoopId, LoopSpec, ShellId, VertexId, VertexRef, World,
};
use pm_trace::{Module, Span, Trace};

use crate::extend::grown_until;
use crate::merge;
use crate::ruled::{SideClosing, SideEnd, SideImage, SideMiss, line_between, on_side, ruled_side, special_surface};

mod gap;
#[cfg(test)]
mod met_tests;
#[cfg(test)]
mod rule_tests;
mod split;
mod swept;

use gap::{Gaps, Node, keeps_no_region};
use split::split_vertex_plan;
use swept::swept_faces;

/// Why faces have no skin at a distance.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SkinError {
    /// The surface of the face has no offset at the distance over the face: the distance reaches a centre of
    /// curvature in a part of it (a cone beyond its apex), or the surface ends within what the face needs; or it has
    /// none anywhere (a cylinder of radius 20 by 25 towards its axis) and the faces around the face do not close the
    /// gap it leaves ([`gap`]). For an image onto another surface: that surface is not proven regular over what the
    /// face needs of it (a drafted cone beyond its apex, a drafted sweep beyond a centre of curvature of its spine).
    /// Also where the image of the face folds over itself inside its loops ([`Skin::folded`]): a round whose path of
    /// centres bends more tightly than its new radius, which its offset holds between the supports.
    SurfaceEnds(FaceId),
    /// The edge would keep no length or turn around: its new vertices pass each other, and no face of it vanishes
    /// with it, or the faces around the one that does do not close the gap (the middle one of three walls, 20 wide,
    /// cut by 12 from both sides: its neighbours are parallel).
    Collapses(EdgeId),
    /// The step face at the smooth edge between faces that move by different distances does not close: no ruled
    /// surface holds its images, its images end at one point, or a corner of it is no edge of exactly two faces.
    Steps(EdgeId),
    /// The face between the two images of the edge, at a step or on the rim of a thickened sheet, is curved and would
    /// lean out of the surface the edge sweeps from the one image to the other by more than a ruled side may: one image
    /// runs on beyond an end of the edge or ends before it, as where a sharp edge ends at the rim, and the lines of a
    /// ruled side end there in the straight line between the ends of the images. The solid exists; its side ends there
    /// in a curve, which no side built here does.
    SideLeans(EdgeId),
    /// The two faces of the new solid, which share no edge and no vertex, cut each other: the image of a solid would
    /// run through itself, e.g. where a hole near a wall grows into the offset of the wall. For a solid read by its
    /// pieces also: the first face, where it goes on behind what stands on it, is cut by the second, which did not cut
    /// it before (a ball that comes out through the end of the column standing in it); or a vertex of the first face on
    /// a concave edge has left the side of the second, a face of its piece along the same chain of concave edges, where
    /// that face ends the first under another piece (the corner of a block inside another block, uncovered). Each
    /// named by what it comes from: the image of a face, or the step face at a step edge.
    Crosses(SkinFace, SkinFace),
    /// The new edges of the vertex do not meet in one point, and no rule splits it: a closed fan of three faces, or
    /// one with no triangulation or several in which no face is turned over ([`split`]); for a thickened sheet a
    /// vertex of its boundary that splits in both skins, whose new edges would have to be joined by faces between them.
    /// Or a point of the vertex, or an edge between its points, would need a tolerance above the bound of the world.
    /// Or the vertex, the one of the lower ID, met another and is gone ([`gap`]), and the rings of their edges do not
    /// close: one is kept by one of its faces and not by the other, a face around their lens-shaped hole would be in
    /// two parts, or a ring would have to close on a face that stays.
    VertexSplits(VertexId),
    /// Two loops of the face cross each other: some points of one lie on the other side of the other than before and
    /// some do not, so the face keeps a region its loops do not bound. Or they have passed each other everywhere, so
    /// that the face keeps no region, and the faces beside it do not close the gap it leaves ([`gap`]): a face of two
    /// loops that are not rings. Or the face does not bound its region as before ([`unwound`]): its loops wind around
    /// its surface otherwise along a direction no pole closes (the side of a column whose start lies in a ball, left
    /// open below where the ball is taken away), or another number of them turns counterclockwise.
    LoopsPass(FaceId),
    /// The offsets of the two faces of the sharp edge do not meet near it, their intersection cannot be found or holds
    /// only to more than the bound of the tolerances of the world, or a curve the edge has to run on along ends
    /// before its new vertex or leaves the domain of the surface of a face of it on the way (a meridian of a sphere
    /// run on past its pole).
    EdgeLost(EdgeId),
    /// The face is deleted ([`patched`]), and the faces around the gap it leaves do not close it: they meet neither in
    /// one point nor in the points every three of them meet in with edges between them, the faces across a face
    /// of two edges (a band between two rings, a lens) do not meet in an edge, or the gap is neither a disk nor such a
    /// face.
    Unclosed(FaceId),
}

/// A face of a skin by what it comes from: what a failure names.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SkinFace {
    /// The image of this face.
    Image(FaceId),
    /// The Face between the two images of an Edge, at a step or on the rim of a thickened sheet.
    Step(EdgeId),
}

/// The image of a face under a local operation ([`crate::OperationsWorld::offset_solid`]): the point S(u, v) of its
/// surface S goes to S′(μ(u, v)) + d · n′(μ(u, v)), with S′ the base surface, μ a map of the parameter plane, d the
/// distance and n′ the normal of S′ on the side the face faces. μ keeps the axes of the plane or exchanges them, gives
/// each a sense and adds a shift: an isometry that maps lines along an axis onto lines along an axis, so that a curve of
/// the face in the parameter plane goes to a curve of the same kind with the same parameter
/// ([`PCurve::affine_image`]).
///
/// | Image | S′ | μ | d |
/// |---|---|---|---|
/// | the identity ([`FaceImage::identity`]) | S | the identity | 0 |
/// | an offset ([`FaceImage::offset`]) | S | the identity | d |
/// | onto another surface ([`FaceImage::onto`]): a drafted face | given | given | 0 |
/// | onto the surface of the face moved ([`FaceImage::moved`]): a face moved by a similarity | given | the identity | 0 |
/// | any of them at a distance ([`FaceImage::at_distance`]) | as it was | as it was | d |
///
/// The image of the face on S′ faces the side the face faces on S where μ keeps the sense of the plane, the other
/// side where μ mirrors it: S′ ∘ μ has the orientation of S. Any image may stand on steps ([`FaceImage::on_steps`]):
/// it moves the face as it is, and decides what happens at the edges to the faces at rest.
///
/// Invariant: the axes of μ lie along the axes of the parameter plane, established by [`FaceImage::onto`]; d is
/// finite, established by [`FaceImage::offset`]. That S′ is regular over what the face needs of it is established by
/// the plan of the skin, which fails with [`SkinError::SurfaceEnds`] otherwise.
///
/// # Cost
/// A surface by value (an analytic one, at most about 120 bytes, or an `Arc` to a procedural one), a [`Frame2`] (48
/// bytes) and a distance.
#[derive(Clone, Debug)]
pub struct FaceImage {
    /// S′; none for the surface of the face itself.
    base: Option<Surface>,
    /// μ.
    carry: Carry,
    /// d, along the normal of S′ on the side the face faces.
    distance: f64,
    /// Whether S′ is the surface of the face under a similarity, with its parameters ([`FaceImage::moved`]): then it
    /// is regular wherever the surface of the face is.
    similar: bool,
    /// Whether the face stands on steps at its edges to the faces at rest ([`FaceImage::on_steps`]).
    on_steps: bool,
}

impl FaceImage {
    /// The identity: the face stays where it is.
    ///
    /// # Examples
    /// ```
    /// use pm_operations::FaceImage;
    ///
    /// assert!(FaceImage::identity().is_identity());
    /// assert_eq!(FaceImage::identity().distance(), 0.0);
    /// ```
    pub fn identity() -> FaceImage {
        FaceImage::offset(0.0)
    }

    /// The offset by `distance`: every point of the face moved along the normal of the face by it, on its own surface
    /// with its own parameters.
    ///
    /// # Parameters
    /// - `distance`: how far, in mm, positive towards the side the face faces; 0 is the identity.
    ///
    /// # Preconditions
    /// `distance` is finite.
    ///
    /// # Examples
    /// ```
    /// use pm_operations::FaceImage;
    ///
    /// let image = FaceImage::offset(2.5);
    /// assert!(!image.is_identity() && image.base().is_none());
    /// assert_eq!(image.distance(), 2.5);
    /// assert!(FaceImage::offset(0.0).is_identity());
    /// ```
    pub fn offset(distance: f64) -> FaceImage {
        assert!(
            distance.is_finite(),
            "a face is offset by a finite distance, got {distance}"
        );
        FaceImage {
            base: None,
            carry: Carry(None),
            distance,
            similar: false,
            on_steps: false,
        }
    }

    /// The image on the surface `surface` with the parameters `map` (μ): the point S(u, v) of the face goes to
    /// `surface`(`map`.global((u, v))), at the distance 0.
    ///
    /// # Parameters
    /// - `surface`: S′, the surface the face lies on afterwards.
    /// - `map`: μ, from the parameters of the surface of the face to those of S′.
    ///
    /// # Preconditions
    /// The axes of `map` lie along the axes of the plane, within [`ANGULAR_RESOLUTION`]. `surface` is oriented under
    /// `map` like the surface of the face (see the type). `map` carries every curve of the face in its parameter plane
    /// with its parameter ([`PCurve::affine_image`]): one that exchanges the axes carries no sinusoid.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Frame, Frame2, Plane, Surface};
    /// use pm_numerics::{Vec2, Vec3};
    /// use pm_operations::FaceImage;
    ///
    /// // A plane 5 above the ground plane, whose u runs along y: μ exchanges the axes and turns the second one.
    /// let frame = Frame::new(Vec3::new(0.0, 0.0, 5.0), Vec3::Z, Vec3::Y).expect("a frame");
    /// let lifted = Surface::Plane(Plane::new(frame));
    /// let image = FaceImage::onto(lifted, Frame2::new(Vec2::ZERO, Vec2::new(0.0, -1.0), Vec2::X));
    /// assert!(!image.is_identity() && image.base().is_some());
    /// assert_eq!(image.map().global(Vec2::new(1.0, 2.0)), Vec2::new(2.0, -1.0));
    /// ```
    pub fn onto(surface: Surface, map: Frame2) -> FaceImage {
        let along_axis = |axis: Vec2| {
            [Vec2::X, Vec2::Y]
                .into_iter()
                .any(|plane| axis.is_parallel_within(plane, 1.0, ANGULAR_RESOLUTION))
        };
        // Over the lever 1: the precondition bounds the angle itself.
        assert!(
            along_axis(map.x()) && along_axis(map.y()),
            "the map of the parameters of an image keeps the axes of the plane or exchanges them, got {map:?}"
        );
        FaceImage {
            base: Some(surface),
            carry: Carry(Some(map)),
            distance: 0.0,
            similar: false,
            on_steps: false,
        }
    }

    /// The image on the surface `surface`, which is the surface of the face moved by a similarity, with the
    /// parameters of the face: the point S(u, v) of the face goes to `surface`(u, v), at the distance 0. Such a
    /// surface has the shape of the surface of the face, so it is regular wherever that one is (also at a pole the
    /// face holds), and the skin asks no proof of it as it does of a surface given with [`FaceImage::onto`].
    ///
    /// # Parameters
    /// - `surface`: S′, e.g. the image of the surface of the face as a set
    ///   ([`Surface::set_image`](pm_geometry::Surface::set_image)).
    ///
    /// # Preconditions
    /// `surface` is of the kind of the surface of the face, and the map (u, v) ↦ `surface`(u, v) is the surface of
    /// the face followed by a similarity, up to a change of its radii by one factor.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Frame, Sphere, Surface};
    /// use pm_numerics::Vec3;
    /// use pm_operations::FaceImage;
    ///
    /// // A ball of radius 10 grown to 15 about its centre.
    /// let grown = Surface::Sphere(Sphere::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame"), 15.0));
    /// let image = FaceImage::moved(grown);
    /// assert!(!image.is_identity() && image.base().is_some());
    /// assert_eq!(image.distance(), 0.0);
    /// ```
    pub fn moved(surface: Surface) -> FaceImage {
        FaceImage {
            base: Some(surface),
            carry: Carry(Some(Frame2::new(Vec2::ZERO, Vec2::X, Vec2::Y))),
            distance: 0.0,
            similar: true,
            on_steps: false,
        }
    }

    /// This image at the distance `distance` along the normal of its surface instead of its own distance: every
    /// point of the face first goes where this image takes it, then along the normal of S′ there.
    ///
    /// # Parameters
    /// - `distance`: how far, in mm, positive towards the side the face faces.
    ///
    /// # Preconditions
    /// `distance` is finite.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Frame, Frame2, Plane, Surface};
    /// use pm_numerics::{Vec2, Vec3};
    /// use pm_operations::FaceImage;
    ///
    /// let lifted = Surface::Plane(Plane::new(Frame::new(Vec3::new(0.0, 0.0, 5.0), Vec3::Z, Vec3::X).expect("a frame")));
    /// let image = FaceImage::onto(lifted, Frame2::new(Vec2::ZERO, Vec2::X, Vec2::Y)).at_distance(2.0);
    /// assert!(image.base().is_some());
    /// assert_eq!(image.distance(), 2.0);
    /// // The identity at a distance is the offset by it.
    /// assert_eq!(FaceImage::identity().at_distance(2.0).distance(), FaceImage::offset(2.0).distance());
    /// ```
    pub fn at_distance(self, distance: f64) -> FaceImage {
        assert!(
            distance.is_finite(),
            "a face is offset by a finite distance, got {distance}"
        );
        FaceImage { distance, ..self }
    }

    /// This image on steps: the face adds to the solid what it sweeps, where it moves out of the material, or takes
    /// it away, where it moves into it, as a boss extruded from the face or a pocket cut along it would. At an edge
    /// to a face whose image is the identity, the face at rest keeps its edge where the side of what the face sweeps
    /// bounds the result, and a step face stands between the edge and its image on this face, on the ruled surface
    /// between them ([`crate::ruled`]): beside a wall falling away from a raised face, or rising beside a sunk one,
    /// a step in the plane of the wall where the wall stands along the move; elsewhere the face at rest grows or is
    /// cut until it meets the image, as without steps: where the step would lie in the material that stays or on the
    /// face at rest itself. At an edge to a face that moves itself the image decides nothing: the two images meet as
    /// without steps.
    ///
    /// # Examples
    /// ```
    /// use pm_operations::FaceImage;
    ///
    /// let raised = FaceImage::offset(1.5).on_steps();
    /// assert!(raised.is_on_steps() && !FaceImage::offset(1.5).is_on_steps());
    /// assert_eq!(raised.distance(), 1.5);
    /// ```
    pub fn on_steps(self) -> FaceImage {
        FaceImage { on_steps: true, ..self }
    }

    /// Whether the face stands on steps at its edges to the faces at rest ([`FaceImage::on_steps`]).
    pub fn is_on_steps(&self) -> bool {
        self.on_steps
    }

    /// Whether a step requested on the Face of `lane` leaves the Edge on its stationary neighbour.
    /// A step can replace the cap of a blend without moving the end of the blend.
    pub(crate) fn leaves_edge(&self, lane: LaneRef<'_>) -> bool {
        if !self.is_on_steps() || self.is_identity() {
            return false;
        }
        let Some(rest) = lane.partner() else { return false };
        let moved = Moving::of(lane.face(), self);
        let standing = Moving::of(rest.face(), &FaceImage::identity());
        PlaceImages::step_along([lane, rest], [&moved, &standing], 0)
    }

    /// S′; none where the image lies on the surface of the face itself.
    pub fn base(&self) -> Option<&Surface> {
        self.base.as_ref()
    }

    /// μ: the frame whose `global` takes the parameters of the face to those of S′.
    pub fn map(&self) -> Frame2 {
        self.carry.frame()
    }

    /// d, in mm along the normal of S′ on the side the face faces.
    pub fn distance(&self) -> f64 {
        self.distance
    }

    /// Whether the image is the identity: on the surface of the face, with its parameters, at the distance 0.
    pub fn is_identity(&self) -> bool {
        self.base.is_none()
            && self.carry.0.is_none()
            && compare_exact(self.distance, 0.0, "a distance as given: exactly zero moves nothing") == Ordering::Equal
    }

    /// The surface of the image of `face` and how the image faces it: the base surface (the surface of the face where
    /// none is given) offset by the distance along the normal of the face, in closed form, and the facing of the face,
    /// the other one where μ mirrors the plane. None where the offset has no closed form or does not exist (a radius
    /// that would not stay positive).
    ///
    /// # Cost
    /// One offset of the base surface.
    pub(crate) fn surface_of(&self, face: FaceRef<'_>) -> Option<(Surface, Facing)> {
        let base = self.base.as_ref().unwrap_or(face.surface());
        let facing = if self.carry.mirrors() {
            face.facing().reversed()
        } else {
            face.facing()
        };
        let found = base
            .offset(self.distance * sign_of(facing), self.carry.region(face.uv_box()))
            .ok()?;
        match compare_exact(
            found.deviation,
            0.0,
            "the deviation of an offset is 0 exactly for a closed form",
        ) {
            Ordering::Equal => Some((face.world().shared_surface(found.surface), facing)),
            Ordering::Less | Ordering::Greater => None,
        }
    }

    /// Whether the image of `face` is turned inside out everywhere: the distance uses the base surface up on the side
    /// the face moves to ([`GeometricAlgorithmsSurface::inverted_by`]: a cylinder towards its axis by its radius or
    /// more, a sphere towards its centre, a torus towards the middle circle of its tube). Such an image has no surface
    /// ([`FaceImage::surface_of`] is none), and the face keeps no region.
    ///
    /// # Cost
    /// O(1); for a round one cross section.
    pub(crate) fn inverts(&self, face: FaceRef<'_>) -> bool {
        let base = self.base.as_ref().unwrap_or(face.surface());
        let facing = if self.carry.mirrors() {
            face.facing().reversed()
        } else {
            face.facing()
        };
        base.inverted_by(self.distance * sign_of(facing))
    }

    /// Whether this image and `other` are one image: the same base surface, the same map, the same distance and both
    /// on steps or neither. Two faces of one surface under one image are one face of the image where they are made one.
    pub(crate) fn is_same_as(&self, other: &FaceImage) -> bool {
        self.base == other.base
            && self.carry.0 == other.carry.0
            && self.on_steps == other.on_steps
            && equal_exact(
                &self.distance,
                &other.distance,
                "distances given by the caller per face: one image is one value",
            )
    }

    /// The image of the face turned around, whose normal is the opposite one: the same surface and map, the distance
    /// along the other normal.
    pub(crate) fn reversed(&self) -> FaceImage {
        FaceImage {
            distance: -self.distance,
            ..self.clone()
        }
    }
}

/// How the parameters of a face go to those of its image: by μ, or not at all where μ is the identity.
///
/// Invariant: the axes of μ lie along the axes of the plane, established by [`FaceImage::onto`].
#[derive(Clone, Copy, Debug)]
struct Carry(Option<Frame2>);

impl Carry {
    /// μ as a frame: the identity where the parameters stay.
    fn frame(self) -> Frame2 {
        self.0.unwrap_or_else(|| Frame2::new(Vec2::ZERO, Vec2::X, Vec2::Y))
    }

    /// Whether μ mirrors the plane: the image faces the other side of its surface.
    fn mirrors(self) -> bool {
        self.0.is_some_and(|map| map.is_mirrored())
    }

    /// μ(`uv`).
    fn point(self, uv: Vec2) -> Vec2 {
        self.0.map_or(uv, |map| map.global(uv))
    }

    /// The direction `d` of the parameter plane under μ: turned and mirrored as μ turns and mirrors, not moved.
    fn direction(self, d: Vec2) -> Vec2 {
        self.0.map_or(d, |map| map.global_vector(d))
    }

    /// The box of the images of the points of `region`: the image of the box, as μ keeps the axes or exchanges them.
    fn region(self, region: Box2) -> Box2 {
        match self.0 {
            None => region,
            Some(map) => Box2::from_points(region.corners().map(|corner| map.global(corner))),
        }
    }

    /// The curve `pcurve` under μ, with its parameter.
    ///
    /// # Preconditions
    /// μ carries the curve with its parameter ([`FaceImage::onto`]).
    ///
    /// # Cost
    /// A clone where μ is the identity; O(1) for a line and a conic, O(control points) for a NURBS curve.
    fn pcurve(self, pcurve: &PCurve) -> PCurve {
        let Some(map) = self.0 else {
            return pcurve.clone();
        };
        let (image, scale, shift) = pcurve
            .affine_image([map.x(), map.y()], map.origin())
            .expect("the map of an image carries every curve of its face, as its constructor requires");
        assert!(
            equal_exact(
                &scale,
                &1.0,
                "the scale of the parameter under an isometry, which is exactly 1 by construction"
            ) && same_parameter(shift, 0.0),
            "an isometry of the plane keeps the parameter of a curve, got the scale {scale} and the shift {shift}"
        );
        image
    }
}

/// What of a skin gets a name from the caller: each cell by the object of the world it comes from, with that object's
/// name, so that a caller that split faces or made edges before the skin (whose pieces share a name, or have none yet)
/// tells its cells apart by their IDs.
///
/// Where the image of a solid is taken ([`crate::OperationsWorld::offset_solid`],
/// [`crate::OperationsWorld::local_operation`]), the caller gives the body a name it gives no face of the solid: a
/// face that only closes a piece of the solid while it is taken apart (a cap at the foot of a feature, a face of the
/// cube the sides of its faces are taken in) is no face of the solid; it carries the name of the body, and by that
/// name the operation tells that such a face would be a face of the result.
#[derive(Clone, Copy, Debug)]
pub enum SkinCell<'a> {
    /// The new body.
    Body,
    /// The face that is the image of this face, which has this name.
    Face(FaceId, &'a Name),
    /// The step face at this step edge, with its name if it has one: between the images of its two faces.
    Step(EdgeId, Option<&'a Name>),
}

/// A skin built by [`crate::OperationsWorld::offset_faces`] or [`crate::OperationsWorld::offset_solid`].
///
/// Invariant: every face of the faces given has exactly one image in `body`, except those that keep no region on
/// their offset and vanish ([`gap`]), which have none; every edge of a face with an image has one, and a step edge
/// two, one on the offset of each of its faces, except a ring of two vertices that met and are gone that no face
/// keeps; every vertex has one, except two that met and are gone ([`gap`]), and a vertex at a step or one that splits
/// one per point it resolves into. The vertices a face that vanishes draws together are listed as the one of the lowest
/// ID among them, and the two edges of a face of two edges that vanishes as the one of the lower ID. A vertex of a
/// lens that carries no shape afterwards is gone, its two edges merged into one, which the maps name for both
/// ([`merged_at`]). The maps list the objects in
/// the order of the faces given, each where it first occurs in their loops; the edges between the points of a vertex
/// are images of nothing, and every step face is listed with its step edge. Established by the operation.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Skin {
    /// The new body: a sheet, or a solid for the offset of a solid.
    pub body: BodyId,
    /// Per face given its image.
    pub faces: Vec<(FaceId, FaceId)>,
    /// Per step edge its step face, in the order of the plan.
    pub steps: Vec<(EdgeId, FaceId)>,
    /// Per edge of the faces given its image.
    pub edges: Vec<(EdgeId, EdgeId)>,
    /// Per vertex of the faces given its images: one, or one per point where it splits.
    pub vertices: Vec<(VertexId, VertexId)>,
    /// Per point of a vertex of the faces given (the vertex and the index of the point in its plan) its image.
    pub points: Vec<((VertexId, usize), VertexId)>,
    /// Per new edge between two points of a vertex (the vertex and the index of the edge in its plan) the edge.
    pub corners: Vec<((VertexId, usize), EdgeId)>,
    /// The faces given with an image that differs from the face as a point set, ascending: a face with an image that
    /// is not listed has its surface, its edges and its vertices where they were.
    pub changed: Vec<FaceId>,
    /// The first vertex given at whose image the new edges end farther from its point than the tolerances of the point
    /// and of the edges allow: the plan does not close there, and whoever builds the skin takes it back
    /// ([`faces_hold`]). None for every skin the operations return.
    pub(crate) apart: Option<VertexId>,
}

impl Skin {
    /// A face given whose image in the skin has no finite region or has overlapping loops or crossing lanes.
    /// A face can lose its last loop where rings close together. Only a surface with a bounded principal region can
    /// stand on its own. The plan compares the loops at places along them and can miss a crossing between places
    /// (an edge runs across another between samples). Asked of the faces whose image
    /// differs from the face as a point set ([`Skin::changed`]): a face that moved, a face with an edge or a vertex at
    /// one, and a face that met new neighbours over a face that vanished; any other face has the loops it had.
    ///
    /// # Preconditions
    /// `world` holds the skin as it was built.
    ///
    /// # Cost
    /// Per such face [`OrientedFaceRef::uv_box`] and [`AnalysisFaceRef::loop_crossings`].
    pub(crate) fn invalid_region(&self, world: &World) -> Option<FaceId> {
        self.changed_images()
            .find(|&&(_, new)| {
                let face = world.face(new);
                !face.uv_box().is_finite() || !face.loop_crossings().is_empty()
            })
            .map(|&(old, _)| old)
    }

    /// A face given whose image in the skin folds over itself inside its loops ([`AnalysisWorld::fold_check_faces`]):
    /// there its distance reaches a centre of curvature, and the image is no surface. None where the image of every
    /// face is one. The producer of an offset proves it regular over the region it is asked for, as far as its type
    /// allows ([`GeometricAlgorithmsSurface::offset`]): the offset of a round is compared with the radius of its balls
    /// and with the offsets of its supports, and its band may still fold between them, where the path of the centres
    /// bends more tightly than the new radius. Whether it does so inside the face, the producer does not know: a hole
    /// or a mitre may have taken that place out of it. Asked of the faces whose image may fold
    /// ([`Skin::foldable_images`]); the first of them in the order of [`Skin::faces`].
    ///
    /// # Preconditions
    /// `world` holds the skin as it was built, and the loops of those faces bound a region ([`Skin::invalid_region`]).
    ///
    /// # Cost
    /// [`AnalysisWorld::fold_check_faces`] for those faces, in one call.
    pub(crate) fn folded(&self, world: &World) -> Option<FaceId> {
        let asked: Vec<(FaceId, FaceId)> = self.foldable_images(world).copied().collect();
        first_folded(world, &asked)
    }

    /// The faces given whose image differs from the face as a point set ([`Skin::changed`]), each with its image, in
    /// the order of [`Skin::faces`].
    ///
    /// # Cost
    /// O(log changed) per face given.
    fn changed_images(&self) -> impl Iterator<Item = &(FaceId, FaceId)> {
        self.faces
            .iter()
            .filter(|(old, _)| self.changed.binary_search(old).is_ok())
    }

    /// Those of [`Skin::changed_images`] whose image may fold: it lies on a surface that can fold by its type
    /// ([`Surface::can_fold`]) and is not proven regular over the range of the face
    /// ([`Surface::is_proven_regular_over`], e.g. an offset surface whose base stays clear of its centres of curvature
    /// there). The others are regular.
    ///
    /// # Cost
    /// O(log changed) per face given; per changed face on a surface that can fold the range of the face and the proof.
    fn foldable_images<'a>(&'a self, world: &'a World) -> impl Iterator<Item = &'a (FaceId, FaceId)> {
        self.changed_images().filter(|&&(_, new)| {
            let face = world.face(new);
            face.surface().can_fold() && !face.surface().is_proven_regular_over(face.uv_box())
        })
    }

    /// What the face `face` of the new body comes from: the face it is the image of, or the step edge it is the step
    /// face of; none for a face that is not of the skin.
    ///
    /// # Cost
    /// O(faces of the skin).
    pub fn source(&self, face: FaceId) -> Option<SkinFace> {
        self.faces
            .iter()
            .find(|(_, image)| *image == face)
            .map(|&(old, _)| SkinFace::Image(old))
            .or_else(|| {
                self.steps
                    .iter()
                    .find(|(_, step)| *step == face)
                    .map(|&(edge, _)| SkinFace::Step(edge))
            })
    }
}

/// The places along an edge, with its ends, at which its faces are compared: their normals, and a candidate of its
/// image against the curve on the offset. Four parts: the ends, the middle and the quarters, where a curve between
/// two analytic surfaces that agrees at the ends and in the middle may still leave.
const EDGE_PLACES: usize = 4;

/// The distances whose sum bounds how far the image of a crease under its first face lies from the exact offset of the
/// second, along the plan of that image ([`crease_kind`]): from the image to the curve the plan keeps on the fitted
/// offset of the first face ([`image`]), from that offset to the exact one, from that curve to the curve of the feet on
/// the fitted offset of the second face ([`feet_of`]), and from that offset to the exact one. The plan holds each
/// within its tolerance ([`edge_plan`]).
const CREASE_PLAN_TERMS: f64 = 4.0;

/// The image of a face: the offset of its base surface.
struct FacePlan {
    /// The offset of its base surface.
    surface: Surface,
    /// μ, from the parameters of the face to those of its base surface.
    carry: Carry,
    /// What a point of the base surface moves by in the parameter plane to lie at its place on the offset.
    shift: Vec2,
    /// The region of the offset the face may use.
    region: Box2,
    /// The distance along the normal of the base surface.
    signed: f64,
    /// How the image faces the offset.
    facing: Facing,
    /// Whether the image is the identity: the surface of the face, with its curves.
    identity: bool,
    /// Whether the base surface is the surface of the face, with its parameters.
    on_own: bool,
    /// How far the offset may lie from the exact one.
    deviation: f64,
}

impl FacePlan {
    /// The plan of an offset over `region` in the parameters of the offset.
    fn over(moving: &Moving, found: SurfaceOffset, region: Box2) -> FacePlan {
        FacePlan {
            region,
            surface: found.surface,
            carry: moving.carry,
            shift: found.shift,
            signed: moving.signed,
            facing: moving.facing,
            identity: moving.identity,
            on_own: moving.on_own,
            deviation: found.deviation,
        }
    }

    /// What the image of `old` records of its blend. A parallel Surface of a round has the same centres. It remains
    /// a round where the images of both contacts still join the same Faces. A step at a contact breaks that relation.
    /// On a stationary Surface the section left when a support vanishes keeps its shape as an ordinary Face.
    /// For a moved Face, `contact` tests that the Lane survives on the image of its Edge between the images
    /// of its two Faces.
    ///
    /// # Cost
    /// O(Lanes), with one lookup among the vanished Faces per contact on a stationary section.
    /// One section allocation for a new radius.
    fn blend(&self, old: FaceRef<'_>, gaps: &Gaps, contact: impl Fn(LaneRef<'_>) -> bool) -> Option<BlendKind> {
        let blend = old.blend()?;
        if self.identity {
            let vanished = |side| {
                let mut contacts = old.lanes().filter(|lane| lane.blend_side() == Some(side)).peekable();
                contacts.peek().is_some()
                    && contacts.all(|lane| lane.partner().is_some_and(|p| gaps.holds_face(p.face().id())))
            };
            if matches!(blend, BlendKind::Section(..)) && (vanished(BlendSide::Left) || vanished(BlendSide::Right)) {
                return None;
            }
            return Some(blend.clone());
        }
        if !self.on_own {
            return None;
        }
        let radius = self.surface.tube_radius()?;
        match blend {
            BlendKind::Section(section, edge) => {
                if !section.is_ball_arc() {
                    return None;
                }
                let mut left = false;
                let mut right = false;
                for lane in old.lanes() {
                    let Some(side) = lane.blend_side() else { continue };
                    if !contact(lane) {
                        return None;
                    }
                    match side {
                        BlendSide::Left => left = true,
                        BlendSide::Right => right = true,
                    }
                }
                (left && right).then(|| BlendKind::Section(Arc::new(section.with_ball_radius(radius)), edge.clone()))
            }
            BlendKind::Corner | BlendKind::End => old.lanes().all(contact).then(|| blend.clone()),
        }
    }

    /// The curve `pcurve` of the face in its parameter plane where it lies on the offset: under μ, then moved by the
    /// shift.
    fn carried(&self, pcurve: &PCurve) -> PCurve {
        self.carry.pcurve(pcurve).shifted(self.shift)
    }

    /// The unit normal of the offset at `uv`, a place of it, on the side the image faces.
    fn normal(&self, uv: Vec2) -> Vec3 {
        self.surface.normal(uv.x, uv.y) * sign_of(self.facing)
    }

    /// The largest magnitude of a normal curvature of the offset at `uv`, a place of it
    /// ([`pm_geometry::Principal::largest_magnitude`]); 0 where it has no normal there.
    ///
    /// # Cost
    /// The second derivatives of the offset.
    fn bend_at(&self, uv: Vec2) -> f64 {
        self.surface
            .derivatives(uv.x, uv.y, 2)
            .fundamental_forms()
            .map_or(0.0, |forms| forms.principal().largest_magnitude())
    }
}

/// Whether a point `distance` from a curve along which two surfaces cross lies on the crossing within what the surfaces
/// are tolerated, `tol`: within the zone in which they stay within `tol` of each other across it, by their first and
/// second order. At the distance x across the curve they part by x · sin α, `sine` that of the angle α between them
/// there, and their bending apart by at most ½ · κ · x², `bend` the bound κ of the difference of their normal
/// curvatures; the zone ends where that reaches `tol` ([`second_order_step`]). At a large angle it is the zone of the
/// first order, tol / sin α ([`pm_numerics::first_order_reach`]); where they touch it is that of the second order,
/// √(2 · tol / κ); where they neither part nor bend apart, as two planes on each other, they lie on each other within
/// `tol` there and every point does.
///
/// # Preconditions
/// `distance` ≥ 0, `sine` ≥ 0, `bend` ≥ 0, `tol` ≥ 0.
///
/// # Cost
/// O(1).
fn on_crossing(distance: f64, sine: f64, bend: f64, tol: f64) -> bool {
    let zone = second_order_step(tol, -sine, bend);
    zone.is_infinite() || classify(distance, zone) != Comparison::Greater
}

/// The new geometry of an edge.
struct EdgePlan {
    /// Its new curve.
    curve: Curve,
    /// The parameters of the new curve near which the old start and the old end of the edge lie.
    at: [f64; 2],
    /// Per lane of the edge in the faces given, its curve on the offset of its face.
    lanes: Vec<(LaneId, PCurve)>,
    /// Whether the new curve runs against the old one.
    reversed: bool,
    /// The range of the new curve over which it is the branch of the intersection of the offsets of its two faces that
    /// continues the edge; none for an image, which runs on as its curve does.
    span: Option<(f64, f64)>,
    /// For a branch that closes while the edge does not: the parameter of the known point the branch was followed
    /// from, which lies between the ends of the edge. The branch runs over one period, and an end of the edge has
    /// its parameter in the turn in which the edge reaches it from that point ([`EdgePlan::in_turn`]).
    around: Option<f64>,
    /// Whether the whole branch exceeds the storage limit. In that case the input tolerance
    /// governs placement and both Lanes need a proof over the retained interval.
    verify_trim: bool,
    /// The tolerance of the new Edge, provisional until the ends are placed.
    tol: f64,
}

impl EdgePlan {
    /// The interval between the proposed parameters of the old start and end, in Curve order.
    /// A closed intersection branch can wrap through one period. An unresolved or reversed
    /// interval leaves no Edge.
    fn ordered_range(&self, ends: (f64, f64)) -> Option<(f64, f64)> {
        let (lo, hi) = if self.reversed { (ends.1, ends.0) } else { ends };
        // On a branch that closes while the edge does not, the edge runs less than one turn. The turns of its ends are
        // those in which the old edge reaches them from the known point it was followed from ([`EdgePlan::in_turn`]);
        // where the new edge no longer runs through that point (it keeps a short part of the old one, beside the point),
        // its ends lie whole turns too far apart, and its end is taken back by those turns.
        let hi = match (self.span, self.around) {
            (Some((t0, t1)), Some(_)) if compare_parameters(lo, hi) == Comparison::Less => {
                let period = t1 - t0;
                hi - period * ((hi - lo) / period).floor()
            }
            _ => hi,
        };
        match compare_parameters(lo, hi) {
            Comparison::Less => Some((lo, hi)),
            Comparison::Within | Comparison::Greater => None,
        }
    }

    /// The tolerance of the intersection between its final ends. The error of a fitted branch is
    /// measured against its guide. On a trimmed span the distance between its Curve and a PCurve
    /// lifted onto the Face can exceed that estimate. In that case bound the distance over the
    /// entire interval. None if it cannot be held within the local tolerance limit.
    ///
    /// # Cost
    /// One deviation measurement per fitted Lane. An excess on a Lane requires an interval
    /// check there. An excess on the full branch requires one on both Lanes.
    fn trimmed_tolerance<'a>(&self, (lo, hi): (f64, f64), surface_of: impl Fn(LaneId) -> &'a Surface) -> Option<f64> {
        let mut tol = self.tol;
        let [(first, a), (second, b)] = &self.lanes[..] else {
            unreachable!("an intersection has a Lane on each of its two Faces");
        };
        if !self.verify_trim
            && !matches!(self.curve, Curve::Nurbs(_))
            && !matches!(a, PCurve::Nurbs2(_))
            && !matches!(b, PCurve::Nurbs2(_))
        {
            return Some(tol);
        }
        let sides = [(surface_of(*first), a), (surface_of(*second), b)];
        let measured = self.curve.deviations_on_surfaces(sides, lo, hi);
        for ((surface, pcurve), deviation) in sides.into_iter().zip(measured) {
            if self.verify_trim || pm_numerics::exceeds_stored_tolerance(deviation, self.tol) {
                if !storable(deviation) {
                    return None;
                }
                let allowed = Range::new(deviation, MAX_LOCAL_TOL);
                let bound = self.curve.verified_on_surface(surface, pcurve, lo, hi, allowed).ok()?;
                tol = larger_tolerance(tol, bound);
            }
        }
        Some(tol)
    }

    /// The parameter `t` of the new curve as that of the end `end` of the edge (0 its start, 1 its end). On a branch
    /// that closes while the edge does not, a point has a parameter per turn; the edge runs from its start through
    /// the known point it was followed from to its end within one turn, so the parameter of an end is the one before
    /// that point for the end the curve runs from, and the one after it for the other. Any other curve keeps `t`.
    ///
    /// # Preconditions
    /// On a branch, `t` lies in its range.
    fn in_turn(&self, end: usize, t: f64) -> f64 {
        let (Some((lo, hi)), Some(from)) = (self.span, self.around) else {
            return t;
        };
        let period = hi - lo;
        // The curve runs from the start of the edge to its end, or against it.
        let before = (end == 0) != self.reversed;
        match (compare_parameters(t, from), before) {
            (Comparison::Greater, true) => t - period,
            (Comparison::Less, false) => t + period,
            (Comparison::Less | Comparison::Within, true) | (Comparison::Greater | Comparison::Within, false) => t,
        }
    }
}

/// What a new edge of a skin is the image of.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
enum Image {
    /// An edge of the faces given, with one new curve.
    Of(EdgeId),
    /// A step edge on the offset of one of its faces: a step has an image on each.
    Step(EdgeId, FaceId),
}

impl Image {
    /// The image of the edge of `lane` on the offset of the face of the lane.
    fn of_lane(lane: LaneRef<'_>, steps: &BTreeSet<EdgeId>) -> Image {
        let edge = lane.edge().id();
        if steps.contains(&edge) {
            Image::Step(edge, lane.face().id())
        } else {
            Image::Of(edge)
        }
    }

    /// The edge of the faces given.
    fn edge(self) -> EdgeId {
        match self {
            Image::Of(edge) | Image::Step(edge, _) => edge,
        }
    }
}

/// The new points of a vertex: one, or several where it lies at a step ([`step_vertex_plan`]) or its edges do not meet
/// in one point ([`split`]), with the point and the parameter of every new edge that ends at it, per end of the edge (0
/// its start, 1 its end), and the edges between its points.
struct VertexPlan {
    /// The points with their tolerances.
    points: Vec<(Vec3, f64)>,
    on: BTreeMap<(Image, usize), (usize, f64)>,
    corners: Vec<CornerPlan>,
}

impl VertexPlan {
    /// The new edges `rest` between its points (each by its number among [`VertexPlan::corners`], with a curve on a
    /// face) in the order of a path from the point `at`, each from where the one before it ended, with its direction
    /// along the path; those the path does not reach are left out.
    ///
    /// # Cost
    /// O(edges²) for the edges of `rest`.
    fn path<'p>(&self, mut at: usize, mut rest: Vec<(usize, &'p PCurve)>) -> Vec<(usize, Direction, &'p PCurve)> {
        let mut path = Vec::with_capacity(rest.len());
        while let Some(next) = rest.iter().position(|(k, _)| self.corners[*k].ends.contains(&at)) {
            let (k, pcurve) = rest.swap_remove(next);
            let ends = self.corners[k].ends;
            let (direction, to) = if at == ends[0] {
                (Direction::Along, ends[1])
            } else {
                (Direction::Against, ends[0])
            };
            path.push((k, direction, pcurve));
            at = to;
        }
        path
    }
}

/// A new edge between two points of a vertex: the end of a step face, shared with a face whose corner it splits or with
/// another step face; the edge between two faces that become neighbours; or a free edge of a face at the boundary.
///
/// Invariant: `ends` are two different points of the vertex; the curve runs from the first to the second over `range`.
/// It has two faces in `faces` and `steps` together, or one face as a free edge. Established by [`step_vertex_plan`] and
/// [`split_vertex_plan`].
struct CornerPlan {
    ends: [usize; 2],
    curve: Curve,
    range: (f64, f64),
    /// The faces of the skin it bounds: the face, where it hangs in a loop of the face, and its curve on the offset of
    /// the face.
    faces: Vec<(FaceId, Hang, PCurve)>,
    /// The step edges whose step faces it closes.
    steps: Vec<EdgeId>,
    tol: f64,
}

/// Where a new edge between two points of a vertex hangs in a loop of one of its faces.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
enum Hang {
    /// After this lane into the vertex, alone or with further new edges of that corner of the face.
    After(LaneId),
    /// In the loop that replaces this loop of the face, all of whose lanes lie on edges of a gap (the loop of an inner
    /// face of an annulus, [`split`]): a loop of new edges only.
    Around(LoopId),
}

/// A new edge of a step face, by what it is.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum StepEdge {
    /// An image of the step edge.
    Image(Image),
    /// The corner at this place of the corners of a vertex.
    Corner(VertexId, usize),
}

/// The step face at a step edge: between its two images, on the ruled surface along the common normal.
struct StepPlan {
    edge: EdgeId,
    surface: Surface,
    facing: Facing,
    /// Its loops, one, or two for a ring: the edges with their directions and their curves on the surface.
    loops: Vec<Vec<(StepEdge, Direction, PCurve)>>,
    deviation: f64,
}

/// The plan of a skin: the new geometry of every object, in the order of [`Skin`], with the range of every new edge
/// between its new vertices in the direction of its new curve.
///
/// Invariant: a plan that exists can be built: every edge keeps a length, every curve is defined over its range, and
/// every tolerance of an edge and of a point of a vertex is within the bound of the world. A plan without faces has
/// no edges, vertices or steps either, and at least one gap. Established by [`planned`].
pub(crate) struct Plan {
    faces: Vec<(FaceId, FacePlan)>,
    edges: Vec<(Image, EdgePlan)>,
    /// Per node, by the vertex that names it.
    vertices: Vec<(VertexId, VertexPlan)>,
    ranges: Vec<(f64, f64)>,
    steps: Vec<StepPlan>,
    /// The faces that vanish, with their edges and the vertices they draw together: they have no plan.
    gaps: Gaps,
}

impl Plan {
    /// The plan in which every face vanishes, into `gaps`: nothing is left of the faces.
    ///
    /// # Preconditions
    /// `gaps` holds a face.
    fn nothing(gaps: Gaps) -> Plan {
        assert!(
            gaps.first_cause().is_some(),
            "nothing is left of faces only where they vanish"
        );
        Plan {
            faces: Vec::new(),
            edges: Vec::new(),
            vertices: Vec::new(),
            ranges: Vec::new(),
            steps: Vec::new(),
            gaps,
        }
    }

    /// The vertex that names the node the plan draws `vertex` into: the one of the lowest ID among the vertices its
    /// gaps draw together with it, or the vertex itself ([`gap`]). The edges between the points of a node are those
    /// of [`Skin::corners`] under that vertex.
    ///
    /// # Cost
    /// O(log vertices of the gaps).
    pub(crate) fn node_of(&self, vertex: VertexId) -> VertexId {
        self.gaps.node_of(vertex)
    }

    /// Where every face of the plan vanishes, so that nothing is left of them, the failure that showed the first gap
    /// (the gap of the lowest face ID); none where a face is left.
    pub(crate) fn nothing_left(&self) -> Option<SkinError> {
        if self.faces.is_empty() {
            self.gaps.first_cause()
        } else {
            None
        }
    }

    /// The new curve of the edge `edge` of the faces of the plan, its range on it, and whether it runs against the
    /// old curve. None where a gap draws the edge into a point ([`gap`]).
    ///
    /// # Preconditions
    /// The edge is one of the faces the plan was made for, and no step: the faces on its sides move by one distance.
    pub(crate) fn edge(&self, edge: EdgeId) -> Option<(&Curve, (f64, f64), bool)> {
        let at = self.edges.iter().position(|(image, _)| *image == Image::Of(edge))?;
        Some((&self.edges[at].1.curve, self.ranges[at], self.edges[at].1.reversed))
    }

    /// The point of the vertex `vertex` at which the image of the edge `edge` ends at its end `end` (0 its start, 1 its
    /// end): its index among the points of the vertex and the point.
    ///
    /// # Preconditions
    /// The vertex is one of the faces the plan was made for, and the edge, no step, ends there at `end`.
    pub(crate) fn end_point(&self, vertex: VertexId, edge: EdgeId, end: usize) -> (usize, Vec3) {
        let plan = self.vertex_plan(vertex);
        let (k, _) = plan.on[&(Image::Of(edge), end)];
        (k, plan.points[k].0)
    }

    /// The new edges between two points of the vertex `vertex` that bound one face only (free edges at the boundary of
    /// the faces): per edge its index in the plan of the vertex and its two points, by their indices, in the direction
    /// of its curve.
    ///
    /// # Preconditions
    /// The vertex is one of the faces the plan was made for.
    pub(crate) fn free_corners(&self, vertex: VertexId) -> Vec<(usize, [usize; 2])> {
        let plan = self.vertex_plan(vertex);
        plan.corners
            .iter()
            .enumerate()
            .filter(|(_, corner)| corner.faces.len() == 1 && corner.steps.is_empty())
            .map(|(k, corner)| (k, corner.ends))
            .collect()
    }

    /// The new edge `corner` between two points of the vertex `vertex`: its curve, its range and its tolerance.
    ///
    /// # Preconditions
    /// The vertex is one of the faces the plan was made for, and the edge one of its new edges.
    pub(crate) fn corner(&self, vertex: VertexId, corner: usize) -> (&Curve, (f64, f64), f64) {
        let corner = &self.vertex_plan(vertex).corners[corner];
        (&corner.curve, corner.range, corner.tol)
    }

    /// The point `point` of the vertex `vertex`.
    ///
    /// # Preconditions
    /// The vertex is one of the faces the plan was made for, and the point one of its points.
    pub(crate) fn point(&self, vertex: VertexId, point: usize) -> Vec3 {
        self.vertex_plan(vertex).points[point].0
    }

    /// The plan of the vertex `vertex`.
    ///
    /// # Preconditions
    /// The vertex is one of the faces the plan was made for.
    fn vertex_plan(&self, vertex: VertexId) -> &VertexPlan {
        let node = self.gaps.node_of(vertex);
        &self
            .vertices
            .iter()
            .find(|(id, _)| *id == node)
            .expect("a vertex of the faces of the plan")
            .1
    }
}

/// The sign of the normal of a face that faces its surface so, against that of the surface.
fn sign_of(facing: Facing) -> f64 {
    match facing {
        Facing::Outward => 1.0,
        Facing::Inward => -1.0,
    }
}

/// The sign of the normal of a face against that of its surface.
fn facing_sign(face: FaceRef<'_>) -> f64 {
    sign_of(face.facing())
}

/// The normal of `face` at the place (u, v) of its surface, on the side the face faces.
fn normal_at(face: FaceRef<'_>, uv: Vec2) -> Vec3 {
    face.surface().normal(uv.x, uv.y) * facing_sign(face)
}

/// The lanes of `edge` in the faces of the plan, in the order of the lanes of the edge.
fn lanes_in<'w>(edge: EdgeRef<'w>, faces: &BTreeMap<FaceId, usize>) -> Vec<LaneRef<'w>> {
    edge.lanes()
        .filter(|lane| faces.contains_key(&lane.face().id()))
        .collect()
}

/// The lanes of the new edge `edge` in the faces of the plan around `gaps`: those of `edge` ([`lanes_in`]), and for the
/// edge of the lower ID of a face of two edges that vanishes, after them those of the edge drawn into it
/// ([`Gaps::drawn_into`]).
fn lanes_around<'w>(
    world: &'w World,
    edge: EdgeRef<'w>,
    faces: &BTreeMap<FaceId, usize>,
    gaps: &Gaps,
) -> Vec<LaneRef<'w>> {
    let mut lanes = lanes_in(edge, faces);
    if let Some(drawn) = gaps.drawn_into(edge.id()) {
        lanes.extend(lanes_in(world.edge(drawn), faces));
    }
    lanes
}

/// The image of the curve `curve` of an edge over [t0, t1] on the image `plan` of one of its faces, whose surface is
/// `base`: the curve with the parameter of the old one whose point at t is the image of the point of the old curve,
/// with how far it lies from that. The general case is the curve on the offset with the carried curve `on_offset` in
/// its parameter plane ([`FacePlan::carried`]), which closes with the period of the old curve where that has one and
/// `on_offset` repeats with it. Special cases, each measured against it at [`EDGE_PLACES`] parts and taken only where
/// it lies within the linear resolution of it:
///
/// | Old curve | Image |
/// |---|---|
/// | any, on a plane offset with its own parameters | the curve moved with the plane |
/// | a line | the line through the image of a point with the same direction: a ruling of a cylinder or a cone |
/// | a circle | the circle about the same axis through the image of a point: a circle around a surface of revolution |
///
/// Where the image is the identity nothing moves, and the image is the curve itself.
///
/// # Cost
/// One evaluation of the curve and of the offset per place; O(1) on a plane offset with its own parameters and for
/// the identity.
fn image(curve: &Curve, (t0, t1): (f64, f64), base: &Surface, plan: &FacePlan, on_offset: &PCurve) -> (Curve, f64) {
    if plan.identity {
        return (curve.clone(), 0.0);
    }
    if let (Surface::Plane(plane), true) = (base, plan.on_own) {
        let by = Transform::from_translation(plane.normal(0.0, 0.0) * plan.signed);
        return (curve.transformed(&by), 0.0);
    }
    let exact = |t: f64| {
        let uv = on_offset.eval(t);
        plan.surface.eval(uv.x, uv.y)
    };
    let candidate = match curve {
        Curve::Line(line) => {
            let moved = exact(t0) - line.eval(t0);
            Some(Curve::Line(Line::new(line.origin() + moved, line.direction())))
        }
        Curve::Circle(circle) => {
            // The image of a point of the circle, in the frame of the circle: along the axis the centre moves, away
            // from the axis the radius grows.
            let frame = circle.frame();
            let from_centre = exact(t0) - frame.origin();
            let along = from_centre.dot(frame.z());
            let radius = (from_centre - frame.z() * along).length();
            let centre = Transform::from_translation(frame.z() * along);
            (compare_exact(
                radius,
                LINEAR_RESOLUTION,
                "a radius against the smallest length: a circle below it is none",
            ) == Ordering::Greater)
                .then(|| Curve::Circle(Circle::new(frame.transformed(&centre), radius)))
        }
        Curve::Ellipse(_) | Curve::Nurbs(_) | Curve::Surface(_) => None,
    };
    let general = || {
        // The image has the parameter of the old curve and closes where that does: with the period of the old curve,
        // after which its curve in the parameter plane repeats. The winding of that curve is a whole number of periods
        // of the surface only up to its rounding, which tells no closure.
        let closes = curve
            .period()
            .filter(|&period| on_offset.repeat().is_some_and(|repeat| same_parameter(repeat, period)));
        let on = match closes {
            Some(period) => SurfaceCurve::closing(plan.surface.clone(), on_offset.clone(), period),
            None => SurfaceCurve::new(plan.surface.clone(), on_offset.clone()),
        };
        (Curve::Surface(Arc::new(on)), 0.0)
    };
    let Some(candidate) = candidate else {
        return general();
    };
    let mut deviation = 0.0;
    for k in 0..=EDGE_PLACES {
        let t = part_bound(t0, t1, EDGE_PLACES, k);
        deviation = larger_exact(
            deviation,
            candidate.eval(t).dist(exact(t)),
            "distances of a candidate from the curve on the offset, the largest of which is its deviation",
        );
    }
    match compare_exact(
        deviation,
        LINEAR_RESOLUTION,
        "the deviation of a special case against the resolution it has to meet: at it, it has met it",
    ) {
        Ordering::Less | Ordering::Equal => (candidate, deviation),
        Ordering::Greater => general(),
    }
}

/// A face of a skin before its image is a surface: what the points of its new vertices and edges are sought on. Its
/// image is the set of the points at its distance from its base surface ([`AtDistance`]), which needs no region and no
/// surface of its own; a place (u, v) of the face lies there at μ(u, v) ([`FaceImage`]).
struct Moving {
    /// The base surface of the image, run on straight beside the image of the box of the face
    /// ([`Surface::straight_beyond`]), so that images of faces that are tangent where they meet part beyond and meet
    /// what they grow towards.
    surface: Surface,
    /// The surface of the face itself.
    original: Surface,
    /// Whether the base surface is the surface of the face, with its parameters.
    on_own: bool,
    /// Whether the base surface is regular wherever the surface of the face is: that surface itself, or its image
    /// under a similarity with its parameters ([`FaceImage::moved`]).
    regular_as_own: bool,
    /// μ.
    carry: Carry,
    /// The distance along the normal of the face, as given.
    distance: f64,
    /// The distance along the normal of the base surface.
    signed: f64,
    /// How the image faces its base surface.
    facing: Facing,
    /// The image of the box of the face in the parameter plane of its surface.
    own: Box2,
    /// Whether the image is the identity.
    identity: bool,
    /// The image as given.
    image: FaceImage,
}

impl Moving {
    /// A lens between a planar boundary and a round carried by the lens.
    /// Both displaced sides must lie strictly outside the image of the plane. The normal cone excludes
    /// interior extrema of height on the regular offset, so the entire patch has passed.
    ///
    /// # Cost
    /// Constant work to exclude other boundaries. For a lens, two indexed lookups, a normal
    /// cone and the projected extents of the two lifted PCurves over their spans.
    fn passed_opening(
        &self,
        face: FaceRef<'_>,
        plan: &FacePlan,
        index: &BTreeMap<FaceId, usize>,
        moving: &[Moving],
    ) -> Option<FaceId> {
        if self.identity || !self.on_own || classify(self.distance, LINEAR_RESOLUTION) != Comparison::Less {
            return None;
        }
        let mut lanes = face.lanes();
        let (Some(a), Some(b), None) = (lanes.next(), lanes.next(), lanes.next()) else {
            return None;
        };
        if face.loops().count() != 1 || !face.has_simple_boundary() || a.start_vertex()?.id() == b.start_vertex()?.id()
        {
            return None;
        }
        let across = [a.partner()?, b.partner()?];
        let supports = [
            &moving[*index.get(&across[0].face().id())?],
            &moving[*index.get(&across[1].face().id())?],
        ];
        let (cap, round) = MeetingSide::at_opening(across, supports)?;
        if !self.shares_offset(supports[round]) {
            return None;
        }
        let Surface::Plane(plane) = &supports[cap].surface else {
            return None;
        };
        let normal = plane.frame().z() * sign_of(supports[cap].facing);
        let contact = across[round].edge();
        let initial = (contact.middle() - plane.frame().origin()).dot(normal);
        if classify(initial, contact.tolerance() + across[cap].edge().tolerance()) != Comparison::Less {
            return None;
        }
        let cone = face.surface().normal_cone(face.uv_box());
        if cone.contains(normal) || cone.contains(-normal) {
            return None;
        }
        for lane in [a, b] {
            let edge = lane.edge();
            let curve = Curve::Surface(Arc::new(SurfaceCurve::new(
                plan.surface.clone(),
                plan.carried(lane.pcurve()),
            )));
            let part = pm_geometry::CurvePart {
                curve: &curve,
                t0: edge.t0(),
                t1: edge.t1(),
                tol: edge.tolerance() + plan.deviation,
            };
            if !part.lies_beyond(supports[cap].image_of(Vec2::ZERO), normal) {
                return None;
            }
        }
        Some(face.id())
    }

    /// Whether both original Faces undergo the same offset, with their parameters unchanged.
    fn shares_offset(&self, other: &Moving) -> bool {
        self.on_own && other.on_own && self.image.is_same_as(&other.image)
    }

    /// Whether this face and `other` are one face of the image where they meet: both on one surface, facing one side,
    /// under one image ([`FaceImage::is_same_as`]).
    fn is_one_with(&self, other: &Moving) -> bool {
        self.original == other.original && self.facing == other.facing && self.image.is_same_as(&other.image)
    }

    /// The face `face` under the image `image`.
    fn of(face: FaceRef<'_>, image: &FaceImage) -> Moving {
        let own = image.carry.region(face.uv_box());
        let base = image.base.as_ref().unwrap_or(face.surface());
        let facing = if image.carry.mirrors() {
            face.facing().reversed()
        } else {
            face.facing()
        };
        Moving {
            surface: base.straight_beyond(own),
            original: face.surface().clone(),
            on_own: image.base.is_none() && image.carry.0.is_none(),
            regular_as_own: image.similar || (image.base.is_none() && image.carry.0.is_none()),
            carry: image.carry,
            distance: image.distance,
            signed: image.distance * sign_of(facing),
            facing,
            own,
            identity: image.is_identity(),
            image: image.clone(),
        }
    }

    /// The offset of a cone trimmed at its narrow end by a planar disc. The sharp ring is the
    /// intersection of the images. Its old feet may lie beyond the new apex. Only the wide end
    /// has to survive for the cone to carry the new ring or close over the disc.
    ///
    /// Returns no plan for other boundaries or changes of support. A cap at or beyond the
    /// apex vanishes and its ring closes on the cone through the ordinary gap construction.
    ///
    /// # Cost
    /// For an offset cone, the disc test of its Loops, one closed-form offset and the
    /// parameter reach of the planned region. Other images take constant time.
    fn capped_cone(
        &self,
        face: FaceRef<'_>,
        needed: &Needed,
        index: &BTreeMap<FaceId, usize>,
        moving: &[Moving],
        gaps: &Gaps,
    ) -> Result<Option<FacePlan>, Stop> {
        if !self.on_own || !matches!(self.surface, Surface::Cone(_)) {
            return Ok(None);
        }
        let discs = face.disc_loops();
        let Some(lane) = face
            .loops()
            .enumerate()
            .find(|(i, rim)| rim.winding().0 != 0 && discs.contains(i))
            .and_then(|(_, rim)| rim.lanes().next())
        else {
            return Ok(None);
        };
        let Some(cap) = lane.partner().map(|other| other.face()) else {
            return Ok(None);
        };
        if !lane.edge().is_ring() || cap.lanes().count() != 1 || !matches!(cap.surface(), Surface::Plane(_)) {
            return Ok(None);
        }
        let Ok(found) = self.surface.offset(self.signed, Box2::from_point(self.own.max)) else {
            return Ok(None);
        };
        let Surface::Cone(cone) = &found.surface else {
            return Ok(None);
        };
        if !gaps.closes(lane.edge().id()) {
            let Some(&k) = index.get(&cap.id()) else {
                return Ok(None);
            };
            let plane = &moving[k];
            if !plane.on_own {
                return Ok(None);
            }
            // A plane cutting a closed ring crosses every generator on the same side of the apex.
            // Its parallel translate does so exactly while the axis meets it ahead of the apex.
            let normal = plane.surface.normal(0.0, 0.0);
            let d = normal.dot(plane.surface.eval(0.0, 0.0) - cone.apex()) + plane.signed;
            let reach = (self.own.max.y - self.own.min.y).abs();
            let gap = match normal.side_within(cone.frame().z(), reach, lane.edge().tolerance()) {
                Comparison::Greater => d,
                Comparison::Less => -d,
                Comparison::Within => return Ok(None),
            };
            match classify(gap, lane.edge().tolerance()) {
                Comparison::Greater => {}
                Comparison::Within | Comparison::Less => {
                    return Err(Stop::Gone(
                        vec![cap.id()],
                        Vec::new(),
                        SkinError::Collapses(lane.edge().id()),
                    ));
                }
            }
        }
        let room = needed.widened(&self.surface, needed.room).translated(found.shift);
        let region = found.surface.domain(room).range;
        Ok(Some(FacePlan::over(self, found, region)))
    }

    /// The image of the face as the points at its distance from its base surface, for one whose foot lies near `near`,
    /// a place of the base surface.
    fn side(&self, near: Vec2) -> AtDistance<'_> {
        AtDistance {
            surface: &self.surface,
            distance: self.signed,
            near,
        }
    }

    /// [`Moving::side`] for one whose foot lies near the image of the place `uv` of the face.
    fn side_at(&self, uv: Vec2) -> AtDistance<'_> {
        self.side(self.carry.point(uv))
    }

    /// The image of the place `uv` of the face: its point on the base surface at μ(`uv`), moved by the distance along
    /// the normal.
    fn image_of(&self, uv: Vec2) -> Vec3 {
        let at = self.carry.point(uv);
        self.surface.eval(at.x, at.y) + self.surface.normal(at.x, at.y) * self.signed
    }

    /// How the image moves the point of the face at `uv`: from it to its image. For an offset on the surface of the
    /// face the distance along the normal of the face; otherwise the image less the point.
    ///
    /// # Cost
    /// A normal; for an image on another surface or with other parameters two evaluations and a normal.
    fn displacement(&self, uv: Vec2) -> Vec3 {
        if self.identity {
            return Vec3::ZERO;
        }
        if self.on_own {
            return self.original.normal(uv.x, uv.y) * self.signed;
        }
        self.image_of(uv) - self.original.eval(uv.x, uv.y)
    }

    /// How far the image moves the point of the face at `uv` ([`Moving::displacement`]): for an offset on the surface
    /// of the face the distance as given.
    fn moves(&self, uv: Vec2) -> f64 {
        if self.on_own {
            return self.distance.abs();
        }
        self.displacement(uv).length()
    }

    /// The unit normal of the base surface at the image of the place `uv` of the face, on the side the image faces.
    fn normal_of(&self, uv: Vec2) -> Vec3 {
        let at = self.carry.point(uv);
        self.surface.normal(at.x, at.y) * sign_of(self.facing)
    }

    /// The unit direction of the edge of `lane`, a lane of the face, as the image carries it at the place `t` of the
    /// edge (`uv` on the face): the tangent of the curve of the lane carried to the base surface, in the direction of
    /// the edge (not of the lane). The image of an edge under a turn is the edge turned, whatever the angle; under an
    /// offset on the surface of the face it runs as the edge does. None where the lane has no direction on the base
    /// surface there.
    ///
    /// # Cost
    /// The first derivatives of the curve of the lane and of the base surface.
    fn carried_tangent(&self, lane: LaneRef<'_>, t: f64, uv: Vec2) -> Option<Vec3> {
        let direction = self.carry.direction(lane.pcurve().derivatives(t, 1).at(1));
        let at = self.carry.point(uv);
        let d = self.surface.derivatives(at.x, at.y, 1);
        (d.at(1, 0) * direction.x + d.at(0, 1) * direction.y).normalized()
    }
}

/// The faces an edge joins: one on either side of it.
const FACES_OF_A_JOIN: usize = 2;

/// What the new curve of an edge of a skin is.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum EdgeKind {
    /// Its image: an edge of one face of the skin, or between two faces whose images of it agree (they are tangent
    /// along it and move by one distance, or neither moves), where the image surfaces touch along it or its stored
    /// curves hold the new edge ([`edge_kinds`]); or across a crease between two faces offset by one distance that
    /// closes at its ends, where the plan holds it ([`crease_kind`]).
    Image,
    /// The image of the Lane that moves, sliding tangentially on the stationary Face.
    Slide(LaneId),
    /// An image on each image of its two faces, whose images of it differ and whose normals there agree: an offset of
    /// two faces tangent along it by different distances.
    Step,
    /// The branch of the intersection of the images of its two faces that continues it.
    Sharp,
}

/// How the two faces of a place of an edge take it: where each image puts the place, and how far the farther of the
/// two moves it.
struct PlaceImages {
    /// The parameter of the place on the edge.
    t: f64,
    /// (u, v) of the place on each face, in the order of the lanes.
    uv: [Vec2; 2],
    /// The point of the image of each face, in the order of the lanes.
    points: [Vec3; 2],
    /// The larger of the distances by which the two images move the place.
    lever: f64,
}

impl PlaceImages {
    /// The images of the place `t` of the edge of the lanes `lanes` under `moving`, the two faces of the lanes.
    fn at(t: f64, point: Vec3, lanes: [LaneRef<'_>; 2], moving: [&Moving; 2]) -> PlaceImages {
        let uv = [lanes[0].pcurve().eval(t), lanes[1].pcurve().eval(t)];
        PlaceImages {
            t,
            uv,
            points: [0, 1].map(|k| point + moving[k].displacement(uv[k])),
            lever: lever(moving[0].moves(uv[0]), moving[1].moves(uv[1])),
        }
    }

    /// The images of the places of `edge` under `moving`, the faces of its lanes `lanes`: [`EDGE_PLACES`] parts with
    /// both ends; with the lever of the edge, the longest distance by which an image moves one of its places. The
    /// normals of the two image surfaces at a place are compared over the lever of the edge: the extent over which
    /// the new curve of the edge is sought beside it, also at a place that does not move (where an image turns about
    /// it).
    ///
    /// # Cost
    /// Per place the displacement of both faces.
    fn along(edge: EdgeRef<'_>, lanes: [LaneRef<'_>; 2], moving: [&Moving; 2]) -> (Vec<PlaceImages>, f64) {
        let places: Vec<PlaceImages> = (0..=EDGE_PLACES)
            .map(|k| {
                let t = part_bound(edge.t0(), edge.t1(), EDGE_PLACES, k);
                PlaceImages::at(t, edge.curve().eval(t), lanes, moving)
            })
            .collect();
        let longest = places.iter().fold(0.0, |longest, place| lever(longest, place.lever));
        (places, longest)
    }

    /// Whether the side swept along the Edge bounds the result at one of the measured places.
    fn step_along(lanes: [LaneRef<'_>; 2], moving: [&Moving; 2], moved: usize) -> bool {
        let edge = lanes[0].edge();
        let (places, _) = Self::along(edge, lanes, moving);
        places.iter().any(|place| place.step_stands(edge, lanes, moved))
    }

    /// Whether a step stands at the place where the face of the lane `moved` (0 or 1 in `lanes`) moves on steps
    /// ([`FaceImage::on_steps`]) and the face of the other lane is at rest: whether the side at the edge of what the
    /// face sweeps bounds the result. The face adds what it sweeps where the ruling from the place to its image points
    /// out of the face, and takes it away where the ruling points into it; the side bounds the result where the
    /// ruling lies outside the material at the edge for the one and inside it for the other. The material at the
    /// edge is the wedge between the faces: the side of the tangent plane of each face it bounds, both sides at a
    /// convex edge and either at a concave one; at a smooth edge the tangent planes agree, and both readings agree.
    /// A ruling along the face at rest lies on the boundary of the wedge: on the continuation of the face beyond the
    /// edge where the edge is convex for an addition or concave for a removal, a step in the plane of that face which
    /// bounds the result beside it; on the face itself otherwise, which meets the image as without steps.
    ///
    /// | Ruling against the moved face | Ruling against the face at rest | Step |
    /// |---|---|---|
    /// | out of it (adds) | out of it | stands: outside the material at any edge |
    /// | into it (takes away) | into it | stands: inside the material at any edge |
    /// | out of it (adds) | into it or along it | stands at a convex edge; at a concave one the ruling lies in the material or on the face at rest |
    /// | into it (takes away) | out of it or along it | stands at a concave edge; at a convex one the ruling lies outside the material or on the face at rest |
    /// | along it (within the linear resolution) | any | none: the place does not leave the face |
    ///
    /// # Cost
    /// The normals of both faces at the place; where the convexity decides, the convexity of the edge there.
    fn step_stands(&self, edge: EdgeRef<'_>, lanes: [LaneRef<'_>; 2], moved: usize) -> bool {
        let rest = 1 - moved;
        let ruling = self.points[moved] - self.points[rest];
        let out_of = |k: usize| match classify(ruling.dot(lanes[k].face().normal(self.uv[k])), LINEAR_RESOLUTION) {
            Comparison::Greater => Some(true),
            Comparison::Less => Some(false),
            Comparison::Within => None,
        };
        let Some(adds) = out_of(moved) else {
            return false;
        };
        // Out of both faces the ruling lies outside the material, into both inside it, at any edge; out of one and
        // into the other, or along the face at rest, the convexity of the edge decides.
        if out_of(rest) == Some(adds) {
            return true;
        }
        let convex = match edge.convexity(self.t) {
            Convexity::Convex(_) | Convexity::Smooth => true,
            Convexity::Concave(_) => false,
        };
        convex == adds
    }

    /// Whether the two images put the place at one point within the linear resolution.
    fn agree(&self) -> bool {
        self.points[0].coincides(self.points[1], LINEAR_RESOLUTION)
    }

    /// Whether the two image surfaces touch at a place whose images agree within `tol`, or
    /// cross there. The normals at a touch point the same way within `tol`
    /// over `room`, the longest distance by which an image moves a place of the edge ([`PlaceImages::along`]).
    /// Where no image moves a place of the edge (`room` 0), the images are the faces themselves, which touch where
    /// the solid records the edge smooth: over no room the normals tell nothing.
    ///
    /// # Cost
    /// The normals of both image surfaces where `room` is not 0; O(1) otherwise.
    fn touch(&self, edge: EdgeRef<'_>, [a, b]: [&Moving; 2], room: f64, tol: f64) -> bool {
        match compare_exact(
            room,
            0.0,
            "the room of an edge is 0 exactly where no image moves a place of it",
        ) {
            Ordering::Equal => edge.is_smooth(),
            Ordering::Less | Ordering::Greater => {
                a.normal_of(self.uv[0])
                    .is_same_direction_within(b.normal_of(self.uv[1]), room, tol)
            }
        }
    }
}

/// The kind of each edge around the gaps and the set of steps. A step has two images, so the ends of the other
/// edges can be checked only after all steps are known. The two sides of a step have separate ends in the skin.
///
/// # Preconditions
/// `ids` are the edges kept around the gaps. `index` maps each face of the skin to its place in `moving`.
///
/// # Cost
/// One classification along each edge and a check of each end of the edges left undecided. O(edges) storage.
fn edge_kinds(
    world: &World,
    ids: &[EdgeId],
    index: &BTreeMap<FaceId, usize>,
    moving: &[Moving],
    gaps: &Gaps,
) -> (BTreeMap<EdgeId, EdgeKind>, BTreeSet<EdgeId>) {
    let mut kinds = BTreeMap::new();
    let mut steps = BTreeSet::new();
    let mut pending = Vec::new();
    for &id in ids {
        let edge = world.edge(id);
        // The faces across a vanished lens and those at the ring of a met pair meet along a new branch, and so do those
        // of a crease that does not hold its image.
        let kind = if gaps.drawn_into(id).is_some() || gaps.is_met_ring(edge) || gaps.is_cut(id) {
            Some(EdgeKind::Sharp)
        } else {
            kind_along(edge, index, moving)
        };
        if let Some(kind) = kind {
            kinds.insert(id, kind);
            if kind == EdgeKind::Step {
                steps.insert(id);
            }
        } else {
            pending.push(id);
        }
    }
    for id in pending {
        let held = gaps.ends(world.edge(id)).into_iter().enumerate().all(|(end, vertex)| {
            vertex.is_none_or(|v| {
                let node = gaps.node(world, v.id());
                keeps_end(&node, (Image::Of(id), end), index, moving, &steps, gaps)
            })
        });
        kinds.insert(id, if held { EdgeKind::Image } else { EdgeKind::Sharp });
    }
    (kinds, steps)
}

/// Whether the corners connected to `end` share one image of the vertex. Corners are joined by common image ends.
/// Each side of a step has its own image, and the two ends of a closed edge have distinct keys.
///
/// # Preconditions
/// `end` belongs to the node, and `steps` holds every step at it.
///
/// # Cost
/// For k corners, O(k log k) work for the groups and O(k) temporary storage, plus collecting the corners and
/// evaluating their images.
fn keeps_end(
    node: &Node<'_>,
    end: (Image, usize),
    index: &BTreeMap<FaceId, usize>,
    moving: &[Moving],
    steps: &BTreeSet<EdgeId>,
    gaps: &Gaps,
) -> bool {
    let corners = corners_at(node, index, gaps);
    let mut groups = DisjointSets::new(corners.len());
    let mut at = BTreeMap::new();
    for (k, corner) in corners.iter().enumerate() {
        for key in corner.ends(steps, gaps) {
            if let Some(other) = at.insert(key, k) {
                groups.union(k, other);
            }
        }
    }
    let group = groups.find(at[&end]);
    let images = corner_images(&corners, index, moving);
    let connected = images
        .iter()
        .copied()
        .enumerate()
        .filter_map(|(k, (point, _))| (groups.find(k) == group).then_some(point));
    one_image(node, connected).is_some()
        || free_crease_end(node, &corners, &images, index, moving).is_some_and(|(id, _)| id == end.0.edge())
}

/// A single crease reaching the free rim at a Vertex between two Faces, with its offset
/// Point and tolerance. Both rim Edges keep their images. Their ends can share a Vertex
/// at the midpoint if its tolerance holds both displacements and the old Vertex tolerance.
/// The crease must also qualify as an image along the Edge and its PCurves must fit.
///
/// # Preconditions
/// `images` holds the image of each corner in order.
///
/// # Cost
/// Constant space and a bounded number of Face lookups.
fn free_crease_end(
    node: &Node<'_>,
    corners: &[Corner<'_>],
    images: &[(Vec3, f64)],
    index: &BTreeMap<FaceId, usize>,
    moving: &[Moving],
) -> Option<(EdgeId, (Vec3, f64))> {
    let ([first, second], [(a, _), (b, _)]) = (corners, images) else {
        return None;
    };
    if node.is_drawn() || first.face == second.face {
        return None;
    }
    let across = |corner: &Corner<'_>| {
        let paired = |lane: LaneRef<'_>| {
            lane.partner()
                .is_some_and(|other| index.contains_key(&other.face().id()))
        };
        match (paired(corner.into), paired(corner.out)) {
            (true, false) => Some(corner.into.edge().id()),
            (false, true) => Some(corner.out.edge().id()),
            _ => None,
        }
    };
    let id = across(first)?;
    if across(second)? != id || !is_crease_in(node.vertices()[0].world().edge(id), index, moving) {
        return None;
    }
    let tol = node.tolerance() + a.dist(*b) * 0.5;
    storable(tol).then_some((id, ((*a + *b) * 0.5, tol)))
}

/// The kind of `edge` where its places determine it, or none where [`edge_kinds`] must check its ends.
/// The lanes in the faces of the skin (`index` by their IDs) give the images under `moving` at
/// [`EDGE_PLACES`] + 1 places along the edge, including its ends.
///
/// | Images of the places | Normals of the image surfaces at the images | Edge |
/// |---|---|---|
/// | one face at rest (the identity), the other moved on steps ([`FaceImage::on_steps`]), the step standing at a place ([`PlaceImages::step_stands`]) | – | [`EdgeKind::Step`] |
/// | agree at every place | the image surfaces touch at every place ([`PlaceImages::touch`]) | [`EdgeKind::Image`] |
/// | agree at every place | the image surfaces cross at a place | [`EdgeKind::Sharp`]; [`EdgeKind::Image`] where the stored curves hold the new edge (below) |
/// | differ at a crease | – | the ends decide for a closing crease or one touching throughout its interior; otherwise [`EdgeKind::Sharp`] ([`crease_kind`]) |
/// | the moved Lane slides on the stationary Face | agree along both the old and new contact | [`EdgeKind::Slide`] |
/// | differ at a place | agree at every place, the same direction over the lever of the edge ([`PlaceImages::along`]) | [`EdgeKind::Step`] |
/// | differ at a place | differ at a place | [`EdgeKind::Sharp`] |
///
/// Where the image surfaces cross along the edge, the new edge is the branch of their intersection through the
/// images of its places. The stored curves of the edge and of its lanes are that branch over the range of the edge,
/// so its image is the special case where they hold the new edge: where they are analytic ([`EdgeRef::is_analytic`]),
/// closed forms that go on beyond the ends as the same curves, or where each end of the edge keeps its place in
/// its connected group of corners ([`keeps_end`]). A vertex that moves along a NURBS edge or a curve on a
/// surface may move past what is stored of the edge, where only the branch is known.
/// Where the image surfaces touch, no branch can be followed, and the edge is its image as far as its stored
/// curves go on: a vertex that moves along it past where they end has no point there.
///
/// An edge of one face of the skin, or of one face on both sides, is its image. Special cases that give the same
/// without an evaluation: between two faces whose images are the identity the images agree, and the image surfaces
/// are the faces, which touch where the edge is stored as smooth; along an edge stored as smooth between two faces
/// offset on their own surfaces the normals agree, and the images differ by the difference of the two distances.
/// Between two faces offset on their own surfaces by one distance along an edge not stored as smooth whose images
/// differ at a place, a crease, they part there by the distance times the angle between the faces, and the image is
/// the new edge where the crease closes at its ends and its plan holds it ([`crease_kind`]); otherwise the offsets are
/// intersected.
///
/// # Cost
/// O(1) for the special cases; for a crease that of [`crease_kind`]; otherwise per place the displacement of both
/// faces, and where the images differ, or agree and something moves the edge, the normals of both image surfaces.
fn kind_along(edge: EdgeRef<'_>, index: &BTreeMap<FaceId, usize>, moving: &[Moving]) -> Option<EdgeKind> {
    let lanes = lanes_in(edge, index);
    let [first, second] = lanes.as_slice() else {
        return Some(EdgeKind::Image);
    };
    if first.face().id() == second.face().id() {
        return Some(EdgeKind::Image);
    }
    let (a, b) = (&moving[index[&first.face().id()]], &moving[index[&second.face().id()]]);
    // A face moved on steps beside a face at rest: a step where it bounds the result at a place, else the images
    // meet as without steps.
    let on_steps = |on: &Moving, beside: &Moving| on.image.on_steps && !on.identity && beside.identity;
    let moved = [on_steps(a, b), on_steps(b, a)].iter().position(|&on| on);
    if let Some(moved) = moved
        && PlaceImages::step_along([*first, *second], [a, b], moved)
    {
        return Some(EdgeKind::Step);
    }
    // Images that agree at every place: the image where the image surfaces touch or the stored curves hold the edge.
    let agreeing = |touch: bool| (touch || edge.is_analytic()).then_some(EdgeKind::Image);
    if a.identity && b.identity {
        return agreeing(edge.is_smooth());
    }
    if edge.is_smooth() && a.on_own && b.on_own {
        return Some(match classify((a.distance - b.distance).abs(), LINEAR_RESOLUTION) {
            Comparison::Less | Comparison::Within => EdgeKind::Image,
            Comparison::Greater => EdgeKind::Step,
        });
    }
    let (places, lever) = PlaceImages::along(edge, [*first, *second], [a, b]);
    if places.iter().all(PlaceImages::agree) {
        return agreeing(
            places
                .iter()
                .all(|place| place.touch(edge, [a, b], lever, LINEAR_RESOLUTION)),
        );
    }
    if is_crease(edge, [a, b]) {
        return crease_kind(edge, [*first, *second], [a, b], &places);
    }
    let normals_agree = places.iter().all(|place| {
        let (na, nb) = (a.normal_of(place.uv[0]), b.normal_of(place.uv[1]));
        na.is_same_direction_within(nb, lever, LINEAR_RESOLUTION)
    });
    if !normals_agree {
        return Some(EdgeKind::Sharp);
    }
    // A tangent rim can move on the neighbouring Face without sweeping out a step.
    // The full Curve still has to hold on both Faces when its PCurves are made.
    if edge.is_smooth() && a.identity != b.identity {
        let i = usize::from(a.identity);
        let [carrier, held] = [[a, b], [b, a]][i];
        let slides = |place: &PlaceImages| {
            let p = place.points[i];
            let origin = place.uv[1 - i];
            let Ok(uv) = held.surface.foot(p, origin, held.own, PROJECTION_TARGET) else {
                return false;
            };
            p.coincides(held.surface.eval(uv.x, uv.y), edge.tolerance())
                && held
                    .normal_of(uv)
                    .is_same_direction_within(carrier.normal_of(place.uv[i]), lever, LINEAR_RESOLUTION)
        };
        if places.iter().all(slides) {
            return Some(EdgeKind::Slide([first, second][i].id()));
        }
    }
    Some(EdgeKind::Step)
}

/// Whether `edge` is a crease of the skin: an edge between two faces, `a` and `b`, offset on their own surfaces by one
/// distance beyond the linear resolution, that is not stored as smooth. Its images under the two faces part by the
/// distance times the angle between the faces; at the distance 0 they are the edge. Whether the image under one is the
/// new edge, its ends and its plan decide ([`crease_kind`]).
fn is_crease(edge: EdgeRef<'_>, [a, b]: [&Moving; 2]) -> bool {
    a.on_own
        && b.on_own
        && !edge.is_smooth()
        && classify(a.distance.abs(), LINEAR_RESOLUTION) == Comparison::Greater
        && matches!(
            classify((a.distance - b.distance).abs(), LINEAR_RESOLUTION),
            Comparison::Less | Comparison::Within
        )
}

/// A place of a crease ([`is_crease`]) as the image under one face lies over the other: the foot of the image on the
/// base surface of the other face, the distance of the image from the exact offset of the other face there, and how far
/// the two images of the place lie apart.
struct CreasePlace {
    /// (u, v) of the foot on the base surface of the other face.
    foot: Vec2,
    /// The distance of the image from the exact offset of the other face, along the normal at the foot.
    off: f64,
    /// The distance between the images of the place under the two faces.
    apart: f64,
}

/// The places of the crease `edge` ([`EDGE_PLACES`] parts with both ends) as its image under the face of `lanes[0]`,
/// moved by `a`, lies over the face of `lanes[1]`, moved by `b` ([`CreasePlace`]). The foot is sought on the base
/// surface of the second face wherever it is defined, from the place of its lane: across a crease that opens towards
/// the offset the image lies beyond the edge, over the continuation of the second face, which grows to it.
///
/// # Returns
/// None where a place has no foot.
///
/// # Cost
/// Per place two images and a foot on the base surface of the second face.
fn crease_places(edge: EdgeRef<'_>, lanes: [LaneRef<'_>; 2], [a, b]: [&Moving; 2]) -> Option<Vec<CreasePlace>> {
    let domain = b.surface.domain(Box2::unbounded()).range;
    (0..=EDGE_PLACES)
        .map(|k| {
            let t = part_bound(edge.t0(), edge.t1(), EDGE_PLACES, k);
            let (uv_a, uv_b) = (lanes[0].pcurve().eval(t), lanes[1].pcurve().eval(t));
            let image = a.image_of(uv_a);
            let foot = b
                .surface
                .foot(image, b.carry.point(uv_b), domain, PROJECTION_TARGET)
                .ok()?;
            let on = b.surface.eval(foot.x, foot.y) + b.surface.normal(foot.x, foot.y) * b.signed;
            Some(CreasePlace {
                foot,
                off: image.dist(on),
                apart: image.dist(b.image_of(uv_b)),
            })
        })
        .collect()
}

/// The kind of the crease `edge` ([`is_crease`]) between the faces of `lanes` under `moving`, with the images of its
/// places `places` ([`PlaceImages::along`]). The ends decide where both agree or where every
/// interior place agrees and the offsets touch ([`edge_kinds`]). A ring, a crease with a
/// transverse interior and separated ends, or one whose plan cannot hold its image is sharp.
/// Across a crease at the angle α the images of a place under the two
/// faces part by d · sin α, but the image under either face lies on the offset of the other within d · (1 − cos α) and
/// the bend of that offset over the parting: second order. So the image is the new edge where the crease closes at
/// its ends: where they keep one image of their vertices ([`keeps_end`]), as between the pieces of a round, which are
/// tangent to the supports at the ends of their edge. Where the faces part at an end as along the edge, as two planes
/// creased by 0.003 rad do, and around a ring, which closes nowhere, the image ends nowhere the offsets meet, and they
/// are intersected. A crease that closes is still cut where its plan does not hold the image ([`Stop::Cut`]): its curve on
/// the other face, that of the feet of its points ([`feet_of`]), lies off the image by more than a plan may hold
/// ([`storable`]), or is not found. Its tolerance is that of its plan, and so is the decision. The tolerance of the plan
/// holds each of four distances whose sum bounds how far the exact image under the first face lies from the exact
/// offset of the second ([`CREASE_PLAN_TERMS`]): so where that distance exceeds four times what a plan may hold at one
/// of the places of the crease ([`crease_places`]), either way, no plan holds it, and it is cut before one is made. The tolerance of the image and
/// the zone of the crossing ([`on_crossing`]) part at small angles in opposite directions: of two pieces of a round
/// that part along their edge by 0.003 rad, offset by 2, the image lies 1.2·10⁻⁵ from the other offset, while their
/// crossing is determined to 0.005 only by offsets within 2·10⁻⁵.
///
/// # Cost
/// One pass over the places and, for a candidate image, [`crease_places`] either way.
fn crease_kind(
    edge: EdgeRef<'_>,
    lanes: [LaneRef<'_>; 2],
    [a, b]: [&Moving; 2],
    places: &[PlaceImages],
) -> Option<EdgeKind> {
    let closes = edge.start().is_some()
        && [places.first(), places.last()]
            .iter()
            .all(|end| end.is_some_and(PlaceImages::agree));
    // Where the distance at a place exceeds the sum of its terms at what a plan may hold, one of them exceeds it.
    let unheld = |lanes: [LaneRef<'_>; 2], moving: [&Moving; 2]| {
        crease_places(edge, lanes, moving)
            .is_some_and(|places| places.iter().any(|place| !storable(place.off / CREASE_PLAN_TERMS)))
    };
    let touches_inside = !closes
        && edge.start().is_some()
        && places[1..EDGE_PLACES]
            .iter()
            .all(|p| p.agree() && p.touch(edge, [a, b], p.lever, LINEAR_RESOLUTION));
    ((!closes && !touches_inside) || (unheld(lanes, [a, b]) && unheld([lanes[1], lanes[0]], [b, a])))
        .then_some(EdgeKind::Sharp)
}

/// Whether `edge` is a crease ([`is_crease`]) between two faces of the skin (`index` by their IDs) under `moving`.
///
/// # Cost
/// O(lanes of the edge · log faces).
fn is_crease_in(edge: EdgeRef<'_>, index: &BTreeMap<FaceId, usize>, moving: &[Moving]) -> bool {
    match lanes_in(edge, index).as_slice() {
        [first, second] => {
            let faces = [first, second].map(|lane| index[&lane.face().id()]);
            faces[0] != faces[1] && is_crease(edge, [&moving[faces[0]], &moving[faces[1]]])
        }
        _ => false,
    }
}

/// Holds on each face of the crease `edge` ([`is_crease`]) that is its image the feet of the image under the other face
/// ([`crease_places`]), as [`Needed::hold_beside`] holds the points of a sharp edge, with the room of how far the two
/// images of a place lie apart: across a crease that opens towards the offset the new edge lies beyond the old one on
/// the continuation of the face it is not the image under, which grows to it. Nothing for an image edge of another
/// kind.
///
/// # Cost
/// That of [`crease_places`] either way, and per place a box of a curve in the parameter plane.
fn hold_crease(edge: EdgeRef<'_>, index: &BTreeMap<FaceId, usize>, moving: &[Moving], needed: &mut [Needed]) {
    if !is_crease_in(edge, index, moving) {
        return;
    }
    let lanes = lanes_in(edge, index);
    let faces = [lanes[0], lanes[1]].map(|lane| index[&lane.face().id()]);
    for (from, onto) in [(0, 1), (1, 0)] {
        let lanes = [lanes[from], lanes[onto]];
        let Some(places) = crease_places(edge, lanes, [&moving[faces[from]], &moving[faces[onto]]]) else {
            continue;
        };
        let room = places.iter().fold(0.0, |most, place| {
            larger_exact(
                most,
                place.apart,
                "distances between two images of a place, the largest of which is the room; a tie changes nothing",
            )
        });
        let carried = moving[faces[onto]].carry.pcurve(lanes[1].pcurve());
        needed[faces[onto]].hold_beside(&carried, (edge.t0(), edge.t1()), |place| Some(places[place].foot), room);
    }
}

/// The curve in the parameter plane of the offset of `plan` through the feet of the points of `curve` over `range`,
/// each sought from the place of `near` at the same parameter, which also unrolls a periodic direction as `near` does:
/// a curve of the face beside the image of the curve. With the largest distance of the curve from it in space, which
/// holds the distance of the curve from the offset and the error of the fit. The special case of a curve on the
/// offset is `near` itself, which the caller keeps where it holds the curve within the linear resolution.
/// On a ring edge (`ring`) it repeats after the range, moving on by as much as `near` does over it.
///
/// # Preconditions
/// On a ring edge `range` is a period of the curve, and `near` repeats after it.
///
/// # Returns
/// None where a foot is not found within the region of the plan or the fit does not reach its accuracy.
///
/// # Cost
/// That of the fit ([`Surface::fit_pcurve`]) with a foot per place, and the measurement of the curve against it.
fn feet_of(curve: &Curve, range: (f64, f64), ring: bool, plan: &FacePlan, near: &PCurve) -> Option<(PCurve, f64)> {
    let surface = &plan.surface;
    let winding = ring.then(|| {
        near.repeat_shift()
            .unwrap_or_else(|| near.eval(range.1) - near.eval(range.0))
    });
    let exact = |t: f64| surface.foot(curve.eval(t), near.eval(t), plan.region, PROJECTION_TARGET);
    let (pcurve, _) = surface.fit_pcurve(vec![range.0, range.1], winding, exact).ok()?;
    let off = curve.deviation_on_surface(surface, &pcurve, range.0, range.1);
    Some((pcurve, off))
}

/// Whether a plan may hold the tolerance `tol`: within the largest local tolerance, whatever the world admits for the
/// bodies of a file. An edge or a point of a vertex that would need more is not where the plan put it.
fn storable(tol: f64) -> bool {
    !pm_numerics::exceeds_local_tolerance(tol)
}

/// The other lane of the new edge of `lane` in the faces of the skin (`index` by their IDs) around `gaps`
/// ([`lanes_of_new_edge`]): the lane of the face beyond the edge, which lies on the edge of `lane` or, where a face of
/// two edges vanished between them, on the other edge of that face.
///
/// # Preconditions
/// The new edge has two lanes in the faces of the skin.
fn lane_beyond<'w>(lane: LaneRef<'w>, index: &BTreeMap<FaceId, usize>, gaps: &Gaps) -> LaneRef<'w> {
    lanes_of_new_edge(lane.edge(), index, gaps)
        .into_iter()
        .find(|other| other.id() != lane.id())
        .expect("an edge between two faces of the skin has a lane in each")
}

/// The ends at `node` of the new edges between the two faces `faces` of the skin around `gaps`: per end the lane of
/// the new edge in the first of the two and the end of the edge of that lane there (0 its start, 1 its end). Empty
/// where they share no edge there; the edges of `gaps` are none, and an edge drawn into another is that one.
fn ends_between<'w>(
    node: &Node<'w>,
    faces: [FaceId; 2],
    index: &BTreeMap<FaceId, usize>,
    gaps: &Gaps,
) -> Vec<(LaneRef<'w>, usize)> {
    let mut found = Vec::new();
    let mut seen = BTreeSet::new();
    for vertex in node.vertices() {
        for edge in vertex.edges() {
            let kept = gaps.kept_of(edge.id());
            if gaps.holds_edge(edge.id()) || !seen.insert(kept) {
                continue;
            }
            let lanes = lanes_of_new_edge(edge, index, gaps);
            let Some(lane) = lanes.iter().find(|lane| lane.face().id() == faces[0]) else {
                continue;
            };
            if !lanes.iter().any(|lane| lane.face().id() == faces[1]) {
                continue;
            }
            let own = lane.edge();
            for (end, at) in [own.start(), own.end()].into_iter().enumerate() {
                if at.is_some_and(|at| node.holds(at.id())) {
                    found.push((*lane, end));
                }
            }
        }
    }
    found
}

/// The plane through `point` across the direction `along`, as a surface: what holds a point of two offsets beside a
/// place of their edge. None where `along` has no direction or `beside` runs along it.
pub(super) fn plane_across(point: Vec3, along: Vec3, beside: Vec3) -> Option<Surface> {
    let normal = along.normalized()?;
    Frame::new(point, normal, beside).map(|frame| Surface::Plane(Plane::new(frame)))
}

/// A point of the new curve of a sharp edge beside a place of the old one: the point at the distances of its two faces
/// in the plane across the old edge there, or the image of the place where the images of its two faces agree there,
/// with (u, v) of its feet on the base surfaces of the first and of the second face.
#[derive(Clone, Copy, Debug)]
struct Beside {
    position: Vec3,
    uv: [Vec2; 2],
    /// Whether the images touch there (their images of the place agree, and so do their normals: an offset of two faces
    /// tangent at the place by one distance): the point is the image of the place, through which the new curve runs
    /// straight on, and no place a branch can be followed from.
    tangent: bool,
}

/// How the two faces of a sharp edge carry it at a place of it, each in the order of the lanes of the edge.
///
/// A face carries the edge with its image: the place to its image of the place, the tangent of the edge to the
/// direction of its lane on its image. The new curve of the edge lies on the images of both faces, so the edge as a
/// face carries it is the new curve as far as it stays on the image of the other face.
///
/// Invariant: `tangents` and `normals` are unit vectors; `leaves` is not negative, and has a value exactly where
/// `tangents` has one. Established by [`Carried::at`].
struct Carried {
    /// The direction of the edge as the image of each face carries it ([`Moving::carried_tangent`]); None where the
    /// face carries no direction there.
    tangents: [Option<Vec3>; 2],
    /// The normal of the image of each face at its image of the place.
    normals: [Vec3; 2],
    /// Per face how far the edge as it carries it leaves the image of the other face beside the place, to first
    /// order: the distance of its image of the place from the tangent plane of the other image at the other image of
    /// the place, and the rate at which its direction leaves that plane, over the room of the edge.
    leaves: [Option<f64>; 2],
}

impl Carried {
    /// How the faces `moving` of the lanes `lanes` carry their edge at the place whose images are `images`; `room` is
    /// the longest distance by which an image moves a place of the edge ([`PlaceImages::along`]).
    ///
    /// # Cost
    /// Per face a normal and the first derivatives of the curve of its lane and of its base surface.
    fn at(images: &PlaceImages, lanes: [LaneRef<'_>; 2], moving: [&Moving; 2], room: f64) -> Carried {
        let normals = [0, 1].map(|k| moving[k].normal_of(images.uv[k]));
        let tangents = [0, 1].map(|k| moving[k].carried_tangent(lanes[k], images.t, images.uv[k]));
        let apart = images.points[0] - images.points[1];
        let leaves = [0, 1].map(|k| {
            let other = normals[1 - k];
            tangents[k].map(|tangent| apart.dot(other).abs() + tangent.dot(other).abs() * room)
        });
        Carried {
            tangents,
            normals,
            leaves,
        }
    }

    /// Which face carries the edge whose places are `places` (0 or 1, in the order of its lanes): the one whose image
    /// of the edge stays nearer to the image of the other face, by the largest of [`Carried::leaves`] over the
    /// places. The plane across the edge as that face carries it is the one of the two that lies more across the new
    /// curve, and nearer to it.
    ///
    /// | The edge as its two faces carry it | Carrier |
    /// |---|---|
    /// | one stays nearer to the image of the other face | that face |
    /// | both alike within the linear resolution | the first |
    /// | only one carries a direction of the edge at every place | that face |
    /// | neither carries a direction at every place | the first; a place without a direction has no point |
    ///
    /// A face turned or shifted against one that keeps its place stays nearer: the edge moves with it. Offsets of
    /// both faces carry the edge alike, within the plane across it.
    ///
    /// # Cost
    /// O(places).
    fn carrier(places: &[Carried]) -> usize {
        let most = |k: usize| {
            places
                .iter()
                .try_fold(0.0, |most, place| place.leaves[k].map(|leaves| lever(most, leaves)))
        };
        match (most(0), most(1)) {
            (Some(first), Some(second)) => match classify(second - first, LINEAR_RESOLUTION) {
                Comparison::Less => 1,
                Comparison::Greater | Comparison::Within => 0,
            },
            (None, Some(_)) => 1,
            (Some(_), None) | (None, None) => 0,
        }
    }
}

/// The points of the new curve of the sharp edge `edge` beside its places: [`EDGE_PLACES`] parts with both ends, each
/// the point at the distances of the faces `a` and `b` of its lanes `first` and `second` in the plane across the edge
/// as a face carries it, sought beside the images of the place under the two faces ([`MeetingPoint::beside_feet`]).
/// That plane lies at the image of the place under the face that carries the edge ([`Carried::carrier`]), across its
/// image of the tangent of the edge there ([`Moving::carried_tangent`]). For images that are offsets of the faces it
/// is the plane across the old edge at the place, which holds both images of the place. An image that turns or shifts
/// one face against the other (the walls of a slot turned in its plate) moves the edge with it, by any angle and
/// distance, and the plane across the old edge may run along the new curve or miss it.
///
/// The new curve of two offsets can be so much smaller than the old edge that no plane across the old one meets it
/// (the mitre of two rounds hollowed to nearly their radius). Where no place between the ends has a point a branch
/// can be followed from, the middle one is followed from the old edge while both faces move
/// ([`MeetingPoint::followed`]), and where it has a point then, the others between the ends likewise. Not on the band
/// of a blend, which exists over its sections only: the piece of the old curve moved to a followed place
/// ([`Needed::hold_beside`]) can lie beyond them.
///
/// At an end that both Faces offset by the same distance, test the displacement and the normals
/// over that displacement within the Edge tolerance to recognize a shared tangent end. Every
/// other place uses the linear resolution. A place whose images agree needs no solve. It is a
/// touch ([`Beside::tangent`]) where the normals of the two image surfaces agree there as well, over the room of the
/// edge (where no image moves a place of the edge, the ring of a met pair between faces that keep their place, where
/// the solid records the edge smooth), and otherwise an ordinary point of the branch, which may leave the image
/// across the old edge. None for a place whose images differ and do not meet in the plane across it, or at which the
/// carrier has no direction of the edge, unless it is followed. With the points the room the edge needs beside it: the
/// longest distance by which an image moves one of its places ([`PlaceImages::along`]).
///
/// # Cost
/// Per place the images of both faces and how each carries the edge ([`Carried::at`]), and one point at three
/// distances where the images differ; for an edge of two offsets without any, the steps of [`MeetingPoint::followed`]
/// for the middle place, and for each other place between the ends where the middle one has a point.
fn beside(edge: EdgeRef<'_>, [first, second]: [LaneRef<'_>; 2], [a, b]: [&Moving; 2]) -> (Vec<Option<Beside>>, f64) {
    let (images, room) = PlaceImages::along(edge, [first, second], [a, b]);
    let carried: Vec<Carried> = images
        .iter()
        .map(|images| Carried::at(images, [first, second], [a, b], room))
        .collect();
    let carrier = Carried::carrier(&carried);
    let mut points: Vec<Option<Beside>> = images
        .iter()
        .zip(&carried)
        .enumerate()
        .map(|(k, (images, carried))| {
            let uv = images.uv;
            // Where both Faces take the same offset, an end shared up to the tolerance of
            // the Edge remains a contact if the two normals also agree over the displacement.
            let common_end = (k == 0 || k == EDGE_PLACES)
                && a.shares_offset(b)
                && images.points[0].coincides(images.points[1], edge.tolerance())
                && images.touch(edge, [a, b], room, edge.tolerance());
            if common_end || images.agree() {
                return Some(Beside {
                    position: images.points[0],
                    uv: [a.carry.point(uv[0]), b.carry.point(uv[1])],
                    tangent: common_end || images.touch(edge, [a, b], room, LINEAR_RESOLUTION),
                });
            }
            let across = plane_across(
                images.points[carrier],
                carried.tangents[carrier]?,
                carried.normals[carrier],
            )?;
            let in_plane = AtDistance {
                surface: &across,
                distance: 0.0,
                near: Vec2::ZERO,
            };
            let found = MeetingPoint::beside_feet([a.side_at(uv[0]), b.side_at(uv[1]), in_plane]).ok()?;
            Some(Beside {
                position: found.position,
                uv: [found.feet[0], found.feet[1]],
                tangent: false,
            })
        })
        .collect();
    let follows = |image: &Moving| image.on_own && !matches!(image.surface, Surface::Blend(_));
    let interior = 1..EDGE_PLACES;
    let lost = points[interior.clone()].iter().flatten().all(|place| place.tangent);
    if lost && follows(a) && follows(b) {
        let followed = |k: usize| {
            let uv = images[k].uv;
            let place = edge.curve().eval(part_bound(edge.t0(), edge.t1(), EDGE_PLACES, k));
            let (position, uv) = MeetingPoint::followed([a.side_at(uv[0]), b.side_at(uv[1])], place).ok()?;
            Some(Beside {
                position,
                uv,
                tangent: false,
            })
        };
        let middle = EDGE_PLACES / 2;
        if points[middle].is_none() {
            points[middle] = followed(middle);
        }
        if points[middle].is_some() {
            for k in interior.filter(|&k| k != middle) {
                points[k] = points[k].or_else(|| followed(k));
            }
        }
    }
    (points, room)
}

/// The side of a displaced Lane on which the two supports of a vanished Face meet.
/// Established from the two contacts and their common offset by [`MeetingSide::of`].
#[derive(Clone, Copy, PartialEq, Eq)]
enum MeetingSide {
    /// Each Face grows over the vanished Face.
    Beyond,
    /// The offset has passed the centres of a round or a lens has passed an opening. Both supports lose a strip.
    Inside,
}

impl MeetingSide {
    /// Indices of the plane bounding the lens and its tangent round. The plane either
    /// stays at the opening or moves inward by the same thickness as the round.
    fn at_opening(lanes: [LaneRef<'_>; 2], moving: [&Moving; 2]) -> Option<(usize, usize)> {
        let round = usize::from(lanes[0].blend_side().is_none());
        let cap = 1 - round;
        ((moving[cap].identity || moving[cap].shares_offset(moving[round]))
            && matches!(moving[cap].surface, Surface::Plane(_))
            && moving[round].on_own
            && classify(moving[round].distance, LINEAR_RESOLUTION) == Comparison::Less
            && lanes[round].blend_side().is_some()
            && lanes[round].edge().is_smooth())
        .then_some((cap, round))
    }

    /// A vanished lens at a planar opening leaves the round and the plane cutting
    /// into one another. At the radius of a constant round the two contact images meet on the locus of
    /// centres. Past the radius the sharp intersection trims both supports.
    ///
    /// # Cost
    /// Two partner lookups. At most one inversion test on the Surface of the round.
    fn of(lanes: [LaneRef<'_>; 2], [a, b]: [&Moving; 2]) -> Self {
        let [Some(first), Some(second)] = lanes.map(|lane| lane.partner()) else {
            return Self::Beyond;
        };
        let face = first.face();
        if face.id() == second.face().id() && face.lanes().count() == 2 && Self::at_opening(lanes, [a, b]).is_some() {
            return Self::Inside;
        }
        if face.id() == second.face().id()
            && let (Some(left), Some(right)) = (first.blend_side(), second.blend_side())
            && left != right
            && let Some(BlendKind::Section(section, _)) = face.blend()
            && let Some(radius) = section.constant_size()
            && a.shares_offset(b)
            && match pm_numerics::compare_with_tolerance(a.distance.abs(), radius, LINEAR_RESOLUTION) {
                Comparison::Less | Comparison::Within => false,
                Comparison::Greater => true,
            }
            && a.image.inverts(face)
        {
            Self::Inside
        } else {
            Self::Beyond
        }
    }

    /// The direction of a Point from the Lane. Equal includes the Lane on either side.
    fn accepts(self, side: Ordering) -> bool {
        match side {
            Ordering::Less => self == Self::Beyond,
            Ordering::Equal => true,
            Ordering::Greater => self == Self::Inside,
        }
    }

    /// Whether a Point lies on the meeting side of the displaced Lane at `t`. Measure its
    /// displacement along the inward direction on the image. Keep the Point if the Lane
    /// does not resolve a direction or if the Point lies on the Lane within its tolerance.
    ///
    /// # Cost
    /// One tangent and one normal of the displaced Lane, and one evaluation of the image.
    fn reaches(self, lane: LaneRef<'_>, moving: &Moving, t: f64, uv: Vec2, point: Vec3, tol: f64) -> bool {
        let sense = match lane.direction() {
            Direction::Along => 1.0,
            Direction::Against => -1.0,
        };
        // The direction of the lane on the base surface at the image of the place.
        let Some(tangent) = moving.carried_tangent(lane, t, uv) else {
            return true;
        };
        let Some(into) = moving.normal_of(uv).cross(tangent * sense).normalized() else {
            return true;
        };
        match classify((point - moving.image_of(uv)).dot(into), tol) {
            Comparison::Less => self.accepts(Ordering::Less),
            Comparison::Within => true,
            Comparison::Greater => self.accepts(Ordering::Greater),
        }
    }

    /// Whether the image Point is on the meeting side of the ring, in the coordinates
    /// of the original Face. A Point on the ring within tolerance belongs to either side.
    ///
    /// # Cost
    /// One evaluation of the Surface and one projection onto the ring.
    fn at_ring(self, lane: LaneRef<'_>, plan: &FacePlan, uv: Vec2, tol: f64) -> bool {
        let at = plan.carry.frame().local(uv - plan.shift);
        let point = lane.face().surface().eval(at.x, at.y);
        self.accepts(side_of_ring(lane, point, tol))
    }
}

/// The points of the new edge between the faces across the two edges of a face of two edges that vanishes (a band
/// between two rings, a lens: [`Gaps`]), whose lanes on the two edges are `lanes` and whose images are `moving`: per
/// edge, beside each of its places ([`EDGE_PLACES`] parts with both ends), the point at the distances of the two faces
/// in the plane across the edge there, each with (u, v) of its feet on the base surfaces of the two faces in the order
/// of `lanes`. The foot on the face across the other edge is sought from that edge at its point nearest to the place. A
/// point counts only within the reach of both faces around the vanished face ([`reach_around`]): the box of each with
/// the feet of the places of the edge across from it, widened by the room. Keep only the Points on
/// the meeting side of the Lane. With the Points return the longest displacement of either Edge.
/// A place with no reachable Point gives none. None of the Points is a touch.
///
/// # Cost
/// Per place of each edge a projection onto the other edge, one point at three distances and the first derivatives of
/// the base surface of its face; per face the feet of the places of the edge across from it.
fn drawn_beside(lanes: [LaneRef<'_>; 2], moving: [&Moving; 2]) -> ([Vec<Option<Beside>>; 2], f64) {
    let side = MeetingSide::of(lanes, moving);
    let DrawnReach { places, room, reach } = DrawnReach::of(lanes, moving);
    let found = [0, 1].map(|k| {
        let ring = lanes[k].edge();
        places[k]
            .iter()
            .map(|&(t, point, uv)| {
                let across = plane_across(
                    point,
                    ring.curve().derivatives(t, 1).at(1),
                    normal_at(lanes[k].face(), uv[k]),
                )?;
                let in_plane = AtDistance {
                    surface: &across,
                    distance: 0.0,
                    near: Vec2::ZERO,
                };
                let sides = [moving[0].side_at(uv[0]), moving[1].side_at(uv[1]), in_plane];
                let found = MeetingPoint::at_distances(sides, point).ok()?;
                let feet = [found.feet[0], found.feet[1]];
                ((0..2).all(|face| moving[face].surface.region_holds(reach[face], feet[face]))
                    && side.reaches(lanes[k], moving[k], t, uv[k], found.position, ring.tolerance()))
                .then_some(Beside {
                    position: found.position,
                    uv: feet,
                    tangent: false,
                })
            })
            .collect()
    });
    (found, room)
}

/// Where the faces across the two edges of a face of two edges that vanishes (a band between two rings, a lens:
/// [`Gaps`]) are sought to meet.
///
/// Invariant: `places` holds per edge [`EDGE_PLACES`] + 1 places, both ends included; `room` is not negative.
/// Established by [`DrawnReach::of`].
struct DrawnReach {
    /// Per edge and place its parameter, its point and (u, v) of it on the faces across both edges, in the order of
    /// the lanes: on its own edge, and on the other edge where that lies nearest to the point.
    places: [Vec<(f64, Vec3, [Vec2; 2])>; 2],
    /// The longest distance by which the image of a face moves a place of either edge.
    room: f64,
    /// Per face across its reach around the vanished face ([`reach_around`]): its box with the feet of the places of
    /// the edge across from it, widened by the room.
    reach: [Box2; 2],
}

impl DrawnReach {
    /// The places, the room and the reach of the faces across the edges of the lanes `lanes`, whose images are
    /// `moving`.
    ///
    /// # Cost
    /// Per place of each edge a projection onto the other edge; per face the feet of the places of the edge across.
    fn of(lanes: [LaneRef<'_>; 2], moving: [&Moving; 2]) -> DrawnReach {
        let places: [Vec<(f64, Vec3, [Vec2; 2])>; 2] = [0, 1].map(|k| {
            let (own, other) = (lanes[k].edge(), lanes[1 - k].edge());
            (0..=EDGE_PLACES)
                .map(|place| {
                    let t = part_bound(own.t0(), own.t1(), EDGE_PLACES, place);
                    let point = own.curve().eval(t);
                    let near = other.curve().project(point, other.t0(), other.t1()).0;
                    let mut uv = [lanes[k].pcurve().eval(t), lanes[1 - k].pcurve().eval(near)];
                    if k == 1 {
                        uv.swap(0, 1);
                    }
                    (t, point, uv)
                })
                .collect()
        });
        let room = places.iter().flatten().fold(0.0, |most, (_, _, uv)| {
            lever(most, lever(moving[0].moves(uv[0]), moving[1].moves(uv[1])))
        });
        // Each face reaches over itself and the vanished face, to the places of the edge across from it.
        let reach = [0, 1].map(|k| {
            let across = places[1 - k]
                .iter()
                .map(|&(_, point, uv)| (point, moving[k].carry.point(uv[k])));
            reach_around(moving[k], across, room)
        });
        DrawnReach { places, room, reach }
    }
}

/// Whether the images of the faces across the two rings of a band that vanishes, whose lanes on the rings are `lanes`
/// and whose images are `moving`, meet on the expected side of both rings ([`MeetingSide`]).
/// The offsets of their base surfaces over their reaches
/// ([`DrawnReach`], [`face_plan`]) are intersected over those regions and the space both reach
/// ([`GeometricAlgorithmsSurface::intersect`]), to the tolerance of the rings and the deviation of the offsets. True
/// where the intersection has a point, or a branch with one of its places ([`EDGE_PLACES`] parts with both ends), that
/// lies on that side of both rings ([`MeetingSide::at_ring`]), or a region where they lie on each other facing the same side: there they
/// go on as one face across the rings. False where it has nothing else or the two reach no common space. A region
/// where they lie on each other facing opposite sides is nothing else: the rings have come to lie on each other, and
/// the two faces enclose nothing between them there, as where they have passed each other. None where that is not
/// known: an offset fails over its reach, the intersection fails, or it leaves a region undecided and finds nothing
/// that meets.
///
/// # Cost
/// That of [`DrawnReach::of`], the offset of each base surface over its reach, one intersection of two surfaces, and
/// per point and place of a branch two projections onto the rings.
fn images_meet(lanes: [LaneRef<'_>; 2], moving: [&Moving; 2]) -> Option<bool> {
    let DrawnReach { reach, .. } = DrawnReach::of(lanes, moving);
    let plan = |k: usize| {
        let needed = Needed::over(reach[k]);
        face_plan(lanes[k].face().id(), moving[k], &needed).ok()
    };
    let (a, b) = (plan(0)?, plan(1)?);
    let Some(region) = search_region(&a, &b) else {
        return Some(false);
    };
    let tol = floored_tolerance(larger_tolerance(
        larger_tolerance(lanes[0].edge().tolerance(), lanes[1].edge().tolerance()),
        larger_tolerance(a.deviation, b.deviation),
    ));
    let found = a.surface.intersect(&b.surface, &region, &Hints::default(), tol).ok()?;
    let side = MeetingSide::of(lanes, moving);
    let on_both =
        |uv_a: Vec2, uv_b: Vec2| side.at_ring(lanes[0], &a, uv_a, tol) && side.at_ring(lanes[1], &b, uv_b, tol);
    let at_point = found.points.iter().any(|point| on_both(point.uv_a, point.uv_b));
    let on_branch = found.branches.iter().any(|branch| {
        (0..=EDGE_PLACES).any(|place| {
            let t = part_bound(branch.t0, branch.t1, EDGE_PLACES, place);
            on_both(branch.pcurve_a.eval(t), branch.pcurve_b.eval(t))
        })
    });
    // The normals of the two offsets point the same way where the faces face the same side of them, or both the
    // other.
    let alike = if a.facing == b.facing {
        Orientation::Same
    } else {
        Orientation::Opposite
    };
    let as_one = found.regions.iter().any(|region| region.orientation == alike);
    if at_point || on_branch || as_one {
        return Some(true);
    }
    found.uncertain.is_empty().then_some(false)
}

/// On which side of the ring of `lane`, the one lane of a loop of its face, the point `point` of the surface of the
/// face (of the tolerance `tol`) lies ([`side_of`]): Greater on the side of the face, Less on the side away from it,
/// Equal on the ring within the tolerances.
///
/// # Cost
/// A projection onto the curve of the ring and a normal of the surface.
fn side_of_ring(lane: LaneRef<'_>, point: Vec3, tol: f64) -> Ordering {
    let face = lane.face();
    let edge = lane.edge();
    let ring = SideLane {
        curve: edge.curve(),
        pcurve: lane.pcurve(),
        range: (edge.t0(), edge.t1()),
        along: lane.direction() == Direction::Along,
        tol: edge.tolerance(),
    };
    side_of(&[ring], face.surface(), facing_sign(face), point, tol)
}

/// The reach of the face `face` around a gap: the image of its box in the parameter plane of its base surface, with
/// the feet on that surface of the points of the gap `points`, each sought from the place of the base surface given
/// with it, a place of the boundary of the face beside the gap, and taken in the turn of a periodic surface at that
/// place, widened by `room` ([`Needed::widened`]). The gap lies beyond the boundary of the face there, not on its box:
/// a face around most of a turn (the side of a column around a bar through it) has the gap in the rest of the turn.
/// A point without a foot is not held.
///
/// # Cost
/// A projection onto the base surface per point.
fn reach_around(face: &Moving, points: impl IntoIterator<Item = (Vec3, Vec2)>, room: f64) -> Box2 {
    let domain = face.surface.domain(Box2::unbounded()).range;
    let mut held = Needed::of(face);
    for (point, near) in points {
        if let Ok(foot) = face.surface.foot(point, near, domain, PROJECTION_TARGET) {
            held.hold(face.surface.unrolled(foot, near));
        }
    }
    held.widened(&face.surface, room)
}

/// What is known of the edges of a skin before any new edge, by their IDs: what the corners at the vertices are found
/// from ([`corner_point`]).
///
/// Invariant: every edge of the skin has a kind, every sharp one its places; the grown curves are those of edges that
/// keep an image. Established by [`planned_around`].
#[derive(Clone, Copy)]
struct KnownEdges<'a> {
    /// What becomes of each edge ([`edge_kinds`]).
    kinds: &'a BTreeMap<EdgeId, EdgeKind>,
    /// The points of the new edge beside the places of each sharp edge ([`beside`]).
    places: &'a BTreeMap<EdgeId, Vec<Option<Beside>>>,
    /// The curves of the edges grown across the end of their data so far, with those of their lanes in the order of
    /// the lanes of the edge ([`grown_until`]).
    grown: &'a BTreeMap<EdgeId, CurveContinuation>,
}

/// Whether the curves `a` reach over more of their parameter than `b`, both grown from the curves of one edge.
///
/// # Cost
/// Two domains.
fn reaches_farther(a: &CurveContinuation, b: &CurveContinuation) -> bool {
    let length = |curves: &CurveContinuation| curves.curve.given().range.map_or(0.0, |range| range.hi() - range.lo());
    compare_parameters(length(a), length(b)) == Comparison::Greater
}

/// An edge with its curves as far as its image in a skin needs them: its own, or those grown across the end of its
/// data at one end or both.
#[derive(Clone, Copy)]
struct Reaching<'w, 'a> {
    edge: EdgeRef<'w>,
    grown: Option<&'a CurveContinuation>,
}

impl Reaching<'_, '_> {
    /// The curve of the edge.
    fn curve(&self) -> &Curve {
        self.grown.map_or(self.edge.curve(), |grown| &grown.curve)
    }

    /// The curve of `lane`, a lane of the edge, in the parameter plane of its face.
    ///
    /// # Cost
    /// O(lanes of the edge), at most two.
    fn pcurve<'c>(&'c self, lane: LaneRef<'c>) -> &'c PCurve {
        let own = || self.edge.lanes().position(|of| of.id() == lane.id());
        match self.grown.zip(own()) {
            Some((grown, at)) => &grown.pcurves[at],
            None => lane.pcurve(),
        }
    }
}

/// Where a corner of a face of a skin ends: the point at which its two new edges meet on the offset of the face.
struct CornerPoint {
    position: Vec3,
    /// The parameter of the point on the image of the edge that arrives and of the edge that leaves, where that edge
    /// keeps an image on the face; none for a sharp edge, whose new curve is found after its ends.
    at: [Option<f64>; 2],
    /// (u, v) of the feet of the point on the base surfaces of the faces of the skin it lies at the distance of.
    feet: Vec<(FaceId, Vec2)>,
    /// The edges whose curves had to grow across the end of their data to reach the point, with the grown curves; empty
    /// where the curves the edges have hold it.
    grown: Vec<(EdgeId, CurveContinuation)>,
}

/// The point at which the corner `corner` of a face of the skin at `vertex` ends ([`CornerPoint`]), from the old
/// geometry alone, by what its two edges are and what else is known of them (`known`):
///
/// | The edge that arrives, the edge that leaves | The point |
/// |---|---|
/// | both keep an image on the face | the image of the vertex on the offset of the face |
/// | both keep an image on the face, across a gap ([`Gaps`]), with different faces beyond | where each image reaches the distance of the face beyond the other edge: the two places are one point |
/// | both keep an image on the face, across a gap, with one face beyond both | the middle of the run of the curve of the two edges through the gap: the second runs on along the curve of the first beyond the gap ([`merge::across_gap`]), or the edge into itself around a closed curve; the two faces alone lie around the gap, the point carries no shape, and the two edges are one ([`merged_at`]) |
/// | one keeps an image, the other is sharp | where the image of the first reaches the distance of the face beyond the second (table below) |
/// | both sharp, with one face beyond both | the section across the bisector of the two directed tangents, or across the arriving Edge at a gap |
/// | both sharp, with different faces beyond | the point of the three faces: the face of the corner and the two beyond |
///
/// Where an image reaches the distance of a face is sought from the image of the vertex. In this order, the first that
/// gives a place decides:
///
/// | The image of the edge | The place |
/// |---|---|
/// | reaches the distance on its curve from the image of the vertex | that place ([`LiftedCurve::reaching`]) |
/// | does not, and its end is cut off: the image of the vertex lies on the side of the offset beyond on which the corner keeps nothing (the edge is tangent there to the foot of a wall that grows over it); also across a gap | the first place on the edge itself on the walk from the vertex to its other end ([`LiftedCurve::first_reaching`]) |
/// | does not, and its curve ends with its data (the edge of an intersection) | that place on the image of the curve grown across that end ([`grown_until`]) |
///
/// The point of three faces lies on the new curve of every edge at the vertex that joins two of them: the two edges
/// of the corner and the edges between the two faces beyond. It is sought from what is known of those curves beside
/// the vertex before any new edge (`places`, [`beside`]):
///
/// | An edge at the vertex between two of the three faces | The point of the three |
/// |---|---|
/// | sharp, the offsets of its faces touch at the image of the vertex ([`Beside::tangent`]) | on the branch of its new curve that leaves that image along the edge ([`MeetingPoint::leaving_touch`]): the offsets cross there in two branches, each of which reaches the third face, and the edge tells which is meant |
/// | keeps its image | where that image reaches the distance of the third face |
/// | none of those | the point at the three distances ([`MeetingPoint::at_distances`]), sought from the point of a new edge of the corner beside the vertex: the offsets cross once, wherever that is |
///
/// Curves that are known through the image of the vertex pass through one point where the corner has one; the edges
/// of the corner are asked before those between the faces beyond, and the edge that arrives before the one that
/// leaves.
///
/// None where the corner has no such point: an image reaches the offset of the face beyond nowhere, the two faces
/// beyond are joined by a step at the vertex along which their images lie apart (not where the step lies on the image
/// surface of one of them, a step on steps in the plane of the face at rest beside it, and not where the edge that
/// keeps an image is a step itself, whose image on the face ends where it meets the other face beyond, wherever the
/// face past the step lies: the mitre of two rounds that both run out into an opened face), no new edge of the corner
/// has a point beside the vertex, the faces have no point at their distances from there, or it lies beyond an end of a
/// surface; and for a corner across a gap whose two edges both keep an image on the face where an edge has no face
/// beyond it in the skin, or the two images reach the faces beyond at places apart.
///
/// # Cost
/// One point problem; a second one where the three distances have no point from the first of the two edges. Where an
/// image does not reach the face beyond, a walk along the edge or the continuation of its curve in addition.
fn corner_point(
    node: &Node<'_>,
    gaps: &Gaps,
    corner: &Corner<'_>,
    index: &BTreeMap<FaceId, usize>,
    moving: &[Moving],
    known: KnownEdges<'_>,
) -> Option<CornerPoint> {
    let KnownEdges { kinds, places, grown } = known;
    let none = BTreeSet::new();
    // The vertex the lane that arrives ends at: one of the node.
    let vertex = corner.into.end_vertex()?;
    let across_gap = corner.out.start_vertex().is_none_or(|start| start.id() != vertex.id());
    let lanes = [corner.into, corner.out];
    let ends = [own_end(corner.into, true), own_end(corner.out, false)];
    // The new edges of the two lanes, with their ends at the vertex: where the points beside them are known.
    let keys = corner.ends(&none, gaps);
    let at_vertex = |k: usize| {
        let edge = lanes[k].edge();
        [edge.t0(), edge.t1()][ends[k]]
    };
    // The lane beyond the new edge of lane k, with the parameter of the vertex on its own edge.
    let beyond = |k: usize| {
        (kinds[&keys[k].0.edge()] == EdgeKind::Sharp).then(|| {
            let other = lane_beyond(lanes[k], index, gaps);
            let at = if other.edge().id() == lanes[k].edge().id() {
                at_vertex(k)
            } else {
                at_vertex_of(other, vertex.id(), ends[k])
            };
            (other, at)
        })
    };
    let own = &moving[index[&corner.face]];
    let here = lanes[0].pcurve().eval(at_vertex(0));
    let of = |lane: LaneRef<'_>| &moving[index[&lane.face().id()]];
    // The image of the edge of `lane` on the image of its face, by the curves the edge has.
    let image_of = |lane: LaneRef<'_>| LiftedCurve {
        carrier: Carrier {
            surface: &of(lane).surface,
            pcurve: of(lane).carry.pcurve(lane.pcurve()),
        },
        lift: of(lane).signed,
    };
    // The place where the image of the edge of `lane` on the image of its face reaches the distance `side`, from its
    // end `end`; with its foot on the base surface of the face of the lane, and the curves of the edge where they had
    // to grow across the end of their data to reach it. With `walks`, where the solve from that end fails, the place is
    // the first of the edge itself on the walk from that end to the other.
    let image_reaches = |lane: LaneRef<'_>, end: usize, side: AtDistance<'_>, walks: bool| {
        let edge = lane.edge();
        let own = Reaching {
            edge,
            grown: grown.get(&edge.id()),
        };
        let image_along = |along: &Reaching<'_, '_>| LiftedCurve {
            carrier: Carrier {
                surface: &of(lane).surface,
                pcurve: of(lane).carry.pcurve(along.pcurve(lane)),
            },
            lift: of(lane).signed,
        };
        let [from, to] = [[edge.t0(), edge.t1()], [edge.t1(), edge.t0()]][end];
        let image = image_along(&own);
        let direct = image.reaching(side, from).ok().or_else(|| {
            walks
                .then(|| image.first_reaching(side, (from, to), pm_numerics::CORRECTOR_TARGET))?
                .ok()?
        });
        let foot = |along: &Reaching<'_, '_>, t: f64| of(lane).carry.point(along.pcurve(lane).eval(t));
        if let Some(found) = direct {
            return Some((found, foot(&own, found.t), None));
        }
        let missed = image.miss(side, from).ok()?.abs();
        if classify(missed, LINEAR_RESOLUTION) != Comparison::Greater {
            return None;
        }
        let (curves, (found, at)) = grown_until(edge, end, missed, own.grown, |curves| {
            let along = Reaching {
                edge,
                grown: Some(curves),
            };
            let found = image_along(&along).reaching(side, from).ok()?;
            Some((found, foot(&along, found.t)))
        })?;
        Some((found, at, Some((edge.id(), curves))))
    };
    // Whether the offset of the face of `other` cuts the end of the image of lane k off: the face of the corner lies
    // before the face of `other` at a concave edge between the two and behind it at a convex one, and the image of the
    // vertex lies on the other side of the offset. The image of the edge then enters the kept side further along the
    // edge, also where it leaves the vertex along the offset (the edge tangent to the arc the other face stands on).
    let cut_off = |k: usize, other: LaneRef<'_>, side: AtDistance<'_>| {
        let shared = lanes[1 - k].edge();
        if across_gap || other.edge().id() != shared.id() {
            return false;
        }
        let miss = image_of(lanes[k])
            .miss(side, at_vertex(k))
            .map(|miss| miss * facing_sign(other.face()));
        let before = miss.map_or(Comparison::Within, |miss| classify(miss, LINEAR_RESOLUTION));
        match shared.convexity(at_vertex(1 - k)) {
            Convexity::Concave(_) => before == Comparison::Less,
            Convexity::Convex(_) => before == Comparison::Greater,
            Convexity::Smooth => false,
        }
    };
    // Where the solve from the end of the image fails, the meeting lies on the surviving edge if the offset beyond cuts
    // the end off. The moved boundary across a gap can also cut an edge whose tangent at the old end is parallel to the
    // cutting plane; only a change of image can introduce such a cut.
    let reaches = |k: usize, other: LaneRef<'_>, at: f64| {
        let target = of(other);
        let side = target.side_at(other.pcurve().eval(at));
        let walks = (across_gap && !(own.identity && target.identity)) || cut_off(k, other, side);
        image_reaches(lanes[k], ends[k], side, walks)
    };
    // The foot on the base surface of the face of `lane` of the place `t` of its edge.
    let foot = |lane: LaneRef<'_>, t: f64| of(lane).carry.point(lane.pcurve().eval(t));
    // Two faces beyond joined by a step at the vertex along which their images lie apart, which the face of the
    // corner does not join in a point there. The images lie apart unless the way from the image of the vertex under
    // the one to that under the other lies along the image surface of either: then the step lies on that surface (a
    // step on steps in the plane of the face at rest beside it, [`FaceImage::on_steps`]), and the two meet along its
    // far edge.
    let apart_along_step = |faces: [FaceId; 2]| {
        ends_between(node, faces, index, gaps).iter().any(|&(lane, end)| {
            if kinds[&gaps.kept_of(lane.edge().id())] != EdgeKind::Step {
                return false;
            }
            let t = [lane.edge().t0(), lane.edge().t1()][end];
            let other = lane_beyond(lane, index, gaps);
            let at_other = match [lane.edge().start(), lane.edge().end()][end] {
                Some(at) if other.edge().id() != lane.edge().id() => at_vertex_of(other, at.id(), end),
                _ => t,
            };
            let uv = [lane.pcurve().eval(t), other.pcurve().eval(at_other)];
            let way = of(other).image_of(uv[1]) - of(lane).image_of(uv[0]);
            let along = |on: LaneRef<'_>, uv: Vec2| match classify(way.dot(of(on).normal_of(uv)), LINEAR_RESOLUTION) {
                Comparison::Within => true,
                Comparison::Less | Comparison::Greater => false,
            };
            !along(lane, uv[0]) && !along(other, uv[1])
        })
    };
    match (beyond(0), beyond(1)) {
        (None, None) if across_gap => {
            // Each image runs on along its curve until it reaches the offset of the face beyond the other edge.
            let across = |k: usize| {
                let lanes_of = lanes_of_new_edge(lanes[k].edge(), index, gaps);
                (lanes_of.len() == FACES_OF_A_JOIN).then(|| lane_beyond(lanes[k], index, gaps))
            };
            // One face beyond both, or two that are one face of the image: the edges at the gap are one edge.
            if let (Some(a), Some(b)) = (across(0), across(1))
                && (a.face().id() == b.face().id() || of(a).is_one_with(of(b)))
            {
                let world = lanes[0].edge().world();
                let edges = [lanes[0].edge(), lanes[1].edge()];
                // Per edge the middle of the run of its curve through the gap, from its end to that of the other.
                let middle = |k: usize| {
                    let other = merge::across_gap(world, edges[k].id(), ends[k], edges[1 - k].id(), ends[1 - k])?;
                    let (lo, hi) = if ends[k] == 1 {
                        (at_vertex(k), other)
                    } else {
                        (other, at_vertex(k))
                    };
                    let t = Range::new(lo, hi).middle();
                    edges[k].curve().domain(t, t).range?;
                    Some(t)
                };
                let (t, s) = (middle(0)?, middle(1)?);
                let uv = lanes[0].pcurve().eval(t);
                let position = own.image_of(uv);
                if !position.coincides(own.image_of(lanes[1].pcurve().eval(s)), node.tolerance()) {
                    return None;
                }
                // The lanes beyond lie on the two edges of the corner: a on the first, b on the second.
                let mut feet = vec![(corner.face, own.carry.point(uv)), (a.face().id(), foot(a, t))];
                if a.face().id() != b.face().id() {
                    feet.push((b.face().id(), foot(b, s)));
                }
                return Some(CornerPoint {
                    position,
                    at: [Some(t), Some(s)],
                    feet,
                    grown: Vec::new(),
                });
            }
            let reach = |k: usize| {
                let other = across(1 - k)?;
                let at_other = match corner.out.start_vertex() {
                    Some(start) if other.edge().id() != lanes[1 - k].edge().id() => {
                        let meets = if k == 0 { start.id() } else { vertex.id() };
                        at_vertex_of(other, meets, ends[1 - k])
                    }
                    _ => at_vertex(1 - k),
                };
                let found = reaches(k, other, at_other)?;
                Some((found, other.face().id()))
            };
            let ((first, first_foot, first_grown), beyond_out) = reach(0)?;
            let ((second, _, second_grown), beyond_into) = reach(1)?;
            if !first.position.coincides(second.position, node.tolerance()) {
                return None;
            }
            Some(CornerPoint {
                position: first.position,
                at: [Some(first.t), Some(second.t)],
                feet: vec![
                    (corner.face, first_foot),
                    (beyond_out, first.foot),
                    (beyond_into, second.foot),
                ],
                grown: first_grown.into_iter().chain(second_grown).collect(),
            })
        }
        (None, None) => Some(CornerPoint {
            position: own.image_of(here),
            at: [Some(at_vertex(0)), Some(at_vertex(1))],
            feet: vec![(corner.face, own.carry.point(here))],
            grown: Vec::new(),
        }),
        (None, Some((other, at_other))) | (Some((other, at_other)), None) => {
            let kept = usize::from(beyond(0).is_some());
            // The image of a step on the face lies on it alone: where it ends asks nothing of the face past the step.
            let joins = kinds[&keys[kept].0.edge()] != EdgeKind::Step
                && lanes_of_new_edge(lanes[kept].edge(), index, gaps).len() == FACES_OF_A_JOIN;
            if joins && apart_along_step([lane_beyond(lanes[kept], index, gaps).face().id(), other.face().id()]) {
                return None;
            }
            let (found, own_foot, grown) = reaches(kept, other, at_other)?;
            let mut at = [None, None];
            at[kept] = Some(found.t);
            Some(CornerPoint {
                position: found.position,
                at,
                feet: vec![(corner.face, own_foot), (other.face().id(), found.foot)],
                grown: grown.into_iter().collect(),
            })
        }
        (Some((first, at_first)), Some((second, at_second))) => {
            let faces = [corner.face, first.face().id(), second.face().id()];
            let sides = [
                own.side_at(here),
                of(first).side_at(first.pcurve().eval(at_first)),
                of(second).side_at(second.pcurve().eval(at_second)),
            ];
            if faces[1] == faces[2] || of(first).is_one_with(of(second)) {
                // Both corners must use the same section across a continuing intersection. Reversing
                // the traversal exchanges the two unit tangents and reverses the normal of this plane.
                let into = lanes[0].tangent(at_vertex(0)).normalized()?;
                let along = if across_gap {
                    into
                } else {
                    into + lanes[1].tangent(at_vertex(1)).normalized()?
                };
                let across = plane_across(vertex.point(), along, normal_at(lanes[0].face(), here))?;
                let in_plane = AtDistance {
                    surface: &across,
                    distance: 0.0,
                    near: Vec2::ZERO,
                };
                let found = MeetingPoint::at_distances([sides[0], sides[1], in_plane], vertex.point()).ok()?;
                return Some(CornerPoint {
                    position: found.position,
                    at: [None, None],
                    feet: vec![(faces[0], found.feet[0]), (faces[1], found.feet[1])],
                    grown: Vec::new(),
                });
            }
            if apart_along_step([faces[1], faces[2]]) {
                return None;
            }
            let beyond_joined = ends_between(node, [faces[1], faces[2]], index, gaps);
            // The ends at the vertex of the edges between two of the three faces: the lane of the edge in the first
            // of its two faces, its end there, and the numbers of its two faces and of the third.
            let joining = [(lanes[0], ends[0], [0, 1, 2]), (lanes[1], ends[1], [0, 2, 1])]
                .into_iter()
                .chain(beyond_joined.into_iter().map(|(lane, end)| (lane, end, [1, 2, 0])));
            for (lane, end, [i, j, k]) in joining {
                let edge = lane.edge();
                let t = [edge.t0(), edge.t1()][end];
                // The new edge of the lane and its end there, along which the points beside it are known.
                let (image, at_end) = image_key(lane, end, &none, gaps);
                match kinds[&image.edge()] {
                    EdgeKind::Sharp => {
                        let place = places.get(&image.edge()).and_then(|found| found[at_end * EDGE_PLACES]);
                        let Some(touch) = place.filter(|place| place.tangent) else {
                            continue;
                        };
                        let along = edge.curve().derivatives(t, 1).at(1);
                        let found = MeetingPoint::leaving_touch(
                            [sides[i], sides[j]],
                            sides[k],
                            touch.position,
                            along,
                            node.tolerance(),
                        )
                        .ok()?;
                        return Some(CornerPoint {
                            position: found.position,
                            at: [None, None],
                            feet: vec![
                                (faces[i], found.feet[0]),
                                (faces[j], found.feet[1]),
                                (faces[k], found.feet[2]),
                            ],
                            grown: Vec::new(),
                        });
                    }
                    EdgeKind::Image => {
                        let (found, own_foot, grown) = image_reaches(lane, end, sides[k], false)?;
                        return Some(CornerPoint {
                            position: found.position,
                            at: [None, None],
                            feet: vec![(faces[i], own_foot), (faces[k], found.foot)],
                            grown: grown.into_iter().collect(),
                        });
                    }
                    EdgeKind::Step | EdgeKind::Slide(_) => {}
                }
            }
            // No curve is known through the image of the vertex: the point at the three distances, sought from the
            // points of the two new edges of the corner beside the vertex.
            [0, 1].into_iter().find_map(|own_edge| {
                let (image, at_end) = keys[own_edge];
                let start = places.get(&image.edge())?[at_end * EDGE_PLACES]?;
                let on = lanes_of_new_edge(lanes[own_edge].edge(), index, gaps);
                let near = |k: usize| {
                    (0..on.len())
                        .find(|&lane| on[lane].face().id() == faces[k])
                        .map_or(sides[k].near, |lane| start.uv[lane])
                };
                let from = [0, 1, 2].map(|k| AtDistance {
                    near: near(k),
                    ..sides[k]
                });
                let found = MeetingPoint::at_distances(from, start.position).ok()?;
                Some(CornerPoint {
                    position: found.position,
                    at: [None, None],
                    feet: vec![
                        (faces[0], found.feet[0]),
                        (faces[1], found.feet[1]),
                        (faces[2], found.feet[2]),
                    ],
                    grown: Vec::new(),
                })
            })
        }
    }
}

/// The region of the parameter plane of the base surface of a face that its offset is needed over, as the points of its
/// new edges and vertices are found: the box of the face, and every place and piece of a new edge held beyond it. The
/// box of all of them may hold places beyond the face that none of them reaches, where the surface may have a centre of
/// curvature closer than the distance (the continuation of a fill beyond its rim past a tight round of the rim); the
/// offset is needed over the parts, not over their box.
///
/// Invariant: `parts` is not empty, its first part is the box of the face, and `region` is the box of all parts.
/// Established by [`Needed::of`], kept by [`Needed::hold`] and [`Needed::hold_beside`].
///
/// # Cost
/// 32 bytes per part held beyond the box of the face: one per place of a vertex, up to two per piece of a sharp edge
/// ([`EDGE_PLACES`] pieces).
struct Needed {
    /// The box of the face and of everything held.
    region: Box2,
    /// The box of the face, then every place and piece held that does not lie in it.
    parts: Vec<Box2>,
    /// The room beside that box, as a length on the surface: the longest distance by which the image of the face or
    /// of a face beyond one of its sharp edges moves a place of the edge ([`lever`]). A new sharp edge lies on the
    /// border of the box of the new loops, and the intersection that follows it needs both offsets on either side of
    /// it.
    room: f64,
}

impl Needed {
    /// The region of a face before any point is found: its box.
    fn of(moving: &Moving) -> Needed {
        Needed::over(moving.own)
    }

    /// The region `region` alone, without room.
    fn over(region: Box2) -> Needed {
        Needed {
            region,
            parts: vec![region],
            room: 0.0,
        }
    }

    /// Adds the part `part` to what is held, unless it lies in the box of the face.
    fn add(&mut self, part: Box2) {
        self.region = self.region.union(&part);
        let face = self.parts[0];
        if !(face.contains(part.min) && face.contains(part.max)) {
            self.parts.push(part);
        }
    }

    /// Holds the place `uv`.
    fn hold(&mut self, uv: Vec2) {
        self.add(Box2::from_point(uv));
    }

    /// Holds the new curve of a sharp edge on the face, as far as its points tell it. The new curve runs beside the
    /// image of the old one and leaves it as its points do: the curve `old` of the edge in the parameter plane of the
    /// base surface (carried by μ) over `range` is taken piece by piece between the places of the edge
    /// ([`EDGE_PLACES`]), each piece moved by how far the point at either of its ends lies from it (`feet`: per place
    /// (u, v) of the foot of its point on the base surface, none for a place without one). A piece without a point at
    /// either end is not held. `lever` is the longest distance by which the images of the two faces of the edge move
    /// a place of it, the room the edge needs beside it.
    ///
    /// # Cost
    /// Per piece the box of a curve in the parameter plane.
    fn hold_beside(&mut self, old: &PCurve, range: (f64, f64), feet: impl Fn(usize) -> Option<Vec2>, lever: f64) {
        for k in 0..EDGE_PLACES {
            let ends = [k, k + 1].map(|place| (place, part_bound(range.0, range.1, EDGE_PLACES, place)));
            let piece = old.bounding_box(ends[0].1, ends[1].1);
            for (place, t) in ends {
                if let Some(foot) = feet(place) {
                    self.add(piece.translated(foot - old.eval(t)));
                }
            }
        }
        self.room = larger_exact(
            self.room,
            lever,
            "distances as given, the longest of which is the room beside the edges; a tie changes nothing",
        );
    }

    /// The box of everything held, widened on `surface` by `room` and by the linear resolution, so that a point on
    /// the border of the box lies inside; in a direction in which that covers a period of the surface, one period.
    fn widened(&self, surface: &Surface, room: f64) -> Box2 {
        self.widened_parts(surface, room).0
    }

    /// The box of [`Needed::widened`] with `room`, and the parts in it, each widened by the reach of the box without
    /// the room and with it: per part what of the place is needed and the room beside it. In a direction in which the
    /// box is one period of the surface, a part and its room are moved by the same whole periods for the room to begin
    /// in the box, and what of them lies beyond the end of the box by one period back to its start (a room over a
    /// period holds all of that direction); a part in another copy of the parameter plane (a place held beyond the
    /// seam of the face) is the same places of the surface in the box. A piece of room beyond the end that holds
    /// nothing of its part is dropped: nothing there is needed.
    ///
    /// # Cost
    /// The reach of the box twice; up to four pairs of boxes per part, one allocation.
    fn widened_parts(&self, surface: &Surface, room: f64) -> (Box2, Vec<(Box2, Box2)>) {
        let (min, max) = (self.region.min, self.region.max);
        let corners = [min, max, Vec2::new(min.x, max.y), Vec2::new(max.x, min.y)];
        let bare = surface.parameter_reach(corners, LINEAR_RESOLUTION);
        let reach = surface.parameter_reach(corners, room + LINEAR_RESOLUTION);
        let (mut lo, mut hi) = (min - reach, max + reach);
        // A box that covers a period of the surface holds every place of it that way: one period about the middle
        // of what is held. Beside a pole a step along it has no length, and the room there has no bound.
        let (period_u, period_v) = surface.periods();
        let mut wound = [None, None];
        for (axis, period) in [period_u, period_v].into_iter().enumerate() {
            if let Some(period) = period
                && covers_period(lo.component(axis), hi.component(axis), period)
            {
                let middle = (min.component(axis) + max.component(axis)) / 2.0;
                lo = lo.with_component(axis, middle - period / 2.0);
                hi = hi.with_component(axis, middle + period / 2.0);
                wound[axis] = Some(period);
            }
        }
        let window = Box2::new(lo, hi);
        let mut parts = Vec::with_capacity(self.parts.len());
        for part in &self.parts {
            let mut pieces = vec![(
                Box2::new(part.min - bare, part.max + bare),
                Box2::new(part.min - reach, part.max + reach),
            )];
            for (axis, period) in wound.into_iter().enumerate() {
                let Some(period) = period else {
                    continue;
                };
                let (start, end) = (lo.component(axis), hi.component(axis));
                let along = |piece: Box2, from: f64, to: f64| {
                    Box2::new(piece.min.with_component(axis, from), piece.max.with_component(axis, to))
                };
                let range = |piece: Box2| (piece.min.component(axis), piece.max.component(axis));
                let moved = |piece: Box2, by: f64| {
                    let (from, to) = range(piece);
                    along(piece, from + by, to + by)
                };
                pieces = pieces
                    .into_iter()
                    .flat_map(|(held, with_room)| {
                        let (from, to) = range(with_room);
                        if covers_period(from, to, period) {
                            let (held_from, held_to) = range(held);
                            if covers_period(held_from, held_to, period) {
                                return vec![(along(held, start, end), along(with_room, start, end))];
                            }
                            let by = periods_from(held_from, start, period) * period;
                            let all = along(with_room, start, end);
                            return vec![(moved(held, by), all), (moved(held, by - period), all)];
                        }
                        let by = periods_from(from, start, period) * period;
                        vec![
                            (moved(held, by), moved(with_room, by)),
                            (moved(held, by - period), moved(with_room, by - period)),
                        ]
                    })
                    .collect();
            }
            parts.extend(
                pieces
                    .into_iter()
                    .map(|(held, with_room)| (held.intersection(&window), with_room.intersection(&window)))
                    .filter(|(held, _)| !held.is_empty()),
            );
        }
        (window, parts)
    }
}

/// The image of the face `id` ([`FacePlan`]), the face `moving`: the offset of its base surface over what its new
/// edges and vertices need, part by part (`needed`: the box of the face and every place and piece held beyond it, not
/// the box of all of them), with the room beside each as far as the offset has it
/// ([`GeometricAlgorithmsSurface::offset_with_room`]). The region of the plan, in which its new edges are followed, is
/// the box of the parts.
///
/// A base surface the face does not lie on (an image onto another surface, [`FaceImage::onto`]) is regular only where
/// that is proven ([`Surface::is_proven_regular_over`]): over every part held, else the face fails, and with the room
/// of a part where it is proven over that as well. The surface of the face itself is regular where the face lies, by
/// its creator, and runs on as far as its domain does; so does its image under a similarity ([`FaceImage::moved`]),
/// which has its shape.
///
/// # Errors
/// [`SkinError::SurfaceEnds`] where its base surface has no offset over a part held, or is not proven regular over
/// it.
fn face_plan(id: FaceId, moving: &Moving, needed: &Needed) -> Result<FacePlan, SkinError> {
    let (_, parts) = needed.widened_parts(&moving.surface, needed.room);
    let (held, around): (Vec<Box2>, Vec<Box2>) = if moving.regular_as_own {
        // What of each part the surface has: beyond an end of the surface there is nothing to offset.
        let within = |region: Box2| moving.surface.domain(region).range;
        parts
            .iter()
            .map(|&(part, with_room)| (within(part), within(with_room)))
            .filter(|(part, _)| !part.is_empty())
            .unzip()
    } else {
        if !parts
            .iter()
            .all(|&(part, _)| moving.surface.is_proven_regular_over(part))
        {
            return Err(SkinError::SurfaceEnds(id));
        }
        parts
            .iter()
            .map(|&(part, with_room)| {
                let around = if moving.surface.is_proven_regular_over(with_room) {
                    with_room
                } else {
                    part
                };
                (part, around)
            })
            .unzip()
    };
    if held.is_empty() {
        return Err(SkinError::SurfaceEnds(id));
    }
    let (found, region) = moving
        .surface
        .offset_with_room(moving.signed, &held, &around)
        .map_err(|_| SkinError::SurfaceEnds(id))?;
    let region = region.translated(found.shift);
    Ok(FacePlan::over(moving, found, region))
}

/// The longer of two distances, as a lever: how far the image of either face moves a point.
fn lever(da: f64, db: f64) -> f64 {
    larger_exact(
        da.abs(),
        db.abs(),
        "lengths, the longer of which is how far a point moves; a tie is either",
    )
}

/// The direction of a sharp edge at a point of its new curve: along the crossing of the images of its two faces
/// there, the product of their normals `images`, in the sense in which the old tangent `old` of the edge runs along
/// the product of the normals `before` of the two faces at a place of the edge (all normals in the order of its
/// lanes, each on the side its face faces). An edge keeps the side of each of its faces it runs on and stays as
/// convex as it was, so that sense is the same before and after, whatever the angle by which an image turns the edge
/// against where it was (the walls of a slot turned in its plate by half a turn: the new edge runs against the old).
/// For images that are offsets of the faces it is the old direction.
///
/// None where the normals of the faces at the place, or those of the images, tell no crossing (they agree within the
/// angular resolution), or the old tangent has no direction or runs across the product of the normals of its faces.
///
/// # Cost
/// Two cross products.
fn kept_direction(old: Vec3, before: [Vec3; 2], images: [Vec3; 2]) -> Option<Vec3> {
    if before[0].is_parallel_within(before[1], 1.0, ANGULAR_RESOLUTION)
        || images[0].is_parallel_within(images[1], 1.0, ANGULAR_RESOLUTION)
    {
        return None;
    }
    let was = before[0].cross(before[1]).normalized()?;
    let now = images[0].cross(images[1]).normalized()?;
    match old.normalized()?.side_within(was, 1.0, ANGULAR_RESOLUTION) {
        Comparison::Greater => Some(now),
        Comparison::Less => Some(-now),
        Comparison::Within => None,
    }
}

/// The new geometry of the edge of `along` ([`EdgePlan`]) by what it is (`kind`): its image, of the curves `along`
/// gives, for an edge of one face of the skin or
/// between two faces whose images of it agree; for a step its image on the offset of each of its faces; for a sharp
/// one the branch of the intersection of the offsets of its two faces through the points of it that are known,
/// `places` ([`beside`], [`drawn_beside`]): beside the edge, and for the edge a face of two edges draws its edges into
/// also beside the edge drawn into it (empty otherwise). It is followed from the place nearest to the middle of its
/// edge, of the edge that stays where two are equally near ([`GeometricAlgorithmsSurface::branch_near`]), runs through
/// that place within the zone of the crossing of the offsets there ([`on_crossing`]: where they cross at a small
/// angle, the tolerances of the offsets move their crossing far along the plane across), and runs straight through a
/// place at an end where the offsets are tangent. `lanes` are its lanes in the faces of the skin
/// ([`lanes_around`]): for the edge a face of two edges that vanishes draws its edges into, the lane of the face across
/// it and then that of the face across the edge drawn into it.
///
/// An edge whose vertices are gone (`ring`, [`Gaps::rings_anew`]: two vertices that met, [`Gaps::with_met`], or the
/// node of an annulus that is a band, [`Gaps::banded`]) is a ring on the closed branch of the intersection of the
/// offsets of its two faces, which runs wherever the branch goes, as the edge drawn over a face of two edges does
/// ([`drawn_region`]); the old edge was an arc of it, which has no winding of its own to keep.
/// Where the offsets meet at no place beside the old edge, or have no branch from there, the ring is empty: none.
///
/// # Preconditions
/// `lanes` are those of the edge in the faces `faces` (`index` by their IDs), two for a sharp edge; a ring is sharp.
///
/// # Errors
/// [`SkinError::EdgeLost`] where a sharp edge has no place between its ends at which the offsets of its faces meet,
/// or their intersection there fails or does not run through that place within the zone of their crossing; where the
/// branch of a ring does not close.
fn edge_plan(
    along: Reaching<'_, '_>,
    lanes: &[LaneRef<'_>],
    kind: EdgeKind,
    index: &BTreeMap<FaceId, usize>,
    faces: &[(FaceId, FacePlan)],
    [places, drawn]: [&[Option<Beside>]; 2],
    ring: bool,
) -> Result<Vec<(Image, EdgePlan)>, SkinError> {
    assert!(
        !ring || kind == EdgeKind::Sharp,
        "the ring of a met pair lies where the images of its faces cut"
    );
    let edge = along.edge;
    let plan_of = |face: FaceId| &faces[index[&face]].1;
    let range = (edge.t0(), edge.t1());
    let moved = |lane: &LaneRef<'_>| plan_of(lane.face().id()).carried(along.pcurve(*lane));
    match kind {
        // A step: the offsets lie apart along the edge, each with an image of it.
        EdgeKind::Step => {
            return Ok(lanes
                .iter()
                .map(|lane| {
                    let plan = plan_of(lane.face().id());
                    let on_offset = moved(lane);
                    let (curve, deviation) = image(along.curve(), range, lane.face().surface(), plan, &on_offset);
                    let deviation = larger_tolerance(deviation, plan.deviation);
                    let image = EdgePlan {
                        curve,
                        at: [range.0, range.1],
                        lanes: vec![(lane.id(), on_offset)],
                        reversed: false,
                        span: None,
                        around: None,
                        verify_trim: false,
                        tol: floored_tolerance(larger_tolerance(edge.tolerance(), deviation)),
                    };
                    (Image::Step(edge.id(), lane.face().id()), image)
                })
                .collect());
        }
        EdgeKind::Image | EdgeKind::Slide(_) => {
            // The image on the offset of the face of the first lane; on the offset of a second face tangent along the
            // edge it is the same curve within what the edge holds, and so is it on that of a second face across a
            // crease: there its curve is that of the feet of the image, where the image of the edge under the second
            // face lies beside it by the distance times the angle of the crease.
            let first = match kind {
                EdgeKind::Slide(id) => *lanes
                    .iter()
                    .find(|l| l.id() == id)
                    .expect("a sliding Edge keeps its moving Lane"),
                _ => lanes[0],
            };
            let plan = plan_of(first.face().id());
            let on_offset = moved(&first);
            let (curve, mut deviation) = image(along.curve(), range, first.face().surface(), plan, &on_offset);
            let mut on = Vec::with_capacity(lanes.len());
            for lane in lanes {
                let there = plan_of(lane.face().id());
                let mut pcurve = moved(lane);
                // A stationary Face keeps its PCurve unless the contact has slid along it.
                if !there.identity || matches!(kind, EdgeKind::Slide(_)) {
                    let mut off = curve.deviation_on_surface(&there.surface, &pcurve, range.0, range.1);
                    if classify(off, LINEAR_RESOLUTION) == Comparison::Greater {
                        (pcurve, off) = feet_of(&curve, range, edge.is_ring(), there, &pcurve)
                            .ok_or(SkinError::EdgeLost(edge.id()))?;
                    }
                    deviation = larger_tolerance(deviation, larger_tolerance(off, there.deviation));
                }
                on.push((lane.id(), pcurve));
            }
            return Ok(vec![(
                Image::Of(edge.id()),
                EdgePlan {
                    curve,
                    at: [range.0, range.1],
                    lanes: on,
                    reversed: false,
                    span: None,
                    around: None,
                    verify_trim: false,
                    tol: floored_tolerance(larger_tolerance(edge.tolerance(), deviation)),
                },
            )]);
        }
        EdgeKind::Sharp => {}
    }
    let lost = SkinError::EdgeLost(edge.id());
    let (first, second) = (lanes[0], lanes[1]);
    let (a, b) = (plan_of(first.face().id()), plan_of(second.face().id()));
    let region = if drawn.is_empty() && !ring {
        search_region(a, b)
    } else {
        drawn_region(a, b)
    }
    .ok_or(lost)?;
    let tol = floored_tolerance(larger_tolerance(
        edge.tolerance(),
        larger_tolerance(a.deviation, b.deviation),
    ));
    // A plane through an entire end section of a rolling band can meet its offset
    // along both that section and a returning branch. Only the exposed parts bound
    // the opening. The middle of the original section can lie inside the swept balls.
    if !ring
        && drawn.is_empty()
        && let (Some(Some(start)), Some(Some(end))) = (places.first(), places.last())
    {
        for (i, (plane, band)) in [(a, b), (b, a)].into_iter().enumerate() {
            let (Surface::Plane(p), Surface::Blend(s)) = (&plane.surface, &band.surface) else {
                continue;
            };
            let k = 1 - i;
            let [x, y] = [start, end].map(|point| point.uv[k] + band.shift);
            if !same_parameter(x.x, y.x)
                || !places
                    .iter()
                    .flatten()
                    .all(|q| same_parameter(q.uv[k].x + band.shift.x, x.x))
            {
                continue;
            }
            let (lo, hi) = s.range();
            let other = match compare_parameters(x.x, (lo + hi) / 2.0) {
                Comparison::Less => hi,
                Comparison::Greater => lo,
                Comparison::Within => continue,
            };
            let Some(section) = s.exposed_section(p, Range::spanning(x.y, y.y), x.x, other) else {
                continue;
            };
            let (lower, upper) = pm_geometric_algorithms::ExposedSection::RANGE;
            let reversed = compare_parameters(x.y, y.y) == Comparison::Greater;
            let at = if reversed { [upper, lower] } else { [lower, upper] };
            if !section.curve.eval(at[0]).coincides(start.position, tol)
                || !section.curve.eval(at[1]).coincides(end.position, tol)
            {
                return Err(lost);
            }
            return Ok(vec![(
                Image::Of(edge.id()),
                EdgePlan {
                    curve: section.curve,
                    at,
                    lanes: vec![(lanes[i].id(), section.on_plane), (lanes[k].id(), section.on_band)],
                    reversed,
                    span: Some((lower, upper)),
                    around: None,
                    verify_trim: false,
                    tol,
                },
            )]);
        }
    }
    // The new edge continues the old one: its curve is the branch through its known point nearest to the middle of
    // its edge, between the ends, where the offsets cut across each other. For the edge a face of two edges draws its
    // edges into, the points beside both edges are known; of two places equally near the middle of their edges, the
    // one of the edge that stays. The edge drawn runs along the edge that stays where the lanes of the faces across
    // them run against each other: the face of two edges runs from the one to the other around its loop.
    let middle = EDGE_PLACES / 2;
    let nearest = [places, drawn]
        .into_iter()
        .enumerate()
        .flat_map(|(side, known)| {
            (1..EDGE_PLACES).filter_map(move |k| known.get(k).copied().flatten().map(|place| ((k, side), place)))
        })
        .filter(|(_, place)| !place.tangent)
        .min_by_key(|&((k, side), _)| (k.abs_diff(middle), side));
    let ((k, of_drawn), from) = match (nearest, ring) {
        (Some(nearest), _) => nearest,
        (None, true) => return Ok(Vec::new()),
        (None, false) => return Err(lost),
    };
    let along = if of_drawn == 0 {
        let t = part_bound(range.0, range.1, EDGE_PLACES, k);
        let old = edge.curve().derivatives(t, 1).at(1);
        // Both faces meet along the edge itself, unless a face of two edges draws another edge into it: then the
        // second lane lies on that other edge, and the edge runs on as its old tangent says. So it does where the
        // faces or their images tell no crossing.
        let both_here = first.edge().id() == edge.id() && second.edge().id() == edge.id();
        both_here
            .then(|| {
                let before = [first, second].map(|lane| normal_at(lane.face(), lane.pcurve().eval(t)));
                let images = [a.normal(from.uv[0] + a.shift), b.normal(from.uv[1] + b.shift)];
                kept_direction(old, before, images)
            })
            .flatten()
            .unwrap_or(old)
    } else {
        let other = lanes[1].edge();
        let sense = if lanes[0].direction() == lanes[1].direction() {
            -1.0
        } else {
            1.0
        };
        other
            .curve()
            .derivatives(part_bound(other.t0(), other.t1(), EDGE_PLACES, k), 1)
            .at(1)
            * sense
    };
    let guess = BranchGuess {
        point: from.position,
        along: along.normalized().ok_or(lost)?,
        uv_a: from.uv[0] + a.shift,
        uv_b: from.uv[1] + b.shift,
    };
    // An edge that closes on itself (a ring, or one that starts and ends at one vertex) goes once around.
    let closes = ring
        || match (edge.start(), edge.end()) {
            (Some(start), Some(end)) => start.id() == end.id(),
            _ => true,
        };
    // Where the offsets are tangent at an end of the edge they cross in two branches: the new edge runs straight
    // through the image of that end.
    let at_end = |end: usize| places.get(end * EDGE_PLACES).copied().flatten();
    let mut through: Vec<Vec3> = if closes {
        Vec::new()
    } else {
        [0, 1]
            .into_iter()
            .filter_map(at_end)
            .filter(|place| place.tangent)
            .map(|place| place.position)
            .collect()
    };
    let trace = |hints: &[Vec3]| a.surface.branch_near(&b.surface, &region, &guess, hints, tol);
    let mut found = match trace(&through).map_err(|_| lost)? {
        Some(found) => found,
        None if ring => return Ok(Vec::new()),
        None if !closes && drawn.is_empty() => {
            // At a shallow crossing the search can split the branch at the seed itself. Trace from
            // the best conditioned interior section and require the complete set of known Points.
            let crossing = |p: &Beside| {
                let [u, v] = p.uv;
                a.normal(u + a.shift).cross(b.normal(v + b.shift))
            };
            let interior = || places.iter().take(EDGE_PLACES).skip(1).flatten().filter(|p| !p.tangent);
            let best = interior().map(|p| crossing(p).length()).fold(0.0, |best, sine| {
                larger_exact(
                    best,
                    sine,
                    "the largest sine is only the reference for comparing the candidates",
                )
            });
            let mut candidates = interior().filter(|p| {
                pm_numerics::compare_with_tolerance(crossing(p).length(), best, ANGULAR_RESOLUTION)
                    == Comparison::Within
            });
            let (Some(next), None) = (candidates.next(), candidates.next()) else {
                return Err(lost);
            };
            if next.position.coincides(from.position, tol) {
                return Err(lost);
            }
            let seed = BranchGuess {
                point: next.position,
                along: crossing(next).normalized().ok_or(lost)?,
                uv_a: next.uv[0] + a.shift,
                uv_b: next.uv[1] + b.shift,
            };
            let mut other = a
                .surface
                .branch_near(&b.surface, &region, &seed, &through, tol)
                .map_err(|_| lost)?
                .ok_or(lost)?;
            let branch = &other.branch;
            for place in places.iter().flatten() {
                let (_, off) = branch.curve.project(place.position, branch.t0, branch.t1);
                if classify(off, tol + branch.tolerance()) == Comparison::Greater {
                    return Err(lost);
                }
            }
            other.at = branch.curve.project(from.position, branch.t0, branch.t1).0;
            other
        }
        None => return Err(lost),
    };
    // A transverse branch can end at an interior crossing of the two offsets. Ask for the
    // opposite half only if the projection of an expected end stops at that crossing.
    let unmarked_crossing = |end: usize| {
        let p = &found.points[end];
        p.hint.is_none() && p.kind == PointKind::Junction
    };
    if !closes
        && let BranchEnds::Open(start, stop) = found.branch.ends
        && (unmarked_crossing(start) || unmarked_crossing(stop))
    {
        let branch = &found.branch;
        let mut missed = Vec::new();
        let mut last = None;
        for place in [0, 1].into_iter().filter_map(at_end).filter(|p| !p.tangent) {
            let (t, off) = branch.curve.project(place.position, branch.t0, branch.t1);
            let end = if same_parameter(t, branch.t0) {
                start
            } else if same_parameter(t, branch.t1) {
                stop
            } else {
                continue;
            };
            let point = &found.points[end];
            if unmarked_crossing(end) && classify(off, tol + branch.tolerance()) == Comparison::Greater {
                if last != Some(end) {
                    through.push(point.position);
                    last = Some(end);
                }
                missed.push(place.position);
            }
        }
        if !missed.is_empty()
            && let Ok(Some(mut longer)) = trace(&through)
        {
            let next = &longer.branch;
            if missed.iter().all(|&p| {
                let (_, off) = next.curve.project(p, next.t0, next.t1);
                classify(off, tol + next.tolerance()) == Comparison::Within
            }) {
                longer.at = next.curve.project(from.position, next.t0, next.t1).0;
                found = longer;
            }
        }
    }
    let (branch, at_start) = (&found.branch, found.at);
    // The branch runs through the place it was followed from, within the zone of the crossing of the offsets there:
    // the place lies at the distances of the faces and the branch on the offsets, each offset within the tolerance of
    // where those distances put it.
    let sine = a.normal(guess.uv_a).cross(b.normal(guess.uv_b)).length();
    let bend = a.bend_at(guess.uv_a) + b.bend_at(guess.uv_b);
    if !on_crossing(
        branch.curve.eval(at_start).dist(from.position),
        sine,
        bend,
        tol + branch.tolerance(),
    ) {
        return Err(lost);
    }
    let reversed = compare_exact(
        branch.curve.derivatives(at_start, 1).at(1).dot(along),
        0.0,
        "the tangents of an edge and of the intersection of the offsets of its faces, which run along each other: \
         the sign of their product tells whether in one direction",
    ) == Ordering::Less;
    // The branch of an edge that closes goes once around, from its start to its end in the direction of the edge.
    let ends = if reversed {
        [branch.t1, branch.t0]
    } else {
        [branch.t0, branch.t1]
    };
    if closes && !matches!(branch.ends, BranchEnds::Closed) {
        return Err(lost);
    }
    // The curves of the intersection, laid where the moved curves of the lanes lie on periodic surfaces.
    let laid = |plan: &FacePlan, pcurve: &PCurve, near: Vec2| plan.surface.unrolled_pcurve(pcurve, at_start, near);
    // Once around as the old edge went: on each face the curve of the branch winds around the image as the carried
    // curve of the old lane does, along every direction that no pole of the image closes (along one that a pole
    // closes, a ring that passes over the pole winds otherwise and is still the same ring). A branch that closes
    // another way is not the continuation of the edge.
    if closes && !ring {
        let sides = [
            (first, a, &branch.pcurve_a, guess.uv_a),
            (second, b, &branch.pcurve_b, guess.uv_b),
        ];
        for (lane, plan, pcurve, near) in sides {
            let old = plan.carry.pcurve(lane.pcurve());
            let new = laid(plan, pcurve, near);
            let was = plan.surface.turns_between(old.eval(edge.t0()), old.eval(edge.t1()));
            let now = plan.surface.turns_between(new.eval(ends[0]), new.eval(ends[1]));
            let kept = |axis: ParameterAxis, was: i32, now: i32| plan.surface.is_closed_by_pole(axis) || was == now;
            if !(kept(ParameterAxis::U, was.0, now.0) && kept(ParameterAxis::V, was.1, now.1)) {
                return Err(lost);
            }
        }
    }
    let verify_trim = !storable(branch.tolerance());
    let mut plan = EdgePlan {
        curve: branch.curve.clone(),
        at: ends,
        lanes: vec![
            (first.id(), laid(a, &branch.pcurve_a, guess.uv_a)),
            (second.id(), laid(b, &branch.pcurve_b, guess.uv_b)),
        ],
        reversed,
        span: Some((branch.t0, branch.t1)),
        around: (!closes && matches!(branch.ends, BranchEnds::Closed)).then_some(at_start),
        verify_trim,
        tol: if verify_trim {
            tol
        } else {
            larger_tolerance(tol, branch.tolerance())
        },
    };
    if !closes {
        // Beside its old ends; where the offsets do not meet beside an end, the end of the branch.
        for end in [0, 1] {
            if let Some(place) = at_end(end) {
                let t = branch.curve.project(place.position, branch.t0, branch.t1).0;
                plan.at[end] = plan.in_turn(end, t);
            }
        }
    }
    Ok(vec![(Image::Of(edge.id()), plan)])
}

/// Where the offsets `a` and `b` meet along the edge a face of two edges that vanishes draws its edges into, or along
/// a new edge between a face of each cycle of an annulus ([`split`]): that edge runs along the branch of their
/// intersection between its two ends, wherever the branch goes in between, which the places beside the edges or the
/// points at its ends do not bound (the hidden arc of the rim of a column whose end a ball covers runs far beside the
/// lens of the ball; the new edge between the side of a column and its end runs half around it). Where both offsets
/// are analytic, so that each is its surface wherever that has points, their whole surfaces within the model space
/// ([`whole_domain`]); otherwise where they can meet as for any edge ([`search_region`]).
fn drawn_region(a: &FacePlan, b: &FacePlan) -> Option<SearchRegion> {
    if !(a.surface.is_analytic() && b.surface.is_analytic()) {
        return search_region(a, b);
    }
    let extent = Vec3::new(MODEL_EXTENT, MODEL_EXTENT, MODEL_EXTENT);
    Some(SearchRegion {
        uv_a: whole_domain(&a.surface),
        uv_b: whole_domain(&b.surface),
        space: Box3::new(-extent, extent),
    })
}

/// The largest magnitude of a parameter without an end of an analytic surface (a length along a plane or an axis,
/// measured from the origin of its frame within the model space) that a search on its whole surface covers: twice the
/// extent of the model space, the distance across it.
const PARAMETER_REACH: f64 = 2.0 * MODEL_EXTENT;

/// The whole domain of the analytic surface `surface` within the model space: its domain, each parameter without an
/// end within ±[`PARAMETER_REACH`].
///
/// # Preconditions
/// `surface` is analytic.
fn whole_domain(surface: &Surface) -> Box2 {
    assert!(
        surface.is_analytic(),
        "only an analytic surface is its surface wherever it has points"
    );
    let reach = Vec2::new(PARAMETER_REACH, PARAMETER_REACH);
    surface
        .domain(Box2::unbounded())
        .range
        .intersection(&Box2::new(-reach, reach))
}

/// Where the offsets `a` and `b` can meet: their regions, in the space where both have points; none where that is empty.
fn search_region(a: &FacePlan, b: &FacePlan) -> Option<SearchRegion> {
    let space = a
        .surface
        .bounding_box(a.region)
        .intersection(&b.surface.bounding_box(b.region));
    (!space.is_empty()).then(|| SearchRegion {
        uv_a: a.region,
        uv_b: b.region,
        space: space.expanded(LINEAR_RESOLUTION),
    })
}

/// A corner of a face of the skin at a vertex: two lanes of one of its loops, one ending at the vertex and the next
/// starting there.
#[derive(Clone, Copy)]
struct Corner<'w> {
    face: FaceId,
    into: LaneRef<'w>,
    out: LaneRef<'w>,
}

impl Corner<'_> {
    /// The image ends joined by the corner, in the order the lanes run through it.
    fn ends(&self, steps: &BTreeSet<EdgeId>, gaps: &Gaps) -> [(Image, usize); 2] {
        [
            lane_end(self.into, true, steps, gaps),
            lane_end(self.out, false, steps, gaps),
        ]
    }
}

/// The corners of the faces of the skin (`index` by their IDs) at `node`, in the order of its vertices, their faces
/// and the loops of those. The lanes of the edges of `gaps` are left out of their loops: a corner across a gap runs
/// from the lane before it to the lane after it.
fn corners_at<'w>(node: &Node<'w>, index: &BTreeMap<FaceId, usize>, gaps: &Gaps) -> Vec<Corner<'w>> {
    let here = |v: Option<VertexRef<'_>>| v.is_some_and(|v| node.holds(v.id()));
    let mut corners: Vec<Corner<'w>> = Vec::new();
    for vertex in node.vertices() {
        for face in vertex.faces().filter(|f| index.contains_key(&f.id())) {
            for l in face.loops() {
                let lanes: Vec<LaneRef<'w>> = l.lanes().filter(|lane| !gaps.holds_edge(lane.edge().id())).collect();
                for k in 0..lanes.len() {
                    let (into, out) = (lanes[k], lanes[(k + 1) % lanes.len()]);
                    if here(into.end_vertex()) && !corners.iter().any(|c| c.into.id() == into.id()) {
                        corners.push(Corner {
                            face: face.id(),
                            into,
                            out,
                        });
                    }
                }
            }
        }
    }
    corners
}

/// A loop of a face of the skin all of whose lanes lie on edges of the gaps: the loop of the inner face of an annulus at
/// a node, which a loop of new edges between the points of the node replaces ([`split`]).
///
/// Invariant: at least one lane, all of one loop of `face`, in the order of the loop. Established by
/// [`inner_loops_at`].
#[derive(Clone)]
struct Inner<'w> {
    face: FaceId,
    lanes: Vec<LaneRef<'w>>,
}

impl Inner<'_> {
    /// The loop.
    fn id(&self) -> LoopId {
        self.lanes[0].r#loop().id()
    }
}

/// The inner loops at `node` ([`Inner`]) among the faces of the skin (`index` by their IDs), as the gaps give them
/// ([`Gaps::inner_loops`]).
///
/// # Cost
/// That of [`Gaps::inner_loops`].
fn inner_loops_at<'w>(node: &Node<'w>, index: &BTreeMap<FaceId, usize>, gaps: &Gaps) -> Vec<Inner<'w>> {
    let world = node.vertices()[0].world();
    gaps.inner_loops(world, index, node.id())
        .into_iter()
        .map(|lanes| Inner {
            face: lanes[0].face().id(),
            lanes,
        })
        .collect()
}

/// The place of `point` among `points` (each with its tolerance): that of one it coincides with within both
/// tolerances, which takes the larger of them, or a new one.
fn place(points: &mut Vec<(Vec3, f64)>, point: Vec3, tol: f64) -> usize {
    match points.iter().position(|&(p, own)| p.coincides(point, own + tol)) {
        Some(k) => {
            points[k].1 = larger_tolerance(points[k].1, tol);
            k
        }
        None => {
            points.push((point, tol));
            points.len() - 1
        }
    }
}

/// The end of the edge of `lane` at the vertex the lane ends at (`entering`) or starts at: 0 its start, 1 its end. The
/// end of the old edge, where its old geometry is read.
fn own_end(lane: LaneRef<'_>, entering: bool) -> usize {
    match (lane.direction(), entering) {
        (Direction::Along, true) | (Direction::Against, false) => 1,
        (Direction::Along, false) | (Direction::Against, true) => 0,
    }
}

/// The end of the new edge of `lane` on the face of the lane at the vertex the lane ends at (`entering`) or starts at:
/// the image of the edge, and the end of the edge of that image there (0 its start, 1 its end). Around `gaps` the new
/// edge of a lane whose edge is drawn into another ([`Gaps::kept_of`]) is that of the other, which runs between the
/// same vertices; its end is the one at the vertex of the lane.
fn lane_end(lane: LaneRef<'_>, entering: bool, steps: &BTreeSet<EdgeId>, gaps: &Gaps) -> (Image, usize) {
    image_key(lane, own_end(lane, entering), steps, gaps)
}

/// The image of the new edge of `lane` around `gaps` and the end of its edge at the end `end` of the edge of the lane
/// (0 its start, 1 its end), as [`lane_end`] gives it for the end a lane meets a vertex at.
fn image_key(lane: LaneRef<'_>, end: usize, steps: &BTreeSet<EdgeId>, gaps: &Gaps) -> (Image, usize) {
    let own = lane.edge();
    let kept = gaps.kept_of(own.id());
    if kept == own.id() {
        return (Image::of_lane(lane, steps), end);
    }
    let vertex = [own.start(), own.end()][end].map(|v| v.id());
    let kept_end = usize::from(lane.edge().world().edge(kept).start().map(|v| v.id()) != vertex);
    (Image::Of(kept), kept_end)
}

/// The lanes in the faces of the skin (`index` by their IDs) of the new edge that `edge` becomes around `gaps`: those
/// of the edge it is drawn into, or of itself, with those of the edge drawn into that one ([`lanes_around`]).
fn lanes_of_new_edge<'w>(edge: EdgeRef<'w>, index: &BTreeMap<FaceId, usize>, gaps: &Gaps) -> Vec<LaneRef<'w>> {
    let world = edge.world();
    lanes_around(world, world.edge(gaps.kept_of(edge.id())), index, gaps)
}

/// The parameter of the end of the edge of `lane` at `vertex`, one of its ends; for an edge that starts and ends there,
/// the end `own` the lane is known to meet it at.
fn at_vertex_of(lane: LaneRef<'_>, vertex: VertexId, own: usize) -> f64 {
    let edge = lane.edge();
    let end = match (edge.start().map(|v| v.id()), edge.end().map(|v| v.id())) {
        (Some(start), Some(end)) if start == end => own,
        (Some(start), _) if start == vertex => 0,
        _ => 1,
    };
    [edge.t0(), edge.t1()][end]
}

/// The parameter of the new curve `plan` of an edge at `point`, a point the end `end` of the edge (0 its start, 1 its
/// end) is to lie at, with the distance of the point from the curve there: on a branch the foot of the point, in the
/// turn of that end ([`EdgePlan::in_turn`]); on an image `known`, the parameter of the place the point was found at.
/// None for an image without that parameter, and where the curve is not defined there.
///
/// # Cost
/// One projection onto a branch; one evaluation.
fn at_point(plan: &EdgePlan, end: usize, point: Vec3, known: Option<f64>) -> Option<(f64, f64)> {
    let t = match (plan.span, known) {
        (Some((lo, hi)), _) => plan.in_turn(end, plan.curve.project(point, lo, hi).0),
        (None, Some(t)) => t,
        (None, None) => return None,
    };
    plan.curve.domain(t, t).range?;
    Some((t, plan.curve.eval(t).dist(point)))
}

/// Whether the new curve `plan` of an edge passes a point that lies the distance `off` from it and has the tolerance
/// `tol`: within both tolerances.
fn passes(plan: &EdgePlan, off: f64, tol: f64) -> bool {
    match classify(off, plan.tol + tol) {
        Comparison::Less | Comparison::Within => true,
        Comparison::Greater => false,
    }
}

/// An image shared by all Edges at a Vertex. A sliding end follows the moving Face
/// and can trim the Edges on the stationary Faces. Established by [`vertex_points`].
#[derive(Clone, Copy)]
struct VertexImage {
    point: Vec3,
    tolerance: f64,
    slides: bool,
}

/// The corners of the faces of a skin at a vertex with the points they end at, found before any new edge.
struct VertexPoints<'w> {
    /// The common image of the Vertex and its tolerance, where every new Edge runs
    /// through it and no corner needs a Point of its own.
    image: Option<VertexImage>,
    /// The corners, in the order of [`corners_at`].
    corners: Vec<Corner<'w>>,
    /// The faces around the vertex as its split reads them: a fan or an annulus; none where they are neither.
    around: Option<split::Around<'w>>,
    /// Per corner the point it ends at ([`corner_point`]); none where it has none.
    points: Vec<Option<CornerPoint>>,
    /// Where the corners end at different points around a closed fan, or one of them has no point, and around an
    /// annulus: the points three of its faces meet in ([`split::triples`]).
    triples: split::Triples,
    /// The pairs of faces at the vertex that are one face of the image ([`Moving::is_one_with`]), the lower ID first.
    ones: BTreeSet<(FaceId, FaceId)>,
}

impl VertexPoints<'_> {
    /// At a failed open fan, a free rim can already have passed its far end. One corner
    /// fixes the near parameter on the rim image and the common image at the other Vertex
    /// keeps the original parameter. A missing meeting at another corner does not affect
    /// that interval. Report the lowest Edge ID among such collapses.
    ///
    /// # Cost
    /// A pass over the incident Lanes with map lookups and one Curve evaluation per candidate.
    fn collapsed_rim(
        &self,
        world: &World,
        tol: f64,
        gaps: &Gaps,
        steps: &BTreeSet<EdgeId>,
        edges: &BTreeMap<Image, &EdgePlan>,
        nodes: &BTreeMap<VertexId, &VertexPoints<'_>>,
    ) -> Option<EdgeId> {
        if !matches!(self.around, Some(split::Around::Fan(_, false))) {
            return None;
        }
        let mut collapsed = None;
        for (corner, point) in self.corners.iter().zip(&self.points) {
            let Some(point) = point else { continue };
            for (i, (image, end)) in corner.ends(steps, gaps).into_iter().enumerate() {
                let plan = edges[&image];
                if plan.lanes.len() != 1 || plan.span.is_some() || steps.contains(&image.edge()) {
                    continue;
                }
                let Some(far) = gaps.ends(world.edge(image.edge()))[1 - end] else {
                    continue;
                };
                if nodes[&gaps.node_of(far.id())].image.is_none() {
                    continue;
                }
                let Some((t, off)) = at_point(plan, end, point.position, point.at[i]) else {
                    continue;
                };
                let mut ends = plan.at;
                ends[end] = t;
                if passes(plan, off, tol) && plan.ordered_range((ends[0], ends[1])).is_none() {
                    collapsed = Some(collapsed.map_or(image.edge(), |id: EdgeId| id.min(image.edge())));
                }
            }
        }
        collapsed
    }

    /// The point the corner whose lane `into` arrives at the vertex ends at.
    fn of_corner(&self, into: LaneId) -> Option<&CornerPoint> {
        let at = self.corners.iter().position(|corner| corner.into.id() == into)?;
        self.points[at].as_ref()
    }
}

/// Per corner of `corners` the image of the vertex its lane that arrives ends at under the image of its face (`moving`,
/// by `index`), and how far that image moves the vertex.
///
/// # Preconditions
/// Every corner lies at a node: its lane that arrives ends at a vertex.
///
/// # Cost
/// Per corner an evaluation of its curve in the parameter plane and the displacement of its face there.
fn corner_images(corners: &[Corner<'_>], index: &BTreeMap<FaceId, usize>, moving: &[Moving]) -> Vec<(Vec3, f64)> {
    corners
        .iter()
        .map(|corner| {
            let edge = corner.into.edge();
            let t = [edge.t0(), edge.t1()][own_end(corner.into, true)];
            let at = corner
                .into
                .end_vertex()
                .expect("a corner at a node has a lane that ends at a vertex of the node")
                .point();
            let uv = corner.into.pcurve().eval(t);
            let face = &moving[index[&corner.face]];
            (at + face.displacement(uv), face.moves(uv))
        })
        .collect()
}

/// The common image of a group of corners where no gap draws several vertices together and the images under the
/// faces of the group ([`corner_images`]) agree within the linear resolution. The result is the
/// image under the first. None otherwise.
///
/// # Preconditions
/// `images` gives the images of a nonempty group.
///
/// # Cost
/// O(corners).
fn one_image(node: &Node<'_>, mut images: impl Iterator<Item = Vec3>) -> Option<Vec3> {
    let first = images.next().expect("a group of corners has at least one image");
    (!node.is_drawn() && images.all(|image| image.coincides(first, LINEAR_RESOLUTION))).then_some(first)
}

/// The points of the new vertex of `node` ([`VertexPoints`]), from the old geometry alone: the image of a vertex where
/// the images under its Faces agree within the linear resolution or share a free crease end
/// ([`one_image`], [`free_crease_end`]); otherwise,
/// and at a node of several vertices, per corner of a face the point it ends at ([`corner_point`], with the points of
/// what is known of the edges, `known`). Where the corners end at different points around a closed fan without
/// a step, or one of them has no point, also the points every three faces of the fan meet in; around an annulus
/// without a step the points where the edge at each corner of a cycle meets each face of the other cycle
/// ([`split::triples`]). At a node of several vertices a point sought around the node counts only within the reach of
/// each of its faces: the image of the box of the face in the parameter plane of its base surface with the feet of the
/// vertices of the node on it, and the room of the longest distance around the node beside it. A point of an annulus
/// is where an edge grows to from its end along its curve, the nearest place it meets the face, and needs no reach.
///
/// # Cost
/// Per corner the image of the vertex; where they differ one point problem per corner, and for a closed fan that may
/// split one per triple of its faces.
fn vertex_points<'w>(
    node: &Node<'w>,
    gaps: &Gaps,
    index: &BTreeMap<FaceId, usize>,
    moving: &[Moving],
    known: KnownEdges<'_>,
) -> VertexPoints<'w> {
    let KnownEdges { kinds, places, .. } = known;
    let corners = corners_at(node, index, gaps);
    let images = corner_images(&corners, index, moving);
    let reach = images.iter().fold(0.0, |most, (_, moves)| lever(most, *moves));
    let common = one_image(node, images.iter().map(|&(point, _)| point)).map(|p| (p, node.tolerance()));
    let free = || {
        let (id, point) = free_crease_end(node, &corners, &images, index, moving)?;
        (kinds.get(&id) == Some(&EdgeKind::Image)).then_some(point)
    };
    // At a sliding contact all moving Faces must take the Vertex to one place.
    // The stationary Edges there must still pass through it within tolerance.
    let sliding = || {
        let at_slide = corners.iter().any(|c| {
            [c.into, c.out]
                .iter()
                .any(|l| matches!(kinds.get(&l.edge().id()),Some(EdgeKind::Slide(id)) if l.id()==*id))
        });
        if !at_slide {
            return None;
        }
        let moved = corners
            .iter()
            .zip(&images)
            .filter_map(|(c, &(p, _))| (!moving[index[&c.face]].identity).then_some(p));
        one_image(node, moved).map(|point| VertexImage {
            point,
            tolerance: node.tolerance(),
            slides: true,
        })
    };
    if let Some(image) = common
        .or_else(free)
        .map(|(point, tolerance)| VertexImage {
            point,
            tolerance,
            slides: false,
        })
        .or_else(sliding)
    {
        return VertexPoints {
            image: Some(image),
            points: corners.iter().map(|_| None).collect(),
            corners,
            around: None,
            triples: split::Triples::new(),
            ones: BTreeSet::new(),
        };
    }
    // Around a gap a face reaches over itself and the gap beside it, and no further: its box in its parameter plane
    // with the feet of the vertices of the node, and the room of the longest distance around it. The surfaces of
    // faces at the two ends of a long gap may meet far from both; such a point is none of the node.
    let reaches: Vec<(FaceId, &Surface, Box2)> = if node.is_drawn() {
        corners
            .iter()
            .map(|corner| {
                let face = &moving[index[&corner.face]];
                // The two ends of the corner on the face: where its lane that arrives ends and where the one that
                // leaves starts, at the two sides of the gap.
                let end = |lane: LaneRef<'_>, entering: bool| {
                    let edge = lane.edge();
                    lane.pcurve().eval([edge.t0(), edge.t1()][own_end(lane, entering)])
                };
                let ends = [end(corner.into, true), end(corner.out, false)].map(|uv| face.carry.point(uv));
                // The foot of a vertex of the gap is sought from the end of the corner nearer to it.
                let feet = node.vertices().iter().map(|vertex| {
                    let off = |uv: Vec2| face.surface.eval(uv.x, uv.y).dist(vertex.point());
                    let near = match compare_exact(
                        off(ends[1]),
                        off(ends[0]),
                        "distances of the two ends of a corner from a vertex, the nearer of which is taken; a tie \
                         keeps the first",
                    ) {
                        Ordering::Less => ends[1],
                        Ordering::Equal | Ordering::Greater => ends[0],
                    };
                    (vertex.point(), near)
                });
                (corner.face, &face.surface, reach_around(face, feet, reach))
            })
            .collect()
    } else {
        Vec::new()
    };
    let reached = |feet: &[(FaceId, Vec2)]| {
        feet.iter().all(|&(face, uv)| {
            reaches
                .iter()
                .filter(|(of, ..)| *of == face)
                .all(|&(_, surface, held)| surface.region_holds(held, uv))
        })
    };
    let points: Vec<Option<CornerPoint>> = corners
        .iter()
        .map(|corner| corner_point(node, gaps, corner, index, moving, known).filter(|found| reached(&found.feet)))
        .collect();
    let at_step = corners.iter().any(|corner| {
        [corner.into, corner.out]
            .iter()
            .any(|lane| kinds[&gaps.kept_of(lane.edge().id())] == EdgeKind::Step)
    });
    let mut ends = Vec::new();
    for found in points.iter().flatten() {
        place(&mut ends, found.position, node.tolerance());
    }
    let undecided = points.iter().any(Option::is_none);
    let around = split::around(node, index, gaps);
    let annulus = matches!(around, Some(split::Around::Annulus(_)));
    let mut triples = match (&around, (ends.len() > 1 || undecided || annulus) && !at_step) {
        (Some(around), true) => {
            let at = split::Known {
                kinds,
                places,
                corners: &corners,
                points: &points,
            };
            split::triples(node, gaps, index, moving, around, &at)
        }
        _ => split::Triples::new(),
    };
    triples.retain(|key, triple| matches!(key, split::Triangle::AtSide(..)) || reached(triple.feet()));
    if let Some(around) = &around {
        split::placed_on_images(&mut triples, node, gaps, index, moving, kinds, around);
    }
    let faces: BTreeSet<FaceId> = corners.iter().map(|corner| corner.face).collect();
    let ones = faces
        .iter()
        .flat_map(|&a| faces.range(a..).skip(1).map(move |&b| (a, b)))
        .filter(|&(a, b)| moving[index[&a]].is_one_with(&moving[index[&b]]))
        .collect();
    VertexPoints {
        image: None,
        corners,
        around,
        points,
        triples,
        ones,
    }
}

/// The faces, and the edges, at each vertex of a pair that meets ([`met_with`]): three, a closed fan of three faces,
/// each a loop of two sides between the two vertices (the wedge of three lenses where the rim of a column crosses a
/// ball).
const FACES_OF_A_MET_PAIR: usize = 3;

/// The lanes of the loop of each face at a met pair: two, the two sides of a lens between the two vertices.
const SIDES_OF_A_LENS: usize = 2;

/// The rings of a band, each the loop of one face around it: two.
const SIDES_OF_A_BAND: usize = 2;

/// The vertex that met `vertex` and is gone with it, by the rule of [`gap`]: the images of the faces at each have no
/// point near it (`points`, by node: no image, no corner that ends at a point, no point of three faces, [`VertexPoints`]);
/// the two are vertices of no gap and different; every edge at either runs between the two, [`FACES_OF_A_MET_PAIR`] of
/// them, each between two faces of the skin (`index` by their IDs), no step (`kinds`) and no edge of the gaps; the two
/// have the same [`FACES_OF_A_MET_PAIR`] faces, each with a loop of exactly two lanes between them. None otherwise.
///
/// # Cost
/// O(edges and faces at the two vertices · lanes of those faces).
fn met_with(
    vertex: VertexRef<'_>,
    points: &BTreeMap<VertexId, &VertexPoints<'_>>,
    index: &BTreeMap<FaceId, usize>,
    gaps: &Gaps,
    kinds: &BTreeMap<EdgeId, EdgeKind>,
) -> Option<VertexId> {
    let world = vertex.world();
    let no_point = |id: VertexId| {
        !gaps.is_met(id)
            && !gaps.node(world, id).is_drawn()
            && points
                .get(&id)
                .is_some_and(|at| at.image.is_none() && at.points.iter().all(Option::is_none) && at.triples.is_empty())
    };
    if !no_point(vertex.id()) {
        return None;
    }
    let edges: BTreeSet<EdgeId> = vertex.edges().map(|edge| edge.id()).collect();
    let mut other = None;
    for &id in &edges {
        let edge = world.edge(id);
        let (Some(start), Some(end)) = (edge.start(), edge.end()) else {
            return None;
        };
        let far = if start.id() == vertex.id() {
            end.id()
        } else {
            start.id()
        };
        let held = gaps.holds_edge(id) || gaps.kept_of(id) != id || gaps.drawn_into(id).is_some();
        if far == vertex.id()
            || other.is_some_and(|other| other != far)
            || held
            || lanes_in(edge, index).len() != FACES_OF_A_JOIN
            || kinds.get(&id).is_none_or(|&kind| kind == EdgeKind::Step)
        {
            return None;
        }
        other = Some(far);
    }
    let other = world.vertex(other?);
    let faces_of = |at: VertexRef<'_>| at.faces().map(|face| face.id()).collect::<BTreeSet<FaceId>>();
    let faces = faces_of(vertex);
    let between = |face: FaceId| {
        world.face(face).loops().any(|lane_loop| {
            let lanes: Vec<LaneRef<'_>> = lane_loop.lanes().collect();
            lanes.len() == SIDES_OF_A_LENS && lanes.iter().all(|lane| edges.contains(&lane.edge().id()))
        })
    };
    let pair = edges.len() == FACES_OF_A_MET_PAIR
        && other.edges().map(|edge| edge.id()).collect::<BTreeSet<EdgeId>>() == edges
        && faces.len() == FACES_OF_A_MET_PAIR
        && faces_of(other) == faces
        && faces.iter().all(|face| index.contains_key(face) && between(*face))
        && no_point(other.id());
    pair.then(|| other.id())
}

/// The analytic surface of the step face at the step edge `edge` ([`special_surface`]), from its two images in `edges`
/// (`index` the faces of the skin by their IDs) over the parameters of the edge, which the images keep; none where its
/// side is the ruled loft.
///
/// # Preconditions
/// `edge` is a step edge between two faces of the skin, and `edges` holds both its images.
///
/// # Cost
/// That of [`special_surface`].
fn step_side(
    edge: EdgeRef<'_>,
    index: &BTreeMap<FaceId, usize>,
    edges: &BTreeMap<Image, &EdgePlan>,
) -> Option<Surface> {
    let lanes = lanes_in(edge, index);
    let [a, b] = lanes[..] else {
        panic!(
            "a step edge lies between two faces of the skin, got {} lanes",
            lanes.len()
        );
    };
    let plan_of = |lane: LaneRef<'_>| -> &EdgePlan {
        edges
            .get(&Image::Step(edge.id(), lane.face().id()))
            .expect("a step edge has an image on each of its faces")
    };
    let (on_a, on_b) = (plan_of(a), plan_of(b));
    let range = (edge.t0(), edge.t1());
    let images = [on_a, on_b].map(|plan| SideImage::keeping(&plan.curve, range));
    special_surface(
        a,
        range,
        &images,
        floored_tolerance(larger_tolerance(on_a.tol, on_b.tol)),
    )
}

/// A corner of a step face at a vertex on a face beside it ([`step_corner`]): the curve, its range, whether it runs
/// from the second point to the first, and its tolerance.
struct StepCorner {
    curve: Curve,
    range: (f64, f64),
    reversed: bool,
    tol: f64,
}

/// The corner of a step face on its analytic surface `side` between the points `from` and `to`, on the offset `plan`
/// of the face beside it: the piece between them of the branch of the intersection of the two surfaces that crosses the
/// plane halfway between them perpendicular to the chord, through that crossing. It is sought within the box of the
/// two points widened by the chord in space, on the whole surface of the side ([`whole_domain`]), and in the region of
/// the offset of the face. None where the surfaces have no such branch or it misses a point by more than `tol` and
/// its own tolerance.
///
/// # Preconditions
/// `side` is analytic; `from` and `to` lie apart on both surfaces.
///
/// # Cost
/// A projection of one point onto each surface, [`GeometricAlgorithmsSurface::branch_near`] (closed form or traced),
/// two projections onto the branch.
fn step_corner(side: &Surface, plan: &FacePlan, from: Vec3, to: Vec3, tol: f64) -> Option<StepCorner> {
    let chord = to - from;
    let along = chord.normalized()?;
    let middle = from + chord * 0.5;
    let on_side = whole_domain(side);
    let region = SearchRegion {
        uv_a: on_side,
        uv_b: plan.region,
        space: Box3::from_points([from, to]).expanded(chord.length()),
    };
    let guess = BranchGuess {
        point: middle,
        along,
        uv_a: side.project(middle, on_side).0,
        uv_b: plan.surface.project(middle, plan.region).0,
    };
    let found = side.branch_near(&plan.surface, &region, &guess, &[], tol).ok()??;
    let branch = &found.branch;
    let tol = floored_tolerance(larger_tolerance(tol, branch.tolerance()));
    let on_branch = |point: Vec3| {
        let (t, off) = branch.curve.project(point, branch.t0, branch.t1);
        match classify(off, tol) {
            Comparison::Less | Comparison::Within => Some(t),
            Comparison::Greater => None,
        }
    };
    let (t_from, t_to) = (on_branch(from)?, on_branch(to)?);
    let reversed = compare_parameters(t_to, t_from) == Comparison::Less;
    let range = if reversed { (t_to, t_from) } else { (t_from, t_to) };
    // The piece through the crossing: on a branch that closes, the other piece is the rest of its period. A crossing
    // at a point is no piece between them.
    let through = match (
        compare_parameters(range.0, found.at),
        compare_parameters(found.at, range.1),
    ) {
        (Comparison::Less, Comparison::Less) => true,
        (Comparison::Within, _) | (_, Comparison::Within) => return None,
        (Comparison::Less | Comparison::Greater, Comparison::Less | Comparison::Greater) => false,
    };
    let range = match (through, branch.ends, branch.curve.period()) {
        (true, _, _) => range,
        (false, BranchEnds::Closed, Some(period)) => (range.1, range.0 + period),
        (false, _, _) => return None,
    };
    let reversed = reversed != !through;
    Some(StepCorner {
        curve: branch.curve.clone(),
        range,
        reversed,
        tol,
    })
}

/// The new points of `vertex` where a step edge ends at it ([`VertexPlan`]), by the rule of steps: a vertex of the
/// result is where the images of its faces meet. Every corner of a face ends at its point ([`corner_point`], `at`):
/// at a step, where the image of the step on the face meets the other edge of the corner; elsewhere where the images
/// of the faces of its two edges meet. An edge lies where both its faces are, so a new edge whose two corners end at
/// different points ends at the one it reaches first along its new curve towards the vertex; where they end at one
/// point, the edge ends there. A corner without a point and without a step leaves its edges to the corners of their
/// other faces. Where the two edges of a corner of a face end at different points, the corner between them is an edge
/// of that face and of a step face; corners with the same ends are one edge, which every step face at the vertex closes
/// and which has exactly two faces. It lies on both: on the section of the analytic surface of the step face
/// ([`step_side`]) with the offset of the face, between its two points ([`step_corner`]). The line between them is that
/// section where the offset of the face holds it (a face along which the step rises), and the only corner of a step
/// face on the ruled loft, which its line at the end of the edge closes, and of two step faces.
///
/// | Corners of the faces of an edge | Its end |
/// |---|---|
/// | both end at one point | that point |
/// | they end at different points | the one it reaches first, the line to the other an edge of the face whose corner ends there |
/// | one has no point | the point of the other |
///
/// # Errors
/// [`SkinError::VertexSplits`] where a corner with a step has no point, a new edge does not run through the point of
/// a corner of its face, two points of an edge have one parameter on its new curve, or an end of a new edge has no
/// point; [`SkinError::Steps`] with the step whose face does not close: its images end at one point, or its end at the
/// vertex is no edge of exactly two faces, or such an edge has no curve on the offset of its face.
///
/// # Cost
/// Per corner of a face at the vertex the parameters of its point on its two new edges, per new edge at most its curve on
/// a face; per corner of a step whose line the offset of the face does not hold, the analytic surface of the step and
/// the branch of its section with that offset.
fn step_vertex_plan(
    vertex: &Node<'_>,
    at: &VertexPoints<'_>,
    index: &BTreeMap<FaceId, usize>,
    faces: &[(FaceId, FacePlan)],
    edges: &BTreeMap<Image, &EdgePlan>,
    steps: &BTreeSet<EdgeId>,
    gaps: &Gaps,
) -> Result<VertexPlan, SkinError> {
    let splits = SkinError::VertexSplits(vertex.id());
    // A gap at a step is not covered.
    if vertex.is_drawn() {
        return Err(splits);
    }
    let corners = &at.corners;
    /// A point an end of a new edge reaches: where it lies, its parameter on the new curve and its tolerance.
    #[derive(Clone, Copy)]
    struct Reach {
        point: Vec3,
        at: f64,
        tol: f64,
    }
    // Per end of a new edge at the vertex, the points the corners of its faces end at, in the order of the corners.
    let mut reached: BTreeMap<(Image, usize), Vec<Reach>> = BTreeMap::new();
    for (corner, found) in corners.iter().zip(&at.points) {
        let keys = corner.ends(steps, gaps);
        let at_step = steps.contains(&corner.into.edge().id()) || steps.contains(&corner.out.edge().id());
        let Some(found) = found else {
            if at_step {
                return Err(splits);
            }
            continue;
        };
        for (k, key) in keys.into_iter().enumerate() {
            let plan = edges[&key.0];
            let (t, off) = at_point(plan, key.1, found.position, found.at[k]).ok_or(splits)?;
            if !passes(plan, off, vertex.tolerance()) {
                return Err(splits);
            }
            let tol = larger_tolerance(vertex.tolerance(), off);
            reached.entry(key).or_default().push(Reach {
                point: found.position,
                at: t,
                tol,
            });
        }
    }
    // Per end of a new edge: where it ends, its parameter there and the tolerance of that point. Points that coincide
    // within their tolerances are one, the first found; of points apart, the edge ends at the one it reaches first
    // towards the vertex, which its parameter there rises to where the end is its end and the curve runs with the old
    // one, or against it from its start.
    let mut ends: BTreeMap<(Image, usize), Reach> = BTreeMap::new();
    for (key, found) in reached {
        let rising = (key.1 == 1) != edges[&key.0].reversed;
        let mut first = found[0];
        for &other in &found[1..] {
            if other.point.coincides(first.point, first.tol + other.tol) {
                continue;
            }
            match (compare_parameters(other.at, first.at), rising) {
                (Comparison::Within, _) => return Err(splits),
                (Comparison::Less, true) | (Comparison::Greater, false) => first = other,
                (Comparison::Less, false) | (Comparison::Greater, true) => {}
            }
        }
        ends.insert(key, first);
    }
    // Every end of a new edge has its point: an edge none of whose corners has one would have to meet its neighbours
    // somewhere else.
    for corner in corners {
        for key in corner.ends(steps, gaps) {
            if !ends.contains_key(&key) {
                return Err(splits);
            }
        }
    }
    // The points: the ends that coincide within their tolerances are one.
    let mut points: Vec<(Vec3, f64)> = Vec::new();
    let mut on = BTreeMap::new();
    for (&key, end) in &ends {
        let k = place(&mut points, end.point, end.tol);
        on.insert(key, (k, end.at));
    }
    let point_of = |key: (Image, usize)| on[&key].0;
    // The lines between points: the split corners of faces without a step there, and the ends of the step faces.
    // Per line its ends, the faces whose corner it splits (with the lane after which it runs) and the steps it closes.
    struct Line {
        ends: [usize; 2],
        faces: Vec<(FaceId, LaneId)>,
        steps: Vec<EdgeId>,
    }
    let mut lines: Vec<Line> = Vec::new();
    let mut add = |ends: [usize; 2], face: Option<(FaceId, LaneId)>, step: Option<EdgeId>| {
        let same = |e: &[usize; 2]| (e[0] == ends[0] && e[1] == ends[1]) || (e[0] == ends[1] && e[1] == ends[0]);
        let at = match lines.iter().position(|line| same(&line.ends)) {
            Some(at) => at,
            None => {
                lines.push(Line {
                    ends,
                    faces: Vec::new(),
                    steps: Vec::new(),
                });
                lines.len() - 1
            }
        };
        lines[at].faces.extend(face);
        lines[at].steps.extend(step);
    };
    for corner in corners {
        let [a, b] = corner.ends(steps, gaps);
        let (pa, pb) = (point_of(a), point_of(b));
        if pa != pb {
            add([pa, pb], Some((corner.face, corner.into.id())), None);
        }
    }
    // Per step at the vertex the ends of its two images there, one on each face.
    let mut images: BTreeMap<EdgeId, Vec<(Image, usize)>> = BTreeMap::new();
    for corner in corners {
        for (lane, entering) in [(corner.into, true), (corner.out, false)] {
            if steps.contains(&lane.edge().id()) {
                let key = lane_end(lane, entering, steps, gaps);
                let list = images.entry(lane.edge().id()).or_default();
                if !list.contains(&key) {
                    list.push(key);
                }
            }
        }
    }
    for (step, ends) in images {
        let failed = SkinError::Steps(step);
        let [first, second] = ends[..] else {
            return Err(failed);
        };
        let (p, q) = (point_of(first), point_of(second));
        if p == q {
            return Err(failed);
        }
        add([p, q], None, Some(step));
    }
    let mut planned = Vec::with_capacity(lines.len());
    for Line {
        ends,
        faces: on_faces,
        steps: on_steps,
    } in lines
    {
        // A corner of a face split where no step face closes it would leave a hole.
        let failed = on_steps.first().map_or(splits, |&step| SkinError::Steps(step));
        if on_faces.len() + on_steps.len() != 2 || on_steps.is_empty() {
            return Err(failed);
        }
        let (from, to) = (points[ends[0]].0, points[ends[1]].0);
        let (line, length) = line_between(from, to).ok_or(failed)?;
        let tol = floored_tolerance(larger_tolerance(points[ends[0]].1, points[ends[1]].1));
        // The curves of a corner on the offsets of its faces, where it lies on each within `tol`.
        let on_offsets = |curve: &Curve, range: (f64, f64), tol: f64| -> Option<Vec<(FaceId, Hang, PCurve)>> {
            on_faces
                .iter()
                .map(|&(face, lane)| {
                    let (pcurve, off) = on_side(&faces[index[&face]].1.surface, curve, range, false)?;
                    match classify(off, tol) {
                        Comparison::Less | Comparison::Within => Some((face, Hang::After(lane), pcurve)),
                        Comparison::Greater => None,
                    }
                })
                .collect()
        };
        let corner = match on_offsets(&line, (0.0, length), tol) {
            Some(on) => CornerPlan {
                ends,
                curve: line,
                range: (0.0, length),
                faces: on,
                steps: on_steps,
                tol,
            },
            None => {
                let (&[step], &[(face, _)]) = (on_steps.as_slice(), on_faces.as_slice()) else {
                    return Err(failed);
                };
                let edge = corners
                    .iter()
                    .flat_map(|corner| [corner.into, corner.out])
                    .map(|lane| lane.edge())
                    .find(|edge| edge.id() == step)
                    .expect("a step closed at the vertex is an edge of a corner there");
                let side = step_side(edge, index, edges).ok_or(failed)?;
                let section = step_corner(&side, &faces[index[&face]].1, from, to, tol).ok_or(failed)?;
                let tol = floored_tolerance(larger_tolerance(tol, section.tol));
                let on = on_offsets(&section.curve, section.range, tol).ok_or(failed)?;
                CornerPlan {
                    ends: if section.reversed { [ends[1], ends[0]] } else { ends },
                    curve: section.curve,
                    range: section.range,
                    faces: on,
                    steps: on_steps,
                    tol,
                }
            }
        };
        planned.push(corner);
    }
    Ok(VertexPlan {
        points,
        on,
        corners: planned,
    })
}

/// The new place of `vertex` ([`VertexPlan`]) from the points its corners end at (`at`, [`vertex_points`]) and its new
/// edges. Where every face of the skin at it moves by one distance and their images of it agree, its image, through
/// which every new edge runs: an image with the parameter of the old end, a branch at the foot of the image. Where a
/// step edge ends at it, the rule of steps ([`step_vertex_plan`]). Where every corner that has a point ends at one
/// point, that point, through which every new edge of the vertex runs within its tolerance ([`one_point`]), unless
/// the faces around it are an annulus, whose new edges run between its points. Otherwise the vertex splits
/// ([`split_vertex_plan`]).
///
/// # Errors
/// [`SkinError::VertexSplits`] where the vertex has no point and splits by no rule; [`SkinError::EdgeLost`] where the
/// branch of a new edge does not run through the image of the vertex (it ends before it); those of
/// [`step_vertex_plan`].
///
/// # Cost
/// One projection per branch end. An open fan whose ends disagree can also need
/// a Curve intersection at each free end ([`CornerPoint::on_curves`]).
fn vertex_plan(
    vertex: &Node<'_>,
    gaps: &Gaps,
    at: &VertexPoints<'_>,
    index: &BTreeMap<FaceId, usize>,
    faces: &[(FaceId, FacePlan)],
    edges: &BTreeMap<Image, &EdgePlan>,
    steps: &BTreeSet<EdgeId>,
) -> Result<VertexPlan, SkinError> {
    if at.corners.iter().any(|corner| {
        [corner.into, corner.out]
            .iter()
            .any(|lane| steps.contains(&lane.edge().id()))
    }) {
        return step_vertex_plan(vertex, at, index, faces, edges, steps, gaps);
    }
    if let Some(VertexImage {
        point: image,
        tolerance: tol,
        slides,
    }) = at.image
    {
        // Every curve at the vertex is an image, with the parameter of the old one, or a branch, which has to run
        // through the image: there the foot of the image, within the tolerances of both.
        let mut on = BTreeMap::new();
        for corner in &at.corners {
            for key in corner.ends(steps, gaps) {
                if on.contains_key(&key) {
                    continue;
                }
                let plan = edges[&key.0];
                let t = match plan.span {
                    None if slides && !plan.curve.eval(plan.at[key.1]).coincides(image, tol + plan.tol) => {
                        let (t, off) = plan.curve.project(image, plan.at[0], plan.at[1]);
                        if !passes(plan, off, tol) {
                            return Err(SkinError::EdgeLost(key.0.edge()));
                        }
                        t
                    }
                    None => plan.at[key.1],
                    Some(_) => {
                        let lost = SkinError::EdgeLost(key.0.edge());
                        let (t, off) = at_point(plan, key.1, image, None).ok_or(lost)?;
                        if !passes(plan, off, vertex.tolerance()) {
                            return Err(lost);
                        }
                        t
                    }
                };
                on.insert(key, (0, t));
            }
        }
        return Ok(VertexPlan {
            points: vec![(image, tol)],
            on,
            corners: Vec::new(),
        });
    }
    // Around an annulus the new edges run between the points of its two cycles.
    if !matches!(at.around, Some(split::Around::Annulus(_))) {
        let single = |refine| one_point(at, edges, steps, gaps, vertex.tolerance(), refine);
        if let Some(plan) = single(false) {
            return Ok(plan);
        }
        // At the free ends of a fan the surfaces may pass within tolerance well before the
        // images of the rim reach the actual branch. Intersect the curves themselves there.
        if matches!(at.around, Some(split::Around::Fan(_, false)))
            && let Some(plan) = single(true)
        {
            return Ok(plan);
        }
    }
    split_vertex_plan(vertex, gaps, at, index, faces, edges)
}

impl CornerPoint {
    /// The meeting on the new curves at a free rim that reaches a sharp join. The search
    /// spans the rim and the extension up to the point found on the other surface. Among
    /// meetings take the one nearest to that point on the rim and its foot on the branch.
    /// No meeting if the curves stay apart. Other corners keep their position.
    ///
    /// # Cost
    /// One projection per free end and a Curve intersection only if the
    /// branch misses that end.
    fn on_curves(&self, pair: [&EdgePlan; 2]) -> Option<(Vec3, [Option<f64>; 2])> {
        let kept = match self.at {
            [Some(_), None] => 0,
            [None, Some(_)] => 1,
            _ => return Some((self.position, self.at)),
        };
        let rim = pair[kept];
        if rim.lanes.len() != 1 {
            return Some((self.position, self.at));
        }
        let join = pair[1 - kept];
        let (lo, hi) = join.span?;
        let (foot, off) = join.curve.project(self.position, lo, hi);
        if passes(join, off, rim.tol) {
            return Some((self.position, self.at));
        }
        let t = self.at[kept]?;
        rim.curve.domain(t, t).range?;
        let range = Range::hull([rim.at[0], rim.at[1], t])?;
        let range = rim.curve.domain(range.lo(), range.hi()).range?;
        let (at, _, _) = rim
            .curve
            .meeting_near(
                (range.lo(), range.hi()),
                &join.curve,
                (lo, hi),
                rim.tol + join.tol,
                (t, foot),
            )
            .ok()??;
        let mut places = self.at;
        places[kept] = Some(at);
        Some((rim.curve.eval(at), places))
    }
}

/// The plan where the corners agree on one point within their tolerance and every new
/// edge runs through it. With `refine`, locate free ends on the actual intersection curves.
/// Each image retains its parameter from the corner that found it. Each branch uses
/// the foot of the common point.
///
/// # Cost
/// One projection per branch end, plus [`CornerPoint::on_curves`] when refining.
fn one_point(
    at: &VertexPoints<'_>,
    edges: &BTreeMap<Image, &EdgePlan>,
    steps: &BTreeSet<EdgeId>,
    gaps: &Gaps,
    tol: f64,
    refine: bool,
) -> Option<VertexPlan> {
    let mut known: BTreeMap<(Image, usize), f64> = BTreeMap::new();
    // When the two Faces of a vanished lens already meet beyond a corner,
    // the corner divides two intervals of the same intersection. The Face of least
    // ID supplies the station. Both Curves must contain it, as checked below.
    let seam = match &at.corners[..] {
        [a, b]
            if at
                .points
                .iter()
                .all(|p| p.as_ref().is_some_and(|p| p.at.iter().all(Option::is_none)))
                && a.ends(steps, gaps)
                    .iter()
                    .any(|(i, _)| gaps.drawn_into(i.edge()).is_some())
                && a.ends(steps, gaps)
                    .iter()
                    .all(|key| b.ends(steps, gaps).contains(key) && edges[&key.0].span.is_some()) =>
        {
            Some(a.face.min(b.face))
        }
        _ => None,
    };
    let mut common = None;
    for (corner, found) in at.corners.iter().zip(&at.points) {
        if seam.is_some_and(|face| face != corner.face) {
            continue;
        }
        let Some(found) = found else { continue };
        let ends = corner.ends(steps, gaps);
        let (position, parameters) = if refine {
            found.on_curves(ends.map(|key| edges[&key.0]))?
        } else {
            (found.position, found.at)
        };
        if !position.coincides(*common.get_or_insert(position), tol + tol) {
            return None;
        }
        for (key, parameter) in ends.into_iter().zip(parameters) {
            if let Some(t) = parameter {
                known.entry(key).or_insert(t);
            }
        }
    }
    let point = common?;
    let mut tol = tol;
    let mut on = BTreeMap::new();
    for corner in &at.corners {
        for key in corner.ends(steps, gaps) {
            if on.contains_key(&key) {
                continue;
            }
            let plan = edges[&key.0];
            let (t, off) = at_point(plan, key.1, point, known.get(&key).copied())?;
            if !passes(plan, off, tol) {
                return None;
            }
            tol = larger_tolerance(tol, off);
            on.insert(key, (0, t));
        }
    }
    Some(VertexPlan {
        points: vec![(point, tol)],
        on,
        corners: Vec::new(),
    })
}

/// The other direction.
fn opposite(direction: Direction) -> Direction {
    match direction {
        Direction::Along => Direction::Against,
        Direction::Against => Direction::Along,
    }
}

/// The step face at the step edge `edge` ([`StepPlan`]) with the images `images` (each with its plan and its range):
/// the ruled side between the images of the edge on the images of its two faces ([`ruled_side`]), bounded by the two images and
/// by the corners that close it at the vertices of the edge ([`step_vertex_plan`]). Each image runs in it against the
/// lane of the image in its face, and the face lies left of its lanes, which tells its facing.
///
/// # Errors
/// [`SkinError::Steps`] where no ruled side holds the images and the corners; [`SkinError::SideLeans`] where the ruled
/// side leans.
///
/// # Cost
/// That of [`ruled_side`].
fn step_plan(
    edge: EdgeRef<'_>,
    index: &BTreeMap<FaceId, usize>,
    images: &[(Image, &EdgePlan, (f64, f64))],
    vertices: &BTreeMap<VertexId, &VertexPlan>,
) -> Result<StepPlan, SkinError> {
    let failed = SkinError::Steps(edge.id());
    let lanes = lanes_in(edge, index);
    let (&[a, b], &[image_a, image_b]) = (lanes.as_slice(), images) else {
        return Err(failed);
    };
    let image_on = |lane: LaneRef<'_>| -> Result<(Image, &EdgePlan, (f64, f64)), SkinError> {
        [image_a, image_b]
            .into_iter()
            .find(|(image, _, _)| *image == Image::Step(edge.id(), lane.face().id()))
            .ok_or(failed)
    };
    let (on_a, on_b) = (image_on(a)?, image_on(b)?);
    // The images run in the step against their lanes in the faces: the image on a from the vertex it ends at in a.
    let (dir_a, dir_b) = (opposite(a.direction()), opposite(b.direction()));
    // The end of the edge at which the image on a ends, as it runs in the step.
    let end_a = match dir_a {
        Direction::Along => 1,
        Direction::Against => 0,
    };
    let vertex_at = |end: usize| if end == 1 { edge.end() } else { edge.start() };
    // The corner that closes the step at the end `end` of the edge: the vertex, its place there, and its direction in
    // the step, which leaves the end of the image that arrives there.
    let corner_at =
        |end: usize, arriving: (Image, &EdgePlan, (f64, f64))| -> Result<(VertexId, usize, Direction), SkinError> {
            let vertex = vertex_at(end).ok_or(failed)?;
            let plan = vertices[&vertex.id()];
            let k = plan
                .corners
                .iter()
                .position(|c| c.steps.contains(&edge.id()))
                .ok_or(failed)?;
            let from = plan.on[&(arriving.0, end)].0;
            let direction = if plan.corners[k].ends[0] == from {
                Direction::Along
            } else {
                Direction::Against
            };
            Ok((vertex.id(), k, direction))
        };
    let ring = edge.is_ring();
    let corners = if ring {
        Vec::new()
    } else {
        // At the end of the image on a, then at the other end, where the image on b arrives.
        vec![corner_at(end_a, on_a)?, corner_at(1 - end_a, on_b)?]
    };
    // The first corner closes the step where the image on a (the first image) arrives, the second where that on b
    // does; a corner runs along its direction in the step from the image that arrives at it.
    let closing: Vec<SideClosing<'_>> = corners
        .iter()
        .zip([(end_a, 0), (1 - end_a, 1)])
        .map(|(&(vertex, k, direction), (end, arriving))| {
            let corner = &vertices[&vertex].corners[k];
            SideClosing {
                curve: &corner.curve,
                range: corner.range,
                end: if end == 0 { SideEnd::Start } else { SideEnd::End },
                from: match direction {
                    Direction::Along => arriving,
                    Direction::Against => 1 - arriving,
                },
            }
        })
        .collect();
    let tol = floored_tolerance(larger_tolerance(on_a.1.tol, on_b.1.tol));
    let (curve_a, range_a) = (&on_a.1.curve, on_a.2);
    // The step spans the edge where both images do: they keep the parameter of the edge.
    let along = (
        larger_exact(
            on_a.2.0,
            on_b.2.0,
            "parameters of images of one edge, which share its parameter",
        ),
        smaller_exact(
            on_a.2.1,
            on_b.2.1,
            "parameters of images of one edge, which share its parameter",
        ),
    );
    // At the middle of what the step spans: the way from the image on a to that on b.
    let middle = (along.0 + along.1) / 2.0;
    let towards = on_b.1.curve.eval(middle) - on_a.1.curve.eval(middle);
    // The face lies left of its lanes: from the image on a towards that on b.
    let facing = |surface: &Surface, uv: Vec2| {
        let middle = (range_a.0 + range_a.1) / 2.0;
        let tangent = curve_a.derivatives(middle, 1).at(1);
        let tangent = match dir_a {
            Direction::Along => tangent,
            Direction::Against => -tangent,
        };
        match compare_exact(
            surface.normal(uv.x, uv.y).cross(tangent).dot(towards),
            0.0,
            "the direction into a step face from one image against the other image, which lies to one side of it",
        ) {
            Ordering::Greater => Some(Facing::Outward),
            Ordering::Less => Some(Facing::Inward),
            Ordering::Equal => None,
        }
    };
    let images = [
        SideImage::keeping(curve_a, range_a),
        SideImage::keeping(&on_b.1.curve, on_b.2),
    ];
    let side = ruled_side(a, along, &images, &closing, tol, facing).map_err(|miss| match miss {
        SideMiss::Leans => SkinError::SideLeans(edge.id()),
        SideMiss::Closing(_) | SideMiss::Facing => failed,
    })?;
    let mut pcurves = side.images.into_iter();
    let (pcurve_a, pcurve_b) = (pcurves.next().ok_or(failed)?, pcurves.next().ok_or(failed)?);
    let loops = if ring {
        vec![
            vec![(StepEdge::Image(on_a.0), dir_a, pcurve_a)],
            vec![(StepEdge::Image(on_b.0), dir_b, pcurve_b)],
        ]
    } else {
        let mut across = side.closing.into_iter();
        let (first, second) = (corners[0], corners[1]);
        vec![vec![
            (StepEdge::Image(on_a.0), dir_a, pcurve_a),
            (
                StepEdge::Corner(first.0, first.1),
                first.2,
                across.next().ok_or(failed)?,
            ),
            (StepEdge::Image(on_b.0), dir_b, pcurve_b),
            (
                StepEdge::Corner(second.0, second.1),
                second.2,
                across.next().ok_or(failed)?,
            ),
        ]]
    };
    Ok(StepPlan {
        edge: edge.id(),
        surface: side.surface,
        facing: side.facing,
        loops,
        deviation: side.deviation,
    })
}

/// The plan of the skin of `faces`, each under its image in `images` (same index, [`FaceImage`]), read from the world
/// without changing it ([`crate::OperationsWorld::offset_faces`] and [`crate::OperationsWorld::offset_solid`] name the
/// rule and the failures). Each edge is decided by the images of its places ([`edge_kinds`]), each vertex by its images
/// ([`vertex_points`]). In the order of the dimension, each step from what the one before it found:
///
/// 1. **Points.** Per sharp edge the points of its new curve beside its places ([`beside`]; for the edge a face of two
///    edges that vanishes draws its edges into, beside the places of each edge, [`drawn_beside`]), per vertex the
///    points its corners end at ([`vertex_points`]): each a point at given distances from the base surfaces of the
///    faces, found from the old point, with no offset as a surface.
/// 2. **Faces.** The offset of the base surface of every face over the image of the box of the face and those points
///    ([`Needed`], [`face_plan`]).
/// 3. **Edges.** Images, and per sharp edge the branch of the two offsets through its points ([`edge_plan`]).
/// 4. **Vertices.** The points with the parameters of the new edges at them, and the edges between the points of a
///    vertex that splits ([`vertex_plan`]); then the range of every edge between its vertices ([`new_range`]) and the
///    step faces ([`step_plan`]).
///
/// Before the first step the faces whose base surface is turned inside out everywhere by their distance are taken out
/// as gaps ([`gap`]), and the faces at rest that a moved plane sweeps over ([`swept_faces`]); where an edge collapses
/// in step 4, the faces of it that keep no region are, or the edge alone where each keeps one
/// ([`Gaps::with_collapsed`]), and once the plan is
/// made, the faces whose loops have passed each other ([`loop_sides`]). A band between two rings whose faces across
/// do not meet where it was ([`images_meet`]) is parted: each ring closes on its face ([`Gaps::parted`]). The plan
/// is then made again around the gaps, until it holds or fails. A plan that fails at the node of a gap, or at the edge
/// a face of two edges draws its edges into, fails with what showed the gap. Where every face vanishes, the plan holds
/// no face ([`Plan::nothing_left`]).
///
/// # Preconditions
/// At least one face, each named once; as many images as faces. Where all are the identity, the plan is a copy of the
/// faces.
///
/// # Cost
/// Per place of a sharp edge and per corner at a vertex one point problem, per face one offset of its surface, per
/// sharp edge the tracing of one branch of two offsets, per end of an edge a projection onto its new curve, per band
/// between two rings one intersection of the images of its faces across; all of it once more per round in which a
/// face is found to vanish or a band to part.
pub(crate) fn planned(world: &World, faces: &[FaceId], images: &[FaceImage]) -> Result<Plan, SkinError> {
    Trace::span(Span::SkinPlan, Module::Operations, || {
        assert!(!faces.is_empty(), "a skin is the image of at least one face");
        assert!(
            faces.iter().enumerate().all(|(k, face)| !faces[..k].contains(face)),
            "the faces of a skin are named once each"
        );
        assert!(
            images.len() == faces.len(),
            "a skin has an image per face, got {} for {} faces",
            images.len(),
            faces.len()
        );
        let all: BTreeMap<FaceId, usize> = faces.iter().enumerate().map(|(k, &f)| (f, k)).collect();
        let mut gaps = Gaps::default();
        let moving: Vec<Moving> = faces
            .iter()
            .zip(images)
            .map(|(&face, image)| Moving::of(world.face(face), image))
            .collect();
        let inverted: Vec<FaceId> = faces
            .iter()
            .zip(&moving)
            .filter(|(_, moving)| moving.surface.inverted_by(moving.signed))
            .map(|(&face, _)| face)
            .collect();
        for &face in &inverted {
            if let Some(with) = gaps.with(world, &all, face, SkinError::SurfaceEnds(face), &inverted) {
                gaps = with;
            }
        }
        let swept = swept_faces(world, faces, &moving, &all);
        let together: Vec<FaceId> = swept.iter().map(|&(face, _)| face).collect();
        for &(face, edge) in &swept {
            if let Some(with) = gaps.with(world, &all, face, SkinError::Collapses(edge), &together) {
                gaps = with;
            }
        }
        loop {
            let (kept, at): (Vec<FaceId>, Vec<FaceImage>) = faces
                .iter()
                .zip(images)
                .filter(|(face, _)| !gaps.holds_face(**face))
                .map(|(&face, image)| (face, image.clone()))
                .unzip();
            if kept.is_empty() {
                return Ok(Plan::nothing(gaps));
            }
            // A face that keeps no region is told by its own loops only where it is the whole face of its image: not
            // where a piece of the same image stays.
            let image_of = |face: FaceId| &images[all[&face]];
            if let Some((_, _, why)) = gaps
                .pieces(world, &kept)
                .find(|&(gone, stays, _)| image_of(gone).is_same_as(image_of(stays)))
            {
                return Err(why);
            }
            match planned_around(world, &kept, &at, &gaps.closed_together(world)?) {
                Ok(plan) => return Ok(plan),
                Err(Stop::Fails(error)) => return Err(error),
                Err(Stop::Parted(band)) => {
                    let why = gaps.why(band).expect("a band that parts is a gap");
                    gaps = gaps.parted(world, &all, band).ok_or(why)?;
                }
                Err(Stop::Drawn(edge, why)) => match gaps.with_drawn(world, edge) {
                    Some(with) => gaps = with,
                    None => return Err(why),
                },
                Err(Stop::Collapsed(edge, why)) => match gaps.with_collapsed(world, edge, why) {
                    Some(with) => gaps = with,
                    None => return Err(why),
                },
                Err(Stop::Met(vertex, other)) => gaps = gaps.with_met(vertex, other),
                Err(Stop::Banded(node)) => {
                    let why = gaps.cause(world, node).expect("an annulus is a gap");
                    gaps = gaps.banded(world, &all, node).ok_or(why)?;
                }
                Err(Stop::Cut(edges)) => gaps = gaps.with_cut(&edges),
                Err(Stop::Gone(gone, dropped, why)) => {
                    let mut grown = !dropped.is_empty();
                    gaps = gaps.with_dropped(world, &dropped);
                    for &face in &gone {
                        if let Some(with) = gaps.with(world, &all, face, why, &gone) {
                            gaps = with;
                            grown = true;
                        }
                    }
                    if !grown {
                        return Err(why);
                    }
                }
            }
        }
    })
}

/// Why the faces of a body have no patch at distance 0 around faces deleted from it ([`patched`]).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Unpatched {
    /// The deleted face cannot be a gap ([`Gaps`]): it is neither a disk, of one loop whose edges have two vertices
    /// and a second face in the body each, nor a face of two edges with a different face across each (a band between
    /// two rings, a lens).
    NoGap(FaceId),
    /// The plan fails: at the node of a gap with [`SkinError::Unclosed`] of a face of it, elsewhere with the failure.
    Fails(SkinError),
}

/// The plan of the faces `faces` of a body at distance 0 around the faces `gone`, deleted from it: every face stays
/// on its surface, every edge on its curve, and the faces around each gap that the deleted faces leave grow on their
/// surfaces and their edges at it along their curves until they meet, in one point or in the points every three of
/// them meet in with new edges between them ([`split`]). The patch of a body by the rule of its gaps ([`gap`]); the
/// cause of every gap is [`SkinError::Unclosed`] of its face.
///
/// # Preconditions
/// `faces` and `gone` are disjoint, each face named once, and together all faces of one body; `gone` is not empty.
///
/// # Errors
/// [`Unpatched::NoGap`] where a face of `gone` cannot be a gap; [`Unpatched::Fails`] where the plan fails.
///
/// # Cost
/// That of [`planned`] at distance 0, where every edge and vertex away from the gaps is its own image: per face and
/// edge O(1) besides the corners at the nodes, their points of three faces and the branches between them.
pub(crate) fn patched(world: &World, faces: &[FaceId], gone: &[FaceId]) -> Result<Plan, Unpatched> {
    assert!(!gone.is_empty(), "a patch closes the gap of at least one deleted face");
    let all: BTreeMap<FaceId, usize> = faces.iter().chain(gone).enumerate().map(|(k, &f)| (f, k)).collect();
    assert!(
        all.len() == faces.len() + gone.len(),
        "the faces of a patch and those it closes are named once each"
    );
    let mut gaps = Gaps::default();
    for &face in gone {
        gaps = gaps
            .with(world, &all, face, SkinError::Unclosed(face), &[])
            .ok_or(Unpatched::NoGap(face))?;
    }
    loop {
        // A face whose ring closed on it may have vanished in turn.
        let kept: Vec<FaceId> = faces.iter().copied().filter(|&face| !gaps.holds_face(face)).collect();
        if kept.is_empty() {
            return Err(Unpatched::Fails(SkinError::Unclosed(gone[0])));
        }
        let together = gaps.closed_together(world).map_err(Unpatched::Fails)?;
        match planned_around(world, &kept, &vec![FaceImage::identity(); kept.len()], &together) {
            Ok(plan) => return Ok(plan),
            Err(Stop::Parted(band)) => {
                let why = gaps.why(band).expect("a band that parts is a gap");
                gaps = gaps.parted(world, &all, band).ok_or(Unpatched::Fails(why))?;
            }
            Err(Stop::Fails(error) | Stop::Gone(_, _, error) | Stop::Drawn(_, error) | Stop::Collapsed(_, error)) => {
                return Err(Unpatched::Fails(error));
            }
            // At distance 0 every vertex is its own image, a point near it: no two meet.
            Err(Stop::Met(vertex, _)) => return Err(Unpatched::Fails(SkinError::VertexSplits(vertex))),
            Err(Stop::Banded(node)) => {
                let why = gaps.cause(world, node).expect("an annulus is a gap");
                gaps = gaps.banded(world, &all, node).ok_or(Unpatched::Fails(why))?;
            }
            Err(Stop::Cut(edges)) => gaps = gaps.with_cut(&edges),
        }
    }
}

/// Why a plan around gaps stops ([`planned_around`]).
enum Stop {
    /// It fails, with this failure.
    Fails(SkinError),
    /// An edge collapses, or the loops of a face pass each other (the failure), and these faces keep no region: they
    /// are gaps of the next plan. With them the rings of met pairs that bound no face of the plan, which leave it
    /// ([`Gaps::with_dropped`]).
    Gone(Vec<FaceId>, Vec<EdgeId>, SkinError),
    /// These two vertices have met and are gone ([`met_with`]): the edges between them close to rings in the next plan
    /// ([`Gaps::with_met`]).
    Met(VertexId, VertexId),
    /// The faces across the rings of this band, a gap, do not meet where it was ([`images_meet`]): its rings
    /// close on them in the next plan ([`Gaps::parted`]).
    Parted(FaceId),
    /// This edge collapses (the failure) at a vertex that carries no shape: it is drawn to a point in the next plan
    /// ([`Gaps::with_drawn`]).
    Drawn(EdgeId, SkinError),
    /// This edge collapses between two corners (the failure; at the node of a gap, what showed the gap), and each of
    /// its faces keeps a region: it is drawn to a
    /// point in the next plan, where the faces around its two vertices are one fan ([`Gaps::with_collapsed`]).
    Collapsed(EdgeId, SkinError),
    /// The gap at this node is an annulus no face around which has a corner, two faces each with a loop wholly on it:
    /// the band between two rings, drawn together to one ring edge in the next plan ([`Gaps::banded`]).
    Banded(VertexId),
    /// The plans of the images of these creases do not hold them ([`crease_kind`]): their offsets are intersected in
    /// the next plan ([`Gaps::with_cut`]).
    Cut(BTreeSet<EdgeId>),
}

/// The plan of the skin of `faces` under `images` around `gaps` ([`planned`]): the faces that vanish are none of
/// `faces`; the edges of a disk are left out of the loops of the faces around it, and the vertices it draws together
/// are one node each; the two edges of a face of two edges are one sharp edge between the faces across them, the edge
/// of the lower ID.
///
/// # Preconditions
/// At least one face, none of them one of the gaps, and the gaps are those of faces beside them.
///
/// # Errors
/// [`Stop::Fails`] with the failure of the plan: at the node of a gap, at the edge of a face of two edges, and where a
/// gap is no disk, the failure that showed the gap; where the loops of a face cross, [`SkinError::LoopsPass`].
/// [`Stop::Gone`] where an edge collapses and a face of it keeps no region, or the loops of a face have passed each
/// other: those faces are gaps of the next plan, before a face whose loops cross fails, since every face is judged
/// again on it; with them the rings of met pairs that bound neither of their faces ([`loop_sides`]).
/// [`Stop::Drawn`] where an edge collapses at a vertex that carries no shape, and [`Stop::Collapsed`] where one
/// collapses between two corners and each of its faces keeps a region. [`Stop::Parted`]
/// where the faces across the rings of a band do not meet where it was ([`images_meet`]); where that is not known,
/// [`Stop::Fails`] with what showed the band. [`Stop::Met`] where two vertices have met and are gone ([`met_with`]),
/// before any new edge; where a ring of a met pair is dropped by one face and kept by the other, [`Stop::Fails`] with
/// what showed the pair. [`Stop::Banded`] where the faces around a node have no corner and two of them each a loop
/// wholly on the gap; where a face has such a loop at a node where no face has a corner otherwise, [`Stop::Fails`]
/// with what showed the first gap. [`Stop::Cut`] with every crease whose image is not planned within what a plan may
/// hold ([`storable`]), or whose curve on a face is not found, where no other edge fails.
fn planned_around(world: &World, faces: &[FaceId], images: &[FaceImage], gaps: &Gaps) -> Result<Plan, Stop> {
    // A failure at the node `node` of a gap is the failure that showed the gap.
    let at_node = |node: VertexId, error: SkinError| gaps.cause(world, node).unwrap_or(error);
    {
        let index: BTreeMap<FaceId, usize> = faces.iter().enumerate().map(|(k, &f)| (f, k)).collect();
        // The edges and the nodes in the order they first occur in the loops of the faces.
        let mut edge_ids: Vec<EdgeId> = Vec::new();
        let mut vertex_ids: Vec<VertexId> = Vec::new();
        // The edges outside the gaps that join two vertices of one node, and the edges that are the one edge of a loop
        // outside the gaps.
        let mut closing: Vec<(EdgeId, VertexId)> = Vec::new();
        let mut alone: BTreeSet<EdgeId> = BTreeSet::new();
        // The loops all of whose lanes lie on edges of the gaps, each by its face and its node.
        let mut inner: Vec<(FaceId, Option<VertexId>)> = Vec::new();
        for &face in faces {
            for lane_loop in gaps.loops_of(world.face(face)) {
                // A loop of a ring that closes on the face is gone: the face covers the side beyond it.
                if lane_loop.iter().all(|lane| gaps.closes(lane.edge().id())) {
                    continue;
                }
                let mut kept: Vec<EdgeId> = Vec::new();
                for &lane in &lane_loop {
                    if gaps.holds_edge(lane.edge().id()) {
                        continue;
                    }
                    // The other edge of a face of two edges that vanishes is drawn into the one of the lower ID.
                    let edge = world.edge(gaps.kept_of(lane.edge().id()));
                    kept.push(edge.id());
                    if !edge_ids.contains(&edge.id()) {
                        edge_ids.push(edge.id());
                        let nodes: Vec<VertexId> = gaps
                            .ends(edge)
                            .into_iter()
                            .flatten()
                            .map(|vertex| gaps.node_of(vertex.id()))
                            .collect();
                        if let (Some(start), Some(end), [a, b]) = (edge.start(), edge.end(), nodes.as_slice())
                            && a == b
                            && start.id() != end.id()
                        {
                            closing.push((edge.id(), *a));
                        }
                        for node in nodes {
                            if !vertex_ids.contains(&node) {
                                vertex_ids.push(node);
                            }
                        }
                    }
                }
                if let [edge] = kept[..] {
                    alone.insert(edge);
                }
                // A loop of a face that loses every edge to the gaps beside it, the face not vanishing itself, is the
                // inner loop of an annulus at a node, which the new edges of the node replace. A face without loops (a
                // whole sphere) has no edge to lose: its image is the whole of its image surface.
                if kept.is_empty() {
                    inner.push((face, gaps.node_of_loop(&lane_loop)));
                }
            }
        }
        // An inner loop at a node where no edge of the faces ends: two of them are the band between two rings, else
        // the gap is no annulus.
        if let Some(&(face, node)) = inner
            .iter()
            .find(|(_, node)| node.is_none_or(|node| !vertex_ids.contains(&node)))
        {
            return Err(match node {
                Some(node) if inner.iter().filter(|(_, of)| *of == Some(node)).count() == SIDES_OF_A_BAND => {
                    Stop::Banded(node)
                }
                _ => Stop::Fails(gaps.first_cause().unwrap_or(SkinError::LoopsPass(face))),
            });
        }
        // An edge outside a gap that joins two of its vertices closes on the node. Where it is the one edge of a loop
        // of a face outside the gaps, the corner of that face runs from one of its ends to the other through the gap,
        // and the edge runs on into itself there (alone at the node it is that of the two faces around the gap);
        // otherwise the gap is no disk, and the edge joins two corners of one cycle of an annulus, or the gap is not
        // closed.
        for (edge, node) in closing {
            let annulus = || {
                matches!(
                    split::around(&gaps.node(world, node), &index, gaps),
                    Some(split::Around::Annulus(_))
                )
            };
            if !alone.contains(&edge) && !annulus() {
                return Err(Stop::Fails(at_node(node, SkinError::Collapses(edge))));
            }
        }
        let moving: Vec<Moving> = faces
            .iter()
            .zip(images)
            .map(|(&face, image)| Moving::of(world.face(face), image))
            .collect();
        // The faces across the rings of a band meet where it was, or each ring closes on its face.
        for &id in &edge_ids {
            let Some(band) = gaps.band_of(world, id) else {
                continue;
            };
            let lanes = lanes_around(world, world.edge(id), &index, gaps);
            let (a, b) = (index[&lanes[0].face().id()], index[&lanes[1].face().id()]);
            match images_meet([lanes[0], lanes[1]], [&moving[a], &moving[b]]) {
                Some(true) => {}
                Some(false) => return Err(Stop::Parted(band)),
                None => return Err(Stop::Fails(gaps.why(band).expect("a band is a gap"))),
            }
        }
        let (kinds, steps) = edge_kinds(world, &edge_ids, &index, &moving, gaps);
        // 1. The points: beside the places of the sharp edges, and where the corners at the vertices end.
        let (needed, places, drawn_places, grown, vertex_points_of) =
            Trace::span(Span::SkinPoints, Module::Operations, || {
                let mut needed: Vec<Needed> = moving.iter().map(Needed::of).collect();
                let mut places: BTreeMap<EdgeId, Vec<Option<Beside>>> = BTreeMap::new();
                // For the edge a face of two edges draws its edges into, the points beside the places of the edge
                // drawn into it.
                let mut drawn_places: BTreeMap<EdgeId, Vec<Option<Beside>>> = BTreeMap::new();
                for &id in &edge_ids {
                    if kinds[&id] == EdgeKind::Image {
                        hold_crease(world.edge(id), &index, &moving, &mut needed);
                    }
                    if kinds[&id] != EdgeKind::Sharp {
                        continue;
                    }
                    let edge = world.edge(id);
                    let lanes = lanes_around(world, edge, &index, gaps);
                    let (first, second) = (lanes[0], lanes[1]);
                    let (a, b) = (index[&first.face().id()], index[&second.face().id()]);
                    // Beside the places of the edge; for the edge of a face of two edges, beside the places of each of
                    // its edges.
                    let (found, across, room) = match gaps.drawn_into(id) {
                        Some(_) => {
                            let ([found, across], room) = drawn_beside([first, second], [&moving[a], &moving[b]]);
                            (found, Some(across), room)
                        }
                        None => {
                            let (found, room) = beside(edge, [first, second], [&moving[a], &moving[b]]);
                            (found, None, room)
                        }
                    };
                    // Each face holds the points beside the places of the edge its lane lies on, and for the edge of
                    // a face of two edges every point beside the other edge as well: the new edge lies on both faces.
                    let held = [&found, across.as_ref().unwrap_or(&found)];
                    for (k, (lane, face)) in [(first, a), (second, b)].into_iter().enumerate() {
                        let range = (lane.edge().t0(), lane.edge().t1());
                        let carried = moving[face].carry.pcurve(lane.pcurve());
                        needed[face].hold_beside(&carried, range, |place| held[k][place].map(|at| at.uv[k]), room);
                        if across.is_some() {
                            for at in held[1 - k].iter().flatten() {
                                needed[face].hold(at.uv[k]);
                            }
                        }
                    }
                    places.insert(id, found);
                    if let Some(across) = across {
                        drawn_places.insert(id, across);
                    }
                }
                let mut vertex_points_of = Vec::with_capacity(vertex_ids.len());
                let mut grown: BTreeMap<EdgeId, CurveContinuation> = BTreeMap::new();
                for &id in &vertex_ids {
                    let known = KnownEdges {
                        kinds: &kinds,
                        places: &places,
                        grown: &grown,
                    };
                    let mut at = vertex_points(&gaps.node(world, id), gaps, &index, &moving, known);
                    // The curves an edge grew at this vertex are those it has from here on: at its other end they grow
                    // further, or hold what is asked there. Two corners that grew it at one end took the same curves
                    // to a different reach; the farther holds the points of both.
                    for (edge, curves) in at.points.iter_mut().flatten().flat_map(|found| found.grown.drain(..)) {
                        if grown.get(&edge).is_none_or(|held| reaches_farther(&curves, held)) {
                            grown.insert(edge, curves);
                        }
                    }
                    for &(face, uv) in at.points.iter().flatten().flat_map(|found| &found.feet) {
                        needed[index[&face]].hold(uv);
                    }
                    for &(face, uv) in at.triples.values().flat_map(|triple| &triple.feet) {
                        needed[index[&face]].hold(uv);
                    }
                    if let Some(around) = &at.around {
                        for (face, uv) in split::held_across(around, &index, &moving) {
                            needed[index[&face]].hold(uv);
                        }
                    }
                    vertex_points_of.push((id, at));
                }
                (needed, places, drawn_places, grown, vertex_points_of)
            });
        // Two vertices whose images have no point near them have met and are gone: their edges close to rings.
        let by_node: BTreeMap<VertexId, &VertexPoints<'_>> =
            vertex_points_of.iter().map(|(id, at)| (*id, at)).collect();
        for &(id, _) in &vertex_points_of {
            if let Some(other) = met_with(world.vertex(id), &by_node, &index, gaps, &kinds) {
                return Err(Stop::Met(id, other));
            }
        }
        // 2. The offsets of the faces, over what their new edges and vertices need.
        let face_plans = Trace::span(Span::SkinFaces, Module::Operations, || {
            let mut face_plans = Vec::with_capacity(faces.len());
            for (k, &id) in faces.iter().enumerate() {
                let plan = match moving[k].capped_cone(world.face(id), &needed[k], &index, &moving, gaps)? {
                    Some(plan) => plan,
                    None => face_plan(id, &moving[k], &needed[k]).map_err(Stop::Fails)?,
                };
                face_plans.push((id, plan));
            }
            Ok(face_plans)
        })?;
        // Faces made one over the band their open rings bound together are one face of the image as well: on one image
        // surface, facing one side. Where their images differ, the gap is not closed.
        for &(id, ref plan) in &face_plans {
            if let Some(face) = moving[index[&id]].passed_opening(world.face(id), plan, &index, &moving) {
                return Err(Stop::Gone(vec![face], vec![], SkinError::LoopsPass(face)));
            }
            if let Some(keeper) = gaps.merged_into(id) {
                let kept = &face_plans[index[&keeper]].1;
                if !(plan.surface == kept.surface && plan.facing == kept.facing) {
                    return Err(Stop::Fails(
                        gaps.ring_cause(id).expect("a ring closed on a face made one"),
                    ));
                }
            }
        }
        // 3. The new edges, through their known points; the empty rings of met pairs have none.
        let mut empty: BTreeSet<EdgeId> = BTreeSet::new();
        // A crease planned as its image whose plan does not hold it is cut ([`crease_kind`]).
        let is_image_crease =
            |id: EdgeId| kinds.get(&id) == Some(&EdgeKind::Image) && is_crease_in(world.edge(id), &index, &moving);
        let mut edge_plans = Trace::span(Span::SkinEdges, Module::Operations, || {
            let mut edge_plans = Vec::with_capacity(edge_ids.len());
            let mut cut = BTreeSet::new();
            for &id in &edge_ids {
                let edge = world.edge(id);
                let beside = places.get(&id).map_or(&[][..], Vec::as_slice);
                let drawn = drawn_places.get(&id).map_or(&[][..], Vec::as_slice);
                let lanes = lanes_around(world, edge, &index, gaps);
                // The edge of a face of two edges that vanishes fails as that face: its faces across do not close the
                // gap. A ring of a met pair fails as the pair, and is empty where the images of its faces do not meet
                // beside it.
                let ring = gaps.rings_anew(edge);
                let along = Reaching {
                    edge,
                    grown: grown.get(&id),
                };
                let planned = match edge_plan(along, &lanes, kinds[&id], &index, &face_plans, [beside, drawn], ring) {
                    Ok(planned) => planned,
                    Err(_) if is_image_crease(id) => {
                        cut.insert(id);
                        continue;
                    }
                    Err(error) => {
                        return Err(Stop::Fails(
                            gaps.drawn_cause(id).or(gaps.met_cause(edge)).unwrap_or(error),
                        ));
                    }
                };
                if planned.is_empty() {
                    // Only the ring of a met pair may be empty: the faces across a band meet, as told before.
                    if !gaps.is_met_ring(edge) {
                        return Err(Stop::Fails(gaps.drawn_cause(id).unwrap_or(SkinError::EdgeLost(id))));
                    }
                    empty.insert(id);
                }
                edge_plans.extend(planned);
            }
            if !cut.is_empty() {
                return Err(Stop::Cut(cut));
            }
            Ok(edge_plans)
        })?;
        // 4. The new vertices on those edges, and the ranges of the edges between them.
        Trace::span(Span::SkinVertices, Module::Operations, || {
            let by_edge: BTreeMap<Image, &EdgePlan> = edge_plans.iter().map(|(image, plan)| (*image, plan)).collect();
            let mut vertex_plans = Vec::with_capacity(vertex_ids.len());
            for (id, at) in &vertex_points_of {
                let node = gaps.node(world, *id);
                let plan = vertex_plan(&node, gaps, at, &index, &face_plans, &by_edge, &steps).map_err(|error| {
                    let cause = match error {
                        SkinError::VertexSplits(_) => at
                            .collapsed_rim(world, node.tolerance(), gaps, &steps, &by_edge, &by_node)
                            .map_or(error, SkinError::Collapses),
                        _ => error,
                    };
                    Stop::Fails(at_node(*id, cause))
                })?;
                vertex_plans.push((*id, plan));
            }
            let by_vertex: BTreeMap<VertexId, &VertexPlan> = vertex_plans.iter().map(|(id, v)| (*id, v)).collect();
            let mut ranges = Vec::with_capacity(edge_plans.len());
            for (image, edge) in &edge_plans {
                let old = world.edge(image.edge());
                match new_range(old, *image, edge, &by_vertex, gaps, (&face_plans, &index)) {
                    Ok(range) => ranges.push(range),
                    // An edge that collapses at a vertex that carries no shape takes that vertex with it: it is no
                    // corner of a face, and the edge beyond it runs on from the other end.
                    Err(collapses @ SkinError::Collapses(_))
                        if old.vertices().any(|vertex| vertex.carries_no_shape()) =>
                    {
                        return Err(Stop::Drawn(old.id(), collapses));
                    }
                    // Where an edge between two corners collapses, a face of it may keep no region: its edges have
                    // moved past its corners. Where each keeps one, the edge alone is the gap.
                    Err(collapses @ SkinError::Collapses(_)) => {
                        let gone: Vec<FaceId> = lanes_in(old, &index)
                            .into_iter()
                            .map(|lane| lane.face())
                            .filter(|face| {
                                let offset = &face_plans[index[&face.id()]].1;
                                keeps_no_region(*face, offset, gaps, &steps, &by_edge, &by_vertex)
                            })
                            .map(|face| face.id())
                            .collect();
                        return Err(if gone.is_empty() {
                            // At the node of a gap the edge collapses because of the gap.
                            let why = old
                                .vertices()
                                .find_map(|vertex| gaps.cause(world, gaps.node_of(vertex.id())))
                                .unwrap_or(collapses);
                            Stop::Collapsed(old.id(), why)
                        } else {
                            Stop::Gone(gone, Vec::new(), collapses)
                        });
                    }
                    Err(other) => return Err(Stop::Fails(other)),
                }
            }
            let mut step_plans = Vec::with_capacity(steps.len());
            for &step in &steps {
                let images: Vec<(Image, &EdgePlan, (f64, f64))> = edge_plans
                    .iter()
                    .zip(&ranges)
                    .filter(|((image, _), _)| image.edge() == step)
                    .map(|((image, plan), range)| (*image, plan, *range))
                    .collect();
                step_plans.push(step_plan(world.edge(step), &index, &images, &by_vertex).map_err(Stop::Fails)?);
            }
            // The final range is known only after placing the Vertices. Measure the extensions of an
            // image and the trimmed portions of fitted intersections on the Surfaces the Lanes will use.
            for ((image, plan), &range) in edge_plans.iter_mut().zip(&ranges) {
                let surface_of = |lane: LaneId| &face_plans[index[&world.lane(lane).face().id()]].1.surface;
                plan.tol = if plan.span.is_none() {
                    let along = Reaching {
                        edge: world.edge(image.edge()),
                        grown: grown.get(&image.edge()),
                    };
                    run_on_tolerance(&along, plan, range, surface_of)
                } else {
                    plan.trimmed_tolerance(range, surface_of)
                        .ok_or_else(|| Stop::Fails(SkinError::EdgeLost(image.edge())))?
                };
            }
            // The images of a step and the corners of its face lie on it within its deviation.
            for step in &step_plans {
                for (image, plan) in &mut edge_plans {
                    if image.edge() == step.edge {
                        plan.tol = larger_tolerance(plan.tol, step.deviation);
                    }
                }
            }
            for (_, vertex) in &mut vertex_plans {
                for corner in &mut vertex.corners {
                    let deviation = step_plans
                        .iter()
                        .filter(|s| corner.steps.contains(&s.edge))
                        .fold(0.0, |most, s| larger_tolerance(most, s.deviation));
                    corner.tol = floored_tolerance(larger_tolerance(corner.tol, deviation));
                }
            }
            let unheld: BTreeSet<EdgeId> = edge_plans
                .iter()
                .filter(|(_, plan)| !storable(plan.tol))
                .map(|(image, _)| image.edge())
                .collect();
            if let Some(&lost) = unheld.iter().find(|&&id| !is_image_crease(id)) {
                return Err(Stop::Fails(SkinError::EdgeLost(lost)));
            }
            if !unheld.is_empty() {
                return Err(Stop::Cut(unheld));
            }
            if let Some((id, _)) = vertex_plans.iter().find(|(_, vertex)| {
                !(vertex.points.iter().all(|&(_, tol)| storable(tol))
                    && vertex.corners.iter().all(|corner| storable(corner.tol)))
            }) {
                return Err(Stop::Fails(at_node(*id, SkinError::VertexSplits(*id))));
            }
            let plan = Plan {
                faces: face_plans,
                edges: edge_plans,
                vertices: vertex_plans,
                ranges,
                steps: step_plans,
                gaps: gaps.clone(),
            };
            // A face whose loops have passed each other keeps no region: it is a gap of the next plan, on which every
            // face is judged again. A face whose loops cross keeps one they do not bound. A ring of a met pair that
            // bounds nothing of a face drops out of it.
            let mut gone = Vec::new();
            let mut dropped: Vec<(FaceId, EdgeId)> = Vec::new();
            let mut crossing = None;
            let mut unclosed = None;
            for &face in faces {
                match loop_sides(world.face(face), &plan, &index, &empty) {
                    LoopSides::Kept => {}
                    LoopSides::Passed => gone.push(face),
                    LoopSides::Cross => crossing = crossing.or(Some(face)),
                    LoopSides::Drops(rings) => dropped.extend(rings.into_iter().map(|ring| (face, ring))),
                    LoopSides::Unclosed(why) => unclosed = unclosed.or(Some(why)),
                }
            }
            if !(gone.is_empty() && dropped.is_empty()) {
                // A ring goes where each of its faces drops it or keeps no region; kept by one, it is not closed.
                let mut rings: Vec<EdgeId> = Vec::new();
                for &(face, ring) in &dropped {
                    let edge = world.edge(ring);
                    let held = lanes_in(edge, &index).into_iter().all(|lane| {
                        let of = lane.face().id();
                        gone.contains(&of) || dropped.contains(&(of, ring))
                    });
                    if !held {
                        return Err(Stop::Fails(gaps.met_cause(edge).unwrap_or(SkinError::LoopsPass(face))));
                    }
                    if !rings.contains(&ring) {
                        rings.push(ring);
                    }
                }
                let first = *gone
                    .first()
                    .or(dropped.first().map(|(face, _)| face))
                    .expect("a face keeps no region or drops a ring");
                return Err(Stop::Gone(gone, rings, SkinError::LoopsPass(first)));
            }
            match (crossing, unclosed) {
                (Some(face), _) => Err(Stop::Fails(SkinError::LoopsPass(face))),
                (None, Some(why)) => Err(Stop::Fails(why)),
                // Every ring of a met pair is read at once: an empty one bounds nothing and is dropped above.
                (None, None) => {
                    assert!(empty.is_empty(), "an empty ring of a met pair bounds no face");
                    Ok(plan)
                }
            }
        })
    }
}

/// The places along a lane at which a loop is tested against the other loops of its face: its start and its middle.
const LOOP_PLACES: [f64; 2] = [0.0, 0.5];

/// A lane as the side test of loops reads it ([`side_of`]): the curve of its edge, its curve on the surface, its range,
/// whether it runs along the curve, and the tolerance of its edge.
#[derive(Clone, Copy)]
struct SideLane<'a> {
    curve: &'a Curve,
    pcurve: &'a PCurve,
    range: (f64, f64),
    along: bool,
    tol: f64,
}

impl SideLane<'_> {
    /// Translation by whole periods that places the start nearest to the end of the preceding Lane.
    fn shift_after(&self, surface: &Surface, at: Vec2) -> Vec2 {
        let start = self.pcurve.eval(self.at(0.0));
        surface.unrolled(start, at) - start
    }

    /// The parameter at the part `part` of the lane in its direction (0 its start, 1 its end).
    fn at(&self, part: f64) -> f64 {
        let (t0, t1) = self.range;
        if self.along {
            t0 + (t1 - t0) * part
        } else {
            t1 - (t1 - t0) * part
        }
    }
}

/// The winding of a complete Loop and the box of all its PCurves on the same unrolling.
/// No bound for an empty Loop or one whose box is not finite.
///
/// # Cost
/// One PCurve box and two endpoint evaluations per Lane.
fn winding_box(lanes: &[SideLane<'_>], surface: &Surface) -> Option<((i32, i32), Box2)> {
    let first = lanes.first()?;
    let origin = first.pcurve.eval(first.at(0.0));
    let mut at = origin;
    let mut bounds = Box2::empty();
    for lane in lanes {
        let shift = lane.shift_after(surface, at);
        let b = lane.pcurve.bounding_box(lane.range.0, lane.range.1);
        if !b.is_finite() {
            return None;
        }
        bounds = bounds.union(&b.translated(shift));
        at = lane.pcurve.eval(lane.at(1.0)) + shift;
    }
    Some((surface.turns_between(origin, at), bounds))
}

impl FacePlan {
    /// Whether two Loops wind once in opposite directions and keep separate strips on the
    /// offset. Each strip covers the Loop before and after the move. An inconclusive answer
    /// leaves the comparison to the individual places on the two Loops.
    ///
    /// # Preconditions
    /// Each Loop is complete and the old and new Loops are in corresponding order.
    ///
    /// # Cost
    /// At most one box of each PCurve, with no allocation.
    fn separate_strips(&self, old: [&[SideLane<'_>]; 2], new: [&[SideLane<'_>]; 2]) -> bool {
        if !self.on_own || !self.surface.is_periodic() {
            return false;
        }
        let strip = |i: usize| {
            let (turn, original) = winding_box(old[i], &self.surface)?;
            let (now, after) = winding_box(new[i], &self.surface)?;
            if now != turn {
                return None;
            }
            let before = original.translated(self.shift);
            let by = self.surface.unrolled(after.center(), before.center()) - after.center();
            Some((turn, before.union(&after.translated(by))))
        };
        let (Some((first, a)), Some((second, b))) = (strip(0), strip(1)) else {
            return false;
        };
        if second != (-first.0, -first.1) {
            return false;
        }
        let periods = self.surface.periods();
        let (axis, period) = match first {
            (1 | -1, 0) => (1, periods.1),
            (0, 1 | -1) => (0, periods.0),
            _ => return false,
        };
        let along = |b: Box2| Range::new(b.min.component(axis), b.max.component(axis));
        pm_geometry::periods_meeting(along(a), along(b), period).is_empty()
    }
}

/// The parts into which a lane is cut where the turn of its loop is read ([`turn_of`]): its ends and three places
/// between, at which a lane that is an arc of a whole circle in the parameter plane still shows which way it turns.
const TURN_PARTS: usize = 4;

/// The way the loop `lanes` (all its lanes, in its order) turns in the parameter plane of `surface`: Greater where
/// it runs counterclockwise around what it encloses, Less where clockwise, by the sign of the area the chords
/// between [`TURN_PARTS`] places of each lane enclose. The curves of the lanes need not form a chain: each is moved
/// by whole periods to begin nearest to where the one before it ends ([`SurfaceEval::unrolled`]); what is left
/// between them is the side of the parameter plane the loop runs along at a pole, a chord like any other. None for
/// a loop that winds around the surface (it ends half a period or more from where it began, and encloses nothing),
/// and for one whose chords enclose no area at the resolution of its parameters.
///
/// # Cost
/// [`TURN_PARTS`] evaluations of the curve of each lane in the parameter plane.
fn turn_of(lanes: &[SideLane<'_>], surface: &Surface) -> Option<Ordering> {
    let first = lanes.first()?;
    let origin = first.pcurve.eval(first.at(0.0));
    // The place reached, twice the area the chords so far enclose with the origin, and their length.
    let (mut at, mut area, mut length) = (origin, 0.0, 0.0);
    for lane in lanes {
        let shift = lane.shift_after(surface, at);
        for k in 0..=TURN_PARTS {
            let to = lane.pcurve.eval(lane.at(k as f64 / TURN_PARTS as f64)) + shift;
            area += (at - origin).cross(to - at);
            length += (to - at).length();
            at = to;
        }
    }
    let at = at - origin;
    let (period_u, period_v) = surface.periods();
    let winds = |closure: f64, period: Option<f64>| {
        period.is_some_and(|period| {
            compare_exact(
                closure.abs(),
                period / 2.0,
                "where a loop ends from where it began along a period of its surface: no period or a whole number \
                 of them up to the resolution, which half a period tells apart",
            ) != Ordering::Less
        })
    };
    if winds(at.x, period_u) || winds(at.y, period_v) {
        return None;
    }
    match classify(area, pm_numerics::parameter_resolution_at(length) * length) {
        Comparison::Greater => Some(Ordering::Greater),
        Comparison::Less => Some(Ordering::Less),
        Comparison::Within => None,
    }
}

/// On which side of the loop `lanes` (in the order of the loop) on the surface `surface` (with the normal of the
/// face, `sign` against that of the surface) the point `p`, of the tolerance `tol`, lies, seen at the point q of the
/// loop nearest to it. The face lies left of every lane, in the direction normal × tangent; the part of p − q in the
/// tangent plane at q, measured along that direction against the sum of `tol` and the tolerance of the lane of q,
/// tells the side:
///
/// | q lies | p is on the side of the face where it lies |
/// |---|---|
/// | inside a lane | left of the lane |
/// | at the corner of two lanes that turns left (towards the face) | left of both |
/// | at the corner of two lanes that turns right | left of either |
/// | at a corner without a turn (the lanes run on into each other) | left of the lane before it |
/// | at a corner, p on the line of one of its lanes within the tolerances (on its extension beyond the corner) | left of the other: the lane on whose line p lies tells no side |
///
/// Greater on the side of the face, Less on the other; Equal for a point on the loop within the tolerances (within
/// them of its lane, or at a corner of the lines of both lanes), which lies on neither side, and for a loop without
/// lanes.
///
/// # Cost
/// A projection onto the curve of every lane of the loop.
fn side_of(lanes: &[SideLane<'_>], surface: &Surface, sign: f64, p: Vec3, tol: f64) -> Ordering {
    let mut nearest: Option<(usize, f64, f64)> = None;
    for (k, lane) in lanes.iter().enumerate() {
        let (t, d) = lane.curve.project(p, lane.range.0, lane.range.1);
        let nearer = nearest.is_none_or(|(_, _, least)| {
            compare_exact(
                d,
                least,
                "distances of a point from the lanes of a loop, the least of which is taken",
            ) == Ordering::Less
        });
        if nearer {
            nearest = Some((k, t, d));
        }
    }
    let Some((k, t, _)) = nearest else {
        return Ordering::Equal;
    };
    let lane = &lanes[k];
    let q = lane.curve.eval(t);
    let uv = lane.pcurve.eval(t);
    let normal = surface.normal(uv.x, uv.y) * sign;
    let off = p - q;
    let across = off - normal * off.dot(normal);
    // The unit tangent of a lane at the parameter `at` in the direction of the loop; none where it has no direction.
    let tangent = |lane: &SideLane<'_>, at: f64| {
        let direction = lane.curve.derivatives(at, 1).at(1).normalized()?;
        Some(if lane.along { direction } else { -direction })
    };
    // The side of p across a lane of that tangent: its distance from the lane along the direction into the face.
    let left_of = |tangent: Option<Vec3>| match tangent {
        Some(tangent) => match classify(across.dot(normal.cross(tangent)), tol + lane.tol) {
            Comparison::Greater => Ordering::Greater,
            Comparison::Less => Ordering::Less,
            Comparison::Within => Ordering::Equal,
        },
        None => Ordering::Equal,
    };
    let n = lanes.len();
    let at_end = |part: f64| match compare_parameters(t, lane.at(part)) {
        Comparison::Within => true,
        Comparison::Less | Comparison::Greater => false,
    };
    let corner = if at_end(1.0) {
        Some((k, (k + 1) % n))
    } else if at_end(0.0) {
        Some(((k + n - 1) % n, k))
    } else {
        None
    };
    let Some((before, after)) = corner.filter(|(before, after)| before != after) else {
        return left_of(tangent(lane, t));
    };
    let (incoming, outgoing) = (
        tangent(&lanes[before], lanes[before].at(1.0)),
        tangent(&lanes[after], lanes[after].at(0.0)),
    );
    let (a, b) = (left_of(incoming), left_of(outgoing));
    // A lane on whose line p lies tells no side: p lies on its extension beyond the corner, and the other lane
    // decides. On the lines of both, p lies on the loop at the corner.
    if let (Ordering::Equal, side) | (side, Ordering::Equal) = (a, b) {
        return side;
    }
    let inside = |side: Ordering| side == Ordering::Greater;
    // The sine of the turn of the loop at the corner, against the angular resolution.
    let turn = match (incoming, outgoing) {
        (Some(incoming), Some(outgoing)) => classify(incoming.cross(outgoing).dot(normal), ANGULAR_RESOLUTION),
        _ => Comparison::Within,
    };
    let on_the_face = match turn {
        Comparison::Greater => inside(a) && inside(b),
        Comparison::Less => inside(a) || inside(b),
        Comparison::Within => inside(a),
    };
    if on_the_face { Ordering::Greater } else { Ordering::Less }
}

/// How the loops of a face lie to each other on its image ([`loop_sides`]).
#[derive(Clone, Debug, PartialEq, Eq)]
enum LoopSides {
    /// Every point of a loop lies on the side of every other loop it lay on before: the loops bound the region of the
    /// face on its image.
    Kept,
    /// No point does: each lies on the other side of the other loop, or on it within the tolerances, and no lane of a
    /// loop crosses a lane of another ([`lanes_cross`]). The loops have passed each other everywhere, and the face
    /// keeps no region ([`gap`]). So does a lens whose two rings of a met pair both bound nothing of it.
    Passed,
    /// Some points do and some do not: the loops cross, and the face keeps a region they do not bound.
    Cross,
    /// The face keeps a region, and these rings of met pairs bound nothing of it: they drop out of it.
    Drops(Vec<EdgeId>),
    /// Both rings of a met pair around a lens-shaped hole bound the face: it would be in two parts, and the gap is not
    /// closed. The failure that showed the pair.
    Unclosed(SkinError),
}

/// The part of a lane at which the side of an old arc of a met pair is read: its middle, away from the two vertices
/// that met, which lie on the other arc.
const ARC_MIDDLE: f64 = 0.5;

/// How the loops of `face` lie to each other in `plan` ([`LoopSides`]), around its gaps ([`Gaps::loops_of`]); the edges
/// of a gap are no lanes, a lane of a ring drawn into another ([`Gaps::kept_of`]) lies on the new curve of that one,
/// and the rings of met pairs in `empty` have no new curve.
///
/// The two rings of each loop of the face between a met pair are read by the rule of a met pair ([`ring_pair`]):
///
/// | Before, the sides lay | ring a | ring b | The face |
/// |---|---|---|---|
/// | on the face's side of each other (lens) | bounds | bounds | keeps both: [`LoopSides::Kept`] |
/// | lens | bounds | does not | keeps a: [`LoopSides::Drops`] b |
/// | lens | does not | does not | keeps no region: [`LoopSides::Passed`] |
/// | away from the face (around a hole) | does not | bounds | keeps b: [`LoopSides::Drops`] a |
/// | around a hole | does not | does not | covers the hole: [`LoopSides::Drops`] both |
/// | around a hole | bounds | bounds | [`LoopSides::Unclosed`] |
/// | a ring read neither way, or a loop that winds around the surface along a direction no pole closes (no lens, no hole) | | | [`LoopSides::Cross`] |
///
/// Its other loops and the rings it keeps then have to keep their sides of each other, else [`LoopSides::Cross`].
///
/// Opposite windings that keep separate strips on the same Surface keep their sides ([`FacePlan::separate_strips`]).
/// Otherwise every point at [`LOOP_PLACES`] of each lane of one loop against every other loop ([`side_of`]),
/// on the offset and on the face, each against the tolerance of its own edge and that of the nearest lane of the other
/// loop. Where no point has kept its side, the loops have passed each other only if they do not cross between those
/// points either: the new curves of the lanes of different loops are intersected ([`lanes_cross`]), and a crossing is
/// [`LoopSides::Cross`]. Where every point has kept its side, a crossing between the points is not seen here. Before
/// that every loop that keeps all its lanes against itself: it turns around what it encloses in the parameter plane as
/// it did ([`turn_of`]); one that turns the other way bounds what was not the face (an edge on the other arc of a
/// closed branch between its ends), and the loops cross. A ring of a met pair has no turn of its own before.
///
/// # Preconditions
/// The face is one of `plan`; every lane of it that is no edge of the gaps lies on a new edge of the plan or on a
/// ring of `empty`.
///
/// # Cost
/// For a face of k loops of n lanes, O(k · n²) projections onto curves, and per lane a search of the edges of the plan
/// for its new curve and [`TURN_PARTS`] evaluations of its old and of its new curve in the parameter plane; for a
/// face of one loop only the latter. For a face none of whose points has kept its side, an intersection of two curves
/// per pair of lanes of different loops; per met pair [`EDGE_PLACES`] projections per ring and, where a ring bounds
/// nothing, one intersection of the two rings.
fn loop_sides<'w>(
    face: FaceRef<'w>,
    plan: &Plan,
    index: &BTreeMap<FaceId, usize>,
    empty: &BTreeSet<EdgeId>,
) -> LoopSides {
    let gaps = &plan.gaps;
    let face_plan = &plan.faces[index[&face.id()]].1;
    let along = |direction: Direction| direction == Direction::Along;
    // A lane on its old edge.
    let old_lane = |lane: LaneRef<'w>| -> SideLane<'w> {
        SideLane {
            curve: lane.edge().curve(),
            pcurve: lane.pcurve(),
            range: (lane.edge().t0(), lane.edge().t1()),
            along: along(lane.direction()),
            tol: lane.edge().tolerance(),
        }
    };
    // A lane on its new edge, the one whose plan holds the lane; none for an empty ring.
    let new_lane = |lane: LaneRef<'_>| {
        let at = plan
            .edges
            .iter()
            .position(|(_, edge)| edge.lanes.iter().any(|(id, _)| *id == lane.id()))?;
        let (image, edge) = &plan.edges[at];
        let pcurve = &edge
            .lanes
            .iter()
            .find(|(id, _)| *id == lane.id())
            .expect("every lane of the faces of the plan has its curve")
            .1;
        Some(SideLane {
            curve: &edge.curve,
            pcurve,
            range: plan.ranges[at],
            along: along(new_direction(lane, *image, edge)),
            tol: edge.tol,
        })
    };
    // The loops around the gaps, without the edges of the gaps: they are no lanes of the loops, old or new.
    let all_loops = gaps.loops_of(face);
    let loops: Vec<Vec<LaneRef<'_>>> = all_loops
        .iter()
        .map(|lanes| {
            lanes
                .iter()
                .copied()
                .filter(|lane| !gaps.holds_edge(lane.edge().id()))
                .collect()
        })
        .filter(|lanes: &Vec<LaneRef<'_>>| !lanes.is_empty())
        .collect();
    // The rings of met pairs first: what they bound decides which of them the face keeps.
    let pairs = gaps.met_loops(face);
    let mut dropped: Vec<EdgeId> = Vec::new();
    for pair in &pairs {
        let cause = || {
            gaps.met_cause(pair[0].edge())
                .expect("a ring of a met pair has the cause of the pair")
        };
        let old = (*pair).map(old_lane);
        let new = (*pair).map(|lane| {
            if empty.contains(&lane.edge().id()) {
                None
            } else {
                Some(new_lane(lane).expect("a ring of a met pair that is not empty has a new edge"))
            }
        });
        // A loop that winds around the surface along a direction no pole closes bounds neither a lens nor a hole: its
        // corners are of no kind. Around a pole it bounds a disc, as one that does not wind.
        let (du, dv) = pair[0].r#loop().winding();
        let surface = face.surface();
        let winds = (du != 0 && !surface.is_closed_by_pole(ParameterAxis::U))
            || (dv != 0 && !surface.is_closed_by_pole(ParameterAxis::V));
        let Some((lens, bounds)) = ring_pair(face, face_plan, &old, &new).filter(|_| !winds) else {
            return LoopSides::Cross;
        };
        match (lens, bounds) {
            (true, [false, false]) => return LoopSides::Passed,
            (false, [true, true]) => return LoopSides::Unclosed(cause()),
            (_, bounds) => dropped.extend(
                bounds
                    .iter()
                    .zip(pair)
                    .filter(|(bounds, _)| !**bounds)
                    .map(|(_, lane)| lane.edge().id()),
            ),
        }
    }
    // What the face keeps: its other loops and the rings it keeps.
    let loops: Vec<Vec<LaneRef<'_>>> = loops
        .into_iter()
        .filter(|lanes| !lanes.iter().any(|lane| dropped.contains(&lane.edge().id())))
        .collect();
    if loops.iter().flatten().any(|lane| empty.contains(&lane.edge().id())) {
        return LoopSides::Cross;
    }
    let old: Vec<Vec<SideLane<'_>>> = loops
        .iter()
        .map(|lanes| lanes.iter().map(|&lane| old_lane(lane)).collect())
        .collect();
    let new: Vec<Vec<SideLane<'_>>> = loops
        .iter()
        .map(|lanes| {
            lanes
                .iter()
                .map(|&lane| new_lane(lane).expect("every lane of the faces of the plan lies on a new edge"))
                .collect()
        })
        .collect();
    let kept = |reading: LoopSides| {
        if dropped.is_empty() {
            reading
        } else {
            LoopSides::Drops(dropped.clone())
        }
    };
    // A loop that keeps all its lanes turns around what it encloses as it did, the other way where the image faces
    // the other side of its surface: one that turns against that bounds what was not the face.
    let whole = |k: usize| {
        loops.len() == all_loops.len()
            && loops[k].len() == all_loops[k].len()
            && !loops[k].iter().any(|lane| gaps.is_met_ring(lane.edge()))
    };
    if loops.len() == all_loops.len() {
        for k in 0..loops.len() {
            if !whole(k) {
                continue;
            }
            let (was, is) = (turn_of(&old[k], face.surface()), turn_of(&new[k], &face_plan.surface));
            let expected = if face.facing() == face_plan.facing {
                was
            } else {
                was.map(Ordering::reverse)
            };
            if was.is_some() && is.is_some() && is != expected {
                return LoopSides::Cross;
            }
        }
    }
    if loops.len() < 2 {
        return kept(LoopSides::Kept);
    }
    // The two rings of one met pair have been read against each other by their own rule.
    let pair_of = |lanes: &Vec<LaneRef<'_>>| match lanes[..] {
        [lane] => pairs
            .iter()
            .position(|pair| pair.iter().any(|ring| ring.id() == lane.id())),
        _ => None,
    };
    let of_pair: Vec<Option<usize>> = loops.iter().map(pair_of).collect();
    let read = |i: usize, j: usize| of_pair[i].is_none() || of_pair[i] != of_pair[j];
    let (some_kept, some_left) = sides_kept(face, face_plan, &old, &new, read, whole);
    match (some_kept, some_left, pairs.is_empty()) {
        (_, false, _) => kept(LoopSides::Kept),
        // Beside the rings of a met pair the face keeps, every loop keeps its side.
        (_, true, false) | (true, true, true) => LoopSides::Cross,
        (false, true, true) if lanes_cross(&new) => LoopSides::Cross,
        (false, true, true) => LoopSides::Passed,
    }
}

/// Whether some places of the loops `old` of `face`, at [`LOOP_PLACES`] of each lane, lie on the side of another loop
/// on the face as they lie on the image `face_plan` of the face (`new`, lane by lane in the same order), and whether
/// some do not: the side of a place before against the other loop as it was, after against it as it is
/// ([`side_of`]). The places of a loop i are read against a loop j where `read`(i, j).
///
/// # Preconditions
/// `old` and `new` hold the same number of loops, each of the same number of lanes.
///
/// # Cost
/// For k loops of n lanes O(k · n²) projections onto curves.
fn sides_kept(
    face: FaceRef<'_>,
    face_plan: &FacePlan,
    old: &[Vec<SideLane<'_>>],
    new: &[Vec<SideLane<'_>>],
    read: impl Fn(usize, usize) -> bool,
    whole: impl Fn(usize) -> bool,
) -> (bool, bool) {
    let (sign, new_sign) = (facing_sign(face), sign_of(face_plan.facing));
    let (mut kept, mut left) = (false, false);
    for i in 0..old.len() {
        for j in (0..old.len()).filter(|&j| j != i && read(i, j)) {
            if face.facing() == face_plan.facing
                && whole(i)
                && whole(j)
                && face_plan.separate_strips([&old[i], &old[j]], [&new[i], &new[j]])
            {
                kept = true;
                continue;
            }
            for (was, is) in old[j].iter().zip(&new[j]) {
                for &part in &LOOP_PLACES {
                    let before = side_of(&old[i], face.surface(), sign, was.curve.eval(was.at(part)), was.tol);
                    let after = side_of(
                        &new[i],
                        &face_plan.surface,
                        new_sign,
                        is.curve.eval(is.at(part)),
                        is.tol,
                    );
                    if before == after {
                        kept = true;
                    } else {
                        left = true;
                    }
                }
            }
        }
    }
    (kept, left)
}

/// The two rings of a loop of `face` between a met pair, read by the rule of a met pair: whether the face was the lens
/// between their old arcs `old` (each side lay on the face's side of the other) or the surface around a lens-shaped
/// hole (each lay away from it), and per ring whether it bounds the face on its image `face_plan`: where it lies on the
/// side of the other ring on which its arc lay before. The side before is that of the middle of the arc
/// ([`ARC_MIDDLE`]) against the other arc on the face; after, that of each place of the ring at [`EDGE_PLACES`] parts
/// of it against the other ring (`new`) on the image ([`side_of`]). An empty ring (none in `new`) bounds nothing, and
/// against it no place has changed side. A ring that bounds nothing is confirmed by the curves: where the two rings
/// cross ([`lanes_cross`]), they are read neither way.
///
/// None where a ring is read neither way: a place within the tolerances of the other ring, before or after; the two
/// arcs lay one on the face's side of the other and the other away from it; some places of a ring kept their side and
/// some changed it; or the rings cross.
///
/// # Cost
/// Two projections before, [`EDGE_PLACES`] projections per ring after; one intersection of two curves where a ring
/// bounds nothing.
fn ring_pair(
    face: FaceRef<'_>,
    face_plan: &FacePlan,
    old: &[SideLane<'_>; 2],
    new: &[Option<SideLane<'_>>; 2],
) -> Option<(bool, [bool; 2])> {
    let (sign, new_sign) = (facing_sign(face), sign_of(face_plan.facing));
    let before = |own: usize| {
        let arc = &old[own];
        let side = side_of(
            std::slice::from_ref(&old[1 - own]),
            face.surface(),
            sign,
            arc.curve.eval(arc.at(ARC_MIDDLE)),
            arc.tol,
        );
        (side != Ordering::Equal).then_some(side)
    };
    let was = [before(0)?, before(1)?];
    let lens = match was {
        [Ordering::Greater, Ordering::Greater] => true,
        [Ordering::Less, Ordering::Less] => false,
        _ => return None,
    };
    let bounds = |own: usize| {
        let Some(ring) = &new[own] else {
            return Some(false);
        };
        let Some(other) = &new[1 - own] else {
            return Some(true);
        };
        let (mut kept, mut changed) = (false, false);
        for k in 0..EDGE_PLACES {
            let part = k as f64 / EDGE_PLACES as f64;
            let place = ring.curve.eval(ring.at(part));
            match side_of(
                std::slice::from_ref(other),
                &face_plan.surface,
                new_sign,
                place,
                ring.tol,
            ) {
                Ordering::Equal => return None,
                side if side == was[own] => kept = true,
                Ordering::Less | Ordering::Greater => changed = true,
            }
        }
        match (kept, changed) {
            (true, false) => Some(true),
            (false, true) => Some(false),
            (true, true) | (false, false) => None,
        }
    };
    let read = [bounds(0)?, bounds(1)?];
    if let ([Some(a), Some(b)], false) = (new, read[0] && read[1])
        && lanes_cross(&[vec![*a], vec![*b]])
    {
        return None;
    }
    Some((lens, read))
}

/// Whether a lane of one of the loops `loops` crosses a lane of another: their curves, intersected over their ranges
/// within the sum of the tolerances of their edges, meet in a point at which they cross. A touch is no crossing, nor
/// is a stretch along which the two lie on each other: there the loops lie on each other within the tolerances. The
/// curves are intersected in space: on a surface that passes through a point twice, a meeting of two lanes at two
/// places of the surface counts as a crossing. So does an intersection that fails: the loops are not known to have
/// passed each other.
///
/// # Preconditions
/// The range of every lane ascends.
///
/// # Cost
/// An intersection of two curves per pair of lanes of different loops, up to the first that cross.
fn lanes_cross(loops: &[Vec<SideLane<'_>>]) -> bool {
    loops.iter().enumerate().any(|(i, lanes)| {
        lanes.iter().any(|a| {
            loops[i + 1..].iter().flatten().any(|b| {
                let ((t0, t1), (s0, s1)) = (a.range, b.range);
                match a.curve.intersect_curve(b.curve, t0, t1, s0, s1, a.tol + b.tol) {
                    Ok(meeting) => meeting.points.iter().any(|p| p.contact == Contact::Transversal),
                    Err(_) => true,
                }
            })
        })
    })
}

/// The direction of `lane` on the new edge `edge`, the image `image`: its direction on its old edge, turned where the
/// new curve runs against the old one. A lane of a ring drawn into the edge of `image` ([`Gaps::kept_of`]) runs against
/// the lane of that edge, as the two lanes of an edge between two faces do.
///
/// # Preconditions
/// The lane is one of `edge`; a lane of a ring drawn into it lies there beside a lane of the edge of `image`.
fn new_direction(lane: LaneRef<'_>, image: Image, edge: &EdgePlan) -> Direction {
    let own = |lane: LaneRef<'_>| {
        if edge.reversed {
            opposite(lane.direction())
        } else {
            lane.direction()
        }
    };
    if lane.edge().id() == image.edge() {
        return own(lane);
    }
    let beside = lane
        .edge()
        .world()
        .edge(image.edge())
        .lanes()
        .find(|other| edge.lanes.iter().any(|(id, _)| *id == other.id()))
        .expect("a ring drawn into an edge lies beside the lane of the face across that edge");
    opposite(own(beside))
}

/// The range of the new edge `image` of `edge` between its new vertices, in the direction of its new curve: the
/// parameters of its old start and of its old end on the new curve, in the order the new curve runs through them.
/// Over it the new curve and the curve of every lane are defined, and the curve of every lane lies in the domain of
/// the offset of its face (`faces`, `index` by their IDs) within the tolerance of the edge
/// ([`Surface::holds_pcurve`]): an edge that runs on beyond its old end along its curve in the parameter plane runs
/// past no pole of its faces, where that curve leaves the surface.
///
/// # Errors
/// [`SkinError::Collapses`] where they pass each other or fall together; [`SkinError::EdgeLost`] where a curve is not
/// defined over the range, or the curve of a lane leaves the domain of its surface.
fn new_range(
    edge: EdgeRef<'_>,
    image: Image,
    plan: &EdgePlan,
    vertices: &BTreeMap<VertexId, &VertexPlan>,
    gaps: &Gaps,
    (faces, index): (&[(FaceId, FacePlan)], &BTreeMap<FaceId, usize>),
) -> Result<(f64, f64), SkinError> {
    let on = |end: usize, vertex: Option<VertexRef<'_>>| {
        vertex.map_or(plan.at[end], |v| vertices[&gaps.node_of(v.id())].on[&(image, end)].1)
    };
    // The vertices around the gaps: none for those of a met pair, whose edge is a ring.
    let [start, end] = gaps.ends(edge);
    let mut ends = (on(0, start), on(1, end));
    // An edge that starts and ends at one vertex goes once around from there.
    let closed = match (start, end) {
        (Some(a), Some(b)) => a.id() == b.id(),
        _ => false,
    };
    if closed {
        ends.1 = ends.0 + (plan.at[1] - plan.at[0]);
    }
    let (lo, hi) = plan.ordered_range(ends).ok_or(SkinError::Collapses(edge.id()))?;
    let defined = |range: Option<Range>| {
        range.is_some_and(|r| {
            compare_parameters(r.lo(), lo) != Comparison::Greater && compare_parameters(r.hi(), hi) != Comparison::Less
        })
    };
    let surface_of = |lane: LaneId| &faces[index[&edge.world().lane(lane).face().id()]].1.surface;
    let whole = defined(plan.curve.domain(lo, hi).range)
        && plan.lanes.iter().all(|(lane, pcurve)| {
            defined(pcurve.domain(lo, hi).range) && surface_of(*lane).holds_pcurve(pcurve, (lo, hi), plan.tol)
        });
    if !whole {
        return Err(SkinError::EdgeLost(edge.id()));
    }
    // An edge no longer than its tolerance has no length left.
    let length = plan.curve.length(lo, hi).map_err(|_| SkinError::EdgeLost(edge.id()))?;
    match classify(length, plan.tol) {
        Comparison::Greater => Ok((lo, hi)),
        Comparison::Less | Comparison::Within => Err(SkinError::Collapses(edge.id())),
    }
}

/// The tolerance of the new edge `plan`, the image of the edge `along`, over its new range `range`: its own, raised
/// where the range reaches beyond the old ends of the edge (`at`) to how far curves part there that lie on each other
/// over the edge:
///
/// - the curve of each lane, on the surface `surface_of` gives for the lane, and the new curve;
/// - the curve of each lane of the edge, on its own face, and the curve of the edge. The image stands on the curve in
///   the parameter plane, and one fitted over the edge says nothing about the edge beyond its ends.
///
/// Whether the world can store it is decided with every tolerance of the plan.
///
/// # Preconditions
/// `plan` is an image, no branch: `at` is the old range of the edge, in the direction of the new curve.
///
/// # Cost
/// Nothing where the range stays within the old one; else per lane and end it reaches beyond two measures of the
/// deviation ([`GeometricAlgorithmsCurve::deviation_on_surface`]).
fn run_on_tolerance<'a>(
    along: &Reaching<'_, '_>,
    plan: &EdgePlan,
    (lo, hi): (f64, f64),
    surface_of: impl Fn(LaneId) -> &'a Surface,
) -> f64 {
    let [t0, t1] = plan.at;
    let beyond = [(lo, t0), (t1, hi)]
        .into_iter()
        .filter(|&(a, b)| compare_parameters(a, b) == Comparison::Less);
    let mut tol = plan.tol;
    for (a, b) in beyond {
        for (id, pcurve) in &plan.lanes {
            tol = larger_tolerance(tol, plan.curve.deviation_on_surface(surface_of(*id), pcurve, a, b));
        }
        for lane in along
            .edge
            .lanes()
            .filter(|lane| plan.lanes.iter().any(|(id, _)| *id == lane.id()))
        {
            let own = along
                .curve()
                .deviation_on_surface(lane.face().surface(), along.pcurve(lane), a, b);
            tol = larger_tolerance(tol, own);
        }
    }
    tol
}

/// See [`crate::OperationsWorld::offset_faces`].
pub(crate) fn offset_faces(
    world: &mut World,
    faces: &[FaceId],
    distance: f64,
    name: impl Fn(SkinCell<'_>) -> Name,
) -> Result<Vec<Skin>, SkinError> {
    let mut plans = Vec::new();
    let lost = lost_at_rim(world, faces, distance);
    let kept: Vec<FaceId> = faces.iter().copied().filter(|face| !lost.contains(face)).collect();
    for piece in connected(world, &kept) {
        let plan = planned(world, &piece, &vec![FaceImage::offset(distance); piece.len()])?;
        // A sheet of no face is none: where every face vanishes, the first gap is the failure.
        if let Some(why) = plan.nothing_left() {
            return Err(why);
        }
        plans.push(plan);
    }
    let skins: Vec<Skin> = plans
        .iter()
        .map(|plan| built(world, plan, BodyKind::Sheet, &name))
        .collect();
    faces_hold(world, skins.iter())?;
    for skin in &skins {
        separate_pinches(world, skin.body);
    }
    Ok(skins)
}

/// The faces among `faces`, offset by one distance `distance` as sheets, that keep no region on their offset and leave
/// no gap in it, because they lie at its rim: their neighbours keep the images of the edges they shared, which are the
/// rim of the offset there. The faces turned inside out everywhere by the distance
/// ([`FaceImage::inverts`]) are taken by their connected pieces ([`connected`]), and a piece goes
/// where each of these holds:
///
/// | Condition | Otherwise |
/// |---|---|
/// | an edge of the piece lies at the rim of the faces: it has one face among them | the piece is a gap inside the sheet, which the faces around it close ([`gap`]) |
/// | every edge between the piece and a face that stays keeps its image on that face ([`EdgeKind::Image`]: the two are tangent along it) | the face that stays would end where its offset meets that of the piece, and there is none |
/// | those edges are one run, at each vertex of which the faces that stay are joined by edges of their own ([`one_run`]) | faces on different sides of the piece would have to meet across it |
///
/// The offset of the faces is then that of the others alone. Where nothing of a connected piece of `faces` would stay,
/// none of its faces is returned: the offset fails with the first of them.
///
/// # Preconditions
/// The faces are named once each.
///
/// # Cost
/// O(1) per face where none is turned inside out. Otherwise the image of every face and O(lanes of the faces).
fn lost_at_rim(world: &World, faces: &[FaceId], distance: f64) -> BTreeSet<FaceId> {
    let image = FaceImage::offset(distance);
    let inverted: Vec<FaceId> = faces
        .iter()
        .copied()
        .filter(|&face| image.inverts(world.face(face)))
        .collect();
    let mut lost = BTreeSet::new();
    if inverted.is_empty() {
        return lost;
    }
    let index: BTreeMap<FaceId, usize> = faces.iter().enumerate().map(|(k, &f)| (f, k)).collect();
    let moving: Vec<Moving> = faces.iter().map(|&f| Moving::of(world.face(f), &image)).collect();
    for piece in connected(world, &inverted) {
        let edges: BTreeSet<EdgeId> = piece
            .iter()
            .flat_map(|&face| world.face(face).edges().map(|edge| edge.id()))
            .collect();
        let at_rim = |edge: &EdgeId| lanes_in(world.edge(*edge), &index).len() == 1;
        // The lanes of the faces that stay on the edges they share with the piece.
        let shared: Vec<LaneRef<'_>> = edges
            .iter()
            .flat_map(|&edge| lanes_in(world.edge(edge), &index))
            .filter(|lane| !piece.contains(&lane.face().id()))
            .collect();
        let stays = |edge: EdgeRef<'_>| kind_along(edge, &index, &moving) == Some(EdgeKind::Image);
        if edges.iter().any(at_rim)
            && !shared.is_empty()
            && shared.iter().all(|lane| stays(lane.edge()))
            && one_run(&shared, &index, &piece)
        {
            lost.extend(piece);
        }
    }
    lost
}

/// Whether the lanes `shared` of faces beside the faces `piece` lie on one run of edges, along which their faces are
/// one side: two of them that end at one vertex are joined there where their faces are one face, or are joined over
/// edges at the vertex between faces of the skin (`index` by their IDs) outside `piece`.
///
/// # Preconditions
/// At least one lane; none of them is of a face of `piece`.
///
/// # Cost
/// O(lanes² + lanes · edges at their vertices).
fn one_run(shared: &[LaneRef<'_>], index: &BTreeMap<FaceId, usize>, piece: &[FaceId]) -> bool {
    let mut runs = DisjointSets::new(shared.len());
    let mut vertices: Vec<VertexRef<'_>> = shared.iter().flat_map(|lane| lane.edge().vertices()).collect();
    vertices.sort_unstable_by_key(|vertex| vertex.id());
    vertices.dedup_by_key(|vertex| vertex.id());
    for vertex in vertices {
        let mut sides = DisjointSets::new(index.len());
        for edge in vertex.edges() {
            let mut beside = lanes_in(edge, index)
                .into_iter()
                .map(|lane| lane.face().id())
                .filter(|face| !piece.contains(face));
            if let Some(first) = beside.next() {
                for other in beside {
                    sides.union(index[&first], index[&other]);
                }
            }
        }
        let here: Vec<usize> = (0..shared.len())
            .filter(|&k| shared[k].edge().vertices().any(|v| v.id() == vertex.id()))
            .collect();
        for (at, &a) in here.iter().enumerate() {
            for &b in &here[at + 1..] {
                let [fa, fb] = [a, b].map(|k| index[&shared[k].face().id()]);
                if sides.find(fa) == sides.find(fb) {
                    runs.union(a, b);
                }
            }
        }
    }
    runs.groups().len() == 1
}

/// The first of the faces given in `images`, each with its image, whose image folds over itself
/// ([`AnalysisWorld::fold_check_faces`]); none where none does.
///
/// # Preconditions
/// The loops of the images bound a region.
///
/// # Cost
/// [`AnalysisWorld::fold_check_faces`] for the images, in one call.
fn first_folded(world: &World, images: &[(FaceId, FaceId)]) -> Option<FaceId> {
    let asked: Vec<FaceId> = images.iter().map(|&(_, new)| new).collect();
    let folds: BTreeSet<FaceId> = world
        .fold_check_faces(&asked)
        .into_iter()
        .filter_map(|error| match error {
            DeepCheckError::FaceFolds { face, .. } => Some(face),
            _ => None,
        })
        .collect();
    images.iter().find(|(_, new)| folds.contains(new)).map(|&(old, _)| old)
}

/// Checks that the skins `skins`, as they were built, close at their vertices ([`Skin::apart`]) and that no face of
/// them folds over itself ([`Skin::folded`]): sheets, and the
/// patch of a body at distance 0 ([`patched`]) before its other checks. The fold check takes points in a face, which
/// only loops that bound a region have, so the loops of the faces it asks are asked first
/// ([`AnalysisFaceRef::loop_crossings`]): those whose image may fold ([`Skin::foldable_images`]). The loops of the
/// other faces are those of the plan, which the full check of the feature asks; the skin of a solid asks them all
/// ([`Skin::invalid_region`]).
///
/// # Errors
/// [`SkinError::VertexSplits`] with the first vertex at which a skin does not close, else [`SkinError::LoopsPass`] with
/// the first face given whose image may fold and has loops that cross, else
/// [`SkinError::SurfaceEnds`] with the first face given whose image folds, both in the order of the skins and their
/// faces; every skin is removed then.
///
/// # Cost
/// Per changed face whose image may fold [`AnalysisFaceRef::loop_crossings`], and the fold check of those faces of
/// all skins in one call.
pub(crate) fn faces_hold<'a>(
    world: &mut World,
    skins: impl Iterator<Item = &'a Skin> + Clone,
) -> Result<(), SkinError> {
    let failure = match skins.clone().find_map(|skin| skin.apart) {
        Some(vertex) => Some(SkinError::VertexSplits(vertex)),
        None => {
            let asked: Vec<(FaceId, FaceId)> = skins
                .clone()
                .flat_map(|skin| skin.foldable_images(world).copied())
                .collect();
            let crossed = asked
                .iter()
                .find(|(_, new)| !world.face(*new).loop_crossings().is_empty());
            match crossed {
                Some(&(old, _)) => Some(SkinError::LoopsPass(old)),
                None => first_folded(world, &asked).map(SkinError::SurfaceEnds),
            }
        }
    };
    let Some(failure) = failure else {
        return Ok(());
    };
    for skin in skins {
        world.remove_body(skin.body);
    }
    Err(failure)
}

/// The connected pieces of `faces`: two faces are connected that share an edge, directly or over others of `faces`.
/// The faces of a piece in the order given, the pieces in the order of their first faces.
///
/// # Cost
/// O(lanes of the faces · log(faces)).
fn connected(world: &World, faces: &[FaceId]) -> Vec<Vec<FaceId>> {
    let index: BTreeMap<FaceId, usize> = faces.iter().enumerate().map(|(k, &f)| (f, k)).collect();
    let mut sets = DisjointSets::new(faces.len());
    for (k, &face) in faces.iter().enumerate() {
        for lane in world.face(face).lanes() {
            for other in lanes_in(lane.edge(), &index) {
                sets.union(k, index[&other.face().id()]);
            }
        }
    }
    sets.groups_of(faces)
}

/// The skin of all faces of the solid `body`, each under its own image (`image`), as a new solid: the plan
/// ([`planned`]) built ([`built`]), checked for faces apart that cut each other, of which at least one changed
/// ([`changed_faces`]), and for shells turned inside out ([`turned_shells`]). The first step of
/// [`crate::OperationsWorld::offset_solid`], which holds where the raw image keeps the topology of the solid.
///
/// A shell of the image winds around the region it encloses the way its normals point. Where the image of the outer
/// shell points into its region, against the outer shell, the raw image is turned inside out and winds around nothing
/// at least once: nothing is left of the solid. A cavity points into itself in the solid given and in its image alike.
///
/// # Preconditions
/// `body` is a solid; not every image is the identity.
///
/// # Returns
/// The skin; none where nothing is left of the solid: every face vanishes ([`Plan::nothing_left`]), or the image of
/// its outer shell is turned inside out.
///
/// # Errors
/// Those of [`planned`]; [`SkinError::LoopsPass`] with a face that changed whose loops cross or lie on each other in
/// the new solid ([`Skin::invalid_region`]), before any other question of the new solid, each of which takes points in its
/// faces; [`SkinError::SurfaceEnds`] with the first face whose image folds over itself inside its loops
/// ([`Skin::folded`]: a round whose band folds between its supports); [`SkinError::Crosses`] where two faces of the new
/// solid that share no edge and no vertex cut each other;
/// the failure that showed the first gap of the plan where the image of a cavity is turned inside out, or the faces
/// of one shell fall apart into several shells: the skin builds one solid with the shells of the solid given. The
/// world is unchanged then.
///
/// # Cost
/// That of the plan for all faces of the solid, the loops of the faces that changed ([`Skin::invalid_region`]; for the offset
/// of a whole solid, where every face changes, the loop part of the full check over the new solid once more), the fold
/// check of those whose image may fold ([`Skin::folded`]), the check of the changed faces of the new solid against
/// every face of it
/// ([`pm_face_algorithms::FaceAlgorithmsBodyRef::crossing_faces_of`]), and, only where a face vanishes, per shell of
/// the solid and of its image the orientation of the shell ([`FaceAlgorithmsShellRef::points_outward`]): a shell
/// turns only through a face that keeps no region.
pub(crate) fn solid_skin(
    world: &mut World,
    body: BodyId,
    image: impl Fn(FaceId) -> FaceImage,
    name: impl Fn(SkinCell<'_>) -> Name,
) -> Result<Option<Skin>, SkinError> {
    assert!(
        world.body(body).kind() == BodyKind::Solid,
        "the image of a solid is taken of a solid"
    );
    let faces: Vec<FaceId> = world.body(body).faces().map(|f| f.id()).collect();
    let images: Vec<FaceImage> = faces.iter().map(|&face| image(face)).collect();
    let plan = planned(world, &faces, &images)?;
    if plan.nothing_left().is_some() {
        return Ok(None);
    }
    let skin = built(world, &plan, BodyKind::Solid, name);
    if let Some(vertex) = skin.apart {
        world.remove_body(skin.body);
        return Err(SkinError::VertexSplits(vertex));
    }
    // The plan holds every face, edge and vertex where its neighbours put it; faces apart may still run into each
    // other. Such a body is no solid: it is taken back. Two faces that did not change did not cut each other in the
    // solid given.
    let asked: Vec<FaceId> = skin
        .faces
        .iter()
        .filter(|(old, _)| skin.changed.binary_search(old).is_ok())
        .map(|&(_, new)| new)
        .chain(skin.steps.iter().map(|&(_, step)| step))
        .collect();
    // Every question below takes points in the faces of the skin, and a face whose loops cross has no inside.
    if let Some(face) = skin.invalid_region(world) {
        world.remove_body(skin.body);
        return Err(SkinError::LoopsPass(face));
    }
    if let Some(face) = skin.folded(world) {
        world.remove_body(skin.body);
        return Err(SkinError::SurfaceEnds(face));
    }
    let crossing = world.body(skin.body).crossing_faces_of(&asked);
    // In the tests of this crate every answer is compared with the one over all pairs.
    #[cfg(test)]
    assert_eq!(
        crossing,
        world.body(skin.body).crossing_faces(),
        "faces that keep their place do not cut each other"
    );
    if let Some(pair) = crossing {
        let source = |face: FaceId| {
            skin.source(face)
                .expect("every face of the image of a solid is the image of a face or a step face")
        };
        let error = SkinError::Crosses(source(pair.0), source(pair.1));
        world.remove_body(skin.body);
        return Err(error);
    }
    if let Some(face) = unwound(world, skin.faces.iter().copied()) {
        world.remove_body(skin.body);
        return Err(SkinError::LoopsPass(face));
    }
    // A shell turns or falls apart only through a face that keeps no region: without a gap every face lies on its
    // image facing the side it faced, joined to its neighbours as before, and the shells are those of the solid.
    let shells = match plan.gaps.first_cause() {
        Some(_) => turned_shells(world, body, &skin),
        None => Shells::Kept,
    };
    match shells {
        Shells::Kept => Ok(Some(skin)),
        Shells::Nothing => {
            world.remove_body(skin.body);
            Ok(None)
        }
        Shells::Unbuilt => {
            world.remove_body(skin.body);
            Err(plan
                .gaps
                .first_cause()
                .expect("the shells are asked only where a face vanishes"))
        }
    }
}

/// The first face given whose image does not bound its region as the face did: of the pairs `faces` (a face and its
/// image in `world`; faces made one share their image), an image
/// - whose loops wind in sum otherwise along a direction that no pole of its surface closes
///   ([`Surface::is_closed_by_pole`]) than the loops of the faces it is the image of: along such a direction a closed
///   curve keeps its turns while it moves on the surface, so loops that bound a region of it as before wind as before
///   (the side of a column whose start lies in a ball, left open below where the ball is taken away, winds around
///   its surface); along a direction a pole closes the turns say nothing, as a loop that passes over the pole winds
///   once more or once less;
/// - or with more outer loops, more holes or more loops that enclose nothing than those faces: an outer loop turns
///   around what it encloses
///   ([`turn_of`]) counterclockwise seen from the side the face faces (counterclockwise in the parameter plane for a
///   face facing outward, clockwise for one facing inward), so that the face lies inside it, a hole the other way. A
///   loop keeps the region of the face on its left, so a loop that turns the other way bounds what was not the face
///   (the end of a column that vanishes, its loop drawn to the circle where it cuts the ball, bounding the disc of the
///   plane inside the ball from the other side): an outer loop that became a hole. A loop may close and vanish, and
///   none is new, so no kind grows. A loop that does not wind around the surface and turns neither way encloses
///   nothing (its two edges along one arc): it bounds no region. Loops that wind around the surface turn neither way
///   and are none of these. On a surface with a
///   pole the turn says as little as the winding: a hole around one pole is the outer loop of the face around the
///   other;
/// - or without loops on a surface that does not close by itself ([`Surface::closes_by_itself`]): it bounds nothing (a
///   column whose rims at both ends closed and vanished).
///
/// The windings counted the other way where the image faces the other side. None where every image bounds its region
/// as the face did. The checks of a plan see only loops that keep their lanes ([`loop_sides`]); this one sees the loops as
/// they are built, also where edges of a gap are drawn together.
///
/// # Preconditions
/// The faces and their images exist in `world`; the loops of the images are aligned ([`LoopRef::is_aligned`]).
///
/// # Cost
/// Per face and image, per loop its winding ([`LoopRef::winding`]) and its turn: a few evaluations of the curve of
/// each lane in the parameter plane.
pub(crate) fn unwound(world: &World, faces: impl IntoIterator<Item = (FaceId, FaceId)>) -> Option<FaceId> {
    let mut sources: BTreeMap<FaceId, Vec<FaceId>> = BTreeMap::new();
    for (face, image) in faces {
        sources.entry(image).or_default().push(face);
    }
    // Per face the sum of the windings of its loops, and the numbers of its outer loops, of its holes and of its loops
    // that enclose nothing.
    let bounds = |face: FaceRef<'_>| {
        let outer = match face.facing() {
            Facing::Outward => Ordering::Greater,
            Facing::Inward => Ordering::Less,
        };
        face.loops()
            .fold(((0, 0), [0, 0, 0]), |((u, v), [outer_loops, holes, flat]), l| {
                let (du, dv) = l.winding();
                let lanes: Vec<SideLane<'_>> = l
                    .lanes()
                    .map(|lane| {
                        let edge = lane.edge();
                        SideLane {
                            curve: edge.curve(),
                            pcurve: lane.pcurve(),
                            range: (edge.t0(), edge.t1()),
                            along: lane.direction() == Direction::Along,
                            tol: edge.tolerance(),
                        }
                    })
                    .collect();
                let turn = turn_of(&lanes, face.surface());
                let (is_outer, is_hole) = (turn == Some(outer), turn == Some(outer.reverse()));
                let is_flat = turn.is_none() && (du, dv) == (0, 0);
                (
                    (u + du, v + dv),
                    [
                        outer_loops + usize::from(is_outer),
                        holes + usize::from(is_hole),
                        flat + usize::from(is_flat),
                    ],
                )
            })
    };
    sources.into_iter().find_map(|(image, faces)| {
        let image = world.face(image);
        let (now, kinds) = bounds(image);
        let (mut was, mut kinds_were) = ((0, 0), [0, 0, 0]);
        for &face in &faces {
            let face = world.face(face);
            let ((du, dv), kinds) = bounds(face);
            for (sum, kind) in kinds_were.iter_mut().zip(kinds) {
                *sum += kind;
            }
            // Seen from the other side every loop winds the other way.
            was = if face.facing() == image.facing() {
                (was.0 + du, was.1 + dv)
            } else {
                (was.0 - du, was.1 - dv)
            };
        }
        let surface = image.surface();
        let kept = |axis: ParameterAxis, was: i32, now: i32| surface.is_closed_by_pole(axis) || was == now;
        let wound = kept(ParameterAxis::U, was.0, now.0) && kept(ParameterAxis::V, was.1, now.1);
        let poles = surface.is_closed_by_pole(ParameterAxis::U) || surface.is_closed_by_pole(ParameterAxis::V);
        let bounded = poles || kinds.iter().zip(&kinds_were).all(|(now, was)| now <= was);
        let open = image.loops().next().is_none() && !surface.closes_by_itself();
        (open || !(wound && bounded)).then(|| faces[0])
    })
}

/// How the shells of the image of a solid lie against the shells of the solid ([`turned_shells`]).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Shells {
    /// Every shell of the solid has at most one image shell, oriented as it is: the image is a solid.
    Kept,
    /// The image of the outer shell is turned inside out or gone: nothing is left of the solid.
    Nothing,
    /// The image of a cavity is turned inside out, or the faces of a shell fall apart into several shells: the image
    /// is no solid with the shells of the solid, and the skin does not build it.
    Unbuilt,
}

/// How the shells of the image `skin` of the solid `body` lie against those of `body` ([`Shells`]). Each image shell
/// comes from the shell of the face (or of the faces of the step edge) its first face is the image of, and is turned
/// inside out where its normals point the other way than those of that shell
/// ([`FaceAlgorithmsShellRef::points_outward`]). The outer shell of `body` is the one whose normals point out of its
/// region; a cavity's point into it. By the winding numbers, which add:
///
/// | The image of the outer shell | The images of the cavities | The image |
/// |---|---|---|
/// | none, or one turned inside out | any | [`Shells::Nothing`]: it winds around no point at least once |
/// | one, as it was | each none or one, as it was | [`Shells::Kept`] |
/// | one, as it was | one turned inside out, or several of one cavity | [`Shells::Unbuilt`] |
/// | several | any | [`Shells::Unbuilt`] |
///
/// # Preconditions
/// `skin` is the skin of `body`, built in the world as it is.
///
/// # Cost
/// The orientation of every shell of `body` and of the image, each usually one segment against the faces of its
/// shell; O(faces) to map the image shells to their sources.
fn turned_shells(world: &World, body: BodyId, skin: &Skin) -> Shells {
    let outward: BTreeMap<ShellId, bool> = world
        .body(body)
        .shells()
        .map(|shell| (shell.id(), shell.points_outward(None)))
        .collect();
    // Per shell of the solid whether each of its image shells is turned inside out.
    let mut images: BTreeMap<ShellId, Vec<bool>> = BTreeMap::new();
    for shell in world.body(skin.body).shells() {
        let first = shell.faces().next().expect("a shell of a built skin has faces");
        let source = match skin
            .source(first.id())
            .expect("every face of the image of a solid is the image of a face or a step face")
        {
            SkinFace::Image(face) => world.face(face).shell().id(),
            SkinFace::Step(edge) => world
                .edge(edge)
                .faces()
                .next()
                .expect("a step edge lies between two faces")
                .shell()
                .id(),
        };
        images
            .entry(source)
            .or_default()
            .push(outward[&source] != shell.points_outward(None));
    }
    let outer: &[bool] = outward
        .iter()
        .find(|&(_, &out)| out)
        .and_then(|(shell, _)| images.get(shell))
        .map_or(&[], Vec::as_slice);
    let cavities_kept = outward
        .iter()
        .filter(|&(_, &out)| !out)
        .all(|(shell, _)| matches!(images.get(shell).map(Vec::as_slice), None | Some([false])));
    match (outer, cavities_kept) {
        ([] | [true], _) => Shells::Nothing,
        ([false], true) => Shells::Kept,
        ([false], false) | ([_, _, ..], _) => Shells::Unbuilt,
    }
}

/// The faces of the plan whose image differs from the face as a point set, ascending: those whose image is not the
/// identity, and those with a vertex, or an edge without vertices, that is not its own image. A vertex is its own image
/// where every face at it is a face of the plan, which a face that vanishes is not, whose image is the identity, and
/// no gap takes it from its place ([`Gaps::takes`]: drawn to a node by an edge that collapses between two corners, or
/// met with another); an edge without vertices where both its faces are such faces. A face whose image is the
/// identity keeps its surface; where its vertices and its edges without vertices stay as well, each of its edges is
/// the image of itself between the same points, and the face is the set of points it was. A face beside one that
/// vanishes, or at an end of an edge that collapses, has such a vertex and is changed: it meets new neighbours there.
///
/// # Cost
/// O(lanes of the faces · faces at a vertex · log faces), no geometry.
fn changed_faces(world: &World, plan: &Plan) -> Vec<FaceId> {
    let unmoved: BTreeSet<FaceId> = plan
        .faces
        .iter()
        .filter(|(_, face)| face.identity)
        .map(|&(id, _)| id)
        .collect();
    let own_image = |vertex: VertexRef<'_>| {
        !plan.gaps.takes(vertex.id()) && vertex.faces().all(|face| unmoved.contains(&face.id()))
    };
    let stays = |face: FaceRef<'_>| {
        unmoved.contains(&face.id())
            && face.lanes().all(|lane| {
                let edge = lane.edge();
                match (edge.start(), edge.end()) {
                    (None, None) => edge.lanes().all(|other| unmoved.contains(&other.face().id())),
                    (start, end) => [start, end].into_iter().flatten().all(own_image),
                }
            })
    };
    let changed: BTreeSet<FaceId> = plan
        .faces
        .iter()
        .map(|&(id, _)| id)
        .filter(|&id| !stays(world.face(id)))
        .collect();
    changed.into_iter().collect()
}

/// Builds the body of `plan`, of the kind `kind`: a new body with the topology of the faces the plan was made for, on
/// its geometry. A face that vanishes in the plan ([`gap`]) has no image, nor have the edges of a disk; the vertices it
/// draws together have the points of their node, and the two edges of a face of two edges (a band, a lens) are one
/// edge, on which the lane of the face across the edge of the higher ID runs against that of the face across the
/// other; a vertex of a lens that carries no shape then goes ([`merged_at`]). A loop of a face all of whose lanes lie
/// on edges of a gap, the inner face of an annulus, is replaced by the new edges of its node that bound the face, each
/// running against its lane in the face across it. A blend keeps its record where the image carries its section
/// ([`FacePlan::blend`]), with the names of the images of the supports and the sides of the contacts that remain.
///
/// # Preconditions
/// The world is the one the plan was made in, unchanged in those faces since; a solid is built of all faces of a
/// solid.
///
/// # Cost
/// O(objects of the faces).
pub(crate) fn built(world: &mut World, plan: &Plan, kind: BodyKind, name: impl Fn(SkinCell<'_>) -> Name) -> Skin {
    Trace::span(Span::SkinBuild, Module::Operations, || {
        let changed = changed_faces(world, plan);
        // Everything is known: the body is built.
        let body = world.add_body(kind, name(SkinCell::Body));
        let shell = world.add_shell(body);
        let mut vertices = Vec::with_capacity(plan.vertices.len());
        let mut vertex_of: BTreeMap<(VertexId, usize), VertexId> = BTreeMap::new();
        for (id, vertex) in &plan.vertices {
            for (k, &(point, tol)) in vertex.points.iter().enumerate() {
                let new = world.add_vertex(point, Some(floored_tolerance(tol)), None);
                vertex_of.insert((*id, k), new);
                vertices.push((*id, new));
            }
        }
        let vertex_plans: BTreeMap<VertexId, &VertexPlan> = plan.vertices.iter().map(|(id, v)| (*id, v)).collect();
        // The new vertex at which the end `end` of the image `image` lies, at the node of the old vertex `old`.
        let at = |old: Option<VertexRef<'_>>, image: Image, end: usize| {
            old.map(|v| {
                let node = plan.gaps.node_of(v.id());
                vertex_of[&(node, vertex_plans[&node].on[&(image, end)].0)]
            })
        };
        let mut edges = Vec::with_capacity(plan.edges.len());
        let mut edge_of: BTreeMap<Image, EdgeId> = BTreeMap::new();
        // The images of edges that join the images of their two faces, as the edges joined them.
        let mut joins: BTreeSet<Image> = BTreeSet::new();
        let mut lane_plans: BTreeMap<LaneId, (&PCurve, &EdgePlan, Image)> = BTreeMap::new();
        for ((image, edge), &(lo, hi)) in plan.edges.iter().zip(&plan.ranges) {
            let old = world.edge(image.edge());
            // The image of a smooth edge joins the offsets of its two faces as they joined. An image of a step
            // borders the step face across a sharp edge, and the image of an edge with one face in the skin joins
            // nothing yet. The edge a face of two edges draws them into joins two faces that were no neighbours, where
            // they cut each other: it is sharp, and no side of a blend across it holds.
            let band = plan.gaps.drawn_into(image.edge()).is_some();
            let joined = matches!(image, Image::Of(_)) && edge.lanes.len() == FACES_OF_A_JOIN && !band;
            if joined {
                joins.insert(*image);
            }
            let smooth = old.is_smooth() && joined;
            let [start, end] = plan.gaps.ends(old);
            let (start, end) = (at(start, *image, 0), at(end, *image, 1));
            let (start, end) = if edge.reversed { (end, start) } else { (start, end) };
            let new = world.add_edge(edge.curve.clone(), lo, hi, start, end, Some(edge.tol), None);
            world.edge_mut(new).set_smooth(smooth);
            for (lane, pcurve) in &edge.lanes {
                lane_plans.insert(*lane, (pcurve, edge, *image));
            }
            edge_of.insert(*image, new);
            edges.push((image.edge(), new));
        }
        // The edges between the points of a vertex, and per lane into a vertex those after it in its face, in the order
        // of the loop: the edge, its direction there and its curve on the offset of the face.
        let mut corner_of: BTreeMap<(VertexId, usize), EdgeId> = BTreeMap::new();
        let mut after: BTreeMap<LaneId, Vec<(EdgeId, Direction, &PCurve)>> = BTreeMap::new();
        // Per old loop all of whose lanes lie on edges of a gap, the new edges of the loop that replaces it, likewise.
        let mut around: BTreeMap<LoopId, Vec<(EdgeId, Direction, &PCurve)>> = BTreeMap::new();
        for (id, vertex) in &plan.vertices {
            for (k, corner) in vertex.corners.iter().enumerate() {
                let (from, to) = (vertex_of[&(*id, corner.ends[0])], vertex_of[&(*id, corner.ends[1])]);
                let new = world.add_edge(
                    corner.curve.clone(),
                    corner.range.0,
                    corner.range.1,
                    Some(from),
                    Some(to),
                    Some(corner.tol),
                    None,
                );
                corner_of.insert((*id, k), new);
            }
            // The new edges of the vertex hung at `hang`, each with its curve on the offset of the face.
            let hung_at = |hang: Hang| -> Vec<(usize, &PCurve)> {
                vertex
                    .corners
                    .iter()
                    .enumerate()
                    .flat_map(|(k, corner)| corner.faces.iter().map(move |face| (k, face)))
                    .filter(|(_, (_, at, _))| *at == hang)
                    .map(|(k, (_, _, pcurve))| (k, pcurve))
                    .collect()
            };
            let hangs: BTreeSet<Hang> = vertex
                .corners
                .iter()
                .flat_map(|corner| corner.faces.iter().map(|(_, hang, _)| *hang))
                .collect();
            // Per new edge its direction in the loop of a face it hangs in after a lane.
            let mut directions: BTreeMap<usize, Direction> = BTreeMap::new();
            for &hang in &hangs {
                let Hang::After(lane) = hang else { continue };
                // From the end of the lane, each edge from where the one before it ended.
                let (_, _, image) = lane_plans[&lane];
                // The end of the new edge of the lane where the lane ends: the image is that of the plan.
                let (_, end) = lane_end(world.lane(lane), true, &BTreeSet::new(), &plan.gaps);
                let path = after.entry(lane).or_default();
                for (k, direction, pcurve) in vertex.path(vertex.on[&(image, end)].0, hung_at(hang)) {
                    directions.insert(k, direction);
                    path.push((corner_of[&(*id, k)], direction, pcurve));
                }
            }
            // A loop of new edges only: each runs against its run in the loop of the face across it, which hangs it
            // after a lane, and the others follow it.
            for &hang in &hangs {
                let Hang::Around(old) = hang else { continue };
                let rest = hung_at(hang);
                let (first, _) = rest[0];
                let across = *directions
                    .get(&first)
                    .expect("a new edge of an inner loop has a face with a corner across it");
                let ends = vertex.corners[first].ends;
                let start = if across == Direction::Along { ends[1] } else { ends[0] };
                let path = around.entry(old).or_default();
                for (k, direction, pcurve) in vertex.path(start, rest) {
                    path.push((corner_of[&(*id, k)], direction, pcurve));
                }
            }
        }
        // Per face its loops on the image and the side of a blend on each of their lanes.
        let mut loops_of: BTreeMap<FaceId, (Vec<LoopSpec>, Vec<Option<BlendSide>>)> = BTreeMap::new();
        for (id, face) in &plan.faces {
            let old = world.face(*id);
            // Only a Lane that still joins the Face to its support can carry a side of the blend.
            let mut sides: Vec<Option<BlendSide>> = Vec::new();
            let loops: Vec<LoopSpec> = plan
                .gaps
                .loops_of(old)
                .into_iter()
                .map(|lane_loop| {
                    let mut lanes = Vec::new();
                    // A loop all of whose lanes lie on edges of a gap is replaced by the new edges of its node.
                    for &(corner, direction, pcurve) in around.get(&lane_loop[0].r#loop().id()).into_iter().flatten() {
                        lanes.push(LaneSpec {
                            edge: corner,
                            direction,
                            pcurve: pcurve.clone(),
                        });
                        sides.push(None);
                    }
                    // An edge of a gap is drawn together: the lane before it is followed by the one after it. A ring
                    // drawn into another lies on the new edge of that one. A loop between a met pair is a loop per
                    // ring.
                    for lane in lane_loop
                        .into_iter()
                        .filter(|lane| !plan.gaps.holds_edge(lane.edge().id()))
                    {
                        let (pcurve, edge, image) = lane_plans[&lane.id()];
                        lanes.push(LaneSpec {
                            edge: edge_of[&image],
                            direction: new_direction(lane, image, edge),
                            pcurve: pcurve.clone(),
                        });
                        sides.push(lane.blend_side().filter(|_| joins.contains(&image)));
                        for &(corner, direction, pcurve) in after.get(&lane.id()).into_iter().flatten() {
                            lanes.push(LaneSpec {
                                edge: corner,
                                direction,
                                pcurve: pcurve.clone(),
                            });
                            sides.push(None);
                        }
                    }
                    LoopSpec {
                        lanes: crate::align::chained(world, &face.surface, face.facing, lanes),
                    }
                })
                // A loop of a ring that closes on the face is gone: the face covers the side beyond it.
                .filter(|spec| !spec.lanes.is_empty())
                .collect();
            // Faces made one over the band their open rings bound together are the face of the lowest ID among them,
            // with all their loops.
            let entry = loops_of.entry(plan.gaps.merged_into(*id).unwrap_or(*id)).or_default();
            entry.0.extend(loops);
            entry.1.extend(sides);
        }
        let mut made = Vec::with_capacity(plan.faces.len());
        let mut new_of: BTreeMap<FaceId, FaceId> = BTreeMap::new();
        let mut renamed: Vec<(Name, Name)> = Vec::with_capacity(plan.faces.len());
        for (id, face) in &plan.faces {
            let Some((loops, sides)) = loops_of.remove(id) else {
                continue;
            };
            let old = world.face(*id);
            let (facing, source) = (face.facing, old.name().clone());
            let blend = face.blend(old, &plan.gaps, |lane| {
                lane_plans
                    .get(&lane.id())
                    .is_some_and(|(_, edge, image)| edge.span.is_none() && joins.contains(image))
            });
            let new_name = name(SkinCell::Face(*id, &source));
            renamed.push((source, new_name.clone()));
            let new = world.add_face(shell, face.surface.clone(), facing, new_name, blend, loops);
            if world.face(new).blend().is_some() {
                world.face_mut(new).set_blend_sides(&sides);
            }
            new_of.insert(*id, new);
        }
        // A blend kept records the faces of its edge by the names they had.
        let kept: Vec<FaceId> = new_of.values().copied().collect();
        world.rename_blend_edges(&kept, BlendEdge::renaming(&renamed));
        for (id, _) in &plan.faces {
            let new = new_of[&plan.gaps.merged_into(*id).unwrap_or(*id)];
            made.push((*id, new));
        }
        let mut steps = Vec::with_capacity(plan.steps.len());
        for step in &plan.steps {
            let source = world.edge(step.edge).name().cloned();
            let loops: Vec<LoopSpec> = step
                .loops
                .iter()
                .map(|lanes| {
                    let lanes = lanes
                        .iter()
                        .map(|(edge, direction, pcurve)| LaneSpec {
                            edge: match edge {
                                StepEdge::Image(image) => edge_of[image],
                                StepEdge::Corner(vertex, k) => corner_of[&(*vertex, *k)],
                            },
                            direction: *direction,
                            pcurve: pcurve.clone(),
                        })
                        .collect();
                    LoopSpec {
                        lanes: crate::align::chained(world, &step.surface, step.facing, lanes),
                    }
                })
                .collect();
            let new = world.add_face(
                shell,
                step.surface.clone(),
                step.facing,
                name(SkinCell::Step(step.edge, source.as_ref())),
                None,
                loops,
            );
            steps.push((step.edge, new));
        }
        // A new vertex covers the ends of the curves of its edges and of their curves on the faces. Each of those lies
        // within the tolerance of its edge of the curve, whose end lies within the planned tolerance of the point: the
        // vertex takes the largest distance measured, which is at most their sum where the plan closes.
        let mut apart = None;
        for &(old, new) in &vertices {
            let vertex = world.vertex(new);
            let deviation = vertex.deviation();
            let bound = vertex.tolerance()
                + vertex
                    .edges()
                    .fold(0.0, |most, edge| larger_tolerance(most, edge.tolerance()));
            let closes = compare_exact(
                deviation,
                bound,
                "a measured deviation against the bound the tolerances of its objects give, as the full check compares",
            ) != Ordering::Greater;
            if closes {
                world.vertex_mut(new).raise_tol(deviation);
            } else {
                apart = apart.or(Some(old));
            }
        }
        world.regroup_shells(body);
        let mut skin = Skin {
            body,
            faces: made,
            steps,
            edges,
            vertices,
            points: vertex_of.into_iter().collect(),
            corners: corner_of.into_iter().collect(),
            changed,
            apart,
        };
        // The vertices of a lens drawn together to one edge, and the images of the vertices that split a run at a pole
        // only for the parameter plane: their two edges are one wherever the curves of their lanes can run through
        // them now. A vertex the solid keeps split elsewhere (at a control place of the course of a round) stays.
        let lenses = plan
            .edges
            .iter()
            .filter(|(image, _)| plan.gaps.drawn_into(image.edge()).is_some())
            .flat_map(|(image, _)| {
                world
                    .edge(edge_of[image])
                    .vertices()
                    .map(|v| v.id())
                    .collect::<Vec<_>>()
            });
        let at_poles = skin
            .vertices
            .iter()
            .filter(|&&(old, _)| {
                let old = world.vertex(old);
                old.carries_no_shape() && old.lies_on_a_pole()
            })
            .map(|&(_, new)| new);
        // The point of a gap around which two faces alone lie splits the one edge between them.
        let of_gaps = skin
            .vertices
            .iter()
            .filter(|&&(old, _)| plan.gaps.node(world, old).is_drawn())
            .map(|&(_, new)| new);
        let shapeless: BTreeSet<VertexId> = lenses.chain(at_poles).chain(of_gaps).collect();
        merged_at(world, &mut skin, &shapeless);
        made_one(world, &mut skin);
        skin
    })
}

/// Merges the faces of the new body of `skin` across its new edges between two points of a vertex that run between two
/// faces on one surface facing one side: two faces that are one face of the image, joined by the split of a vertex
/// along a curve on their surface ([`split`]), are one face, and that edge goes with the edges it split where they
/// run on through its ends ([`crate::merge::merge_faces_along`]). One face that lay around a node twice, joined to
/// itself so, has that edge in one loop on both sides: a slit, which goes ([`World::remove_slit`]), and with it the
/// two points where they carry no shape then ([`merged_at`]). The maps of `skin` name the face and the edges that are
/// left, and lose the edges between the two and the vertices that are gone.
///
/// # Cost
/// Per new edge between points of a vertex its two faces; per merge that of [`crate::merge::merge_faces_along`], per
/// slit O(length of its loop).
fn made_one(world: &mut World, skin: &mut Skin) {
    let slits: Vec<EdgeId> = skin
        .corners
        .iter()
        .map(|&(_, edge)| edge)
        .filter(|&edge| world.edge(edge).is_slit())
        .collect();
    if !slits.is_empty() {
        let ends: BTreeSet<VertexId> = slits
            .iter()
            .flat_map(|&edge| world.edge(edge).vertices().map(|v| v.id()).collect::<Vec<_>>())
            .collect();
        for &edge in &slits {
            world.remove_slit(edge);
        }
        skin.corners.retain(|(_, edge)| !slits.contains(edge));
        merged_at(world, skin, &ends);
    }
    let joining: Vec<EdgeId> = skin
        .corners
        .iter()
        .map(|&(_, edge)| edge)
        .filter(|&edge| {
            let faces: Vec<FaceRef<'_>> = world.edge(edge).lanes().map(|lane| lane.face()).collect();
            matches!(faces[..], [a, b] if a.id() != b.id() && a.surface() == b.surface() && a.facing() == b.facing())
        })
        .collect();
    if joining.is_empty() {
        return;
    }
    // The faces across those edges, as they become one, and the edges at their ends, which may run on through them.
    let faces: Vec<FaceId> = skin.faces.iter().map(|&(_, new)| new).collect();
    let index: BTreeMap<FaceId, usize> = faces.iter().enumerate().map(|(k, &f)| (f, k)).collect();
    let mut sets = DisjointSets::new(faces.len());
    for &edge in &joining {
        let lanes: Vec<FaceId> = world.edge(edge).lanes().map(|lane| lane.face().id()).collect();
        if let (Some(&a), Some(&b)) = (index.get(&lanes[0]), index.get(&lanes[1])) {
            sets.union(a, b);
        }
    }
    let around: BTreeMap<VertexId, Vec<EdgeId>> = joining
        .iter()
        .flat_map(|&edge| world.edge(edge).vertices())
        .map(|v| {
            let others = v.edges().map(|e| e.id()).filter(|e| !joining.contains(e));
            (v.id(), others.collect())
        })
        .collect();
    crate::merge::merge_faces_along(world, &joining);
    let mut left: Vec<FaceId> = faces.clone();
    for group in sets.groups() {
        if let Some(&kept) = group
            .iter()
            .map(|&k| &faces[k])
            .find(|&&f| world.faces().try_get(f).is_some())
        {
            for k in group {
                left[k] = kept;
            }
        }
    }
    for (_, new) in &mut skin.faces {
        *new = left[index[new]];
    }
    skin.corners.retain(|(_, edge)| !joining.contains(edge));
    // The edges at a vertex that is gone ran on through it and are one; a run through several such vertices is one
    // edge.
    let runs: Vec<&Vec<EdgeId>> = around
        .iter()
        .filter(|(vertex, _)| world.vertices().try_get(**vertex).is_none())
        .map(|(_, edges)| edges)
        .collect();
    let merged: Vec<EdgeId> = runs
        .iter()
        .copied()
        .flatten()
        .copied()
        .collect::<BTreeSet<_>>()
        .into_iter()
        .collect();
    let place: BTreeMap<EdgeId, usize> = merged.iter().enumerate().map(|(k, &e)| (e, k)).collect();
    let mut sets = DisjointSets::new(merged.len());
    for run in runs {
        for edge in run.iter().skip(1) {
            sets.union(place[&run[0]], place[edge]);
        }
    }
    let mut left_of: BTreeMap<EdgeId, EdgeId> = BTreeMap::new();
    for group in sets.groups_of(&merged) {
        if let Some(&kept) = group.iter().find(|&&e| world.edges().try_get(e).is_some()) {
            left_of.extend(group.iter().map(|&e| (e, kept)));
        }
    }
    let edges = skin.edges.iter_mut().map(|(_, new)| new);
    for edge in edges.chain(skin.corners.iter_mut().map(|(_, new)| new)) {
        *edge = left_of.get(edge).copied().unwrap_or(*edge);
    }
    skin.vertices
        .retain(|&(_, new)| world.vertices().try_get(new).is_some());
    skin.points.retain(|&(_, new)| world.vertices().try_get(new).is_some());
}

/// Merges the two edges at each vertex of `vertices` of the new body of `skin` where the vertex carries no shape: it
/// has no other edge, and both run on one curve between the same two faces ([`crate::merge::merge_edges_at`]), and
/// the curves of the lanes of the edge they become lie in the domains of their surfaces (not where the run passes a
/// pole). The vertices of a lens drawn together to one edge ([`gap`]) are such where no other edge met them: the new
/// edge and the edge between the same two faces beyond the lens are one. So is the image of a vertex that split a run
/// at a pole where the run passes the pole no longer. The maps of `skin` name the edge that is left
/// for both, and lose the vertices that are gone.
///
/// # Cost
/// Per vertex that of the merge: closed forms and a projection, and the loops of the lanes of the edges.
fn merged_at(world: &mut World, skin: &mut Skin, vertices: &BTreeSet<VertexId>) {
    for &vertex in vertices {
        if world.vertices().try_get(vertex).is_none() {
            continue;
        }
        let at: Vec<EdgeId> = world.vertex(vertex).edges().map(|e| e.id()).collect();
        crate::merge::merge_edges_at(world, vertex);
        let left = at.iter().copied().find(|&e| world.edges().try_get(e).is_some());
        for edge in skin
            .edges
            .iter_mut()
            .map(|(_, new)| new)
            .chain(skin.corners.iter_mut().map(|(_, new)| new))
        {
            if world.edges().try_get(*edge).is_none()
                && let Some(left) = left
            {
                *edge = left;
            }
        }
    }
    skin.vertices
        .retain(|&(_, new)| world.vertices().try_get(new).is_some());
    skin.points.retain(|&(_, new)| world.vertices().try_get(new).is_some());
}

#[cfg(test)]
mod tests {
    use std::f64::consts::{PI, TAU};

    use pm_numerics::{sin_cos, sqrt};

    use super::*;

    #[test]
    fn a_skin_may_keep_a_whole_sphere_but_must_drop_a_plane_that_lost_its_last_loop() {
        let mut world = World::new();
        let body = crate::boolean_tests::ball(&mut world, 1, Vec3::ZERO, 10.0);
        let skin = solid_skin(
            &mut world,
            body,
            |_| FaceImage::offset(1.0),
            |_| Name::numbered(None, pm_naming::Token::Body, 2),
        )
        .expect("an offset of the ball")
        .expect("the larger ball");
        let (source, image) = skin.faces[0];
        assert_eq!(world.face(image).loops().count(), 0);
        assert_eq!(skin.invalid_region(&world), None);

        // A cap whose last ring closed has the same empty boundary, but no finite interior.
        let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("perpendicular axes");
        world.face_mut(image).set_surface(Surface::Plane(Plane::new(frame)));
        assert_eq!(skin.invalid_region(&world), Some(source));
    }

    #[test]
    fn a_crease_cut_before_its_plan_is_one_its_plan_does_not_hold() {
        // The bands of a course from 1 to 2 and back, creased by up to 0.083 rad and closed at the ends of their edge,
        // offset outwards: the image under either band lies off the exact offset of the other by about
        // d · (1 − cos 0.083) in the middle. At the distance where that first exceeds four times what a plan may hold,
        // either way, the crease is cut before a plan, and just below it is not; just above it, the plan of the image
        // made anyway does not hold it. Measured: the bound is reached at d = 1.1678, where the plan holds the image to
        // 4.0003·10⁻³, the distance at the places itself.
        let (world, body, edge) = crate::blend_tests::creased_bands();
        let edge = world.edge(edge);
        let faces: Vec<FaceId> = world.body(body).faces().map(|f| f.id()).collect();
        let index: BTreeMap<FaceId, usize> = faces.iter().enumerate().map(|(k, &f)| (f, k)).collect();
        let lanes = lanes_in(edge, &index);
        let lanes = [lanes[0], lanes[1]];
        let of = [0, 1].map(|k| index[&lanes[k].face().id()]);
        let moving_by = |distance: f64| -> Vec<Moving> {
            faces
                .iter()
                .map(|&f| Moving::of(world.face(f), &FaceImage::offset(distance)))
                .collect()
        };
        // The largest distance at a place of the image from the other offset, the smaller of the two ways.
        let off = |moving: &[Moving]| {
            let largest = |lanes: [LaneRef<'_>; 2], pair: [usize; 2]| {
                let places = crease_places(edge, lanes, [&moving[pair[0]], &moving[pair[1]]]).expect("the feet");
                places.iter().fold(0.0, |most, place| {
                    larger_exact(most, place.off, "distances, the largest of which counts")
                })
            };
            smaller_exact(
                largest(lanes, of),
                largest([lanes[1], lanes[0]], [of[1], of[0]]),
                "the largest distances either way, the smaller of which decides",
            )
        };
        let bound = CREASE_PLAN_TERMS * MAX_LOCAL_TOL;
        let (mut below, mut above) = (0.1, 3.0);
        assert!(off(&moving_by(below)) < bound && off(&moving_by(above)) > bound);
        while above - below > 1e-4 * above {
            let middle = 0.5 * (below + above);
            if off(&moving_by(middle)) > bound {
                above = middle;
            } else {
                below = middle;
            }
        }
        let kind = |distance: f64| {
            let moving = moving_by(distance);
            let (places, _) = PlaceImages::along(edge, lanes, [&moving[of[0]], &moving[of[1]]]);
            crease_kind(edge, lanes, [&moving[of[0]], &moving[of[1]]], &places)
        };
        assert_eq!(kind(below), None, "below the bound at {below}");
        assert_eq!(kind(above), Some(EdgeKind::Sharp), "above the bound at {above}");
        // The plan of the image at the distance above: the two offsets over the faces and the feet of the image, as
        // the plan of a skin holds them, and the image on them.
        let moving = moving_by(above);
        let mut needed: Vec<Needed> = moving.iter().map(Needed::of).collect();
        hold_crease(edge, &index, &moving, &mut needed);
        let plans: Vec<(FaceId, FacePlan)> = faces
            .iter()
            .enumerate()
            .map(|(k, &f)| {
                (
                    f,
                    face_plan(f, &moving[k], &needed[k]).expect("an offset over the face"),
                )
            })
            .collect();
        let along = Reaching { edge, grown: None };
        let planned = edge_plan(along, &lanes, EdgeKind::Image, &index, &plans, [&[], &[]], false);
        match planned {
            Ok(planned) => {
                let tol = planned.iter().fold(0.0, |most, (_, plan)| {
                    larger_exact(most, plan.tol, "tolerances, the largest of which is held")
                });
                assert!(!storable(tol), "the plan holds the image to {tol} at {above}");
            }
            Err(error) => assert_eq!(error, SkinError::EdgeLost(edge.id()), "no curve of the feet at {above}"),
        }
    }

    #[test]
    fn an_image_that_runs_on_takes_how_far_a_curve_fitted_over_its_edge_leaves_that_edge() {
        // An edge of the top of a block. Its curve on the top holds over the edge and bends away beyond its end, by 1 at 5
        // from there, as one fitted over the edge may.
        let mut world = World::new();
        let body = crate::boolean_tests::block(&mut world, 1, Vec3::ZERO, Vec3::new(20.0, 10.0, 10.0));
        let (id, top, [t0, t1], line, beside) = {
            let lane = world
                .body(body)
                .faces()
                .find(|f| f.normal(f.inner_point()).coincides(Vec3::Z, 1e-9))
                .and_then(|f| f.lanes().next())
                .expect("a lane of the top");
            let edge = lane.edge();
            let surface = lane.face().surface().clone();
            let d = surface.derivatives(0.0, 0.0, 1);
            let beside = d
                .parameters_of(lane.inward(edge.t1()))
                .expect("a direction of the plane");
            (
                lane.id(),
                surface,
                [edge.t0(), edge.t1()],
                lane.pcurve().clone(),
                beside,
            )
        };
        let far = t1 + 5.0;
        // A cubic runs along a line where its control points lie on it at the means of three knots each.
        let knots = [vec![t0; 4], vec![t1], vec![far; 4]].concat();
        let knots = pm_geometry::KnotVector::new(3, knots, false).expect("two spans");
        let points = vec![
            line.eval(t0),
            line.eval((t0 + t0 + t1) / 3.0),
            line.eval((t0 + t1 + far) / 3.0),
            line.eval((t1 + far + far) / 3.0),
            line.eval(far) + beside,
        ];
        let bent = pm_geometry::NurbsCurve2::new(Arc::new(knots), points, Vec::new()).expect("a cubic");
        let bent = PCurve::Nurbs2(Arc::new(bent));
        world.lane_mut(id).set_pcurve(bent.clone());
        // The top moved up, with its parameters: its image runs along the same curve.
        let raised = top.transformed(&Transform::from_translation(Vec3::Z));
        let plan = EdgePlan {
            curve: Curve::Surface(Arc::new(SurfaceCurve::new(raised.clone(), bent.clone()))),
            at: [t0, t1],
            lanes: vec![(id, bent)],
            reversed: false,
            span: None,
            around: None,
            verify_trim: false,
            tol: LINEAR_RESOLUTION,
        };
        let along = Reaching {
            edge: world.lane(id).edge(),
            grown: None,
        };
        let tol = |range| run_on_tolerance(&along, &plan, range, |_| &raised);
        assert_eq!(tol((t0, t1)), LINEAR_RESOLUTION, "over the edge the curve holds");
        assert!(
            (tol((t0, far)) - 1.0).abs() < 1e-9,
            "beyond, it lies 1 beside the edge at the far end"
        );
        assert!(!storable(tol((t0, far))));
    }

    /// The plan of an edge on the unit circle about z, a branch over one period from 0, followed from `around` where
    /// the branch closes while the edge does not.
    fn on_a_circle(around: Option<f64>, reversed: bool) -> EdgePlan {
        let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
        EdgePlan {
            curve: Curve::Circle(Circle::new(frame, 1.0)),
            at: [0.0, 0.0],
            lanes: Vec::new(),
            reversed,
            span: Some((0.0, TAU)),
            around,
            verify_trim: false,
            tol: LINEAR_RESOLUTION,
        }
    }

    #[test]
    fn only_a_proven_trim_can_keep_a_branch_with_an_excess_beyond_its_ends() {
        let mut world = World::new();
        let body = crate::boolean_tests::block(&mut world, 1, Vec3::ZERO, Vec3::new(2.0, 1.0, 1.0));
        let side = face_facing(&world, body, -Vec3::Y);
        let top = face_facing(&world, body, Vec3::Z);
        let [a, b] = lanes_between(&world, side, top).map(|lane| lane.id());
        let plane = |normal| {
            Surface::Plane(Plane::new(
                Frame::new(Vec3::ZERO, normal, Vec3::X).expect("perpendicular axes"),
            ))
        };
        let planes = [plane(Vec3::Z), plane(-Vec3::Y)];
        let surface = |lane| &planes[usize::from(lane == b)];
        let path = |slope| PCurve::Line2(pm_geometry::Line2::new(Vec2::ZERO, Vec2::new(1.0, slope)));
        let mut plan = EdgePlan {
            curve: Curve::Line(Line::new(Vec3::ZERO, Vec3::X)),
            at: [0.0, 2.0],
            lanes: vec![(a, path(0.0)), (b, path(MAX_LOCAL_TOL))],
            reversed: false,
            span: Some((0.0, 2.0)),
            around: None,
            verify_trim: true,
            tol: LINEAR_RESOLUTION,
        };
        for _ in 0..2 {
            let tol = plan.trimmed_tolerance((0.0, 0.5), surface).expect("both Lanes hold");
            assert!((0.5 * MAX_LOCAL_TOL..=MAX_LOCAL_TOL).contains(&tol));
            assert_eq!(plan.trimmed_tolerance((0.0, 2.0), surface), None);
            plan.lanes.swap(0, 1);
        }
    }

    #[test]
    fn an_end_of_an_edge_on_a_closed_branch_lies_in_the_turn_the_edge_reaches_it_in() {
        // An edge along the circle, followed from the parameter 2: its start lies before 2, its end after it. The
        // parameter 6 as its start is the one a turn back, the parameter 1 as its end the one a turn on.
        let along = on_a_circle(Some(2.0), false);
        assert_eq!(along.in_turn(0, 1.0), 1.0);
        assert_eq!(along.in_turn(0, 6.0), 6.0 - TAU);
        assert_eq!(along.in_turn(1, 3.0), 3.0);
        assert_eq!(along.in_turn(1, 1.0), 1.0 + TAU);
        // Against the circle its start lies after 2 and its end before it.
        let against = on_a_circle(Some(2.0), true);
        assert_eq!(against.in_turn(0, 3.0), 3.0);
        assert_eq!(against.in_turn(0, 1.0), 1.0 + TAU);
        assert_eq!(against.in_turn(1, 1.0), 1.0);
        assert_eq!(against.in_turn(1, 6.0), 6.0 - TAU);
        // A branch that does not close keeps the parameter.
        assert_eq!(on_a_circle(None, false).in_turn(0, 6.0), 6.0);
    }

    #[test]
    fn a_crossing_has_a_zone_also_where_the_surfaces_touch() {
        let tol = 1e-5;
        // At a large angle the zone of the first order: 1e-5 / 0.5 = 2e-5, which the bend changes by 4e-11 only.
        assert!(on_crossing(1.99e-5, 0.5, 0.1, tol));
        assert!(!on_crossing(2.01e-5, 0.5, 0.1, tol));
        // Where they touch, the zone of the second order: √(2 · 1e-5 / 0.2) = 0.01.
        assert!(on_crossing(0.0099, 0.0, 0.2, tol));
        assert!(!on_crossing(0.0101, 0.0, 0.2, tol));
        // Between, the root of 1e-5 − 1e-3 · x − 0.1 · x² = 0: x = 2 · 1e-5 / (√(1e-6 + 4e-6) + 1e-3) = 0.00618.
        let x = 2.0 * tol / (sqrt(1e-6 + 4e-6) + 1e-3);
        assert!((x - 0.00618).abs() < 1e-5, "{x}");
        assert!(on_crossing(0.99 * x, 1e-3, 0.2, tol));
        assert!(!on_crossing(1.01 * x, 1e-3, 0.2, tol));
        // Neither parting nor bending apart, they lie on each other within the tolerance there.
        assert!(on_crossing(1.0, 0.0, 0.0, tol));
    }

    #[test]
    fn a_point_before_the_start_of_the_period_has_the_parameter_of_the_end_it_is() {
        // The point of the circle 0.3 before the start of its period: as the start of the edge it lies at −0.3, as
        // its end a turn on; on a branch that does not close it is the foot in the range.
        let (sin, cos) = sin_cos(-0.3);
        let point = Vec3::new(cos, sin, 0.0);
        let plan = on_a_circle(Some(2.0), false);
        let (start, off) = at_point(&plan, 0, point, None).expect("on the circle");
        assert!((start + 0.3).abs() < 1e-12 && off < 1e-12, "{start} {off}");
        let (end, off) = at_point(&plan, 1, point, None).expect("on the circle");
        assert!((end - (TAU - 0.3)).abs() < 1e-12 && off < 1e-12, "{end} {off}");
        let (foot, _) = at_point(&on_a_circle(None, false), 0, point, None).expect("on the circle");
        assert!((foot - (TAU - 0.3)).abs() < 1e-12, "{foot}");
    }

    #[test]
    fn lanes_of_two_loops_cross_where_their_curves_cross_and_not_where_they_touch() {
        let circle = |x: f64| {
            Curve::Circle(Circle::new(
                Frame::new(Vec3::new(x, 0.0, 0.0), Vec3::Z, Vec3::X).expect("a frame"),
                1.0,
            ))
        };
        let pcurve = PCurve::Line2(pm_geometry::Line2::new(Vec2::ZERO, Vec2::X));
        let lane = |curve: &'static Curve, range: (f64, f64)| SideLane {
            curve,
            pcurve: Box::leak(Box::new(pcurve.clone())),
            range,
            along: true,
            tol: LINEAR_RESOLUTION,
        };
        let leaked = |x: f64| -> &'static Curve { Box::leak(Box::new(circle(x))) };
        let (ring, crossing, touching, away) = (leaked(0.0), leaked(1.5), leaked(2.0), leaked(3.0));
        let whole = (0.0, TAU);
        // Two rings that cross, twice; rings apart; rings that touch in one point; a ring on itself.
        assert!(lanes_cross(&[vec![lane(ring, whole)], vec![lane(crossing, whole)]]));
        assert!(!lanes_cross(&[vec![lane(ring, whole)], vec![lane(away, whole)]]));
        assert!(!lanes_cross(&[vec![lane(ring, whole)], vec![lane(touching, whole)]]));
        assert!(!lanes_cross(&[vec![lane(ring, whole)], vec![lane(ring, whole)]]));
        // The other loop in two lanes: the crossings lie on the second, at the angles ±acos(−0.75) of its circle; an
        // arc that ends before them crosses nothing.
        assert!(lanes_cross(&[
            vec![lane(ring, whole)],
            vec![lane(crossing, (0.0, 2.0)), lane(crossing, (2.0, TAU))]
        ]));
        assert!(!lanes_cross(&[
            vec![lane(ring, whole)],
            vec![lane(crossing, (0.0, 2.0))]
        ]));
        // Lanes of one loop are not asked against each other, and one loop alone crosses nothing.
        assert!(!lanes_cross(&[vec![lane(ring, whole), lane(crossing, whole)]]));
        assert!(!lanes_cross(&[]));
    }

    /// The way the loop along the straight chords between `corners`, each run from its corner to the next and the
    /// last one back to the first, turns on `surface`. A corner given as a pair lets the chord that ends there end at
    /// its first place and the next begin at its second: a curve moved by a period, or the two places of a pole.
    fn turn_along(surface: &Surface, corners: &[(Vec2, Vec2)]) -> Option<Ordering> {
        let curve = Curve::Line(Line::new(Vec3::ZERO, Vec3::X));
        let chords: Vec<PCurve> = (0..corners.len())
            .map(|k| {
                let (from, to) = (corners[k].1, corners[(k + 1) % corners.len()].0);
                PCurve::Line2(pm_geometry::Line2::new(from, to - from))
            })
            .collect();
        let lanes: Vec<SideLane<'_>> = chords
            .iter()
            .map(|pcurve| SideLane {
                curve: &curve,
                pcurve,
                range: (0.0, 1.0),
                along: true,
                tol: LINEAR_RESOLUTION,
            })
            .collect();
        turn_of(&lanes, surface)
    }

    #[test]
    fn a_loop_turns_the_way_it_runs_around_what_it_encloses() {
        let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
        let plane = Surface::Plane(Plane::new(frame));
        let at = |u: f64, v: f64| (Vec2::new(u, v), Vec2::new(u, v));
        let square = [at(0.0, 0.0), at(1.0, 0.0), at(1.0, 1.0), at(0.0, 1.0)];
        assert_eq!(turn_along(&plane, &square), Some(Ordering::Greater));
        let backward: Vec<_> = square.iter().rev().copied().collect();
        assert_eq!(turn_along(&plane, &backward), Some(Ordering::Less));
        // A loop that encloses no area has no turn.
        assert_eq!(turn_along(&plane, &[at(0.0, 0.0), at(1.0, 0.0)]), None);
    }

    #[test]
    fn the_turn_of_a_loop_does_not_depend_on_the_period_its_curves_lie_in() {
        // The same square on a cylinder, its second chord one period on: the special case against the general one.
        let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
        let cylinder = Surface::Cylinder(pm_geometry::Cylinder::new(frame, 10.0));
        let at = |u: f64, v: f64| (Vec2::new(u, v), Vec2::new(u, v));
        let on = |turns: f64| (Vec2::new(1.0, 0.0), Vec2::new(1.0 + turns * TAU, 0.0));
        let back = |turns: f64| (Vec2::new(1.0 + turns * TAU, 1.0), Vec2::new(1.0, 1.0));
        let general = turn_along(&cylinder, &[at(0.0, 0.0), on(0.0), back(0.0), at(0.0, 1.0)]);
        assert_eq!(general, Some(Ordering::Greater));
        assert_eq!(
            turn_along(&cylinder, &[at(0.0, 0.0), on(1.0), back(1.0), at(0.0, 1.0)]),
            general
        );
        // A loop once around the cylinder encloses nothing.
        let around = [(Vec2::new(TAU, 0.0), Vec2::new(0.0, 0.0)), at(TAU / 2.0, 0.0)];
        assert_eq!(turn_along(&cylinder, &around), None);
    }

    #[test]
    fn a_loop_through_a_pole_runs_along_the_side_of_the_parameter_plane_there() {
        // A triangle on a sphere: along the equator, up a meridian to the north pole, down another. At the pole the
        // loop goes from one meridian to the other without an edge, along the side v = π/2.
        let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
        let sphere = Surface::Sphere(pm_geometry::Sphere::new(frame, 10.0));
        let at = |u: f64, v: f64| (Vec2::new(u, v), Vec2::new(u, v));
        let pole = (Vec2::new(1.0, TAU / 4.0), Vec2::new(0.0, TAU / 4.0));
        assert_eq!(
            turn_along(&sphere, &[at(0.0, 0.0), at(1.0, 0.0), pole]),
            Some(Ordering::Greater)
        );
    }

    #[test]
    fn the_room_of_a_face_covers_at_most_a_period_of_its_surface() {
        // A band of a sphere of radius 10 about its equator, with a room of 1 beside it: a tenth of a radian either
        // way, a little more along u at its rims, where the circles of latitude are shorter.
        let sphere = Surface::Sphere(pm_geometry::Sphere::new(
            Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel"),
            10.0,
        ));
        let held = |min: Vec2, max: Vec2| Needed::over(Box2::new(min, max));
        let band = held(Vec2::new(0.2, -0.3), Vec2::new(1.0, 0.3)).widened(&sphere, 1.0);
        assert!(
            (band.max.y - 0.4).abs() < 1e-4 && (band.min.y + 0.4).abs() < 1e-4,
            "{band:?}"
        );
        assert!(
            band.min.x < 0.1 && band.min.x > 0.05 && band.max.x > 1.1 && band.max.x < 1.15,
            "{band:?}"
        );
        // The general case told the room; a face up to a pole is the special one: a step along u has no length there,
        // the room along u has no bound, and the box is one turn about the middle of what was held.
        let cap = held(Vec2::new(0.2, 0.5), Vec2::new(1.0, std::f64::consts::FRAC_PI_2)).widened(&sphere, 1.0);
        assert!((cap.max.x - cap.min.x - TAU).abs() < 1e-12, "{cap:?}");
        assert!(((cap.min.x + cap.max.x) / 2.0 - 0.6).abs() < 1e-12, "{cap:?}");
        assert!((cap.min.y - 0.4).abs() < 1e-4, "{cap:?}");
        // A plane has no period: its room is the room.
        let flat = Surface::Plane(Plane::new(
            Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel"),
        ));
        let wide = held(Vec2::new(0.0, 0.0), Vec2::new(100.0, 1.0)).widened(&flat, 1.0);
        assert!(
            (wide.max.x - 101.0).abs() < 1e-4 && (wide.min.x + 1.0).abs() < 1e-4,
            "{wide:?}"
        );
    }

    #[test]
    fn the_parts_of_a_face_lie_in_its_box_in_one_copy_of_the_parameter_plane() {
        // A band of a sphere of radius 10 about its equator, almost once around: with a room of 1 its box is one turn
        // about the middle of what is held.
        let sphere = Surface::Sphere(pm_geometry::Sphere::new(
            Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel"),
            10.0,
        ));
        let band = || Needed::over(Box2::new(Vec2::new(0.0, -0.3), Vec2::new(6.2, 0.3)));
        // The general case: every part and its room lie in the box, the part in its room, each widened as the box.
        let in_box = |needed: &Needed, part: Box2| {
            let (window, parts) = needed.widened_parts(&sphere, 1.0);
            for (held, with_room) in &parts {
                assert!(
                    window.contains(with_room.min) && window.contains(with_room.max),
                    "{with_room:?}"
                );
                assert!(
                    with_room.contains(held.min) && with_room.contains(held.max),
                    "{held:?} in {with_room:?}"
                );
            }
            let corners = needed.region.corners();
            let (bare, reach) = (
                sphere.parameter_reach(corners, LINEAR_RESOLUTION),
                sphere.parameter_reach(corners, 1.0 + LINEAR_RESOLUTION),
            );
            let widened = |by: Vec2| Box2::new(part.min - by, part.max + by);
            (window, parts, widened(bare), widened(reach))
        };
        let own = Box2::new(Vec2::new(0.0, -0.3), Vec2::new(6.2, 0.3));
        let (window, parts, held, _) = in_box(&band(), own);
        assert!(
            (window.min.x - (3.1 - PI)).abs() < 1e-12 && (window.max.x - (3.1 + PI)).abs() < 1e-12,
            "{window:?}"
        );
        // The room of the band covers the turn; the band itself does not, and stays where it is.
        assert_eq!(parts, vec![(held, window)]);
        // A place inside the band adds no part.
        let mut inside = band();
        inside.hold(Vec2::new(3.0, 0.0));
        assert_eq!(inside.parts.len(), 1);
        // A place in the copy a turn before the band lies a turn on, at 2π − 2, with its room.
        let mut below = band();
        let place = Vec2::new(-2.0, -0.5);
        below.hold(place);
        let (_, parts, held, with_room) = in_box(&below, Box2::from_point(place));
        let on = |b: Box2| b.translated(Vec2::new(TAU, 0.0));
        let near = |a: Box2, b: Box2| (a.min - b.min).length() < 1e-12 && (a.max - b.max).length() < 1e-12;
        assert!(
            parts
                .iter()
                .any(|&(part, room)| near(part, on(held)) && near(room, on(with_room))),
            "{parts:?}"
        );
        // The box moved with what is held, and the band is now split at its end: all of it is still held.
        let band_width: f64 = parts
            .iter()
            .filter(|(part, _)| part.min.y < -0.2)
            .map(|(part, _)| part.max.x - part.min.x)
            .sum();
        assert!((band_width - 6.2).abs() < 1e-5, "{parts:?}");
        // A piece of a new edge across the end of the box is split there, the piece beyond at its start, with the
        // room that goes with each.
        let mut beyond = band();
        let piece = Box2::new(Vec2::new(6.0, 0.4), Vec2::new(6.5, 0.5));
        beyond.add(piece);
        let (window, parts, held, with_room) = in_box(&beyond, piece);
        assert!(
            held.min.x < window.max.x && held.max.x > window.max.x,
            "{held:?} within {window:?}"
        );
        let of_piece: Vec<(Box2, Box2)> = parts.into_iter().filter(|(part, _)| part.min.y > 0.35).collect();
        assert_eq!(of_piece.len(), 2, "{of_piece:?}");
        assert_eq!((of_piece[0].0.min.x, of_piece[0].0.max.x), (held.min.x, window.max.x));
        assert_eq!(
            (of_piece[0].1.min.x, of_piece[0].1.max.x),
            (with_room.min.x, window.max.x)
        );
        assert_eq!((of_piece[1].0.min.x, of_piece[1].1.min.x), (window.min.x, window.min.x));
        assert!((of_piece[1].0.max.x - (held.max.x - TAU)).abs() < 1e-12, "{of_piece:?}");
        assert!(
            (of_piece[1].1.max.x - (with_room.max.x - TAU)).abs() < 1e-12,
            "{of_piece:?}"
        );
    }

    /// The lanes of the faces across the two rings of the band `band`, each on its ring, the ring of the lower ID
    /// first.
    fn across_band(world: &World, band: FaceId) -> [LaneRef<'_>; 2] {
        let mut edges: Vec<EdgeRef<'_>> = world.face(band).lanes().map(|lane| lane.edge()).collect();
        edges.sort_by_key(|edge| edge.id());
        let rings: [EdgeRef<'_>; 2] = edges.try_into().expect("a band between two rings has two edges");
        rings.map(|edge| {
            edge.lanes()
                .find(|lane| lane.face().id() != band)
                .expect("a ring of a band has a face across it")
        })
    }

    /// The image of a face across a band: the top (a plane) offset by `top`, the wall at rest.
    fn top_moved(face: FaceRef<'_>, top: f64) -> FaceImage {
        match face.surface() {
            Surface::Plane(_) => FaceImage::offset(top),
            _ => FaceImage::identity(),
        }
    }

    #[test]
    fn both_rings_retreat_when_the_supports_move_past_the_round_centres() {
        let mut world = World::new();
        let body = crate::boolean_tests::column(&mut world, 1, 0.0, 0.0, 10.0, 0.0, 10.0);
        crate::boolean_tests::name_all(&mut world);
        let rim = world
            .body(body)
            .edges()
            .find(|e| e.is_ring() && e.curve().eval(0.0).z > 5.0)
            .expect("top rim")
            .id();
        crate::blend_tests::fillet(&mut world, body, &[(vec![rim], 2.0)]).expect("round the rim");
        let band = world
            .body(body)
            .faces()
            .find(|f| f.blend().is_some())
            .expect("the torus")
            .id();
        let lanes = across_band(&world, band);
        // The Torus touches the top at radius 8 and the column at height 8. At an inward
        // offset of 3 the new rim has both radius and height 7, inside both rings.
        for (offset, inside) in [(3.0, false), (-1.0, false), (-2.0, false), (-3.0, true)] {
            let pair = lanes.map(|lane| Moving::of(lane.face(), &FaceImage::offset(offset)));
            let moving = [&pair[0], &pair[1]];
            assert_eq!(
                MeetingSide::of(lanes, moving) == MeetingSide::Inside,
                inside,
                "{offset}"
            );
            assert_eq!(images_meet(lanes, moving), Some(true), "{offset}");
        }
    }

    #[test]
    fn the_faces_across_a_band_meet_only_where_both_grew_over_it() {
        // The chamfer 1 × 1 on the rim of the hole of radius 5 in the block 40 × 40 × 20, the top raised by 3: the top
        // at z = 23 and the wall of the hole meet in the circle of radius 5 there, inside the ring of the top (radius
        // 6) and above the ring of the wall (z = 19): both grew over the chamfer. Lowered by 3 instead, the top meets
        // the wall at z = 17, below the ring of the wall, on the wall itself: no meeting over the band.
        let mut world = World::new();
        let (_, band) = crate::blend_tests::chamfered_hole(&mut world, 1.0);
        let lanes = across_band(&world, band);
        for (top, meet) in [(3.0, Some(true)), (-3.0, Some(false))] {
            let moving = lanes.map(|lane| Moving::of(lane.face(), &top_moved(lane.face(), top)));
            assert_eq!(images_meet(lanes, [&moving[0], &moving[1]]), meet, "{top}");
        }
        // The column of radius 5 and height 10 moved inwards by 6 everywhere: the start and the end across its side
        // are parallel and do not meet at all.
        let mut world = World::new();
        let body = crate::boolean_tests::column(&mut world, 1, 0.0, 0.0, 5.0, 0.0, 10.0);
        let side = world
            .body(body)
            .faces()
            .find(|f| matches!(f.surface(), Surface::Cylinder(_)))
            .expect("the side")
            .id();
        let lanes = across_band(&world, side);
        let moving = lanes.map(|lane| Moving::of(lane.face(), &FaceImage::offset(-6.0)));
        assert_eq!(images_meet(lanes, [&moving[0], &moving[1]]), Some(false));
    }

    #[test]
    fn the_shells_of_a_skin_without_gaps_are_those_of_the_solid() {
        // The special case of the check of the shells: a skin without a gap keeps them. Against the check itself on
        // the cube of 20 with a cubic cavity, moved inwards by 1 (two shells) and outwards by 1.
        for distance in [-1.0, 1.0] {
            let mut world = World::new();
            let body = crate::boolean_tests::block(&mut world, 1, Vec3::ZERO, Vec3::new(20.0, 20.0, 20.0));
            let tool =
                crate::boolean_tests::block(&mut world, 2, Vec3::new(8.0, 8.0, 8.0), Vec3::new(12.0, 12.0, 12.0));
            let hollow = crate::boolean::boolean(&mut world, body, &[tool], crate::BoolOp::Subtract)
                .expect("a cavity")
                .bodies[0];
            let faces: Vec<FaceId> = world.body(hollow).faces().map(|f| f.id()).collect();
            let plan = planned(&world, &faces, &vec![FaceImage::offset(distance); faces.len()]).expect("a plan");
            assert_eq!(plan.gaps.first_cause(), None, "no gap");
            let skin = built(&mut world, &plan, BodyKind::Solid, |_| {
                Name::numbered(None, pm_naming::Token::Body, 9)
            });
            assert_eq!(world.body(skin.body).shells().count(), 2);
            assert_eq!(turned_shells(&world, hollow, &skin), Shells::Kept, "{distance}");
        }
    }

    #[test]
    fn a_face_grows_over_the_face_across_its_lane_to_a_point_off_its_own_side() {
        // The top of the chamfered hole lies outside its ring of radius 6 about (20, 20) at z = 20, raised by 3. From
        // the image of the place (26, 20) of the ring, a point towards the hole is one the top grows to, one on the
        // ring within the tolerance as well; one outside, over the top itself, is not.
        let mut world = World::new();
        let (_, band) = crate::blend_tests::chamfered_hole(&mut world, 1.0);
        let lane = across_band(&world, band)
            .into_iter()
            .find(|lane| matches!(lane.face().surface(), Surface::Plane(_)))
            .expect("the top across the band");
        let moving = Moving::of(lane.face(), &FaceImage::offset(3.0));
        let edge = lane.edge();
        let t = edge
            .curve()
            .project(Vec3::new(26.0, 20.0, 20.0), edge.t0(), edge.t1())
            .0;
        let uv = lane.pcurve().eval(t);
        let grows = |p: Vec3| MeetingSide::Beyond.reaches(lane, &moving, t, uv, p, LINEAR_RESOLUTION);
        assert!(grows(Vec3::new(25.0, 20.0, 23.0)), "towards the hole");
        assert!(grows(Vec3::new(26.0, 20.0, 23.0)), "on the ring");
        assert!(!grows(Vec3::new(27.0, 20.0, 23.0)), "over the top");
        let trims = |p: Vec3| MeetingSide::Inside.reaches(lane, &moving, t, uv, p, LINEAR_RESOLUTION);
        assert!(!trims(Vec3::new(25.0, 20.0, 23.0)));
        assert!(trims(Vec3::new(26.0, 20.0, 23.0)));
        assert!(trims(Vec3::new(27.0, 20.0, 23.0)));
    }

    #[test]
    fn a_place_lies_beyond_a_ring_on_the_side_away_from_its_face_or_on_it() {
        // The top of the chamfered hole lies outside its ring of radius 6 about (20, 20) at z = 20, raised by 3: a
        // place of its image inside the ring is beyond it, one outside is not, one on it is. The wall lies below its
        // ring at z = 19: above it is beyond.
        let mut world = World::new();
        let (_, band) = crate::blend_tests::chamfered_hole(&mut world, 1.0);
        let lanes = across_band(&world, band);
        for lane in lanes {
            let face = lane.face();
            let moving = Moving::of(face, &top_moved(face, 3.0));
            let plan = face_plan(
                face.id(),
                &moving,
                &Needed {
                    room: 3.0,
                    ..Needed::of(&moving)
                },
            )
            .expect("an offset over the face");
            // The place of the image over the point `p` of the surface of the face, which may lie beside the face.
            let around = face.uv_box();
            let room = Vec2::new(5.0, 5.0);
            let at = |p: Vec3| {
                face.surface()
                    .project(p, Box2::new(around.min - room, around.max + room))
                    .0
                    + plan.shift
            };
            let beyond = |p: Vec3| MeetingSide::Beyond.at_ring(lane, &plan, at(p), LINEAR_RESOLUTION);
            let inside = |p: Vec3| MeetingSide::Inside.at_ring(lane, &plan, at(p), LINEAR_RESOLUTION);
            match face.surface() {
                Surface::Plane(_) => {
                    assert!(beyond(Vec3::new(25.0, 20.0, 20.0)), "inside the ring");
                    assert!(beyond(Vec3::new(26.0, 20.0, 20.0)), "on the ring");
                    assert!(!beyond(Vec3::new(30.0, 20.0, 20.0)), "outside the ring, on the top");
                    assert!(!inside(Vec3::new(25.0, 20.0, 20.0)));
                    assert!(inside(Vec3::new(26.0, 20.0, 20.0)));
                    assert!(inside(Vec3::new(30.0, 20.0, 20.0)));
                }
                _ => {
                    assert!(!beyond(Vec3::new(25.0, 20.0, 10.0)), "on the wall");
                    assert!(beyond(Vec3::new(25.0, 20.0, 19.5)), "above the ring of the wall");
                    assert!(inside(Vec3::new(25.0, 20.0, 10.0)));
                    assert!(!inside(Vec3::new(25.0, 20.0, 19.5)));
                }
            }
        }
    }

    #[test]
    fn a_point_on_the_line_of_a_lane_beyond_a_corner_lies_on_the_side_the_other_lane_tells() {
        // A lane of 10 along the line `curve`, with its curve `pcurve` in the plane, in its direction.
        fn side_lane((curve, pcurve): &(Curve, PCurve)) -> SideLane<'_> {
            SideLane {
                curve,
                pcurve,
                range: (0.0, 10.0),
                along: true,
                tol: LINEAR_RESOLUTION,
            }
        }
        // A face on the plane z = 0, facing +z, with a corner of its loop at the origin: the lane before it arrives
        // along +x, the face to its left (+y). The lane after it leaves along −y (a turn away from the face: the
        // face covers three quarters around the corner) or along +y (a turn towards it: one quarter).
        let plane = Surface::Plane(Plane::new(
            Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel"),
        ));
        let flat = |v: Vec3| Vec2::new(v.x, v.y);
        let lane = |start: Vec3, direction: Vec3| {
            (
                Curve::Line(Line::new(start, direction)),
                PCurve::Line2(pm_geometry::Line2::new(flat(start), flat(direction))),
            )
        };
        let before = lane(Vec3::new(-10.0, 0.0, 0.0), Vec3::X);
        let side = |after: Vec3, p: Vec3| {
            let after = lane(Vec3::ZERO, after);
            side_of(
                &[side_lane(&before), side_lane(&after)],
                &plane,
                1.0,
                p,
                LINEAR_RESOLUTION,
            )
        };
        // The points beside a line, off it by far more than the tolerances, by the corner as both lanes tell it or
        // inside the lane before it.
        let beside = 0.1;
        for (after, inside) in [(-Vec3::Y, Ordering::Greater), (Vec3::Y, Ordering::Less)] {
            // On the line of the lane after the corner, behind it, and on the line of the lane before it, ahead of
            // it: each reads as the points beside it on both sides.
            for (on, across) in [(-after * 5.0, Vec3::X), (Vec3::X * 5.0, Vec3::Y)] {
                assert_eq!(side(after, on), inside, "on a line, the corner turning to {after:?}");
                for off in [beside, -beside] {
                    assert_eq!(
                        side(after, on + across * off),
                        inside,
                        "beside the line, the corner turning to {after:?}"
                    );
                }
            }
            // At the corner itself the point lies on the loop.
            let at = Vec3::new(LINEAR_RESOLUTION, LINEAR_RESOLUTION, 0.0) * 0.5;
            assert_eq!(side(after, at), Ordering::Equal, "at the corner turning to {after:?}");
        }
    }

    /// The two lanes of the edge between the faces `a` and `b`, in the order of the lanes of the edge.
    fn lanes_between(world: &World, a: FaceId, b: FaceId) -> [LaneRef<'_>; 2] {
        let edge = world
            .face(a)
            .lanes()
            .map(|lane| lane.edge())
            .find(|edge| edge.lanes().any(|lane| lane.face().id() == b))
            .expect("an edge between the two faces");
        let lanes: Vec<LaneRef<'_>> = edge.lanes().collect();
        lanes.try_into().expect("an edge between two faces has two lanes")
    }

    /// The face of `body` whose normal at its inner point is `normal`.
    fn face_facing(world: &World, body: BodyId, normal: Vec3) -> FaceId {
        world
            .body(body)
            .faces()
            .find(|face| face.normal(face.inner_point()).coincides(normal, 1e-9))
            .expect("a face of that normal")
            .id()
    }

    /// The image of the face `face` moved by `motion` where it is `moved`, and the identity otherwise.
    fn moved_or_kept(face: FaceRef<'_>, moved: FaceId, motion: &Transform) -> FaceImage {
        if face.id() == moved {
            let image = face
                .surface()
                .set_image(motion, face.inner_point())
                .expect("the image of the surface");
            FaceImage::moved(image.surface)
        } else {
            FaceImage::identity()
        }
    }

    #[test]
    fn an_edge_is_carried_by_the_face_whose_image_of_it_stays_on_the_image_of_the_other() {
        // The side y = 0 of the block 20 × 10 × 10 turned about the vertical through (10, 0, 5), the top at rest:
        // their edge ran along x, and the new one runs in the turned plane, after a quarter turn along y in the plane
        // x = 10. The side carries each place of the edge to a point of the new edge, the tangent to its direction;
        // the top keeps the place, which the turned side has left, and a tangent that runs out of the turned side.
        // Offsets of both faces are the general case of old: both carry the edge within the plane across it, and the
        // first does.
        let mut world = World::new();
        let body = crate::boolean_tests::block(&mut world, 1, Vec3::ZERO, Vec3::new(20.0, 10.0, 10.0));
        let (side, top) = (face_facing(&world, body, -Vec3::Y), face_facing(&world, body, Vec3::Z));
        let lanes = lanes_between(&world, side, top);
        let edge = lanes[0].edge();
        let of_side = lanes
            .iter()
            .position(|lane| lane.face().id() == side)
            .expect("a lane of the side");
        let pivot = Vec3::new(10.0, 0.0, 5.0);
        for angle in [0.3, TAU / 4.0, 2.0, 3.0 * TAU / 4.0] {
            let turn = Transform::from_rotation_about(pivot, Vec3::Z, angle);
            let turned_normal = turn.apply_direction(-Vec3::Y);
            let moving = lanes.map(|lane| Moving::of(lane.face(), &moved_or_kept(lane.face(), side, &turn)));
            let (images, room) = PlaceImages::along(edge, lanes, [&moving[0], &moving[1]]);
            let carried: Vec<Carried> = images
                .iter()
                .map(|images| Carried::at(images, lanes, [&moving[0], &moving[1]], room))
                .collect();
            assert_eq!(Carried::carrier(&carried), of_side, "{angle}");
            for (images, carried) in images.iter().zip(&carried) {
                let old = edge
                    .curve()
                    .derivatives(images.t, 1)
                    .at(1)
                    .normalized()
                    .expect("a tangent");
                let by_side = carried.tangents[of_side].expect("the side carries the edge");
                let by_top = carried.tangents[1 - of_side].expect("the top carries the edge");
                assert!(by_side.coincides(turn.apply_direction(old), 1e-12), "{by_side:?}");
                assert!(by_top.coincides(old, 1e-12), "{by_top:?}");
                let leaves = carried.leaves.map(|leaves| leaves.expect("a direction on both"));
                assert!(leaves[of_side].abs() < 1e-9, "{leaves:?}");
            }
            // Every place has its point: the image of the place under the side, which lies on the new edge, in
            // the turned plane at the height of the top.
            let (points, _) = beside(edge, lanes, [&moving[0], &moving[1]]);
            for (images, point) in images.iter().zip(&points) {
                let point = point.expect("a point beside the place").position;
                let expected = images.points[of_side];
                assert!(point.coincides(expected, 1e-9), "{angle}: {point:?} {expected:?}");
                assert!((point - pivot).dot(turned_normal).abs() < 1e-9 && (point.z - 10.0).abs() < 1e-9);
            }
        }
        let moving = lanes.map(|lane| Moving::of(lane.face(), &FaceImage::offset(2.0)));
        let (images, room) = PlaceImages::along(edge, lanes, [&moving[0], &moving[1]]);
        let carried: Vec<Carried> = images
            .iter()
            .map(|images| Carried::at(images, lanes, [&moving[0], &moving[1]], room))
            .collect();
        assert_eq!(Carried::carrier(&carried), 0);
        let (points, _) = beside(edge, lanes, [&moving[0], &moving[1]]);
        for (images, point) in images.iter().zip(&points) {
            let expected = edge.curve().eval(images.t) + Vec3::new(0.0, -2.0, 2.0);
            let point = point.expect("a point beside the place");
            assert!(
                point.position.coincides(expected, 1e-9),
                "{:?} {expected:?}",
                point.position
            );
        }
    }

    #[test]
    fn an_edge_moves_with_the_face_that_is_shifted_along_the_one_that_stays() {
        // The side of the column of radius 5 shifted by 15 across its axis, its end at rest: the circle between them
        // moves with the side, three radii beside where it was. Both faces carry the tangent alike; the side carries
        // each place onto the end, the end keeps places the shifted side has left. The planes across the old circle,
        // through its old axis, miss the new one at most places.
        let mut world = World::new();
        let body = crate::boolean_tests::column(&mut world, 1, 0.0, 0.0, 5.0, 0.0, 10.0);
        let side = world
            .body(body)
            .faces()
            .find(|face| matches!(face.surface(), Surface::Cylinder(_)))
            .expect("the side")
            .id();
        let end = face_facing(&world, body, Vec3::Z);
        let lanes = lanes_between(&world, side, end);
        let edge = lanes[0].edge();
        let of_side = lanes
            .iter()
            .position(|lane| lane.face().id() == side)
            .expect("a lane of the side");
        let by = Vec3::new(15.0, 0.0, 0.0);
        let shift = Transform::from_translation(by);
        let moving = lanes.map(|lane| Moving::of(lane.face(), &moved_or_kept(lane.face(), side, &shift)));
        let (images, room) = PlaceImages::along(edge, lanes, [&moving[0], &moving[1]]);
        let carried: Vec<Carried> = images
            .iter()
            .map(|images| Carried::at(images, lanes, [&moving[0], &moving[1]], room))
            .collect();
        assert_eq!(Carried::carrier(&carried), of_side);
        let (points, _) = beside(edge, lanes, [&moving[0], &moving[1]]);
        for (images, point) in images.iter().zip(&points) {
            let expected = edge.curve().eval(images.t) + by;
            let point = point.expect("a point beside the place");
            assert!(
                point.position.coincides(expected, 1e-9),
                "{:?} {expected:?}",
                point.position
            );
        }
    }

    #[test]
    fn the_carrier_of_an_edge_is_the_face_that_leaves_the_other_image_least() {
        // The places of an edge by how far each face leaves the image of the other with it: the largest over the
        // places decides, alike within the resolution is the first, and a face without a direction at a place does
        // not carry the edge.
        let place = |tangents: [Option<Vec3>; 2], leaves: [Option<f64>; 2]| Carried {
            tangents,
            normals: [Vec3::Y, Vec3::Z],
            leaves,
        };
        let both = [Some(Vec3::X), Some(Vec3::X)];
        let leaving = |first: f64, second: f64| place(both, [Some(first), Some(second)]);
        assert_eq!(Carried::carrier(&[leaving(0.0, 3.0), leaving(0.0, 1.0)]), 0);
        assert_eq!(Carried::carrier(&[leaving(2.0, 0.0), leaving(0.0, 0.5)]), 1);
        // The largest over the places, not the sum: 2 against 1.5 at their worst.
        assert_eq!(
            Carried::carrier(&[leaving(2.0, 1.5), leaving(0.0, 1.5), leaving(0.0, 1.5)]),
            1
        );
        assert_eq!(Carried::carrier(&[leaving(1.0, 1.0)]), 0);
        assert_eq!(Carried::carrier(&[leaving(1.0, 1.0 - LINEAR_RESOLUTION / 2.0)]), 0);
        let only_second = place([None, Some(Vec3::X)], [None, Some(4.0)]);
        assert_eq!(Carried::carrier(&[leaving(0.0, 9.0), only_second]), 1);
        let only_first = place([Some(Vec3::X), None], [Some(4.0), None]);
        assert_eq!(Carried::carrier(&[leaving(9.0, 0.0), only_first]), 0);
        let neither = place([None, None], [None, None]);
        assert_eq!(Carried::carrier(&[leaving(9.0, 0.0), neither]), 0);
    }

    #[test]
    fn an_edge_keeps_its_direction_along_the_crossing_of_its_faces() {
        // An edge along x between a face up (z) and a face to the front (−y): z × (−y) = x, the edge runs along the
        // product of its normals. Images with the same normals (offsets) keep the direction.
        let before = [Vec3::Z, -Vec3::Y];
        let along = |old: Vec3, images: [Vec3; 2]| kept_direction(old, before, images);
        assert_eq!(along(Vec3::X, before), Some(Vec3::X));
        assert_eq!(along(-Vec3::X, before), Some(-Vec3::X));
        // The front turned by a quarter turn about z faces x: the edge runs along z × x = y. By half a turn it
        // faces y, and the edge runs against where it ran.
        assert_eq!(along(Vec3::X, [Vec3::Z, Vec3::X]), Some(Vec3::Y));
        assert_eq!(along(-Vec3::X, [Vec3::Z, Vec3::X]), Some(-Vec3::Y));
        assert_eq!(along(Vec3::X, [Vec3::Z, Vec3::Y]), Some(-Vec3::X));
        // The general case: the turn of the front by any angle about z, carried by the turn itself.
        for angle in [0.3, 1.2, 2.0, 3.0, 4.5, 6.0] {
            let turn = Transform::from_rotation_about(Vec3::ZERO, Vec3::Z, angle);
            let turned = along(Vec3::X, [Vec3::Z, turn.apply_direction(-Vec3::Y)]).expect("the faces cross");
            assert!(
                turned.coincides(turn.apply_direction(Vec3::X), 1e-12),
                "{angle}: {turned:?}"
            );
        }
        // No crossing tells a direction: faces that touched along the edge, images that touch, or a tangent that
        // has no direction or runs across the product of the normals.
        assert_eq!(kept_direction(Vec3::X, [Vec3::Z, Vec3::Z], [Vec3::Z, Vec3::X]), None);
        assert_eq!(along(Vec3::X, [Vec3::Z, Vec3::Z]), None);
        assert_eq!(along(Vec3::ZERO, before), None);
        assert_eq!(along(Vec3::Y, before), None);
    }
}
