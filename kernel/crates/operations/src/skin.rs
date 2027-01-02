//! The skin of faces: their offset along their normals, each face by its own distance d (one distance for all in the
//! offset of a sheet, the thickness on the kept faces and 0 on the open ones in a hollow), as a new body. The offset
//! keeps the topology and replaces the geometry, in the order of the dimension ([`planned()`]):
//!
//! 1. **Points.** Every new vertex and every new sharp edge is first known by points, each a point at given distances
//!    from the surfaces of the faces ([`MeetingPoint`](pm_geometric_algorithms::MeetingPoint),
//!    [`LiftedCurve`](pm_geometric_algorithms::LiftedCurve)), found from a known point of the old geometry and with no
//!    offset as a surface: per sharp edge the points of its new curve beside the old one ([`beside`]), per corner of a
//!    face at a vertex the point it ends at ([`corner_point`](corner::corner_point)).
//! 2. **Faces.** Every face lies on the offset of its surface, the surface of the points S(u, v) + d · n(u, v)
//!    ([`GeometricAlgorithmsSurface::offset`](pm_geometric_algorithms::GeometricAlgorithmsSurface::offset)), with the
//!    parameters of the surface up to a fixed move; at d = 0 on the surface itself. The offset is taken over the box of
//!    the face, of the points of its vertices and of the curves of its edges moved as their points moved
//!    ([`Needed`](needed::Needed)).
//! 3. **Edges.** Every edge lies where the offsets of its faces meet, on the branch through its points.
//! 4. **Vertices.** Every vertex lies at the point its corners end at, with the parameters of its new edges there.
//!
//! | Edge | Its new curve |
//! |---|---|
//! | on the boundary of the faces (one face) | its image: the curve with the same curve in the parameter plane on the offset of the surface |
//! | between two faces moved by one distance whose images of it agree: they are tangent along it, or the distance is 0 | its image, which is the same on both offsets |
//! | smooth, between two faces moved by different distances (a step) | its image on the offset of each, and between them the step face on the surface their common normal sweeps ([`crate::ruled`]) |
//! | between a face at rest and a face moved on steps ([`FaceImage::on_steps`]), where the side of what the face sweeps bounds the result | a step: the edge itself on the face at rest, its image on the other, and between them the step face on the ruled surface |
//! | sharp | the branch of the intersection of the two offsets through the points of it beside the old edge: towards the convex side the faces grow up to it, towards the concave side they are cut at it |
//!
//! | Vertex | Its new point |
//! |---|---|
//! | all its faces move by one distance and their images of it agree: one normal there, or the distance 0 | its image P + d · n |
//! | otherwise | the point the corners of its faces end at ([`corner_point`](corner::corner_point)), through which every new edge of it runs |
//! | on the boundary of the faces, at a sharp edge | where the offsets of the faces end beside that edge ([`mitre`]): over faces that part the new edge ends in the plane across the old one, and each face has a new edge in that plane between it and its own image of the vertex |
//! | at a step | per corner of a face at a step a point: an edge ends where it meets the image of the step on its face, and where the two edges of a corner end apart, the line between them is an edge of the face and of the step face ([`step_vertex_plan`](step::step_vertex_plan)) |
//! | inside the faces, its corners end at different points | as many points as its corners have, with new edges between them ([`split`]) |
//! | the node of an annulus ([`gap`]) | per corner of a cycle around one ring the point where its edge meets a face around the other, with new edges between them; a loop of a face that lay wholly on a ring is replaced by new edges ([`split`]) |
//!
//! An edge that has to run on beyond its old end to its new vertex runs on along its curve, in the parameter plane as
//! far as the domain of the surface reaches: past a pole it fails. What does not work out fails ([`SkinError`]); the
//! topology changes only at steps, at vertices that split, at a sharp edge that ends at the boundary of the faces,
//! where a face keeps no region on its offset (that face vanishes, and the faces around it close the gap), where an
//! edge collapses at a vertex that carries no shape (the edge goes with that vertex, [`gap`]) or between two corners
//! while each of its faces keeps a region (the edge is drawn to a point, and two faces around it that were not
//! neighbours become neighbours) and where two vertices of three faces have no point and are gone (their edges close to
//! rings, of which each face keeps those that still bound it, [`loop_sides`](loops::loop_sides)). No face appears but
//! the step faces and the mitres that stand beyond the end of a step ([`mitre`]). Of a solid nothing is left where
//! every face vanishes or its image is turned inside out ([`solid_skin`]). The curves of the lanes of every new loop
//! form a chain in the parameter plane, whichever way it winds around the surface ([`chained`](crate::align::chained)).
//! Where it would have to, the plan finds it: an edge that turns around, two loops of a face that cross each other
//! ([`loop_sides`](loops::loop_sides)), and for the offset of a solid two faces apart whose offsets cut each other.
//!
//! The plan of all new geometry is made before the world changes ([`planned()`]), then the body is built from it: a
//! sheet of the faces given, or a solid of all faces of a solid.
//!
//! | Module | Its task |
//! |---|---|
//! | [`image`] | what becomes of a face: its distance, or its image under a local operation |
//! | [`moving`] | a face before its image is a surface: what new points are sought on |
//! | [`gap`] | the faces that keep no region and the edges that collapse, drawn together to nodes and edges |
//! | [`swept`] | the faces at rest that a moved plane sweeps over |
//! | [`lanes`] | the lanes of a new edge and their ends, around the gaps |
//! | [`beside`], [`drawn`] | points of the new edges beside the old ones, and beside the two edges of a band or a lens that vanishes |
//! | [`kind`] | what the new curve of an edge is |
//! | [`corner`], [`vertex`] | where the corners of a vertex end, and its new points |
//! | [`step`], [`mitre`], [`split`] | the vertices with several new points: at a step, at an edge beyond which nothing goes on, and inside the faces |
//! | [`needed`], [`edge`] | the offset of a surface over what is needed of it, and the new edges on it |
//! | [`loops`] | how the loops of an image lie to each other |
//! | [`plan`], [`planned`](mod@planned) | the plan, and the order in which it is made |
//! | [`built`](mod@built) | the body of a plan |
//! | [`shells`] | the skin of a solid, and what tells it from one |
//! | [`rim`], [`outline`], [`reach`], [`wall`] | the wall between the faces of a solid and their images as a set of points: the places on their edges, what edges that have moved bound, how far the images go on beyond the faces, and whether the result holds a point |
//! | [`proof`] | whether solids are what that wall leaves, however they were built |

use crate::product::separate_pinches;
use pm_analysis::DeepCheckError;
use pm_analysis::prelude::*;
use pm_naming::Name;
use pm_numerics::{DisjointSets, compare_exact};
use pm_oriented_geometry::prelude::*;
use pm_topology::{BodyId, BodyKind, EdgeId, EdgeRef, FaceId, LaneRef, VertexId, VertexRef, World};
use std::cmp::Ordering;
use std::collections::{BTreeMap, BTreeSet};

mod arranged;
mod beside;
mod built;
mod corner;
mod drawn;
mod edge;
mod free_end;
mod gap;
mod image;
mod kind;
mod lanes;
mod loops;
#[cfg(test)]
mod met_tests;
mod mitre;
mod moved;
mod moving;
mod needed;
mod outline;
mod plan;
mod planned;
mod proof;
mod reach;
mod rim;
#[cfg(test)]
mod rule_tests;
mod shallow;
mod shells;
mod split;
mod step;
mod swept;
mod vertex;
mod wall;

pub(crate) use arranged::arranged;
pub(crate) use built::built;
pub(crate) use free_end::{Flap, FlapCorner, FlapEdge, FreeEnd, OverEdge, Stem};
pub use image::FaceImage;
use kind::{EdgeKind, kind_along};
use lanes::lanes_in;
pub(crate) use mitre::{Closed, Mitre};
use moving::Moving;
pub(crate) use plan::Plan;
pub(crate) use planned::{Unpatched, patched, planned};
pub(crate) use proof::{Refuted, refuted};
use reach::{Reach, used_up};
pub(crate) use shells::{solid_skin, unwound};

/// Why faces have no offset as sheets ([`crate::OperationsWorld::offset_faces`]).
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum OffsetFacesError {
    /// Nothing is left of the offset: the distance reaches the centres of curvature of every one of the faces
    /// everywhere
    /// ([`inverted_over`](pm_geometric_algorithms::GeometricAlgorithmsSurface::inverted_over)).
    NothingLeft {
        /// The face whose centres lie farthest from it, the first of those given where several do.
        face: FaceId,
        /// How far they lie from it, in mm: from this distance on nothing is left of the offset of these faces to this
        /// side. Below it the offset of this face alone has points; whether another face lies nearer to them is not
        /// asked.
        reach: f64,
    },
    /// The sheets are not built; whether the offset exists is left open.
    Skin(SkinError),
}

impl From<SkinError> for OffsetFacesError {
    fn from(error: SkinError) -> Self {
        OffsetFacesError::Skin(error)
    }
}

/// Why faces have no skin at a distance.
#[derive(Clone, Copy, Debug, PartialEq)]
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
    /// The step face at the smooth edge between faces that move by different distances does not close: its images or
    /// the new edges at its ends do not lie on the surface that the normals along the edge sweep, its images end at one
    /// point, or a corner of it is no edge of exactly two faces.
    Steps(EdgeId),
    /// The two faces of the new solid, which share no edge and no vertex, cut each other: the image of a solid would
    /// run through itself, e.g. where a hole near a wall grows into the offset of the wall. For a solid read by its
    /// pieces also: the first face, where it goes on behind what stands on it, is cut by the second, which did not cut
    /// it before (a ball that comes out through the end of the column standing in it); or a vertex of the first face on
    /// a concave edge has left the side of the second, a face of its piece along the same chain of concave edges, where
    /// that face ends the first under another piece (the corner of a block inside another block, uncovered). Each
    /// named by what it comes from: the image of a face, or the step face at a step edge.
    Crosses(SkinFace, SkinFace),
    /// The new edges of the vertex do not meet in one point, and no rule splits it: a closed fan of three faces, or one
    /// with no triangulation or several in which no face is turned over ([`split`]); for a sheet thickened to both
    /// sides a vertex of its boundary over which one skin has a mitre that is a face of its own ([`mitre`]), whose
    /// corner at the vertex the other skin has no place for. Or a point of the vertex, or an edge between its points,
    /// would need a tolerance above the bound of the world. Or the vertex, the one of the lower ID, met another and is
    /// gone ([`gap`]), and the rings of their edges do not close: one is kept by one of its faces and not by the other,
    /// a face around their lens-shaped hole would be in two parts, or a ring would have to close on a face that stays.
    VertexSplits(VertexId),
    /// The vertex has no point at the distance: on the way out the common point of its three faces met another one they
    /// share, and from there on they share neither, and no rule closes what it leaves. In place of
    /// [`SkinError::VertexSplits`] where the way tells it.
    VertexEnds {
        /// The vertex.
        vertex: VertexId,
        /// How far the face that moves farthest at the vertex has moved when it is gone, in mm; above 0.
        at: f64,
    },
    /// The offsets of two faces that cut into each other end apart at the vertex, where the edge between the two ends
    /// at the boundary of the sheet: the offset of one face ends beside its boundary edge, which leans out of the plane
    /// across the edge, before that of the other, which goes on up to the side over it, in a way [`free_end`] does not
    /// cover. Or the faces of an edge that ends there part, and the wall over the edge meets the wall over a face
    /// beside it again beyond its end ([`mitre`]). The offsets exist; their ends are not covered.
    OverlapsAtRim(VertexId),
    /// Two loops of the face cross each other: some points of one lie on the other side of the other than before and
    /// some do not, so the face keeps a region its loops do not bound. Or they have passed each other everywhere, so
    /// that the face keeps no region, and the faces beside it do not close the gap it leaves ([`gap`]): a face of two
    /// loops that are not rings. Or the face does not bound its region as before ([`unwound`]): its loops wind around
    /// its surface otherwise along a direction no pole closes (the side of a column whose start lies in a ball, left
    /// open below where the ball is taken away), or another number of them turns counterclockwise. Or an edge of a loop
    /// crosses itself, as the outline of a slot does whose wall moves by more than half its width.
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

/// A face of a skin by what it comes from: what a failure names. Ordered by the kind and then by the ID.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum SkinFace {
    /// The image of this face.
    Image(FaceId),
    /// The Face between the two images of an Edge, at a step or on the rim of a thickened sheet.
    Step(EdgeId),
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
/// ([`merged_at`](built::merged_at)). The maps list the objects in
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
    /// allows ([`GeometricAlgorithmsSurface::offset`](pm_geometric_algorithms::GeometricAlgorithmsSurface::offset)):
    /// the offset of a round is compared with the radius of its balls and with the offsets of its supports, and its
    /// band may still fold between them, where the path of the centres bends more tightly than the new radius. Whether
    /// it does so inside the face, the producer does not know: a hole or a mitre may have taken that place out of it.
    /// Asked of the faces whose image may fold ([`Skin::foldable_images`]); the first of them in the order of
    /// [`Skin::faces`].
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

    /// Why the skin is no body by its own faces; none where they hold. Every other question of the new body takes
    /// points in its faces, and a face whose loops cross has no inside, so this one comes first.
    ///
    /// # Returns
    /// [`SkinError::VertexSplits`] with the vertex at which the skin does not close ([`Skin::apart`]), else
    /// [`SkinError::LoopsPass`] with a face whose loops bound no region ([`Skin::invalid_region`]), else
    /// [`SkinError::SurfaceEnds`] with one that folds over itself inside its loops ([`Skin::folded`]).
    ///
    /// # Preconditions
    /// `world` holds the skin as it was built.
    ///
    /// # Cost
    /// That of [`Skin::invalid_region`] and of [`Skin::folded`].
    pub(crate) fn unsound(&self, world: &World) -> Option<SkinError> {
        if let Some(vertex) = self.apart {
            return Some(SkinError::VertexSplits(vertex));
        }
        if let Some(face) = self.invalid_region(world) {
            return Some(SkinError::LoopsPass(face));
        }
        self.folded(world).map(SkinError::SurfaceEnds)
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
    /// ([`Surface::can_fold`](pm_geometry::Surface::can_fold)) and is not proven regular over the range of the face
    /// ([`Surface::is_proven_regular_over`](pm_geometry::Surface::is_proven_regular_over), e.g. an offset surface whose
    /// base stays clear of its centres of curvature there). The others are regular.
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

/// See [`crate::OperationsWorld::offset_faces`].
pub(crate) fn offset_faces(
    world: &mut World,
    faces: &[FaceId],
    distance: f64,
    name: impl Fn(SkinCell<'_>) -> Name,
) -> Result<Vec<Skin>, OffsetFacesError> {
    if let Some((face, reach)) = turned_inside_out(world, faces, distance) {
        return Err(OffsetFacesError::NothingLeft { face, reach });
    }
    let mut plans = Vec::new();
    let lost = lost_at_rim(world, faces, distance);
    let kept: Vec<FaceId> = faces.iter().copied().filter(|face| !lost.contains(face)).collect();
    for piece in connected(world, &kept) {
        let plan = planned(world, &piece, &vec![FaceImage::offset(distance); piece.len()])?;
        // A sheet of no face is none: where every face vanishes, the first gap is the failure.
        if let Some(why) = plan.nothing_left() {
            return Err(why.into());
        }
        if let Some(vertex) = plan.flap() {
            return Err(SkinError::OverlapsAtRim(vertex).into());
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

/// Whether the offset by `distance` turns every one of `faces` inside out everywhere ([`FaceImage::inverts`]), and all
/// the images grow by beyond the faces as well, so that nothing is left of their offset as sheets.
///
/// The offset holds the points at the distance above a place of a face to which no other place of the faces lies
/// nearer. Where the distance passes the centre of curvature at a place, the places beside it along the direction of
/// that curvature lie nearer; where it ends at the centre, the points above the places along that direction are one
/// point. So of a face turned inside out everywhere no part with an area lies on the offset, whatever the other faces
/// are. Only at its rim, where the face has no places beside one, it may hold single points or a line.
///
/// # Returns
/// The face whose centres of curvature lie farthest from it, the first of those given where several do, with how far
/// they lie. None where the distance leaves something of a face, or where that is not known of its surface; also where
/// a shorter one would leave something beyond an edge of a face when it leaves nothing over the face itself: how far
/// they lie is not known then.
///
/// # Cost
/// O(1) per face; for a round one cross section. Where all are turned inside out, the points their edges go to.
fn turned_inside_out(world: &World, faces: &[FaceId], distance: f64) -> Option<(FaceId, f64)> {
    let image = FaceImage::offset(distance);
    let reach = |id: FaceId| {
        let face = world.face(id);
        let far = image.reach_over(face, face.uv_box())?;
        image.inverts(face).then_some((id, far))
    };
    let reaches: Vec<(FaceId, f64)> = faces.iter().map(|&face| reach(face)).collect::<Option<_>>()?;
    let (index, moving) = offset_images(world, faces, distance);
    let grown = Reach::of(world, faces, &index, &moving);
    let grows = |(k, &(id, far)): (usize, &(FaceId, f64))| {
        let face = world.face(id);
        let beyond = image.reach_over(face, grown[k].grown(face, &moving[k]));
        !beyond.is_some_and(|beyond| {
            compare_exact(
                beyond,
                far,
                "one closed form over the face and over a box that holds it: the same number where the box adds \
                 nothing",
            ) == Ordering::Equal
        })
    };
    if reaches.iter().enumerate().any(grows) {
        return None;
    }
    reaches.into_iter().reduce(|most, next| {
        match compare_exact(
            next.1,
            most.1,
            "radii of two faces, the larger of which is told: a tie keeps the first",
        ) {
            Ordering::Greater => next,
            Ordering::Less | Ordering::Equal => most,
        }
    })
}

/// The faces among `faces`, offset by one distance `distance` as sheets, that keep no region on their offset and leave
/// no gap in it, because they lie at its rim: their neighbours keep the images of the edges they shared, which are the
/// rim of the offset there. The faces of whose image nothing is left ([`used_up`]) are taken by their connected pieces
/// ([`connected`]), and a piece goes where each of these holds:
///
/// | Condition | Otherwise |
/// |---|---|
/// | an edge of the piece lies at the rim of the faces: it has one face among them | the piece is a gap inside the sheet, which the faces around it close ([`gap`]) |
/// | every edge between the piece and a face that stays keeps its image on that face ([`EdgeKind::Image`]: the two are tangent along it) | the face that stays would end where its offset meets that of the piece, and there is none |
/// | those edges are one run, at each vertex of which the faces that stay are joined by edges of their own ([`one_run`]) | faces on different sides of the piece would have to meet across it |
///
/// The offset of the faces is then that of the others alone. Where nothing of a connected piece of `faces` would stay
/// while another piece does, none of its faces is returned: the offset fails with the first of them.
///
/// # Preconditions
/// The faces are named once each.
///
/// # Cost
/// O(1) per face where none is turned inside out. Otherwise the image of every face and O(lanes of the faces).
fn lost_at_rim(world: &World, faces: &[FaceId], distance: f64) -> BTreeSet<FaceId> {
    let image = FaceImage::offset(distance);
    let mut lost = BTreeSet::new();
    if !faces.iter().any(|&face| image.inverts(world.face(face))) {
        return lost;
    }
    let (index, moving) = offset_images(world, faces, distance);
    for piece in connected(world, &used_up(world, faces, &index, &moving)) {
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

/// The images of `faces`, all offset by `distance`, with the place of each face among them.
fn offset_images(world: &World, faces: &[FaceId], distance: f64) -> (BTreeMap<FaceId, usize>, Vec<Moving>) {
    let image = FaceImage::offset(distance);
    let index = faces.iter().enumerate().map(|(k, &face)| (face, k)).collect();
    let moving = faces.iter().map(|&face| Moving::of(world.face(face), &image)).collect();
    (index, moving)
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
