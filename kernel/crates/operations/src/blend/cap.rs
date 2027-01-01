//! The cap at an open end of a chain (B4): the faces beyond both supports around the vertex where the chain ends
//! close the wedge of the blend there. Per side the cap point is the first place along the boundary of the support,
//! from that vertex, at which the ball that touches the support there also touches the other support
//! ([`LiftedCurve::first_reaching`] on an edge lifted by the offset of its support): on the edge of the support at the
//! vertex; where the support goes on behind the vertex, on the continuation of that edge behind it, the foot of the
//! face beyond the edge inside the support; or, where the ball still approaches the other support at the far end of
//! the edge, on the edges after it along the loop.
//! For a chamfer measured from its edge the cap point is the first place along that way at the length of its contact
//! point from the edge ([`ContactWalk`]).
//! The way of the cap runs from the cap point on the left over the faces beyond the edges walked and around the
//! vertex to the cap point on the right: the wall that ends the band (`super::wall`). The cap runs along the cuts of
//! the blend surface with faces of the way, traced from one point to the next, and turns from one cut to another
//! where a seam of the two faces pierces the blend: the edge two neighbours of the way share; where that edge does not
//! reach the blend, its continuation beyond its vertex, along which both faces grow; and where faces of the way
//! between two others do not reach the band at all, the curve in which the surfaces of those two meet, a new edge from
//! the vertex along which both grow ([`CapSeam`]). Every turn is proved by the solid behind the wall of its faces: a
//! cap edge leaves it on the material side of the other face across a convex edge of the body, on its other side
//! across a concave one ([`wall_way`]). The contact curves end at the cap points, and the piece ends at the cap
//! edges: it lies on their inner side.
//!
//! A face of the way shrinks to its cap edge where the cap edge runs inside it (a convex blend takes material at an
//! end where both edges of the supports leave the vertex at less than a half turn), and grows up to it where it runs
//! beside it on its surface (a concave blend adds material; at the inner corner of an L the cap point lies behind the
//! vertex on the continuation of the edge of the support, and the face beyond the edge grows along that continuation
//! up to it). Which of the two is the place of the cut, not a case.
//!
//! Where two blends of the round end at one vertex, the boundary of the common support of both is, for each, the rim
//! of the band of the other: the contact curves of both meet there (X, B6), and beyond it lies the band of the other
//! blend, the first face of the way. The mitre, the cut of both blend surfaces, runs from X to where it reaches the rim
//! of one band (Y): the place where the contact curve of the other side of the smaller blend, on its support, meets
//! the band of the larger. The cap of the smaller blend is the mitre alone; that of the larger goes on from Y, the
//! joint on the contact curve of the smaller, over the other support of the smaller to its cap point on the third
//! edge at the vertex ([`PieceCap::mitred`]). Where Y lies on the rim of both bands it is that cap point of both.
//!
//! Where the support of a side is narrower than the ball, the contact curve lies beyond the edge of the support that
//! runs beside it at a fixed distance, the face beyond that edge cuts the band, and the cap point lies outside the
//! support, on the continuation of the edge walked before beyond its far vertex. The cap leaves the last face of the
//! way where the edge between that face and the one beyond pierces the band, and runs on outside the body to the cap
//! point, a free rim ([`SideWay::exit`]). Where the wall ends instead, the Face across the exit lies on the far
//! side of the wall from the support. The same cut continues through material to the foot of the wall inside the
//! support. The part between exit and foot bounds an end Face on the continued wall.
//!
//! The cap is built where the edges walked are sharp, two consecutive faces of the way share one edge at the vertex
//! where the way turns, each cap point lies inside its edge, at its far vertex (a support as wide as the ball, whose
//! contact curve runs along the edge there: the vertex is the point), on the continuation of the edge at the vertex
//! inside the support or beyond the far Vertex on the continuation of the last Edge walked, the turns join the first
//! face of the way to the last in exactly one way, none of them at a vertex of its edge, and each cut runs from one
//! point to the next without crossing the boundary of its face in between but at its exit ([`cap_points`],
//! [`PieceCap::traced`]); the mitre where the vertex joins the two blended edges and a third that no round blends, and
//! the contact curves of both meet once on the common support. A cap lies within its piece: it ends before the other
//! end of the piece and does not cross the cap of that end ([`PieceCap::crosses`]). Elsewhere they say none, and the
//! end is decided by the extension of the sheet beyond it.

use std::cmp::Ordering;
use std::collections::BTreeSet;

use pm_face_algorithms::Containment;
use pm_face_algorithms::prelude::*;
use pm_geometric_algorithms::prelude::*;
use pm_geometric_algorithms::{
    AtDistance, BranchEnds, Contact, CurveSurfacePoint, IntersectionError, LiftedCurve, SearchRegion,
};
use pm_geometry::{
    BlendSection, Blended, Carrier, Curve, CurveEval, Frame, PCurve, PCurveEval, Plane, SupportSide, Surface,
    SurfaceCurve, SurfaceEval, unroll,
};
use pm_numerics::{
    ANGULAR_RESOLUTION, Box2, Box3, Comparison, LINEAR_RESOLUTION, MIN_FEATURE_FACTOR, SimplePaths, SolveError, Vec2,
    Vec3, classify, compare_exact, compare_parameters, compare_with_tolerance, exceeds_local_tolerance,
    floored_tolerance, is_sliver, larger_exact, larger_tolerance, largest_tolerance, same_parameter, simple_paths,
    smaller_exact,
};
use pm_oriented_geometry::prelude::*;
use pm_topology::{Direction, EdgeId, EdgeRef, FaceId, FaceRef, LaneId, LaneRef, VertexId, World};

use super::beyond_on_a_support;
use super::sheet::AcrossTheData;
use super::sheet::centre_side;
use super::trace::{Continuations, EdgeBlended, PiecePlace, PieceRim, TracedPiece, beyond_vertex};
use super::wall::Wall;
use super::{BlendCell, BlendError, SewPartner};

/// At how many places, both ends included, the place along the edge of a cap edge is measured on its blend
/// ([`PieceCap::traced`]): 17, sixteen spans. The cap edge is a smooth cut of two surfaces across the band, whose
/// place along the edge varies by less than its chord; between two samples it reaches beyond the farther one by less
/// than the step between samples, which bounds the range of the piece behind the cap ([`PieceCap::reach`]).
const CAP_SAMPLES: usize = 17;

/// A corner at which a cap meets a contact, another cap or a shared section.
///
/// Invariant: the point lies at the site described by `on` within `tol`. Established by the
/// cap walk, the construction of the mitre or the trace of the exposed rim.
#[derive(Clone, Debug)]
pub(super) struct CapPoint {
    /// The point.
    pub position: Vec3,
    /// Its tolerance: that of the edge or of the curves it was found on, at least the linear resolution.
    pub tol: f64,
    /// Where it lies.
    pub on: CapPointOn,
}

impl CapPoint {
    /// The radius about this Point enclosing its own tolerance and both incident Curve ends.
    /// Each end contributes its distance from the Point plus that Curve's tolerance.
    pub(super) fn corner_tolerance(&self, contact: (Vec3, f64), cap: (Vec3, f64)) -> f64 {
        largest_tolerance([
            self.tol,
            self.position.dist(contact.0) + contact.1,
            self.position.dist(cap.0) + cap.1,
        ])
    }

    /// The edge of the support the point lies on or on whose continuation it lies; none at a vertex and at a mitre.
    ///
    /// # Cost
    /// O(1).
    pub fn edge(&self) -> Option<EdgeId> {
        match &self.on {
            CapPointOn::Edge(edge, _) | CapPointOn::Continued(edge, _, _) | CapPointOn::Over(edge) => Some(*edge),
            CapPointOn::Vertex(_) | CapPointOn::Interior | CapPointOn::Joint(_) => None,
        }
    }
}

/// Where a cap point lies.
#[derive(Clone, Debug)]
pub(super) enum CapPointOn {
    /// A split of an exposed rim at a shared section, at this fraction of the turning angle
    /// from the left contact to the right in the coordinates of the piece.
    Joint(f64),
    /// Inside an edge of the support, at its parameter there.
    Edge(EdgeId, f64),
    /// At a vertex of the support, within its tolerance: the vertex is the point. The width of the blend is a measure
    /// of the part there (a support as wide as the ball, whose contact curve runs along its far edge).
    Vertex(VertexId),
    /// On the continuation of an Edge inside the support at the given parameter. The foot of the wall behind the
    /// chain Vertex bounds growth of the wall. Beyond an exit the same foot bounds an end Face.
    Continued(EdgeId, f64, Box<CapContinued>),
    /// Inside the support, on a cut of the band by another blend at a mitre or by an end plane.
    Interior,
    /// Outside the support, on the continuation of the edge walked last beyond its far vertex: the support is
    /// narrower than the ball, the contact curve has left it over the
    /// next edge, and the cap reaches it outside the body beyond its exit from the last face of the way
    /// ([`SideWay::exit`]).
    Over(EdgeId),
}

/// The continuation of an Edge of a support from one of its Vertices up to a cap point inside the support.
#[derive(Clone, Debug)]
pub(super) struct CapContinued {
    /// The parameter of the edge at the vertex.
    pub s_v: f64,
    /// The curve of the edge beyond the vertex ([`beyond_vertex`]).
    pub curve: Curve,
    /// Where that curve extends the edge across the end of its data: the extension.
    pub beyond_data: Option<AcrossTheData>,
}

/// Where the way of a cap crosses from one face to the next: the edge both share, and the vertex of that edge the
/// way turns at, from which the cap crosses the edge first.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) struct CapJoint {
    /// The edge between the two faces.
    pub edge: EdgeId,
    /// Its vertex where the way turns from one face to the next.
    pub vertex: VertexId,
}

/// The cap of an open end of a chain before the piece is built: the way over the faces that cap it and the cap points
/// of both sides, left and right.
///
/// Invariant: one visit per entry of `faces`, at least one, in order from the left to the right cap point.
/// Each consecutive pair shares the Edge of the corresponding joint. An exit belongs to the first or last
/// Face and leads to a cap point beyond its boundary. Established by [`cap_points`].
#[derive(Clone, Debug)]
pub(super) struct CapEnd {
    /// Extension of the sheet needed to reach both centres, zero if neither lies past the Vertex.
    pub need: f64,
    /// The faces of the way, from the cap point on the left to that on the right.
    pub faces: Vec<FaceId>,
    /// The joints between consecutive faces.
    pub joints: Vec<CapJoint>,
    /// Per side, left and right, the edges of the support walked from the vertex up to the cap point: the foot of the
    /// wall on that support, the edge of the cap point last.
    pub feet: [Vec<EdgeId>; 2],
    /// The cap points, left and right.
    pub points: [CapPoint; 2],
    /// Per side, left and right, where the cap leaves the face at its end of the way towards a cap point on
    /// the continued Surface ([`SideWay::exit`]).
    pub exits: [Option<CapJoint>; 2],
    /// The face that the one face of the way is united with at the vertex of the end ([`one_face_of_the_way`]): the
    /// cap runs on the surface of both from the one to the other.
    pub unites: Option<UnitedFaces>,
}

impl CapEnd {
    /// Per side, left and right, how far beyond the Vertex of the end the foot of a wall runs on inside the support up
    /// to its cap point, as a length at the speed of the Edge at that Vertex. None where the cap point lies on an Edge
    /// or at a Vertex.
    ///
    /// # Cost
    /// A derivative per side.
    pub(super) fn feet_beyond(&self) -> [Option<f64>; 2] {
        [0, 1].map(|side| match &self.points[side].on {
            CapPointOn::Continued(_, s, foot) => Some((s - foot.s_v).abs() * foot.curve.derivative(foot.s_v).length()),
            CapPointOn::Joint(_)
            | CapPointOn::Edge(..)
            | CapPointOn::Vertex(_)
            | CapPointOn::Interior
            | CapPointOn::Over(_) => None,
        })
    }

    /// Whether the way runs over one smooth wall with both cap points on the edges at its foot: it is a single face or
    /// every joint is smooth, and no cap point lies at a vertex, on a continuation or beyond an exit. Neither the
    /// division of such a wall into faces nor that of its foot into edges is part of its shape: a contact curve that
    /// leaves its support over any edge of the foot ends on the wall as it does over the edge at the vertex.
    ///
    /// # Cost
    /// O(joints).
    pub(super) fn is_one_smooth_wall(&self, world: &World) -> bool {
        self.joints.iter().all(|joint| world.edge(joint.edge).is_smooth())
            && self.exits.iter().all(Option::is_none)
            && self.points.iter().all(|p| matches!(p.on, CapPointOn::Edge(..)))
    }
}

/// Two Faces on one Surface crossed by the same wall section.
///
/// Invariant: the two differ, lie on the same surface with the same facing, and touch at the vertex without an edge
/// of both there, each with one Lane that ends at it. Established by [`UnitedFaces::at`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) struct UnitedFaces {
    /// The face of the way, which stays.
    pub keep: FaceId,
    /// The face it is united with, which goes.
    pub with: FaceId,
    /// The vertex where the two touch.
    pub at: VertexId,
}

/// The way of one side of a cap from the vertex where the chain ends: the cap point, the faces beyond the edges walked
/// from the vertex outwards, and the joints between them.
///
/// Invariant: a nonempty walk from the first Face beyond the support at the chain Vertex to the cap point.
/// Each consecutive pair of visits shares the Edge of the corresponding joint. An exit belongs to the last
/// Face and leads to a cap point beyond its boundary. Established by [`side_way`].
#[derive(Clone, Debug)]
pub(super) struct SideWay {
    /// Signed distance of the ball centre past the Vertex, along the chain at that end.
    beyond: f64,
    /// The cap point.
    pub point: CapPoint,
    /// The faces beyond the edges walked, from the vertex outwards.
    pub faces: Vec<FaceId>,
    /// The joints between consecutive faces.
    pub joints: Vec<CapJoint>,
    /// The edges walked, from the vertex outwards, up to the edge of the cap point.
    pub foot: Vec<EdgeId>,
    /// Where the cut leaves its last Face, the Edge it crosses and the Vertex it shares with the last Edge walked.
    /// The cut continues to a point on the foot inside the support or to a free rim outside it.
    pub exit: Option<CapJoint>,
}

/// The cap of the end `k` (0 at t0, 1 at t1) of the blended `edge` at its vertex, where its chain ends: the cap points
/// and the way over the faces between them ([`CapEnd`]); none where the cap is not built (see the module).
///
/// Per side the walk along the loop of the support from the vertex, away from the blended edge: on each edge x, from
/// the vertex it is entered at to its far end, the first place at which the contact point of that side lies on x
/// ([`ContactWalk::first`]) is the cap point. Where the first x, the edge at the vertex where the
/// chain ends, has none, and the support goes on behind that vertex (the inner corner of an L), the continuation of x
/// behind it runs inside the support: it is the foot of the face beyond x, continued through the support, and the first
/// place on it at which that contact point lies is the cap point, the way ending at the face beyond x
/// ([`continued_point`]). Where x has none otherwise and the contact point is nearer to it at its far end than where
/// it was entered, by more than the tolerance of x, the walk goes on to the next edge
/// of the Loop and passes over the Faces away from the support ([`around_between`]). Where the distance holds
/// along x the cap leaves the last Face at the exit ([`SideWay::exit`]). Its cap point lies on the continuation
/// of the previous Edge beyond its far Vertex. Outside the support this bounds a free rim. Inside the support
/// it bounds an end Face if the next Face lies on the far side of the wall. Otherwise the way has no cap point.
/// Within the tolerances of a Vertex of x the cap point is the Vertex itself and the way ends at the
/// face beyond the edge walked up to that vertex; none where that vertex is the one where the chain ends (the contact
/// curve meets the edge there: the blend runs out). Around the vertex the way goes from the face beyond the edge of
/// the left support there over the faces around the vertex to that beyond the edge of the right one. Where the first
/// face of the way and the last are one face of the wall, two faces on one surface that touch at the vertex
/// ([`one_face_of_the_way`]), the way is the first alone, and the cap unites it with the last ([`CapEnd::unites`]).
///
/// # Preconditions
/// The end of the edge is an open end of its chain at a vertex; `blend` is the blend of the edge with `section`, of
/// the convexity `convex`.
///
/// # Cost
/// Per side a walk along the edges of the loop up to the cap point ([`ContactWalk::first`] and two misses per
/// edge), where the first edge has none the continuation behind the vertex ([`continued_point`]), and the walk
/// around the vertex, O(edges at the vertex · their loops).
pub(super) fn cap_points(
    world: &World,
    edge: EdgeId,
    k: usize,
    (blend, section, convex): (&EdgeBlended, &BlendSection, bool),
    along: &Continuations,
) -> Option<CapEnd> {
    let e = world.edge(edge);
    let v = if k == 0 { e.start() } else { e.end() }?.id();
    if !walks_to_contacts(section) {
        return None;
    }
    let at_end = BlendAtEnd {
        supports: blend.faces,
        lanes: blend.lanes,
        blended: &blend.blended,
        section,
        convex,
    };
    let [left, right] = [
        side_way(world, edge, k, at_end, along, 0)?,
        side_way(world, edge, k, at_end, along, 1)?,
    ];
    let (around_faces, around_joints) = around(world, v, blend)?;
    // From the left cap point back to the vertex, around it, and out to the right cap point.
    let mut faces: Vec<FaceId> = left.faces.iter().rev().copied().collect();
    let mut joints: Vec<CapJoint> = left.joints.iter().rev().copied().collect();
    for (part_faces, part_joints) in [(&around_faces, &around_joints), (&right.faces, &right.joints)] {
        if faces.last() != part_faces.first() {
            return None;
        }
        faces.extend(part_faces.iter().skip(1));
        joints.extend(part_joints.iter().copied());
    }
    let unites = one_face_of_the_way(world, v, (&faces, &joints));
    if unites.is_some() {
        faces.truncate(1);
        joints.clear();
    }
    Some(CapEnd {
        need: pm_numerics::largest_exact(
            [left.beyond, right.beyond],
            0.0,
            "the farther centre bounds the reach of the sheet, a tie changes nothing",
        ),
        faces,
        joints,
        feet: [left.foot, right.foot],
        exits: [left.exit, right.exit],
        points: [left.point, right.point],
        unites,
    })
}

/// The last face of the way over `faces` with the joints `joints` around the vertex `v` of an end, where the first
/// face and the last are one face of the wall: both lie on one surface with the same facing and touch at `v` only (two
/// parts of a plane that meet in a point, with other faces between them around the vertex). A cap over such a way
/// does not turn: it runs on that surface from the cap point on the one to the cap point on the other, and the faces
/// between them, which meet the two along edges through `v`, are no part of it. The sewing unites the two
/// ([`pm_topology::World::unite_faces_at`]), the first into which the last goes. None for every other way.
///
/// The two are one face only where the topology can splice their loops at `v`: every joint of the way lies at `v`,
/// each of the two has exactly one lane that ends there, no edge at `v` is an edge of both, and their curves in the
/// parameter plane meet at the same place of it there (on a periodic surface they can lie a period apart).
///
/// # Cost
/// O(lanes of the two faces + edges at the vertex).
fn one_face_of_the_way(world: &World, v: VertexId, (faces, joints): (&[FaceId], &[CapJoint])) -> Option<UnitedFaces> {
    let (&first, &last) = (faces.first()?, faces.last()?);
    if joints.iter().any(|joint| joint.vertex != v) {
        return None;
    }
    UnitedFaces::at(world, v, [first, last])
}

impl UnitedFaces {
    /// The two visits have a single wall where their Loops meet at a common
    /// parameter on the same oriented Surface, without a shared Edge.
    ///
    /// # Cost
    /// One traversal of the two Faces and the Edges at the Vertex.
    pub(super) fn at(world: &World, v: VertexId, [first, last]: [FaceId; 2]) -> Option<Self> {
        let (a, b) = (world.face(first), world.face(last));
        if first == last || a.shell().id() != b.shell().id() || a.surface() != b.surface() || a.facing() != b.facing() {
            return None;
        }
        let shares_an_edge = world
            .vertex(v)
            .edges()
            .any(|e| e.faces().any(|f| f.id() == first) && e.faces().any(|f| f.id() == last));
        if shares_an_edge {
            return None;
        }
        // The place of the vertex in the parameter plane, by the one lane of the face that ends there.
        let place = |face: FaceRef<'_>| {
            let mut ending = face.lanes().filter(|l| l.end_vertex().is_some_and(|w| w.id() == v));
            let lane = ending.next().filter(|_| ending.next().is_none())?;
            let (t, _) = lane.edge().leaving(v);
            Some(lane.pcurve().eval(t))
        };
        let (at_a, at_b) = (place(a)?, place(b)?);
        (same_parameter(at_a.x, at_b.x) && same_parameter(at_a.y, at_b.y)).then_some(UnitedFaces {
            keep: first,
            with: last,
            at: v,
        })
    }
}

/// Whether the contact points of a blend with the cross section `section` are found on the boundary of its supports
/// without the blend beyond the end of its edge ([`ContactWalk`]): those of two constant offsets, and those measured
/// from the edge. A size that varies says nothing beyond the end.
///
/// # Cost
/// O(1).
pub(super) fn walks_to_contacts(section: &BlendSection) -> bool {
    section.constant_offsets().is_some() || section.edge_chord().is_some()
}

/// How a walk along the boundary of a support finds the contact point of a blend on it.
#[derive(Clone, Copy)]
enum ContactWalk<'a> {
    /// The contact points are the feet of a centre at fixed distances of the supports, of a ball or of a chamfer of two
    /// offsets: the contact point lies where the curve lifted off its support by the offset `lift` is at the distance
    /// of `other` from the other support ([`LiftedCurve::first_reaching`]), and the lifted point is the centre.
    Centre {
        support: &'a Surface,
        lift: f64,
        other: AtDistance<'a>,
    },
    /// The contact points of a chamfer are measured from its edge: the contact point lies where the curve is as far
    /// from the edge as the contact point of that cross section ([`GeometricAlgorithmsBlended::first_on_contact`]), and
    /// the point of the edge takes the place of the centre. `near` is the parameter of the edge at the vertex.
    FromEdge {
        blend: &'a Blended,
        side: SupportSide,
        near: f64,
    },
}

/// A place at which the contact point of a blend lies on a curve of its support ([`ContactWalk::first`]).
struct ContactFound {
    /// The parameter of the curve.
    t: f64,
    /// The centre of the cross section there, of a chamfer measured from its edge the point of the edge.
    centre: Vec3,
}

impl ContactWalk<'_> {
    /// The first place along the curve `curve`, with its curve `pcurve` on the support, from the first parameter of
    /// `range` towards the second, at which the contact point lies on it within `tol`. Empty where none does.
    ///
    /// # Errors
    /// Those of the two walks.
    ///
    /// # Cost
    /// A walk along the curve.
    fn first(
        &self,
        (curve, pcurve): (&Curve, &PCurve),
        range: (f64, f64),
        tol: f64,
    ) -> Result<Option<ContactFound>, SolveError> {
        match *self {
            ContactWalk::Centre { support, lift, other } => {
                let found = lifted(support, pcurve, lift).first_reaching(other, range, tol)?;
                Ok(found.map(|p| ContactFound {
                    t: p.t,
                    centre: p.position,
                }))
            }
            ContactWalk::FromEdge { blend, side, near } => {
                let found = blend.first_on_contact(side, curve, range, near, tol)?;
                Ok(found.map(|p| ContactFound {
                    t: p.t,
                    centre: p.edge_point,
                }))
            }
        }
    }

    /// How far the curve at `t` misses the contact point: of the same sign on one side of the contact curve, and zero
    /// on it.
    ///
    /// # Errors
    /// Those of [`LiftedCurve::miss`] and [`GeometricAlgorithmsBlended::beyond_contact`].
    ///
    /// # Cost
    /// One place of a walk.
    fn miss(&self, (curve, pcurve): (&Curve, &PCurve), t: f64) -> Result<f64, SolveError> {
        match *self {
            ContactWalk::Centre { support, lift, other } => lifted(support, pcurve, lift).miss(other, t),
            ContactWalk::FromEdge { blend, side, near } => blend.beyond_contact(side, curve.eval(t), near),
        }
    }
}

/// The curve `pcurve` on `support`, lifted off it by `lift`.
fn lifted<'a>(support: &'a Surface, pcurve: &PCurve, lift: f64) -> LiftedCurve<'a> {
    LiftedCurve {
        carrier: Carrier {
            surface: support,
            pcurve: pcurve.clone(),
        },
        lift,
    }
}

/// The blend of an edge at an end of it, as the walks to its cap points read it ([`side_way`]).
///
/// Invariant: each lane is a lane of the support of its side and has an end at the vertex of that end; of a chamfer
/// measured from its edge, `supports` are those of `blended`. Established by [`cap_points`] and by the caller of
/// [`side_way`].
#[derive(Clone, Copy)]
pub(super) struct BlendAtEnd<'a> {
    /// The faces the contact points stand on, left and right.
    pub supports: [FaceId; 2],
    /// The lane of each support at the vertex from which its walk starts. The lanes of the blended edge in its faces
    /// where the ball stands on those; for the part of a blend beyond a change of support across a crease at the vertex
    /// (the round between), the lanes there of the edges of the rounds on its two supports.
    pub lanes: [LaneId; 2],
    /// The blend surface over the edge.
    pub blended: &'a Blended,
    /// The cross section of that surface at the edge.
    pub section: &'a BlendSection,
    /// Whether the edge is convex.
    pub convex: bool,
}

/// The way of the side `side` of the cap of the end `k` (0 at t0, 1 at t1) of the blended `edge`: the walk along the
/// loop of the support of that side from the vertex, away from the edge of its lane there, up to its cap point, with
/// the faces beyond the edges walked and the joints between them ([`cap_points`]). None where that side has no cap
/// point there.
///
/// # Preconditions
/// The end of the edge is an open end of its chain at a vertex, and `blend` is its blend there.
///
/// # Cost
/// A walk along the edges of the loop up to the cap point ([`ContactWalk::first`] and two misses per edge), and up to
/// two continuations, behind the first Vertex and at the exit ([`continued_point`]).
pub(super) fn side_way<'a>(
    world: &'a World,
    edge: EdgeId,
    k: usize,
    blend: BlendAtEnd<'a>,
    along: &Continuations,
    side: usize,
) -> Option<SideWay> {
    let BlendAtEnd {
        supports,
        lanes,
        blended,
        section,
        convex,
    } = blend;
    let e = world.edge(edge);
    let v = if k == 0 { e.start() } else { e.end() }?.id();
    let outwards = -e.direction_at(v).1?;
    let origin = world.vertex(v).point();
    let support = world.face(supports[side]);
    let other = world.face(supports[1 - side]);
    let end = if k == 0 { e.t0() } else { e.t1() };
    let (walk, reach) = match section.constant_offsets() {
        Some(offsets) => {
            let beside = world.lane(lanes[1 - side]);
            let walk = ContactWalk::Centre {
                support: support.surface(),
                lift: centre_side(support.facing(), convex).sign() * offsets[side],
                other: AtDistance {
                    surface: other.surface(),
                    distance: centre_side(other.facing(), convex).sign() * offsets[1 - side],
                    near: beside.pcurve().eval(beside.edge().leaving(v).0),
                },
            };
            (walk, offsets.map(f64::abs))
        }
        None => {
            let walk = ContactWalk::FromEdge {
                blend: blended,
                side: [SupportSide::Left, SupportSide::Right][side],
                near: end,
            };
            let (at, contacts) = blended.ball_and_contacts(end).ok()?;
            (walk, contacts.map(|contact| contact.dist(at)))
        }
    };
    let reach = larger_exact(
        reach[0],
        reach[1],
        "the larger distance of both contact points bounds the reach of the blend on either support",
    );
    let lane = world.lane(lanes[side]);
    let forwards = lane.end_vertex().is_some_and(|w| w.id() == v);
    let step = |l: LaneRef<'a>| if forwards { l.next() } else { l.previous() };
    let mut x = step(lane);
    let mut at = v;
    // The edge walked before x, from which the walk entered x at `at`.
    let mut previous: Option<LaneRef<'a>> = None;
    let mut faces: Vec<FaceId> = Vec::new();
    let mut joints: Vec<CapJoint> = Vec::new();
    let mut foot: Vec<EdgeId> = Vec::new();
    for _ in 0..lane.r#loop().lanes().count() {
        let x_edge = x.edge();
        if x_edge.id() == lane.edge().id() || x_edge.is_smooth() || beyond_on_a_support(world, &supports, x) {
            return None;
        }
        let beyond = x.partner()?.face().id();
        foot.push(x_edge.id());
        match previous {
            // Past a vertex of the loop the way goes around it, over every face between the one beyond the edge
            // walked and the one beyond this edge.
            Some(walked) if faces.last() != Some(&beyond) => {
                for (joint, face) in around_between(walked, x, forwards)? {
                    joints.push(CapJoint {
                        edge: joint,
                        vertex: at,
                    });
                    faces.push(face);
                }
            }
            Some(_) => {}
            None => faces.push(beyond),
        }
        let (from, _) = x_edge.leaving(at);
        let to = if same_end(from, x_edge.t0()) {
            x_edge.t1()
        } else {
            x_edge.t0()
        };
        let tol = floored_tolerance(x_edge.tolerance());
        let on_x = (x_edge.curve(), x.pcurve());
        if let Some(found) = walk.first(on_x, (from, to), tol).ok()? {
            let position = x_edge.curve().eval(found.t);
            // A cap point at a vertex of its edge is that vertex. At the vertex the walk entered the edge by, it is
            // the end of the edge walked before, and the face beyond this one is not on the way.
            let at_vertex = x_edge
                .vertices()
                .find(|w| compare_with_tolerance(position.dist(w.point()), w.tolerance(), tol) != Comparison::Greater);
            let (position, tol, on) = match at_vertex {
                Some(w) if w.id() == v => return None,
                Some(w) => {
                    while w.id() == at && joints.last().is_some_and(|j| j.vertex == at) {
                        joints.pop();
                        faces.pop();
                    }
                    (
                        w.point(),
                        larger_tolerance(tol, w.tolerance()),
                        CapPointOn::Vertex(w.id()),
                    )
                }
                None => (position, tol, CapPointOn::Edge(x_edge.id(), found.t)),
            };
            return Some(SideWay {
                point: CapPoint { position, tol, on },
                beyond: (found.centre - origin).dot(outwards),
                faces,
                joints,
                foot,
                exit: None,
            });
        }
        // Where the support goes on behind the vertex where the chain ends (the inner corner of an L), the continuation
        // of its edge behind the vertex is the foot of the face beyond inside the support: the first place on it at
        // which the contact point lies on it is the cap point, whatever the blend does along the edge itself.
        if at == v
            && let Some((point, beyond)) =
                continued_point((x, support), &walk, along, (world.vertex(v), origin, outwards), 0.0)
            && matches!(point.on, CapPointOn::Continued(..))
        {
            return Some(SideWay {
                point,
                beyond,
                faces,
                joints,
                foot,
                exit: None,
            });
        }
        // The contact point comes nearer along the edge without lying on it: the cap point lies farther along the loop.
        let (entered, left) = (walk.miss(on_x, from).ok()?, walk.miss(on_x, to).ok()?);
        let same_side = match (classify(entered, tol), classify(left, tol)) {
            (Comparison::Less, Comparison::Less) | (Comparison::Greater, Comparison::Greater) => true,
            (Comparison::Less | Comparison::Within | Comparison::Greater, _) => false,
        };
        let nearer = compare_with_tolerance(left.abs(), entered.abs(), tol);
        let far = if forwards { x.end_vertex() } else { x.start_vertex() }?;
        match (same_side, nearer) {
            (true, Comparison::Less) => {}
            // Only where the next Edge holds its distance has the walk run out of wall. While the miss
            // decreases the next Face can itself carry the cap. At an exit the continuation of the last
            // Edge can run free of the support or bound a new section inside it.
            (true, Comparison::Within) if at != v => {
                let walked = previous?;
                let exit = joints.pop().filter(|j| j.vertex == at)?;
                faces.pop();
                // The exit is the one edge between the last face of the way and the face beyond this edge: with more
                // faces around the vertex there is no such edge.
                if joints.last().is_some_and(|j| j.vertex == at) {
                    return None;
                }
                let vertex = world.vertex(at);
                let (point, beyond) =
                    continued_point((walked, support), &walk, along, (vertex, origin, outwards), reach)?;
                if matches!(point.on, CapPointOn::Continued(..))
                    && far_side_exit(walked, forwards, vertex, reach) != Some(exit)
                {
                    return None;
                }
                return Some(SideWay {
                    point,
                    beyond,
                    faces,
                    joints,
                    foot,
                    exit: Some(exit),
                });
            }
            (true, Comparison::Within | Comparison::Greater) | (false, _) => return None,
        }
        at = far.id();
        previous = Some(x);
        x = step(x);
    }
    None
}

/// The continuation of the edge of `lane` (of `support`) beyond its vertex `w`, as far as `length` from it
/// ([`beyond_vertex`]), with its curve on the surface of the support and the parameter of the edge at `w`.
struct Continuation {
    /// The curve beyond the vertex.
    curve: Curve,
    /// Its curve on the surface of the support.
    pcurve: PCurve,
    /// The parameter of the edge at the vertex, where the continuation begins.
    from: f64,
    /// The far end of the continuation.
    far: f64,
    /// The continuation extends the edge before its start: the far end lies below `from`.
    at_start: bool,
    /// Where the continuation extends the edge across the end of its data.
    across: Option<AcrossTheData>,
    /// The tolerance of the edge, at least the linear resolution.
    tol: f64,
}

impl Continuation {
    /// The continuation of the edge of `lane` (of `support`) beyond its vertex `w`, as far as `length` from it. None
    /// where the edge has no continuation there or only a sliver of one.
    ///
    /// # Cost
    /// The continuation of the edge and its curve on the support.
    fn of(
        (lane, support): (LaneRef<'_>, FaceRef<'_>),
        w: VertexId,
        length: f64,
        along: &Continuations,
    ) -> Option<Continuation> {
        let edge = lane.edge();
        let (from, _) = edge.leaving(w);
        let at_start = same_end(from, edge.t0());
        let beyond = beyond_vertex(edge, from, length, at_start, along)?;
        let (lo, hi) = beyond.range;
        if is_sliver(lo, hi) {
            return None;
        }
        let tol = floored_tolerance(edge.tolerance());
        let index = edge.lanes().position(|l| l.id() == lane.id())?;
        let pcurve = match &beyond.across {
            Some(across) => across.pcurve_of_lane(index).clone(),
            None => {
                beyond
                    .curve
                    .continued_pcurve(support.surface(), lane.pcurve(), (lo, hi), from, tol)
                    .ok()?
                    .0
            }
        };
        Some(Continuation {
            curve: beyond.curve,
            pcurve,
            from,
            far: if at_start { lo } else { hi },
            at_start,
            across: beyond.across,
            tol,
        })
    }

    /// The first place of the continuation from its vertex up to `to` at which the contact point lies on it
    /// ([`ContactWalk::first`]).
    ///
    /// # Cost
    /// A walk along the continuation.
    fn first(&self, walk: &ContactWalk<'_>, to: f64) -> Option<ContactFound> {
        walk.first((&self.curve, &self.pcurve), (self.from, to), self.tol)
            .ok()?
    }
}

/// How far the box of `support` reaches from the point `origin`: the distance of its farthest corner.
///
/// # Cost
/// Eight distances.
fn box_reach(support: FaceRef<'_>, origin: Vec3) -> f64 {
    support.space_box().corners().iter().fold(0.0, |far, c| {
        larger_exact(
            far,
            c.dist(origin),
            "distances of the corners of a box, the farthest of which bounds it",
        )
    })
}

/// The Edge where the wall across `lane` ends at its far Vertex with the next Face on the far side of the wall.
/// Compare the directions into the two Faces to the wall normal there over the reach of the ball. Only opposite
/// strict sides establish that the cut continues through material.
///
/// # Cost
/// O(1), two Lane partners and three directions at the Vertex.
fn far_side_exit(lane: LaneRef<'_>, forwards: bool, v: pm_topology::VertexRef<'_>, reach: f64) -> Option<CapJoint> {
    let wall = lane.partner()?;
    // The partner runs against the walk on a forward Lane. At its start the previous Lane leaves
    // the support and separates the wall from the next Face around the Vertex.
    let exit = if forwards { wall.previous() } else { wall.next() };
    let beyond = exit.partner()?;
    if beyond.face().id() == lane.face().id() {
        return None;
    }
    let edge = exit.edge().id();
    let t = lane.edge().leaving(v.id()).0;
    let normal = wall.normal(t).normalized()?;
    let into_support = lane.inward(t).normalized()?;
    let into_beyond = beyond.inward(exit.edge().leaving(v.id()).0).normalized()?;
    let tol = floored_tolerance(v.tolerance());
    match (
        into_support.side_within(normal, reach, tol),
        into_beyond.side_within(normal, reach, tol),
    ) {
        (Comparison::Less, Comparison::Greater) | (Comparison::Greater, Comparison::Less) => {
            Some(CapJoint { edge, vertex: v.id() })
        }
        (Comparison::Less | Comparison::Greater | Comparison::Within, _) => None,
    }
}

/// The first place on the continuation of the Edge of `lane` beyond `v` where the contact point of the blend lies on
/// it. Search to the box of `support` plus `reach` for an overhang. Measure the position of the centre from
/// `origin` along `outwards`. A continuation inside the support supplies a foot only if the whole interval lies
/// inside. A point on the rim belongs to the walk on the actual Edges. None without a resolved continuation.
/// # Cost
/// The continuation of the edge, its curve on the support, a walk along it ([`ContactWalk::first`]), and where the walk
/// finds a place, two classifications and the crossings of the continuation up to it with the boundary of the
/// support.
fn continued_point(
    (lane, support): (LaneRef<'_>, FaceRef<'_>),
    walk: &ContactWalk<'_>,
    along: &Continuations,
    (v, origin, outwards): (pm_topology::VertexRef<'_>, Vec3, Vec3),
    reach: f64,
) -> Option<(CapPoint, f64)> {
    let continuation = Continuation::of((lane, support), v.id(), box_reach(support, v.point()) + reach, along)?;
    let Continuation {
        ref curve,
        ref pcurve,
        from,
        far,
        at_start,
        tol,
        ..
    } = continuation;
    let found = continuation.first(walk, far)?;
    let position = curve.eval(found.t);
    let beyond = (found.centre - origin).dot(outwards);
    match support.classify(pcurve.eval(found.t)) {
        Containment::Outside => {
            return Some((
                CapPoint {
                    position,
                    tol,
                    on: CapPointOn::Over(lane.edge().id()),
                },
                beyond,
            ));
        }
        Containment::Boundary(..) => return None,
        Containment::Inside => {}
    }
    if !matches!(
        support.classify(pcurve.eval((from + found.t) / 2.0)),
        Containment::Inside
    ) {
        return None;
    }
    // The walk ends where the continuation leaves the support again, off the vertex: the point is the first place only
    // where the continuation crosses the boundary of the support nowhere between the vertex and it.
    let (lo, hi) = if at_start { (found.t, from) } else { (from, found.t) };
    let crossings = support.crossings(curve, pcurve, lo, hi, tol).ok()?;
    if crossings.iter().flat_map(|c| [c.t0, c.t1]).any(|t| {
        !curve
            .eval(t)
            .coincides(v.point(), tol + floored_tolerance(v.tolerance()))
    }) {
        return None;
    }
    Some((
        CapPoint {
            position,
            tol,
            on: CapPointOn::Continued(
                lane.edge().id(),
                found.t,
                Box::new(CapContinued {
                    s_v: from,
                    curve: continuation.curve,
                    beyond_data: continuation.across,
                }),
            ),
        },
        beyond,
    ))
}

/// The faces around the vertex `v` from the face beyond the edge of the left support of `blend` at `v` to that beyond
/// the edge of the right one, away from the blended edge, with the joints between them at `v`. None where the walk
/// around the vertex does not reach the right support over the edge after the blended edge in its loop.
///
/// # Cost
/// O(edges at the vertex · their loops).
fn around(world: &World, v: VertexId, blend: &EdgeBlended) -> Option<(Vec<FaceId>, Vec<CapJoint>)> {
    // From the support whose lane on the blended edge ends at the vertex the walk from corner to corner crosses first
    // the edge after the blended edge in its loop, away from the blended edge.
    let from = (0..2).find(|&side| world.lane(blend.lanes[side]).end_vertex().is_some_and(|w| w.id() == v))?;
    let to = world.face(blend.faces[1 - from]).id();
    let mut lane = world.lane(blend.lanes[from]);
    let mut faces: Vec<FaceId> = Vec::new();
    let mut joints: Vec<CapJoint> = Vec::new();
    for _ in 0..world.vertex(v).edges().count() {
        let crossed = lane.next();
        lane = crossed.partner()?;
        let face = lane.face().id();
        if face == to {
            let after = world.lane(blend.lanes[1 - from]);
            let expected = if after.end_vertex().is_some_and(|w| w.id() == v) {
                after.next()
            } else {
                after.previous()
            };
            if crossed.edge().id() != expected.edge().id() || faces.is_empty() {
                return None;
            }
            if from == 1 {
                faces.reverse();
                joints.reverse();
            }
            return Some((faces, joints));
        }
        if !faces.is_empty() {
            joints.push(CapJoint {
                edge: crossed.edge().id(),
                vertex: v,
            });
        }
        faces.push(face);
    }
    None
}

/// The way around a vertex of the loop of a support, on the side away from the support: from the face beyond the
/// lane `walked`, which the walk along the loop reaches the vertex by, to the face beyond the lane `x`, by which it
/// leaves it (`forwards`: the walk runs with the lanes of the loop). Per face entered the edge at the vertex crossed
/// into it, the last face the one beyond `x`. At a vertex of three edges that is one edge and the face beyond `x`;
/// at a vertex of more, the faces between come first (an older round that ends in the vertex). Empty where the same
/// face lies beyond both lanes. None at a lane without a partner, and where the walk around the vertex does not come
/// back to the support.
///
/// # Preconditions
/// `walked` and `x` are consecutive lanes of one loop, in the order of the walk.
///
/// # Cost
/// O(edges at the vertex).
fn around_between<'a>(walked: LaneRef<'a>, x: LaneRef<'a>, forwards: bool) -> Option<Vec<(EdgeId, FaceId)>> {
    let at = if forwards { x.start_vertex() } else { x.end_vertex() }?;
    // From the face beyond `x` back to the one beyond `walked`: per step the edge crossed and the face left.
    let mut back: Vec<(EdgeId, FaceId)> = Vec::new();
    let mut lane = x.partner()?;
    for _ in 0..at.edges().count() {
        let crossed = if forwards { lane.next() } else { lane.previous() };
        if crossed.edge().id() == walked.edge().id() {
            back.reverse();
            return Some(back);
        }
        back.push((crossed.edge().id(), lane.face().id()));
        lane = crossed.partner()?;
    }
    None
}

/// Whether `t` is the end `end` of the range of an edge: the parameter of an edge at its vertex, read from the edge.
fn same_end(t: f64, end: f64) -> bool {
    pm_numerics::equal_exact(&t, &end, "the parameter of an edge at its vertex, read from the edge")
}

/// The places where the Edge `g` pierces or touches the blend surface `surface` of the blended `edge`, sought in
/// `region` of its parameters, ascending along `g`. None where `g` lies on the blend somewhere.
///
/// # Errors
/// [`BlendError::IntersectionFailed`] where the intersection fails.
///
/// # Cost
/// One intersection of a Curve with the blend surface.
fn edge_piercings(
    (edge, surface, region): (EdgeId, &Surface, Box2),
    g: EdgeRef<'_>,
) -> Result<Option<Vec<CurveSurfacePoint>>, BlendError> {
    let tol = floored_tolerance(g.tolerance());
    let x = g
        .curve()
        .intersect_surface(surface, g.t0(), g.t1(), region, tol)
        .map_err(|why| BlendError::IntersectionFailed(BlendCell::Blend(edge), SewPartner::Edge(g.id()), why))?;
    Ok(x.sections.is_empty().then_some(x.points))
}

/// Whether the point `position` lies at a Vertex of the Edge `g`, within the tolerance of that Vertex and `tol`.
///
/// # Cost
/// A distance per Vertex of the Edge.
fn at_a_vertex(g: EdgeRef<'_>, position: Vec3, tol: f64) -> bool {
    g.vertices()
        .any(|w| compare_with_tolerance(position.dist(w.point()), w.tolerance(), tol) != Comparison::Greater)
}

/// Where the cap leaves its Face at `exit` towards a cap point on its continued Surface ([`SideWay::exit`]): the
/// place where the Edge of the exit pierces the blend surface `surface` of the blended `edge` (sought in `region` of
/// its parameters), the first from the Vertex of the exit. None where it has no such place inside the Edge, pierces
/// the blend there only touching it, or lies on it somewhere.
///
/// # Errors
/// Those of [`edge_piercings`].
///
/// # Cost
/// One intersection of a Curve with the blend surface.
fn exit_point(
    world: &World,
    ball: (EdgeId, &Surface, Box2),
    exit: &CapJoint,
) -> Result<Option<CapJointPoint>, BlendError> {
    let g = world.edge(exit.edge);
    let tol = floored_tolerance(g.tolerance());
    let Some(points) = edge_piercings(ball, g)? else {
        return Ok(None);
    };
    let from_start = g.start().is_some_and(|w| w.id() == exit.vertex);
    Ok(first_piercing(&points, from_start)
        .filter(|p| !at_a_vertex(g, p.position, tol))
        .map(|p| CapJointPoint {
            position: p.position,
            tol,
            on_edge: Some((g.id(), p.t)),
            seam: None,
        }))
}

/// A place where a seam of two Faces of a way pierces the blend: a turn of the cap from the cut with the one to the
/// cut with the other.
#[derive(Clone, Debug)]
struct Turn {
    /// The two Faces, as indices into the Faces of the way.
    faces: [usize; 2],
    /// The point, with where it lies.
    point: CapJointPoint,
    /// The parameters of the point on the blend surface.
    on_blend: Vec2,
    /// The parameters of the point on the Surfaces of the two Faces, in their order.
    on_faces: [Vec2; 2],
    /// The point lies at a Vertex of the Edge of its joint, within the tolerances: the coincidence is not built.
    at_vertex: bool,
}

/// What a cap is traced on: the blended Edge, its blend surface, the band of the piece in its parameters and the
/// width of the strip.
type CapBall<'a> = (EdgeId, &'a Surface, Box2, f64);

/// The first of `points`, the places of a seam on the blend ascending along it, from the end of the seam at its
/// Vertex (its start where `from_start`), where the seam pierces the blend there and does not only touch it.
fn first_piercing(points: &[CurveSurfacePoint], from_start: bool) -> Option<&CurveSurfacePoint> {
    let first = if from_start { points.first() } else { points.last() };
    first.filter(|p| p.contact == Contact::Transversal)
}

/// The turn of a cap at the joint `joint` between the Faces `way_faces` of its way (their indices in it are `faces`)
/// on the Edge of the joint: the place where that Edge pierces the blend of `ball`, the first from the Vertex of the
/// joint. `Ok(None)` proves a miss. A coincidence, unresolved touch or missing incident Lane gives `Err(())`.
///
/// # Errors
/// Those of [`edge_piercings`].
///
/// # Cost
/// One intersection of a Curve with the blend surface.
fn turn_on_the_joint(
    world: &World,
    (edge, surface, band, width): CapBall<'_>,
    (joint, faces, way_faces): (&CapJoint, [usize; 2], [FaceId; 2]),
) -> Result<Result<Option<Turn>, ()>, BlendError> {
    let g = world.edge(joint.edge);
    let tol = floored_tolerance(g.tolerance());
    let Some(points) = edge_piercings((edge, surface, surface.grown_range(band, width)), g)? else {
        return Ok(Err(()));
    };
    let from_start = g.start().is_some_and(|w| w.id() == joint.vertex);
    let Some(p) = first_piercing(&points, from_start) else {
        return Ok(if points.is_empty() { Ok(None) } else { Err(()) });
    };
    let on_face = |f: FaceId| g.lane_in(f).map(|lane| lane.pcurve().eval(p.t));
    let (Some(on_first), Some(on_second)) = (on_face(way_faces[0]), on_face(way_faces[1])) else {
        return Ok(Err(()));
    };
    Ok(Ok(Some(Turn {
        faces,
        point: CapJointPoint {
            position: p.position,
            tol,
            on_edge: Some((g.id(), p.t)),
            seam: None,
        },
        on_blend: p.uv,
        on_faces: [on_first, on_second],
        at_vertex: at_a_vertex(g, p.position, tol),
    })))
}

/// The turn of a cap at the joint `joint` between the Faces `faces` of its way on the continuation of the Edge of the
/// joint beyond its Vertex, as far as `length` from it ([`beyond_vertex`]): the place where the continuation pierces
/// the blend of `ball`, the first from that Vertex. Both Faces grow along the continuation up to such a turn
/// ([`CapSeam::Continued`]). None where the Edge has no continuation there or the continuation no such place.
///
/// # Errors
/// [`BlendError::IntersectionFailed`] where the intersection of the continuation with the blend surface fails.
///
/// # Cost
/// The continuation of the Edge and one intersection of a Curve with the blend surface.
fn turn_beyond_the_joint(
    world: &World,
    (edge, surface, band, width): CapBall<'_>,
    (joint, faces, way_faces): (&CapJoint, [usize; 2], [FaceId; 2]),
    (length, along): (f64, &Continuations),
) -> Result<Option<Turn>, BlendError> {
    let g = world.edge(joint.edge);
    let tol = floored_tolerance(g.tolerance());
    let (s_v, _) = g.leaving(joint.vertex);
    let at_start = same_end(s_v, g.t0());
    let Some(beyond) = beyond_vertex(g, s_v, length, at_start, along) else {
        return Ok(None);
    };
    let (lo, hi) = beyond.range;
    if is_sliver(lo, hi) {
        return Ok(None);
    }
    let x = beyond
        .curve
        .intersect_surface(surface, lo, hi, surface.grown_range(band, width), tol)
        .map_err(|why| BlendError::IntersectionFailed(BlendCell::Blend(edge), SewPartner::Edge(g.id()), why))?;
    // The continuation runs from the Vertex down its range where it extends the Edge before its start.
    let beside_the_vertex: Vec<CurveSurfacePoint> = x
        .points
        .iter()
        .filter(|p| !at_a_vertex(g, p.position, tol))
        .copied()
        .collect();
    let Some(p) = first_piercing(&beside_the_vertex, !at_start) else {
        return Ok(None);
    };
    // Beyond the Vertex the Faces are continued along their Surfaces: the place on each is the foot of the point.
    let on_face = |f: FaceId| {
        let face = world.face(f);
        face.surface()
            .project(p.position, face.surface().grown_range(face.uv_box(), length))
            .0
    };
    let (on_first, on_second) = (on_face(way_faces[0]), on_face(way_faces[1]));
    Ok(Some(Turn {
        faces,
        point: CapJointPoint {
            position: p.position,
            tol,
            on_edge: None,
            seam: Some(CapSeam::Continued(
                g.id(),
                p.t,
                Box::new(CapContinued {
                    s_v,
                    curve: beyond.curve.clone(),
                    beyond_data: beyond.across.clone(),
                }),
            )),
        },
        on_blend: p.uv,
        on_faces: [on_first, on_second],
        at_vertex: false,
    }))
}

/// The turns of a cap between the first and the last Face of `between`, a wall of consecutive Faces of the way that
/// all share the Vertex `v` (their indices in the way are `faces`), on the Curve in which the Surfaces of those two
/// meet: that Curve is traced from `v` as far as `length` ([`GeometricAlgorithmsSurface::intersect_through`]), and a
/// turn is the place where a branch of it pierces the blend of `ball`, the first from `v`, where the solid behind
/// `between` has an edge of both Surfaces ([`Wall::turns_at`]): the Faces between the two do not reach the band there
/// and are no part of the cap. Both Faces grow along the Curve from `v` up to such a turn ([`CapSeam::Cut`]). None
/// where the Surfaces have no cut through `v` that can be traced (they touch there).
///
/// # Preconditions
/// `last_face` belongs to `between` and differs from its first Face.
///
/// # Errors
/// [`BlendError::IntersectionFailed`] where the intersection of the cut with the blend surface fails.
///
/// # Cost
/// The tracing of the cut of two Surfaces from a point, per branch one intersection of a Curve with the blend surface,
/// and per place one side per Face of `between`.
fn turns_off_the_edges(
    world: &World,
    (edge, surface, band, width): CapBall<'_>,
    between: &Wall,
    (v, faces, last_face): (VertexId, [usize; 2], FaceId),
    length: f64,
) -> Result<Vec<Turn>, BlendError> {
    let vertex = world.vertex(v);
    let origin = vertex.point();
    let last = between.index(last_face);
    let [fa, fb] = [0, last].map(|f| world.face(between.faces()[f]));
    let tol = larger_tolerance(
        floored_tolerance(vertex.tolerance()),
        larger_tolerance(fa.largest_edge_tolerance(), fb.largest_edge_tolerance()),
    );
    let search = SearchRegion {
        uv_a: fa.surface().grown_range(fa.uv_box(), length),
        uv_b: fb.surface().grown_range(fb.uv_box(), length),
        space: Box3::from_points([origin]).expanded(length),
    };
    let hints = pm_geometric_algorithms::Hints {
        through: vec![origin],
        ..pm_geometric_algorithms::Hints::default()
    };
    // Two Faces that touch at the Vertex have no cut to trace from it: no turn lies on one.
    let Ok(cut) = fa.surface().intersect_through(fb.surface(), &search, &hints, tol) else {
        return Ok(Vec::new());
    };
    let mut turns: Vec<Turn> = Vec::new();
    for branch in &cut.branches {
        let BranchEnds::Open(start, end) = branch.ends else {
            continue;
        };
        let at_start = cut.points[start].hint == Some(0);
        if !at_start && cut.points[end].hint != Some(0) {
            continue;
        }
        let branch_tol = larger_tolerance(tol, branch.tolerance());
        let x = branch
            .curve
            .intersect_surface(
                surface,
                branch.t0,
                branch.t1,
                surface.grown_range(band, width),
                branch_tol,
            )
            .map_err(|why| BlendError::IntersectionFailed(BlendCell::Blend(edge), SewPartner::Face(fb.id()), why))?;
        let beside_the_vertex: Vec<CurveSurfacePoint> = x
            .points
            .iter()
            .filter(|p| !p.position.coincides(origin, branch_tol + branch_tol))
            .copied()
            .collect();
        let Some(p) = first_piercing(&beside_the_vertex, at_start) else {
            continue;
        };
        if between.turns_at(&between.sides(world, p.position, branch_tol), 0, last) != Some(true) {
            continue;
        }
        let (t0, t1) = if at_start { (branch.t0, p.t) } else { (p.t, branch.t1) };
        turns.push(Turn {
            faces,
            point: CapJointPoint {
                position: p.position,
                tol: branch_tol,
                on_edge: None,
                seam: Some(CapSeam::Cut(Box::new(CapCut {
                    vertex: v,
                    curve: branch.curve.clone(),
                    t0,
                    t1,
                    from_start: at_start,
                    on: [(fa.id(), branch.pcurve_a.clone()), (fb.id(), branch.pcurve_b.clone())],
                    tol: branch_tol,
                }))),
            },
            on_blend: p.uv,
            on_faces: [branch.pcurve_a.eval(p.t), branch.pcurve_b.eval(p.t)],
            at_vertex: false,
        });
    }
    Ok(turns)
}

/// The simple paths between the first and last visits. The graph uses visit indices so different
/// sectors of the same Face remain distinct. A unique path gives the turns in traversal order.
///
/// # Preconditions
/// `visits` is at least one. Each turn joins two visits below `visits`.
///
/// # Cost
/// O(visits + turns) time and space.
fn way_over(visits: usize, turns: &[Turn]) -> SimplePaths {
    let edges: Vec<_> = turns.iter().map(|t| Some((t.faces[0], t.faces[1]))).collect();
    simple_paths(visits, &edges, 0, visits - 1)
}

/// Where the contact curve of the other side of one round of a mitre meets the blend of the other round
/// ([`PieceCap::mitred`]).
#[derive(Clone, Copy, Debug)]
struct MitreMeeting {
    /// The place.
    position: Vec3,
    /// The tolerance of the contact curve there; at the end of the rim on an Edge, that of the curve and the Edge, or
    /// the distance of the end from the other blend where that is larger.
    tol: f64,
    /// How well the place is known along the contact curve: its tolerance over the sine of the angle at which the
    /// curve pierces the other blend, at least `tol`, and at most the largest local tolerance, what a vertex there can
    /// hold of it. On an Edge, which the curve crosses at a large angle, `tol`.
    reach: f64,
    /// Whether it lies inside the band of the other round, farther from its rim than `reach`; otherwise on the rim of
    /// its other side.
    inside: bool,
    /// The crossing of the contact curve with an Edge of its support that the place is, where the curve crosses an
    /// Edge within the reach of the place where it pierces the other blend on its support, or where the curve leaves
    /// its support across that Edge before it pierces the other blend ([`PieceCap::mitred`]).
    on_edge: Option<EdgeCrossing>,
    /// Where the curve pierces the other blend, with the tolerance of the curve: the place, within its reach of it
    /// where it is on an Edge, or beyond the support where the place is the end of the rim.
    pierces: (Vec3, f64),
}

/// A place where the mitre of two rounds can end, Y ([`PieceCap::mitred`]).
///
/// Invariant: `tol` is at least `known`. Established by [`PieceCap::mitred`]; [`PieceCap::mitre_to`] raises it to what
/// holds the end of the mitre.
#[derive(Clone, Debug)]
struct MitreTip {
    /// The round whose rim ends there while the cap of the other goes on; none where both end there.
    smaller: Option<usize>,
    /// The place.
    position: Vec3,
    /// How well the place is known, and with it the mitre that ends there.
    known: f64,
    /// The tolerance of the corner there: it holds the ends of all curves that meet in it.
    tol: f64,
    /// The length of the Edge from there to the end of the other rim, along which the cap of the larger round goes on;
    /// none where it goes on along no Edge or ends there.
    stretch: Option<f64>,
    /// Where on an Edge the place lies that both rims share.
    shared: Option<CapPointOn>,
}

impl MitreTip {
    /// The one place for the ends of two rims on the Edge that both cross, at `rims`, each with the tolerance to which
    /// the contact curve that ends there is known: the crossing `on` where they are not told apart from each other,
    /// otherwise the middle between them on the Edge. Its tolerance holds both ends and that of the Edge.
    ///
    /// # Cost
    /// One projection onto the curve of the Edge.
    fn shared(world: &World, on: &EdgeCrossing, rims: [(Vec3, f64); 2]) -> MitreTip {
        let [(p, p_tol), (q, q_tol)] = rims;
        let (t, position) = if p.coincides(q, p_tol + q_tol) {
            (on.t, on.position)
        } else {
            let edge = world.edge(on.edge);
            let (t, _) = edge.curve().project((p + q) * 0.5, edge.t0(), edge.t1());
            (t, edge.curve().eval(t))
        };
        let point = CapPoint {
            position,
            tol: on.tol,
            on: CapPointOn::Edge(on.edge, t),
        };
        MitreTip {
            smaller: None,
            position,
            known: largest_tolerance([on.tol, p_tol, q_tol]),
            tol: point.corner_tolerance(rims[0], rims[1]),
            stretch: None,
            shared: Some(point.on),
        }
    }

    /// Whether a corner of the tolerance `tol` can stand there: no wider than the largest local tolerance, and beside a
    /// stretch of an Edge no wider than leaves that the minimum size of an Edge ([`MIN_FEATURE_FACTOR`]).
    fn admits(&self, tol: f64) -> bool {
        let leaves = |length: f64| {
            compare_with_tolerance(length, MIN_FEATURE_FACTOR * tol, LINEAR_RESOLUTION) == Comparison::Greater
        };
        !exceeds_local_tolerance(tol) && self.stretch.is_none_or(leaves)
    }
}

/// The mitre of two pieces from X to Y ([`PieceCap::mitred`]): its curve over [t0, t1], running from X where
/// `from_x`, with its curves on the blend surfaces of the first and of the second piece and its tolerance.
struct MitreCurve {
    curve: Curve,
    t0: f64,
    t1: f64,
    from_x: bool,
    on: [PCurve; 2],
    tol: f64,
}

impl MitreCurve {
    /// Carry a section of one band onto the other and measure the deviation over the full section. `tol` is how well
    /// the section lies on its own band and `ends` how well the two places it runs between are known. Its tolerance is
    /// the first with the deviation. No mitre where the second with the deviation exceeds the largest local tolerance:
    /// the section stands for the cut of both bands only where it is told as well as a corner can hold.
    ///
    /// # Errors
    /// The projection error if the PCurve cannot be fitted on the other Surface.
    fn projected(
        (curve, on_own): (Curve, PCurve),
        (t0, t1): (f64, f64),
        (own, other): (usize, &Surface),
        from_x: bool,
        (tol, ends): (f64, f64),
    ) -> Result<Option<Self>, IntersectionError> {
        let (on_other, fitted) = curve.pcurve_on(other, t0, t1, false)?;
        let off = fitted + curve.deviation_on_surface(other, &on_other, t0, t1);
        if exceeds_local_tolerance(ends + off) {
            return Ok(None);
        }
        let on = if own == 0 {
            [on_own, on_other]
        } else {
            [on_other, on_own]
        };
        Ok(Some(Self {
            curve,
            t0,
            t1,
            from_x,
            on,
            tol: tol + off,
        }))
    }

    /// Its end at Y.
    fn end(&self) -> Vec3 {
        self.curve.eval(if self.from_x { self.t1 } else { self.t0 })
    }

    /// The common cut on band `n`, directed from X to Y, with the opposite piece at `other`.
    fn segment(&self, n: usize, other: usize) -> CapSegment {
        CapSegment {
            against: CapAgainst::Piece(other),
            curve: self.curve.clone(),
            t0: self.t0,
            t1: self.t1,
            forward: self.from_x,
            on_blend: self.on[n].clone(),
            on_face: Some(self.on[1 - n].clone()),
            tol: self.tol,
        }
    }
}

/// A cap edge on one face of the way, with the parameter of its branch at each exit there, before its right end and
/// after its left one ([`face_segment`]).
struct FaceCut {
    segment: CapSegment,
    exits: [Option<f64>; 2],
    /// Required tolerances at the two stops, in traversal order.
    tolerances: [f64; 2],
}

/// The cap edges of a way in its order, with the joints between them ([`way_segments`]).
struct WaySegments {
    segments: Vec<CapSegment>,
    joints: Vec<CapJointPoint>,
    tolerances: [f64; 2],
}

/// The cap edge on the face `face_id` of the blend surface `surface` of the blended `edge` (a band `band` in its
/// parameters, of the width `width`) between the two points `a` and `b` of the way (each with its tolerance): the
/// branch of the blend surface and the surface of the face between them that runs across the band
/// ([`GeometricAlgorithmsSurface::intersect_through`], in the range about the chord; its middle in `band`), running
/// from a to b where it is `forward`; with the parameter of the branch at each of the `exits` (before b, after a),
/// where it leaves the Face and continues on its Surface to a cap point beyond the boundary. Where the
/// branch runs along the boundary of the face and no exit is asked, the cap edge is the stretch of the Edge there
/// ([`edge_segment`]). None where no branch runs between them across the band, the branch crosses the boundary of
/// the face anywhere but at them and at the exits, misses an exit, or runs along the boundary on no one Edge. A
/// branch inside the face shrinks it, one beside it lets it grow.
///
/// # Errors
/// [`BlendError::IntersectionFailed`] where the intersection or the crossings with the boundary of the face fail.
///
/// # Cost
/// The tracing of one branch between two points and its crossings with the boundary of the face.
fn face_segment(
    world: &World,
    (edge, surface, band, width): (EdgeId, &Surface, Box2, f64),
    face_id: FaceId,
    [(a, a_tol), (b, b_tol)]: [(Vec3, f64); 2],
    exits: [Option<(Vec3, f64)>; 2],
) -> Result<Option<FaceCut>, BlendError> {
    let failed = |why| BlendError::IntersectionFailed(BlendCell::Blend(edge), SewPartner::Face(face_id), why);
    let face = world.face(face_id);
    let tol = larger_tolerance(a_tol, b_tol);
    // The cut bulges from its chord by less than the chord: neither surface is curved like the blend across it.
    let chord = a.dist(b);
    let search = SearchRegion {
        uv_a: about_chord(surface, band, [a, b]),
        uv_b: about_chord(face.surface(), face.surface().grown_range(face.uv_box(), width), [a, b]),
        space: Box3::from_points([a, b]).expanded(chord),
    };
    let hints = pm_geometric_algorithms::Hints {
        through: vec![a, b],
        ..pm_geometric_algorithms::Hints::default()
    };
    let x = surface
        .intersect_through(face.surface(), &search, &hints, tol)
        .map_err(failed)?;
    // The cap edge runs across the band of the piece. A face that cuts the tube of the blend in a closed curve has two
    // arcs between the two points, one across the band and one around the back of the tube: the one whose middle lies
    // in the band.
    let across_the_band = |index: usize| {
        let branch = &x.branches[index];
        let middle = branch.pcurve_a.eval((branch.t0 + branch.t1) / 2.0);
        let (near, (pu, pv)) = (band.center(), surface.periods());
        band.contains(Vec2::new(
            pu.map_or(middle.x, |p| unroll(middle.x, near.x, p)),
            pv.map_or(middle.y, |p| unroll(middle.y, near.y, p)),
        ))
    };
    let Some((index, forward)) = super::trace::branches_between(&x).find(|&(index, _)| across_the_band(index)) else {
        return Ok(None);
    };
    let branch = &x.branches[index];
    let crossings = face
        .crossings(
            &branch.curve,
            &branch.pcurve_b,
            branch.t0,
            branch.t1,
            branch.tolerance(),
        )
        .map_err(failed)?;
    // The cut meets the boundary of the face at its two points and at its exits; anywhere else it leaves the face.
    let at = |t: f64, (q, q_tol): (Vec3, f64)| branch.curve.eval(t).coincides(q, q_tol + branch.tolerance());
    // Without an exit the cut lies on one side of the boundary from a to b or runs along it, which its middle tells.
    // With one its middle can be the exit itself. There a run along the boundary is a crossing below that is no point
    // or that reaches from one of the places to the next.
    let middle = branch.pcurve_b.eval((branch.t0 + branch.t1) / 2.0);
    if exits.iter().all(Option::is_none)
        && let Containment::Boundary(lane, _) = face.classify(middle)
    {
        let supports: Vec<FaceId> = world.edge(edge).faces().map(|f| f.id()).collect();
        return edge_segment((edge, surface, &supports), face.lane_at(lane), [(a, a_tol), (b, b_tol)]);
    }
    // A crossing can reach a stop along a stretch classified on the boundary. All its Lane hits
    // must be point hits that fit in a single Vertex there. Carry the reach of the hits at that
    // stop only. A shared interval instead needs the Edge it runs along.
    let mut tolerances = [a_tol, b_tol];
    let mut left = [None; 2];
    for crossing in &crossings {
        let covers = |q| at(crossing.t0, q) || at(crossing.t1, q);
        let mut stops = [(a, a_tol), (b, b_tol)]
            .into_iter()
            .map(Some)
            .chain(exits)
            .enumerate()
            .filter_map(|(i, q)| q.filter(|&q| covers(q)).map(|q| (i, q)));
        let Some((i, (point, _))) = stops.next() else {
            return Ok(None);
        };
        if stops.next().is_some() || !crossing.in_a_point() {
            return Ok(None);
        }
        if i < 2 {
            for span in &crossing.lanes {
                let gap = branch.curve.eval(span.t0).dist(point);
                tolerances[i] = larger_tolerance(tolerances[i], gap);
            }
            if exceeds_local_tolerance(tolerances[i]) {
                return Ok(None);
            }
        } else {
            let Some(q) = exits[i - 2] else {
                unreachable!("only a present exit can be a stop");
            };
            let Some(t) = [crossing.t0, crossing.t1].into_iter().find(|&t| at(t, q)) else {
                return Ok(None);
            };
            left[i - 2] = Some(t);
        }
    }
    if exits.iter().zip(left).any(|(q, t)| q.is_some() != t.is_some()) {
        return Ok(None);
    }
    let segment = CapSegment {
        against: CapAgainst::Face(face_id),
        curve: branch.curve.clone(),
        t0: branch.t0,
        t1: branch.t1,
        forward,
        on_blend: branch.pcurve_a.clone(),
        on_face: Some(branch.pcurve_b.clone()),
        tol: larger_tolerance(tol, branch.tolerance()),
    };
    Ok(Some(FaceCut {
        segment,
        exits: left,
        tolerances,
    }))
}

/// The cap edge between the points `a` and `b` of the way (each with its tolerance) where the cut of the blend surface
/// `surface` of the blended `edge` (on the faces `supports`) with a Face runs along the boundary of that Face, on the
/// Edge of `lane`: the stretch of that Edge between the feet of the two points on it ([`CapAgainst::Edge`]), with its
/// curve on the blend fitted in the parameter of the Edge and its tolerance the distance of the stretch from the blend,
/// at least that of the Edge; the tolerances of the two points are those of their corners. The mitre of two rounds that
/// do not meet symmetrically ends on the Edge between their other supports beside the place where the contact curve of
/// the larger round ends on it; between the two places that round touches its support within the tolerance, and its rim
/// is the Edge. A corner at one of the points holds its own tolerance and the end of the stretch, which lies beside the
/// point by the distance of its foot: None where that distance with the tolerance of the stretch, or the tolerance of
/// the point, exceeds the largest local tolerance, or where both feet are one place of the Edge. None also where the
/// Face beyond the Edge is no support of the blend: only a support ends at the Edge with its strip.
///
/// # Errors
/// [`BlendError::IntersectionFailed`] where the curve of the stretch on the blend cannot be fitted.
///
/// # Cost
/// Two projections onto the Edge and one fit of a curve on a surface.
fn edge_segment(
    (edge, surface, supports): (EdgeId, &Surface, &[FaceId]),
    lane: LaneRef<'_>,
    [(a, a_tol), (b, b_tol)]: [(Vec3, f64); 2],
) -> Result<Option<FaceCut>, BlendError> {
    let failed = |why| BlendError::IntersectionFailed(BlendCell::Blend(edge), SewPartner::Face(lane.face().id()), why);
    let along = lane.edge();
    // Beyond the Edge lies a support of the blend, whose strip the Edge bounds there: that Face ends at the Edge, and
    // the blend takes its place along it.
    let capping = lane.face().id();
    let beyond_is_a_support = along.faces().any(|f| f.id() != capping && supports.contains(&f.id()));
    if !beyond_is_a_support {
        return Ok(None);
    }
    let curve = along.curve();
    let tol = floored_tolerance(along.tolerance());
    let [(ta, da), (tb, db)] = [a, b].map(|x| curve.project(x, along.t0(), along.t1()));
    let corners_hold = |stretch: f64| {
        [(da, a_tol), (db, b_tol)]
            .iter()
            .all(|&(beside, own)| !exceeds_local_tolerance(larger_tolerance(own, beside + stretch)))
    };
    if !corners_hold(tol) || same_parameter(ta, tb) {
        return Ok(None);
    }
    let forward = compare_exact(ta, tb, "the places of two points on one Edge, apart") == Ordering::Less;
    let (t0, t1) = if forward { (ta, tb) } else { (tb, ta) };
    let (on_blend, deviation) = curve.pcurve_on(surface, t0, t1, false).map_err(failed)?;
    let off = curve.deviation_on_surface(surface, &on_blend, t0, t1);
    let segment = CapSegment {
        against: CapAgainst::Edge(along.id()),
        curve: curve.clone(),
        t0,
        t1,
        forward,
        on_blend,
        on_face: Some(lane.pcurve().clone()),
        tol: larger_tolerance(tol, deviation + off),
    };
    if !corners_hold(segment.tol) {
        return Ok(None);
    }
    Ok(Some(FaceCut {
        segment,
        exits: [None, None],
        tolerances: [a_tol, b_tol],
    }))
}

/// The cap edges of the way over `faces` between the points `stops` (each with its tolerance, one more than the faces),
/// in the order of the way, with the joints `joints` between them; where a side leaves its face at the end of the way
/// for a cap point on the continued Surface (`exits`, left and right), split the cut at its exit. The part
/// beyond it ([`CapAgainst::Beyond`]) bounds an end Face or a free rim. None where a Face has no cap Edge
/// ([`face_segment`]).
///
/// # Preconditions
/// `stops` holds one point more than `faces`, `joints` one fewer than `faces`.
///
/// # Errors
/// Those of [`face_segment`].
///
/// # Cost
/// Per face that of [`face_segment`].
fn way_segments(
    world: &World,
    ball: (EdgeId, &Surface, Box2, f64),
    (faces, stops): (&[FaceId], &[(Vec3, f64)]),
    joints: Vec<CapJointPoint>,
    exits: [Option<CapJointPoint>; 2],
) -> Result<Option<WaySegments>, BlendError> {
    assert!(
        stops.len() == faces.len() + 1 && joints.len() + 1 == faces.len(),
        "a way has a stop more than faces and a joint fewer"
    );
    let last = faces.len() - 1;
    let mut reach: Vec<_> = stops.iter().map(|&(_, tol)| tol).collect();
    let mut segments: Vec<CapSegment> = Vec::with_capacity(faces.len() + 2);
    for (j, &face) in faces.iter().enumerate() {
        let here = [
            exits[0].as_ref().filter(|_| j == 0).map(|p| (p.position, p.tol)),
            exits[1].as_ref().filter(|_| j == last).map(|p| (p.position, p.tol)),
        ];
        let Some(FaceCut {
            segment,
            exits: at_exits,
            tolerances,
        }) = face_segment(world, ball, face, [stops[j], stops[j + 1]], here)?
        else {
            return Ok(None);
        };
        for side in 0..2 {
            reach[j + side] = larger_tolerance(reach[j + side], tolerances[side]);
        }
        let [start, end] = segment.ends();
        let mut cut = |from: f64, to: f64, against: CapAgainst| {
            let (t0, t1, forward) = match compare_exact(from, to, "the ends of a part of a cap edge, apart") {
                Ordering::Less => (from, to, true),
                Ordering::Greater | Ordering::Equal => (to, from, false),
            };
            segments.push(CapSegment {
                against,
                t0,
                t1,
                forward,
                ..segment.clone()
            });
        };
        let beyond = CapAgainst::Beyond(face);
        let inner = [at_exits[0].unwrap_or(start), at_exits[1].unwrap_or(end)];
        if let Some(t) = at_exits[0] {
            cut(start, t, beyond);
        }
        cut(inner[0], inner[1], segment.against);
        if let Some(t) = at_exits[1] {
            cut(t, end, beyond);
        }
    }
    let [exit_left, exit_right] = exits;
    let mut out_joints: Vec<CapJointPoint> = Vec::with_capacity(joints.len() + 2);
    out_joints.extend(exit_left);
    out_joints.extend(joints.into_iter().zip(&reach[1..]).map(|(mut joint, &tol)| {
        joint.tol = tol;
        joint
    }));
    out_joints.extend(exit_right);
    Ok(Some(WaySegments {
        segments,
        joints: out_joints,
        tolerances: [reach[0], reach[faces.len()]],
    }))
}

/// The wall visits that can still change partner after testing the physical seams. A joint is directed from its
/// incident Face at its Vertex. Traversing the inverse of an unpierced seam restores the same visit, including
/// where more unpierced seams have been crossed and retraced in between. A pierced seam always keeps both visits.
///
/// Invariant: one more visit than joint, each turn indexed by its two adjacent visits. Established by `push`.
struct WallWalk {
    faces: Vec<FaceId>,
    joints: Vec<CapJoint>,
    turns: Vec<Turn>,
}

impl WallWalk {
    /// Begin on the Face of the left cap point.
    fn new(first: FaceId) -> Self {
        Self {
            faces: vec![first],
            joints: Vec::new(),
            turns: Vec::new(),
        }
    }

    /// Append the next visit, with its turn where the seam pierces the band. An absent turn proves a miss
    /// on the entire Edge, hence also at a previous visit from its opposite Vertex.
    fn push(&mut self, joint: CapJoint, face: FaceId, turn: Option<Turn>) {
        let j = self.joints.len();
        if turn.is_none()
            && let Some(back) = self.joints.last()
            && back.edge == joint.edge
            && back.vertex != joint.vertex
            && self.faces[j - 1] == face
        {
            self.joints.pop();
            self.faces.pop();
            return;
        }
        self.joints.push(joint);
        self.faces.push(face);
        self.turns.extend(turn);
    }
}

/// The cap edges of the way over `faces` with the joints `joints` between its two ends `ends` (each with its
/// tolerance) on the blend of `ball`: the cap runs along the cuts of the blend with Faces of the way and turns from one
/// to another where a seam of both pierces the blend. The seams are asked in this order until the turns found join
/// the first Face to the last in exactly one way:
///
/// 1. the Edge of each joint, the body's own seam of two neighbours of the way;
/// 2. for a joint without a turn, the continuation of its Edge beyond its Vertex: both Faces grow along it;
/// 3. for two Faces of the way with others between them that all share one Vertex, the Curve in which their Surfaces
///    meet, from that Vertex: the Faces between them are no part of the cap where the solid behind the wall of all of
///    them has an edge of the two Surfaces there ([`Wall::turns_at`]), and both grow along that Curve.
///
/// Every turn of that way is proved where it is taken, before a cap edge is traced: each of its two cap edges leaves
/// it, along the cut of the blend with its Face towards its other end, where the solid behind the wall of the two
/// Faces, and of those left out between them, ends at the Surface of that Face ([`Wall::ends_at`]): across a convex
/// Edge of the Body on the material side of the Surface of the other Face, across a concave one on its other side,
/// told by the direction of the cut at the turn against the normal of the other Face there. Two neighbours of the
/// way that are tangent at the turn continue each other, and the cap passes from one onto the other. The Faces left
/// out are asked for their sides as far as the width of the strip beyond them. Then per Face of the way the cap edge
/// between its two points ([`way_segments`], with the `exits`).
///
/// None where a joint lies on the blend somewhere, the turns join the first Face to the last in no way or in more
/// than one, a turn of the way lies at a Vertex of its Edge, a cap edge would leave a turn where the solid does not
/// end at its Surface or along the Surface of the other Face, or a Face has no cap edge between its points
/// ([`way_segments`]).
///
/// # Preconditions
/// `faces` holds at least one visit. Each joint joins two successive visits, on an Edge of both Faces.
///
/// # Errors
/// [`BlendError::IntersectionFailed`] where an intersection or the crossings with the boundary of a Face fail.
///
/// # Cost
/// Per joint one intersection of a Curve with the blend surface, and the same again per kind of seam asked; per Face
/// turn three normals, and one side per Face it leaves out; per Face of the way the tracing of one branch between two
/// points and its crossings with the boundary of the Face.
fn wall_way(
    world: &World,
    ball: CapBall<'_>,
    (faces, joints): (&[FaceId], &[CapJoint]),
    ends: [(Vec3, f64); 2],
    exits: [Option<CapJointPoint>; 2],
    along: &Continuations,
) -> Result<Option<WaySegments>, BlendError> {
    assert!(joints.len() + 1 == faces.len(), "a way has a joint fewer than Faces");
    let width = ball.3;
    let mut walk = WallWalk::new(faces[0]);
    let mut seen = BTreeSet::new();
    for (n, &joint) in joints.iter().enumerate() {
        if !seen.insert((faces[n], joint.edge, joint.vertex)) {
            return Ok(None);
        }
        let j = walk.joints.len();
        let at = (&joint, [j, j + 1], [faces[n], faces[n + 1]]);
        let Ok(turn) = turn_on_the_joint(world, ball, at)? else {
            return Ok(None);
        };
        walk.push(joint, faces[n + 1], turn);
    }
    let WallWalk {
        faces,
        joints,
        mut turns,
    } = walk;
    // How far a seam is followed from the Vertex `v`: to the farther end of the way, and one width of the strip
    // beyond, within which the band lies.
    let length_from = |v: VertexId| {
        let origin = world.vertex(v).point();
        larger_exact(
            origin.dist(ends[0].0),
            origin.dist(ends[1].0),
            "distances to the two ends of a way, the larger of which bounds its seams; a tie changes nothing",
        ) + width
    };
    // The wall of the Faces of the way from `i` to `j`, both included.
    let wall_between = |i: usize, j: usize| {
        Wall::new(
            world,
            &faces[i..=j],
            joints[i..j].iter().map(|joint| (joint.edge, joint.vertex)),
            width,
        )
    };
    let mut way = way_over(faces.len(), &turns);
    if way == SimplePaths::Disconnected {
        for (j, joint) in joints.iter().enumerate() {
            if turns.iter().all(|turn| turn.faces != [j, j + 1]) {
                let at = (joint, [j, j + 1], [faces[j], faces[j + 1]]);
                let reach = (length_from(joint.vertex), along);
                turns.extend(turn_beyond_the_joint(world, ball, at, reach)?);
            }
        }
        way = way_over(faces.len(), &turns);
    }
    if way == SimplePaths::Disconnected {
        for i in 0..faces.len() {
            for j in i + 2..faces.len() {
                let v = joints[i].vertex;
                if faces[i] != faces[j] && joints[i..j].iter().all(|joint| joint.vertex == v) {
                    let between = wall_between(i, j);
                    turns.extend(turns_off_the_edges(
                        world,
                        ball,
                        &between,
                        (v, [i, j], faces[j]),
                        length_from(v),
                    )?);
                }
            }
        }
        way = way_over(faces.len(), &turns);
    }
    let SimplePaths::Unique(way) = way else {
        return Ok(None);
    };
    if way.iter().any(|&n| turns[n].at_vertex) {
        return Ok(None);
    }
    // The Faces of the way the cap runs over, as indices, from the first to the last.
    let mut over = vec![0];
    let mut stops = vec![ends[0]];
    for &n in &way {
        let turn = &turns[n];
        let at = over[over.len() - 1];
        over.push(if turn.faces[0] == at {
            turn.faces[1]
        } else {
            turn.faces[0]
        });
        stops.push((turn.point.position, turn.point.tol));
    }
    stops.push(ends[1]);
    // Every turn is proved before a cap edge is traced: each of the two cap edges leaves it where the solid behind
    // the wall of its two Faces, and of those left out between them, ends at its Surface. A cap edge leaves the turn
    // along the cut of the blend with its Face, towards its other end.
    let surface = ball.1;
    for (n, &turn) in way.iter().enumerate() {
        let turn = &turns[turn];
        let (from, to) = (over[n], over[n + 1]);
        let (i, j) = (from.min(to), from.max(to));
        let position = turn.point.position;
        let tol = larger_tolerance(turn.point.tol, larger_tolerance(stops[n].1, stops[n + 2].1));
        let normal_of = |f: usize| {
            let uv = turn.on_faces[usize::from(turn.faces[1] == f)];
            world.face(faces[f]).normal(uv).normalized()
        };
        let (Some(blend_normal), Some(normal_from), Some(normal_to)) = (
            surface.normal(turn.on_blend.x, turn.on_blend.y).normalized(),
            normal_of(from),
            normal_of(to),
        ) else {
            return Ok(None);
        };
        // At a smooth joint the Faces continue each other by construction. Where no such continuity
        // is known, the tangent planes at this turn alone can still agree within tolerance.
        let smooth = turn.point.on_edge.is_some_and(|(edge, _)| world.edge(edge).is_smooth());
        if j == i + 1 && (smooth || normal_from.is_parallel_within(normal_to, width, tol)) {
            continue;
        }
        let leaving = |normal: Vec3, towards: Vec3| -> Option<Vec3> {
            let along = blend_normal.cross(normal).normalized()?;
            let chord = (towards - position).normalized()?;
            match along.side_within(chord, width, tol) {
                Comparison::Greater => Some(along),
                Comparison::Less => Some(-along),
                Comparison::Within => None,
            }
        };
        let (Some(leaves_from), Some(leaves_to)) =
            (leaving(normal_from, stops[n].0), leaving(normal_to, stops[n + 2].0))
        else {
            return Ok(None);
        };
        let between = wall_between(i, j);
        let (a, b) = (between.index(faces[from]), between.index(faces[to]));
        let sides_with = |of: usize, side: Comparison| -> Vec<Comparison> {
            (0..between.faces().len())
                .map(|m| {
                    if m == of {
                        side
                    } else if m == a || m == b {
                        Comparison::Within
                    } else {
                        between.side(world, m, position, tol)
                    }
                })
                .collect()
        };
        let from_holds = between.ends_at(&sides_with(b, leaves_from.side_within(normal_to, width, tol)), a);
        let to_holds = between.ends_at(&sides_with(a, leaves_to.side_within(normal_from, width, tol)), b);
        if from_holds != Some(true) || to_holds != Some(true) {
            return Ok(None);
        }
    }
    let way_faces: Vec<FaceId> = over.iter().map(|&f| faces[f]).collect();
    let way_joints: Vec<CapJointPoint> = way.iter().map(|&n| turns[n].point.clone()).collect();
    let Some(path) = way_segments(world, ball, (&way_faces, &stops), way_joints, exits)? else {
        return Ok(None);
    };
    // Two tangent walls can meet the band in reverse order. Their normals agree at
    // the joint even when the path returns along its incoming tangent. Read the
    // directions on the actual bounded Curves, including turns beyond the rim.
    for (joint, pair) in path.joints.iter().zip(path.segments.windows(2)) {
        let edge = match &joint.seam {
            Some(CapSeam::Continued(edge, ..)) => *edge,
            Some(CapSeam::Cut(_)) => continue,
            None => match joint.on_edge {
                Some((edge, _)) => edge,
                None => continue,
            },
        };
        if !world.edge(edge).is_smooth() {
            continue;
        }
        let (Some(a), Some(b)) = (pair[0].along(pair[0].ends()[1]), pair[1].along(pair[1].ends()[0])) else {
            return Ok(None);
        };
        let tol = larger_tolerance(joint.tol, pair[0].tol + pair[1].tol);
        match a.side_within(b, width, tol) {
            Comparison::Greater => {}
            Comparison::Within | Comparison::Less => return Ok(None),
        }
    }
    Ok(Some(path))
}

/// The range of the parameters of `surface` about the chord of the points `ends`: the box of their feet in `region`,
/// grown by the length of the chord, within which a cut of two surfaces between them that bulges from its chord by
/// less than the chord lies.
///
/// # Cost
/// Two projections onto the surface.
fn about_chord(surface: &Surface, region: Box2, ends: [Vec3; 2]) -> Box2 {
    let feet = ends.map(|p| surface.project(p, region).0);
    surface.grown_range(Box2::from_points(feet), ends[0].dist(ends[1]))
}

/// What a cap edge is the cut of the blend with.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum CapAgainst {
    /// The plane of an end through two creases. The end Face is built from the cut.
    Section,
    /// An exposed rim, in the direction inherited from the input sheet.
    Rim(Direction),
    /// A face of the body.
    Face(FaceId),
    /// The blend of another piece of the round whose chain ends at the same vertex, by its index among the traced
    /// pieces: the cap edge is the mitre of both blends, a cap edge of both pieces.
    Piece(usize),
    /// The Surface of a wall beyond its exit. The cut runs to a cap point inside the support on the foot of
    /// an end Face ([`CapPointOn::Continued`]) or outside the support on a free rim ([`CapPointOn::Over`]).
    Beyond(FaceId),
    /// An Edge of a Face of the way along which the cut of the blend with that Face runs, within the tolerances: the
    /// stretch of the Edge between two points of the way. The blend meets the Face along the Edge, and the Face beyond
    /// the Edge ends there. The curve of the cap edge is that of the Edge, in its parameter.
    Edge(EdgeId),
}

/// One edge of a cap: the cut of the blend with one face of its way or with the blend of another piece, from one point
/// of the way to the next.
///
/// Invariant: `curve` over [`t0`, `t1`] runs on the blend surface of its piece (`on_blend`) and on the surface of
/// what it is cut with (`on_face`) within `tol`, from the left end to the right one of its stretch of the way where
/// `forward`, the other way otherwise. Established by the cap tracers and the cuts of end planes.
#[derive(Clone, Debug)]
pub(super) struct CapSegment {
    /// What it is the cut with.
    pub against: CapAgainst,
    /// The curve in space.
    pub curve: Curve,
    /// Start of its range.
    pub t0: f64,
    /// End of its range.
    pub t1: f64,
    /// It runs from left to right.
    pub forward: bool,
    /// The curve on the blend surface, in the parameter of `curve`.
    pub on_blend: PCurve,
    /// The curve on the surface of the face, or on the blend surface of the other piece.
    /// Absent on a sheet rim with no opposite Lane or a section whose plane supplies its PCurve later.
    pub on_face: Option<PCurve>,
    /// The largest deviation of the curve from both surfaces, at least the linear resolution.
    pub tol: f64,
}

impl CapSegment {
    /// The parameters of the segment at its left and its right end.
    pub fn ends(&self) -> [f64; 2] {
        if self.forward {
            [self.t0, self.t1]
        } else {
            [self.t1, self.t0]
        }
    }

    /// The unit tangent of the segment at `t` in the direction of the way, from left to right; none where the curve
    /// stands still.
    fn along(&self, t: f64) -> Option<Vec3> {
        let d = self.curve.derivative(t).normalized()?;
        Some(if self.forward { d } else { -d })
    }
}

/// A joint of a traced cap: where the cap turns from the cut with one Face of its wall to the cut with another, on
/// the Edge between them or on a seam off the Edges; where it leaves its Face at an exit; or, at a mitre, the contact
/// curve of the other blend between its band and its other support.
///
/// Invariant: `position` is the point of the Edge at its parameter in `on_edge`, inside the Edge, on the blend
/// surface within `tol`; with a seam the point of the seam at its parameter there, on the blend surface within `tol`;
/// at a mitre a point of that contact curve on the blend surface within `tol`. Not both an Edge and a seam.
#[derive(Clone, Debug)]
pub(super) struct CapJointPoint {
    /// The point.
    pub position: Vec3,
    /// Its tolerance: that of the Edge, the seam or the contact curve and of the intersection, at least the linear
    /// resolution.
    pub tol: f64,
    /// The Edge and the parameter of the point on it; none on a seam and at a mitre.
    pub on_edge: Option<(EdgeId, f64)>,
    /// The seam off the Edges of the Body that ends at the point: both Faces of the turn grow along it.
    pub seam: Option<CapSeam>,
}

impl CapJointPoint {
    /// The radius about this Point enclosing its own tolerance and the ends of the two cap edges that meet there,
    /// `before` to its left and `after` to its right. As at the ends of the cap ([`CapPoint::corner_tolerance`]) each
    /// contributes its distance from the Point plus its own tolerance.
    pub(super) fn corner_tolerance(&self, before: &CapSegment, after: &CapSegment) -> f64 {
        let end = |segment: &CapSegment, t: f64| self.position.dist(segment.curve.eval(t)) + segment.tol;
        largest_tolerance([self.tol, end(before, before.ends()[1]), end(after, after.ends()[0])])
    }
}

/// A seam of two Faces of a wall off the Edges of the Body, from a Vertex of the way to a turn of the cap: the two
/// Faces grow along it up to the cap, and it becomes the Edge between them there.
#[derive(Clone, Debug)]
pub(super) enum CapSeam {
    /// The continuation of the Edge between the two Faces beyond its Vertex where the way turns, with the parameter
    /// of the turn on the Curve of the continuation.
    Continued(EdgeId, f64, Box<CapContinued>),
    /// The Curve in which the Surfaces of two Faces meet that share a Vertex of the way but no Edge there.
    Cut(Box<CapCut>),
}

/// The Curve in which the Surfaces of two Faces of a wall meet, from a Vertex both share to a turn of the cap
/// ([`CapSeam::Cut`]).
///
/// Invariant: `curve` over [`t0`, `t1`] lies on the Surfaces of both Faces of `on` within `tol`, with its curve on
/// each; it starts at the Vertex where `from_start` and ends at the turn, the other way round otherwise.
#[derive(Clone, Debug)]
pub(super) struct CapCut {
    /// The Vertex.
    pub vertex: VertexId,
    /// The Curve in space.
    pub curve: Curve,
    /// Start of its range.
    pub t0: f64,
    /// End of its range.
    pub t1: f64,
    /// The Vertex lies at the start of the range, the turn at its end.
    pub from_start: bool,
    /// Per Face its Curve on the Surface of that Face, in the parameter of `curve`.
    pub on: [(FaceId, PCurve); 2],
    /// The largest deviation of the Curve from both Surfaces, at least the linear resolution.
    pub tol: f64,
}

/// Where the contact curve of a piece crosses an Edge of its support ([`super::trace::TracedPiece::edge_crossings`]):
/// the crease at a vertex of four edges where the chains of two pieces end ([`PieceCap::mitred_across`]), or the Edge
/// that a mitre ends on where its place on the curve is known worse than the largest local tolerance
/// ([`PieceCap::mitred`]).
#[derive(Clone, Copy, Debug)]
pub(super) struct EdgeCrossing {
    /// The Edge.
    pub edge: EdgeId,
    /// The parameter of the Edge there.
    pub t: f64,
    /// The parameter of the contact curve there.
    pub u: f64,
    /// The point, on the contact curve.
    pub position: Vec3,
    /// The tolerance of the contact curve and of the Edge there.
    pub tol: f64,
}

/// One of the two pieces of a mitre at a vertex where both chains end ([`PieceCap::mitred`]).
pub(super) struct MitreEnd<'p> {
    /// Its index among the traced pieces.
    pub index: usize,
    /// The piece.
    pub piece: &'p TracedPiece,
    /// Its end at the vertex: 0 at the start of its range, 1 at its end.
    pub k: usize,
    /// The side of its support common with the other piece.
    pub common: usize,
    /// The way of its other side from the vertex up to its cap point there ([`side_way`]).
    pub outer: &'p SideWay,
    /// The range of u over which the contact curve of its other side bounds the piece: its range, less what a mitre
    /// at the other end of the piece cuts away.
    pub outer_range: (f64, f64),
}

/// The cap of an end of a piece: the cap edges from the cap point on the left over the joints to that on the right,
/// with what [`super::trace::TracedPiece::locate`] asks of it.
///
/// Invariant: `segments` holds one segment more than `joints`; segment j runs from the left cap point (j = 0) or joint
/// j − 1 to joint j or the right cap point (the last), each on its face; `places` are the places along the edge on the
/// blend of the two cap points, `reach` and `inner` bound the places of the cap edges along the edge, `reach` outwards
/// from the piece; `outside` · (n × τ) points out of the piece at every point of a cap edge, n the normal of the blend
/// there and τ the unit tangent of the cap from left to right. Established by [`PieceCap::traced`].
#[derive(Clone, Debug)]
pub(super) struct PieceCap {
    /// The cap edges, from left to right.
    pub segments: Vec<CapSegment>,
    /// The joints between consecutive cap edges.
    pub joints: Vec<CapJointPoint>,
    /// The largest tolerance of the cap edges and of both cap points: how far from its curves the cap can lie, the ends
    /// that the corners at the cap points hold included.
    pub tol: f64,
    /// The cap points, left and right.
    pub points: [CapPoint; 2],
    /// The place along the edge on the blend of each cap point.
    pub places: [f64; 2],
    /// The farthest place along the edge the cap reaches on the blend, outwards from the piece.
    pub reach: f64,
    /// The innermost place along the edge the cap reaches on the blend: between it and `reach` the cap bounds the
    /// piece, nearer to the inside it does not.
    pub inner: f64,
    /// 1 or −1: the side of the cap edges on the blend away from the piece, as the factor of n × τ.
    outside: f64,
    /// Wall visits between the two cap points, including Faces whose interval vanished before the cut.
    /// Empty for a cap made solely of a mitre.
    pub wall: Vec<FaceId>,
    /// The face that the one face of its way is united with ([`CapEnd::unites`]): the sewing unites the two before it
    /// reroutes their loop along the cap.
    pub unites: Option<UnitedFaces>,
}

impl PieceCap {
    /// Whether this cap follows the exposed boundary of a sheet.
    ///
    /// # Cost
    /// O(1).
    pub(super) fn is_rim(&self) -> bool {
        matches!(self.segments[0].against, CapAgainst::Rim(_))
    }

    /// Which end of the rim segment meets the section at `u` in the interior of a run.
    /// No end on this section if the fragment stops short or lies entirely in it.
    ///
    /// # Cost
    /// O(1).
    pub(super) fn rim_end_at(&self, u: f64) -> Option<usize> {
        let [a, b] = self.places.map(|t| same_parameter(t, u));
        (self.is_rim() && a != b).then_some(usize::from(b))
    }

    /// Joins two consecutive stations of a rim on the circular band. Progress across the turning angle is
    /// proportional to the distance travelled along the path of the centre. The ends belong
    /// to the same oriented rim, with its direction measured from left to right.
    ///
    /// # Preconditions
    /// The piece has a constant ball radius. The ends lie on contacts or on shared sections.
    ///
    /// # Errors
    /// No cap where the section degenerates. An unresolved fit or length names the selected Edge.
    ///
    /// # Cost
    /// One section for equal stations. Otherwise one fit in the parameter plane and the quadrature
    /// over the centre path between stations for each sample of a procedural Surface.
    pub(super) fn rim(
        piece: &TracedPiece,
        k: usize,
        exits: [(CapPoint, f64); 2],
        direction: Direction,
    ) -> Result<Option<Self>, BlendError> {
        let [(left, a), (right, b)] = exits;
        let blend = &piece.blended;
        let failure = |_| {
            BlendError::IntersectionFailed(
                BlendCell::Blend(piece.edge),
                SewPartner::Edge(piece.edge),
                IntersectionError::NotConverged(left.position),
            )
        };
        let tol = larger_tolerance(left.tol, right.tol);
        let (curve, on_blend, t0, t1, tol) = if same_parameter(a, b) {
            let u = (a + b) / 2.0;
            (
                blend.cross_curve(u),
                blend.cross(u),
                piece.rim_place(0, u),
                piece.rim_place(1, u),
                tol,
            )
        } else {
            let fraction = |point: &CapPoint, at_contact| match point.on {
                CapPointOn::Joint(share) => share,
                _ => at_contact,
            };
            let (first, last) = (fraction(&left, 0.0), fraction(&right, 1.0));
            let length = |u| blend.centre_length(pm_numerics::Range::spanning(a, u));
            let total = length(b).map_err(failure)?;
            match classify(total, pm_numerics::MODEL_SPACING) {
                Comparison::Greater => {}
                Comparison::Less | Comparison::Within => return Err(failure(pm_numerics::SolveError::Singular)),
            }
            let exact = |t: f64| {
                let u = (1.0 - t) * a + t * b;
                let travel = length(u)? / total;
                let share = (1.0 - travel) * first + travel * last;
                Ok(blend.on_surface(u, piece.at_fraction(u, share)))
            };
            let (on, error) = blend.surface.fit_pcurve(vec![0.0, 1.0], None, exact).map_err(failure)?;
            let curve = SurfaceCurve::new(blend.surface.clone(), on.clone());
            (
                Curve::Surface(std::sync::Arc::new(curve)),
                on,
                0.0,
                1.0,
                larger_tolerance(tol, error),
            )
        };
        if compare_parameters(t0, t1) != Comparison::Less {
            return Ok(None);
        }
        let segment = CapSegment {
            against: CapAgainst::Rim(direction),
            curve,
            on_blend,
            on_face: None,
            t0,
            t1,
            forward: true,
            tol,
        };
        let mut cap = Self::assembled(
            (vec![segment], Vec::new()),
            [left, right],
            (&blend.surface, piece.width),
            (|uv| blend.place_of(uv, (a + b) / 2.0).x, &piece.contact(0).curve),
            k,
        );
        // Along a regular path the two stations are the extrema, including a constant station.
        if let Some(cap) = &mut cap {
            let ascending = compare_parameters(a, b) == Comparison::Less;
            (cap.reach, cap.inner) = if ascending == (k == 0) { (a, b) } else { (b, a) };
            cap.places = [a, b];
        }
        Ok(cap)
    }

    /// The cap edges of `end` on the blend of `ball` (the blended Edge, its blend surface, the band of the piece in its
    /// parameters and the width of the strip; the place along the Edge maps by `place`, with the left contact curve
    /// `left_contact` in that place), from the left cap point over the Faces of the way of `end` to the right one
    /// ([`wall_way`]): the cuts of the blend with those Faces, joined where their seams pierce the blend. With the
    /// place along the Edge of both cap points and the farthest place of the cap outwards, the end `k` of the piece (0
    /// at its start, 1 at its end). None where the way has no cap edges ([`wall_way`]), an exit has no place
    /// ([`exit_point`]), or the cap runs along the contact curve at the left cap point. A cap edge inside its Face
    /// shrinks it, one beside it lets it grow.
    ///
    /// # Errors
    /// [`BlendError::IntersectionFailed`] where an intersection or the crossings with the boundary of a Face fail.
    ///
    /// # Cost
    /// That of [`wall_way`]; [`CAP_SAMPLES`] places on the blend per cap edge.
    pub fn traced(
        world: &World,
        ball: CapBall<'_>,
        (place, left_contact): (impl Fn(Vec2) -> f64, &Curve),
        end: &CapEnd,
        k: usize,
        along: &Continuations,
    ) -> Result<Option<PieceCap>, BlendError> {
        let (edge, surface, band, width) = ball;
        let [left, right] = &end.points;
        let region = surface.grown_range(band, width);
        let mut exits: [Option<CapJointPoint>; 2] = [None, None];
        for (n, exit) in end.exits.iter().enumerate() {
            if let Some(exit) = exit {
                let Some(found) = exit_point(world, (edge, surface, region), exit)? else {
                    return Ok(None);
                };
                exits[n] = Some(found);
            }
        }
        let ends = [(left.position, left.tol), (right.position, right.tol)];
        let Some(WaySegments {
            segments,
            joints,
            tolerances,
        }) = wall_way(world, ball, (&end.faces, &end.joints), ends, exits, along)?
        else {
            return Ok(None);
        };
        let mut points = end.points.clone();
        for (point, tol) in points.iter_mut().zip(tolerances) {
            point.tol = tol;
        }
        let cap = PieceCap::assembled((segments, joints), points, (surface, width), (place, left_contact), k);
        Ok(cap.map(|cap| PieceCap {
            wall: end.faces.clone(),
            unites: end.unites,
            ..cap
        }))
    }

    /// The cap of the end `k` (0 at the start of its range, 1 at its end) of a piece from its cap edges from left to
    /// right with the joints between them, and its cap points: the places along the edge of both cap points (by
    /// `place`), the farthest place of the cap outwards and the innermost, and the side of the cap edges away from the
    /// piece, which the left contact curve `left_contact` tells at the left cap point, where it runs along the edge
    /// into the piece. None where the cap runs along that contact curve there, on the blend surface `surface` of the
    /// piece of the width `width`, or where that contact curve ends before the left cap point, which then belongs to
    /// another blend.
    ///
    /// # Preconditions
    /// `segments` holds one cap edge more than `joints`, in the order of the way, each on `surface`.
    ///
    /// # Cost
    /// [`CAP_SAMPLES`] places on the blend per cap edge.
    pub(super) fn assembled(
        (segments, joints): (Vec<CapSegment>, Vec<CapJointPoint>),
        points: [CapPoint; 2],
        (surface, width): (&Surface, f64),
        (place, left_contact): (impl Fn(Vec2) -> f64, &Curve),
        k: usize,
    ) -> Option<PieceCap> {
        let first = &segments[0];
        let last = &segments[segments.len() - 1];
        let places = [
            place(first.on_blend.eval(first.ends()[0])),
            place(last.on_blend.eval(last.ends()[1])),
        ];
        // The farthest sample outwards, and one step between samples beyond it.
        let outwards = if k == 0 { -1.0 } else { 1.0 };
        let samples: Vec<f64> = segments
            .iter()
            .flat_map(|s| {
                pm_numerics::part_bounds(s.t0, s.t1, CAP_SAMPLES - 1).map(|t| outwards * place(s.on_blend.eval(t)))
            })
            .collect();
        let far = samples.iter().copied().fold(f64::NEG_INFINITY, |a, b| {
            larger_exact(
                a,
                b,
                "places of samples, the farthest of which bounds the cap; a tie changes nothing",
            )
        });
        let near = samples.iter().copied().fold(f64::INFINITY, |a, b| {
            smaller_exact(
                a,
                b,
                "places of samples, the nearest of which bounds the cap; a tie changes nothing",
            )
        });
        let step = (far - near) / ((CAP_SAMPLES - 1) as f64);
        // At the left cap point the contact curve runs along the edge into the piece, inwards; the side of the cap away
        // from it is outside. A cap along the contact curve there crosses no band.
        let t = first.ends()[0];
        let uv = first.on_blend.eval(t);
        let tol = largest_tolerance(segments.iter().map(|s| s.tol).chain(points.iter().map(|p| p.tol)));
        let along = first.along(t)?;
        let normal = surface.normal(uv.x, uv.y).normalized()?;
        if !left_contact.evaluated_at(places[0]) {
            return None;
        }
        let inwards = left_contact.derivative(places[0]).normalized()? * -outwards;
        let side = normal.cross(along).normalized()?;
        let outside = match side.side_within(inwards, width, tol) {
            Comparison::Greater => -1.0,
            Comparison::Less => 1.0,
            Comparison::Within => return None,
        };
        Some(PieceCap {
            segments,
            joints,
            tol,
            points,
            places,
            reach: outwards * (far + step),
            inner: outwards * (near - step),
            outside,
            wall: Vec::new(),
            unites: None,
        })
    }

    /// The mitre of the pieces `ends` from X to Y (with the tolerance `tol` of both points), the cut of their blend
    /// surfaces between the two points ([`super::trace::branch_between`]). Where both blends touch the common support
    /// at X (rounds, not chamfers), they touch each other there: X is the singular point of their cut, which their
    /// normals there tell. None where no branch runs from X to Y.
    ///
    /// # Errors
    /// Where the intersection fails.
    ///
    /// # Cost
    /// The tracing of the cut between two points.
    fn mitre_cut(
        [a, b]: [&MitreEnd<'_>; 2],
        (x, y): (Vec3, Vec3),
        tol: f64,
    ) -> Result<Option<MitreCurve>, IntersectionError> {
        let (sa, sb) = (&a.piece.blended.surface, &b.piece.blended.surface);
        let search = SearchRegion {
            uv_a: about_chord(sa, a.piece.band(), [x, y]),
            uv_b: about_chord(sb, b.piece.band(), [x, y]),
            space: Box3::from_points([x, y]).expanded(x.dist(y)),
        };
        let normal_at = |s: &Surface, band: Box2| {
            let uv = s.project(x, band).0;
            s.normal(uv.x, uv.y).normalized()
        };
        let touching = match (normal_at(sa, a.piece.band()), normal_at(sb, b.piece.band())) {
            (Some(na), Some(nb)) => na.is_parallel_within(nb, x.dist(y), tol),
            _ => false,
        };
        let hints = pm_geometric_algorithms::Hints {
            through: vec![x, y],
            touching: if touching { vec![0] } else { Vec::new() },
            ..pm_geometric_algorithms::Hints::default()
        };
        let cut = sa.intersect_through(sb, &search, &hints, tol)?;
        let Some((index, from_x)) = super::trace::branch_between(&cut) else {
            return Ok(None);
        };
        let branch = &cut.branches[index];
        Ok(Some(MitreCurve {
            curve: branch.curve.clone(),
            t0: branch.t0,
            t1: branch.t1,
            from_x,
            on: [branch.pcurve_a.clone(), branch.pcurve_b.clone()],
            tol: larger_tolerance(tol, branch.tolerance()),
        }))
    }

    /// The mitre of the pieces `ends` from X to Y (with the tolerance `tol` of both points) where Y lies on an Edge, the
    /// place where the contact curve pierces the other blend being known worse than the largest local tolerance: the
    /// section of the blend of the piece `own`, on whose rim Y lies, by the plane through X, Y and the centre of its
    /// ball at X, which both pieces share there (both touch the common support at X with the same radius). Exact on
    /// that blend; its curve on the other blend fitted, its tolerance its largest distance from that blend. How well X
    /// and Y are known belongs to the corners there and is no part of it. For two cylinders whose axes meet, the plane
    /// is that of their cut and the section their exact mitre. None where the centre, X and Y span no plane, no branch of the section runs from X to Y, or the distance and how well X and Y
    /// are known together exceed the largest local tolerance.
    ///
    /// # Preconditions
    /// `own` is 0 or 1; X and Y lie on the blend of `own`.
    ///
    /// # Errors
    /// Where the section or the fit of its curve on the other blend fails.
    ///
    /// # Cost
    /// The tracing of one plane section between two points, the fit of a curve on a surface and its distance at the
    /// samples of a cap edge.
    fn mitre_section(
        ends: [&MitreEnd<'_>; 2],
        own: usize,
        (x, y): (Vec3, Vec3),
        tol: f64,
    ) -> Result<Option<MitreCurve>, IntersectionError> {
        assert!(own < 2, "the piece whose blend is cut is one of the two, got {own}");
        let (p, q) = (ends[own], ends[1 - own]);
        let (surface, band) = (&p.piece.blended.surface, p.piece.band());
        let middle = (p.piece.range.0 + p.piece.range.1) / 2.0;
        let centre = p
            .piece
            .blended
            .centre_at(p.piece.blended.place_of(surface.project(x, band).0, middle).x);
        let Some(normal) = (x - centre).cross(y - centre).normalized() else {
            return Ok(None);
        };
        let Some(frame) = Frame::new(x, normal, y - x) else {
            return Ok(None);
        };
        let plane = Surface::Plane(Plane::new(frame));
        let chord = x.dist(y);
        let on_plane = |point: Vec3| plane.project(point, Box2::unbounded()).0;
        let search = SearchRegion {
            uv_a: about_chord(surface, band, [x, y]),
            uv_b: Box2::from_points([on_plane(x), on_plane(y)]).expanded(chord),
            space: Box3::from_points([x, y]).expanded(chord),
        };
        let hints = pm_geometric_algorithms::Hints {
            through: vec![x, y],
            ..pm_geometric_algorithms::Hints::default()
        };
        let section = surface.intersect_through(&plane, &search, &hints, tol)?;
        let Some((index, from_x)) = super::trace::branch_between(&section) else {
            return Ok(None);
        };
        let branch = &section.branches[index];
        MitreCurve::projected(
            (branch.curve.clone(), branch.pcurve_a.clone()),
            (branch.t0, branch.t1),
            (own, &q.piece.blended.surface),
            from_x,
            (floored_tolerance(branch.tolerance()), tol),
        )
    }

    /// The mitre of the pieces `ends` from X, `meeting` with its tolerance, to the place `tip` Y, and the tolerance with
    /// which the corner there holds its end: the cut of both blends ([`PieceCap::mitre_cut`]) or, where the corner
    /// cannot hold how well that is known, the plane section of the blend of `own` ([`PieceCap::mitre_section`]).
    ///
    /// The cut is known across to the tolerance of X and Y over the sine of the angle between the blends, which at Y is
    /// that of their normals there. It ends at `pierces`, where the contact curve of the one blend pierces the other, a
    /// place as well known as that curve however far from it Y lies on an Edge, and the corner at Y holds it. The
    /// section ends in Y itself.
    ///
    /// None where no corner of the tolerance needed can stand at Y ([`MitreTip::admits`]), a blend has no normal there,
    /// or the mitre has no branch from X to its end.
    ///
    /// # Errors
    /// Where an intersection fails.
    ///
    /// # Cost
    /// That of the cut or of the section.
    fn mitre_to(
        ends: [&MitreEnd<'_>; 2],
        own: usize,
        (x, x_tol): (Vec3, f64),
        (tip, pierces): (&MitreTip, (Vec3, f64)),
    ) -> Result<Option<(MitreCurve, f64)>, IntersectionError> {
        if !tip.admits(tip.tol) {
            return Ok(None);
        }
        let y = tip.position;
        let normal = |p: &MitreEnd<'_>| {
            let (surface, band) = (&p.piece.blended.surface, p.piece.band());
            let uv = surface.project(y, band).0;
            surface.normal(uv.x, uv.y).normalized()
        };
        let (Some(na), Some(nb)) = (normal(ends[0]), normal(ends[1])) else {
            return Ok(None);
        };
        let tol = larger_tolerance(x_tol, tip.known);
        let sine = na.cross(nb).length();
        let is_told = match classify(sine, ANGULAR_RESOLUTION) {
            Comparison::Greater => tip.admits(tol / sine),
            Comparison::Less | Comparison::Within => false,
        };
        let mitre = if is_told {
            Self::mitre_cut(ends, (x, pierces.0), larger_tolerance(x_tol, pierces.1))?
        } else {
            Self::mitre_section(ends, own, (x, y), tol)?
        };
        Ok(mitre.and_then(|mitre| {
            let corner = larger_tolerance(tip.tol, y.dist(mitre.end()) + mitre.tol);
            tip.admits(corner).then_some((mitre, corner))
        }))
    }

    /// The caps of the two pieces `ends` whose chains end at a Vertex with the meeting of their contact curves
    /// on their common support at `meeting` (X, with its tolerance, B6): the mitre of both blends runs from X as the
    /// cut of their surfaces up to where it reaches the rim of one band, Y, the place where the contact curve of the
    /// other side of that blend, on its support, meets the band of the other; the band it leaves is that of the
    /// smaller blend p. The cap of p is the mitre alone, its contact curves end at X and Y. The cap of the larger blend
    /// q is the mitre and, from Y over the faces of the way of its other side (the first the other support of p,
    /// [`side_way`]), the cuts with them up to its cap point there. Where Y lies on the rim of both bands (equal blends
    /// that meet symmetrically), it is the cap point of the other side of both, and both caps are the mitre alone.
    /// Along its contact curve a place is known to the tolerance of the curve over the sine of the angle at which the
    /// curve pierces the other blend: within that of the rim of the other band it lies on that rim, and the places of
    /// both blends within that of each other are one Y, whose tolerance holds both.
    ///
    /// **Y on an Edge.** Beyond its support a contact curve is no rim: where the other supports of both meet in a
    /// crease, the rim ends where the curve crosses that Edge ([`super::trace::TracedPiece::edge_crossings`]). The curve
    /// crosses it at a large angle, so its end there is known as well as the curve, however flat the curve pierces the
    /// other blend beside it. That crossing is Y
    /// - where the curve pierces the other blend on its support, the crossing lies on the other blend within the
    ///   tolerance of the curve and of the Edge, and so does the curve all the way between the two: within that
    ///   tolerance they are one place;
    /// - where the curve pierces the other blend first beyond its support, and the crossing lies on the other blend
    ///   within the largest local tolerance, a distance a Vertex holds.
    ///
    /// The cut of both blends ends where the curve pierces the other blend, and the corner at Y holds that end with the
    /// tolerance of the cut, or the distance of the crossing from the other blend where that is larger. Where it cannot
    /// hold how well the end of the cut is known, the mitre is the section of p by the plane through X, Y and the
    /// centre of the ball both share at X, which ends in Y itself ([`PieceCap::mitre_to`]).
    ///
    /// **Two rims that end on one Edge** end there in one place or in two:
    ///
    /// | The ends of both rims | Y |
    /// |---|---|
    /// | within the largest local tolerance of each other | one place for both: the crossing where they are not told apart, otherwise the middle between them ([`MitreTip::shared`]) |
    /// | farther apart, and the Edge between them stays longer than [`MIN_FEATURE_FACTOR`] times the tolerance the corner at Y needs | the end of p; the cap of q goes on from there along the Edge to its own end ([`edge_segment`]) |
    /// | farther apart, and too near for that Edge by the tolerance of the crease | one place for both, as above |
    ///
    /// In each case the other way is taken where no corner of at most the largest local tolerance holds the ends that
    /// way, and there is no Y where neither does.
    ///
    /// None where the contact curves meet the other band nowhere or more than once, none meets it inside but both
    /// meet it on its rim at different places, the first face of the way of q is not the other support of p, the
    /// mitre has no branch from X to Y, or a cut or the cap of one of them fails as at an end of a chain
    /// ([`PieceCap::traced`]); with Y on an Edge also where the way of q is more than that face, its cap point lies on
    /// another Edge, or no corner holds the ends there.
    ///
    /// # Preconditions
    /// Both pieces have contact curves on both sides; X lies on the contact curves of both on their common support.
    ///
    /// # Errors
    /// [`BlendError::IntersectionFailed`] where an intersection fails.
    ///
    /// # Cost
    /// Per piece one intersection of a contact curve with the other blend, the crossings of the curve with the boundary
    /// of its support, and per place where it pierces the other blend beyond its support one projection of the end of
    /// the rim onto it; the tracing of the mitre between two points, a second time where it does not end the first way
    /// of the table, and of one cut per face of the way of q ([`PieceCap::traced`]), or of one plane section and the
    /// fit of its curve on the other blend.
    pub fn mitred(
        world: &World,
        ends: [MitreEnd<'_>; 2],
        meeting: (Vec3, f64),
        along: &Continuations,
    ) -> Result<Option<[PieceCap; 2]>, BlendError> {
        let fail = |p: &MitreEnd<'_>, q: &MitreEnd<'_>| {
            let cells = (p.piece.edge, q.piece.edge);
            move |why| {
                BlendError::IntersectionFailed(
                    BlendCell::Blend(cells.0),
                    SewPartner::Sheet(BlendCell::Blend(cells.1)),
                    why,
                )
            }
        };
        // Where the contact curve of the other side of p, on its support, meets the blend of q: inside the band of q
        // (true), or on its rim on the other side of q (false), with its tolerance and with how well its place along
        // the curve is known. Beyond its support the contact curve is no rim of the band of p.
        let meets_band = |p: &MitreEnd<'_>, q: &MitreEnd<'_>| -> Result<Vec<MitreMeeting>, BlendError> {
            let outer = 1 - p.common;
            let contact = p.piece.contact(outer);
            let support = world.face(p.piece.supports[outer]);
            let (lo, hi) = p.outer_range;
            let tol = floored_tolerance(contact.tolerance());
            let blend = &q.piece.blended.surface;
            let x = contact
                .curve
                .intersect_surface(blend, lo, hi, q.piece.band(), tol)
                .map_err(fail(p, q))?;
            let on_support = |t: f64| match support.try_classify(contact.on_support.eval(t)) {
                Some(Containment::Inside | Containment::Boundary(..)) => true,
                Some(Containment::Outside) | None => false,
            };
            // The contact curve pierces the blend of q at an angle, and along the curve the place is known to its
            // tolerance over the sine of that angle: where the curve grazes the blend (two rounds whose other supports
            // meet in a slight kink), far less well than the curve itself. A curve that runs in the blend there pierces
            // it nowhere that could be told.
            let sine_at = |h: &CurveSurfacePoint| {
                let tangent = contact.curve.derivative(h.t).normalized()?;
                let normal = blend.normal(h.uv.x, h.uv.y).normalized()?;
                let sine = tangent.dot(normal).abs();
                match classify(sine, ANGULAR_RESOLUTION) {
                    Comparison::Greater => Some(sine),
                    Comparison::Less | Comparison::Within => None,
                }
            };
            // A crossing of the curve with an Edge of its support is the place if it lies on the blend of q within its
            // own tolerance, which holds that of the Edge, and as near to the pierce as the curve stays within that
            // tolerance of the blend. It is a point of the Edge known as well as both, since the curve crosses the Edge
            // at a large angle, and so its reach is its tolerance. Elsewhere a place known worse than the largest local
            // tolerance is none that could be told.
            let crossings = p.piece.edge_crossings(world, outer)?;
            // The crossing of the curve with an Edge of its support next to the place t towards the piece, the end of
            // the rim there, with its parameters on the blend of q and its distance from it.
            let towards_the_piece = if p.k == 0 {
                Comparison::Less
            } else {
                Comparison::Greater
            };
            let end_of_rim = |t: f64| {
                let mut towards = crossings.iter().filter(|c| {
                    let order = compare_parameters(t, c.u);
                    order == towards_the_piece || order == Comparison::Within
                });
                let c = if p.k == 0 { towards.next() } else { towards.next_back() }?;
                let (uv, _) = blend.project(c.position, q.piece.band());
                Some((*c, uv, c.position.dist(blend.eval(uv.x, uv.y))))
            };
            // The places where the rim meets the blend of q, each with its parameters on the blend of q; `inside` is
            // told from them below. First the pierces on the support.
            let at = |position: Vec3, tol: f64, reach: f64, on_edge: Option<EdgeCrossing>, h: &CurveSurfacePoint| {
                MitreMeeting {
                    position,
                    tol,
                    reach,
                    inside: false,
                    on_edge,
                    pierces: (h.position, floored_tolerance(contact.tolerance())),
                }
            };
            let mut places: Vec<(Vec2, MitreMeeting)> = Vec::new();
            for h in x.points.iter().filter(|h| on_support(h.t)) {
                let Some(sine) = sine_at(h) else {
                    continue;
                };
                let reach = tol / sine;
                let on_edge = crossings
                    .iter()
                    .find(|c| c.position.coincides(h.position, c.tol / sine + c.tol))
                    .and_then(|c| {
                        let (uv, _) = blend.project(c.position, q.piece.band());
                        c.position.coincides(blend.eval(uv.x, uv.y), c.tol).then_some((*c, uv))
                    });
                places.push(match on_edge {
                    Some((c, uv)) => (uv, at(c.position, c.tol, c.tol, Some(c), h)),
                    None if !exceeds_local_tolerance(reach) => (h.uv, at(h.position, tol, reach, None, h)),
                    None => continue,
                });
            }
            // Beyond its support the curve is no rim: the rim ended before, on the Edge it crossed last towards the
            // pierce. It meets the blend of q at that end where the curve pierces q first beyond the end and the end
            // lies on q within the largest local tolerance, the distance a Vertex holds, which its tolerance then
            // holds as well; unless the rim met q there on its support already.
            for h in x.points.iter().filter(|h| !on_support(h.t)) {
                let (Some(_), Some((c, uv, distance))) = (sine_at(h), end_of_rim(h.t)) else {
                    continue;
                };
                let (lo, hi) = if p.k == 0 { (h.t, c.u) } else { (c.u, h.t) };
                let between = |g: &CurveSurfacePoint| {
                    compare_parameters(lo, g.t) == Comparison::Less && compare_parameters(g.t, hi) == Comparison::Less
                };
                let met = places
                    .iter()
                    .any(|(_, m)| m.on_edge.is_some_and(|e| e.edge == c.edge && same_parameter(e.u, c.u)));
                let tol = larger_tolerance(c.tol, distance);
                if met || x.points.iter().any(between) || exceeds_local_tolerance(tol) {
                    continue;
                }
                places.push((uv, at(c.position, tol, tol, Some(c), h)));
            }
            let mut found = Vec::new();
            for (uv, meeting) in places {
                // Within that reach of the rim of the other side of q, from either side of it, the place lies on that
                // rim: which side it was found on says nothing.
                let place = q
                    .piece
                    .blended
                    .place_of(uv, (q.piece.range.0 + q.piece.range.1) / 2.0)
                    .x;
                let on_far_rim = q
                    .piece
                    .beyond_contact(1 - q.common, place, meeting.position)
                    .is_some_and(|d| match classify(d, meeting.reach) {
                        Comparison::Less | Comparison::Within => true,
                        Comparison::Greater => false,
                    });
                let inside = match q.piece.locate(uv, meeting.position, meeting.tol) {
                    PiecePlace::OnRim(PieceRim::Contact(side)) if side != q.common => Some(false),
                    PiecePlace::Inside | PiecePlace::Outside if on_far_rim => Some(false),
                    PiecePlace::Inside => Some(true),
                    PiecePlace::OnRim(_) | PiecePlace::Outside => None,
                };
                found.extend(inside.map(|inside| MitreMeeting { inside, ..meeting }));
            }
            Ok(found)
        };
        let [a, b] = &ends;
        let found = [meets_band(a, b)?, meets_band(b, a)?];
        let inside: Vec<(usize, &MitreMeeting)> = (0..2)
            .flat_map(|p| found[p].iter().filter(|h| h.inside).map(move |h| (p, h)))
            .collect();
        // The smaller blend, none where Y lies on the rim of both bands: the places of both within how well each is
        // known, one Y whose tolerance holds both.
        let (smaller, y, on_edge, pierces) = match (inside.as_slice(), found[0].as_slice(), found[1].as_slice()) {
            ([(p, h)], _, _) => (Some(*p), (h.position, h.tol), h.on_edge, h.pierces),
            ([], [y], [z]) if y.position.coincides(z.position, y.reach + z.reach) => (
                None,
                (y.position, larger_tolerance(y.tol, y.position.dist(z.position) + z.tol)),
                y.on_edge.or(z.on_edge),
                y.pierces,
            ),
            _ => {
                return Ok(None);
            }
        };
        // What a corner beside the end `position` of the rim of the other side of a piece has to hold there: the contact
        // curve that ends in it. The tolerance of an Edge the end lies on is no part of that, the corner holds it once
        // for itself ([`MitreTip::shared`]).
        let rim_end = |p: &MitreEnd<'_>, position: Vec3| {
            let contact = p.piece.contact(1 - p.common);
            let (_, distance) = contact.curve.project(position, p.outer_range.0, p.outer_range.1);
            (position, distance + floored_tolerance(contact.tolerance()))
        };
        // The end of the rim of the other side of a piece where it is on the Edge of Y.
        let on_that_edge = |p: &MitreEnd<'_>| {
            let point = &p.outer.point;
            on_edge.and_then(|c| {
                matches!(point.on, CapPointOn::Edge(edge, _) if edge == c.edge).then(|| rim_end(p, point.position))
            })
        };
        // Where both rims end on one Edge: in one place or in two.
        let (own, rims) = match smaller {
            Some(s) => {
                let other = on_that_edge(&ends[1 - s]);
                (s, other.map(|other| [rim_end(&ends[s], y.0), other]))
            }
            None => (0, on_that_edge(a).zip(on_that_edge(b)).map(<[_; 2]>::from)),
        };
        let apart = MitreTip {
            smaller,
            position: y.0,
            known: y.1,
            tol: y.1,
            stretch: smaller.and(rims).map(|[p, q]| p.0.dist(q.0)),
            shared: None,
        };
        let together = on_edge.zip(rims).map(|(c, rims)| MitreTip::shared(world, &c, rims));
        let apart = (smaller.is_some() || together.is_none()).then_some(apart);
        let is_one_place = rims.is_some_and(|[p, q]| !exceeds_local_tolerance(p.0.dist(q.0)));
        let tips = if is_one_place {
            [together, apart]
        } else {
            [apart, together]
        };
        let mut closed = None;
        for tip in tips.into_iter().flatten() {
            if let Some((mitre, tol)) = Self::mitre_to([a, b], own, meeting, (&tip, pierces)).map_err(fail(a, b))? {
                closed = Some((mitre, MitreTip { tol, ..tip }));
                break;
            }
        }
        let Some((mitre, tip)) = closed else {
            return Ok(None);
        };
        let ((x, x_tol), (y, y_tol)) = (meeting, (tip.position, tip.tol));
        let mut caps: Vec<PieceCap> = Vec::with_capacity(2);
        for (n, p) in ends.iter().enumerate() {
            let q = &ends[1 - n];
            let on_mitre = |position: Vec3, tol: f64| CapPoint {
                position,
                tol,
                on: CapPointOn::Interior,
            };
            // The way from X to the cap point of the other side, each segment running that way where `forward`.
            let mut segments = vec![mitre.segment(n, q.index)];
            let mut joints: Vec<CapJointPoint> = Vec::new();
            let surface = &p.piece.blended.surface;
            let (band, width) = (p.piece.band(), p.piece.width);
            let outer = match (tip.smaller, &tip.shared) {
                (Some(s), _) if s == n => on_mitre(y, y_tol),
                (None, Some(on)) => CapPoint {
                    position: y,
                    tol: y_tol,
                    on: on.clone(),
                },
                (None, None) if p.outer.point.position.coincides(y, p.outer.point.tol + y_tol) => p.outer.point.clone(),
                (None, None) => {
                    return Ok(None);
                }
                (Some(_), _) => {
                    if p.outer.faces.first() != Some(&q.piece.supports[1 - q.common]) {
                        return Ok(None);
                    }
                    let ball = (p.piece.edge, surface, band, width);
                    let exit = match &p.outer.exit {
                        Some(exit) => {
                            let region = surface.grown_range(band, width);
                            let Some(found) = exit_point(world, (p.piece.edge, surface, region), exit)? else {
                                return Ok(None);
                            };
                            Some(found)
                        }
                        None => None,
                    };
                    let point = &p.outer.point;
                    let way = (p.outer.faces.as_slice(), p.outer.joints.as_slice());
                    let ends = [(y, y_tol), (point.position, point.tol)];
                    let walked = match on_edge {
                        None => wall_way(world, ball, way, ends, [None, exit], along)?,
                        // Y on an Edge, the place where the larger round pierces the face beyond as poorly known: the
                        // cap edge runs along that Edge on the first face of the way, up to the cap point on it.
                        Some(c) => {
                            let on_it = matches!(point.on, CapPointOn::Edge(e, _) if e == c.edge);
                            let lane = p.outer.faces.first().and_then(|&f| world.edge(c.edge).lane_in(f));
                            match lane {
                                Some(lane) if on_it && p.outer.faces.len() == 1 && p.outer.exit.is_none() => {
                                    edge_segment((p.piece.edge, surface, &p.piece.supports), lane, ends)?.map(|cut| {
                                        WaySegments {
                                            segments: vec![cut.segment],
                                            joints: Vec::new(),
                                            tolerances: cut.tolerances,
                                        }
                                    })
                                }
                                Some(_) | None => None,
                            }
                        }
                    };
                    let Some(WaySegments {
                        segments: walked_segments,
                        joints: walked_joints,
                        tolerances,
                    }) = walked
                    else {
                        return Ok(None);
                    };
                    // Where the cap goes on from Y along an Edge of the body, Y lies on that Edge.
                    let on_edge = walked_segments.first().and_then(|first| match first.against {
                        CapAgainst::Edge(along) => Some((along, first.ends()[0])),
                        CapAgainst::Face(_)
                        | CapAgainst::Piece(_)
                        | CapAgainst::Beyond(_)
                        | CapAgainst::Rim(_)
                        | CapAgainst::Section => None,
                    });
                    joints.push(CapJointPoint {
                        position: y,
                        tol: tolerances[0],
                        on_edge,
                        seam: None,
                    });
                    joints.extend(walked_joints);
                    segments.extend(walked_segments);
                    CapPoint {
                        tol: tolerances[1],
                        ..point.clone()
                    }
                }
            };
            let mut points = [on_mitre(x, x_tol), outer];
            // From left to right: X is the cap point of the common side.
            if p.common == 1 {
                segments.reverse();
                joints.reverse();
                for segment in &mut segments {
                    segment.forward = !segment.forward;
                }
                points.reverse();
            }
            let end = if p.k == 0 { p.piece.range.0 } else { p.piece.range.1 };
            let place = |uv: Vec2| p.piece.blended.place_of(uv, end).x;
            let ball = (surface, width);
            let Some(cap) = PieceCap::assembled(
                (segments, joints),
                points,
                ball,
                (place, &p.piece.contact(0).curve),
                p.k,
            ) else {
                return Ok(None);
            };
            let wall = if cap.segments.len() > 1 {
                p.outer.faces.clone()
            } else {
                Vec::new()
            };
            caps.push(PieceCap { wall, ..cap });
        }
        let [cap_a, cap_b]: [PieceCap; 2] = caps.try_into().expect("one cap per piece");
        Ok(Some([cap_a, cap_b]))
    }

    /// Share a section where exactly one band crosses both creases at one station.
    /// Its contact Points fix the corners on the two Edges. The other contact ends must reach
    /// them within the local tolerance, and the section must fit on both bands throughout.
    ///
    /// # Preconditions
    /// The meetings are the unique crossings of the same two Edges in each band's own order.
    /// Only the band at index `own` crosses both at one station.
    ///
    /// # Errors
    /// [`BlendError::IntersectionFailed`] if projection of the section fails.
    ///
    /// # Cost
    /// One PCurve fit and deviation check, one segment and its cap samples per band.
    pub(super) fn mitred_at_section(
        ends: [(usize, &TracedPiece, usize); 2],
        meetings: [[EdgeCrossing; 2]; 2],
        own: usize,
    ) -> Result<Option<[PieceCap; 2]>, BlendError> {
        let other = 1 - own;
        let section = ends[own].1;
        let mate = ends[other].1;
        let [left, right] = meetings[own];
        let corner = |m: EdgeCrossing| if m.edge == left.edge { left } else { right };
        let tol = pm_numerics::largest_tolerance(meetings[other].map(|m| {
            let at = corner(m);
            at.position.dist(m.position) + at.tol + m.tol
        }));
        if exceeds_local_tolerance(tol) {
            return Ok(None);
        }
        let u = (left.u + right.u) / 2.0;
        let [lo, hi] = [0, 1].map(|side| section.rim_place(side, u));
        if compare_parameters(lo, hi) != Comparison::Less {
            return Ok(None);
        }
        let cross = (section.blended.cross_curve(u), section.blended.cross(u));
        let known = larger_tolerance(left.tol, right.tol);
        let Some(mut mitre) =
            MitreCurve::projected(cross, (lo, hi), (own, &mate.blended.surface), true, (known, known)).map_err(
                |why| {
                    BlendError::IntersectionFailed(
                        BlendCell::Blend(section.edge),
                        SewPartner::Sheet(BlendCell::Blend(mate.edge)),
                        why,
                    )
                },
            )?
        else {
            return Ok(None);
        };
        mitre.tol = larger_tolerance(mitre.tol, tol);
        let cap = |n: usize| {
            let (_, piece, k) = ends[n];
            let mut segment = mitre.segment(n, ends[1 - n].0);
            segment.forward = meetings[n][0].edge == left.edge;
            let points = meetings[n].map(|m| {
                let x = corner(m);
                CapPoint {
                    on: CapPointOn::Edge(x.edge, x.t),
                    position: x.position,
                    tol: x.tol,
                }
            });
            let middle = (meetings[n][0].u + meetings[n][1].u) / 2.0;
            let place = |uv| piece.blended.place_of(uv, middle).x;
            let mut cap = Self::assembled(
                (vec![segment], Vec::new()),
                points,
                (&piece.blended.surface, piece.width),
                (place, &piece.contact(0).curve),
                k,
            )?;
            cap.places = meetings[n].map(|m| m.u);
            Some(cap)
        };
        Ok(cap(0).zip(cap(1)).map(|(a, b)| [a, b]))
    }

    /// The caps of the two pieces `ends` (index, piece, end of its range at the vertex: 0 at its start, 1 at its end)
    /// whose chains end at a Vertex of four Edges, where each of the two other edges is a crease between a
    /// support of the one and a support of the other, and the contact curves of both meet on each crease, at
    /// `meetings` (per piece, on its left and its right side): the mitre of both blends runs as the cut of their
    /// surfaces from the meeting on the one crease to that on the other, and it is the cap of both, between their cap
    /// points on the creases. A rectangle swept along a path with a corner, both faces beside its rim creased there:
    /// the two rounds of the rim meet in the plane that halves the corner.
    ///
    /// None where the cut has no branch between the two meetings, or a cap does not follow from it
    /// ([`PieceCap::assembled`]).
    ///
    /// # Preconditions
    /// Both pieces have contact curves on both sides; the meetings of the second piece are those of the first on the
    /// same creases.
    ///
    /// # Errors
    /// [`BlendError::IntersectionFailed`] where the cut fails.
    ///
    /// # Cost
    /// The tracing of the cut between two points.
    pub fn mitred_across(
        ends: [(usize, &TracedPiece, usize); 2],
        meetings: [[EdgeCrossing; 2]; 2],
    ) -> Result<Option<[PieceCap; 2]>, BlendError> {
        let [(_, a, _), (_, b, _)] = ends;
        let [x0, x1] = [meetings[0][0].position, meetings[0][1].position];
        let tol = larger_tolerance(meetings[0][0].tol, meetings[0][1].tol);
        let (sa, sb) = (&a.blended.surface, &b.blended.surface);
        let search = SearchRegion {
            uv_a: about_chord(sa, a.band(), [x0, x1]),
            uv_b: about_chord(sb, b.band(), [x0, x1]),
            space: Box3::from_points([x0, x1]).expanded(x0.dist(x1)),
        };
        let hints = pm_geometric_algorithms::Hints {
            through: vec![x0, x1],
            ..pm_geometric_algorithms::Hints::default()
        };
        let cut = sa.intersect_through(sb, &search, &hints, tol).map_err(|why| {
            BlendError::IntersectionFailed(
                BlendCell::Blend(a.edge),
                SewPartner::Sheet(BlendCell::Blend(b.edge)),
                why,
            )
        })?;
        let Some(chain) = super::trace::chain_between(&cut) else {
            return Ok(None);
        };
        let mitre_tol = chain.iter().fold(tol, |worst, &(index, _)| {
            larger_tolerance(worst, cut.branches[index].tolerance())
        });
        // The points where the branches of the chain meet, from the first meeting to the second.
        let joined: Vec<CapJointPoint> = chain
            .windows(2)
            .map(|pair| {
                let (index, forward) = pair[0];
                let branch = &cut.branches[index];
                CapJointPoint {
                    position: branch.curve.eval(if forward { branch.t1 } else { branch.t0 }),
                    tol: mitre_tol,
                    on_edge: None,
                    seam: None,
                }
            })
            .collect();
        let mut caps: Vec<PieceCap> = Vec::with_capacity(2);
        for (n, &(_, p, k)) in ends.iter().enumerate() {
            let other = ends[1 - n].0;
            // The chain runs from the first meeting of the first piece to its second; the cap of each piece runs
            // from its left cap point to its right one.
            let left_first = meetings[n][0]
                .position
                .coincides(x0, meetings[n][0].tol + meetings[0][0].tol);
            let mut segments: Vec<CapSegment> = chain
                .iter()
                .map(|&(index, forward)| {
                    let branch = &cut.branches[index];
                    let [on_p, on_q] = if n == 0 {
                        [&branch.pcurve_a, &branch.pcurve_b]
                    } else {
                        [&branch.pcurve_b, &branch.pcurve_a]
                    };
                    CapSegment {
                        against: CapAgainst::Piece(other),
                        curve: branch.curve.clone(),
                        t0: branch.t0,
                        t1: branch.t1,
                        forward: forward == left_first,
                        on_blend: on_p.clone(),
                        on_face: Some(on_q.clone()),
                        tol: mitre_tol,
                    }
                })
                .collect();
            let mut joints = joined.clone();
            if !left_first {
                segments.reverse();
                joints.reverse();
            }
            let points = meetings[n].map(|m| CapPoint {
                position: m.position,
                tol: m.tol,
                on: CapPointOn::Edge(m.edge, m.t),
            });
            let end = if k == 0 { p.range.0 } else { p.range.1 };
            let place = |uv: Vec2| p.blended.place_of(uv, end).x;
            let Some(cap) = PieceCap::assembled(
                (segments, joints),
                points,
                (&p.blended.surface, p.width),
                (place, &p.contact(0).curve),
                k,
            ) else {
                return Ok(None);
            };
            caps.push(cap);
        }
        let [cap_a, cap_b]: [PieceCap; 2] = caps.try_into().expect("one cap per piece");
        Ok(Some([cap_a, cap_b]))
    }

    /// Whether the point `x` of the blend surface `surface` at the place `u` along the edge lies inside the piece
    /// behind its cap, on the side of the cap edges towards the piece, by more than `tol` (`Less`), within it of the
    /// cap (`Within`), or beyond it (`Greater`): the part of x − c along the side of the cap away from the piece,
    /// `outside` · (n × τ) at the point c of the cap edges nearest to x. Where c is a joint, x lies inside where it
    /// lies inside of both cap edges there if the cap turns towards the piece at the joint, and inside of either
    /// otherwise. A place nearer to the inside of the piece than the innermost place of the cap lies behind it.
    ///
    /// # Preconditions
    /// `surface` is the blend surface the cap was traced on; `x` lies on it.
    ///
    /// # Cost
    /// One projection onto each cap edge, none inside the innermost place.
    pub fn side_of(&self, surface: &Surface, x: Vec3, u: f64, tol: f64) -> Comparison {
        let outwards = compare_exact(
            self.reach,
            self.inner,
            "the bounds of the zone of the cap, apart by its samples and a step of them",
        );
        let at = compare_exact(
            u,
            self.inner,
            "a place against the inner bound of the zone of the cap, a step of its samples inside the cap",
        );
        if at != outwards {
            return Comparison::Less;
        }
        let (index, t, _) = self.nearest(x);
        let segment = &self.segments[index];
        // At a joint of the way the cap turns: there the side is that of both edges or of either.
        let ends = segment.ends();
        let joint = if same_parameter(t, ends[1]) && index + 1 < self.segments.len() {
            Some((index, index + 1))
        } else if same_parameter(t, ends[0]) && index > 0 {
            Some((index - 1, index))
        } else {
            None
        };
        let side = |s: &CapSegment, t: f64| -> Option<Vec3> {
            let uv = s.on_blend.eval(t);
            let normal = surface.normal(uv.x, uv.y).normalized()?;
            Some(normal.cross(s.along(t)?).normalized()? * self.outside)
        };
        let offside = |s: &CapSegment, t: f64| match side(s, t) {
            Some(out) => classify((x - s.curve.eval(t)).dot(out), tol),
            None => Comparison::Within,
        };
        let Some((before, after)) = joint else {
            return offside(segment, t);
        };
        let (a, b) = (&self.segments[before], &self.segments[after]);
        let (ta, tb) = (a.ends()[1], b.ends()[0]);
        let (sa, sb) = (offside(a, ta), offside(b, tb));
        let turns_in = match (side(a, ta), b.along(tb)) {
            (Some(out), Some(next)) => out.side_within(next, a.curve.eval(ta).dist(x), tol),
            _ => Comparison::Within,
        };
        let worst = |p: Comparison, q: Comparison| match (p, q) {
            (Comparison::Greater, _) | (_, Comparison::Greater) => Comparison::Greater,
            (Comparison::Within, _) | (_, Comparison::Within) => Comparison::Within,
            (Comparison::Less, Comparison::Less) => Comparison::Less,
        };
        let best = |p: Comparison, q: Comparison| match (p, q) {
            (Comparison::Less, _) | (_, Comparison::Less) => Comparison::Less,
            (Comparison::Within, _) | (_, Comparison::Within) => Comparison::Within,
            (Comparison::Greater, Comparison::Greater) => Comparison::Greater,
        };
        match turns_in {
            // The way turns towards the piece: the piece lies inside of both edges.
            Comparison::Less => worst(sa, sb),
            // It turns away: the piece lies inside of either.
            Comparison::Greater => best(sa, sb),
            // It runs straight on: both edges say the same.
            Comparison::Within => offside(segment, t),
        }
    }

    /// Whether this cap, at the start of the range of its piece, and `other`, at the end of that range, cross each
    /// other on the blend: a cap edge of the one meets a cap edge of the other. The caps lie in their zones along the
    /// Edge, between [`PieceCap::reach`] and [`PieceCap::inner`]; where the zones lie apart, so do the caps, and no
    /// curve is asked.
    ///
    /// # Preconditions
    /// Both are caps of one piece, `self` at the start of its range and `other` at its end.
    ///
    /// # Errors
    /// [`IntersectionError`] where the intersection of two cap edges fails.
    ///
    /// # Cost
    /// One comparison where the zones lie apart; otherwise one intersection of two Curves per pair of cap edges.
    pub fn crosses(&self, other: &PieceCap) -> Result<bool, IntersectionError> {
        if compare_parameters(self.inner, other.inner) == Comparison::Less {
            return Ok(false);
        }
        for a in &self.segments {
            for b in &other.segments {
                let tol = larger_tolerance(a.tol, b.tol);
                let x = a.curve.intersect_curve(&b.curve, a.t0, a.t1, b.t0, b.t1, tol)?;
                if !x.points.is_empty() || !x.overlaps.is_empty() {
                    return Ok(true);
                }
            }
        }
        Ok(false)
    }

    /// The index of the cap edge nearest to `x`, the parameter of the nearest point on it and its distance.
    ///
    /// # Cost
    /// One projection onto each cap edge.
    fn nearest(&self, x: Vec3) -> (usize, f64, f64) {
        let mut best = (0, self.segments[0].t0, f64::INFINITY);
        for (index, s) in self.segments.iter().enumerate() {
            let (t, d) = s.curve.project(x, s.t0, s.t1);
            if compare_exact(
                d,
                best.2,
                "distances to the cap edges, the nearest of which wins; a tie keeps the first",
            ) == std::cmp::Ordering::Less
            {
                best = (index, t, d);
            }
        }
        best
    }

    /// The points of the cap edges at [`CAP_SAMPLES`] places over the range of each, both ends included: per place
    /// its parameters on the blend and the point in space.
    ///
    /// # Cost
    /// O(1) per place.
    pub fn samples(&self) -> impl Iterator<Item = (Vec2, Vec3)> + '_ {
        self.segments.iter().flat_map(|s| {
            pm_numerics::part_bounds(s.t0, s.t1, CAP_SAMPLES - 1).map(|t| (s.on_blend.eval(t), s.curve.eval(t)))
        })
    }

    /// The distance of `x` from the cap edges, less their tolerance.
    ///
    /// # Cost
    /// One projection onto each cap edge.
    pub fn distance(&self, x: Vec3) -> f64 {
        let (index, _, d) = self.nearest(x);
        d - self.segments[index].tol
    }
}

#[cfg(test)]
mod tests {
    use crate::SectionCourses;
    use std::sync::Arc;

    use pm_geometry::{
        BlendSection, Curve, CurveEval, EdgeChord, Law, Line, Line2, PCurve, Sample, SupportSide, SurfaceEval,
    };
    use pm_numerics::{SimplePaths, Vec2, Vec3, sqrt};
    use pm_topology::{BodyId, EdgeId, World};

    use super::super::trace::{
        Continuations, PieceEnd, PiecePlace, Traced, TracedPiece, Tracing, blend_of_edge, trace,
    };
    use super::{around_between, cap_points};
    use crate::BlendChainSpec;
    use crate::blend::BlendOptions;
    use crate::blend::definition::chains_of_whole_edges as chains;
    use crate::boolean_tests::{block, prism};

    #[test]
    fn a_cap_corner_encloses_each_end_with_its_own_tolerance() {
        let tol = pm_numerics::LINEAR_RESOLUTION;
        let mut point = super::CapPoint {
            position: Vec3::ZERO,
            tol,
            on: super::CapPointOn::Interior,
        };
        let distant = (Vec3::X * (4.0 * tol), tol);
        let wide = (Vec3::Y * tol, 3.0 * tol);
        for [a, b] in [[wide, distant], [distant, wide]] {
            assert_eq!(point.corner_tolerance(a, b), 5.0 * tol);
        }
        point.tol = 6.0 * tol;
        assert_eq!(point.corner_tolerance(distant, wide), point.tol);
    }

    #[test]
    fn the_corner_of_two_cap_edges_encloses_the_end_of_each_there_with_its_own_tolerance() {
        let tol = pm_numerics::LINEAR_RESOLUTION;
        // A cap edge along x from one place to another, in tolerances, with its curve or against it.
        let edge = |from: f64, to: f64, own: f64| super::CapSegment {
            against: super::CapAgainst::Section,
            curve: Curve::Line(Line::new(Vec3::ZERO, Vec3::X)),
            t0: from.min(to) * tol,
            t1: from.max(to) * tol,
            forward: from < to,
            on_blend: PCurve::Line2(Line2::new(Vec2::ZERO, Vec2::X)),
            on_face: None,
            tol: own * tol,
        };
        let mut joint = super::CapJointPoint {
            position: Vec3::ZERO,
            tol,
            on_edge: None,
            seam: None,
        };
        // The one ends four beside the joint and is known to one, the other ends one beside it and is known to three:
        // the joint holds five, not the largest distance and the largest tolerance together.
        for [before, after] in [
            [edge(-9.0, -4.0, 1.0), edge(1.0, 9.0, 3.0)],
            [edge(-9.0, -1.0, 3.0), edge(4.0, 9.0, 1.0)],
            [edge(9.0, 4.0, 1.0), edge(-1.0, -9.0, 3.0)],
        ] {
            assert_eq!(joint.corner_tolerance(&before, &after), 5.0 * tol);
        }
        joint.tol = 6.0 * tol;
        let there = [edge(-9.0, 0.0, 1.0), edge(0.0, 9.0, 1.0)];
        assert_eq!(joint.corner_tolerance(&there[0], &there[1]), joint.tol);
    }

    #[test]
    fn the_way_around_a_vertex_of_a_loop_takes_every_face_between_those_beyond_its_two_lanes() {
        // The apex of a pyramid of four sides: beyond the two lanes of one side at the apex lie its two neighbours, and
        // between those, away from the side, the side opposite.
        let mut world = World::new();
        let body = crate::skin_tests::pyramid(&mut world, [(-5.0, -5.0), (5.0, -5.0), (5.0, 5.0), (-5.0, 5.0)]);
        let side = world.body(body).faces().next().expect("a side");
        let apex =
            |v: Option<pm_topology::VertexRef<'_>>| v.is_some_and(|v| v.point().dist(Vec3::new(0.0, 0.0, 10.0)) < NEAR);
        let walked = side.lanes().find(|l| apex(l.end_vertex())).expect("a lane to the apex");
        let x = walked.next();
        let (last, beyond) = (
            walked.partner().expect("a neighbour"),
            x.partner().expect("a neighbour"),
        );
        let way = around_between(walked, x, true).expect("a way around the apex");
        assert_eq!(way.len(), 2, "{way:?}");
        let (into_opposite, opposite) = way[0];
        assert!(![side.id(), last.face().id(), beyond.face().id()].contains(&opposite));
        let between = |e: EdgeId| world.edge(e).faces().map(|f| f.id()).collect::<Vec<_>>();
        assert!(between(into_opposite).contains(&last.face().id()) && between(into_opposite).contains(&opposite));
        assert_eq!(way[1].1, beyond.face().id());
        assert!(between(way[1].0).contains(&opposite) && between(way[1].0).contains(&beyond.face().id()));
        // Walked against the lanes the way is the same one, the other way round.
        let back = around_between(x, walked, false).expect("the way back");
        assert_eq!(back, vec![(way[1].0, opposite), (way[0].0, last.face().id())]);
        // A corner of a block has three edges: one edge, into the face beyond the second lane.
        let mut world = World::new();
        let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(4.0, 4.0, 4.0));
        let top = world.body(body).faces().next().expect("a face");
        let walked = top.lanes().next().expect("a lane");
        let x = walked.next();
        let way = around_between(walked, x, true).expect("a way around the corner");
        let (last, beyond) = (
            walked.partner().expect("a neighbour"),
            x.partner().expect("a neighbour"),
        );
        assert_eq!(way.len(), 1);
        assert_eq!(way[0].1, beyond.face().id());
        let third = world.edge(way[0].0).faces().map(|f| f.id()).collect::<Vec<_>>();
        assert!(third.contains(&last.face().id()) && third.contains(&beyond.face().id()));
    }

    /// The radius of the rounds.
    const RADIUS: f64 = 2.0;
    /// How close the computed points come to those of the geometry.
    const NEAR: f64 = 1e-7;

    /// The edge of `body` from `a` to `b`, either way.
    fn edge_between(world: &World, body: BodyId, a: Vec3, b: Vec3) -> EdgeId {
        let at = |v: Option<pm_topology::VertexRef<'_>>, p: Vec3| v.is_some_and(|v| v.point().dist(p) < NEAR);
        world
            .body(body)
            .edges()
            .find(|e| (at(e.start(), a) && at(e.end(), b)) || (at(e.start(), b) && at(e.end(), a)))
            .map(|e| e.id())
            .expect("the body has the edge")
    }

    /// Phase B of the round of radius [`RADIUS`] of `edge` of `body`.
    fn traced(world: &World, body: BodyId, edge: EdgeId) -> Traced {
        traced_with(world, body, edge, BlendSection::circular(Law::Constant(RADIUS)))
    }

    /// Phase B of the blend of `edge` of `body` with the cross section `section`.
    fn traced_with(world: &World, body: BodyId, edge: EdgeId, section: BlendSection) -> Traced {
        let spec = BlendChainSpec {
            edges: vec![edge],
            section: Arc::new(section),
            skip_unblendable: false,
            courses: SectionCourses::default(),
        };
        let options = BlendOptions::default();
        let found = chains(
            world,
            body,
            &[spec],
            (|_| options.propagation.follows_tangents(), options.propagation.kink()),
        )
        .expect("the edge can be rounded");
        match trace(world, &found, &[], &options, &Continuations::new()).expect("phase B succeeds") {
            Tracing::Traced(traced) => *traced,
            Tracing::Overlap(..) => panic!("one blend overlaps nothing"),
        }
    }

    /// A prism 60 high whose top edge along y = 0 from x = 0 to x = 20 ends at a side that slants back by half its
    /// height in y, (20, 0) to (15, 10).
    fn slanted(world: &mut World) -> (BodyId, EdgeId) {
        let body = prism(world, 1, &[(0.0, 0.0), (20.0, 0.0), (15.0, 10.0), (0.0, 10.0)]);
        let edge = edge_between(world, body, Vec3::new(0.0, 0.0, 30.0), Vec3::new(20.0, 0.0, 30.0));
        (body, edge)
    }

    fn holds(points: &[Vec3], p: Vec3) -> bool {
        points.iter().any(|q| q.dist(p) < NEAR)
    }

    /// Phase B of the rounds of the edges of a 10 block from its corner (0, 0, 10) along x with `ra` and along y with
    /// `rb`, the vertical edge there sharp; per edge the cap of its piece at the corner.
    fn mitre_caps(ra: f64, rb: f64) -> [super::PieceCap; 2] {
        let mut world = World::new();
        let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(10.0, 10.0, 10.0));
        let corner = Vec3::new(0.0, 0.0, 10.0);
        let a = edge_between(&world, body, corner, Vec3::new(10.0, 0.0, 10.0));
        let b = edge_between(&world, body, corner, Vec3::new(0.0, 10.0, 10.0));
        let spec = |edge: EdgeId, r: f64| BlendChainSpec {
            edges: vec![edge],
            section: Arc::new(BlendSection::circular(Law::Constant(r))),
            skip_unblendable: false,
            courses: SectionCourses::default(),
        };
        let options = BlendOptions::default();
        let found = chains(
            &world,
            body,
            &[spec(a, ra), spec(b, rb)],
            (|_| false, crate::blend::NARROW_KINK),
        )
        .expect("the edges can be rounded");
        let Tracing::Traced(traced) =
            trace(&world, &found, &[], &options, &Continuations::new()).expect("phase B succeeds")
        else {
            panic!("two rounds at a corner overlap nothing");
        };
        [a, b].map(|edge| {
            let piece = traced
                .pieces
                .iter()
                .find(|p| p.edge == edge)
                .expect("a piece of the edge");
            piece
                .caps
                .iter()
                .flatten()
                .find(|cap| {
                    cap.segments
                        .iter()
                        .any(|s| matches!(s.against, super::CapAgainst::Piece(_)))
                })
                .expect("the piece ends at the mitre")
                .clone()
        })
    }

    /// A turn between the Faces `a` and `b` of a way, at a point that no test of the way reads.
    fn turn(a: usize, b: usize) -> super::Turn {
        super::Turn {
            faces: [a, b],
            point: super::CapJointPoint {
                position: Vec3::ZERO,
                tol: NEAR,
                on_edge: None,
                seam: None,
            },
            on_blend: pm_numerics::Vec2::ZERO,
            on_faces: [pm_numerics::Vec2::ZERO; 2],
            at_vertex: false,
        }
    }

    #[test]
    fn the_two_visits_to_a_seam_turn_from_opposite_vertices_only_where_the_seam_is_pierced() {
        let mut world = World::new();
        let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(4.0, 4.0, 4.0));
        let e = world.body(body).edges().next().expect("an Edge");
        let mut faces = e.faces();
        let (a, b) = (
            faces.next().expect("one Face").id(),
            faces.next().expect("another Face").id(),
        );
        let [v, w] = [e.start(), e.end()].map(|v| v.expect("an end").id());
        for (start, end) in [(v, w), (w, v)] {
            let joint = |vertex| super::CapJoint { edge: e.id(), vertex };
            let mut uninterrupted = super::WallWalk::new(a);
            uninterrupted.push(joint(start), b, None);
            uninterrupted.push(joint(end), a, None);
            assert_eq!(uninterrupted.faces, [a]);
            assert!(uninterrupted.joints.is_empty());
            let mut crossed = super::WallWalk::new(a);
            crossed.push(joint(start), b, Some(turn(0, 1)));
            crossed.push(joint(end), a, Some(turn(1, 2)));
            assert_eq!(crossed.faces, [a, b, a]);
            assert_eq!(crossed.joints, [joint(start), joint(end)]);
            assert_eq!(
                super::way_over(crossed.faces.len(), &crossed.turns),
                SimplePaths::Unique(vec![0, 1])
            );

            let inner = world.face(b).edges().find(|x| x.id() != e.id()).expect("another seam");
            let c = inner.faces().find(|f| f.id() != b).expect("its neighbour").id();
            let [enter, leave] = [inner.start(), inner.end()].map(|v| super::CapJoint {
                edge: inner.id(),
                vertex: v.expect("an end").id(),
            });
            let mut nested = super::WallWalk::new(a);
            nested.push(joint(start), b, None);
            nested.push(enter, c, None);
            nested.push(leave, b, None);
            nested.push(joint(end), a, None);
            assert_eq!(nested.faces, [a]);
            assert!(nested.joints.is_empty() && nested.turns.is_empty());
        }
    }

    #[test]
    fn the_way_over_the_turns_joins_the_first_face_to_the_last_or_tells_why_not() {
        // One Face needs no turn.
        assert_eq!(super::way_over(1, &[]), SimplePaths::Unique(vec![]));
        // Turn by turn over every Face, whatever the order the turns are given in.
        assert_eq!(
            super::way_over(3, &[turn(1, 2), turn(0, 1)]),
            SimplePaths::Unique(vec![1, 0])
        );
        // No turn reaches the last Face.
        assert_eq!(super::way_over(3, &[turn(0, 1)]), SimplePaths::Disconnected);
        // The middle Face is left out where the only turn joins the two beside it.
        assert_eq!(super::way_over(3, &[turn(0, 2)]), SimplePaths::Unique(vec![0]));
        // Two ways: over the middle Face and past it.
        assert_eq!(
            super::way_over(3, &[turn(0, 1), turn(1, 2), turn(0, 2)]),
            SimplePaths::Multiple
        );
        // Two turns of one joint are two ways as well.
        assert_eq!(super::way_over(2, &[turn(0, 1), turn(0, 1)]), SimplePaths::Multiple);
    }

    /// The caps of both ends of the round of radius [`RADIUS`] of the top edge along y = 0, from x = 0 to `length`, of
    /// a prism whose sides at the ends of that edge run to (`left`, 10) and (`length` + `right`, 10): the cap points
    /// of each end and the cap edge between them, whether the sheet keeps them or not.
    fn caps_of_a_short_edge(length: f64, left: f64, right: f64) -> [super::PieceCap; 2] {
        let mut world = World::new();
        let outline = [(0.0, 0.0), (length, 0.0), (length + right, 10.0), (left, 10.0)];
        let body = prism(&mut world, 1, &outline);
        let edge = edge_between(&world, body, Vec3::new(0.0, 0.0, 30.0), Vec3::new(length, 0.0, 30.0));
        let spec = BlendChainSpec {
            edges: vec![edge],
            section: Arc::new(BlendSection::circular(Law::Constant(RADIUS))),
            skip_unblendable: false,
            courses: SectionCourses::default(),
        };
        let found =
            chains(&world, body, &[spec], (|_| false, crate::blend::NARROW_KINK)).expect("the edge can be rounded");
        let along = Continuations::new();
        let blend = blend_of_edge(&world, edge, &found[0], &along).expect("a ball fits");
        let traced = traced(&world, body, edge);
        let piece = &traced.pieces[0];
        let section = BlendSection::circular(Law::Constant(RADIUS));
        let e = world.edge(edge);
        [0, 1].map(|k| {
            let end = if k == 0 { e.t0() } else { e.t1() };
            let cap = cap_points(&world, edge, k, (&blend, &section, true), &along).expect("the end has cap points");
            super::PieceCap::traced(
                &world,
                (edge, &piece.blended.surface, piece.band(), piece.width),
                (|uv| piece.blended.place_of(uv, end).x, &piece.contact(0).curve),
                &cap,
                k,
                &along,
            )
            .expect("the cut can be traced")
            .expect("the end face cuts the band from one cap point to the other")
        })
    }

    #[test]
    fn a_cap_whose_face_cuts_the_tube_of_the_blend_all_around_runs_across_the_band() {
        // Both end faces slant by 8 over the depth 10. Each cuts the cylinder of the round in a closed curve, an
        // ellipse of the half axes r and 1.28 r, about 7.2 r around; the two cap points part it into the arc across the
        // band, a quarter of the turn, and the arc around the back of the cylinder. The cap edge is the first: shorter
        // than half the turn of the cylinder, which the other is longer than.
        for cap in caps_of_a_short_edge(20.0, 8.0, -8.0) {
            assert_eq!(cap.segments.len(), 1, "one face caps the end");
            let segment = &cap.segments[0];
            let length = segment
                .curve
                .length(segment.t0, segment.t1)
                .expect("a cap edge has a length");
            assert!(length < std::f64::consts::PI * RADIUS, "the cap edge is {length} long");
        }
    }

    #[test]
    fn caps_whose_zones_along_the_edge_lie_apart_do_not_cross() {
        // Two end faces square to an edge of 20: each cap lies in its end face.
        let [start, end] = caps_of_a_short_edge(20.0, 0.0, 0.0);
        assert!(start.inner < end.inner, "the zones lie apart");
        assert_eq!(start.crosses(&end), Ok(false));
    }

    #[test]
    fn caps_that_run_side_by_side_over_one_stretch_of_the_edge_do_not_cross() {
        // Both end faces slant the same way by 2 over the depth 10, at the ends of an edge of 0.3: on the top, a radius
        // from the edge, each cap lies 0.4 farther along the edge than on the front, more than the edge is long.
        let [start, end] = caps_of_a_short_edge(0.3, 2.0, 2.0);
        assert!(
            start.inner > end.inner,
            "the zones overlap, and the cap edges are asked"
        );
        assert_eq!(start.crosses(&end), Ok(false));
    }

    #[test]
    fn caps_that_slant_towards_each_other_cross_where_the_edge_is_shorter_than_their_slant() {
        // No prism has two sides that cross inside its top. So the cap of the start comes from a prism whose sides
        // slant one way by 2 over the depth 10 and the cap of the end from one whose sides slant the other way, both
        // at the ends of the same edge of 0.3 between the same two planes, as if one edge had both: their cuts with
        // the top meet at y = 0.75, inside the band of the round of radius 2.
        let [start, _] = caps_of_a_short_edge(0.3, 2.0, 2.0);
        let [_, end] = caps_of_a_short_edge(0.3, -2.0, -2.0);
        assert_eq!(start.crosses(&end), Ok(true));
    }

    #[test]
    fn rounds_of_different_radii_at_a_corner_cap_each_other_in_a_mitre_and_the_larger_one_the_side_of_the_smaller() {
        // a along x with r = 2, b along y with r = 1. Their contact curves meet on the top at X = (1, 2, 10). The mitre
        // reaches the contact curve of b on the side x = 0 (z = 9) on the cylinder of a, (y − 2)² + (z − 8)² = 4, at
        // Y = (0, 2 − √3, 9). The cap of b is the mitre alone; that of a goes on from Y over the side x = 0 down to its
        // cap point on the vertical edge, (0, 0, 8).
        let [cap_a, cap_b] = mitre_caps(2.0, 1.0);
        let x = Vec3::new(1.0, 2.0, 10.0);
        let y = Vec3::new(0.0, 2.0 - sqrt(3.0), 9.0);
        let p = Vec3::new(0.0, 0.0, 8.0);
        let points = |cap: &super::PieceCap| cap.points.iter().map(|q| q.position).collect::<Vec<_>>();
        assert_eq!(cap_b.segments.len(), 1, "the mitre alone");
        assert!(
            holds(&points(&cap_b), x) && holds(&points(&cap_b), y),
            "{:?}",
            points(&cap_b)
        );
        assert_eq!(cap_a.segments.len(), 2, "the mitre and the cut with the side");
        assert!(
            holds(&points(&cap_a), x) && holds(&points(&cap_a), p),
            "{:?}",
            points(&cap_a)
        );
        assert!(
            cap_a.joints[0].position.dist(y) < NEAR,
            "the joint at Y: {:?}",
            cap_a.joints[0].position
        );
        assert!(cap_a.joints[0].on_edge.is_none());
        // Both caps share the mitre: one curve from X to Y.
        let mitre_of = |cap: &super::PieceCap| {
            let s = cap
                .segments
                .iter()
                .find(|s| matches!(s.against, super::CapAgainst::Piece(_)))
                .expect("a mitre");
            [s.curve.eval(s.t0), s.curve.eval(s.t1)]
        };
        assert_eq!(mitre_of(&cap_a), mitre_of(&cap_b));
    }

    #[test]
    fn rounds_of_one_radius_at_a_corner_meet_in_a_mitre_down_to_the_vertical_edge() {
        // Both with r = 2: X = (2, 2, 10), and the mitre ends on the vertical edge at (0, 0, 8), where the contact
        // curves of both on the sides reach it: the cap of each is the mitre alone.
        let [cap_a, cap_b] = mitre_caps(2.0, 2.0);
        for cap in [&cap_a, &cap_b] {
            let points: Vec<Vec3> = cap.points.iter().map(|q| q.position).collect();
            assert_eq!(cap.segments.len(), 1);
            assert!(holds(&points, Vec3::new(2.0, 2.0, 10.0)), "{points:?}");
            assert!(holds(&points, Vec3::new(0.0, 0.0, 8.0)), "{points:?}");
        }
    }

    #[test]
    fn the_cap_points_of_a_round_of_a_box_edge_lie_on_the_edges_of_its_supports_at_the_end_face() {
        let mut world = World::new();
        let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(10.0, 10.0, 10.0));
        let edge = edge_between(&world, body, Vec3::new(0.0, 0.0, 10.0), Vec3::new(10.0, 0.0, 10.0));
        let found = chains(
            &world,
            body,
            &[BlendChainSpec {
                edges: vec![edge],
                section: Arc::new(BlendSection::circular(Law::Constant(RADIUS))),
                skip_unblendable: false,
                courses: SectionCourses::default(),
            }],
            (|_| false, crate::blend::NARROW_KINK),
        )
        .expect("the edge can be rounded");
        let blend = blend_of_edge(&world, edge, &found[0], &Continuations::new()).expect("a ball fits");
        let e = world.edge(edge);
        let k = usize::from(
            e.end()
                .is_some_and(|v| v.point().dist(Vec3::new(10.0, 0.0, 10.0)) < NEAR),
        );
        let section = found[0].section_along(edge);
        let cap = cap_points(
            &world,
            edge,
            k,
            (&blend, &section, found[0].convex),
            &Continuations::new(),
        )
        .expect("the end face caps the round");
        let points: Vec<Vec3> = cap.points.iter().map(|p| p.position).collect();
        assert!(holds(&points, Vec3::new(10.0, RADIUS, 10.0)), "on the top: {points:?}");
        assert!(
            holds(&points, Vec3::new(10.0, 0.0, 10.0 - RADIUS)),
            "on the front: {points:?}"
        );
        // The balls there stand at the end of the edge: the sheet needs no length beyond it.
        assert!(cap.need < NEAR);
        // One face caps the round, the end face x = 10.
        assert_eq!(cap.faces.len(), 1);
        assert!(cap.joints.is_empty());
        assert!(!blend.faces.contains(&cap.faces[0]));
        // Its foot on either support is the one edge that holds the cap point there.
        for (foot, point) in cap.feet.iter().zip(&cap.points) {
            assert_eq!(foot.as_slice(), point.edge().as_slice());
        }
        assert!(cap.is_one_smooth_wall(&world));
    }

    #[test]
    fn the_foot_of_an_end_wall_runs_over_its_seams_and_the_wall_is_one_only_while_they_are_smooth() {
        // A block whose end x = 10 turns at y = 1 by a slope of 1 in 90. The ball of radius 2 touches the top along
        // y = 2, which leaves the top over the far part of the end. The flag of the seam says whether it is smooth.
        let mut world = World::new();
        let body = prism(
            &mut world,
            1,
            &[(0.0, 0.0), (10.0, 0.0), (10.0, 1.0), (9.9, 10.0), (0.0, 10.0)],
        );
        let edge = edge_between(&world, body, Vec3::new(0.0, 0.0, 30.0), Vec3::new(10.0, 0.0, 30.0));
        let near = edge_between(&world, body, Vec3::new(10.0, 0.0, 30.0), Vec3::new(10.0, 1.0, 30.0));
        let far = edge_between(&world, body, Vec3::new(10.0, 1.0, 30.0), Vec3::new(9.9, 10.0, 30.0));
        let seam = edge_between(&world, body, Vec3::new(10.0, 1.0, -30.0), Vec3::new(10.0, 1.0, 30.0));
        let spec = BlendChainSpec {
            edges: vec![edge],
            section: Arc::new(BlendSection::circular(Law::Constant(RADIUS))),
            skip_unblendable: false,
            courses: SectionCourses::default(),
        };
        for smooth in [true, false] {
            world.edge_mut(seam).set_smooth(smooth);
            let along = Continuations::new();
            let found = chains(
                &world,
                body,
                std::slice::from_ref(&spec),
                (|_| false, crate::blend::NARROW_KINK),
            )
            .expect("a chain");
            let blend = blend_of_edge(&world, edge, &found[0], &along).expect("a ball fits");
            let e = world.edge(edge);
            let k = usize::from(
                e.end()
                    .is_some_and(|v| v.point().dist(Vec3::new(10.0, 0.0, 30.0)) < NEAR),
            );
            let section = found[0].section_along(edge);
            let cap =
                cap_points(&world, edge, k, (&blend, &section, true), &along).expect("the end wall caps the round");
            assert_eq!(cap.joints.iter().map(|j| j.edge).collect::<Vec<_>>(), [seam]);
            let on_top = cap
                .points
                .iter()
                .position(|p| p.position.dist(Vec3::new(10.0 - 1.0 / 90.0, RADIUS, 30.0)) < NEAR)
                .expect("a cap point on the top");
            assert_eq!(cap.feet[on_top], [near, far]);
            assert_eq!(cap.feet[1 - on_top].len(), 1);
            assert_eq!(cap.is_one_smooth_wall(&world), smooth);
        }
    }

    #[test]
    fn the_foot_of_a_wall_runs_on_from_the_vertex_up_to_the_cap_point_on_the_support() {
        // The end of the top edge along y = 0 at the inner corner of an L, whose wall goes from there to y = −5, away
        // from the front by `lean` per length. Its foot on the top, carried on behind the vertex, comes to the contact
        // of the ball at y = RADIUS. On the front the cap point lies on the concave edge.
        for lean in [-1.0, 0.0, 1.0, 2.5] {
            let mut world = World::new();
            let outline = [
                (0.0, 0.0),
                (10.0, 0.0),
                (10.0 + 5.0 * lean, -5.0),
                (30.0, -5.0),
                (30.0, 10.0),
                (0.0, 10.0),
            ];
            let body = prism(&mut world, 1, &outline);
            let corner = Vec3::new(10.0, 0.0, 30.0);
            let edge = edge_between(&world, body, Vec3::new(0.0, 0.0, 30.0), corner);
            let spec = BlendChainSpec {
                edges: vec![edge],
                section: Arc::new(BlendSection::circular(Law::Constant(RADIUS))),
                skip_unblendable: false,
                courses: SectionCourses::default(),
            };
            let along = Continuations::new();
            let found = chains(&world, body, &[spec], (|_| false, crate::blend::NARROW_KINK)).expect("a chain");
            let blend = blend_of_edge(&world, edge, &found[0], &along).expect("a ball fits");
            let k = usize::from(world.edge(edge).end().is_some_and(|v| v.point().dist(corner) < NEAR));
            let section = found[0].section_along(edge);
            let cap = cap_points(&world, edge, k, (&blend, &section, true), &along).expect("the wall caps the round");
            let feet = cap.feet_beyond();
            let on_top = usize::from(cap.points[1].position.z > 30.0 - NEAR);
            let way = feet[on_top].expect("the foot runs on on the top");
            assert!(
                (way - RADIUS * sqrt(1.0 + lean * lean)).abs() < NEAR,
                "lean {lean}: {way}"
            );
            assert_eq!(feet[1 - on_top], None, "lean {lean}");
        }
    }

    #[test]
    fn a_way_from_a_face_to_another_on_its_plane_that_touches_it_at_the_vertex_is_that_one_face() {
        // The ridge of a gable on a plate ends where two triangles of the top of the plate meet in a point, the side
        // of the plate between them: the cap runs over the one triangle, which it unites with the other. At the far
        // end of the ridge one face caps the round, and nothing is united.
        let mut world = World::new();
        let (body, ridge) = crate::blend_tests::gable_on_a_plate(&mut world);
        let found = chains(
            &world,
            body,
            &[BlendChainSpec {
                edges: vec![ridge],
                section: Arc::new(BlendSection::circular(Law::Constant(RADIUS))),
                skip_unblendable: false,
                courses: SectionCourses::default(),
            }],
            (|_| false, crate::blend::NARROW_KINK),
        )
        .expect("the ridge can be rounded");
        let blend = blend_of_edge(&world, ridge, &found[0], &Continuations::new()).expect("a ball fits");
        let section = found[0].section_along(ridge);
        let e = world.edge(ridge);
        let at_the_plate = usize::from(
            e.end()
                .is_some_and(|v| v.point().dist(Vec3::new(0.0, 10.0, 2.0)) < NEAR),
        );
        let cap_at = |k: usize| {
            cap_points(
                &world,
                ridge,
                k,
                (&blend, &section, found[0].convex),
                &Continuations::new(),
            )
            .expect("a face caps the round")
        };
        let cap = cap_at(at_the_plate);
        assert_eq!(cap.faces.len(), 1);
        assert!(cap.joints.is_empty());
        let united = cap.unites.expect("the two triangles of the top");
        assert_eq!(united.keep, cap.faces[0]);
        assert_ne!(united.with, united.keep);
        assert_eq!(world.vertex(united.at).point(), Vec3::new(0.0, 10.0, 2.0));
        let (kept, other) = (world.face(united.keep), world.face(united.with));
        assert!(kept.surface() == other.surface() && kept.facing() == other.facing());
        // Both cap points lie in the plane of the top of the plate, one on an edge of each triangle.
        for (point, face) in cap.points.iter().zip([united.keep, united.with]) {
            assert!((point.position.z - 2.0).abs() < NEAR, "{:?}", point.position);
            let edge = point.edge().expect("on an edge of a support");
            assert!(world.edge(edge).faces().any(|f| f.id() == face));
        }
        assert_eq!(cap_at(1 - at_the_plate).unites, None);
    }

    #[test]
    fn a_round_as_wide_as_both_faces_of_its_edge_has_its_cap_points_at_their_far_vertices() {
        // The top front edge of a 10 block rounded with r = 10: the contact curves run along the far edges of the top
        // and the front, and at the end face x = 10 the cap points are their vertices there, (10, 10, 10) and
        // (10, 0, 0), with the end face alone as the way.
        let mut world = World::new();
        let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(10.0, 10.0, 10.0));
        let edge = edge_between(&world, body, Vec3::new(0.0, 0.0, 10.0), Vec3::new(10.0, 0.0, 10.0));
        let radius = 10.0;
        let found = chains(
            &world,
            body,
            &[BlendChainSpec {
                edges: vec![edge],
                section: Arc::new(BlendSection::circular(Law::Constant(radius))),
                skip_unblendable: false,
                courses: SectionCourses::default(),
            }],
            (|_| false, crate::blend::NARROW_KINK),
        )
        .expect("the edge can be rounded");
        let blend = blend_of_edge(&world, edge, &found[0], &Continuations::new()).expect("a ball fits");
        let e = world.edge(edge);
        let k = usize::from(
            e.end()
                .is_some_and(|v| v.point().dist(Vec3::new(10.0, 0.0, 10.0)) < NEAR),
        );
        let section = found[0].section_along(edge);
        let cap = cap_points(
            &world,
            edge,
            k,
            (&blend, &section, found[0].convex),
            &Continuations::new(),
        )
        .expect("the end face caps the round");
        for corner in [Vec3::new(10.0, 10.0, 10.0), Vec3::new(10.0, 0.0, 0.0)] {
            let point = cap
                .points
                .iter()
                .find(|p| p.position.dist(corner) < NEAR)
                .unwrap_or_else(|| panic!("a cap point at {corner:?}: {:?}", cap.points));
            let super::CapPointOn::Vertex(w) = point.on else {
                panic!("the cap point at {corner:?} is the vertex there: {:?}", point.on);
            };
            assert!(world.vertex(w).point().dist(corner) < NEAR);
            assert!(point.edge().is_none());
        }
        assert_eq!(cap.faces.len(), 1);
        assert!(cap.joints.is_empty());
    }

    #[test]
    fn a_round_wider_than_its_wall_leaves_the_end_face_where_the_floor_cuts_its_band() {
        // The top front edge of a lid 10 by 10 by 5 rounded with r = 6 with the notch alone, no cliff edge allowed:
        // the ball touches the front only below its bottom, at z = -1, and the bottom face cuts the band. At the end
        // face x = 10 the cap point of the front lies on the continuation of its end edge below the lid, (10, 0, -1);
        // the cap edge leaves the end face where its bottom edge pierces the band, at y = 6 - sqrt(35) on the circle
        // (y - 6)^2 + (z + 1)^2 = 36, and runs on outside the body down to the cap point, a free rim.
        let mut world = World::new();
        let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(10.0, 10.0, 5.0));
        let edge = edge_between(&world, body, Vec3::new(0.0, 0.0, 5.0), Vec3::new(10.0, 0.0, 5.0));
        let found = chains(
            &world,
            body,
            &[BlendChainSpec {
                edges: vec![edge],
                section: Arc::new(BlendSection::circular(Law::Constant(6.0))),
                skip_unblendable: false,
                courses: SectionCourses::default(),
            }],
            (|_| false, crate::blend::NARROW_KINK),
        )
        .expect("the edge can be rounded");
        let Tracing::Traced(traced) = trace(
            &world,
            &found,
            &[],
            &crate::blend_tests::notching_only(),
            &Continuations::new(),
        )
        .expect("phase B succeeds") else {
            panic!("one round overlaps nothing");
        };
        let piece = traced
            .pieces
            .iter()
            .find(|p| p.edge == edge)
            .expect("a piece of the edge");
        let below = Vec3::new(10.0, 0.0, -1.0);
        let exit = Vec3::new(10.0, 6.0 - sqrt(35.0), 0.0);
        let cap = piece
            .caps
            .iter()
            .flatten()
            .find(|cap| cap.points.iter().any(|p| p.position.dist(below) < NEAR))
            .expect("the end x = 10 is capped down to the cap point below the lid");
        let point = cap
            .points
            .iter()
            .find(|p| p.position.dist(below) < NEAR)
            .expect("the cap point");
        assert!(matches!(point.on, super::CapPointOn::Over(_)), "{:?}", point.on);
        assert!(
            cap.joints.iter().any(|j| j.position.dist(exit) < NEAR),
            "the exit: {:?}",
            cap.joints
        );
        let free: Vec<_> = cap
            .segments
            .iter()
            .filter(|s| matches!(s.against, super::CapAgainst::Beyond(_)))
            .collect();
        assert_eq!(free.len(), 1);
        let ends = free[0].ends().map(|t| free[0].curve.eval(t));
        assert!(
            ends.iter().any(|p| p.dist(below) < NEAR) && ends.iter().any(|p| p.dist(exit) < NEAR),
            "{ends:?}"
        );
        assert_eq!(cap.segments.len(), 2, "the free rim and the cap edge on the end face");
    }

    #[test]
    fn a_round_of_a_box_edge_ends_at_its_caps_where_the_end_faces_cut_it_in_its_cross_sections() {
        let mut world = World::new();
        let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(10.0, 10.0, 10.0));
        let edge = edge_between(&world, body, Vec3::new(0.0, 0.0, 10.0), Vec3::new(10.0, 0.0, 10.0));
        let traced = traced(&world, body, edge);
        let piece = &traced.pieces[0];
        assert!(matches!(traced.ends[0], [PieceEnd::Cap, PieceEnd::Cap]));
        let e = world.edge(edge);
        for (k, end) in [(0, e.t0()), (1, e.t1())] {
            let cap = piece.caps[k].as_ref().expect("both ends are capped");
            // The end face is perpendicular to the edge: the cap is the cross section there, and the range ends there.
            let (uv, _) = cap.samples().next().expect("a cap has samples");
            assert!((piece.blended.place_of(uv, end).x - end).abs() < NEAR);
            assert!(((if k == 0 { piece.range.0 } else { piece.range.1 }) - end).abs() < NEAR);
            for (_, x) in cap.samples() {
                assert!(
                    (x.x - e.curve().eval(end).x).abs() < NEAR,
                    "the cap lies in the end face: {x:?}"
                );
            }
        }
    }

    #[test]
    fn a_concave_round_ends_at_caps_beside_its_end_faces_which_grow_up_to_them() {
        // An L prism, its inner edge along z at (5, 5) between the sides x = 5 and y = 5: the ball of radius r touches
        // them at (5 + r, 5) and (5, 5 + r) about the centre (5 + r, 5 + r), and the caps in the end faces z = ±30 run
        // through the notch, beside those faces.
        let mut world = World::new();
        let body = prism(
            &mut world,
            1,
            &[
                (0.0, 0.0),
                (20.0, 0.0),
                (20.0, 5.0),
                (5.0, 5.0),
                (5.0, 20.0),
                (0.0, 20.0),
            ],
        );
        let edge = edge_between(&world, body, Vec3::new(5.0, 5.0, -30.0), Vec3::new(5.0, 5.0, 30.0));
        let traced = traced(&world, body, edge);
        let piece = &traced.pieces[0];
        assert!(matches!(traced.ends[0], [PieceEnd::Cap, PieceEnd::Cap]));
        for cap in piece.caps.iter().map(|c| c.as_ref().expect("both ends are capped")) {
            let z = cap.points[0].position.z;
            let points: Vec<Vec3> = cap.points.iter().map(|p| p.position).collect();
            assert!(holds(&points, Vec3::new(5.0 + RADIUS, 5.0, z)), "{points:?}");
            assert!(holds(&points, Vec3::new(5.0, 5.0 + RADIUS, z)), "{points:?}");
            let centre = Vec3::new(5.0 + RADIUS, 5.0 + RADIUS, z);
            for (_, x) in cap.samples() {
                assert!(
                    (x.dist(centre) - RADIUS).abs() < NEAR,
                    "the cap is the cross section: {x:?}"
                );
                assert!(
                    x.x > 5.0 - NEAR && x.y > 5.0 - NEAR,
                    "the cap runs through the notch: {x:?}"
                );
            }
        }
    }

    #[test]
    fn a_cap_whose_point_lies_beyond_the_short_end_edge_of_the_top_runs_over_two_faces_joined_at_their_edge() {
        // A prism whose top edge along y = 0 ends at x = 10, where the top turns along a side x = 10 only 1 wide and
        // then along a slanted side to (9, 10). The ball of radius 2 touches the top along y = 2, which leaves the top
        // over the slanted edge, x = 10 − (y − 1) / 9; on the front it touches along z = 28 up to the side x = 10. The
        // cap runs over the slanted side and the side x = 10, joined where their vertical edge at (10, 1) pierces the
        // round, at z = 28 + √3.
        let mut world = World::new();
        let body = prism(
            &mut world,
            1,
            &[(0.0, 0.0), (10.0, 0.0), (10.0, 1.0), (9.0, 10.0), (0.0, 10.0)],
        );
        let edge = edge_between(&world, body, Vec3::new(0.0, 0.0, 30.0), Vec3::new(10.0, 0.0, 30.0));
        let traced = traced(&world, body, edge);
        let piece = &traced.pieces[0];
        assert!(matches!(traced.ends[0], [PieceEnd::Cap, PieceEnd::Cap]));
        let e = world.edge(edge);
        let k = usize::from(
            e.end()
                .is_some_and(|v| v.point().dist(Vec3::new(10.0, 0.0, 30.0)) < NEAR),
        );
        let cap = piece.caps[k].as_ref().expect("the far end is capped");
        let points: Vec<Vec3> = cap.points.iter().map(|p| p.position).collect();
        assert!(holds(&points, Vec3::new(10.0 - 1.0 / 9.0, RADIUS, 30.0)), "{points:?}");
        assert!(holds(&points, Vec3::new(10.0, 0.0, 30.0 - RADIUS)), "{points:?}");
        assert_eq!((cap.segments.len(), cap.joints.len()), (2, 1));
        let joint = cap.joints[0].position;
        assert!(
            joint.dist(Vec3::new(10.0, 1.0, 28.0 + pm_numerics::sqrt(3.0))) < NEAR,
            "{joint:?}"
        );
        assert_ne!(cap.segments[0].against, cap.segments[1].against);
        // Every point of the cap lies on the round and on the side x = 10 or on the slanted side.
        for (_, x) in cap.samples() {
            let axis = Vec3::new(0.0, x.y - RADIUS, x.z - 28.0).length();
            assert!((axis - RADIUS).abs() < NEAR, "on the round: {x:?}");
            let on_side = (x.x - 10.0).abs() < NEAR;
            let on_slant = (x.x - (10.0 - (x.y - 1.0) / 9.0)).abs() < NEAR;
            assert!(on_side || on_slant, "on a face of the way: {x:?}");
        }
        // Behind the cap the band lies inside the piece, beyond it outside, on both faces of the way.
        let (v0, v1) = piece.blended.contact_places();
        for w in [0.2, 0.8] {
            let v = v0 + (v1 - v0) * w;
            let inside = point(piece, cap.inner - (cap.reach - cap.inner), v);
            assert_eq!(piece.locate(inside.0, inside.1, NEAR), PiecePlace::Inside);
            let beyond = point(piece, cap.reach, v);
            assert_eq!(piece.locate(beyond.0, beyond.1, NEAR), PiecePlace::Outside);
        }
    }

    #[test]
    fn at_the_inner_corner_of_an_l_the_cap_point_lies_behind_the_vertex_and_the_wall_grows_up_to_it() {
        // An L prism whose top edge along y = 0 ends at x = 10, where the top turns to −y along the wall x = 10 of the
        // wider part. The ball of radius 2 touches the top along y = 2: behind the vertex, on the continuation of the
        // edge of the top along the wall, at (10, 2, 30). On the front it touches along z = 28, up to the concave edge
        // at (10, 0). The cap is the quarter circle about (10, 2, 28) in the plane of the wall, beside the wall.
        let mut world = World::new();
        let body = prism(
            &mut world,
            1,
            &[
                (0.0, 0.0),
                (10.0, 0.0),
                (10.0, -5.0),
                (20.0, -5.0),
                (20.0, 10.0),
                (0.0, 10.0),
            ],
        );
        let edge = edge_between(&world, body, Vec3::new(0.0, 0.0, 30.0), Vec3::new(10.0, 0.0, 30.0));
        let traced = traced(&world, body, edge);
        let piece = &traced.pieces[0];
        assert!(matches!(traced.ends[0], [PieceEnd::Cap, PieceEnd::Cap]));
        let e = world.edge(edge);
        let k = usize::from(
            e.end()
                .is_some_and(|v| v.point().dist(Vec3::new(10.0, 0.0, 30.0)) < NEAR),
        );
        let cap = piece.caps[k].as_ref().expect("the end at the wall is capped");
        let on_top = cap
            .points
            .iter()
            .find(|p| p.position.dist(Vec3::new(10.0, RADIUS, 30.0)) < NEAR)
            .expect("the cap point on the top lies behind the vertex");
        assert!(
            matches!(on_top.on, super::CapPointOn::Continued(..)),
            "on the continuation of the edge"
        );
        let on_front = cap
            .points
            .iter()
            .find(|p| p.position.dist(Vec3::new(10.0, 0.0, 30.0 - RADIUS)) < NEAR)
            .expect("the cap point on the front lies on the concave edge");
        assert!(matches!(on_front.on, super::CapPointOn::Edge(..)));
        assert_eq!(cap.segments.len(), 1);
        let centre = Vec3::new(10.0, RADIUS, 30.0 - RADIUS);
        for (_, x) in cap.samples() {
            assert!(
                (x.dist(centre) - RADIUS).abs() < NEAR,
                "the cap is the cross section: {x:?}"
            );
            assert!(
                (x.x - 10.0).abs() < NEAR && x.y > -NEAR,
                "beside the wall, in its plane: {x:?}"
            );
        }
    }

    #[test]
    fn the_cap_points_of_a_chamfer_measured_from_its_edge_lie_at_its_lengths_from_it() {
        // The top edge along y = 0 of a prism 60 high, once up to a side that slants back by half its height in y, once
        // up to the inner corner of an L. The chamfer touches the top along y = a and the front along z = 30 − b. On
        // the slanted side the first line ends at x = 20 − a / 2, before the end of the edge; at the corner of the L it
        // ends behind the vertex, on the continuation of the edge along the wall. The second ends at the vertical edge.
        let slanted = [(0.0, 0.0), (20.0, 0.0), (15.0, 10.0), (0.0, 10.0)];
        let l_shaped = [
            (0.0, 0.0),
            (10.0, 0.0),
            (10.0, -5.0),
            (20.0, -5.0),
            (20.0, 10.0),
            (0.0, 10.0),
        ];
        let at_an_angle = |side| EdgeChord::LengthAngle {
            side,
            length: 2.0,
            angle: 0.5,
        };
        for (corners, end, behind) in [(&slanted[..], 20.0, false), (&l_shaped[..], 10.0, true)] {
            for chord in [
                EdgeChord::Lengths([3.0, 1.0]),
                EdgeChord::Lengths([1.0, 3.0]),
                at_an_angle(SupportSide::Left),
                at_an_angle(SupportSide::Right),
            ] {
                let mut world = World::new();
                let body = prism(&mut world, 1, corners);
                let edge = edge_between(&world, body, Vec3::new(0.0, 0.0, 30.0), Vec3::new(end, 0.0, 30.0));
                let traced = traced_with(&world, body, edge, BlendSection::EdgeChord(chord));
                let far = world
                    .edge(edge)
                    .end()
                    .is_some_and(|v| v.point().dist(Vec3::new(end, 0.0, 30.0)) < NEAR);
                let cap = traced.pieces[0].caps[usize::from(far)].as_ref().expect("a cap");
                let on = |top: bool| {
                    cap.points
                        .iter()
                        .find(|p| ((p.position.z - 30.0).abs() < NEAR) == top)
                        .expect("a cap point on each support")
                };
                let (above, below) = (on(true), on(false));
                let (a, b) = (above.position.y, 30.0 - below.position.z);
                let slant = if behind { 0.0 } else { a / 2.0 };
                assert!(above.position.dist(Vec3::new(end - slant, a, 30.0)) < NEAR, "{above:?}");
                assert!(below.position.dist(Vec3::new(end, 0.0, 30.0 - b)) < NEAR, "{below:?}");
                assert_eq!(matches!(above.on, super::CapPointOn::Continued(..)), behind);
                // The direction of the edge tells which support is the left one.
                let [left, right] = chord.lengths_at(std::f64::consts::FRAC_PI_2).expect("a right angle");
                let is = |x: f64, y: f64| (a - x).abs() < NEAR && (b - y).abs() < NEAR;
                assert!(is(left, right) || is(right, left), "{chord:?}: {a} and {b}");
            }
        }
    }

    #[test]
    fn only_a_blend_of_one_size_finds_its_contact_points_on_the_boundary_of_its_supports() {
        let constant = |x: f64| Law::Constant(x);
        let varying = Law::Linear(Sample { at: 0.0, value: 1.0 }, Sample { at: 1.0, value: 2.0 });
        for (section, walks) in [
            (BlendSection::circular(constant(1.0)), true),
            (BlendSection::circular(varying.clone()), false),
            (BlendSection::Chamfer(constant(1.0), constant(2.0)), true),
            (BlendSection::Chamfer(constant(1.0), varying), false),
            (BlendSection::EdgeChord(EdgeChord::Lengths([1.0, 2.0])), true),
        ] {
            assert_eq!(super::walks_to_contacts(&section), walks, "{section:?}");
        }
    }

    #[test]
    fn where_the_ball_keeps_its_distance_along_the_edge_at_the_vertex_the_cap_point_still_lies_behind_it() {
        // The foot of the arc of a half disc of radius 5 standing on a floor: the inner corner of an L above, where the
        // ball goes away from the other support along the edge of the support at the vertex, here with the ball as far
        // from it at both ends of that edge. The edge of the floor at each corner is the foot of the flat side x = 0,
        // from one corner to the other, whose ends both lie on the arc; behind the corner the floor goes on, and the
        // continuation of the foot, x = 0 beyond |y| = 5, runs inside it. The ball of radius 2 touches the floor there
        // at |y| = 7, in the plane of the flat side, which is that of the cross section; on the wall it touches the
        // vertical edge at z = 2. The cap is the cross section, beside the flat side in its plane.
        let mut world = World::new();
        let (body, foot) = crate::blend_tests::half_disc_boss(&mut world);
        let traced = traced(&world, body, foot);
        let piece = &traced.pieces[0];
        assert!(matches!(traced.ends[0], [PieceEnd::Cap, PieceEnd::Cap]));
        for (k, cap) in piece.caps.iter().enumerate() {
            let cap = cap.as_ref().expect("both ends are capped");
            let e = world.edge(foot);
            let corner = if k == 0 { e.start() } else { e.end() }.expect("an open edge").point();
            let outwards = corner.y.signum();
            let on_floor = cap
                .points
                .iter()
                .find(|p| p.position.dist(Vec3::new(0.0, outwards * (5.0 + RADIUS), 0.0)) < NEAR)
                .expect("the cap point on the floor lies behind the corner");
            assert!(
                matches!(on_floor.on, super::CapPointOn::Continued(..)),
                "on the continuation of the foot of the flat side"
            );
            let on_wall = cap
                .points
                .iter()
                .find(|p| p.position.dist(corner + Vec3::Z * RADIUS) < NEAR)
                .expect("the cap point on the wall lies on its vertical edge");
            assert!(matches!(on_wall.on, super::CapPointOn::Edge(..)));
            let centre = Vec3::new(0.0, outwards * (5.0 + RADIUS), RADIUS);
            for (_, x) in cap.samples() {
                assert!(
                    (x.dist(centre) - RADIUS).abs() < NEAR && x.x.abs() < NEAR && (x.y.abs() - 5.0) > -NEAR,
                    "the cap is the cross section, beside the flat side: {x:?}"
                );
            }
        }
    }

    /// The place (u, v) of the blend of a piece as a point with its parameters.
    fn point(piece: &TracedPiece, u: f64, v: f64) -> (pm_numerics::Vec2, Vec3) {
        let uv = piece.blended.on_surface(u, v);
        (uv, piece.blended.surface.eval(uv.x, uv.y))
    }

    #[test]
    fn a_round_ending_at_a_slanted_face_lies_behind_its_cap_and_its_band_beyond_the_cap_lies_outside() {
        let mut world = World::new();
        let (body, edge) = slanted(&mut world);
        let traced = traced(&world, body, edge);
        let piece = &traced.pieces[0];
        let e = world.edge(edge);
        let k = usize::from(
            e.end()
                .is_some_and(|v| v.point().dist(Vec3::new(20.0, 0.0, 30.0)) < NEAR),
        );
        let cap = piece.caps[k].as_ref().expect("the slanted side caps the round");
        assert!(matches!(traced.ends[0][k], PieceEnd::Cap));
        // The cap point on the top lies where the contact line y = r meets the slanted edge x = 20 − y / 2, the one on
        // the front on the vertical edge at x = 20.
        let points: Vec<Vec3> = cap.points.iter().map(|p| p.position).collect();
        assert!(
            holds(&points, Vec3::new(20.0 - RADIUS / 2.0, RADIUS, 30.0)),
            "{points:?}"
        );
        assert!(holds(&points, Vec3::new(20.0, 0.0, 30.0 - RADIUS)), "{points:?}");
        // Half way between the places of the two cap points along the edge, the band is beyond the slanted side near
        // the top and behind it near the front.
        let u = (cap.places[0] + cap.places[1]) / 2.0;
        let (v0, v1) = piece.blended.contact_places();
        let near = |w: f64| v0 + (v1 - v0) * w;
        let place_of = |w: f64| {
            let (uv, x) = point(piece, u, near(w));
            (piece.locate(uv, x, NEAR), x)
        };
        let (a, xa) = place_of(0.1);
        let (b, xb) = place_of(0.9);
        let beyond = |x: Vec3| x.x + x.y / 2.0 > 20.0;
        let (outside, inside) = if beyond(xa) { (a, b) } else { (b, a) };
        assert!(
            beyond(xa) != beyond(xb),
            "one point on each side of the slanted side: {xa:?} {xb:?}"
        );
        assert_eq!(outside, PiecePlace::Outside);
        assert_eq!(inside, PiecePlace::Inside);
        // Behind the innermost place of the cap the band lies behind it, whatever the plane of the side does there.
        let (uv, x) = point(piece, cap.inner - (cap.reach - cap.inner), near(0.5));
        assert_eq!(piece.locate(uv, x, NEAR), PiecePlace::Inside);
    }
}
