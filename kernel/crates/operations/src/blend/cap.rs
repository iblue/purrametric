//! The cap at an open end of a chain (B4): the faces beyond both supports around the vertex where the chain ends
//! close the wedge of the blend there. Per side the cap point is the first place along the boundary of the support,
//! from that vertex, at which the ball that touches the support there also touches the other support
//! ([`LiftedCurve::first_reaching`] on an edge lifted by the offset of its support): on the edge of the support at the
//! vertex, or, where the ball still approaches the other support at its far end, on the edges after it along the loop.
//! The way of the cap runs from the cap point on the left over the faces beyond the edges walked and around the
//! vertex to the cap point on the right; between two faces of the way it crosses the edge they share where that edge
//! pierces the blend. Its edges are the cuts of the blend surface with those faces, traced from one point to the next.
//! The contact curves end at the cap points, and the piece ends at the cap edges: it lies on their inner side.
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
//! point, a free rim ([`SideWay::exit`]).
//!
//! The cap is built where the edges walked are sharp, two consecutive faces of the way share one edge at the vertex
//! where the way turns, each cap point lies inside its edge, at its far vertex (a support as wide as the ball, whose
//! contact curve runs along the edge there: the vertex is the point), on the continuation of the edge at the vertex
//! inside the support or beyond the far vertex outside a support narrower than the ball, each joint on its edge, and
//! each cut runs from one point to the next without crossing the boundary of its face in between but at its exit
//! ([`cap_points`], [`PieceCap::traced`]); the mitre where the vertex joins the two blended edges and a third that no
//! round blends, and the contact curves of both meet once on the common support. Elsewhere they say none, and the end
//! is decided by the extension of the sheet beyond it.

use std::cmp::Ordering;

use pm_face_algorithms::Containment;
use pm_face_algorithms::prelude::*;
use pm_geometric_algorithms::prelude::*;
use pm_geometric_algorithms::{AtDistance, Contact, LiftedCurve, LiftedPoint, SearchRegion};
use pm_geometry::{BlendSection, Carrier, Curve, CurveEval, PCurve, PCurveEval, Surface, SurfaceEval};
use pm_numerics::{
    Box2, Box3, Comparison, Vec2, Vec3, classify, compare_exact, compare_with_tolerance, floored_tolerance, is_sliver,
    larger_exact, larger_tolerance, same_parameter, smaller_exact,
};
use pm_oriented_geometry::prelude::*;
use pm_topology::{EdgeId, FaceId, FaceRef, LaneRef, VertexId, World};

use super::beyond_on_a_support;
use super::sheet::AcrossTheData;
use super::sheet::centre_side;
use super::trace::{Continuations, EdgeBlended, PiecePlace, PieceRim, TracedPiece, beyond_vertex};
use super::{BlendCell, BlendError, SewPartner};

/// At how many places, both ends included, the place along the edge of a cap edge is measured on its blend
/// ([`PieceCap::traced`]): 17, sixteen spans. The cap edge is a smooth cut of two surfaces across the band, whose
/// place along the edge varies by less than its chord; between two samples it reaches beyond the farther one by less
/// than the step between samples, which bounds the range of the piece behind the cap ([`PieceCap::reach`]).
const CAP_SAMPLES: usize = 17;

/// A cap point: where the contact curve of one side of a blend leaves its support, the first such place along the
/// boundary of the support from the vertex where the chain ends; the boundary there is an edge of the support, or the
/// rim of the band of another blend of the round that ends at the same vertex (a mitre).
///
/// Invariant: `position` lies as `on` says; the ball of the blend centred `beyond` past the vertex along the chain
/// touches the support of its side there and the other support. Established by [`cap_points`] and
/// [`PieceCap::mitred`].
#[derive(Clone, Debug)]
pub(super) struct CapPoint {
    /// The point.
    pub position: Vec3,
    /// Its tolerance: that of the edge or of the curves it was found on, at least the linear resolution.
    pub tol: f64,
    /// Where it lies.
    pub on: CapPointOn,
    /// How far the centre of the ball there lies beyond the vertex along the chain, a length: negative before it.
    pub beyond: f64,
}

impl CapPoint {
    /// The edge of the support the point lies on or on whose continuation it lies; none at a vertex and at a mitre.
    ///
    /// # Cost
    /// O(1).
    pub fn edge(&self) -> Option<EdgeId> {
        match &self.on {
            CapPointOn::Edge(edge, _) | CapPointOn::Continued(edge, _, _) | CapPointOn::Over(edge) => Some(*edge),
            CapPointOn::Vertex(_) | CapPointOn::Mitre => None,
        }
    }
}

/// Where a cap point lies.
#[derive(Clone, Debug)]
pub(super) enum CapPointOn {
    /// Inside an edge of the support, at its parameter there.
    Edge(EdgeId, f64),
    /// At a vertex of the support, within its tolerance: the vertex is the point. The width of the blend is a measure
    /// of the part there (a support as wide as the ball, whose contact curve runs along its far edge).
    Vertex(VertexId),
    /// On the continuation of an edge of the support behind the vertex where the chain ends, inside the support, at
    /// the parameter of the curve of the continuation: the face beyond the edge grows along it up to the point.
    Continued(EdgeId, f64, Box<CapContinued>),
    /// Inside the support, where the contact curve meets the blend of another piece whose chain ends at the same
    /// vertex: the contact curve of that blend on the common support, or the cut of that blend with the support.
    Mitre,
    /// Outside the support, on the continuation of the edge walked last beyond its far vertex: the support is
    /// narrower than the ball, the contact curve has left it over the
    /// next edge, and the cap reaches it outside the body beyond its exit from the last face of the way
    /// ([`SideWay::exit`]).
    Over(EdgeId),
}

/// The continuation of an edge of a support behind the vertex where the chain ends, up to a cap point on it.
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
/// Invariant: `faces` holds at least one face and no face twice; `joints` holds one joint fewer, the one between
/// `faces[j]` and `faces[j + 1]` an edge of both. The face beyond the edge of the left cap point is the first, that
/// beyond the edge of the right one the last. An exit of a side is an edge of the first face (left) or the last one
/// (right), at a vertex of it, exactly where that side's cap point lies [`CapPointOn::Over`]. Established by
/// [`cap_points`].
#[derive(Clone, Debug)]
pub(super) struct CapEnd {
    /// The faces of the way, from the cap point on the left to that on the right.
    pub faces: Vec<FaceId>,
    /// The joints between consecutive faces.
    pub joints: Vec<CapJoint>,
    /// The cap points, left and right.
    pub points: [CapPoint; 2],
    /// Per side, left and right, where the cap leaves the face at its end of the way towards a cap point outside
    /// the support ([`SideWay::exit`]).
    pub exits: [Option<CapJoint>; 2],
}

impl CapEnd {
    /// How far the sheet has to reach beyond the vertex along the chain for the cap: the farther of the centres of the
    /// balls at the two cap points, none before the vertex.
    ///
    /// # Cost
    /// O(1).
    pub fn need(&self) -> f64 {
        larger_exact(
            larger_exact(
                self.points[0].beyond,
                self.points[1].beyond,
                "lengths beyond the vertex, the larger of which the sheet needs; a tie changes nothing",
            ),
            0.0,
            "a length beyond the vertex, none before it; a tie changes nothing",
        )
    }
}

/// The way of one side of a cap from the vertex where the chain ends: the cap point, the faces beyond the edges walked
/// from the vertex outwards, and the joints between them.
///
/// Invariant: `faces` holds at least one face and no face twice, the first beyond the edge of the support at the
/// vertex; `joints` holds one joint fewer, the one between `faces[j]` and `faces[j + 1]` an edge of both. `exit` is
/// an edge of the last face at a vertex of it, exactly where the cap point lies [`CapPointOn::Over`]. Established by
/// [`side_way`].
#[derive(Clone, Debug)]
pub(super) struct SideWay {
    /// The cap point.
    pub point: CapPoint,
    /// The faces beyond the edges walked, from the vertex outwards.
    pub faces: Vec<FaceId>,
    /// The joints between consecutive faces.
    pub joints: Vec<CapJoint>,
    /// Where the support is narrower than the ball: the edge between the last face of the way and the face beyond the
    /// edge of the support the contact curve leaves over, at their common vertex. The band reaches over that edge of
    /// the support, the face beyond cuts it, and the cap leaves the last face where this edge pierces the band; from
    /// there it runs on outside the body to the cap point, a free rim.
    pub exit: Option<CapJoint>,
}

/// The cap of the end `k` (0 at t0, 1 at t1) of the blended `edge` at its vertex, where its chain ends: the cap points
/// and the way over the faces between them ([`CapEnd`]); none where the cap is not built (see the module).
///
/// Per side the walk along the loop of the support from the vertex, away from the blended edge: on each edge x lifted
/// by the offset of the support of its side (to the side of the centre of the ball), from the vertex it is entered at
/// to its far end, the first place at the offset of the other support from it ([`LiftedCurve::first_reaching`]) is the
/// centre of the ball there, and the point of x the cap point. Where x has none and the lifted curve comes nearer to
/// the offset of the other support at its far end than where it was entered, by more than the tolerance of x, the
/// walk goes on to the next edge of the loop; where it keeps its distance along x (a support narrower than the ball)
/// the cap point lies on the continuation of the edge walked before x beyond its far vertex, outside the support, and
/// the way leaves its last face there ([`SideWay::exit`]); otherwise there is no cap point on this way. A place
/// within the tolerances of a vertex of x is a cap point at that vertex, the vertex itself, and the way ends at the
/// face beyond the edge walked up to that vertex; none where that vertex is the one where the chain ends (the contact
/// curve meets the edge there: the blend runs out). Around the vertex the way goes from the face beyond the edge of
/// the left support there over the faces around the vertex to that beyond the edge of the right one.
///
/// # Preconditions
/// The end of the edge is an open end of its chain at a vertex; `blend` is the blend of the edge with `section`, of
/// the convexity `convex`.
///
/// # Cost
/// Per side a walk along the edges of the loop up to the cap point ([`LiftedCurve::first_reaching`] and two misses per
/// edge), and the walk around the vertex, O(edges at the vertex · their loops).
pub(super) fn cap_points(
    world: &World,
    edge: EdgeId,
    k: usize,
    (blend, section, convex): (&EdgeBlended, &BlendSection, bool),
    along: &Continuations,
) -> Option<CapEnd> {
    let e = world.edge(edge);
    let v = if k == 0 { e.start() } else { e.end() }?.id();
    let ball = (blend, section.constant_offsets()?, convex);
    let [left, right] = [
        side_way(world, edge, k, ball, along, 0)?,
        side_way(world, edge, k, ball, along, 1)?,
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
    let distinct = faces.iter().enumerate().all(|(j, f)| !faces[..j].contains(f));
    distinct.then_some(CapEnd {
        faces,
        joints,
        exits: [left.exit, right.exit],
        points: [left.point, right.point],
    })
}

/// The way of the side `side` of the cap of the end `k` (0 at t0, 1 at t1) of the blended `edge` (blended by `blend`
/// with the constant `offsets`, of the convexity `convex`): the walk along the loop of the support of that side from
/// the vertex, away from the edge, up to its cap point, with the faces beyond the edges walked and the joints between
/// them ([`cap_points`]). None where that side has no cap point there.
///
/// # Preconditions
/// The end of the edge is an open end of its chain at a vertex.
///
/// # Cost
/// A walk along the edges of the loop up to the cap point ([`LiftedCurve::first_reaching`] and two misses per edge).
pub(super) fn side_way<'a>(
    world: &'a World,
    edge: EdgeId,
    k: usize,
    (blend, offsets, convex): (&EdgeBlended, [f64; 2], bool),
    along: &Continuations,
    side: usize,
) -> Option<SideWay> {
    let e = world.edge(edge);
    let v = if k == 0 { e.start() } else { e.end() }?.id();
    let (_, into) = e.leaving(v);
    let outwards = (-into).normalized()?;
    let origin = world.vertex(v).point();
    let support = world.face(blend.faces[side]);
    let other = world.face(blend.faces[1 - side]);
    let lift = centre_side(support.facing(), convex).sign() * offsets[side];
    let distance = centre_side(other.facing(), convex).sign() * offsets[1 - side];
    let near = world.lane(blend.lanes[1 - side]).pcurve().eval(e.leaving(v).0);
    let lane = world.lane(blend.lanes[side]);
    let forwards = lane.end_vertex().is_some_and(|w| w.id() == v);
    let step = |l: LaneRef<'a>| if forwards { l.next() } else { l.previous() };
    let mut x = step(lane);
    let mut at = v;
    // The edge walked before x, from which the walk entered x at `at`.
    let mut previous: Option<LaneRef<'a>> = None;
    let mut faces: Vec<FaceId> = Vec::new();
    let mut joints: Vec<CapJoint> = Vec::new();
    for _ in 0..lane.r#loop().lanes().count() {
        let x_edge = x.edge();
        if x_edge.id() == edge || x_edge.is_smooth() || beyond_on_a_support(world, &blend.faces, x) {
            return None;
        }
        let beyond = x.partner()?.face().id();
        if let Some(&last) = faces.last()
            && last != beyond
        {
            joints.push(CapJoint {
                edge: joint_between(world, at, last, beyond)?,
                vertex: at,
            });
        }
        if faces.last() != Some(&beyond) {
            if faces.contains(&beyond) {
                return None;
            }
            faces.push(beyond);
        }
        let (from, _) = x_edge.leaving(at);
        let to = if same_end(from, x_edge.t0()) {
            x_edge.t1()
        } else {
            x_edge.t0()
        };
        let tol = floored_tolerance(x_edge.tolerance());
        let lifted = LiftedCurve {
            carrier: Carrier {
                surface: support.surface(),
                pcurve: x.pcurve().clone(),
            },
            lift,
        };
        let side_at = AtDistance {
            surface: other.surface(),
            distance,
            near,
        };
        if let Some(found) = lifted.first_reaching(side_at, (from, to), tol).ok()? {
            let position = x_edge.curve().eval(found.t);
            // A cap point at a vertex of its edge is that vertex. At the vertex the walk entered the edge by, it is
            // the end of the edge walked before, and the face beyond this one is not on the way.
            let at_vertex = x_edge
                .vertices()
                .find(|w| compare_with_tolerance(position.dist(w.point()), w.tolerance(), tol) != Comparison::Greater);
            let (position, tol, on) = match at_vertex {
                Some(w) if w.id() == v => return None,
                Some(w) => {
                    if w.id() == at && joints.last().is_some_and(|j| j.vertex == at) {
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
                point: CapPoint {
                    position,
                    tol,
                    on,
                    beyond: (found.position - origin).dot(outwards),
                },
                faces,
                joints,
                exit: None,
            });
        }
        // The ball comes nearer to the other support along the edge without reaching it: the cap point lies
        // farther along the loop.
        let (entered, left) = (lifted.miss(side_at, from).ok()?, lifted.miss(side_at, to).ok()?);
        let same_side = match (classify(entered, tol), classify(left, tol)) {
            (Comparison::Less, Comparison::Less) | (Comparison::Greater, Comparison::Greater) => true,
            (Comparison::Less | Comparison::Within | Comparison::Greater, _) => false,
        };
        let nearer = compare_with_tolerance(left.abs(), entered.abs(), tol);
        match (same_side, nearer) {
            (true, Comparison::Less) => {}
            // From the vertex the ball moves away from the other support along the edge: the cap point lies
            // behind the vertex, on the continuation of the edge inside the support.
            (true, Comparison::Greater) if at == v => {
                let ball = (lifted.lift, side_at);
                return behind_the_vertex((x, support), ball, along, (v, origin, outwards)).map(|point| SideWay {
                    point,
                    faces,
                    joints,
                    exit: None,
                });
            }
            // The ball keeps its distance from the other support along the edge: the support ends at it while the
            // contact curve lies beyond it, and the face beyond the edge cuts the band. The way ends at the face of
            // the edge walked before, which the cap leaves where the edge between that face and the one beyond pierces
            // the band; the cap point lies beyond, on the continuation of the edge walked before.
            (true, Comparison::Within) if at != v => {
                let walked = previous?;
                let exit = joints.pop().filter(|j| j.vertex == at)?;
                faces.pop();
                let ball = (lifted.lift, side_at);
                let reach = larger_exact(
                    offsets[0].abs(),
                    offsets[1].abs(),
                    "the offsets of both supports, the larger of which the ball reaches; a tie changes nothing",
                );
                let point = beyond_the_far_vertex((walked, support), ball, along, (at, origin, outwards), reach)?;
                return Some(SideWay {
                    point,
                    faces,
                    joints,
                    exit: Some(exit),
                });
            }
            (true, Comparison::Within | Comparison::Greater) | (false, _) => return None,
        }
        at = if forwards { x.end_vertex() } else { x.start_vertex() }?.id();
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

    /// The first place of the continuation from its vertex up to `to`, lifted by `lift` off the support, at the
    /// distance of `side_at` ([`LiftedCurve::first_reaching`]).
    ///
    /// # Cost
    /// A walk along the continuation.
    fn first_reaching(
        &self,
        support: FaceRef<'_>,
        (lift, side_at): (f64, AtDistance<'_>),
        to: f64,
    ) -> Option<LiftedPoint> {
        let lifted = LiftedCurve {
            carrier: Carrier {
                surface: support.surface(),
                pcurve: self.pcurve.clone(),
            },
            lift,
        };
        lifted.first_reaching(side_at, (self.from, to), self.tol).ok()?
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

/// The cap point of the edge of `lane` (of `support`, entered at the vertex where the chain ends) on its continuation
/// behind that vertex: the first place of the continuation (`beyond_vertex`, as far as the box of the support reaches
/// from the vertex) lifted by `lift` at the distance of `side_at`, before the continuation crosses the boundary of the
/// support again ([`LiftedCurve::first_reaching`]). `(v, origin, outwards)` is the vertex, its point and the direction
/// of the chain out of it, from which the place of the ball is measured. None where the edge has no continuation
/// there, the continuation leaves the support at the vertex, or the ball does not reach the other support inside it.
///
/// # Cost
/// The continuation of the edge, its curve on the support, its crossings with the boundary of the support, and a walk
/// along it ([`LiftedCurve::first_reaching`]).
fn behind_the_vertex(
    (lane, support): (LaneRef<'_>, FaceRef<'_>),
    ball: (f64, AtDistance<'_>),
    along: &Continuations,
    (v, origin, outwards): (VertexId, Vec3, Vec3),
) -> Option<CapPoint> {
    let continuation = Continuation::of((lane, support), v, box_reach(support, origin), along)?;
    let Continuation {
        ref curve,
        ref pcurve,
        from,
        far,
        at_start,
        tol,
        ..
    } = continuation;
    // The walk ends where the continuation leaves the support again, off the vertex.
    let lo_hi = if at_start { (far, from) } else { (from, far) };
    let crossings = support.crossings(curve, pcurve, lo_hi.0, lo_hi.1, tol).ok()?;
    let to = crossings
        .iter()
        .flat_map(|c| [c.t0, c.t1])
        .filter(|&t| !curve.eval(t).coincides(origin, tol + tol))
        .fold(far, |to, t| {
            if at_start {
                larger_exact(to, t, "the nearest crossing behind the vertex")
            } else {
                smaller_exact(to, t, "the nearest crossing behind the vertex")
            }
        });
    let found = continuation.first_reaching(support, ball, to)?;
    // The continuation runs inside the support from the vertex to the point, which lies inside it as well: a point on
    // its boundary is where the way of the cap goes on over the face beyond.
    let inside = [(from + found.t) / 2.0, found.t]
        .iter()
        .all(|&t| match support.classify(pcurve.eval(t)) {
            Containment::Inside => true,
            Containment::Outside | Containment::Boundary(..) => false,
        });
    if !inside {
        return None;
    }
    Some(CapPoint {
        position: curve.eval(found.t),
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
        beyond: (found.position - origin).dot(outwards),
    })
}

/// The cap point of a side whose support is narrower than the ball: on the continuation of the edge of `lane` (of
/// `support`, the edge walked last) beyond its far vertex `w`, the first place lifted by `lift` at the distance of
/// `side_at`, outside the support ([`LiftedCurve::first_reaching`]). The continuation reaches as far as the box of the
/// support from `w` and the larger offset `reach` of the ball beyond; `(origin, outwards)` is the point of the vertex
/// where the chain ends and the direction of the chain out of it, from which the place of the ball is measured. None
/// where the edge has no continuation there or the ball does not reach the other support on it outside the support.
///
/// # Cost
/// The continuation of the edge, its curve on the support, and a walk along it ([`LiftedCurve::first_reaching`]).
fn beyond_the_far_vertex(
    (lane, support): (LaneRef<'_>, FaceRef<'_>),
    ball: (f64, AtDistance<'_>),
    along: &Continuations,
    (w, origin, outwards): (VertexId, Vec3, Vec3),
    reach: f64,
) -> Option<CapPoint> {
    let at = lane.edge().vertices().find(|x| x.id() == w)?.point();
    let continuation = Continuation::of((lane, support), w, box_reach(support, at) + reach, along)?;
    let found = continuation.first_reaching(support, ball, continuation.far)?;
    match support.classify(continuation.pcurve.eval(found.t)) {
        Containment::Outside => {}
        Containment::Inside | Containment::Boundary(..) => return None,
    }
    Some(CapPoint {
        position: continuation.curve.eval(found.t),
        tol: continuation.tol,
        on: CapPointOn::Over(lane.edge().id()),
        beyond: (found.position - origin).dot(outwards),
    })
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

/// The edge at the vertex `w` between the faces `f` and `g`; none where no edge or more than one there has both.
///
/// # Cost
/// O(edges at the vertex · their lanes).
fn joint_between(world: &World, w: VertexId, f: FaceId, g: FaceId) -> Option<EdgeId> {
    let mut shared = world.vertex(w).edges().filter(|e| {
        let faces: Vec<FaceId> = e.faces().map(|x| x.id()).collect();
        faces.len() == 2 && faces.contains(&f) && faces.contains(&g)
    });
    let edge = shared.next()?.id();
    shared.next().is_none().then_some(edge)
}

/// Whether `t` is the end `end` of the range of an edge: the parameter of an edge at its vertex, read from the edge.
fn same_end(t: f64, end: f64) -> bool {
    pm_numerics::equal_exact(&t, &end, "the parameter of an edge at its vertex, read from the edge")
}

/// The joints of a cap on the blend surface `surface` of the blended `edge`, sought in `region` of its parameters: per
/// joint the place where its edge pierces the blend, the first from the vertex of the joint. None where a joint has
/// no such place inside its edge, or the edge pierces the blend there only touching it or lies on it somewhere.
///
/// # Errors
/// [`BlendError::IntersectionFailed`] where an intersection fails.
///
/// # Cost
/// Per joint one intersection of a curve with the blend surface.
fn joint_points(
    world: &World,
    (edge, surface, region): (EdgeId, &Surface, Box2),
    joints: &[CapJoint],
) -> Result<Option<Vec<CapJointPoint>>, BlendError> {
    let mut out: Vec<CapJointPoint> = Vec::with_capacity(joints.len());
    for joint in joints {
        let g = world.edge(joint.edge);
        let tol = floored_tolerance(g.tolerance());
        let x = g
            .curve()
            .intersect_surface(surface, g.t0(), g.t1(), region, tol)
            .map_err(|why| BlendError::IntersectionFailed(BlendCell::Blend(edge), SewPartner::Edge(g.id()), why))?;
        let from_start = g.start().is_some_and(|w| w.id() == joint.vertex);
        let first = if from_start { x.points.first() } else { x.points.last() };
        let Some(point) = first.filter(|p| p.contact == Contact::Transversal) else {
            return Ok(None);
        };
        let inside = g
            .vertices()
            .all(|w| compare_with_tolerance(point.position.dist(w.point()), w.tolerance(), tol) == Comparison::Greater);
        if !inside || !x.sections.is_empty() {
            return Ok(None);
        }
        out.push(CapJointPoint {
            position: point.position,
            tol,
            on_edge: Some((g.id(), point.t)),
        });
    }
    Ok(Some(out))
}

/// A cap edge on one face of the way, with the parameter of its branch at each exit there, before its right end and
/// after its left one ([`face_segment`]).
type FaceCut = (CapSegment, [Option<f64>; 2]);

/// The cap edges of a way in its order, with the joints between them ([`way_segments`]).
type WaySegments = (Vec<CapSegment>, Vec<CapJointPoint>);

/// The cap edge on the face `face_id` of the blend surface `surface` of the blended `edge` (a band `band` in its
/// parameters, of the width `width`) between the two points `a` and `b` of the way (each with its tolerance): the
/// branch of the blend surface and the surface of the face between them
/// ([`GeometricAlgorithmsSurface::intersect_through`], in the range about the chord), running from a to b where it is
/// `forward`; with the parameter of the branch at each of the `exits` (before b, after a), where it leaves the face for
/// a cap point outside the support, and beyond which it runs outside the body. None where no branch runs between them,
/// the branch crosses the boundary of the face anywhere but at them and at the exits, misses an exit, or runs along
/// the boundary. A branch inside the face shrinks it, one beside it lets it grow.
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
    let Some((index, forward)) = super::trace::branch_between(&x) else {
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
    let at_a_stop = |t: f64| {
        [(a, a_tol), (b, b_tol)]
            .into_iter()
            .chain(exits.into_iter().flatten())
            .any(|q| at(t, q))
    };
    let inner = crossings.iter().any(|c| !at_a_stop(c.t0) || !at_a_stop(c.t1));
    let mut left: [Option<f64>; 2] = [None, None];
    for (n, exit) in exits.iter().enumerate() {
        if let Some(q) = *exit {
            let Some(c) = crossings.iter().find(|c| at(c.t0, q)) else {
                return Ok(None);
            };
            left[n] = Some(c.t0);
        }
    }
    let middle = branch.pcurve_b.eval((branch.t0 + branch.t1) / 2.0);
    let on_boundary = match face.classify(middle) {
        Containment::Inside | Containment::Outside => false,
        Containment::Boundary(..) => true,
    };
    if inner || on_boundary {
        return Ok(None);
    }
    let segment = CapSegment {
        against: CapAgainst::Face(face_id),
        curve: branch.curve.clone(),
        t0: branch.t0,
        t1: branch.t1,
        forward,
        on_blend: branch.pcurve_a.clone(),
        on_face: branch.pcurve_b.clone(),
        tol: larger_tolerance(tol, branch.tolerance()),
    };
    Ok(Some((segment, left)))
}

/// The cap edges of the way over `faces` between the points `stops` (each with its tolerance, one more than the faces),
/// in the order of the way, with the joints `joints` between them; where a side leaves its face at the end of the way
/// for a cap point outside the support (`exits`, left and right), the cap edge on that face ends at the exit, and the
/// part of the cut beyond it, outside the body, is a free rim of the cap ([`CapAgainst::Beyond`]) with the exit as a
/// joint before it. None where a face has no cap edge ([`face_segment`]).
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
    let mut segments: Vec<CapSegment> = Vec::with_capacity(faces.len() + 2);
    for (j, &face) in faces.iter().enumerate() {
        let here = [
            exits[0].as_ref().filter(|_| j == 0).map(|p| (p.position, p.tol)),
            exits[1].as_ref().filter(|_| j == last).map(|p| (p.position, p.tol)),
        ];
        let Some((segment, at_exits)) = face_segment(world, ball, face, [stops[j], stops[j + 1]], here)? else {
            return Ok(None);
        };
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
        cut(inner[0], inner[1], CapAgainst::Face(face));
        if let Some(t) = at_exits[1] {
            cut(t, end, beyond);
        }
    }
    let mut out_joints: Vec<CapJointPoint> = Vec::with_capacity(joints.len() + 2);
    out_joints.extend(exits[0]);
    out_joints.extend(joints);
    out_joints.extend(exits[1]);
    Ok(Some((segments, out_joints)))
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
    /// A face of the body.
    Face(FaceId),
    /// The blend of another piece of the round whose chain ends at the same vertex, by its index among the traced
    /// pieces: the cap edge is the mitre of both blends, a cap edge of both pieces.
    Piece(usize),
    /// The surface of a face of the way beyond its boundary, outside the body: the cut runs on from where it leaves
    /// the face to a cap point outside the support ([`CapPointOn::Over`]), a free rim of the cap.
    Beyond(FaceId),
}

/// One edge of a cap: the cut of the blend with one face of its way or with the blend of another piece, from one point
/// of the way to the next.
///
/// Invariant: `curve` over [`t0`, `t1`] runs on the blend surface of its piece (`on_blend`) and on the surface of
/// what it is cut with (`on_face`) within `tol`, from the left end to the right one of its stretch of the way where
/// `forward`, the other way otherwise. Established by [`PieceCap::traced`] and [`PieceCap::mitred`].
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
    pub on_face: PCurve,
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

/// A joint of a traced cap: where the way crosses the edge between two of its faces, or, at a mitre, the contact curve
/// of the other blend between its band and its other support.
///
/// Invariant: `position` is the point of the edge at its parameter in `on_edge`, inside the edge, on the blend
/// surface within `tol`; at a mitre a point of that contact curve on the blend surface within `tol`.
#[derive(Clone, Copy, Debug)]
pub(super) struct CapJointPoint {
    /// The point.
    pub position: Vec3,
    /// Its tolerance: that of the edge or the contact curve and of the intersection, at least the linear resolution.
    pub tol: f64,
    /// The edge and the parameter of the point on it; none at a mitre.
    pub on_edge: Option<(EdgeId, f64)>,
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
    /// The largest tolerance of the cap edges.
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
}

impl PieceCap {
    /// The cap edges of `end` on the blend surface `surface` of a piece (whose place along the edge maps by `place`, a
    /// band `band` in its parameters, of the width `width`, with the left contact curve `left_contact` in the place
    /// along the edge), traced from the left cap point over the joints to the right one: per face of the way the
    /// branch of the blend surface and the surface of that face between its two points
    /// ([`GeometricAlgorithmsSurface::intersect_through`]); each joint the place where its edge pierces the blend, the
    /// first from the vertex of the joint. With the place along the edge of both cap points and the farthest place of
    /// the cap outwards, the end `k` of the piece (0 at its start, 1 at its end). None where a joint has no such place
    /// inside its edge, no branch runs between the two points of a face or the branch crosses the boundary of the
    /// face between them or runs along it, or where the cap runs along the contact curve at the left cap point. A
    /// branch inside the face shrinks it, one beside it lets it grow.
    ///
    /// # Errors
    /// [`BlendError::IntersectionFailed`] where an intersection or the crossings with the boundary of a face fail.
    ///
    /// # Cost
    /// Per joint one intersection of a curve with the blend surface; per face the tracing of one branch between two
    /// points and its crossings with the boundary of the face; [`CAP_SAMPLES`] places on the blend per face.
    pub fn traced(
        world: &World,
        (edge, surface, band, width): (EdgeId, &Surface, Box2, f64),
        (place, left_contact): (impl Fn(Vec2) -> f64, &Curve),
        end: &CapEnd,
        k: usize,
    ) -> Result<Option<PieceCap>, BlendError> {
        let [left, right] = &end.points;
        let region = surface.grown_range(band, width);
        let Some(joints) = joint_points(world, (edge, surface, region), &end.joints)? else {
            return Ok(None);
        };
        let mut exits: [Option<CapJointPoint>; 2] = [None, None];
        for (n, exit) in end.exits.iter().enumerate() {
            if let Some(exit) = exit {
                let Some(mut found) = joint_points(world, (edge, surface, region), &[*exit])? else {
                    return Ok(None);
                };
                exits[n] = found.pop();
            }
        }
        let stops: Vec<(Vec3, f64)> = std::iter::once((left.position, left.tol))
            .chain(joints.iter().map(|j| (j.position, j.tol)))
            .chain(std::iter::once((right.position, right.tol)))
            .collect();
        let Some((segments, joints)) =
            way_segments(world, (edge, surface, band, width), (&end.faces, &stops), joints, exits)?
        else {
            return Ok(None);
        };
        let ball = (surface, width);
        Ok(PieceCap::assembled(
            (segments, joints),
            end.points.clone(),
            ball,
            (place, left_contact),
            k,
        ))
    }

    /// The cap of the end `k` (0 at the start of its range, 1 at its end) of a piece from its cap edges from left to
    /// right with the joints between them, and its cap points: the places along the edge of both cap points (by
    /// `place`), the farthest place of the cap outwards and the innermost, and the side of the cap edges away from the
    /// piece, which the left contact curve `left_contact` tells at the left cap point, where it runs along the edge
    /// into the piece. None where the cap runs along that contact curve there, on the blend surface `surface` of the
    /// piece of the width `width`.
    ///
    /// # Preconditions
    /// `segments` holds one cap edge more than `joints`, in the order of the way, each on `surface`.
    ///
    /// # Cost
    /// [`CAP_SAMPLES`] places on the blend per cap edge.
    fn assembled(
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
        let tol = segments.iter().fold(points[0].tol, |t, s| larger_tolerance(t, s.tol));
        let along = first.along(t)?;
        let normal = surface.normal(uv.x, uv.y).normalized()?;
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
        })
    }

    /// The caps of the two pieces `ends` whose chains end at the vertex `v` with the meeting of their contact curves
    /// on their common support at `meeting` (X, with its tolerance, B6): the mitre of both blends runs from X as the
    /// cut of their surfaces up to where it reaches the rim of one band, Y, the place where the contact curve of the
    /// other side of that blend, on its support, meets the band of the other; the band it leaves is that of the
    /// smaller blend p. The cap
    /// of p is the mitre alone, its contact curves end at X and Y. The cap of the larger blend q is the mitre and, from
    /// Y over the faces of the way of its other side (the first the other support of p, [`side_way`]), the cuts with
    /// them up to its cap point there. Where Y lies on the rim of both bands, within their tolerances (equal blends
    /// that meet symmetrically), it is the cap point of the other side of both, and both caps are the mitre alone.
    ///
    /// None where the contact curves meet the other band nowhere or more than once, none meets it inside but both
    /// meet it on its rim at different places, the first face of the way of q is not the other support of p, the
    /// mitre has no branch from X to Y, or a cut or the cap of one of them fails as at an end of a chain
    /// ([`PieceCap::traced`]).
    ///
    /// # Preconditions
    /// Both pieces have contact curves on both sides; X lies on the contact curves of both on their common support.
    ///
    /// # Errors
    /// [`BlendError::IntersectionFailed`] where an intersection fails.
    ///
    /// # Cost
    /// Per piece one intersection of a contact curve with the other blend; the tracing of the mitre between two points
    /// and of one cut per face of the way of q ([`PieceCap::traced`]).
    pub fn mitred(
        world: &World,
        ends: [MitreEnd<'_>; 2],
        meeting: (Vec3, f64),
        v: VertexId,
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
        // (true), or on its rim on the other side of q (false). Beyond its support the contact curve is no rim of the
        // band of p.
        let meets_band = |p: &MitreEnd<'_>, q: &MitreEnd<'_>| -> Result<Vec<(Vec3, f64, bool)>, BlendError> {
            let outer = 1 - p.common;
            let contact = p.piece.contact(outer);
            let support = world.face(p.piece.supports[outer]);
            let (lo, hi) = p.piece.side_range(outer);
            let tol = floored_tolerance(contact.tolerance());
            let x = contact
                .curve
                .intersect_surface(&q.piece.blended.surface, lo, hi, q.piece.band(), tol)
                .map_err(fail(p, q))?;
            let on_support = |t: f64| match support.try_classify(contact.on_support.eval(t)) {
                Some(Containment::Inside | Containment::Boundary(..)) => true,
                Some(Containment::Outside) | None => false,
            };
            Ok(x.points
                .iter()
                .filter(|h| on_support(h.t))
                .filter_map(|h| match q.piece.locate(h.uv, h.position, tol) {
                    PiecePlace::Inside => Some((h.position, tol, true)),
                    PiecePlace::OnRim(PieceRim::Contact(side)) if side != q.common => Some((h.position, tol, false)),
                    PiecePlace::OnRim(_) | PiecePlace::Outside => None,
                })
                .collect())
        };
        let [a, b] = &ends;
        let found = [meets_band(a, b)?, meets_band(b, a)?];
        let inside: Vec<(usize, Vec3, f64)> = (0..2)
            .flat_map(|p| found[p].iter().filter(|h| h.2).map(move |h| (p, h.0, h.1)))
            .collect();
        // The smaller blend, none where Y lies on the rim of both bands.
        let (smaller, (y, y_tol)) = match (inside.as_slice(), found[0].as_slice(), found[1].as_slice()) {
            ([(p, y, tol)], _, _) => (Some(*p), (*y, *tol)),
            ([], [(y, ty, _)], [(z, tz, _)]) if y.coincides(*z, ty + tz) => (None, (*y, larger_tolerance(*ty, *tz))),
            _ => return Ok(None),
        };
        let (x, x_tol) = meeting;
        let tol = larger_tolerance(x_tol, y_tol);
        let (sa, sb) = (&a.piece.blended.surface, &b.piece.blended.surface);
        let search = SearchRegion {
            uv_a: about_chord(sa, a.piece.band(), [x, y]),
            uv_b: about_chord(sb, b.piece.band(), [x, y]),
            space: Box3::from_points([x, y]).expanded(x.dist(y)),
        };
        // Where both blends touch the common support at X (rounds, not chamfers), they touch each other there: X is the
        // singular point of their cut. Their normals there tell it.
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
        let cut = sa.intersect_through(sb, &search, &hints, tol).map_err(fail(a, b))?;
        let Some((index, from_x)) = super::trace::branch_between(&cut) else {
            return Ok(None);
        };
        let branch = &cut.branches[index];
        let mitre_tol = larger_tolerance(tol, branch.tolerance());
        let mut caps: Vec<PieceCap> = Vec::with_capacity(2);
        for (n, p) in ends.iter().enumerate() {
            let q = &ends[1 - n];
            let e = world.edge(p.piece.edge);
            let outwards = (-e.leaving(v).1).normalized();
            let origin = world.vertex(v).point();
            let beyond = |at: Vec3| outwards.map_or(0.0, |d| (at - origin).dot(d));
            let on_mitre = |position: Vec3, tol: f64| CapPoint {
                position,
                tol,
                on: CapPointOn::Mitre,
                beyond: beyond(position),
            };
            // The way from X to the cap point of the other side, each segment running that way where `forward`.
            let [on_p, on_q] = if n == 0 {
                [&branch.pcurve_a, &branch.pcurve_b]
            } else {
                [&branch.pcurve_b, &branch.pcurve_a]
            };
            let mut segments = vec![CapSegment {
                against: CapAgainst::Piece(q.index),
                curve: branch.curve.clone(),
                t0: branch.t0,
                t1: branch.t1,
                forward: from_x,
                on_blend: on_p.clone(),
                on_face: on_q.clone(),
                tol: mitre_tol,
            }];
            let mut joints: Vec<CapJointPoint> = Vec::new();
            let surface = &p.piece.blended.surface;
            let (band, width) = (p.piece.band(), p.piece.width);
            let outer = match smaller {
                Some(s) if s == n => on_mitre(y, y_tol),
                // Y on the rim of both: the cap point of the other side, where the walk along that side found it.
                None if p.outer.point.position.coincides(y, p.outer.point.tol + y_tol) => p.outer.point.clone(),
                None => return Ok(None),
                Some(_) => {
                    if p.outer.faces.first() != Some(&q.piece.supports[1 - q.common]) {
                        return Ok(None);
                    }
                    let region = surface.grown_range(band, width);
                    let Some(walked) = joint_points(world, (p.piece.edge, surface, region), &p.outer.joints)? else {
                        return Ok(None);
                    };
                    let exit = match &p.outer.exit {
                        Some(exit) => {
                            let Some(mut found) = joint_points(world, (p.piece.edge, surface, region), &[*exit])?
                            else {
                                return Ok(None);
                            };
                            found.pop()
                        }
                        None => None,
                    };
                    let point = &p.outer.point;
                    let stops: Vec<(Vec3, f64)> = std::iter::once((y, y_tol))
                        .chain(walked.iter().map(|j| (j.position, j.tol)))
                        .chain(std::iter::once((point.position, point.tol)))
                        .collect();
                    let Some((walked_segments, walked_joints)) = way_segments(
                        world,
                        (p.piece.edge, surface, band, width),
                        (&p.outer.faces, &stops),
                        walked,
                        [None, exit],
                    )?
                    else {
                        return Ok(None);
                    };
                    joints.push(CapJointPoint {
                        position: y,
                        tol: y_tol,
                        on_edge: None,
                    });
                    joints.extend(walked_joints);
                    segments.extend(walked_segments);
                    point.clone()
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
    use std::sync::Arc;

    use pm_geometry::{BlendSection, CurveEval, Law, SurfaceEval};
    use pm_numerics::{Vec3, sqrt};
    use pm_topology::{BodyId, EdgeId, World};

    use super::super::trace::{
        Continuations, PieceEnd, PiecePlace, Traced, TracedPiece, Tracing, blend_of_edge, trace,
    };
    use super::cap_points;
    use crate::BlendChainSpec;
    use crate::blend::BlendOptions;
    use crate::blend::definition::chains_of_whole_edges as chains;
    use crate::boolean_tests::{block, prism};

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
        let spec = BlendChainSpec {
            edges: vec![edge],
            section: Arc::new(BlendSection::Circular(Law::Constant(RADIUS))),
            skip_unblendable: false,
        };
        let options = BlendOptions::default();
        let found = chains(world, body, &[spec], |_| options.propagate).expect("the edge can be rounded");
        match trace(world, &found, &[], &options, &Continuations::new()).expect("phase B succeeds") {
            Tracing::Traced(traced) => *traced,
            Tracing::Overlap(..) => panic!("one round overlaps nothing"),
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
            section: Arc::new(BlendSection::Circular(Law::Constant(r))),
            skip_unblendable: false,
        };
        let options = BlendOptions::default();
        let found = chains(&world, body, &[spec(a, ra), spec(b, rb)], |_| false).expect("the edges can be rounded");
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
                section: Arc::new(BlendSection::Circular(Law::Constant(RADIUS))),
                skip_unblendable: false,
            }],
            |_| false,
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
        assert!(cap.need() < NEAR);
        // One face caps the round, the end face x = 10.
        assert_eq!(cap.faces.len(), 1);
        assert!(cap.joints.is_empty());
        assert!(!blend.faces.contains(&cap.faces[0]));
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
                section: Arc::new(BlendSection::Circular(Law::Constant(radius))),
                skip_unblendable: false,
            }],
            |_| false,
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
        // The top front edge of a lid 10 by 10 by 5 rounded with r = 6: the ball touches the front only below its
        // bottom, at z = -1, and the bottom face cuts the band. At the end face x = 10 the cap point of the front lies
        // on the continuation of its end edge below the lid, (10, 0, -1); the cap edge leaves the end face where its
        // bottom edge pierces the band, at y = 6 - sqrt(35) on the circle (y - 6)^2 + (z + 1)^2 = 36, and runs on
        // outside the body down to the cap point, a free rim.
        let mut world = World::new();
        let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(10.0, 10.0, 5.0));
        let edge = edge_between(&world, body, Vec3::new(0.0, 0.0, 5.0), Vec3::new(10.0, 0.0, 5.0));
        let found = chains(
            &world,
            body,
            &[BlendChainSpec {
                edges: vec![edge],
                section: Arc::new(BlendSection::Circular(Law::Constant(6.0))),
                skip_unblendable: false,
            }],
            |_| false,
        )
        .expect("the edge can be rounded");
        let Tracing::Traced(traced) =
            trace(&world, &found, &[], &BlendOptions::default(), &Continuations::new()).expect("phase B succeeds")
        else {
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
