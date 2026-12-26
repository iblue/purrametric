//! The zone of a pipe cut as a sheet: the cells of the boundary of the set within the radius of the Edges, a tube
//! about every Edge and a part of a sphere about every Vertex where the Edges leave directions behind them all, joined
//! along the arcs where they meet and not trimmed against each other.
//!
//! The plan ([`ZonePlan::new`]) holds everything the cells need: per Edge its spine, its pieces and the surface of
//! each piece; per Vertex its normal circles and its sphere cell. It decides the folds and the joints once, before
//! anything is changed. A copy of the sheet is built from it per Body ([`ZonePlan::build`]), because the arrangement
//! splits the Edges of the sheet.
//!
//! **The tubes.** A piece of a tube is the circle of the radius in the normal plane at its start carried along the
//! spine of the Edge by a motion that keeps it in the normal plane: the frame by the normal of the plane of a planar
//! spine, by the axis of a helix or across the chord of a straight one, defined over the whole Edge; otherwise the
//! frame that does not turn about the tangent, which has a reference only over a piece whose tangents lie in a narrow
//! cone, so that such a spine is halved into pieces. The next piece starts with the circle the last one carried to its
//! end, so that the two share it as one ring Edge. A closed tube (about a ring Edge, or a closed Edge whose ends join
//! tangentially at its Vertex) is one Face without loops where its surface closes over the range, otherwise its
//! pieces in a ring. A tube is refused where it folds.
//!
//! **The joints.** At a Vertex the ends of the Edges each have their normal circle. The sphere cell is the spherical
//! polygon of the directions u with u · tᵢ ≤ 0 for the directions tᵢ in which the ends leave the Vertex; its corners
//! are the points ±(tᵢ × tⱼ) that lie in every half-space, its sides the arcs of the circles between them that lie
//! behind every end. Each circle with a side is split at its two corners; every other circle stays whole and bounds
//! only its tube.
//!
//! | Ends at a Vertex | Normal circles | Sphere cell |
//! |---|---|---|
//! | one | its circle, one ring Edge | the hemisphere behind it |
//! | two that join tangentially | one circle, shared by both tubes | none |
//! | two at a corner | a circle each, split at the poles ±(t₁ × t₂) | the lune between their halves |
//! | three or more, none tangent to another | a circle each, split at its corners where it bounds the cell | the polygon, or none where no direction lies behind all |
//! | a tangent pair among three or more | the pair one circle, every other end its own | none: the directions behind the pair form a plane |
//! | two that leave in the same direction, or one tangent to two | | [`PipeCutError::Cusp`]: a circle would bound three cells |

use std::cmp::Ordering;
use std::collections::BTreeMap;
use std::f64::consts::TAU;

use pm_errors::{Bug, BugKind};
use pm_face_algorithms::prelude::*;
use pm_geometric_algorithms::SweptAlong;
use pm_geometric_algorithms::prelude::*;
use pm_geometry::{
    CarriedCurve, Circle, Curve, CurveEval, Frame, JointKind, Line2, PCurve, PCurveEval, PlaneCrossing, Sphere,
    Surface, SurfaceEval, SweepMotion, Twist,
};
use pm_naming::{FIRST_NUMBER, Name, Token};
use pm_numerics::{
    Comparison, LINEAR_RESOLUTION, Vec3, atan2, classify, compare_exact, cos, floored_tolerance, larger_tolerance,
    parameter_resolution_at, same_parameter, sin,
};
use pm_topology::{BodyId, BodyKind, Direction, EdgeId, FaceId, Facing, LaneSpec, LoopSpec, VertexId, World};
use pm_trace::Module;

use super::{PipeCutError, PipeCutSource};
use crate::align::aligned;

/// The most halvings of the range of an Edge in no plane into pieces over which the frame that does not turn about the
/// tangent has a reference ([`SweepMotion::has_reference`]). A regular curve has such a cone over a short
/// enough range; 2¹² pieces carry an Edge whose tangent turns by up to that many right angles, a thousand turns, far
/// beyond any Edge of a part. An Edge that needs more is refused ([`PipeCutError::UnsupportedEdge`]).
const PIECE_HALVINGS: u32 = 12;

/// The end of an Edge at one of its Vertices.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
struct End {
    /// The index of the tube of the Edge in the plan.
    tube: usize,
    /// The end at the start of the range of the Edge (true) or at its end.
    start: bool,
}

/// A piece of a tube: the circle `profile` in the normal plane at `a` carried along the spine to `b`.
///
/// Invariant: `a` < `b`; `carried` is `profile` moved by the motion to `b`; the Face lies left of its lanes seen from
/// its normal (the surface normal turned by `facing`), which points away from the spine, when they run along the
/// profile at its start where `along_at_start`, and the other way at its end. Established by [`TubePlan::new`].
#[derive(Clone, Debug)]
struct Piece {
    a: f64,
    b: f64,
    profile: Circle,
    carried: Circle,
    swept: SweptAlong,
    facing: Facing,
    along_at_start: bool,
}

/// Where the circle at an end of a piece of a tube lies: a normal circle of a joint, or a ring of the tube itself.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum RingAt {
    /// The circle of this slot of this joint.
    Joint { joint: usize, slot: usize },
    /// The ring after this piece of the tube (for the last piece of a closed tube, before the first).
    Between(usize),
}

/// The tube of one Edge: its pieces in the order of the parameter of the Edge.
///
/// Invariant: at least one piece; consecutive pieces meet at the same parameter, the profile of the next the circle
/// the last carried; `between[k]` is the tolerance of the ring after piece k, one ring fewer than pieces for an open
/// tube, as many for a closed tube of several, none for a closed tube of one, whose Face has no loops; an open tube
/// has its `ends` once the joints are planned. Established by [`TubePlan::new`] and [`ZonePlan::new`].
#[derive(Clone, Debug)]
struct TubePlan {
    edge: EdgeId,
    pieces: Vec<Piece>,
    closed: bool,
    between: Vec<f64>,
    /// The rings at the start of the first piece and at the end of the last; empty for a closed tube.
    ends: Option<[RingAt; 2]>,
}

/// An arc of a normal circle between two corners of its joint, or the whole circle.
#[derive(Clone, Copy, Debug)]
struct Arc {
    t0: f64,
    t1: f64,
    /// The corners of the joint at its start and its end, none for the whole circle.
    corners: Option<[usize; 2]>,
}

/// A normal circle at a joint: the ends of the Edges whose tubes end on it, its arcs and its tolerance.
///
/// Invariant: the arcs cover [0, 2π] of `circle` in order; the circle lies in the normal plane of every end within
/// `tol`, its centre at the Vertex. Established by [`JointPlan::new`].
#[derive(Clone, Debug)]
struct Slot {
    ends: Vec<End>,
    circle: Circle,
    tol: f64,
    arcs: Vec<Arc>,
}

/// The sphere cell of a joint: the Sphere and its loop, per lane the slot and the arc of its Edge, its direction and
/// its curve on the Sphere.
#[derive(Clone, Debug)]
struct CellPlan {
    sphere: Sphere,
    lanes: Vec<(usize, usize, Direction, PCurve)>,
}

/// The joint at a Vertex of the Edges, by the table of the module.
///
/// Invariant: every end of an Edge at the Vertex lies in exactly one slot; the corners are those the arcs name.
/// Established by [`JointPlan::new`].
#[derive(Clone, Debug)]
struct JointPlan {
    vertex: VertexId,
    tol: f64,
    corners: Vec<Vec3>,
    slots: Vec<Slot>,
    cell: Option<CellPlan>,
}

/// The plan of the zone of a pipe cut, see the module.
///
/// Invariant: a tube per Edge in the order of the Edges and a joint per Vertex where an open tube ends; every end of
/// an open tube lies in exactly one slot of its joint. Established by [`ZonePlan::new`].
///
/// # Cost
/// Per piece of a tube a surface (shared for a sweep surface) and two circles; per joint its circles, the curves of
/// its sides and a Sphere.
#[derive(Clone, Debug)]
pub(super) struct ZonePlan {
    tubes: Vec<TubePlan>,
    joints: Vec<JointPlan>,
}

/// The sheet of the zone built in a World: its Body and the source of each of its Faces.
#[derive(Clone, Debug)]
pub(super) struct Zone {
    pub(super) body: BodyId,
    pub(super) sources: BTreeMap<FaceId, PipeCutSource>,
}

impl ZonePlan {
    /// The plan of the zone of radius `radius` about the Edges `edges` of `world`: the tubes, their folds and the
    /// joints.
    ///
    /// # Preconditions
    /// `edges` is not empty, sorted, each once, Edges of `world`; `radius` is finite and above 0.
    ///
    /// # Errors
    /// [`PipeCutError::UnsupportedEdge`] for an Edge whose spine or pieces cannot be found, or a side of a sphere cell
    /// whose curve on its Sphere cannot be fitted; [`PipeCutError::Folds`] for an Edge whose tube folds;
    /// [`PipeCutError::Cusp`] for a Vertex where a circle would bound three cells.
    ///
    /// # Cost
    /// Per Edge its spine, its pieces, per piece the proof that it does not fold and its surface; per Vertex its joint,
    /// pairwise over its ends.
    pub(super) fn new(world: &World, edges: &[EdgeId], radius: f64) -> Result<ZonePlan, PipeCutError> {
        let mut tubes: Vec<TubePlan> = edges
            .iter()
            .map(|&edge| TubePlan::new(world, edge, radius))
            .collect::<Result<_, _>>()?;
        let mut vertices: Vec<VertexId> = edges
            .iter()
            .flat_map(|&e| world.edge(e).vertices().map(|v| v.id()))
            .collect();
        vertices.sort_unstable();
        vertices.dedup();
        let mut joints = Vec::with_capacity(vertices.len());
        for &vertex in &vertices {
            let ends: Vec<End> = tubes
                .iter()
                .enumerate()
                .filter(|(_, tube)| !tube.closed)
                .flat_map(|(i, tube)| {
                    let edge = world.edge(tube.edge);
                    let at_start = edge.start().is_some_and(|v| v.id() == vertex);
                    let at_end = edge.end().is_some_and(|v| v.id() == vertex);
                    [(at_start, true), (at_end, false)]
                        .into_iter()
                        .filter(|&(at, _)| at)
                        .map(move |(_, start)| End { tube: i, start })
                })
                .collect();
            if ends.is_empty() {
                // Only closed tubes pass this Vertex: their ends join there without a circle.
                continue;
            }
            let joint = JointPlan::new(world, &tubes, vertex, &ends, radius)?;
            let index = joints.len();
            for (s, slot) in joint.slots.iter().enumerate() {
                for end in &slot.ends {
                    let ring = RingAt::Joint { joint: index, slot: s };
                    let rings = tubes[end.tube].ends.get_or_insert([ring, ring]);
                    rings[usize::from(!end.start)] = ring;
                }
            }
            joints.push(joint);
        }
        Ok(ZonePlan { tubes, joints })
    }

    /// Builds the sheet of the zone in `world`, a new sheet named `name` whose Faces may cross each other: the planned
    /// tubes and sphere cells with their rings and arcs (see the module).
    ///
    /// # Cost
    /// Per piece a Face of one or two loops, per joint its corners, the Edges of its arcs and a Face for its cell.
    pub(super) fn build(&self, world: &mut World, name: Name) -> Zone {
        let body = world.add_body(BodyKind::Sheet, name);
        let shell = world.add_shell(body);
        let mut sources = BTreeMap::new();
        // Per joint, per slot the Edges of its arcs.
        let mut joint_edges: Vec<Vec<Vec<EdgeId>>> = Vec::with_capacity(self.joints.len());
        for joint in &self.joints {
            let corners: Vec<VertexId> = joint
                .corners
                .iter()
                .map(|&p| world.add_vertex(p, Some(joint.tol), None))
                .collect();
            let slots = joint
                .slots
                .iter()
                .map(|slot| {
                    slot.arcs
                        .iter()
                        .map(|arc| {
                            let (start, end) = match arc.corners {
                                Some([a, b]) => (Some(corners[a]), Some(corners[b])),
                                None => (None, None),
                            };
                            let curve = Curve::Circle(slot.circle);
                            world.add_edge(curve, arc.t0, arc.t1, start, end, Some(slot.tol), None)
                        })
                        .collect()
                })
                .collect();
            joint_edges.push(slots);
        }
        for tube in &self.tubes {
            let n = tube.pieces.len();
            let between: Vec<EdgeId> = tube
                .between
                .iter()
                .enumerate()
                .map(|(k, &tol)| {
                    let circle = tube.pieces[(k + 1) % n].profile;
                    world.add_edge(Curve::Circle(circle), 0.0, TAU, None, None, Some(tol), None)
                })
                .collect();
            for (k, piece) in tube.pieces.iter().enumerate() {
                let loops = if tube.between.is_empty() && tube.ends.is_none() {
                    Vec::new()
                } else {
                    let start = match (k, tube.ends) {
                        (0, Some([first, _])) => first,
                        _ => RingAt::Between((k + n - 1) % n),
                    };
                    let end = match tube.ends {
                        Some([_, last]) if k + 1 == n => last,
                        _ => RingAt::Between(k),
                    };
                    [(start, true), (end, false)]
                        .into_iter()
                        .map(|(at, at_start)| {
                            let (circle, edges) = match at {
                                RingAt::Joint { joint, slot } => {
                                    let s = &self.joints[joint].slots[slot];
                                    let edges: Vec<(EdgeId, f64, f64)> = s
                                        .arcs
                                        .iter()
                                        .zip(&joint_edges[joint][slot])
                                        .map(|(arc, &e)| (e, arc.t0, arc.t1))
                                        .collect();
                                    (s.circle, edges)
                                }
                                RingAt::Between(j) => (tube.pieces[(j + 1) % n].profile, vec![(between[j], 0.0, TAU)]),
                            };
                            let lanes = piece.ring_lanes(&circle, &edges, at_start);
                            loop_spec(world, &piece.swept.surface, lanes, piece.facing)
                        })
                        .collect()
                };
                let face = world.add_face(
                    shell,
                    piece.swept.surface.clone(),
                    piece.facing,
                    cell_name(sources.len()),
                    None,
                    loops,
                );
                sources.insert(face, PipeCutSource::Edge(tube.edge));
            }
        }
        for (j, joint) in self.joints.iter().enumerate() {
            let Some(cell) = &joint.cell else {
                continue;
            };
            let surface = Surface::Sphere(cell.sphere);
            let lanes = cell
                .lanes
                .iter()
                .map(|(slot, arc, direction, pcurve)| {
                    let a = &joint.slots[*slot].arcs[*arc];
                    (
                        LaneSpec {
                            edge: joint_edges[j][*slot][*arc],
                            direction: *direction,
                            pcurve: pcurve.clone(),
                        },
                        a.t0,
                        a.t1,
                    )
                })
                .collect();
            let face = world.add_face(
                shell,
                surface.clone(),
                Facing::Outward,
                cell_name(sources.len()),
                None,
                vec![loop_spec(world, &surface, lanes, Facing::Outward)],
            );
            sources.insert(face, PipeCutSource::Vertex(joint.vertex));
        }
        Zone { body, sources }
    }
}

/// The loop of the lanes `lanes` (each with the range of its Edge) on `surface` of a Face facing `facing`, their curves
/// aligned into a chain from where the first begins.
fn loop_spec(world: &World, surface: &Surface, lanes: Vec<(LaneSpec, f64, f64)>, facing: Facing) -> LoopSpec {
    let (first, t0, t1) = &lanes[0];
    let anchor = first.pcurve.eval(match first.direction {
        Direction::Along => *t0,
        Direction::Against => *t1,
    });
    LoopSpec {
        lanes: aligned(world, surface, lanes, Some(anchor), facing),
    }
}

/// The name of the cell number `k` of the zone, which lives only while the zone is built and arranged.
fn cell_name(k: usize) -> Name {
    let number = u32::try_from(k).expect("fewer than 2³² cells") + FIRST_NUMBER;
    Name::numbered(None, Token::Face, number)
}

/// The largest distance between corresponding points of two circles of the same radius about nearly the same centre
/// in nearly the same plane: the distance of the centres plus the radius times the chord between their normals, the
/// one nearer, which bounds how far the turn of one plane into the other moves a point of the circle.
fn circle_deviation(a: &Circle, b: &Circle) -> f64 {
    let (za, zb) = (a.frame().z(), b.frame().z());
    let chord = (za - zb).length();
    let opposite = (za + zb).length();
    let turn = match compare_exact(chord, opposite, "two chords of the same unit vectors; a tie is either") {
        Ordering::Greater => opposite,
        Ordering::Less | Ordering::Equal => chord,
    };
    a.frame().origin().dist(b.frame().origin()) + a.radius() * turn
}

impl TubePlan {
    /// The tube of radius `radius` about the Edge `edge` (see the module): its spine, its pieces, and per piece the
    /// proof that it does not fold, its surface, its facing and the direction of its loops.
    ///
    /// # Errors
    /// [`PipeCutError::UnsupportedEdge`] where the fit of the spine does not reach its accuracy or the Edge would need
    /// more than [`PIECE_HALVINGS`] halvings; [`PipeCutError::Folds`] where a piece folds, with the smallest radius of
    /// curvature of the Edge.
    fn new(world: &World, edge: EdgeId, radius: f64) -> Result<TubePlan, PipeCutError> {
        let e = world.edge(edge);
        let (curve, t0, t1) = (e.curve(), e.t0(), e.t1());
        let tol = floored_tolerance(e.tolerance());
        // A closed tube: a ring, or a closed Edge whose two ends join tangentially at its Vertex.
        let closed = e.is_ring()
            || match (e.start(), e.end()) {
                (Some(s), Some(t)) if s.id() == t.id() => {
                    s.joint((e, Direction::Along), (e, Direction::Along)) == JointKind::Tangent
                }
                _ => false,
            };
        let repeats = curve.period().is_some_and(|period| same_parameter(t0 + period, t1));
        let (spine, _) = curve
            .spine(t0, t1, closed && repeats)
            .map_err(|_| PipeCutError::UnsupportedEdge(edge))?;
        let axis = spine.turning_axis(t0, t1, LINEAR_RESOLUTION);
        // A closed tube is one Face without loops where its surface closes over the range: a spine periodic over it
        // with a frame defined everywhere. Otherwise a closed tube has at least two pieces.
        let periodic = spine.period().is_some_and(|period| same_parameter(t0 + period, t1));
        let mut ranges = Vec::new();
        if axis.is_some() && (!closed || periodic) {
            ranges.push((t0, t1));
        } else {
            let middle = (t0 + t1) / 2.0;
            let halves = if closed {
                vec![(t0, middle), (middle, t1)]
            } else {
                vec![(t0, t1)]
            };
            for (a, b) in halves {
                halved(&spine, axis.is_some(), a, b, 0, &mut ranges)
                    .map_err(|()| PipeCutError::UnsupportedEdge(edge))?;
            }
        }
        let mut pieces: Vec<Piece> = Vec::with_capacity(ranges.len());
        for &(a, b) in &ranges {
            let motion = match axis {
                Some(d) => SweepMotion::new(spine.clone(), d, a, Twist::Rate(0.0)),
                None => SweepMotion::minimizing(spine.clone(), (a, b), a, Twist::Rate(0.0))
                    .expect("one direction serves the tangents of a piece"),
            };
            let profile = match pieces.last() {
                Some(before) => before.carried,
                None => Circle::new(motion.start(), radius),
            };
            let Curve::Circle(carried) = Curve::Circle(profile).transformed(&motion.transform(b)) else {
                unreachable!("a rigid motion carries a circle to a circle")
            };
            let crossing = motion.plane_crossing(
                &[CarriedCurve {
                    curve: Curve::Circle(profile),
                    t0: 0.0,
                    t1: TAU,
                    analytic: false,
                }],
                profile.frame().z(),
                (b, 1.0),
                None,
                tol,
            );
            match crossing {
                PlaneCrossing::Forward => {}
                PlaneCrossing::Backward | PlaneCrossing::Along | PlaneCrossing::Folds => {
                    return Err(PipeCutError::Folds(edge, smallest_radius_of_curvature(&spine, t0, t1)));
                }
            }
            let swept = Curve::Circle(profile).sweep_along(0.0, TAU, &motion, b, tol);
            let (facing, along_at_start) = orientation(&swept, &profile, (a, b), world, edge);
            pieces.push(Piece {
                a,
                b,
                profile,
                carried,
                swept,
                facing,
                along_at_start,
            });
        }
        let n = pieces.len();
        let rings = match (closed, n) {
            (true, 1) => 0,
            (true, _) => n,
            (false, _) => n - 1,
        };
        let between = (0..rings)
            .map(|k| floored_tolerance(circle_deviation(&pieces[k].carried, &pieces[(k + 1) % n].profile)))
            .collect();
        Ok(TubePlan {
            edge,
            pieces,
            closed,
            between,
            ends: None,
        })
    }
}

/// Appends to `out` the pieces of [a, b] of `spine` over which a frame that does not turn about the tangent has a
/// reference ([`SweepMotion::has_reference`]), halving the range up to [`PIECE_HALVINGS`] times; a spine with a frame
/// defined everywhere (`framed`) is not halved.
///
/// # Errors
/// `()` where a piece would need more halvings.
fn halved(spine: &Curve, framed: bool, a: f64, b: f64, depth: u32, out: &mut Vec<(f64, f64)>) -> Result<(), ()> {
    if framed || SweepMotion::has_reference(spine, (a, b)) {
        out.push((a, b));
        return Ok(());
    }
    if depth == PIECE_HALVINGS {
        return Err(());
    }
    let middle = (a + b) / 2.0;
    halved(spine, framed, a, middle, depth + 1, out)?;
    halved(spine, framed, middle, b, depth + 1, out)
}

/// The smallest radius of curvature of `spine` over [t0, t1]: the inverse of the upper end of the enclosure of its
/// curvature ([`Curve::curvature_range`]), never above the true one, so that every radius below it is free of folds;
/// 0 where the curve has no enclosure, the bound that holds for every curve, and infinite for a straight one.
fn smallest_radius_of_curvature(spine: &Curve, t0: f64, t1: f64) -> f64 {
    spine.curvature_range(t0, t1).map_or(0.0, |kappa| 1.0 / kappa.hi())
}

/// The facing of the Face of a piece on the surface of `swept` over the range `(a, b)` of the spine, its normal away
/// from the spine, and whether its lanes run along the profile at the start of the piece. In the parameter plane the
/// Face lies on the side of the start curve towards the end of the piece; left there is left seen from the normal of
/// the surface (S_u × S_v), so seen from the Face where it faces outward and right where it faces inward.
fn orientation(
    swept: &SweptAlong,
    profile: &Circle,
    (a, b): (f64, f64),
    world: &World,
    edge: EdgeId,
) -> (Facing, bool) {
    let uv = swept.place(0.0, a);
    let normal = swept.surface.normal(uv.x, uv.y);
    let radial = (profile.eval(0.0) - profile.frame().origin()) * (1.0 / profile.radius());
    // The normal of a tube is radial: its product with the unit radius vector is ±1.
    let facing = match radial.side_within(normal, 1.0, LINEAR_RESOLUTION) {
        Comparison::Greater => Facing::Outward,
        Comparison::Less => Facing::Inward,
        Comparison::Within => bug(world, edge, "the normal of a tube is not radial"),
    };
    let along = swept.place(1.0, a) - uv;
    let ahead = swept.place(0.0, b) - uv;
    // The parameter directions of a regular surface span the plane: their cross product is far from 0.
    let left = match classify(along.cross(ahead), parameter_resolution_at(b - a)) {
        Comparison::Greater => true,
        Comparison::Less => false,
        Comparison::Within => bug(world, edge, "the parameter directions of a tube are parallel"),
    };
    (facing, left == (facing == Facing::Outward))
}

/// Raises [`BugKind::Inconsistent`] for the Edge `edge`: the construction of its tube contradicts itself.
#[cold]
fn bug(world: &World, edge: EdgeId, detail: &str) -> ! {
    Bug::raise(
        BugKind::Inconsistent,
        Module::Operations,
        world.edge_name(edge).into_iter().collect(),
        detail.to_string(),
    )
}

impl Piece {
    /// The lanes of the Face of the piece on the circle `circle` at its start (`at_start`) or its end: the Edges of the
    /// circle `edges`, each with its range, in the order and the direction the Face takes, each with its curve on the
    /// surface of the piece.
    ///
    /// # Preconditions
    /// `circle` is the profile at the start or the carried circle at the end within the tolerances; `edges` cover
    /// [0, 2π] of it in order.
    fn ring_lanes(&self, circle: &Circle, edges: &[(EdgeId, f64, f64)], at_start: bool) -> Vec<(LaneSpec, f64, f64)> {
        let (own, v) = if at_start {
            (&self.profile, self.a)
        } else {
            (&self.carried, self.b)
        };
        let (same_way, phi) = phase(own, circle);
        // The curve on the surface in the parameter θ of `circle`: the point own(φ ± θ) of the profile carried to v,
        // affine in θ as the place of a point of the profile is.
        let origin = self.swept.place(phi, v);
        let step = if same_way { 1.0 } else { -1.0 };
        let pcurve = PCurve::Line2(Line2::new(origin, self.swept.place(phi + step, v) - origin));
        // The lanes run along the profile at the start as the piece says, the other way at the end.
        let along = (self.along_at_start == at_start) == same_way;
        let direction = if along { Direction::Along } else { Direction::Against };
        let mut lanes: Vec<(LaneSpec, f64, f64)> = edges
            .iter()
            .map(|&(edge, t0, t1)| {
                (
                    LaneSpec {
                        edge,
                        direction,
                        pcurve: pcurve.clone(),
                    },
                    t0,
                    t1,
                )
            })
            .collect();
        if !along {
            lanes.reverse();
        }
        lanes
    }
}

/// How the circle `k` runs on the circle `own` of the same centre, plane and radius, within the tolerances: (s, φ)
/// with k(θ) = own(φ + θ) where `s` (the two run the same way) and k(θ) = own(φ − θ) otherwise, φ the parameter of
/// `own` at the start of `k`.
fn phase(own: &Circle, k: &Circle) -> (bool, f64) {
    let (f, g) = (own.frame(), k.frame());
    let phi = atan2(g.x().dot(f.y()), g.x().dot(f.x()));
    let ahead = f.y() * cos(phi) - f.x() * sin(phi);
    let same_way = compare_exact(
        g.y().dot(ahead),
        0.0,
        "the product of two unit tangents of circles in one plane at one point, ±1 within the angular resolution",
    ) == Ordering::Greater;
    (same_way, phi)
}

impl JointPlan {
    /// The joint of the ends `ends` of the tubes `tubes` at the Vertex `vertex` by the table of the module: which ends
    /// share a normal circle (those the joint rule of the Vertex joins tangentially, and those whose directions are
    /// opposite within the tolerance over the radius), and the spherical polygon of the
    /// half-spaces u · tᵢ ≤ 0 of the directions tᵢ in which the ends leave the Vertex.
    ///
    /// # Errors
    /// [`PipeCutError::Cusp`] where two ends leave the Vertex in the same direction, or an end joins two others
    /// tangentially; [`PipeCutError::UnsupportedEdge`] where the curve of a side of the cell on its Sphere cannot be
    /// fitted, for the Edge of that side.
    fn new(
        world: &World,
        tubes: &[TubePlan],
        vertex: VertexId,
        ends: &[End],
        radius: f64,
    ) -> Result<JointPlan, PipeCutError> {
        let v = world.vertex(vertex);
        let tol = floored_tolerance(v.tolerance());
        let point = v.point();
        let leaving: Vec<Vec3> = ends.iter().map(|&end| leaving(world, tubes, end)).collect();
        // A run through the Edge of an end towards the Vertex, or away from it.
        let run = |end: End, arriving: bool| {
            let direction = if end.start == arriving {
                Direction::Against
            } else {
                Direction::Along
            };
            (world.edge(tubes[end.tube].edge), direction)
        };
        let n = ends.len();
        let mut partner: Vec<Option<usize>> = vec![None; n];
        for i in 0..n {
            for j in i + 1..n {
                // Two directions that differ by no more than the tolerance over the radius are one line for the tubes,
                // whose circles lie on each other within it, though the joint rule tells the two apart.
                let one_line = leaving[i].is_parallel_within(leaving[j], radius, tol);
                let joint = match v.joint(run(ends[i], true), run(ends[j], false)) {
                    JointKind::Corner if one_line => {
                        if leaving[i].is_same_direction_within(leaving[j], radius, tol) {
                            JointKind::Reversal
                        } else {
                            JointKind::Tangent
                        }
                    }
                    joint => joint,
                };
                match joint {
                    JointKind::Corner => {}
                    JointKind::Reversal => return Err(PipeCutError::Cusp(vertex)),
                    JointKind::Tangent => {
                        if partner[i].is_some() || partner[j].is_some() {
                            return Err(PipeCutError::Cusp(vertex));
                        }
                        partner[i] = Some(j);
                        partner[j] = Some(i);
                    }
                }
            }
        }
        let whole = |circle: Circle, slot_ends: Vec<End>, slot_tol: f64| Slot {
            ends: slot_ends,
            circle,
            tol: slot_tol,
            arcs: vec![Arc {
                t0: 0.0,
                t1: TAU,
                corners: None,
            }],
        };
        let free = |vertex_ends: &[End]| -> Vec<Slot> {
            (0..vertex_ends.len())
                .filter(|&i| partner[i].is_none_or(|j| i < j))
                .map(|i| {
                    let circle = own_circle(tubes, vertex_ends[i]);
                    match partner[i] {
                        Some(j) => {
                            let other = own_circle(tubes, vertex_ends[j]);
                            let slot_tol = larger_tolerance(tol, circle_deviation(&circle, &other));
                            whole(circle, vec![vertex_ends[i], vertex_ends[j]], slot_tol)
                        }
                        None => whole(circle, vec![vertex_ends[i]], tol),
                    }
                })
                .collect()
        };
        let none = |slots: Vec<Slot>| JointPlan {
            vertex,
            tol,
            corners: Vec::new(),
            slots,
            cell: None,
        };
        if partner.iter().any(Option::is_some) {
            return Ok(none(free(ends)));
        }
        let circles: Vec<Circle> = ends.iter().map(|&end| own_circle(tubes, end)).collect();
        let Some(sides) = sides(&circles, &leaving, radius, tol) else {
            return Ok(none(free(ends)));
        };
        // The corners the sides name, numbered in the order they are met.
        let mut corners: Vec<Vec3> = Vec::new();
        let mut corner_of = |p: Vec3| -> usize {
            match corners.iter().position(|&c| c.coincides(p, tol)) {
                Some(k) => k,
                None => {
                    corners.push(p);
                    corners.len() - 1
                }
            }
        };
        let mut slots: Vec<Slot> = Vec::with_capacity(n);
        // Per slot with a side: the arc of the side and the unit direction of its middle from the Vertex.
        let mut on_cell: Vec<(usize, Vec3)> = Vec::new();
        for (i, &end) in ends.iter().enumerate() {
            match &sides[i] {
                Side::None => slots.push(whole(circles[i], vec![end], tol)),
                Side::Whole => {
                    on_cell.push((slots.len(), -leaving[i]));
                    slots.push(whole(circles[i], vec![end], tol));
                }
                Side::Arc { from, middle, to } => {
                    let c = circles[i].frame().origin();
                    let x = (*from - c)
                        .normalized()
                        .expect("a corner lies on its circle, away from its centre");
                    let y = (*middle - c)
                        .perpendicular_to(x)
                        .normalized()
                        .expect("the middle of a side is not a corner");
                    let circle = Circle::new(Frame::from_axes(c, x, y, x.cross(y)), radius);
                    let end_angle = angle_on(&circle, *to);
                    let (a, b) = (corner_of(*from), corner_of(*to));
                    on_cell.push((slots.len(), (*middle - c) * (1.0 / radius)));
                    slots.push(Slot {
                        ends: vec![end],
                        circle,
                        tol,
                        arcs: vec![
                            Arc {
                                t0: 0.0,
                                t1: end_angle,
                                corners: Some([a, b]),
                            },
                            Arc {
                                t0: end_angle,
                                t1: TAU,
                                corners: Some([b, a]),
                            },
                        ],
                    });
                }
            }
        }
        let inner = on_cell
            .iter()
            .fold(Vec3::ZERO, |sum, &(_, m)| sum + m)
            .normalized()
            .expect("the middles of the sides of a spherical polygon narrower than a hemisphere do not cancel");
        let sphere = Sphere::new(
            Frame::new(point, inner, inner.any_perpendicular()).expect("a perpendicular is not parallel"),
            radius,
        );
        let lanes = cell_loop(&slots, &on_cell, &leaving, ends)
            .into_iter()
            .map(|(s, arc, direction)| {
                let slot = &slots[s];
                let a = &slot.arcs[arc];
                let (pcurve, _) = Curve::Circle(slot.circle)
                    .pcurve_on(&Surface::Sphere(sphere), a.t0, a.t1, a.corners.is_none())
                    .map_err(|_| PipeCutError::UnsupportedEdge(tubes[slot.ends[0].tube].edge))?;
                Ok((s, arc, direction, pcurve))
            })
            .collect::<Result<_, PipeCutError>>()?;
        Ok(JointPlan {
            vertex,
            tol,
            corners,
            slots,
            cell: Some(CellPlan { sphere, lanes }),
        })
    }
}

/// Where a normal circle bounds the sphere cell of its joint.
#[derive(Clone, Copy, Debug)]
enum Side {
    /// Nowhere: the circle bounds only its tube.
    None,
    /// The whole circle: the hemisphere behind a single end.
    Whole,
    /// The arc from the corner `from` through `middle` to the corner `to`, points on the circle.
    Arc { from: Vec3, middle: Vec3, to: Vec3 },
}

/// The sides of the spherical polygon of the half-spaces u · tᵢ ≤ 0 of the unit directions `leaving`, one per circle of
/// `circles` (of the radius `radius`, about the Vertex within `tol`), or none where the polygon has no area. A single
/// direction leaves the hemisphere behind it. Otherwise the corners are the points ±(tᵢ × tⱼ) that lie in every
/// half-space, a point within the tolerance of a plane counting as in it; the side on circle i is the arc between two
/// consecutive corners on it whose middle lies in every half-space.
///
/// # Cost
/// O(n³) for n directions: per pair two candidates, each tested against every direction.
fn sides(circles: &[Circle], leaving: &[Vec3], radius: f64, tol: f64) -> Option<Vec<Side>> {
    let n = leaving.len();
    if n == 1 {
        return Some(vec![Side::Whole]);
    }
    let behind_all = |u: Vec3| {
        leaving.iter().all(|&t| match u.side_within(t, radius, tol) {
            Comparison::Less | Comparison::Within => true,
            Comparison::Greater => false,
        })
    };
    // Per circle the angles of the corners on it in the parameter of the circle.
    let mut on: Vec<Vec<f64>> = vec![Vec::new(); n];
    for i in 0..n {
        for j in i + 1..n {
            let axis = leaving[i]
                .cross(leaving[j])
                .normalized()
                .expect("two ends that are no tangent joint and no cusp leave in different directions");
            for c in [axis, -axis] {
                if !behind_all(c) {
                    continue;
                }
                for (k, circle) in circles.iter().enumerate() {
                    if c.side_within(leaving[k], radius, tol) == Comparison::Within {
                        on[k].push(angle_on(circle, circle.frame().origin() + c * radius));
                    }
                }
            }
        }
    }
    let mut sides = Vec::with_capacity(n);
    for (k, circle) in circles.iter().enumerate() {
        let angles = &mut on[k];
        angles.sort_by(|a, b| compare_exact(*a, *b, "angles of points on one circle; a tie is one corner"));
        // Two corners within the tolerance along the circle are one, also across the start of its parameter.
        let same = |a: f64, b: f64| classify(circle.radius() * (a - b), tol) == Comparison::Within;
        angles.dedup_by(|a, b| same(*a, *b));
        if angles.len() > 1
            && let Some(&last) = angles.last()
            && same(angles[0] + TAU, last)
        {
            angles.pop();
        }
        let point = |angle: f64| circle.eval(angle);
        let arcs: Vec<(f64, f64)> = (0..angles.len())
            .map(|m| {
                let from = angles[m];
                let to = if m + 1 < angles.len() {
                    angles[m + 1]
                } else {
                    angles[0] + TAU
                };
                (from, to)
            })
            .filter(|_| angles.len() > 1)
            .filter(|&(from, to)| {
                behind_all((point((from + to) / 2.0) - circle.frame().origin()) * (1.0 / circle.radius()))
            })
            .collect();
        sides.push(match arcs[..] {
            [] => Side::None,
            [(from, to)] => Side::Arc {
                from: point(from),
                middle: point((from + to) / 2.0),
                to: point(to),
            },
            _ => panic!("a normal circle bounds a convex spherical polygon along at most one arc, got {arcs:?}"),
        });
    }
    sides.iter().any(|s| matches!(s, Side::Arc { .. })).then_some(sides)
}

/// The parameter in [0, 2π) of the point `p` on the circle `circle`, from the direction of `p` from its centre.
fn angle_on(circle: &Circle, p: Vec3) -> f64 {
    let f = circle.frame();
    let d = p - f.origin();
    let angle = atan2(d.dot(f.y()), d.dot(f.x()));
    match compare_exact(
        angle,
        0.0,
        "an angle of atan2, whose sign is that of its first argument",
    ) {
        Ordering::Less => angle + TAU,
        Ordering::Equal | Ordering::Greater => angle,
    }
}

/// The loop of a sphere cell: its sides `on_cell` (slot and middle) walked from corner to corner, each with the arc of
/// its slot and the direction in which the cell lies on its left seen from outside, which is the side u · tᵢ ≤ 0 of
/// the direction `leaving[i]` of the end of the slot.
fn cell_loop(
    slots: &[Slot],
    on_cell: &[(usize, Vec3)],
    leaving: &[Vec3],
    ends: &[End],
) -> Vec<(usize, usize, Direction)> {
    let direction_of = |s: usize| {
        let slot = &slots[s];
        let i = ends
            .iter()
            .position(|&e| e == slot.ends[0])
            .expect("the end of a slot is an end of its joint");
        let f = slot.circle.frame();
        // Along the parameter the cell lies on the left seen from outside where the normal x × y points against the
        // direction of the end, as the cell lies behind it.
        match f.x().cross(f.y()).side_within(leaving[i], 1.0, LINEAR_RESOLUTION) {
            Comparison::Less => Direction::Along,
            Comparison::Greater => Direction::Against,
            Comparison::Within => panic!("the normal of a normal circle is the direction of its end"),
        }
    };
    let corners_of = |s: usize| slots[s].arcs[0].corners;
    let (first, _) = on_cell[0];
    let Some([a, b]) = corners_of(first) else {
        assert!(
            on_cell.len() == 1,
            "a whole circle is the only side of the hemisphere behind its end"
        );
        return vec![(first, 0, direction_of(first))];
    };
    let start = match direction_of(first) {
        Direction::Along => a,
        Direction::Against => b,
    };
    let mut lanes: Vec<(usize, usize, Direction)> = Vec::with_capacity(on_cell.len());
    let (mut current, mut direction) = (first, direction_of(first));
    loop {
        lanes.push((current, 0, direction));
        let [p, q] = corners_of(current).expect("a side of a polygon runs between two corners");
        let reached = match direction {
            Direction::Along => q,
            Direction::Against => p,
        };
        if reached == start {
            break;
        }
        assert!(
            lanes.len() < on_cell.len(),
            "a spherical polygon is one loop of its sides"
        );
        let (next, next_direction) = on_cell
            .iter()
            .filter(|&&(s, _)| s != current)
            .find_map(|&(s, _)| match corners_of(s) {
                Some([p, _]) if p == reached => Some((s, Direction::Along)),
                Some([_, q]) if q == reached => Some((s, Direction::Against)),
                _ => None,
            })
            .expect("every corner of a spherical polygon joins two sides");
        assert!(
            next_direction == direction_of(next),
            "the sides of a spherical polygon run around it the same way"
        );
        current = next;
        direction = next_direction;
    }
    assert!(
        lanes.len() == on_cell.len(),
        "a spherical polygon is one loop of all its sides"
    );
    lanes
}

/// The unit direction in which the Edge of `end` leaves its Vertex: its tangent at the start of its range, or against
/// its tangent at the end.
fn leaving(world: &World, tubes: &[TubePlan], end: End) -> Vec3 {
    let edge = world.edge(tubes[end.tube].edge);
    let (t, sign) = if end.start { (edge.t0(), 1.0) } else { (edge.t1(), -1.0) };
    (edge.curve().derivative(t) * sign)
        .normalized()
        .expect("an Edge has a tangent at its ends")
}

/// The normal circle of the tube of `end` where it ends: the profile of its first piece at the start of the Edge, the
/// circle its last piece carried at the end.
fn own_circle(tubes: &[TubePlan], end: End) -> Circle {
    let pieces = &tubes[end.tube].pieces;
    if end.start {
        pieces[0].profile
    } else {
        pieces[pieces.len() - 1].carried
    }
}
