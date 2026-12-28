//! The fill as an operation of the world ([`crate::OperationsWorld::meow_fill`],
//! [`crate::OperationsWorld::thin_plate_fill`]): a sheet body of one face on the fairest NURBS surface through a closed
//! boundary of edges and curves, meeting the faces beside its edges with the continuity asked for per piece. The
//! surface is solved by [`pm_geometric_algorithms::meow_fill`] or, faired by the thin plate,
//! [`pm_geometric_algorithms::thin_plate_fill`]; this module orders the boundary into chains, finds the faces beside,
//! and builds the sheet.
//!
//! | Step | What |
//! |---|---|
//! | 1 Pieces | every edge with its curve, range, ends and its lane where it bounds one face; every curve with its ends |
//! | 2 Slivers | gaps between the chosen edges along the boundary of their body, too short to pick, are taken in |
//! | 3 Chains | the pieces joined at their ends, with an overhanging Edge trimmed at a unique terminal of another chain |
//! | 4 Closing | one open chain closes by a short portion of a free Edge or a line between its ends; every gap closed here or in step 2 is reported ([`ClosedGap`]) |
//! | 5 Direction | every chain runs against the lane of its first edge that bounds one face (the fill continues it) |
//! | 6 Plane | a planar chain whose faces beside the plane keeps the continuity of, without guides, is a planar face |
//! | 7 Steps | a curved fill is refused over a line that closes a gap no longer than what step 2 takes in |
//! | 8 The fill | the surface by meowNURBS or the thin plate, then per piece its curve on the surface, and the sheet |
//! | 9 The net | with a chosen net, the surface rebuilt as that net, held to the pieces with their continuity |
//!
//! With a chosen net step 6 is left out, as the face is to lie on the net. The fill of step 8 is the fairest on a fine
//! grid, or a net of few control points that is as good ([`pm_geometric_algorithms::meow_fill`]); whichever it is, the
//! face lies on the chosen net, the one nearest to that fill whose rows along the boundary continue the faces beside
//! ([`crate::freeform`]), with U along the first piece. Four pieces meet at its corners; of another number of pieces the
//! corners of the loop part the sides.
//!
//! The world is changed only at step 6 or from step 8 on, and a fill that is no valid face or has no such net is removed
//! again.
//!
//! This module is a port of an earlier implementation, to be brought to the rules of this kernel.

#![cfg_attr(
    dylint_lib = "float_comparison",
    allow(
        float_comparison,
        reason = "ported fill, to be brought to the three-valued comparisons"
    )
)]

use std::cmp::Ordering;
use std::collections::BTreeMap;

use pm_analysis::MissedOrder;
use pm_analysis::prelude::*;
use pm_geometric_algorithms::prelude::*;
use pm_geometric_algorithms::{
    FillEdge, GuideCurve, Guides, MeowBeside, MeowEdge, MeowEdgeKind, MeowFailure, MeowSource as SolverSource, NetSpace,
};
use pm_geometry::Continuity;
use pm_geometry::{Curve, CurveEval, Line, PCurve, PCurveEval, Surface, SurfaceEval};
use pm_naming::Name;
use pm_numerics::{
    Comparison, LINEAR_RESOLUTION, MAX_LOCAL_TOL, Range, Vec3, compare_exact, compare_with_tolerance,
    exceeds_local_tolerance, is_sliver, larger_tolerance, largest_tolerance, total_order_key,
};
use pm_topology::{BodyId, BodyKind, Direction, EdgeId, FaceId, Facing, LaneSpec, LoopSpec, VertexId, World};

use crate::align::aligned;
use crate::chains::{BesideEnd, Chained, Corner, Corners, OpenEnd, PieceEnd, meet};
use crate::freeform::{EdgeJoint, FreeformError, FreeformSpec, JointTarget, farthest_off, freeform};
use crate::planar::{AgainstCurve, BoundaryCurve, PlanarCell, PlanarError, PlanarSide, planar_face_of_loop};

/// The strength of the guides where none is given: about half of the way to a guide that runs along the middle of
/// the fill.
pub const MEOW_STRENGTH_DEFAULT: f64 = 0.5;

/// A piece of the boundary of a meowNURBS fill and the continuity asked for along it.
#[derive(Clone, Debug, PartialEq)]
pub struct MeowPiece {
    /// What the piece is.
    pub source: MeowSource,
    /// The continuity with the face beside the piece. Above G0 only where the piece is a boundary edge of a sheet
    /// (an edge with one face); elsewhere it is met in position only.
    pub continuity: Continuity,
}

/// What a piece of the boundary of a meowNURBS fill is.
///
/// Invariant: the range of an edge lies in that of the edge, t0 < t1, for a ring edge on a periodic curve possibly
/// across the start of its range. Established by the caller.
#[derive(Clone, Debug, PartialEq)]
pub enum MeowSource {
    /// An edge of a body over a range of its curve, with the name of what it is taken from: the whole edge over its own
    /// range, or a piece of it. An end of the range at an end of the range of the edge is the vertex there; any
    /// other end is a point of the edge's curve within the edge's tolerance. The faces of the edge are those of the
    /// piece.
    Edge {
        /// The edge.
        edge: EdgeId,
        /// The start of the range on the curve of the edge.
        t0: f64,
        /// The end of the range.
        t1: f64,
        /// The name the new edge is made of and an error names.
        source: Name,
    },
    /// A curve, e.g. of a sketch.
    Curve(BoundaryCurve),
}

/// A guide of a meowNURBS fill: a range of a curve the fill is drawn toward.
///
/// Invariant: t0 < t1, both finite. Established by the caller.
#[derive(Clone, Debug, PartialEq)]
pub struct MeowGuide {
    /// The curve.
    pub curve: Curve,
    /// Start of the range.
    pub t0: f64,
    /// End of the range.
    pub t1: f64,
}

/// What [`crate::OperationsWorld::meow_fill`] asks a name for.
#[derive(Clone, Copy, Debug)]
pub enum MeowCell<'a> {
    /// The sheet.
    Body,
    /// The face, by the sources of its boundary, sorted, each once.
    Face(&'a [Name]),
    /// The edge made of a source.
    Edge(&'a Name),
}

/// A fill: its sheet and what closes its boundary beside the pieces it was given.
#[derive(Clone, Debug, PartialEq)]
pub struct MeowSheet {
    /// The sheet.
    pub body: BodyId,
    /// The gaps of the given boundary, in the order of the chain.
    pub gaps: Vec<ClosedGap>,
}

/// A gap between two pieces of a boundary that the fill closes by itself.
#[derive(Clone, Debug, PartialEq)]
pub struct ClosedGap {
    /// The sources of the pieces whose ends the gap parts, the same one twice for the two ends of one piece.
    pub between: [Name; 2],
    /// Where the first of the two ends.
    pub at: Vec3,
    /// The length of what closes the gap, in mm.
    pub length: f64,
    /// What closes it.
    pub closing: GapClosing,
}

/// What closes a gap of a boundary ([`ClosedGap`]).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum GapClosing {
    /// The free rim of a body between the two ends.
    Rim,
    /// A straight line from one end to the other.
    Line,
    /// Nothing between the two ends: they share a Vertex whose tolerance spans the gap, at most [`MAX_LOCAL_TOL`].
    Vertex,
}

/// Why a meowNURBS fill is not built.
#[derive(Clone, Debug, PartialEq)]
pub enum MeowError {
    /// An end of a piece joins no other piece: the boundary does not close, or only by a straight line so short that a
    /// curved fill would have a crease along it.
    NotClosed(Box<OpenEnd>),
    /// More than two pieces end at one point: their sources, sorted.
    NotAChain(Vec<Name>),
    /// The pieces form more than two closed chains.
    TooManyChains,
    /// The surface could not be built through the given boundary.
    Fill(MeowFailure),
    /// The surface could not be built through the boundary the fill closed itself: the shortest gap it closed, since the
    /// one that was not meant is the short one, and why.
    OverGap(Box<ClosedGap>, MeowFailure),
    /// The fill has no net of the space chosen for it.
    Net(NetFailure),
}

/// Why a fill has no net of the space chosen for it.
#[derive(Clone, Debug, PartialEq)]
pub enum NetFailure {
    /// The boundary has no four sides between which a net lies.
    NoSides,
    /// The net stays farther from the piece of the source than an edge may lie from its face.
    OffPiece {
        /// The source of the piece; none at a joint of two.
        source: Option<Name>,
        /// How far, in mm.
        gap: f64,
    },
    /// The net folds over itself.
    Folds,
    /// The fit does not converge, or the face beside a piece has no curvature to continue.
    NotFitted,
}

/// A fill on a net of a chosen space ([`crate::OperationsWorld::net_fill`]).
#[derive(Clone, Debug, PartialEq)]
pub struct NetFill {
    /// The sheet.
    pub body: BodyId,
    /// The gaps of the given boundary that the fill closed ([`MeowSheet::gaps`]).
    pub gaps: Vec<ClosedGap>,
    /// The pieces whose continuity the net misses by the tolerance of the kernel, in the order of the pieces.
    pub missed: Vec<MissedPiece>,
}

impl From<NetFill> for MeowSheet {
    fn from(fill: NetFill) -> MeowSheet {
        MeowSheet {
            body: fill.body,
            gaps: fill.gaps,
        }
    }
}

/// How far a net misses the continuity asked for along a piece.
#[derive(Clone, Debug, PartialEq)]
pub struct MissedPiece {
    /// The source of the piece.
    pub source: Name,
    /// The first level missed.
    pub order: Continuity,
    /// How far it is missed ([`MissedOrder::value`]): an angle in radians, or the relative difference of the curvatures or of
    /// their rates.
    pub measured: f64,
}

/// Boundary edges between two of a fill's edges belong to its chain when together they are shorter than this share
/// of its edges' length: too short to see or pick with the chain in view (a cut running out tangent to a rim ends a
/// little short of the rim's vertex there, and leaves such an edge between the two). For the same reason a gap within it
/// that only a straight line could close was not meant, and no curved fill is laid over it ([`step_of`]).
const SLIVER_REL: f64 = 1e-3;
/// A boundary counts as planar within this share of its size.
const PLANAR_REL: f64 = 1e-7;
/// The faces beside a planar boundary keep the plane's tangency where their normals lie within this angle (rad) of
/// its normal.
const SAME_ANGLE: f64 = 2e-3;
/// Points per piece at which a boundary is checked against its plane and at which a face's normal is compared.
const PLANE_SAMPLES: usize = 16;
const NORMAL_SAMPLES: usize = 4;
/// A tolerant edge or vertex of the fill lies this many times the measured gap from the fill: room for what the
/// measurement between its samples misses.
const GAP_MARGIN: f64 = 1.5;

/// An end of a piece: its point, its vertex where it is an edge's, and how far it may lie from where it is.
#[derive(Clone, Copy, Debug)]
struct End {
    point: Vec3,
    vertex: Option<VertexId>,
    tol: f64,
}

impl End {
    /// Project this loose end to the strict interior of a Curve range. Its foot at the Edge tolerance
    /// must meet this corner alone. One projection and at most one comparison per corner.
    fn interior_foot(
        &self,
        curve: &Curve,
        (lo, hi): (f64, f64),
        tol: f64,
        corners: &Corners,
        corner: usize,
    ) -> Option<(f64, End)> {
        let (t, _) = curve.project(self.point, lo, hi);
        if is_sliver(lo, t) || is_sliver(t, hi) {
            return None;
        }
        let foot = End {
            point: curve.eval(t),
            vertex: None,
            tol,
        };
        (corners.unique(foot.piece_end()) == Some(corner)).then_some((t, foot))
    }

    /// How far apart this end and the end `other` lie that it follows in a chain.
    fn apart(&self, other: &End) -> f64 {
        self.point.dist(other.point)
    }

    /// The end as the chains of a boundary take it.
    fn piece_end(&self) -> PieceEnd {
        PieceEnd {
            point: self.point,
            tol: self.tol,
        }
    }
}

/// The ends of `parts`, part by part.
fn ends_of(parts: &[Part]) -> Vec<[PieceEnd; 2]> {
    parts.iter().map(|p| p.ends.map(|e| e.piece_end())).collect()
}

/// The corners of the ends of `parts` ([`Corners::of`]).
fn corners_of(parts: &[Part]) -> Corners {
    Corners::of(&ends_of(parts))
}

/// The failure of the boundary of `parts` that stays open, one of whose chains `chained` is open.
fn not_closed(parts: &[Part], corners: &Corners, chained: &[Chained]) -> MeowError {
    let curves: Vec<BoundaryCurve> = parts.iter().map(Part::as_curve).collect();
    MeowError::NotClosed(Box::new(corners.open_end(chained, &ends_of(parts), &curves)))
}

/// A piece of the boundary as the fill takes it.
#[derive(Clone, Debug)]
struct Part {
    curve: Curve,
    t0: f64,
    t1: f64,
    tol: f64,
    source: Name,
    continuity: Continuity,
    /// The start and the end along the curve.
    ends: [End; 2],
    kind: PartKind,
}

/// What a part of the boundary is: a chosen piece, or one the fill adds to close a gap between two of them.
#[derive(Clone, Debug)]
enum PartKind {
    /// A chosen curve.
    Curve,
    /// A chosen edge.
    Edge(PartEdge),
    /// An edge of the free rim of a body, or a portion of one, that closes a gap.
    Rim(PartEdge),
    /// A straight line that closes a gap.
    Line,
}

/// The edge a part runs along.
#[derive(Clone, Debug)]
struct PartEdge {
    edge: EdgeId,
    /// Its lane, where it bounds exactly one face.
    lane: Option<PartLane>,
}

/// The lane of an edge: the face it bounds, its direction and its curve there.
type PartLane = (FaceId, Direction, PCurve);

impl Part {
    /// The part as a curve of a boundary.
    fn as_curve(&self) -> BoundaryCurve {
        BoundaryCurve {
            curve: self.curve.clone(),
            t0: self.t0,
            t1: self.t1,
            tol: self.tol,
            source: self.source.clone(),
        }
    }

    /// The edge with its lane, where the part is one.
    fn on_edge(&self) -> Option<&PartEdge> {
        match &self.kind {
            PartKind::Edge(on) | PartKind::Rim(on) => Some(on),
            PartKind::Curve | PartKind::Line => None,
        }
    }

    /// The edge, where the part is one.
    fn edge(&self) -> Option<EdgeId> {
        self.on_edge().map(|on| on.edge)
    }

    /// The lane of the edge, where it bounds exactly one face.
    fn lane(&self) -> Option<&PartLane> {
        self.on_edge()?.lane.as_ref()
    }

    /// What of a gap the part closes; none for a chosen piece.
    fn closing(&self) -> Option<GapClosing> {
        match self.kind {
            PartKind::Curve | PartKind::Edge(_) => None,
            PartKind::Rim(_) => Some(GapClosing::Rim),
            PartKind::Line => Some(GapClosing::Line),
        }
    }

    /// The length of the part, 0 where its curve has none that converges.
    fn length(&self) -> f64 {
        self.curve.length(self.t0, self.t1).unwrap_or(0.0)
    }
}

/// A chain: its parts in order, each with whether it runs along its curve.
type Chain = Vec<(usize, bool)>;

/// How a fill is faired: by meowNURBS, drawn toward its guides by their strength, or by the thin plate, which takes
/// no guides.
#[derive(Clone, Copy, Debug)]
pub enum Faired<'a> {
    /// meowNURBS ([`crate::OperationsWorld::meow_fill`]).
    MeowNurbs {
        /// The curves the fill is drawn toward.
        guides: &'a [MeowGuide],
        /// How strongly, 0 to 1.
        strength: f64,
    },
    /// The thin plate ([`crate::OperationsWorld::thin_plate_fill`]).
    ThinPlate,
}

/// See [`crate::OperationsWorld::meow_fill`], [`crate::OperationsWorld::thin_plate_fill`] and
/// [`crate::OperationsWorld::net_fill`], which gives `net`.
pub(crate) fn fill(
    world: &mut World,
    pieces: &[MeowPiece],
    faired: Faired<'_>,
    net: Option<NetSpace>,
    mut name: impl FnMut(MeowCell<'_>) -> Name,
) -> Result<NetFill, MeowError> {
    assert!(!pieces.is_empty(), "a fill is bounded by at least one piece");
    let (guides, strength): (&[MeowGuide], f64) = match faired {
        Faired::MeowNurbs { guides, strength } => (guides, strength),
        Faired::ThinPlate => (&[], 0.0),
    };
    let mut parts: Vec<Part> = pieces.iter().map(|piece| part_of(world, piece)).collect();
    let reach = with_slivers(world, &mut parts);
    let chains = chains_of(world, &mut parts, reach)?;
    let chains = match chains.len() {
        1 | 2 => chains,
        _ => return Err(MeowError::TooManyChains),
    };
    let chains: Vec<Chain> = chains.into_iter().map(|chain| directed(&parts, chain)).collect();
    let chains = oriented(&parts, chains);
    let chains = without_short_line(&mut parts, chains);
    let gaps = gaps_of(&parts, &chains);
    let guides: Vec<GuideCurve> = guides
        .iter()
        .map(|g| GuideCurve {
            curve: g.curve.clone(),
            t0: g.t0,
            t1: g.t1,
        })
        .collect();
    let guided = Guides {
        curves: &guides,
        strength,
    };
    if net.is_none()
        && chains.len() == 1
        && !guided.any()
        && let Some(flat) = planar(world, &parts, &chains[0], &mut name)
    {
        return match flat {
            Ok(body) => Ok(NetFill {
                body,
                gaps,
                missed: Vec::new(),
            }),
            Err(failure) => Err(failed_over(gaps, failure)),
        };
    }
    if let Some(step) = step_of(&gaps, || reach.unwrap_or_else(|| reach_of(&parts))) {
        return Err(MeowError::NotClosed(Box::new(step)));
    }
    // The solver's source: one edge per part, with its face beside.
    let mut faces: Vec<FaceId> = Vec::new();
    let src = SolverSource {
        edges: parts
            .iter()
            .map(|part| {
                let beside = part.lane().map(|(face, direction, pcurve)| {
                    let index = faces.iter().position(|f| f == face).unwrap_or_else(|| {
                        faces.push(*face);
                        faces.len() - 1
                    });
                    let f = world.face(*face);
                    MeowBeside {
                        face: index,
                        surface: f.surface().clone(),
                        outward: f.facing() == Facing::Outward,
                        pcurve: pcurve.clone(),
                        along: *direction == Direction::Along,
                        tol: part.tol,
                    }
                });
                MeowEdge {
                    curve: part.curve.clone(),
                    t0: part.t0,
                    t1: part.t1,
                    kind: match part.kind {
                        PartKind::Curve | PartKind::Edge(_) => MeowEdgeKind::Chosen { beside },
                        PartKind::Rim(_) => MeowEdgeKind::Rim { beside },
                        PartKind::Line => MeowEdgeKind::Line,
                    },
                }
            })
            .collect(),
    };
    let loops: Vec<Vec<FillEdge>> = chains
        .iter()
        .map(|chain| {
            (0..chain.len())
                .map(|k| {
                    let (part, forward) = chain[k];
                    let (end, start) = joint(&parts, chain, k);
                    FillEdge {
                        edge: part,
                        forward,
                        continuity: if parts[part].lane().is_some() {
                            parts[part].continuity
                        } else {
                            Continuity::G0
                        },
                        joins: true,
                        joint_tolerance: largest_tolerance([start.tol, end.tol, start.apart(&end)]),
                    }
                })
                .collect()
        })
        .collect();
    let filled = match faired {
        Faired::MeowNurbs { .. } => pm_geometric_algorithms::meow_fill(&src, &loops, &guided),
        Faired::ThinPlate => pm_geometric_algorithms::thin_plate_fill(&src, &loops),
    }
    .and_then(|fill| built(world, &parts, &chains, fill, &mut name));
    let built = match filled {
        Ok(built) => built,
        Err(failure) => return Err(failed_over(gaps, failure)),
    };
    let missed = match net {
        None => Vec::new(),
        Some(space) => as_net(world, &parts, &built, space).inspect_err(|_| world.remove_body(built.body))?,
    };
    Ok(NetFill {
        body: built.body,
        gaps,
        missed,
    })
}

/// The sheet of a fill.
struct Built {
    body: BodyId,
    /// Its Edge per part.
    edges: Vec<EdgeId>,
}

/// Step 8: the Face of the sheet rebuilt as a net of `space`, held to `parts` where its Edges lie. Returns the parts whose
/// continuity the net misses. The sheet stays half rebuilt after an error.
fn as_net(world: &mut World, parts: &[Part], built: &Built, space: NetSpace) -> Result<Vec<MissedPiece>, MeowError> {
    let face = world.body(built.body).faces().next().expect("a fill has a face").id();
    let starts: Vec<VertexId> = world
        .face(face)
        .lanes()
        .filter_map(|lane| lane.start_vertex().map(|vertex| vertex.id()))
        .collect();
    let mut spec = FreeformSpec {
        direction: Some(built.edges[0]),
        corners: starts.try_into().ok(),
        ..FreeformSpec::new(vec![face], space)
    };
    for (part, &edge) in parts.iter().zip(&built.edges) {
        let beside = part.edge().filter(|_| part.lane().is_some());
        let order = beside.map_or(Continuity::G0, |_| part.continuity);
        spec.conditions.insert(edge, Some(order));
        let target = beside.map(|edge| JointTarget { edge, part: None });
        spec.joints.insert(
            edge,
            EdgeJoint {
                target,
                ..EdgeJoint::NONE
            },
        );
    }
    let source = |edge: EdgeId| {
        built
            .edges
            .iter()
            .position(|&e| e == edge)
            .map(|at| parts[at].source.clone())
    };
    let report = freeform(world, &spec).map_err(|error| {
        MeowError::Net(match error {
            FreeformError::NoChart { .. }
            | FreeformError::DirectionNotOnFace { .. }
            | FreeformError::DirectionAmbiguous { .. }
            | FreeformError::CornersNotOnFace { .. } => NetFailure::NoSides,
            FreeformError::EdgeOff { edge, gap, .. } => NetFailure::OffPiece {
                source: source(edge),
                gap,
            },
            FreeformError::Folds { .. }
            | FreeformError::EdgeFolds { .. }
            | FreeformError::EndsDiffer { .. }
            | FreeformError::LayerFolds { .. }
            | FreeformError::Crosses { .. } => NetFailure::Folds,
            FreeformError::ContinuityMissed { .. }
            | FreeformError::CornerOffTangent { .. }
            | FreeformError::ToleranceNotReached { .. }
            | FreeformError::NetNotOrdered { .. }
            | FreeformError::SidesNotOrdered { .. } => unreachable!("the spans are given and not sought"),
            FreeformError::EditsOnPieces { .. } => unreachable!("a fill is neither cut nor edited"),
            FreeformError::NoCommonTangentPlane { .. }
            | FreeformError::NoTarget { .. }
            | FreeformError::TargetRefused { .. }
            | FreeformError::FreeOnSharedEdge { .. }
            | FreeformError::NotSymmetric { .. }
            | FreeformError::NotConverged { .. } => NetFailure::NotFitted,
        })
    })?;
    let edges = report.faces.iter().flat_map(|face| &face.edges);
    // A fill is bounded by its pieces: an Edge that the net leaves is none.
    let left = edges.clone().filter_map(|e| Some((e.edge, e.left?)));
    if let Some((edge, gap)) = farthest_off(left) {
        return Err(MeowError::Net(NetFailure::OffPiece {
            source: source(edge),
            gap,
        }));
    }
    let missed: BTreeMap<EdgeId, MissedOrder> = edges
        .filter_map(|e| e.missed.first().map(|&missed| (e.edge, missed)))
        .collect();
    let of_part = |(part, edge): (&Part, &EdgeId)| {
        missed.get(edge).map(|missed| MissedPiece {
            source: part.source.clone(),
            order: missed.order,
            measured: missed.value,
        })
    };
    Ok(parts.iter().zip(&built.edges).filter_map(of_part).collect())
}

/// The error of a fill that fails with `failure` through a boundary whose gaps `gaps` it closed itself: over the
/// shortest of them, or the failure alone where there are none.
fn failed_over(gaps: Vec<ClosedGap>, failure: MeowFailure) -> MeowError {
    let shortest = gaps.into_iter().min_by_key(|gap| total_order_key(gap.length));
    shortest.map_or(MeowError::Fill(failure), |gap| {
        MeowError::OverGap(Box::new(gap), failure)
    })
}

/// The gap among `gaps` that a straight line closes though it is no longer than `reach` ([`reach_of`]), as the end that
/// stays open; `reach` is asked for only where a line closes one. A curved fill climbs such a line with a radius of 0.2 to
/// 0.6 of its length, a crease beside a side of the boundary. A gap as long as the reach within the resolution counts as
/// one.
fn step_of(gaps: &[ClosedGap], reach: impl Fn() -> f64) -> Option<OpenEnd> {
    let step = gaps.iter().find(|gap| {
        gap.closing == GapClosing::Line
            && match compare_with_tolerance(gap.length, reach(), LINEAR_RESOLUTION) {
                Comparison::Less | Comparison::Within => true,
                Comparison::Greater => false,
            }
    })?;
    let [source, other] = step.between.clone();
    Some(OpenEnd {
        source,
        at: step.at,
        beside: BesideEnd::Apart {
            source: other,
            distance: step.length,
        },
    })
}

/// The joint where the part `k` of `chain` starts: the end of the part before it, and its start.
fn joint(parts: &[Part], chain: &Chain, k: usize) -> (End, End) {
    let (part, forward) = chain[k];
    let (before, before_forward) = chain[(k + chain.len() - 1) % chain.len()];
    (
        parts[before].ends[usize::from(before_forward)],
        parts[part].ends[usize::from(!forward)],
    )
}

/// The chains without the line that closes a gap, where one Vertex holds both of its ends: the line is no longer than
/// [`MAX_LOCAL_TOL`]. So near to each other the ends lie in one place for the kernel, whether the fill is a plane or
/// curved; a curved one meets its Edges within tolerances of that size anyway. A longer line stays: no Vertex may take in both ends.
fn without_short_line(parts: &mut Vec<Part>, mut chains: Vec<Chain>) -> Vec<Chain> {
    let line = parts.len() - 1;
    if !matches!(parts[line].kind, PartKind::Line) || exceeds_local_tolerance(parts[line].length()) {
        return chains;
    }
    parts.pop();
    for chain in &mut chains {
        chain.retain(|&(part, _)| part != line);
    }
    chains
}

/// The gaps of the given boundary that the fill closes: per run of added parts of a chain between two chosen ones the
/// pieces it runs from and to, where it starts and how long it is, and every joint of two chosen parts whose ends do not
/// meet by the rule of the chains ([`meet`]), which a Vertex closes.
///
/// Every chain holds a chosen part, since a part is only added between the ends of chosen ones.
fn gaps_of(parts: &[Part], chains: &[Chain]) -> Vec<ClosedGap> {
    let mut gaps = Vec::new();
    for chain in chains {
        let n = chain.len();
        for before in (0..n).filter(|&k| parts[chain[k].0].closing().is_none()) {
            let run: Vec<(usize, bool)> = (1..n)
                .map(|step| chain[(before + step) % n])
                .take_while(|&(part, _)| parts[part].closing().is_some())
                .collect();
            let next = (before + run.len() + 1) % n;
            let (length, closing) = match run.first().and_then(|&(part, _)| parts[part].closing()) {
                Some(closing) => (run.iter().map(|&(part, _)| parts[part].length()).sum(), closing),
                None => {
                    let (end, start) = joint(parts, chain, next);
                    if meet(end.piece_end(), start.piece_end()) {
                        continue;
                    }
                    (end.apart(&start), GapClosing::Vertex)
                }
            };
            let (from, forward) = chain[before];
            gaps.push(ClosedGap {
                between: [from, chain[next].0].map(|part| parts[part].source.clone()),
                at: parts[from].ends[usize::from(forward)].point,
                length,
                closing,
            });
        }
    }
    gaps
}

/// The part of a piece.
fn part_of(world: &World, piece: &MeowPiece) -> Part {
    let continuity = piece.continuity;
    match &piece.source {
        MeowSource::Edge { edge, t0, t1, source } => edge_part(world, *edge, (*t0, *t1), source.clone(), continuity),
        MeowSource::Curve(c) => {
            let end = |t: f64| End {
                point: c.curve.eval(t),
                vertex: None,
                tol: c.tol,
            };
            Part {
                curve: c.curve.clone(),
                t0: c.t0,
                t1: c.t1,
                tol: c.tol,
                source: c.source.clone(),
                continuity,
                ends: [end(c.t0), end(c.t1)],
                kind: PartKind::Curve,
            }
        }
    }
}

/// The part of an edge of the world over the range `(t0, t1)` of its curve: an end at an end of the edge's range is
/// the vertex there, any other a point of its curve.
fn edge_part(world: &World, edge: EdgeId, (t0, t1): (f64, f64), source: Name, continuity: Continuity) -> Part {
    let e = world.edge(edge);
    // The range of a piece starts where the edge does only where it was taken from the edge's own range.
    let at_end = |t: f64, end: f64| {
        compare_exact(
            t,
            end,
            "an end of a range taken from the range of the edge, where it is that end",
        ) == Ordering::Equal
    };
    let end = |vertex: Option<pm_topology::VertexRef<'_>>, t: f64, end: f64| match vertex {
        Some(v) if at_end(t, end) => End {
            point: v.point(),
            vertex: Some(v.id()),
            tol: v.tolerance(),
        },
        _ => End {
            point: e.curve().eval(t),
            vertex: None,
            tol: e.tolerance(),
        },
    };
    let mut lanes = e.lanes();
    let lane = match (lanes.next(), lanes.next()) {
        (Some(lane), None) => Some((lane.face().id(), lane.direction(), lane.pcurve().clone())),
        _ => None,
    };
    Part {
        curve: e.curve().clone(),
        t0,
        t1,
        tol: e.tolerance(),
        source,
        continuity,
        ends: [end(e.start(), t0, e.t0()), end(e.end(), t1, e.t1())],
        kind: PartKind::Edge(PartEdge { edge, lane }),
    }
}

/// The part a gap is closed with along the edge `edge` of a free rim, over the range `range` of its curve, made of
/// `source` and asked for `continuity`.
fn rim_part(world: &World, edge: EdgeId, range: (f64, f64), source: Name, continuity: Continuity) -> Part {
    let part = edge_part(world, edge, range, source, continuity);
    let on = part.on_edge().expect("a part along an edge").clone();
    Part {
        kind: PartKind::Rim(on),
        ..part
    }
}

/// How long a gap between the chosen ones of `parts` may be to be too short to see or pick: [`SLIVER_REL`] of their
/// length together.
///
/// # Cost
/// The length of every curve.
fn reach_of(parts: &[Part]) -> f64 {
    let chosen = parts.iter().filter(|part| part.closing().is_none());
    SLIVER_REL * chosen.map(Part::length).sum::<f64>()
}

/// Takes in the gaps between the chosen edges that are too short to pick, closed along the boundary of their body:
/// from each loose end (an end of a part at a vertex that no end of another part meets, [`Corners::of`]) the shortest
/// way over boundary edges not among them to a vertex at another loose end, within [`SLIVER_REL`] of the parts'
/// length. An edge taken in asks for the lesser continuity of the two parts whose ends its way joins.
/// Returns the length limit for a remaining gap ending inside an Edge, or None without a loose Vertex.
fn with_slivers(world: &World, parts: &mut Vec<Part>) -> Option<f64> {
    let corners = corners_of(parts);
    // per loose end: its vertex, its corner, its part
    let loose: Vec<(VertexId, usize, usize)> = (0..parts.len())
        .flat_map(|i| [(i, false), (i, true)])
        .filter(|&(i, at_end)| corners.ends_at(i, at_end) == 1)
        .filter_map(|(i, at_end)| {
            let end = parts[i].ends[usize::from(at_end)];
            end.vertex.map(|v| (v, corners.at(i, at_end), i))
        })
        .collect();
    if loose.is_empty() {
        return None;
    }
    let reach = reach_of(parts);
    let chosen: Vec<EdgeId> = parts.iter().filter_map(Part::edge).collect();
    let mut bodies: Vec<BodyId> = chosen
        .iter()
        .filter_map(|&e| world.edge(e).lanes().next().map(|lane| lane.face().body().id()))
        .collect();
    bodies.sort_unstable();
    bodies.dedup();
    let mut free: Vec<(EdgeId, f64)> = Vec::new();
    for &b in &bodies {
        for e in world.body(b).edges() {
            let id = e.id();
            if e.lanes().count() == 1 && !chosen.contains(&id) && !free.iter().any(|f| f.0 == id) {
                let l = e.curve().length(e.t0(), e.t1()).unwrap_or(f64::INFINITY);
                if l <= reach {
                    free.push((id, l));
                }
            }
        }
    }
    for (v, start, from) in loose {
        // the ways from v, the shortest grown first
        let mut ways: Vec<(f64, VertexId, Vec<EdgeId>)> = vec![(0.0, v, Vec::new())];
        while let Some(i) = (0..ways.len()).min_by(|&a, &b| ways[a].0.total_cmp(&ways[b].0)) {
            let (len, at, way) = ways.swap_remove(i);
            if at != v {
                let vertex = world.vertex(at);
                let here = corners.near(PieceEnd {
                    point: vertex.point(),
                    tol: vertex.tolerance(),
                });
                match here.map(|c| (c, corners.count(c))) {
                    None => {}
                    Some((c, 1)) if c != start => {
                        let to = corners.first_end(c).0;
                        let continuity = parts[from].continuity.min(parts[to].continuity);
                        for &e in &way {
                            let source = world
                                .edge(e)
                                .name()
                                .cloned()
                                .unwrap_or_else(|| parts[from].source.clone());
                            let whole = (world.edge(e).t0(), world.edge(e).t1());
                            parts.push(rim_part(world, e, whole, source, continuity));
                        }
                        break;
                    }
                    // (back at its own end, or the chain passes there: no way on)
                    Some(_) => continue,
                }
            }
            for &(e, l) in &free {
                let edge = world.edge(e);
                let (s, t) = (edge.start().map(|x| x.id()), edge.end().map(|x| x.id()));
                let taken = parts.iter().any(|p| p.edge() == Some(e));
                if (s == Some(at) || t == Some(at)) && len + l <= reach && !way.contains(&e) && !taken {
                    let other = if s == Some(at) { t } else { s };
                    if let Some(other) = other {
                        ways.push((len + l, other, way.iter().copied().chain([e]).collect()));
                    }
                }
            }
        }
    }
    Some(reach)
}

/// Trim a terminal Edge to a loose end of a different chain. Its attached end fixes which portion to keep.
/// A terminal that could take part in two joins makes the selection ambiguous. Collect all cuts before
/// applying any, so the order of selection cannot choose between them.
///
/// For m loose ends of n pieces, O(m²) projections and O(n) corner comparisons per projection, O(m) space.
fn trim_overhangs(parts: &mut [Part], chains: &[Chained], corners: &Corners) -> bool {
    let loose: Vec<_> = chains
        .iter()
        .enumerate()
        .filter(|(_, chain)| !chain.closed)
        .flat_map(|(i, chain)| chain.terminals().map(|(piece, end)| (i, piece, end)))
        .collect();
    let mut used = vec![false; loose.len()];
    let mut cuts = Vec::new();
    for (a, &(chain, i, at_end)) in loose.iter().enumerate() {
        let part = &parts[i];
        if part.edge().is_none() || chains[chain].steps.len() == 1 {
            continue;
        }
        for (b, &(other, j, side)) in loose.iter().enumerate() {
            if other == chain {
                continue;
            }
            let target = parts[j].ends[usize::from(side)];
            let Some((t, foot)) =
                target.interior_foot(&part.curve, (part.t0, part.t1), part.tol, corners, corners.at(j, side))
            else {
                continue;
            };
            if used[a] || used[b] {
                return false;
            }
            used[a] = true;
            used[b] = true;
            cuts.push((i, at_end, t, foot));
        }
    }
    for &(i, at_end, t, foot) in &cuts {
        let part = &mut parts[i];
        if at_end {
            part.t1 = t;
        } else {
            part.t0 = t;
        }
        part.ends[usize::from(at_end)] = foot;
    }
    !cuts.is_empty()
}

/// Join the current ends and report all pieces of a branch in stable name order, or the end of a piece that lies where
/// a whole closed curve starts ([`Corners::end_on_closed`]).
fn joined(parts: &[Part], corners: &Corners) -> Result<Vec<Chained>, MeowError> {
    corners.chains().map_err(|meeting| {
        if let Some(open) = corners.end_on_closed(&meeting, &ends_of(parts), |i| parts[i].source.clone()) {
            return MeowError::NotClosed(Box::new(open));
        }
        let mut names: Vec<_> = meeting.into_iter().map(|i| parts[i].source.clone()).collect();
        names.sort();
        names.dedup();
        MeowError::NotAChain(names)
    })
}

/// A short portion of a free Edge that joins the two loose ends. One terminal is a Vertex of that
/// Edge, the other projects into its interior. Return the portion only when there is a unique choice,
/// with its direction from the end of the chain to the start.
fn closing_sliver(
    world: &World,
    parts: &[Part],
    open: &Chained,
    corners: &Corners,
    reach: f64,
) -> Option<(Part, bool)> {
    let [first, last] = open.terminals();
    let mut found = None;
    for ((i, side), (j, other), from_last) in [(last, first, true), (first, last, false)] {
        let Some(v) = parts[i].ends[usize::from(side)].vertex else {
            continue;
        };
        let target = parts[j].ends[usize::from(other)];
        for edge in world.vertex(v).edges() {
            if edge.lanes().count() != 1 || parts.iter().any(|p| p.edge() == Some(edge.id())) {
                continue;
            }
            let Some((t, _)) = target.interior_foot(
                edge.curve(),
                (edge.t0(), edge.t1()),
                edge.tolerance(),
                corners,
                corners.at(j, other),
            ) else {
                continue;
            };
            let along = edge.start().is_some_and(|start| start.id() == v);
            let range = if along { (edge.t0(), t) } else { (t, edge.t1()) };
            let Ok(length) = edge.curve().length(range.0, range.1) else {
                continue;
            };
            if compare_with_tolerance(length, reach, LINEAR_RESOLUTION) != Comparison::Less {
                continue;
            }
            if found.is_some() {
                return None;
            }
            let name = edge.name().cloned().unwrap_or_else(|| parts[i].source.clone());
            let continuity = parts[i].continuity.min(parts[j].continuity);
            found = Some((rim_part(world, edge.id(), range, name, continuity), along == from_last));
        }
    }
    found
}

/// Join the parts at their ends. Complete one remaining open chain along a short portion of a free Edge
/// or by a straight segment in position only.
///
/// # Errors
/// [`MeowError::NotAChain`] where more than two ends meet; [`MeowError::NotClosed`] where a chain stays open (two
/// chains of which one is open).
fn chains_of(world: &World, parts: &mut Vec<Part>, reach: Option<f64>) -> Result<Vec<Chain>, MeowError> {
    let mut corners = corners_of(parts);
    let mut chained = joined(parts, &corners)?;
    if chained.iter().filter(|c| !c.closed).nth(1).is_some() && trim_overhangs(parts, &chained, &corners) {
        corners = corners_of(parts);
        chained = joined(parts, &corners)?;
    }
    let chain = |c: &Chained| -> Chain { c.steps.iter().map(|&(part, back)| (part, !back)).collect() };
    match chained.iter().position(|c| !c.closed) {
        None => Ok(chained.iter().map(chain).collect()),
        Some(0) if chained.len() == 1 => {
            let open = &chained[0];
            let [(b, at_b), (a, at_a)] = open.terminals();
            let (p, q) = (parts[a].ends[usize::from(at_a)], parts[b].ends[usize::from(at_b)]);
            let len = p.point.dist(q.point);
            if len <= LINEAR_RESOLUTION || len.is_nan() {
                return Err(not_closed(parts, &corners, &chained));
            }
            let source = parts[a].source.clone();
            let mut closed = chain(open);
            if let Some(reach) = reach
                && compare_with_tolerance(len, reach, LINEAR_RESOLUTION) != Comparison::Greater
                && let Some((part, forward)) = closing_sliver(world, parts, open, &corners, reach)
            {
                closed.push((parts.len(), forward));
                parts.push(part);
                return Ok(vec![closed]);
            }
            parts.push(Part {
                curve: Curve::Line(Line::new(p.point, (q.point - p.point) * (1.0 / len))),
                t0: 0.0,
                t1: len,
                tol: LINEAR_RESOLUTION,
                source,
                continuity: Continuity::G0,
                ends: [p, q],
                kind: PartKind::Line,
            });
            closed.push((parts.len() - 1, true));
            Ok(vec![closed])
        }
        Some(_) => Err(not_closed(parts, &corners, &chained)),
    }
}

/// The chain run against the lane of its first part that bounds one face: the fill continues that face across it.
fn directed(parts: &[Part], chain: Chain) -> Chain {
    let first = chain
        .iter()
        .find_map(|&(part, forward)| parts[part].lane().map(|lane| (lane.1, forward)));
    match first {
        Some((direction, forward)) if (direction == Direction::Along) == forward => {
            chain.iter().rev().map(|&(part, forward)| (part, !forward)).collect()
        }
        _ => chain,
    }
}

/// Two chains without lanes turned so that the larger runs counterclockwise and the smaller clockwise about the
/// normal of their points' best plane; a chain with a lane keeps its direction, and the other is turned against it.
fn oriented(parts: &[Part], mut chains: Vec<Chain>) -> Vec<Chain> {
    if chains.len() != 2 {
        return chains;
    }
    let pts: Vec<Vec<Vec3>> = chains.iter().map(|chain| chain_points(parts, chain)).collect();
    let all: Vec<Vec3> = pts.iter().flatten().copied().collect();
    let centre = all.iter().fold(Vec3::ZERO, |s, &p| s + p) * (1.0 / all.len() as f64);
    let area = |pts: &[Vec3]| -> Vec3 {
        (0..pts.len()).fold(Vec3::ZERO, |s, i| {
            s + (pts[i] - centre).cross(pts[(i + 1) % pts.len()] - centre)
        })
    };
    let (a, b) = (area(&pts[0]), area(&pts[1]));
    let fixed = |chain: &Chain| chain.iter().any(|&(part, _)| parts[part].lane().is_some());
    let reverse = |chain: &Chain| -> Chain { chain.iter().rev().map(|&(part, forward)| (part, !forward)).collect() };
    let (outer, inner) = if a.length() >= b.length() { (0, 1) } else { (1, 0) };
    let normal = if fixed(&chains[outer]) || !fixed(&chains[inner]) {
        [a, b][outer]
    } else {
        -[a, b][inner]
    };
    for (k, sign) in [(outer, 1.0), (inner, -1.0)] {
        if !fixed(&chains[k]) && [a, b][k].dot(normal) * sign < 0.0 {
            chains[k] = reverse(&chains[k]);
        }
    }
    chains
}

/// Points along a chain, [`PLANE_SAMPLES`] per part, in its direction.
fn chain_points(parts: &[Part], chain: &Chain) -> Vec<Vec3> {
    chain
        .iter()
        .flat_map(|&(part, forward)| {
            let p = &parts[part];
            (0..PLANE_SAMPLES).map(move |i| {
                let s = i as f64 / PLANE_SAMPLES as f64;
                p.curve.eval(if forward {
                    p.t0 + (p.t1 - p.t0) * s
                } else {
                    p.t1 - (p.t1 - p.t0) * s
                })
            })
        })
        .collect()
}

/// The planar face of a planar chain whose faces beside the plane keeps the continuity asked for (their normals
/// along the plane's, and planes beside from G2 on); `None` where the chain is not such a chain.
fn planar(
    world: &mut World,
    parts: &[Part],
    chain: &Chain,
    name: &mut impl FnMut(MeowCell<'_>) -> Name,
) -> Option<Result<BodyId, MeowFailure>> {
    let pts = chain_points(parts, chain);
    let centre = pts.iter().fold(Vec3::ZERO, |s, &p| s + p) * (1.0 / pts.len() as f64);
    let normal = (0..pts.len())
        .fold(Vec3::ZERO, |s, i| {
            s + (pts[i] - centre).cross(pts[(i + 1) % pts.len()] - centre)
        })
        .normalized();
    let normal = normal?;
    let size = pts.iter().fold(0.0f64, |m, p| m.max(p.dist(centre)));
    if pts
        .iter()
        .any(|p| (*p - centre).dot(normal).abs() > PLANAR_REL * size.max(1.0))
    {
        return None;
    }
    let keeps = chain.iter().all(|&(part, _)| {
        let p = &parts[part];
        let Some((face, _, pcurve)) = p.lane() else { return true };
        if p.continuity == Continuity::G0 {
            return true;
        }
        let f = world.face(*face);
        if p.continuity >= Continuity::G2 && !matches!(f.surface(), Surface::Plane(_)) {
            return false;
        }
        (0..=NORMAL_SAMPLES).all(|i| {
            let t = p.t0 + (p.t1 - p.t0) * i as f64 / NORMAL_SAMPLES as f64;
            let uv = pcurve.eval(t);
            let d = f.surface().derivatives(uv.x, uv.y, 1);
            d.at(1, 0)
                .cross(d.at(0, 1))
                .normalized()
                .is_some_and(|n| n.cross(normal).length() <= SAME_ANGLE)
        })
    });
    if !keeps {
        return None;
    }
    let curves: Vec<(BoundaryCurve, bool, Corner)> = chain
        .iter()
        .enumerate()
        .map(|(k, &(part, forward))| {
            let (end, start) = joint(parts, chain, k);
            let corner = Corner {
                point: end.point,
                tol: end.apart(&start),
            };
            (parts[part].as_curve(), !forward, corner)
        })
        .collect();
    let against = chain.iter().enumerate().find_map(|(k, &(part, _))| {
        parts[part].lane().map(|lane| AgainstCurve {
            curve: k,
            direction: lane.1,
        })
    });
    let side = PlanarSide {
        planes: Vec::new(),
        against,
    };
    let sheet = planar_face_of_loop(world, side, &curves, |cell| match cell {
        PlanarCell::Body => name(MeowCell::Body),
        PlanarCell::Face(sources) => name(MeowCell::Face(sources)),
        PlanarCell::Edge(source) => name(MeowCell::Edge(source)),
    });
    Some(sheet.map_err(|error| match error {
        PlanarError::Crosses(..) | PlanarError::NoArea(_) | PlanarError::NotPlanar(_) => MeowFailure::NoDomain,
        PlanarError::NotClosed(_) | PlanarError::NotAChain(_) => unreachable!("the chain is closed"),
    }))
}

/// The sheet of the fill: a vertex per joint of a chain, an edge per part with its curve on the fill, the lanes in the
/// direction of the chains, chained in the parameter plane where the fill is closed round a ring, and one face facing
/// so that its outer loop runs counterclockwise about its normal (outward where the loop runs counterclockwise in the
/// parameters); removed again where it is no valid face.
fn built(
    world: &mut World,
    parts: &[Part],
    chains: &[Chain],
    fill: pm_geometric_algorithms::MeowFill,
    name: &mut impl FnMut(MeowCell<'_>) -> Name,
) -> Result<Built, MeowFailure> {
    let surface = Surface::Nurbs(std::sync::Arc::new(fill.surface));
    let mut gap = GAP_MARGIN * fill.deviation;
    // the curves on the fill, per part
    let mut pcurves: Vec<Option<(PCurve, f64)>> = vec![None; parts.len()];
    for chain in chains {
        for &(part, _) in chain {
            let p = &parts[part];
            // Periodic over one period of the curve; a part that closes on itself on a curve without a period (a
            // closed B-spline) runs over its whole range and gets a curve in the parameter plane that ends where it
            // starts, up to the winding.
            let (end, start) = joint(parts, chain, 0);
            let closed = chain.len() == 1 && p.curve.period().is_some() && meet(end.piece_end(), start.piece_end());
            let (pcurve, deviation) = p
                .curve
                .pcurve_on(&surface, p.t0, p.t1, closed)
                .map_err(|_| MeowFailure::Surface)?;
            pcurves[part] = Some((pcurve, GAP_MARGIN * deviation));
        }
    }
    // (the tolerant edges and vertices the fill needs, within the largest local tolerance: what an operation creates
    // stays within it, whatever the world admits for the bodies of a file)
    let widest = pcurves
        .iter()
        .flatten()
        .fold(gap, |m, (_, tol)| larger_tolerance(m, *tol));
    if exceeds_local_tolerance(widest) {
        // The margin covers separation between samples. If it exceeds the budget, bound the actual
        // separation of every Curve and its fitted PCurve over the entire interval instead.
        let allowed = Range::new(LINEAR_RESOLUTION, MAX_LOCAL_TOL);
        gap = LINEAR_RESOLUTION;
        for (part, laid) in parts.iter().zip(&mut pcurves) {
            if let Some((pcurve, tol)) = laid {
                *tol = part
                    .curve
                    .verified_on_surface(&surface, pcurve, part.t0, part.t1, allowed)
                    .map_err(|_| MeowFailure::OffEdges)?;
                gap = larger_tolerance(gap, *tol);
            }
        }
    }
    let facing = if fill.outward { Facing::Outward } else { Facing::Inward };
    let mut sources: Vec<Name> = parts.iter().map(|p| p.source.clone()).collect();
    sources.sort();
    sources.dedup();
    let body = world.add_body(BodyKind::Sheet, name(MeowCell::Body));
    let shell = world.add_shell(body);
    let mut specs = Vec::with_capacity(chains.len());
    let mut edges: Vec<Option<EdgeId>> = vec![None; parts.len()];
    for chain in chains {
        let n = chain.len();
        // the vertex at the start of each part of the chain, none for one part that closes on itself without one
        let vertices: Vec<Option<VertexId>> = (0..n)
            .map(|k| {
                let (end, start) = joint(parts, chain, k);
                if n == 1 && start.vertex.is_none() && meet(end.piece_end(), start.piece_end()) {
                    return None;
                }
                let tol = largest_tolerance([start.tol, start.apart(&end), gap, LINEAR_RESOLUTION]);
                Some(world.add_vertex(start.point, Some(tol), None))
            })
            .collect();
        let mut lanes = Vec::with_capacity(n);
        for k in 0..n {
            let (part, forward) = chain[k];
            let p = &parts[part];
            let (pcurve, laid_tolerance) = pcurves[part].clone().expect("laid");
            let (from, to) = (vertices[k], vertices[(k + 1) % n]);
            let (start, end) = if forward { (from, to) } else { (to, from) };
            let tol = largest_tolerance([p.tol, laid_tolerance, gap, LINEAR_RESOLUTION]);
            let edge = world.add_edge(
                p.curve.clone(),
                p.t0,
                p.t1,
                start,
                end,
                Some(tol),
                Some(name(MeowCell::Edge(&p.source))),
            );
            edges[part] = Some(edge);
            let lane = LaneSpec {
                edge,
                direction: if forward { Direction::Along } else { Direction::Against },
                pcurve,
            };
            lanes.push((lane, p.t0, p.t1));
        }
        specs.push(LoopSpec {
            lanes: aligned(world, &surface, lanes, None, facing),
        });
    }
    let face = world.add_face(shell, surface, facing, name(MeowCell::Face(&sources)), None, specs);
    if !world.check_faces(&[face]).is_empty() {
        world.remove_body(body);
        return Err(MeowFailure::Invalid);
    }
    let edges = edges
        .into_iter()
        .map(|edge| edge.expect("every part lies in one chain"))
        .collect();
    Ok(Built { body, edges })
}

#[cfg(test)]
mod tests {
    use pm_naming::Token;

    use super::*;

    #[test]
    fn a_gap_as_long_as_the_limit_is_a_step() {
        let gap = |length: f64, closing: GapClosing| ClosedGap {
            between: [1, 4].map(|n| Name::numbered(None, Token::Line, n)),
            at: Vec3::ZERO,
            length,
            closing,
        };
        let reach = 0.04;
        let is_step = |length: f64, closing: GapClosing| step_of(&[gap(length, closing)], || reach).is_some();
        assert!(is_step(0.5 * reach, GapClosing::Line));
        assert!(is_step(reach + 0.5 * LINEAR_RESOLUTION, GapClosing::Line));
        assert!(!is_step(reach + 2.0 * LINEAR_RESOLUTION, GapClosing::Line));
        assert!(!is_step(0.5 * reach, GapClosing::Rim));
        assert!(!is_step(0.5 * reach, GapClosing::Vertex));
    }
}
