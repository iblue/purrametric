//! Rebuilding Faces as B-spline nets and editing their control points ([`crate::OperationsWorld::freeform`]): every
//! chosen Face gets the net S = B + Π_V(D) of a chosen space over its square map, B the net nearest to the Face that
//! meets the conditions of its held Edges ([`freeform_base`]) and D the edits ([`freeform_edited`]). The topology does
//! not change: every Face, Edge and Vertex keeps its ID and name.
//!
//! **The sides map** uses the four sides of the Face ([`SidesMap`]): its four sides ([`FaceAlgorithmsFaceRef::sides`])
//! in the sense of its Loop, the first along the `direction` Edge, or along the pair of opposite sides over which the
//! parameter u of the Surface changes more (the first of the pair in the order of the sides; where both pairs change
//! u alike, the first side if the space is the same in both directions). In the sense of the Loop the Face lies left
//! of its sides seen from its normal, so S_s × S_t is the normal of the Face: the rebuilt Face faces along its new
//! Surface.
//!
//! **The condition of an Edge** is the one asked, or by default: an open Edge free, a shared Edge G1 where its Faces
//! join smoothly by the tangency rule of the kernel ([`FaceAlgorithmsEdgeRef::joins_smoothly_along`]), G0 otherwise.
//! A held Edge is held to what lies on its other side in the result, and keeps its curve:
//!
//! - an open held Edge to the Face itself before the rebuild;
//! - a shared Edge whose other Face stays to that Face;
//! - a shared Edge between two rebuilt Faces to the mean of both before the rebuild, so that the result does not
//!   depend on the order of the Faces;
//! - an open Edge with a target ([`EdgeJoint::target`]) to the Face at the target Edge, over the whole of it or the
//!   part beside the Edge ([`TargetPart`]). The ends that lie nearer to each other come together, and the target is
//!   seen from the side that continues the rebuilt Face. A target with two Faces gives the one whose continuation runs
//!   more nearly into the rebuilt Face, the one with the lower ID where both do alike. An Edge that lies on its target
//!   already (no part, [`JointTarget::part`]) stays there;
//! - a free Edge, which must be open ([`FreeformError::FreeOnSharedEdge`]), to nothing.
//!
//! The curve of an Edge that is free or comes to a target becomes the curve of its PCurve on the new Surface, and a Vertex
//! where only such Edges meet moves onto the new Surface. The tolerance of every other held Edge becomes its gap, that
//! of a Vertex at one covers the ends there.
//!
//! **Accepted** is a result whose held Edges and their Vertices stay within [`MAX_LOCAL_TOL`] and in which no rebuilt
//! Face cuts a Face of its Body ([`FaceAlgorithmsBodyRef::crossing_faces_of`], which leaves out the Faces that share an
//! Edge or a Vertex with it). How far the Faces at a shared held Edge or at a target are from continuing each other is
//! measured and reported ([`FreeformEdge::joint`], [`FreeformEdge::missed`]), not judged here.
//!
//! **The distance** of the new Surface from the Face before is reported with its place ([`FreeformFace::deviation`]).
//! It is taken over the whole square of the net, which on a rectangular net reaches beyond the trims of the Face.
//!
//! A Face with non-winding trims can use a rectangular net over its parameter bounds. The original
//! free PCurves are mapped into the unit square at the same Edge parameters. Held Edges can occupy
//! all or part of a side. Their conditions apply to the rows along that side.
//!
//! The remaining limits are trims whose images need another parameter ([`NoChartReason::BoxMap`]),
//! the tube map ([`NoChartReason::Tube`]), Edges held through spans, the spans chosen by a tolerance, the reliefs at
//! Vertices where two held Edges are incompatible (the acceptance fails there instead), the continuity of an open
//! Edge held to the Face before the rebuild (which is gone from the result and is not measured), targets that are curves
//! without a Face, and the crossings of a rebuilt Face with the Faces that share an Edge or a Vertex with it.

use std::collections::{BTreeMap, BTreeSet};
use std::sync::Arc;

use pm_analysis::JointMismatch;
use pm_analysis::prelude::*;
use pm_face_algorithms::prelude::*;
use pm_geometric_algorithms::prelude::*;
use pm_geometric_algorithms::{
    EditEntry, EditLayer, EditStroke, EntryReport, FoldingEdit, FreeformBase, FreeformDeviation, FreeformDistance,
    FreeformEditError, FreeformEdits, FreeformFitError, FreeformInput, FreeformJoint, FreeformPiece, NetSpace,
    OtherSide, freeform_base, freeform_edited, freeform_places,
};
use pm_geometry::{
    Continuity, Curve, CurveEval, Frame2, Line2, NurbsSurface, PCurve, PCurveEval, SQUARE_SIDES, SidePiece, SidesMap,
    SquareMapError, Surface, SurfaceCurve, SurfaceEval,
};
use pm_numerics::{
    ANGULAR_RESOLUTION, Box2, Comparison, LINEAR_RESOLUTION, MAX_LOCAL_TOL, SolveError, Vec2, Vec3,
    agrees_to_order_within, compare_parameters, compare_with_tolerance, largest_exact, part_bounds, same_parameter,
    total_order_key,
};
use pm_oriented_geometry::prelude::*;
use pm_topology::{Direction, EdgeId, EdgeRef, FaceId, Facing, LaneId, LaneRef, VertexId, World};

use crate::CONVEXITY_SAMPLES;

/// The degrees and spans per direction a lightest net is sought among ([`crate::OperationsWorld::lightest_net`]), from the
/// one preferred most: a single span at every degree up to 7, beyond which a net sways between its control points, then
/// quintic spans, which join with four continuous derivatives.
const LIGHT_SPACES: [(usize, usize); 12] = [
    (1, 1),
    (2, 1),
    (3, 1),
    (4, 1),
    (5, 1),
    (6, 1),
    (7, 1),
    (5, 4),
    (5, 6),
    (5, 8),
    (5, 12),
    (5, 16),
];

/// Which part of a target Edge a side comes to lie on.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TargetPart {
    /// All of it: the ends of the side at the ends of the target.
    Whole,
    /// The part between the points nearest to the ends of the side.
    Beside,
}

/// The Edge a side of a rebuilt Face is brought to.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct JointTarget {
    /// The Edge, on no rebuilt Face.
    pub edge: EdgeId,
    /// The part of it; none where the Edge of the side lies on it already, on the same Curve in the same parameters: it
    /// keeps its Curve then, and the Face beside the target is what it is held to.
    pub part: Option<TargetPart>,
}

/// How the rows of a net at an Edge differ from those the Face gives them ([`FreeformJoint`]). Without meaning on a free
/// Edge.
///
/// Invariant: as [`FreeformJoint`]. Established by whoever checks the numbers of the user.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct EdgeJoint {
    /// What an open Edge is brought to; none to leave it where it is.
    pub target: Option<JointTarget>,
    /// The length of the derivative across, against the one the Face has.
    pub tension: f64,
    /// How far the third row slides along the derivative across, in distances of the first two rows.
    pub fullness: f64,
    /// The number of rows behind the held ones that follow them.
    pub blend: usize,
}

impl EdgeJoint {
    /// The joint that takes the rows as the Face gives them.
    pub const NONE: EdgeJoint = EdgeJoint {
        target: None,
        tension: FreeformJoint::NONE.tension,
        fullness: FreeformJoint::NONE.fullness,
        blend: FreeformJoint::NONE.blend,
    };

    /// The joint of the fit, over the range `target` of the parameter of the target.
    fn over(&self, target: Option<[f64; 2]>) -> FreeformJoint {
        FreeformJoint {
            target,
            tension: self.tension,
            fullness: self.fullness,
            blend: self.blend,
        }
    }
}

/// The edits of the net of one Face, in the order they apply ([`FreeformEdits`]).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct FreeformFaceEdits {
    /// The enabled entries, in the order of their list.
    pub entries: Vec<EditEntry>,
    /// The layer over them.
    pub layer: Option<EditLayer>,
    /// The strokes after the layer.
    pub strokes: Vec<EditStroke>,
}

/// What a Freeform rebuilds and how.
///
/// Invariant: none beyond the preconditions of [`crate::OperationsWorld::freeform`].
#[derive(Clone, Debug, PartialEq)]
pub struct FreeformSpec {
    /// The Faces rebuilt, each on its own.
    pub faces: Vec<FaceId>,
    /// The space of the nets: degree and spans per direction.
    pub space: NetSpace,
    /// The Edge along which the first direction runs; none for the default of the module.
    pub direction: Option<EdgeId>,
    /// The Vertices between the four sides, for a Face whose Loop has more or fewer corners; none for the corners the Loop
    /// has. Only with one Face.
    pub corners: Option<[VertexId; SQUARE_SIDES]>,
    /// The conditions asked per Edge: an order, or none for free. Edges not listed take the default, G1 with a target.
    pub conditions: BTreeMap<EdgeId, Option<Continuity>>,
    /// How the rows at an Edge differ from those the Face gives them; [`EdgeJoint::NONE`] for an Edge not listed.
    pub joints: BTreeMap<EdgeId, EdgeJoint>,
    /// How far the base nets may leave the Faces to run more evenly, in mm; 0 for the nearest nets.
    pub softness: f64,
    /// The edits per Face; a Face not listed has none.
    pub edits: BTreeMap<FaceId, FreeformFaceEdits>,
}

impl FreeformSpec {
    /// The rebuild of `faces` as nets of `space`, nearest to the Faces, with the default conditions, directions and corners
    /// and without edits.
    pub fn new(faces: Vec<FaceId>, space: NetSpace) -> FreeformSpec {
        FreeformSpec {
            faces,
            space,
            direction: None,
            corners: None,
            conditions: BTreeMap::new(),
            joints: BTreeMap::new(),
            softness: 0.0,
            edits: BTreeMap::new(),
        }
    }
}

/// Why an Edge is not brought to its target.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TargetReason {
    /// The Edge has a Face beside it, from which it would come off.
    Shared,
    /// The target lies on a rebuilt Face, which is gone when the Edge would come to it.
    OnRebuilt,
    /// The target bounds no Face, so nothing continues there.
    NoFace,
    /// The points of the target nearest to the ends of the Edge are one: nothing of it lies beside the Edge.
    NothingBeside,
}

/// Why a Face has no square map.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum NoChartReason {
    /// A pole of the Surface lies within the map.
    Pole,
    /// The Face winds around a periodic Surface without being a tube.
    Wraps,
    /// The map leaves the range where the Surface is defined and regular.
    OutsideSurface,
    /// The Face is bounded by two rings of a tube, whose map is not built.
    Tube,
    /// The Face needs a rectangular map but a trim cannot be carried or needs a constraint through the net.
    BoxMap,
}

/// Why a Freeform fails.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum FreeformError {
    /// A Face has no square map.
    NoChart {
        /// The Face.
        face: FaceId,
        /// Why.
        reason: NoChartReason,
    },
    /// The `direction` Edge is no Edge of a chosen Face.
    DirectionNotOnFace {
        /// The Edge.
        edge: EdgeId,
    },
    /// Without a `direction`, both pairs of sides of a Face change u alike, and the space differs per direction.
    DirectionAmbiguous {
        /// The Face.
        face: FaceId,
    },
    /// A shared Edge is asked to be free.
    FreeOnSharedEdge {
        /// The Edge.
        edge: EdgeId,
    },
    /// The two rebuilt Faces of a held Edge fold back onto each other there: no common tangent plane.
    NoCommonTangentPlane {
        /// The Edge.
        edge: EdgeId,
    },
    /// The Face beside a held Edge has no normal or no curvature at a place of the Edge.
    NoTarget {
        /// The Edge.
        edge: EdgeId,
    },
    /// A held Edge, or a Vertex at one, lies farther than [`MAX_LOCAL_TOL`] from the new Face.
    EdgeOff {
        /// The Edge.
        edge: EdgeId,
        /// Its gap, in mm.
        gap: f64,
    },
    /// An Edge cannot be brought to its target.
    TargetRefused {
        /// The Edge.
        edge: EdgeId,
        /// The target.
        target: EdgeId,
        /// Why.
        reason: TargetReason,
    },
    /// The Loop of the Face does not come through the four Vertices picked as its corners.
    CornersNotOnFace {
        /// The Face.
        face: FaceId,
    },
    /// The net of a Face is not regular with its layer and its strokes, and is regular with its entries alone.
    LayerFolds {
        /// The Face.
        face: FaceId,
    },
    /// The net of a Face is not regular: the base net, or the sum of the entries up to `entry`.
    Folds {
        /// The Face.
        face: FaceId,
        /// The first entry of the Face whose sum with the ones before folds the net; none where the base net folds.
        entry: Option<usize>,
    },
    /// The base net of a Face is not regular, and is with this Edge and every other one held to G1 at most: the curvature
    /// or its rate that the Edge asks for turns the rows of the net back over each other.
    EdgeFolds {
        /// The Face.
        face: FaceId,
        /// The first Edge of the Face, in the order of its Loop, whose order alone folds the net.
        edge: EdgeId,
        /// The order it is held to, G2 or G3.
        order: Continuity,
        /// True if no net at all has this order along the whole Edge: a held Edge at one of its ends keeps its Curve,
        /// which bends there otherwise than the Face beside does in the same direction.
        ends_differ: bool,
    },
    /// A rebuilt Face cuts another Face of its Body.
    Crosses {
        /// The rebuilt Face, or the first of the pair.
        face: FaceId,
        /// The other Face.
        other: FaceId,
    },
    /// The Face is not symmetric to the plane of a mirrored entry in its net.
    NotSymmetric {
        /// The Face.
        face: FaceId,
        /// The entry of the Face, a stroke behind its entries.
        entry: usize,
    },
    /// A least squares, the length of a side or a measure of continuity does not converge.
    NotConverged {
        /// The Face.
        face: FaceId,
    },
}

/// The condition of an Edge of a rebuilt Face.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FreeformEdge {
    /// The Edge.
    pub edge: EdgeId,
    /// Its default condition (none: free).
    pub default: Option<Continuity>,
    /// The condition used (none: free).
    pub used: Option<Continuity>,
    /// The Edge it is brought to or lies on.
    pub target: Option<EdgeId>,
    /// Whether it goes with the new Surface instead of staying where it is: a free one, and one brought to a target.
    pub follows: bool,
    /// The side of the net it lies along, 0 to 3 as in [`SidesMap`]: from it the held rows count inward. None for a free
    /// trim of a rectangular net.
    pub side: Option<usize>,
    /// How far the Faces are from continuing each other there: at a held Edge between two Faces and at a target.
    pub joint: Option<JointMismatch>,
    /// The first order of the condition `joint` misses by the kernel's tolerance of continuity
    /// ([`JointMismatch::missed`]) with its mismatch, G0 where a target is farther than [`MAX_LOCAL_TOL`].
    pub missed: Option<(Continuity, f64)>,
}

/// An Edge of a Face a Freeform rebuilds, with the condition it has before anything is computed.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct FreeformEdgeChoice {
    /// The Edge.
    pub edge: EdgeId,
    /// Its default condition (none: free).
    pub default: Option<Continuity>,
    /// The condition the Freeform asks for, its default where it asks for none (none: free).
    pub used: Option<Continuity>,
    /// The side of the net it lies along, as in [`FreeformEdge::side`]; none where the Face has no four sides or the first
    /// of them is undecided.
    pub side: Option<usize>,
}

/// What a Freeform did to one Face.
#[derive(Clone, Debug)]
pub struct FreeformFace {
    /// The Face.
    pub face: FaceId,
    /// The selected direction Edge or the first Edge in net order. On an automatic box the net runs along u.
    pub direction: EdgeId,
    /// The base net B.
    pub base: Arc<NurbsSurface>,
    /// Per control point of the net whether a held Edge binds it.
    pub bound: Vec<bool>,
    /// The new Surface S.
    pub surface: Arc<NurbsSurface>,
    /// Its Edges in the order of its sides with their conditions.
    pub edges: Vec<FreeformEdge>,
    /// Per entry of the Face, and then per stroke that moves control points, what it moved.
    pub entries: Vec<EntryReport>,
    /// The layer and the strokes of the Face as one layer in the space of the net; none where it has neither.
    pub layer: Option<EditLayer>,
    /// The degree and spans of the net the Face had; none where it had another Surface.
    pub own: Option<NetSpace>,
    /// The Surface the Face had and where the places of the net stand on it: what [`FreeformFace::deviation`] measures
    /// against.
    before: FaceBefore,
}

impl FreeformFace {
    /// How far the new Surface lies from the Face before, over the whole square: also where a rectangular net runs on
    /// beyond the trims of the Face.
    ///
    /// # Cost
    /// That of [`FreeformDeviation::of`], at every call: the operation itself does not measure it.
    pub fn deviation(&self) -> FreeformDeviation {
        FreeformDeviation::of(&self.surface, &self.before.surface, &|s, t| self.before.map.point(s, t))
    }

    /// The largest distance of [`FreeformFace::deviation`] alone.
    ///
    /// # Cost
    /// That of [`FreeformDistance::largest_of`], at every call.
    pub fn largest_deviation(&self) -> FreeformDistance {
        FreeformDistance::largest_of(&self.surface, &self.before.surface, &|s, t| self.before.map.point(s, t))
    }
}

/// The Surface of a Face before its rebuild, with the map of the unit square of its net into the parameter plane.
#[derive(Clone, Debug)]
struct FaceBefore {
    surface: Surface,
    map: SquareMap,
}

/// The map of the unit square of a net into the parameter plane of the Surface it was made for.
#[derive(Clone, Debug)]
enum SquareMap {
    /// Between the four sides of the Face.
    Sides(SidesMap),
    /// Onto the box `bounds` in the axes `frame`.
    Box { frame: Frame2, bounds: Box2 },
}

impl SquareMap {
    /// The parameters that the place (s, t) of the square stands for.
    ///
    /// # Preconditions
    /// s and t lie in [0, 1].
    fn point(&self, s: f64, t: f64) -> Vec2 {
        match self {
            SquareMap::Sides(map) => map.point(s, t),
            SquareMap::Box { frame, bounds } => {
                let size = bounds.max - bounds.min;
                frame.global(bounds.min + Vec2::new(size.x * s, size.y * t))
            }
        }
    }
}

/// The net with the fewest control points that stays within a tolerance of a Face.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LightestNet {
    /// Its space.
    pub space: NetSpace,
    /// The Edge its first direction runs along.
    pub direction: EdgeId,
    /// Its largest distance from the Face.
    pub deviation: FreeformDistance,
}

/// What a Freeform did.
#[derive(Clone, Debug)]
pub struct FreeformReport {
    /// Per rebuilt Face, in the order of the spec.
    pub faces: Vec<FreeformFace>,
    /// The Edges a condition was asked for that lie on no rebuilt Face.
    pub unused: Vec<EdgeId>,
}

/// The planned rebuild of one Face, made from the unchanged World.
struct Plan {
    report: FreeformFace,
    /// Per Edge of `report.edges`, at the same index, its Lane on the Face.
    lanes: Vec<PlannedLane>,
    /// Per direction of the net the number of its fit places less one: the segments its Edges are measured in.
    segments: [usize; 2],
}

/// A Lane and its PCurve on the rebuilt Face.
struct PlannedLane {
    /// The grid direction of a held Lane.
    axis: usize,
    /// Its trim in unit square coordinates at the original Edge parameter.
    carried: PCurve,
    /// The Lane.
    lane: LaneId,
    /// The Lane of the target its Edge is brought to.
    target: Option<LaneId>,
}

/// The reason of a sides map that cannot be made.
fn chart_error(face: FaceId, error: SquareMapError) -> FreeformError {
    let reason = match error {
        SquareMapError::Wraps => NoChartReason::Wraps,
        SquareMapError::Pole => NoChartReason::Pole,
        SquareMapError::OutsideSurface => NoChartReason::OutsideSurface,
        SquareMapError::Degenerate | SquareMapError::Folds => NoChartReason::BoxMap,
        SquareMapError::Length(_) => return FreeformError::NotConverged { face },
    };
    FreeformError::NoChart { face, reason }
}

/// The side the first direction runs along without a `direction` Edge (see the module): 0 or 1.
fn default_rotation(face: FaceId, sides: &[Vec<SidePiece>], space: NetSpace) -> Result<usize, FreeformError> {
    let start = |side: &[SidePiece]| {
        let piece = &side[0];
        piece.curve.eval(if piece.reversed { piece.t1 } else { piece.t0 })
    };
    let corners: Vec<_> = sides.iter().map(|side| start(side)).collect();
    let change = |k: usize| (corners[(k + 1) % SQUARE_SIDES].x - corners[k].x).abs();
    match compare_parameters(change(0) + change(2), change(1) + change(3)) {
        Comparison::Greater => Ok(0),
        Comparison::Less => Ok(1),
        Comparison::Within => match space.degree[0] == space.degree[1] && space.spans[0] == space.spans[1] {
            true => Ok(0),
            false => Err(FreeformError::DirectionAmbiguous { face }),
        },
    }
}

/// The other side of a Lane: its Face's Surface, its curve on it and the sign of its normal.
fn other_side(lane: LaneRef<'_>) -> OtherSide<'_> {
    let face = lane.face();
    OtherSide {
        surface: face.surface(),
        pcurve: lane.pcurve(),
        facing: face.facing().normal_sign(),
    }
}

/// The reason a Face without four sides of Lanes has no square map: a Face between two Loops that each wind around a
/// period of its Surface is a tube, every other one needs the box map.
fn without_sides(world: &World, face: FaceId) -> FreeformError {
    let f = world.face(face);
    let tube = f.loops().count() == 2 && f.loops().all(|l| l.winding() != (0, 0));
    let reason = if tube {
        NoChartReason::Tube
    } else {
        NoChartReason::BoxMap
    };
    FreeformError::NoChart { face, reason }
}

/// Fit along the sides first. A missing or folded sides map leaves the rectangular fit to try, unless the corners are
/// picked.
fn plan(world: &World, face: FaceId, spec: &FreeformSpec, rebuilt: &BTreeSet<FaceId>) -> Result<Plan, FreeformError> {
    match sides_plan(world, face, spec, rebuilt) {
        Err(FreeformError::NoChart {
            reason: NoChartReason::BoxMap,
            ..
        }) if spec.corners.is_none() => box_plan(world, face, spec, rebuilt),
        result => result,
    }
}

/// An Edge of a rebuilt Face as the fit takes it.
struct Boundary<'a> {
    condition: FreeformEdge,
    /// The piece of the net that is held there; none on a free Edge.
    piece: Option<FreeformPiece<'a>>,
    /// The Lane of its target.
    target: Option<LaneId>,
}

/// The joint `spec` asks for at `edge`.
fn joint_of(edge: EdgeRef<'_>, spec: &FreeformSpec) -> EdgeJoint {
    spec.joints.get(&edge.id()).copied().unwrap_or(EdgeJoint::NONE)
}

/// The default condition of an Edge of a rebuilt Face and the one `spec` asks for, by default the first (see the module).
fn conditions(edge: EdgeRef<'_>, spec: &FreeformSpec) -> (Option<Continuity>, Option<Continuity>) {
    let default = match edge.lanes().count() {
        0 | 1 => None,
        _ if edge.joins_smoothly_along(CONVEXITY_SAMPLES) => Some(Continuity::G1),
        _ => Some(Continuity::G0),
    };
    let asked = spec.conditions.get(&edge.id()).copied();
    let used = asked.unwrap_or(match joint_of(edge, spec).target {
        Some(_) => Some(Continuity::G1),
        None => default,
    });
    (default, used)
}

/// Resolve an Edge condition and the Surfaces it must follow. Include all neighbours in the lever.
fn boundary_piece<'a>(
    world: &'a World,
    lane: LaneRef<'a>,
    spec: &FreeformSpec,
    rebuilt: &BTreeSet<FaceId>,
    bounds: &mut pm_numerics::Box3,
) -> Result<Boundary<'a>, FreeformError> {
    let edge = lane.edge();
    let other = edge.lanes().find(|l| l.id() != lane.id());
    let (default, used) = conditions(edge, spec);
    let joint = joint_of(edge, spec);
    if other.is_some() && used.is_none() {
        return Err(FreeformError::FreeOnSharedEdge { edge: edge.id() });
    }
    let brought = used.and(joint.target);
    let condition = FreeformEdge {
        edge: edge.id(),
        default,
        used,
        target: brought.map(|target| target.edge),
        follows: used.is_none() || brought.is_some_and(|target| target.part.is_some()),
        side: None,
        joint: None,
        missed: None,
    };
    if let (Some(order), Some(target)) = (used, brought) {
        if other.is_some() {
            return Err(FreeformError::TargetRefused {
                edge: edge.id(),
                target: target.edge,
                reason: TargetReason::Shared,
            });
        }
        let (beside, range, facing) = target_lane(world, lane, target, rebuilt)?;
        *bounds = bounds.union(&beside.face().space_box());
        let piece = FreeformPiece {
            order: order.order(),
            curve: beside.edge().curve(),
            tol: beside.edge().tolerance(),
            others: vec![OtherSide {
                facing,
                ..other_side(beside)
            }],
            joint: joint.over(Some(range)),
        };
        return Ok(Boundary {
            condition,
            piece: Some(piece),
            target: Some(beside.id()),
        });
    }
    let others = match (used, other) {
        (None, _) => Vec::new(),
        (Some(_), None) => vec![other_side(lane)],
        (Some(_), Some(o)) if rebuilt.contains(&o.face().id()) => vec![other_side(lane), other_side(o)],
        (Some(_), Some(o)) => vec![other_side(o)],
    };
    if let Some(o) = other {
        *bounds = bounds.union(&o.face().space_box());
    }
    let piece = used.map(|order| FreeformPiece {
        order: order.order(),
        curve: edge.curve(),
        tol: edge.tolerance(),
        others,
        joint: joint.over(None),
    });
    Ok(Boundary {
        condition,
        piece,
        target: None,
    })
}

/// The Lane of `target` whose Face the Face of the open `lane` is to continue, the range of its parameter from the start
/// to the end of `lane`, and the sign of the normal of its Surface for which both Faces face alike (see the module).
fn target_lane<'a>(
    world: &'a World,
    lane: LaneRef<'a>,
    target: JointTarget,
    rebuilt: &BTreeSet<FaceId>,
) -> Result<(LaneRef<'a>, [f64; 2], f64), FreeformError> {
    let edge = lane.edge();
    let beside = world.edge(target.edge);
    let refused = |reason| FreeformError::TargetRefused {
        edge: edge.id(),
        target: target.edge,
        reason,
    };
    if beside.lanes().any(|l| rebuilt.contains(&l.face().id())) {
        return Err(refused(TargetReason::OnRebuilt));
    }
    let curve = beside.curve();
    let (t0, t1) = (beside.t0(), beside.t1());
    let nearest = |point: Vec3| curve.project(point, t0, t1).0;
    let ends = {
        let (first, last) = (edge.curve().eval(edge.t0()), edge.curve().eval(edge.t1()));
        match lane.direction() {
            Direction::Along => [first, last],
            Direction::Against => [last, first],
        }
    };
    let apart = |[from, to]: [f64; 2]| ends[0].dist(curve.eval(from)) + ends[1].dist(curve.eval(to));
    let tol = edge.tolerance() + beside.tolerance();
    let range = match target.part {
        None => match lane.direction() {
            Direction::Along => [edge.t0(), edge.t1()],
            Direction::Against => [edge.t1(), edge.t0()],
        },
        Some(TargetPart::Whole) => match compare_with_tolerance(apart([t0, t1]), apart([t1, t0]), tol) {
            Comparison::Less | Comparison::Within => [t0, t1],
            Comparison::Greater => [t1, t0],
        },
        Some(TargetPart::Beside) => ends.map(nearest),
    };
    let rising = match compare_parameters(range[0], range[1]) {
        Comparison::Less => true,
        Comparison::Greater => false,
        Comparison::Within => return Err(refused(TargetReason::NothingBeside)),
    };
    // How nearly the Face of a Lane of the target runs on into the Face of `lane`, in the middle of the Edge.
    let middle = (edge.t0() + edge.t1()) / 2.0;
    let into = lane.inward(middle).normalized();
    let at = nearest(edge.curve().eval(middle));
    let runs_on = |l: LaneRef<'_>| match (into, l.inward(at).normalized()) {
        (Some(a), Some(b)) => -a.dot(b),
        _ => 0.0,
    };
    let chosen = beside
        .lanes()
        .reduce(
            |best, next| match compare_with_tolerance(runs_on(next), runs_on(best), ANGULAR_RESOLUTION) {
                Comparison::Greater => next,
                Comparison::Less => best,
                Comparison::Within => match next.face().id() < best.face().id() {
                    true => next,
                    false => best,
                },
            },
        )
        .ok_or(refused(TargetReason::NoFace))?;
    // The rebuilt Face lies left of its side; the other Face continues it where the two sides run in opposite senses.
    let same_sense = rising == (chosen.direction() == Direction::Along);
    let sign = if same_sense { -1.0 } else { 1.0 };
    Ok((chosen, range, sign * chosen.face().facing().normal_sign()))
}

/// The pieces of a side given by its Lanes.
fn pieces_of(world: &World, side: &[LaneId]) -> Vec<SidePiece> {
    side.iter().map(|&lane| world.lane(lane).side_piece()).collect()
}

/// The Lanes of `face` along the four sides of its net, the first side the one its first direction runs along (see the
/// module).
///
/// # Errors
/// [`FreeformError::NoChart`] or [`FreeformError::CornersNotOnFace`] for a Face without four sides,
/// [`FreeformError::DirectionNotOnFace`] and [`FreeformError::DirectionAmbiguous`] where the first is not decided.
fn net_sides(world: &World, face: FaceId, spec: &FreeformSpec) -> Result<[Vec<LaneId>; SQUARE_SIDES], FreeformError> {
    let f = world.face(face);
    let lanes = match spec.corners {
        Some(corners) => f.side_lanes_at(corners),
        None => f.side_lanes(),
    };
    let mut sides = <[Vec<LaneId>; SQUARE_SIDES]>::try_from(lanes).map_err(|_| match spec.corners {
        Some(_) => FreeformError::CornersNotOnFace { face },
        None => without_sides(world, face),
    })?;
    let first = match spec.direction {
        Some(edge) => sides
            .iter()
            .position(|side| side.iter().any(|&lane| world.lane(lane).edge().id() == edge))
            .ok_or(FreeformError::DirectionNotOnFace { edge })?,
        None => default_rotation(face, &sides.each_ref().map(|side| pieces_of(world, side)), spec.space)?,
    };
    sides.rotate_left(first);
    Ok(sides)
}

/// Fit using the four chains of Lanes as the sides of the square.
fn sides_plan(
    world: &World,
    face: FaceId,
    spec: &FreeformSpec,
    rebuilt: &BTreeSet<FaceId>,
) -> Result<Plan, FreeformError> {
    let f = world.face(face);
    let side_lanes = net_sides(world, face, spec)?;
    let sides = side_lanes.each_ref().map(|side| pieces_of(world, side));
    let surface = f.surface();
    let map = SidesMap::new(surface, sides).map_err(|error| chart_error(face, error))?;
    // The conditions, piece by piece, and the box of the Faces involved.
    let mut bounds = f.space_box();
    let (mut edges, mut lanes) = (Vec::new(), Vec::new());
    let mut pieces: [Vec<Option<FreeformPiece<'_>>>; SQUARE_SIDES] = Default::default();
    for (side, side_pieces) in pieces.iter_mut().enumerate() {
        for (piece, &id) in side_lanes[side].iter().enumerate() {
            let lane = world.lane(id);
            let boundary = boundary_piece(world, lane, spec, rebuilt, &mut bounds)?;
            edges.push(FreeformEdge {
                side: Some(side),
                ..boundary.condition
            });
            side_pieces.push(boundary.piece);
            lanes.push(PlannedLane {
                axis: side % 2,
                carried: map.carried(side, piece),
                lane: id,
                target: boundary.target,
            });
        }
    }
    let input = FreeformInput {
        surface,
        map: &map,
        space: spec.space,
        pieces,
        lever: bounds.diagonal(),
        softness: spec.softness,
    };
    let edge_of = |side: usize, piece: usize| world.lane(side_lanes[side][piece]).edge().id();
    let base = freeform_base(&input).map_err(|error| fit_error(face, error, edge_of))?;
    finish_plan(world, face, spec, edges, lanes, base, SquareMap::Sides(map))
}

/// A held Lane on the side of a rectangle. Its interval increases along that side, and its reach
/// is the tolerance of its Edge expressed as a fraction of the side length. Established by the box fit.
struct HeldInterval<'a> {
    index: usize,
    lo: f64,
    hi: f64,
    reach: f64,
    piece: FreeformPiece<'a>,
}

/// Carry free trims in their original parameters. Held trims on the perimeter bind rows of the net.
/// Complete each such side with free intervals in the uncovered parts of the perimeter.
fn box_plan(
    world: &World,
    face: FaceId,
    spec: &FreeformSpec,
    rebuilt: &BTreeSet<FaceId>,
) -> Result<Plan, FreeformError> {
    let f = world.face(face);
    let no_map = || without_sides(world, face);
    if f.loops().any(|l| l.winding() != (0, 0)) {
        return Err(no_map());
    }
    let mut rim = f.lanes().collect::<Vec<_>>();
    if rim.is_empty() {
        return Err(no_map());
    }
    let x = if let Some(edge) = spec.direction {
        let k = rim
            .iter()
            .position(|l| l.edge().id() == edge)
            .ok_or(FreeformError::DirectionNotOnFace { edge })?;
        rim.rotate_left(k);
        (rim[0].end_uv() - rim[0].start_uv()).normalized().ok_or_else(no_map)?
    } else {
        Vec2::X
    };
    let y = x.perpendicular() * f.facing().normal_sign();
    let frame = Frame2::new(Vec2::ZERO, x, y);
    let local = [Vec2::new(x.x, y.x), Vec2::new(x.y, y.y)];
    let mut bounds = Box2::empty();
    let mut edges = Vec::new();
    let mut global = f.space_box();
    let (mut held, mut targets) = (Vec::new(), Vec::new());
    for (i, &l) in rim.iter().enumerate() {
        let e = l.edge();
        let boundary = boundary_piece(world, l, spec, rebuilt, &mut global)?;
        if let Some(piece) = boundary.piece {
            held.push((i, piece));
        }
        edges.push(boundary.condition);
        targets.push(boundary.target);
        let (curve, scale, shift) = l.pcurve().affine_image(local, Vec2::ZERO).ok_or_else(no_map)?;
        bounds = bounds.union(&curve.bounding_box(scale * e.t0() + shift, scale * e.t1() + shift));
    }
    let size = bounds.max - bounds.min;
    if !bounds.is_finite()
        || [size.x, size.y]
            .into_iter()
            .any(|d| compare_parameters(d, 0.0) != Comparison::Greater)
    {
        return Err(no_map());
    }
    let unit = |p: Vec2| Vec2::new(p.x / size.x, p.y / size.y);
    let mut lanes = Vec::new();
    for (l, target) in rim.into_iter().zip(targets) {
        let (carried, scale, shift) = l
            .pcurve()
            .affine_image(local.map(unit), -unit(bounds.min))
            .ok_or_else(no_map)?;
        if !same_parameter(scale, 1.0) || !same_parameter(shift, 0.0) {
            return Err(no_map());
        }
        lanes.push(PlannedLane {
            lane: l.id(),
            axis: 0,
            carried,
            target,
        });
    }
    if held.is_empty() {
        let base = FreeformBase::in_box(f.surface(), frame, bounds, spec.space, spec.softness)
            .map_err(|error| fit_error(face, error, |_, _| unreachable!("no held pieces on a free net")))?;
        finish_plan(world, face, spec, edges, lanes, base, SquareMap::Box { frame, bounds })
    } else {
        let [a, b, d, c] = bounds.corners().map(|p| frame.global(p));
        let corners = [a, b, c, d];
        let scales = f.surface().parameter_scales(f.uv_box()).lengths;
        let length = |v: Vec2| v.x.abs() * scales.x + v.y.abs() * scales.y;
        let lengths = [length(b - a), length(d - a)];
        let mut sides: [Vec<HeldInterval<'_>>; SQUARE_SIDES] = Default::default();
        for (i, piece) in held {
            let lane = world.lane(lanes[i].lane);
            let e = lane.edge();
            let trim = &lanes[i].carried;
            let area = trim.bounding_box(e.t0(), e.t1());
            let start = unit(frame.local(lane.start_uv()) - bounds.min);
            let stop = unit(frame.local(lane.end_uv()) - bounds.min);
            let tol = e.tolerance() + LINEAR_RESOLUTION;
            // Keep the entire trim on a side. Two ends on the same side do not suffice for an arc.
            let side = (0..SQUARE_SIDES)
                .find(|&side| {
                    let across = 1 - side % 2;
                    let border = if matches!(side, 0 | 3) { 0.0 } else { 1.0 };
                    [area.min, area.max].iter().all(|p| {
                        let gap = (p.component(across) - border).abs() * lengths[across];
                        compare_with_tolerance(gap, 0.0, tol) == Comparison::Within
                    })
                })
                .ok_or_else(no_map)?;
            let along = side % 2;
            let place = |p: Vec2| {
                let x = p.component(along);
                if side < 2 { x } else { 1.0 - x }
            };
            let (lo, hi) = (place(start), place(stop));
            let reach = tol / lengths[along];
            if compare_with_tolerance(hi, lo, reach) != Comparison::Greater {
                return Err(no_map());
            }
            sides[side].push(HeldInterval {
                index: i,
                lo,
                hi,
                reach,
                piece,
            });
        }
        let mut chains: [Vec<SidePiece>; SQUARE_SIDES] = Default::default();
        let mut pieces: [Vec<Option<FreeformPiece<'_>>>; SQUARE_SIDES] = Default::default();
        let mut positions: [Vec<Option<usize>>; SQUARE_SIDES] = Default::default();
        for (k, side) in sides.iter_mut().enumerate() {
            side.sort_by_key(|interval| total_order_key(interval.lo));
            let (a, b) = (corners[k], corners[(k + 1) % SQUARE_SIDES]);
            let mut add = |curve, index, condition| {
                chains[k].push(curve);
                positions[k].push(index);
                pieces[k].push(condition);
            };
            let gap = |lo, hi| SidePiece {
                curve: PCurve::Line2(Line2::new(a, b - a)),
                t0: lo,
                t1: hi,
                reversed: false,
            };
            let mut from = 0.0;
            let mut previous = 0.0;
            for interval in side.drain(..) {
                match compare_with_tolerance(interval.lo, from, previous + interval.reach) {
                    Comparison::Less => return Err(no_map()),
                    Comparison::Within => {}
                    Comparison::Greater => add(gap(from, interval.lo), None, None),
                }
                let lane = world.lane(lanes[interval.index].lane);
                add(lane.side_piece(), Some(interval.index), Some(interval.piece));
                from = interval.hi;
                previous = interval.reach;
            }
            match compare_with_tolerance(1.0, from, previous + LINEAR_RESOLUTION / lengths[k % 2]) {
                Comparison::Less => return Err(no_map()),
                Comparison::Within => {}
                Comparison::Greater => add(gap(from, 1.0), None, None),
            }
        }
        let map = SidesMap::new(f.surface(), chains).map_err(|error| chart_error(face, error))?;
        for (side, row) in positions.iter().enumerate() {
            for (piece, index) in row.iter().enumerate() {
                if let Some(i) = *index {
                    lanes[i].carried = map.carried(side, piece);
                    lanes[i].axis = side % 2;
                    edges[i].side = Some(side);
                }
            }
        }
        let input = FreeformInput {
            surface: f.surface(),
            map: &map,
            space: spec.space,
            pieces,
            lever: global.diagonal(),
            softness: spec.softness,
        };
        let edge_of = |side: usize, piece: usize| {
            let index = positions[side][piece].expect("only an Edge with a condition can miss a target");
            edges[index].edge
        };
        let base = freeform_base(&input).map_err(|error| fit_error(face, error, edge_of))?;
        finish_plan(world, face, spec, edges, lanes, base, SquareMap::Sides(map))
    }
}

/// Attribute fit errors to the Face or the Edge whose constraint could not be met.
fn fit_error(face: FaceId, error: FreeformFitError, edge_of: impl Fn(usize, usize) -> EdgeId) -> FreeformError {
    match error {
        FreeformFitError::Space(error) => panic!("the feature checks the space of the net, refused: {error:?}"),
        FreeformFitError::Map(error) => chart_error(face, error),
        FreeformFitError::NoCommonTangentPlane { side, piece } => FreeformError::NoCommonTangentPlane {
            edge: edge_of(side, piece),
        },
        FreeformFitError::NoTarget { side, piece } => FreeformError::NoTarget {
            edge: edge_of(side, piece),
        },
        FreeformFitError::Singular => FreeformError::NotConverged { face },
        FreeformFitError::Folds => FreeformError::Folds { face, entry: None },
    }
}

/// Apply control net edits after fitting and collect the resulting Face and its boundary. `map` gives the
/// parameters of the Face before that a place of the square stands for.
fn finish_plan(
    world: &World,
    face: FaceId,
    spec: &FreeformSpec,
    edges: Vec<FreeformEdge>,
    lanes: Vec<PlannedLane>,
    base: FreeformBase,
    map: SquareMap,
) -> Result<Plan, FreeformError> {
    let edited = match spec.edits.get(&face) {
        None => None,
        Some(edits) => {
            let edits = FreeformEdits {
                entries: &edits.entries,
                layer: edits.layer.as_ref(),
                strokes: &edits.strokes,
            };
            let edited = freeform_edited(&base.surface, spec.space, &base.bound, &edits);
            Some(edited.map_err(|error| match error {
                FreeformEditError::Space { error, .. } => {
                    panic!("the feature checks the spaces of the edits, refused: {error:?}")
                }
                FreeformEditError::NotSymmetric { entry } => FreeformError::NotSymmetric { face, entry },
                FreeformEditError::Folds { edit } => match edit {
                    FoldingEdit::Entry(entry) => FreeformError::Folds {
                        face,
                        entry: Some(entry),
                    },
                    FoldingEdit::Layer => FreeformError::LayerFolds { face },
                },
                FreeformEditError::Singular => FreeformError::NotConverged { face },
            })?)
        }
    };
    let (surface, entries, layer) = match edited {
        Some(edited) => (edited.surface, edited.entries, edited.layer),
        None => (base.surface.clone(), Vec::new(), None),
    };
    let segments = [0, 1].map(|along| freeform_places(spec.space.degree[along], spec.space.spans[along]).len() - 1);
    let before = world.face(face).surface();
    let report = FreeformFace {
        face,
        direction: edges[0].edge,
        base: Arc::new(base.surface),
        bound: base.bound,
        surface: Arc::new(surface),
        edges,
        entries,
        layer,
        own: NetSpace::of(before),
        before: FaceBefore {
            surface: before.clone(),
            map,
        },
    };
    Ok(Plan {
        report,
        lanes,
        segments,
    })
}

/// The Face of a plan given its new Surface, its Lanes their curves on it and the Edges that follow it the curves of
/// those.
fn apply(world: &mut World, plan: &Plan) {
    let surface = Surface::Nurbs(Arc::clone(&plan.report.surface));
    let face = plan.report.face;
    world.face_mut(face).set_surface(surface.clone());
    world.face_mut(face).set_facing(Facing::Outward);
    for (planned, condition) in plan.lanes.iter().zip(&plan.report.edges) {
        let carried = planned.carried.clone();
        world.lane_mut(planned.lane).set_pcurve(carried.clone());
        if condition.follows {
            let curve = Curve::Surface(Arc::new(SurfaceCurve::new(surface.clone(), carried)));
            let mut edge = world.edge_mut(condition.edge);
            edge.set_curve(curve);
            edge.set_tol(0.0);
        }
    }
}

/// The tolerance of a held Edge that keeps its Curve from its gap to the new Surfaces.
fn accept_gap(world: &mut World, edge: EdgeId) -> Result<(), FreeformError> {
    let gap = world.edge(edge).deviation();
    match compare_with_tolerance(gap, MAX_LOCAL_TOL, LINEAR_RESOLUTION) {
        Comparison::Less => {
            world.edge_mut(edge).set_tol(gap);
            Ok(())
        }
        Comparison::Within | Comparison::Greater => Err(FreeformError::EdgeOff { edge, gap }),
    }
}

/// The tolerances of the held Edges from their gaps, their smooth flags by the tangency rule, and how far the Faces
/// there and at the targets are from continuing each other (see the module), into the reports of `plans`.
fn accept_edges(world: &mut World, plans: &mut [Plan]) -> Result<(), FreeformError> {
    let mut joints: BTreeMap<EdgeId, Option<JointMismatch>> = BTreeMap::new();
    for plan in plans {
        let face = plan.report.face;
        for (planned, condition) in plan.lanes.iter().zip(&mut plan.report.edges) {
            let (Some(order), edge) = (condition.used, condition.edge) else {
                continue;
            };
            let segments = plan.segments[planned.axis];
            if let Some(target) = planned.target {
                if !condition.follows {
                    accept_gap(world, edge)?;
                }
                let joint = world.lane(planned.lane).joint_mismatch_to(world.lane(target), segments);
                condition.missed = match compare_with_tolerance(joint.gap, MAX_LOCAL_TOL, LINEAR_RESOLUTION) {
                    Comparison::Less | Comparison::Within => joint.missed(order, world.edge(edge).tolerance()),
                    Comparison::Greater => Some((Continuity::G0, joint.gap)),
                };
                condition.joint = Some(joint);
                continue;
            }
            let joint = match joints.get(&edge) {
                Some(joint) => *joint,
                None => {
                    accept_gap(world, edge)?;
                    let shared = world.edge(edge).lanes().count() > 1;
                    if shared {
                        world.edge_mut(edge).set_smooth(false);
                        let smooth = world.edge(edge).joins_smoothly_along(CONVEXITY_SAMPLES);
                        world.edge_mut(edge).set_smooth(smooth);
                    }
                    let joint = world.edge(edge).joint_mismatch(segments);
                    let joint = joint.map_err(|_: SolveError| FreeformError::NotConverged { face })?;
                    joints.insert(edge, joint);
                    joint
                }
            };
            condition.missed = joint.and_then(|joint| joint.missed(order, world.edge(edge).tolerance()));
            condition.joint = joint;
        }
    }
    Ok(())
}

/// Moves the Vertices of the rebuilt Faces where only Edges meet that follow them onto the new Surfaces, and raises the tolerance
/// of the others to cover the ends of their Edges and Lanes.
fn settle_vertices(world: &mut World, plans: &[Plan]) -> Result<(), FreeformError> {
    let free: BTreeSet<EdgeId> = plans
        .iter()
        .flat_map(|plan| plan.report.edges.iter().filter(|e| e.follows).map(|e| e.edge))
        .collect();
    let mut moved: BTreeMap<VertexId, Vec3> = BTreeMap::new();
    let mut held: BTreeSet<VertexId> = BTreeSet::new();
    for plan in plans {
        for planned in &plan.lanes {
            let lane = world.lane(planned.lane);
            let Some(vertex) = lane.start_vertex() else {
                continue;
            };
            if vertex.edges().all(|edge| free.contains(&edge.id())) {
                // The Lane runs on the new Surface already: its start is the corner of the Vertex in the square.
                let st = lane.start_uv();
                moved.insert(vertex.id(), plan.report.surface.eval(st.x, st.y));
            } else {
                held.insert(vertex.id());
            }
        }
    }
    for (vertex, point) in moved {
        world.vertex_mut(vertex).set_point(point);
    }
    for vertex in held {
        let gap = world.vertex(vertex).deviation();
        match compare_with_tolerance(gap, MAX_LOCAL_TOL, LINEAR_RESOLUTION) {
            Comparison::Less => world.vertex_mut(vertex).raise_tol(gap),
            Comparison::Within | Comparison::Greater => {
                let edge = world
                    .vertex(vertex)
                    .edges()
                    .find(|edge| !free.contains(&edge.id()))
                    .expect("a vertex not moved has a held edge")
                    .id();
                return Err(FreeformError::EdgeOff { edge, gap });
            }
        }
    }
    Ok(())
}

/// True if an Edge at an end of the Edge of `lane` rules out that the Face of the lane continues the one beside it with
/// G2, whatever its Surface: surfaces that meet with G2 bend alike in every direction, and a held Edge lies on the Face
/// with the Curve it has, so its curvature towards the normal is that of the Face in its direction. False where the Face
/// beside is rebuilt too (its curvature is not decided) and where the Curve leaves its tangent plane (a sharp Edge, at
/// which G1 is ruled out already).
///
/// # Cost
/// One evaluation of two derivatives of a Curve and of a Surface per end.
pub(crate) fn ends_differ(lane: LaneRef<'_>, spec: &FreeformSpec) -> bool {
    let edge = lane.edge();
    let beside = edge.lanes().find(|l| l.id() != lane.id());
    let Some(beside) = beside.filter(|l| !spec.faces.contains(&l.face().id())) else {
        return false;
    };
    let lever = lane.face().space_box().union(&beside.face().space_box()).diagonal();
    // The parameters at the start and at the end of a Lane in its direction.
    let ends = |lane: LaneRef<'_>| match lane.direction() {
        Direction::Along => [lane.edge().t0(), lane.edge().t1()],
        Direction::Against => [lane.edge().t1(), lane.edge().t0()],
    };
    let [start, end] = ends(lane);
    let (previous, next) = (lane.previous(), lane.next());
    [(start, previous, ends(previous)[1]), (end, next, ends(next)[0])]
        .into_iter()
        .any(|(t, neighbour, at)| {
            let across = neighbour.edge();
            if conditions(across, spec).1.is_none() || joint_of(across, spec).target.is_some() {
                return false;
            }
            let uv = beside.pcurve().eval(t);
            let normal = beside.face().normal(uv);
            let Some(direction) = across.curve().derivative(at).normalized() else {
                return false;
            };
            if !direction.is_perpendicular_within(normal, lever, MAX_LOCAL_TOL) {
                return false;
            }
            let own = across.curve().derivatives(at, 2).curvature();
            let bends = beside.face().normal_curvature_in(uv, direction);
            let (Some(own), Some(bends)) = (own, bends) else {
                return false;
            };
            !agrees_to_order_within(2, own.dot(normal) - bends, lever, edge.tolerance())
        })
}

/// The error of the plan of `face`, with the Edge that folds its base net where one does by itself: a net that is regular
/// with every Edge held to G1 at most, and not with the order of that Edge added.
///
/// # Cost
/// None for another error; for a base net that folds a plan without edits, and one per Edge held to G2 or more up to
/// the one named.
fn with_folding_edge(
    world: &World,
    face: FaceId,
    spec: &FreeformSpec,
    rebuilt: &BTreeSet<FaceId>,
    error: FreeformError,
) -> FreeformError {
    if !matches!(error, FreeformError::Folds { entry: None, .. }) {
        return error;
    }
    let high: Vec<(LaneRef<'_>, Continuity)> = world
        .face(face)
        .lanes()
        .filter_map(|lane| Some((lane, conditions(lane.edge(), spec).1?)))
        .filter(|(_, order)| order.order() > Continuity::G1.order())
        .collect();
    let folds_with = |kept: Option<EdgeId>| {
        let mut tried = FreeformSpec {
            edits: BTreeMap::new(),
            ..spec.clone()
        };
        let edges = high.iter().map(|(lane, _)| lane.edge().id());
        let lowered = edges.filter(|edge| Some(*edge) != kept);
        tried
            .conditions
            .extend(lowered.map(|edge| (edge, Some(Continuity::G1))));
        let planned = plan(world, face, &tried, rebuilt);
        matches!(planned, Err(FreeformError::Folds { entry: None, .. }))
    };
    if high.is_empty() || folds_with(None) {
        return error;
    }
    let folding = high.iter().find(|(lane, _)| folds_with(Some(lane.edge().id())));
    folding.map_or(error, |&(lane, order)| FreeformError::EdgeFolds {
        face,
        edge: lane.edge().id(),
        order,
        ends_differ: ends_differ(lane, spec),
    })
}

/// See [`crate::OperationsWorld::freeform`].
pub(crate) fn freeform(world: &mut World, spec: &FreeformSpec) -> Result<FreeformReport, FreeformError> {
    let rebuilt: BTreeSet<FaceId> = spec.faces.iter().copied().collect();
    assert!(
        !spec.faces.is_empty() && rebuilt.len() == spec.faces.len(),
        "a Freeform rebuilds distinct Faces, at least one"
    );
    assert!(
        spec.corners.is_none() || spec.faces.len() == 1,
        "corners are those of one Face"
    );
    assert!(
        spec.edits.keys().all(|face| rebuilt.contains(face)),
        "edits are those of a rebuilt Face"
    );
    let mut plans = spec
        .faces
        .iter()
        .map(|&face| {
            plan(world, face, spec, &rebuilt).map_err(|error| with_folding_edge(world, face, spec, &rebuilt, error))
        })
        .collect::<Result<Vec<_>, _>>()?;
    let on_faces: BTreeSet<EdgeId> = plans
        .iter()
        .flat_map(|plan| plan.report.edges.iter().map(|e| e.edge))
        .collect();
    let asked: BTreeSet<EdgeId> = spec.conditions.keys().chain(spec.joints.keys()).copied().collect();
    let unused = asked.difference(&on_faces).copied().collect();
    for plan in &plans {
        apply(world, plan);
    }
    accept_edges(world, &mut plans)?;
    settle_vertices(world, &plans)?;
    let bodies: BTreeSet<_> = spec.faces.iter().map(|&face| world.face(face).body().id()).collect();
    for body in bodies {
        if let Some((face, other)) = world.body(body).crossing_faces_of(&spec.faces) {
            return Err(FreeformError::Crosses { face, other });
        }
    }
    Ok(FreeformReport {
        faces: plans.into_iter().map(|plan| plan.report).collect(),
        unused,
    })
}

/// See [`crate::OperationsWorld::freeform_edges`].
pub(crate) fn freeform_edges(world: &World, spec: &FreeformSpec) -> Vec<FreeformEdgeChoice> {
    let (mut choices, mut seen) = (Vec::new(), BTreeSet::new());
    for &face in &spec.faces {
        let lanes: Vec<(LaneId, Option<usize>)> = match net_sides(world, face, spec) {
            Ok(sides) => sides
                .iter()
                .enumerate()
                .flat_map(|(side, lanes)| lanes.iter().map(move |&lane| (lane, Some(side))))
                .collect(),
            Err(_) => world.face(face).lanes().map(|lane| (lane.id(), None)).collect(),
        };
        for (lane, side) in lanes {
            let edge = world.lane(lane).edge();
            if !seen.insert(edge.id()) {
                continue;
            }
            let (default, used) = conditions(edge, spec);
            choices.push(FreeformEdgeChoice {
                edge: edge.id(),
                default,
                used,
                side,
            });
        }
    }
    choices
}

/// See [`crate::OperationsWorld::lightest_net`].
pub(crate) fn lightest_net(
    world: &World,
    face: FaceId,
    spec: &FreeformSpec,
    tolerance: f64,
) -> Result<Option<LightestNet>, FreeformError> {
    let rebuilt: BTreeSet<FaceId> = spec.faces.iter().copied().collect();
    assert!(rebuilt.contains(&face), "a lightest net is that of a rebuilt Face");
    let last = LIGHT_SPACES.len() - 1;
    let space = |u: usize, v: usize| NetSpace {
        degree: [LIGHT_SPACES[u].0, LIGHT_SPACES[v].0],
        spans: [LIGHT_SPACES[u].1, LIGHT_SPACES[v].1],
    };
    let mut plain = FreeformSpec {
        faces: vec![face],
        space: space(last, last),
        joints: BTreeMap::new(),
        softness: 0.0,
        edits: BTreeMap::new(),
        ..spec.clone()
    };
    let finest = plan(world, face, &plain, &rebuilt)?;
    // The direction the finest net takes by default is the one every other net is measured in.
    plain.direction = Some(finest.report.direction);
    // The largest distance of the net of a plan from the Face, where the net and its held Edges stay within the tolerance.
    let within = |plan: &Plan| -> Option<FreeformDistance> {
        let near = |distance| compare_with_tolerance(distance, tolerance, LINEAR_RESOLUTION) != Comparison::Greater;
        if !near(largest_gap(world, plan)) {
            return None;
        }
        Some(plan.report.largest_deviation()).filter(|largest| near(largest.distance))
    };
    let fits = |u: usize, v: usize| -> Result<Option<LightestNet>, FreeformError> {
        let tried = FreeformSpec {
            space: space(u, v),
            ..plain.clone()
        };
        match plan(world, face, &tried, &rebuilt) {
            Ok(plan) => Ok(within(&plan).map(|deviation| LightestNet {
                space: tried.space,
                direction: plan.report.direction,
                deviation,
            })),
            // A net too light for its held rows folds or has no unique fit: not light enough to fail, but no net.
            Err(FreeformError::Folds { .. } | FreeformError::NotConverged { .. }) => Ok(None),
            Err(error) => Err(error),
        }
    };
    if within(&finest).is_none() {
        return Ok(None);
    }
    // The least space of each direction beside the finest of the other bounds the pairs from below.
    let mut least = [last; 2];
    for (direction, least) in least.iter_mut().enumerate() {
        for k in 0..last {
            let pair = if direction == 0 { (k, last) } else { (last, k) };
            if fits(pair.0, pair.1)?.is_some() {
                *least = k;
                break;
            }
        }
    }
    let mut pairs: Vec<(usize, usize)> = (least[0]..=last)
        .flat_map(|u| (least[1]..=last).map(move |v| (u, v)))
        .collect();
    let points = |&(u, v): &(usize, usize)| {
        let [nu, nv] = space(u, v).counts();
        nu * nv
    };
    pairs.sort_by_key(|pair| (points(pair), pair.0.max(pair.1), pair.0));
    for (u, v) in pairs {
        if let Some(found) = fits(u, v)? {
            return Ok(Some(found));
        }
    }
    Ok(None)
}

/// The largest distance of a held Edge that stays where it is from its trim on the net of `plan`, at the places the
/// Edges are measured at.
fn largest_gap(world: &World, plan: &Plan) -> f64 {
    let net = &plan.report.surface;
    let staying = plan
        .lanes
        .iter()
        .zip(&plan.report.edges)
        .filter(|(_, edge)| !edge.follows);
    let gaps = staying.flat_map(|(planned, condition)| {
        let edge = world.edge(condition.edge);
        part_bounds(edge.t0(), edge.t1(), plan.segments[planned.axis]).map(move |t| {
            let st = planned.carried.eval(t);
            edge.curve().eval(t).dist(net.eval(st.x, st.y))
        })
    });
    largest_exact(gaps, 0.0, "gaps of the Edges of one Face, the largest decides")
}
