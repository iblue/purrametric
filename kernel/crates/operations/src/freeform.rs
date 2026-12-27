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
//! - a free Edge, which must be open ([`FreeformError::FreeOnSharedEdge`]), to nothing: its curve becomes the curve of
//!   its PCurve on the new Surface, and a Vertex where only free Edges meet moves onto the new Surface.
//!
//! The tolerance of a held Edge becomes its gap, that of a Vertex at a held Edge covers the ends there.
//!
//! **Accepted** is a result whose held Edges and their Vertices stay within [`MAX_LOCAL_TOL`], whose shared held Edges
//! meet their orders by the kernel's tolerance of continuity ([`AnalysisEdgeRef::missed_continuity`]), and in which
//! no rebuilt Face cuts a Face of its Body ([`FaceAlgorithmsBodyRef::crossing_faces_of`], which leaves out the Faces
//! that share an Edge or a Vertex with it).
//!
//! **Spans within a tolerance** ([`FreeformSpace::Tolerance`]): of the nets with equal spans that lie within the
//! tolerance and whose rows are ordered, a Face gets the one with the fewest control points ([`NetSearch`]), from the
//! counts on that leave a row free between held sides. Where the finished Faces show an Edge too far off or a missed
//! continuity, the spans that decide it grow until the Edge is accepted. The edits then apply to the net found.
//!
//! A Face with non-winding trims can use a rectangular net over its parameter bounds. The original
//! free PCurves are mapped into the unit square at the same Edge parameters. Held Edges can occupy
//! all or part of a side. Their conditions apply to the rows along that side.
//!
//! The remaining limits are trims whose images need another parameter ([`NoChartReason::BoxMap`]),
//! the tube map ([`NoChartReason::Tube`]), Edges held through spans, the reliefs at
//! Vertices where two held Edges are incompatible (the acceptance fails there instead), the continuity of an open
//! Edge held to the Face before the rebuild (which is gone from the result and is not measured), and the crossings of
//! a rebuilt Face with the Faces that share an Edge or a Vertex with it.

use std::cmp::Reverse;
use std::collections::{BTreeMap, BTreeSet};
use std::sync::Arc;

use pm_analysis::prelude::*;
use pm_face_algorithms::prelude::*;
use pm_geometric_algorithms::{
    EditEntry, EntryReport, FreeformBase, FreeformEditError, FreeformFitError, FreeformInput, FreeformPiece, NetSearch,
    NetSearchError, NetSpace, NetWish, OtherSide, freeform_base, freeform_edited, freeform_places, passing_count,
};
use pm_geometry::{
    Continuity, Curve, Frame2, JointKind, Line2, NurbsSurface, PCurve, PCurveEval, SQUARE_SIDES, SidePiece, SidesMap,
    SquareMapError, Surface, SurfaceCurve, SurfaceEval,
};
use pm_numerics::{
    Box2, Comparison, LINEAR_RESOLUTION, MAX_LOCAL_TOL, Vec2, Vec3, agrees_to_order_within, compare_parameters,
    compare_with_tolerance, same_parameter, total_order_key,
};
use pm_oriented_geometry::prelude::*;
use pm_topology::{EdgeId, FaceId, Facing, LaneId, LaneRef, VertexId, World};

use crate::CONVEXITY_SAMPLES;

/// The most spans of a net per direction: a net of up to 61 × 61 control points at the highest degree, the size whose
/// base fit stays within a second and at which a user still picks control points by hand.
pub const FREEFORM_MAX_SPANS: usize = 50;

/// The highest degree a net or an entry has no more than one span at: the kernel's NURBS are C2 at their inner knots,
/// which a degree below 3 cannot be.
pub const FREEFORM_ONE_SPAN_DEGREE: usize = 2;

/// The most spans of a net along a direction of degree `degree`.
fn most_spans(degree: usize) -> usize {
    if degree <= FREEFORM_ONE_SPAN_DEGREE {
        1
    } else {
        FREEFORM_MAX_SPANS
    }
}

/// The space asked for the nets of a Freeform.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum FreeformSpace {
    /// This space for every net.
    Fixed(NetSpace),
    /// Per net the equal spans with the fewest control points at which it lies within a distance of its Face, its rows
    /// of control points are ordered and the result is accepted.
    Tolerance {
        /// The degree per direction.
        degree: [usize; 2],
        /// The largest distance of a point of the net from the point of the Face it stands for, in mm.
        tolerance: f64,
    },
}

impl FreeformSpace {
    /// The degree per direction.
    pub fn degree(&self) -> [usize; 2] {
        match self {
            FreeformSpace::Fixed(space) => space.degree,
            FreeformSpace::Tolerance { degree, .. } => *degree,
        }
    }

    /// The space for a net whose first entry was made on a net of the space `entry`: a tolerance gives way to the spans
    /// of that net, so that the control points an entry names stay the ones the user moved, also when the Face or its
    /// Edges change. The degree stays the one asked.
    ///
    /// # Examples
    /// ```
    /// use pm_geometric_algorithms::NetSpace;
    /// use pm_operations::FreeformSpace;
    ///
    /// let made_on = NetSpace { degree: [5, 5], spans: [6, 4] };
    /// let within = FreeformSpace::Tolerance { degree: [5, 5], tolerance: 0.01 };
    /// assert_eq!(within.kept_by(made_on), FreeformSpace::Fixed(made_on));
    /// let typed = FreeformSpace::from(NetSpace { degree: [5, 5], spans: [2, 2] });
    /// assert_eq!(typed.kept_by(made_on), typed);
    /// // A degree below 3 has one span.
    /// let low = FreeformSpace::Tolerance { degree: [5, 2], tolerance: 0.01 };
    /// assert_eq!(low.kept_by(made_on), FreeformSpace::Fixed(NetSpace { degree: [5, 2], spans: [6, 1] }));
    /// ```
    pub fn kept_by(&self, entry: NetSpace) -> FreeformSpace {
        match *self {
            FreeformSpace::Fixed(_) => *self,
            FreeformSpace::Tolerance { degree, .. } => FreeformSpace::Fixed(NetSpace {
                degree,
                spans: [0, 1].map(|d| entry.spans[d].min(most_spans(degree[d]))),
            }),
        }
    }

    /// Whether both directions of a net are asked for the same.
    fn is_alike_in_both_directions(&self) -> bool {
        let [u, v] = self.degree();
        match self {
            FreeformSpace::Fixed(space) => u == v && space.spans[0] == space.spans[1],
            FreeformSpace::Tolerance { .. } => u == v,
        }
    }
}

impl From<NetSpace> for FreeformSpace {
    fn from(space: NetSpace) -> FreeformSpace {
        FreeformSpace::Fixed(space)
    }
}

/// What a Freeform rebuilds and how.
///
/// Invariant: none beyond the preconditions of [`crate::OperationsWorld::freeform`].
#[derive(Clone, Debug, PartialEq)]
pub struct FreeformSpec {
    /// The Faces rebuilt, each on its own.
    pub faces: Vec<FaceId>,
    /// The space of the nets: degree and spans per direction, or the tolerance that finds the spans.
    pub space: FreeformSpace,
    /// The Edge along which the first direction runs; none for the default of the module.
    pub direction: Option<EdgeId>,
    /// The conditions asked per Edge: an order, or none for free. Edges not listed take the default.
    pub conditions: BTreeMap<EdgeId, Option<Continuity>>,
    /// The enabled edits, in the order of the list; only with one Face.
    pub edits: Vec<EditEntry>,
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
        /// The Edge farthest off.
        edge: EdgeId,
        /// Its gap, in mm.
        gap: f64,
    },
    /// A shared held Edge misses an order of its condition by the kernel's tolerance of continuity.
    ContinuityMissed {
        /// The Edge that misses the lowest order, and that order by the most.
        edge: EdgeId,
        /// The order missed first.
        order: Continuity,
        /// Its largest mismatch: an angle, a difference of curvatures (1/mm) or of rates (1/mm²).
        measured: f64,
    },
    /// At an end of a shared Edge that is held to be tangent or more, the held sides of the net that meet there span
    /// another tangent plane than the one the Edge asks for, farther from it than any tolerance of an Edge covers. The
    /// net follows its sides, so it misses the tangency there with any number of spans; the Edge can be held in
    /// position.
    CornerOffTangent {
        /// The Edge.
        edge: EdgeId,
        /// The angle between the two planes, in radians.
        angle: f64,
    },
    /// The net of a Face is not regular: the base net, or the sum of the entries up to `entry`.
    Folds {
        /// The Face.
        face: FaceId,
        /// The first entry whose sum with the ones before folds the net; none where the base net folds.
        entry: Option<usize>,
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
        /// The entry.
        entry: usize,
    },
    /// No net up to the most spans ([`FREEFORM_MAX_SPANS`]) lies within the tolerance asked.
    ToleranceNotReached {
        /// The Face.
        face: FaceId,
        /// How far the nearest net lies from it, in mm.
        deviation: f64,
    },
    /// Nets lie within the tolerance asked, but none up to the most spans ([`FREEFORM_MAX_SPANS`]) has its rows of
    /// control points in order.
    NetNotOrdered {
        /// The Face.
        face: FaceId,
        /// How far the nearest net with ordered rows lies from it, in mm; none where the rows of none are ordered.
        deviation: Option<f64>,
    },
    /// A least squares, the length of a side or a measure of continuity does not converge.
    NotConverged {
        /// The Face.
        face: FaceId,
    },
}

/// The condition of an Edge of a rebuilt Face.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct FreeformEdge {
    /// The Edge.
    pub edge: EdgeId,
    /// Its default condition (none: free).
    pub default: Option<Continuity>,
    /// The condition used (none: free).
    pub used: Option<Continuity>,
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
    /// The largest distance of a point of the base net from the point of the Face it stands for, in mm
    /// ([`FreeformBase`]).
    pub deviation: f64,
    /// Per control point of the net whether a held Edge binds it.
    pub bound: Vec<bool>,
    /// The new Surface S.
    pub surface: Arc<NurbsSurface>,
    /// Its Edges in the order of its sides with their conditions.
    pub edges: Vec<FreeformEdge>,
    /// Per entry what it moved.
    pub entries: Vec<EntryReport>,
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
#[derive(Clone)]
struct PlannedLane {
    /// The grid direction of a held Lane.
    axis: usize,
    /// Its trim in unit square coordinates at the original Edge parameter.
    carried: PCurve,
    /// The Lane.
    lane: LaneId,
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
fn default_rotation(face: FaceId, sides: &[Vec<SidePiece>], space: FreeformSpace) -> Result<usize, FreeformError> {
    let start = |side: &[SidePiece]| {
        let piece = &side[0];
        piece.curve.eval(if piece.reversed { piece.t1 } else { piece.t0 })
    };
    let corners: Vec<_> = sides.iter().map(|side| start(side)).collect();
    let change = |k: usize| (corners[(k + 1) % SQUARE_SIDES].x - corners[k].x).abs();
    match compare_parameters(change(0) + change(2), change(1) + change(3)) {
        Comparison::Greater => Ok(0),
        Comparison::Less => Ok(1),
        Comparison::Within => match space.is_alike_in_both_directions() {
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
        left: lane.lies_left_in_uv(),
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

/// How the unit square of a net lies on a Face.
enum Square<'a> {
    /// Along its four sides.
    Sides {
        /// Behind a pointer, as it is many times the size of a rectangle.
        map: Box<SidesMap>,
        /// Per side the conditions of its pieces.
        pieces: [Vec<Option<FreeformPiece<'a>>>; SQUARE_SIDES],
        /// Per side the Edges of its pieces; none for a part that no Edge covers.
        edges: [Vec<Option<EdgeId>>; SQUARE_SIDES],
        /// The lever of the decisions on directions.
        lever: f64,
    },
    /// Over the rectangle `bounds` of the frame `frame` of the parameter plane; nothing is held.
    Rectangle { frame: Frame2, bounds: Box2 },
}

/// A Face to rebuild: how the square of its net lies on it, its Edges with their conditions and its Lanes. It holds
/// for nets of every number of spans.
struct Chart<'a> {
    face: FaceId,
    surface: &'a Surface,
    square: Square<'a>,
    edges: Vec<FreeformEdge>,
    /// Per Edge of `edges`, at the same index, its Lane on the Face.
    lanes: Vec<PlannedLane>,
}

impl<'a> Chart<'a> {
    /// The chart of `face`, along its sides first. A missing or folded sides map leaves the rectangle to try.
    fn new(
        world: &'a World,
        face: FaceId,
        spec: &FreeformSpec,
        rebuilt: &BTreeSet<FaceId>,
    ) -> Result<Chart<'a>, FreeformError> {
        let chart = match sides_chart(world, face, spec, rebuilt) {
            Err(FreeformError::NoChart {
                reason: NoChartReason::BoxMap,
                ..
            }) => return box_chart(world, face, spec, rebuilt),
            result => result?,
        };
        // The map can fold between its sides. For a tolerance the coarsest net decides which map is taken.
        let Square::Sides { map, .. } = &chart.square else {
            return Ok(chart);
        };
        let (degree, spans) = match spec.space {
            FreeformSpace::Fixed(NetSpace { degree, spans }) => (degree, spans),
            FreeformSpace::Tolerance { degree, .. } => (degree, [1, 1]),
        };
        let [s, t] = [0, 1].map(|d| freeform_places(degree[d], spans[d]));
        match map
            .check(chart.surface, &s, &t)
            .map_err(|error| chart_error(face, error))
        {
            Err(FreeformError::NoChart {
                reason: NoChartReason::BoxMap,
                ..
            }) => box_chart(world, face, spec, rebuilt),
            Err(error) => Err(error),
            Ok(()) => Ok(chart),
        }
    }

    /// The points of the Surface at a grid of places of the square, those along s and those along t, row by row.
    ///
    /// # Errors
    /// [`FreeformError::NoChart`] where the map folds or leaves the Surface at one of them.
    fn grid(&self, ss: &[f64], ts: &[f64]) -> Result<Vec<Vec3>, FreeformError> {
        let places = ss.iter().flat_map(|&s| ts.iter().map(move |&t| (s, t)));
        let refused = |error| chart_error(self.face, error);
        Ok(match &self.square {
            Square::Sides { map, .. } => {
                map.check(self.surface, ss, ts).map_err(refused)?;
                places
                    .map(|(s, t)| map.point(s, t))
                    .map(|uv| self.surface.eval(uv.x, uv.y))
                    .collect()
            }
            Square::Rectangle { frame, bounds } => {
                let value = FreeformBase::rectangle(self.surface, *frame, *bounds).map_err(refused)?;
                places.map(|(s, t)| value(s, t)).collect()
            }
        })
    }

    /// What the fit of a net of `space` along the sides takes; none on a rectangle.
    fn input(&self, space: NetSpace) -> Option<FreeformInput<'_>> {
        let Square::Sides { map, pieces, lever, .. } = &self.square else {
            return None;
        };
        Some(FreeformInput {
            surface: self.surface,
            map,
            space,
            pieces: pieces.clone(),
            lever: *lever,
        })
    }

    /// The base net of `space`.
    fn fit(&self, space: NetSpace) -> Result<FreeformBase, FreeformError> {
        let face = self.face;
        let fitted = match &self.square {
            Square::Rectangle { frame, bounds } => FreeformBase::in_box(self.surface, *frame, *bounds, space),
            Square::Sides { .. } => freeform_base(&self.input(space).expect("a square along sides has their input")),
        };
        fitted.map_err(|error| match error {
            FreeformFitError::Space(error) => panic!("the feature checks the space of the net, refused: {error:?}"),
            FreeformFitError::Map(error) => chart_error(face, error),
            FreeformFitError::NoCommonTangentPlane { side, piece } => FreeformError::NoCommonTangentPlane {
                edge: self.edge_of(side, piece),
            },
            FreeformFitError::NoTarget { side, piece } => FreeformError::NoTarget {
                edge: self.edge_of(side, piece),
            },
            FreeformFitError::Singular => FreeformError::NotConverged { face },
            FreeformFitError::Folds => FreeformError::Folds { face, entry: None },
        })
    }

    /// Per held Edge that is to be tangent or more the angle at which the held sides at its ends part from the tangent
    /// plane it asks for ([`FreeformInput::corner_mismatch`]).
    fn corner_mismatches(&self) -> Vec<(EdgeId, f64)> {
        // The corners do not depend on the space of the net.
        let space = NetSpace {
            degree: [1, 1],
            spans: [1, 1],
        };
        let (Some(input), Square::Sides { edges, .. }) = (self.input(space), &self.square) else {
            return Vec::new();
        };
        let mut found = Vec::new();
        for (side, edges) in edges.iter().enumerate() {
            for (piece, edge) in edges.iter().enumerate() {
                found.extend(edge.zip(input.corner_mismatch(side, piece)));
            }
        }
        found
    }

    /// The Edge of a held piece of a side.
    fn edge_of(&self, side: usize, piece: usize) -> EdgeId {
        match &self.square {
            Square::Sides { edges, .. } => edges[side][piece].expect("a piece with a condition is an Edge"),
            Square::Rectangle { .. } => unreachable!("nothing is held on a rectangle"),
        }
    }

    /// Per side of the square the highest order one of its pieces is held to; none for a free side.
    fn orders(&self) -> [Option<usize>; SQUARE_SIDES] {
        match &self.square {
            Square::Rectangle { .. } => [None; SQUARE_SIDES],
            Square::Sides { pieces, .. } => [0, 1, 2, 3].map(|k| pieces[k].iter().flatten().map(|p| p.order).max()),
        }
    }

    /// The search for the spans of its net at `degree` within `tolerance`: from the counts on that leave a row free
    /// between held sides.
    fn search(&self, degree: [usize; 2], tolerance: f64) -> Result<NetSearch, FreeformError> {
        let orders = self.orders();
        let rows = |side: usize| orders[side].map_or(0, |order| order + 1);
        let least = [rows(3) + rows(1), rows(0) + rows(2)];
        let most = degree.map(most_spans);
        let wish = NetWish {
            degree,
            least: [0, 1].map(|d| (least[d] + 1).saturating_sub(degree[d]).clamp(1, most[d])),
            most,
            tolerance,
            held: orders.map(|order| order.is_some()),
            side_tolerance: MAX_LOCAL_TOL,
        };
        NetSearch::new(|ss, ts| self.grid(ss, ts), wish)
    }

    /// The first net from the counts of `search` on that meets its tolerance and is ordered.
    fn settled(&self, search: &mut NetSearch) -> Result<FreeformBase, FreeformError> {
        let face = self.face;
        let fit = |space| match self.fit(space) {
            Ok(base) => Ok(Some(base)),
            Err(FreeformError::Folds { .. }) => Ok(None),
            Err(error) => Err(error),
        };
        let settled = search.settled(fit);
        settled.map_err(|error| match error {
            NetSearchError::NotReached {
                deviation: Some(deviation),
            } => FreeformError::ToleranceNotReached { face, deviation },
            NetSearchError::NotReached { deviation: None } => FreeformError::Folds { face, entry: None },
            NetSearchError::NotOrdered { deviation } => FreeformError::NetNotOrdered { face, deviation },
            NetSearchError::Failed(error) => error,
        })
    }

    /// The direction of the net that runs along the held Edge `edge`; none where the Face does not hold it.
    fn direction_along(&self, edge: EdgeId) -> Option<usize> {
        let held = |condition: &FreeformEdge| condition.edge == edge && condition.used.is_some();
        self.edges.iter().position(held).map(|k| self.lanes[k].axis)
    }

    /// The edits applied to the base net `base`, and the Face and its boundary that follow.
    fn plan(&self, edits: &[EditEntry], base: FreeformBase) -> Result<Plan, FreeformError> {
        let face = self.face;
        let (surface, entries) = match edits.is_empty() {
            true => (base.surface.clone(), Vec::new()),
            false => {
                let edited = freeform_edited(&base.surface, &base.bound, edits).map_err(|error| match error {
                    FreeformEditError::Space { error, .. } => {
                        panic!("the feature checks the spaces of the entries, refused: {error:?}")
                    }
                    FreeformEditError::NotSymmetric { entry } => FreeformError::NotSymmetric { entry },
                    FreeformEditError::Folds { entry } => FreeformError::Folds {
                        face,
                        entry: Some(entry),
                    },
                    FreeformEditError::Singular { .. } => FreeformError::NotConverged { face },
                })?;
                (edited.surface, edited.entries)
            }
        };
        let segments = [base.surface.u_knots(), base.surface.v_knots()]
            .map(|knots| freeform_places(knots.degree(), knots.intervals().count()).len() - 1);
        Ok(Plan {
            report: FreeformFace {
                face,
                direction: self.edges[0].edge,
                base: Arc::new(base.surface),
                deviation: base.deviation,
                bound: base.bound,
                surface: Arc::new(surface),
                edges: self.edges.clone(),
                entries,
            },
            lanes: self.lanes.clone(),
            segments,
        })
    }
}

/// Resolve an Edge condition and the Surfaces it must follow. Include all neighbours in the lever.
fn boundary_piece<'a>(
    lane: LaneRef<'a>,
    spec: &FreeformSpec,
    rebuilt: &BTreeSet<FaceId>,
    bounds: &mut pm_numerics::Box3,
) -> Result<(FreeformEdge, Option<FreeformPiece<'a>>), FreeformError> {
    let edge = lane.edge();
    let other = edge.lanes().find(|l| l.id() != lane.id());
    let default = match other {
        None => None,
        Some(_) if edge.joins_smoothly_along(CONVEXITY_SAMPLES) => Some(Continuity::G1),
        Some(_) => Some(Continuity::G0),
    };
    let used = spec.conditions.get(&edge.id()).copied().unwrap_or(default);
    if other.is_some() && used.is_none() {
        return Err(FreeformError::FreeOnSharedEdge { edge: edge.id() });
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
    let condition = FreeformEdge {
        edge: edge.id(),
        default,
        used,
    };
    let piece = used.map(|order| FreeformPiece {
        order: order.order(),
        curve: edge.curve(),
        tol: edge.tolerance(),
        others,
    });
    Ok((condition, piece))
}

/// True if the Lanes of a side continue each other tangentially within the tolerances of the Vertices between them: a
/// net is smooth along its sides, so it follows no side with a kink beyond them.
fn runs_smoothly(world: &World, side: &[LaneId]) -> bool {
    side.windows(2).all(|pair| {
        let [arriving, leaving] = [world.lane(pair[0]), world.lane(pair[1])];
        arriving.end_vertex().is_some_and(|vertex| {
            vertex.joint(
                (arriving.edge(), arriving.direction()),
                (leaving.edge(), leaving.direction()),
            ) == JointKind::Tangent
        })
    })
}

/// The chart with the four chains of Lanes as the sides of the square.
fn sides_chart<'a>(
    world: &'a World,
    face: FaceId,
    spec: &FreeformSpec,
    rebuilt: &BTreeSet<FaceId>,
) -> Result<Chart<'a>, FreeformError> {
    let f = world.face(face);
    let side_lanes = f.side_lanes();
    let sides = match f.sides() {
        Ok(sides) if side_lanes.len() == SQUARE_SIDES && side_lanes.iter().all(|side| runs_smoothly(world, side)) => {
            sides
        }
        _ => return Err(without_sides(world, face)),
    };
    let rotation = match spec.direction {
        Some(edge) => (0..SQUARE_SIDES)
            .find(|&k| side_lanes[k].iter().any(|&lane| world.lane(lane).edge().id() == edge))
            .ok_or(FreeformError::DirectionNotOnFace { edge })?,
        None => default_rotation(face, &sides, spec.space)?,
    };
    let turned = |k: usize| (k + rotation) % SQUARE_SIDES;
    let sides: [Vec<SidePiece>; SQUARE_SIDES] = [0, 1, 2, 3].map(|k| sides[turned(k)].clone());
    let surface = f.surface();
    let map = SidesMap::new(surface, sides).map_err(|error| chart_error(face, error))?;
    // The conditions, piece by piece, and the box of the Faces involved.
    let mut bounds = f.space_box();
    let (mut edges, mut lanes) = (Vec::new(), Vec::new());
    let mut pieces: [Vec<Option<FreeformPiece<'_>>>; SQUARE_SIDES] = Default::default();
    let mut owners: [Vec<Option<EdgeId>>; SQUARE_SIDES] = Default::default();
    for (side, side_pieces) in pieces.iter_mut().enumerate() {
        for (piece, &id) in side_lanes[turned(side)].iter().enumerate() {
            let lane = world.lane(id);
            let (condition, data) = boundary_piece(lane, spec, rebuilt, &mut bounds)?;
            edges.push(condition);
            owners[side].push(Some(condition.edge));
            side_pieces.push(data);
            lanes.push(PlannedLane {
                axis: side % 2,
                carried: map.carried(side, piece),
                lane: id,
            });
        }
    }
    Ok(Chart {
        face,
        surface,
        square: Square::Sides {
            map: Box::new(map),
            pieces,
            edges: owners,
            lever: bounds.diagonal(),
        },
        edges,
        lanes,
    })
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
fn box_chart<'a>(
    world: &'a World,
    face: FaceId,
    spec: &FreeformSpec,
    rebuilt: &BTreeSet<FaceId>,
) -> Result<Chart<'a>, FreeformError> {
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
    let mut held = Vec::new();
    for (i, &l) in rim.iter().enumerate() {
        let e = l.edge();
        let (condition, piece) = boundary_piece(l, spec, rebuilt, &mut global)?;
        if let Some(piece) = piece {
            held.push((i, piece));
        }
        edges.push(condition);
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
    for l in rim {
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
        });
    }
    let square = if held.is_empty() {
        Square::Rectangle { frame, bounds }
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
                }
            }
        }
        Square::Sides {
            edges: positions.map(|row| {
                row.into_iter()
                    .map(|index| index.map(|i: usize| edges[i].edge))
                    .collect()
            }),
            map: Box::new(map),
            pieces,
            lever: global.diagonal(),
        }
    };
    Ok(Chart {
        face,
        surface: f.surface(),
        square,
        edges,
        lanes,
    })
}

/// The Face of a plan given its new Surface, its Lanes their curves on it and its free Edges the curves of those.
fn apply(world: &mut World, plan: &Plan) {
    let surface = Surface::Nurbs(Arc::clone(&plan.report.surface));
    let face = plan.report.face;
    world.face_mut(face).set_surface(surface.clone());
    world.face_mut(face).set_facing(Facing::Outward);
    for (planned, condition) in plan.lanes.iter().zip(&plan.report.edges) {
        let carried = planned.carried.clone();
        world.lane_mut(planned.lane).set_pcurve(carried.clone());
        if condition.used.is_none() {
            let curve = Curve::Surface(Arc::new(SurfaceCurve::new(surface.clone(), carried)));
            let mut edge = world.edge_mut(condition.edge);
            edge.set_curve(curve);
            edge.set_tol(0.0);
        }
    }
}

/// Moves the Vertices of the rebuilt Faces where only free Edges meet onto the new Surfaces, and returns the others.
fn move_free_vertices(world: &mut World, plans: &[Plan]) -> BTreeSet<VertexId> {
    let free: BTreeSet<EdgeId> = plans
        .iter()
        .flat_map(|plan| plan.report.edges.iter().filter(|e| e.used.is_none()).map(|e| e.edge))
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
    held
}

/// The Edge with the largest of the gaps `gaps`, whatever their order; of equal ones the Edge with the lowest ID.
fn farthest_off(gaps: impl IntoIterator<Item = (EdgeId, f64)>) -> Option<(EdgeId, f64)> {
    gaps.into_iter()
        .max_by_key(|&(edge, gap)| (total_order_key(gap), Reverse(edge)))
}

/// Takes the gaps of the held Edges and of the Vertices `held` at them as their tolerances, where all of them stay
/// below [`MAX_LOCAL_TOL`]. Otherwise it names the Edge farthest off; a Vertex counts for the Edge with the largest
/// gap among the held ones at it.
fn take_gaps(world: &mut World, plans: &[Plan], held: &BTreeSet<VertexId>) -> Result<(), FreeformError> {
    let edges: BTreeMap<EdgeId, f64> = plans
        .iter()
        .flat_map(|plan| plan.report.edges.iter().filter(|e| e.used.is_some()))
        .map(|condition| (condition.edge, world.edge(condition.edge).deviation()))
        .collect();
    let vertices: BTreeMap<VertexId, f64> = held
        .iter()
        .map(|&vertex| (vertex, world.vertex(vertex).deviation()))
        .collect();
    let at_vertices = vertices.iter().filter_map(|(&vertex, &gap)| {
        let around = world.vertex(vertex).edges().map(|edge| edge.id());
        let (edge, _) = farthest_off(around.filter_map(|edge| edges.get(&edge).map(|&own| (edge, own))))?;
        Some((edge, gap))
    });
    let farthest = farthest_off(edges.iter().map(|(&edge, &gap)| (edge, gap)).chain(at_vertices));
    if let Some((edge, gap)) = farthest {
        match compare_with_tolerance(gap, MAX_LOCAL_TOL, LINEAR_RESOLUTION) {
            Comparison::Less => {}
            Comparison::Within | Comparison::Greater => return Err(FreeformError::EdgeOff { edge, gap }),
        }
    }
    for (edge, gap) in edges {
        world.edge_mut(edge).set_tol(gap);
    }
    for (vertex, gap) in vertices {
        world.vertex_mut(vertex).raise_tol(gap);
    }
    Ok(())
}

/// The smooth flags of the held Edges that two Faces share, by the tangency rule, and the acceptance of their
/// continuity (see the module). Of several Edges that miss it, the one that misses the lowest order is named, and of
/// those the one that misses it by the most; of equal ones the one with the lowest ID.
fn accept_continuity(world: &mut World, plans: &[Plan]) -> Result<(), FreeformError> {
    let mut seen = BTreeSet::new();
    let mut missed = Vec::new();
    for plan in plans {
        for (planned, condition) in plan.lanes.iter().zip(&plan.report.edges) {
            let (Some(order), edge) = (condition.used, condition.edge) else {
                continue;
            };
            if !seen.insert(edge) || world.edge(edge).lanes().count() < 2 {
                continue;
            }
            world.edge_mut(edge).set_smooth(false);
            let smooth = world.edge(edge).joins_smoothly_along(CONVEXITY_SAMPLES);
            world.edge_mut(edge).set_smooth(smooth);
            let segments = plan.segments[planned.axis];
            match world.edge(edge).missed_continuity(order, segments) {
                Ok(None) => {}
                Ok(Some((order, measured))) => missed.push((edge, order, measured)),
                Err(_) => return Err(FreeformError::NotConverged { face: plan.report.face }),
            }
        }
    }
    let worst = missed
        .into_iter()
        .min_by_key(|&(edge, order, measured)| (order, Reverse(total_order_key(measured)), edge));
    match worst {
        Some((edge, order, measured)) => Err(FreeformError::ContinuityMissed { edge, order, measured }),
        None => Ok(()),
    }
}

/// Applies the plans to the World and accepts what their Edges show: their gaps and their continuity.
fn accept(world: &mut World, plans: &[Plan]) -> Result<(), FreeformError> {
    for plan in plans {
        apply(world, plan);
    }
    let held = move_free_vertices(world, plans);
    take_gaps(world, plans, &held)?;
    accept_continuity(world, plans)
}

/// The Edges whose tangency no net of `charts` meets, because its held sides contradict it at a corner, each with the
/// angle there: those by which the angle parts the two Faces farther than the largest tolerance of an Edge, over the
/// lever at which their continuity is accepted
/// ([`AnalysisEdgeRef::missed_continuity`](pm_analysis::AnalysisEdgeRef::missed_continuity)).
fn contradicted(world: &World, charts: &[Chart<'_>]) -> BTreeMap<EdgeId, f64> {
    let is_beyond = |&(edge, angle): &(EdgeId, f64)| {
        let faces = world.edge(edge).lanes().map(|lane| lane.face().space_box());
        let lever = faces.reduce(|a, b| a.union(&b)).map_or(0.0, |bounds| bounds.diagonal());
        !agrees_to_order_within(1, angle, lever, MAX_LOCAL_TOL)
    };
    charts
        .iter()
        .flat_map(Chart::corner_mismatches)
        .filter(is_beyond)
        .collect()
}

/// The fault of a net with a given number of spans, with its cause where its sides contradict the continuity it misses:
/// `corners` are the Edges [`contradicted`] names. Every other fault as it is.
fn explained(fault: FreeformError, corners: &BTreeMap<EdgeId, f64>) -> FreeformError {
    match fault {
        FreeformError::ContinuityMissed { edge, .. } => match corners.get(&edge) {
            Some(&angle) => FreeformError::CornerOffTangent { edge, angle },
            None => fault,
        },
        _ => fault,
    }
}

/// The Edge at fault in a net that more spans may cure: one too far off or one that misses its continuity.
fn edge_at_fault(error: &FreeformError) -> Option<EdgeId> {
    match error {
        FreeformError::EdgeOff { edge, .. } | FreeformError::ContinuityMissed { edge, .. } => Some(*edge),
        _ => None,
    }
}

/// The search for the nets of several Faces that lie within a tolerance, are ordered and are accepted together.
struct JointSearch<'a> {
    world: &'a World,
    charts: &'a [Chart<'a>],
    edits: &'a [EditEntry],
}

/// Where a joint search stands after a try: the counts it settled at, and the World with its plans or the fault.
type Tried = (Vec<NetSearch>, Result<(World, Vec<Plan>), FreeformError>);

impl JointSearch<'_> {
    /// Settles every net from the counts of `searches` on and accepts them together in a copy of the World.
    fn attempt(&self, mut searches: Vec<NetSearch>) -> Tried {
        let plans = self
            .charts
            .iter()
            .zip(&mut searches)
            .map(|(chart, search)| chart.plan(self.edits, chart.settled(search)?))
            .collect::<Result<Vec<_>, _>>();
        let result = plans.and_then(|plans| {
            let mut work = self.world.clone();
            accept(&mut work, &plans)?;
            Ok((work, plans))
        });
        (searches, result)
    }

    /// The directions of the nets whose spans decide the fault at `edge`, as groups that grow together, each of pairs
    /// (chart, direction): for an Edge too far off those along it. A missed continuity depends on the rows of the
    /// neighbouring sides as well, whose ends are the rows across it at its corners: those across it first, then those
    /// along it.
    fn deciding(&self, fault: &FreeformError, edge: EdgeId) -> Vec<Vec<(usize, usize)>> {
        let along = |turn: usize| -> Vec<(usize, usize)> {
            let holds = |(k, chart): (usize, &Chart<'_>)| {
                let d = chart.direction_along(edge)?;
                Some((k, if turn == 0 { d } else { 1 - d }))
            };
            self.charts.iter().enumerate().filter_map(holds).collect()
        };
        match fault {
            FreeformError::EdgeOff { .. } => vec![along(0)],
            _ => vec![along(1), along(0)],
        }
    }

    /// The first try after `searches`, which left `edge` with `fault`, in which that Edge is no longer at fault: the
    /// spans of the deciding directions grow together by doubling and halving ([`passing_count`]), then each group
    /// goes back alone as far as the Edge allows.
    ///
    /// # Errors
    /// The fault at the most spans where none cures it, and every failure that more spans do not cure.
    fn cured(&self, searches: &[NetSearch], fault: FreeformError, edge: EdgeId) -> Result<Tried, FreeformError> {
        let groups = self.deciding(&fault, edge);
        let counts = |group: &Vec<(usize, usize)>| group.iter().map(|&(k, d)| searches[k].space().spans[d]).min();
        let start: Vec<usize> = groups.iter().filter_map(counts).collect();
        let limits = groups
            .iter()
            .flatten()
            .map(|&(k, d)| most_spans(searches[k].space().degree[d]));
        let (Some(&fewest), Some(most)) = (start.iter().min(), limits.max()) else {
            return Err(fault);
        };
        // Where no count meets the sides by themselves, more spans do not bring the Edge nearer.
        let is_far = matches!(fault, FreeformError::EdgeOff { .. });
        let is_out_of_reach = is_far && groups.iter().flatten().any(|&(k, _)| !searches[k].sides_met());
        if fewest >= most || is_out_of_reach {
            return Err(fault);
        }
        let mut last = fault;
        let mut tried = |levels: &[usize]| {
            let mut raised = searches.to_vec();
            for (group, &level) in groups.iter().zip(levels) {
                for &(k, d) in group {
                    let limit = most_spans(raised[k].space().degree[d]);
                    raised[k].raise(d, level.min(limit));
                }
            }
            match self.attempt(raised) {
                (_, Err(error)) if edge_at_fault(&error) == Some(edge) => {
                    last = error;
                    Ok(None)
                }
                (_, Err(error)) if edge_at_fault(&error).is_none() => Err(error),
                other => Ok(Some(other)),
            }
        };
        let at_least = |spans: usize| start.iter().map(|&count| count.max(spans)).collect::<Vec<_>>();
        let together = passing_count(
            fewest + 1,
            most,
            |spans| 2 * spans,
            |spans| Ok(tried(&at_least(spans))?.map(|found| (spans, found))),
        )?;
        let Some((spans, mut found)) = together else {
            return Err(last);
        };
        let mut levels = at_least(spans);
        for group in 0..levels.len() {
            if levels.len() == 1 || levels[group] == start[group] {
                continue;
            }
            let alone = passing_count(
                start[group],
                levels[group],
                |spans| 2 * spans,
                |spans| {
                    let mut lowered = levels.clone();
                    lowered[group] = spans;
                    Ok(tried(&lowered)?.map(|found| (spans, found)))
                },
            )?;
            (levels[group], found) = alone.expect("the counts found together pass again");
        }
        Ok(found)
    }

    /// The World with every Face rebuilt and the plans that made it, from the counts of `searches` on. The counts
    /// never fall from one Edge at fault to the next, so the search ends.
    fn accepted(&self, searches: Vec<NetSearch>) -> Result<(World, Vec<Plan>), FreeformError> {
        let (mut searches, mut result) = self.attempt(searches);
        loop {
            let fault = match result {
                Ok(done) => return Ok(done),
                Err(fault) => fault,
            };
            let Some(edge) = edge_at_fault(&fault) else {
                return Err(fault);
            };
            (searches, result) = self.cured(&searches, fault, edge)?;
        }
    }
}

/// See [`crate::OperationsWorld::freeform`].
pub(crate) fn freeform(world: &mut World, spec: &FreeformSpec) -> Result<FreeformReport, FreeformError> {
    let rebuilt: BTreeSet<FaceId> = spec.faces.iter().copied().collect();
    assert!(
        !spec.faces.is_empty() && rebuilt.len() == spec.faces.len(),
        "a Freeform rebuilds distinct Faces, at least one"
    );
    assert!(
        spec.edits.is_empty() || spec.faces.len() == 1,
        "edits name the control points of the net of one Face"
    );
    let charts = spec
        .faces
        .iter()
        .map(|&face| Chart::new(world, face, spec, &rebuilt))
        .collect::<Result<Vec<_>, _>>()?;
    let corners = contradicted(world, &charts);
    let plans = match spec.space {
        FreeformSpace::Fixed(space) => {
            let plans = charts
                .iter()
                .map(|chart| chart.plan(&spec.edits, chart.fit(space)?))
                .collect::<Result<Vec<_>, _>>()?;
            accept(world, &plans).map_err(|fault| explained(fault, &corners))?;
            plans
        }
        FreeformSpace::Tolerance { degree, tolerance } => {
            // More spans do not cure a contradiction at a corner: no search is begun.
            let worst = corners
                .iter()
                .max_by_key(|&(&edge, &angle)| (total_order_key(angle), Reverse(edge)));
            if let Some((&edge, &angle)) = worst {
                return Err(FreeformError::CornerOffTangent { edge, angle });
            }
            let searches = charts
                .iter()
                .map(|chart| chart.search(degree, tolerance))
                .collect::<Result<Vec<_>, _>>()?;
            let joint = JointSearch {
                world,
                charts: &charts,
                edits: &spec.edits,
            };
            let (work, plans) = joint.accepted(searches)?;
            *world = work;
            plans
        }
    };
    let on_faces: BTreeSet<EdgeId> = plans
        .iter()
        .flat_map(|plan| plan.report.edges.iter().map(|e| e.edge))
        .collect();
    let unused = spec
        .conditions
        .keys()
        .filter(|edge| !on_faces.contains(edge))
        .copied()
        .collect();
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
