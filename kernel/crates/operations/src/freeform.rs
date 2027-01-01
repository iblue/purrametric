//! Rebuilding Faces as B-spline nets and editing their control points ([`crate::OperationsWorld::freeform`]): every
//! chosen Face gets the net S = B + Π_V(D) of a chosen space over its square map, B the net nearest to the Face that
//! meets the conditions of its held Edges ([`freeform_base`]) and D the edits ([`freeform_edited`]). The topology does
//! not change, every Face, Edge and Vertex keeps its ID and name, unless a Face comes off its Body or is cut (below).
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
//! where only such Edges meet moves onto the new Surface. The tolerance of every other held Edge becomes its gap, or how
//! far the angle between its Faces parts them over their size where that makes it smooth ([`settle_tangency`]); that of
//! a Vertex at one covers the ends there.
//!
//! **What an Edge bears.** A tolerance is at most [`MAX_LOCAL_TOL`], and an Edge is at least [`MIN_FEATURE_FACTOR`]
//! times as long as the largest one it and its Vertices have ([`AnalysisEdgeRef::below_minimum_size`]). So a short Edge
//! bears less ([`AnalysisEdgeRef::largest_tolerance_borne`]): one of 0.004 mm at most 0.0004 mm. This holds for every
//! tolerance a Freeform gives. A gap that an Edge does not bear asks for a nearer net, and where no net asked for is
//! near enough, the Face comes off; an angle that it does not bear leaves it an Edge that is not smooth.
//!
//! **A Face comes off** its Body, as a sheet of its own ([`unknit`]), where its base net leaves an Edge that it shares
//! with another Face, or a Vertex there, by more than the Edges there bear:
//!
//! | The Edge the base net leaves | What happens |
//! |---|---|
//! | shared with a Face that stays, or with a rebuilt one whose net meets it | the Face comes off along all its Edges, the other Face keeps the Edge |
//! | shared by two rebuilt Faces, both of whose nets leave it | both come off, each as a sheet of its own |
//! | open and held | only this Edge goes with the net; the Face stays |
//! | a seam of the Face | fails ([`FreeformError::EdgeOff`]): it cannot come off itself |
//! | none | every Edge is held as above |
//!
//! Of a Face that came off every Edge and Vertex goes with the new Surface. Its net is the one it would have in the
//! Body: the conditions say what it aims at, and what it misses, the gap included, is measured against the Faces it came
//! off ([`FreeformEdge::missed`]). No control point of it is bound but those that decide how it continues itself across
//! a seam: the two sides of a seam hold each other, so the sheet stays closed there whatever the edits do. Where they
//! part by more than the seam bears without edits it fails with [`FreeformError::EdgeOff`]. The base net alone decides,
//! before the edits: they leave a held Edge where it is, so no edit takes a Face off or brings it back.
//!
//! **Accepted** is a result in which every Edge bears the gaps of the held Edges and of their Vertices, and in which no
//! rebuilt Face cuts a Face of its Body ([`FaceAlgorithmsBodyRef::crossing_faces_of`], which leaves out the Faces that
//! share an Edge or a Vertex with it); one that came off is held against the Body it came off. How far the Faces at a
//! shared held Edge or at a target are from continuing each other is measured and reported ([`FreeformEdge::joint`]),
//! with the orders missed by the kernel's rule ([`FreeformEdge::missed`]): in a net of given spans that is not judged,
//! so that a user sees a net that misses an order and works on it. A net whose spans are sought is accepted only with
//! its shared held Edges within [`JOINT_LIMITS`].
//!
//! **Smooth** in the World is an Edge only by the tangency rule of the kernel, which is stricter: over two Faces 100 mm
//! wide, with the largest tolerance an Edge may have, it allows 0.0006° where the limits allow 0.01°.
//!
//! **Cuts** ([`FreeformSpec::split`]): a net has a continuous curvature, a side that runs from a line into an arc has
//! not. Where in one direction no net up to the most spans meets the held sides, the Face is cut from the Vertices at
//! which they jump to the opposite side ([`crate::freeform_split`]), and every piece gets a net. Both nets beside a cut
//! are held to the tangent planes of the Face before the cut, turned about the cut into those of the sides at its ends
//! ([`smooth_along_cut`]), so they are tangent to each other.
//!
//! A cut comes after the net and before taking off: a Face that one net follows is not cut, and one whose pieces do not
//! hold all their Edges loses its cuts and is rebuilt whole, so that it comes off as one sheet with one net. Pieces
//! never come off. Not cut is a Face with an Edge that is brought to a target, and one whose sides jump in both
//! directions of the net, where cuts would cross; what then takes it off says so ([`EdgeMiss::jumps_both_ways`]). A
//! Face that is cut takes no edits ([`FreeformError::EditsOnPieces`]). What the report and the errors name are the
//! Faces and the Edges before the cuts.
//!
//! **Spans within a tolerance** ([`FreeformSpace::Tolerance`]): of the nets with equal spans that lie within the
//! tolerance and whose rows are ordered, a Face gets the one with the fewest control points ([`NetSearch`]), from the
//! counts on that leave a row free between held sides. Where the finished Faces show an Edge too far off or a missed
//! continuity, the spans that decide it grow until the Edge is accepted. An Edge that no number of spans brings near
//! enough takes its Face off, and so do held sides that only nets with unordered rows follow; the search then begins
//! anew, that Face held nowhere. An accepted Edge that is not smooth by the
//! kernel's rule gets more spans where that makes it so with at most [`SMOOTH_POINTS_PERCENT`] of the control points;
//! otherwise the net with fewer stays. The nets sought are those the Faces alone give: the joints, the softness and the
//! edits then apply to the net found.
//!
//! **The distance** of the new Surface from the Face before is reported with its place ([`FreeformFace::deviation`]).
//! It is taken over the whole square of the net, which on a rectangular net reaches beyond the trims of the Face.
//!
//! A Face with non-winding trims can use a rectangular net over its parameter bounds. The original
//! free PCurves are mapped into the unit square at the same Edge parameters. Held Edges can occupy
//! all or part of a side. Their conditions apply to the rows along that side.
//!
//! The remaining limits are trims whose images need another parameter ([`NoChartReason::BoxMap`]),
//! the tube map ([`NoChartReason::Tube`]), Edges held through spans, the reliefs at
//! Vertices where two held Edges are incompatible (the acceptance fails there instead), the continuity of an open
//! Edge held to the Face before the rebuild (which is gone from the result and is not measured), targets that are curves
//! without a Face, and the crossings of a rebuilt Face with the Faces that share an Edge or a Vertex with it.

use std::cell::OnceCell;
use std::cmp::{Ordering, Reverse};
use std::collections::{BTreeMap, BTreeSet};
use std::sync::Arc;

use pm_analysis::prelude::*;
use pm_analysis::{JointMismatch, MissedOrder};
use pm_face_algorithms::prelude::*;
use pm_geometric_algorithms::prelude::*;
use pm_geometric_algorithms::{
    CornerTurn, EditEntry, EditLayer, EditStroke, EntryReport, FoldingEdit, FreeformBase, FreeformDeviation,
    FreeformDistance, FreeformEditError, FreeformEdits, FreeformFitError, FreeformInput, FreeformJoint, FreeformPiece,
    NetSearch, NetSearchError, NetSpace, NetWish, OtherSide, SquareLattice, freeform_base, freeform_bound,
    freeform_edited, freeform_places, passing_count, rectangle_place,
};
use pm_geometry::{
    Continuity, Curve, CurveEval, Frame2, JOINT_LIMITS, JointKind, Line2, NurbsSurface, PCurve, PCurveEval,
    SQUARE_SIDES, SidePiece, SidesMap, SquareMapError, Surface, SurfaceCurve, SurfaceEval,
};
use pm_naming::Name;
use pm_numerics::{
    ANGULAR_RESOLUTION, Box2, Comparison, LINEAR_RESOLUTION, MAX_LOCAL_TOL, Vec2, Vec3, agrees_to_order_within,
    compare_exact, compare_parameters, compare_with_tolerance, equal_exact, exceeds_local_tolerance, largest_exact,
    part_bounds, same_parameter, total_order_key,
};
use pm_oriented_geometry::prelude::*;
use pm_topology::{BodyId, Direction, EdgeId, EdgeRef, FaceId, Facing, LaneId, LaneRef, VertexId, World};

use crate::CONVEXITY_SAMPLES;
use crate::freeform_split::{Division, FaceCuts, SquareSides, divided};
use crate::unknit::unknit;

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

/// The most control points of the nets that make an accepted Edge smooth by the kernel's rule, in percent of those of
/// the nets with the fewest: half as many again. Later Features treat a smooth Edge better, but a user picks and reads
/// control points by hand, and beyond that a net is worse for them than an angle nobody sees. A choice.
const SMOOTH_POINTS_PERCENT: usize = 150;

/// The space given where only the corners of the sides are asked about, which do not depend on it.
const CORNER_SPACE: NetSpace = NetSpace {
    degree: [1, 1],
    spans: [1, 1],
};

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
    /// The space of the nets: degree and spans per direction, or the tolerance that finds the spans.
    pub space: FreeformSpace,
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
    /// Where the spans are sought: the spaces of the nets of Faces that keep theirs, because their edits were made on
    /// them ([`FreeformSpace::kept_by`]). Without meaning with given spans.
    pub kept: BTreeMap<FaceId, NetSpace>,
    /// Whether a Face whose held sides no net follows, because their curvature jumps at a Vertex, is cut there into
    /// pieces with a net each (see the module).
    pub split: bool,
}

impl FreeformSpec {
    /// The rebuild of `faces` as nets of `space`, nearest to the Faces, with the default conditions, directions and corners
    /// and without edits.
    pub fn new(faces: Vec<FaceId>, space: impl Into<FreeformSpace>) -> FreeformSpec {
        FreeformSpec {
            faces,
            space: space.into(),
            direction: None,
            corners: None,
            conditions: BTreeMap::new(),
            joints: BTreeMap::new(),
            softness: 0.0,
            edits: BTreeMap::new(),
            kept: BTreeMap::new(),
            split: false,
        }
    }

    /// The same rebuild as the Faces alone give it: without joints, softness, edits and kept spaces.
    fn plain(&self) -> FreeformSpec {
        FreeformSpec {
            joints: BTreeMap::new(),
            softness: 0.0,
            edits: BTreeMap::new(),
            kept: BTreeMap::new(),
            ..self.clone()
        }
    }

    /// Whether the nets are those the Faces alone give ([`FreeformSpec::plain`]).
    fn is_plain(&self) -> bool {
        self.joints.is_empty()
            && self.edits.is_empty()
            && self.kept.is_empty()
            && equal_exact(&self.softness, &0.0, "a number of the user, none at 0")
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
    /// The Face is cut into pieces with a net each, and the edits name the control points of one net.
    EditsOnPieces {
        /// The Face.
        face: FaceId,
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
    /// A held seam, both Lanes of which lie in the rebuilt Face, or a Vertex at one, lies farther from the new Face than
    /// the Edges there bear: than [`MAX_LOCAL_TOL`], or than the length of a short one allows. Along every other held
    /// Edge the Face comes off instead.
    EdgeOff {
        /// The Edge whose gap is the largest multiple of what it may be.
        edge: EdgeId,
        /// Its gap, in mm.
        gap: f64,
        /// The most the gap may be, in mm.
        most: f64,
    },
    /// A shared held Edge misses an order of its condition by more than [`JOINT_LIMITS`] in every net tried within the
    /// tolerance asked.
    ContinuityMissed {
        /// The Edge that misses the lowest order, and that order by the most.
        edge: EdgeId,
        /// The order missed first.
        order: Continuity,
        /// Its largest value: the angle between the normals in rad, or the relative difference of the curvatures or of
        /// their rates ([`MissedOrder::value`]).
        measured: f64,
    },
    /// At an end of a shared Edge that is held to be tangent or more, the held sides of the net that meet there span
    /// another tangent plane than the one the Edge asks for, farther from it than [`JOINT_LIMITS`] allow. The
    /// net follows its sides, so it misses the tangency there with any number of spans; the Edge can be held in
    /// position. Only where the spans are sought.
    CornerOffTangent {
        /// The Edge.
        edge: EdgeId,
        /// The angle between the two planes, in radians.
        angle: f64,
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
    /// The base net of a Face is not regular, or none within the tolerance asked is ordered, while one is with every
    /// Edge held to G1 at most: the curvature or its rate that this Edge asks for turns the rows of the net back over
    /// each other.
    EdgeFolds {
        /// The Face.
        face: FaceId,
        /// The first Edge of the Face, in the order of its Loop, whose order alone does so.
        edge: EdgeId,
        /// The order it is held to, G2 or G3.
        order: Continuity,
    },
    /// No net at all has the order of an Edge along the whole of it, and the Face has none that is accepted: a held
    /// Edge at one of its ends keeps its Curve, which bends there otherwise than the Face beside does in the same
    /// direction.
    EndsDiffer {
        /// The Face.
        face: FaceId,
        /// The Edge.
        edge: EdgeId,
        /// The order it is held to, G2 or G3.
        order: Continuity,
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
    /// Nets with ordered rows lie within the tolerance asked, but have too few spans to follow the held Edges, and
    /// none with more spans, up to the most ([`FREEFORM_MAX_SPANS`]), has its rows in order; and the held Edges are
    /// seams, along which the Face cannot come off.
    SidesNotOrdered {
        /// The Face.
        face: FaceId,
    },
    /// A least squares, the length of a side or a measure of continuity does not converge.
    NotConverged {
        /// The Face.
        face: FaceId,
    },
}

impl FreeformError {
    /// The same failure told of other Faces and Edges: `face` and `edge` give the one to name for each it names.
    fn told_of(self, face: impl Fn(FaceId) -> FaceId, mut edge: impl FnMut(EdgeId) -> EdgeId) -> FreeformError {
        use FreeformError::*;
        match self {
            NoChart { face: f, reason } => NoChart { face: face(f), reason },
            DirectionNotOnFace { edge: e } => DirectionNotOnFace { edge: edge(e) },
            DirectionAmbiguous { face: f } => DirectionAmbiguous { face: face(f) },
            FreeOnSharedEdge { edge: e } => FreeOnSharedEdge { edge: edge(e) },
            EditsOnPieces { face: f } => EditsOnPieces { face: face(f) },
            NoCommonTangentPlane { edge: e } => NoCommonTangentPlane { edge: edge(e) },
            NoTarget { edge: e } => NoTarget { edge: edge(e) },
            EdgeOff { edge: e, gap, most } => EdgeOff {
                edge: edge(e),
                gap,
                most,
            },
            ContinuityMissed {
                edge: e,
                order,
                measured,
            } => ContinuityMissed {
                edge: edge(e),
                order,
                measured,
            },
            CornerOffTangent { edge: e, angle } => CornerOffTangent { edge: edge(e), angle },
            // The target lies on no rebuilt Face, so no cut divides it.
            TargetRefused {
                edge: e,
                target,
                reason,
            } => TargetRefused {
                edge: edge(e),
                target,
                reason,
            },
            CornersNotOnFace { face: f } => CornersNotOnFace { face: face(f) },
            LayerFolds { face: f } => LayerFolds { face: face(f) },
            Folds { face: f, entry } => Folds { face: face(f), entry },
            EdgeFolds {
                face: f,
                edge: e,
                order,
            } => EdgeFolds {
                face: face(f),
                edge: edge(e),
                order,
            },
            EndsDiffer {
                face: f,
                edge: e,
                order,
            } => EndsDiffer {
                face: face(f),
                edge: edge(e),
                order,
            },
            Crosses { face: f, other } => Crosses {
                face: face(f),
                other: face(other),
            },
            NotSymmetric { face: f, entry } => NotSymmetric { face: face(f), entry },
            ToleranceNotReached { face: f, deviation } => ToleranceNotReached {
                face: face(f),
                deviation,
            },
            NetNotOrdered { face: f, deviation } => NetNotOrdered {
                face: face(f),
                deviation,
            },
            SidesNotOrdered { face: f } => SidesNotOrdered { face: face(f) },
            NotConverged { face: f } => NotConverged { face: face(f) },
        }
    }
}

/// A cut that divided a Face into pieces with a net each.
#[derive(Clone, Debug, PartialEq)]
pub struct FreeformCut {
    /// The new Edge along it, without a name.
    pub edge: EdgeId,
    /// The Face it divides; the ID stays with one of the pieces.
    pub face: FaceId,
    /// The Vertices at which the curvature of a side of the Face jumps and from which the cut runs: one or two.
    pub jumps: Vec<VertexId>,
    /// The tangency of the two nets along it where they miss it by the kernel's rule: a sharp Edge where it is beyond
    /// [`JOINT_LIMITS`]. None where the Edge is smooth.
    pub missed: Option<MissedOrder>,
}

/// The condition of an Edge of a rebuilt Face and how it is met.
#[derive(Clone, Debug, PartialEq)]
pub struct FreeformEdge {
    /// The Edge, as it was before the rebuild. Where the Face came off its Body, its own half of the Edge is another one
    /// ([`FreeformFace::off`]).
    pub edge: EdgeId,
    /// The Edge before the rebuild that it is a part of where a cut divided it; otherwise, and for a cut, itself.
    pub whole: EdgeId,
    /// Its default condition (none: free).
    pub default: Option<Continuity>,
    /// The condition used (none: free).
    pub used: Option<Continuity>,
    /// The Edge it is brought to or lies on.
    pub target: Option<EdgeId>,
    /// Whether it goes with the new Surface instead of staying where it is: a free one, one brought to a target, an open
    /// one that the net does not reach, and every one of a Face that came off its Body.
    pub follows: bool,
    /// How far the base net leaves it, in mm, where it is open, was to stay and goes with the net because of that.
    pub left: Option<f64>,
    /// The side of the net it lies along, 0 to 3 as in [`SidesMap`]: from it the held rows count inward. None for a free
    /// trim of a rectangular net.
    pub side: Option<usize>,
    /// How far the Faces are from continuing each other there: at a held Edge between two Faces, also where they came
    /// apart there, and at a target.
    pub joint: Option<JointMismatch>,
    /// The orders of the condition missed by the kernel's rule of continuity though the Edge is accepted, the lowest first;
    /// none where it meets them all and is smooth. Where the gap is more than the Edge bears (at a target, at an Edge
    /// where two Faces came apart, at an open Edge that does not stay where it was) that is G0 alone.
    pub missed: Vec<MissedOrder>,
    /// The angle in radians by which the held sides that meet at an end of the Edge span another tangent plane than the
    /// one the condition asks for, where it is beyond [`JOINT_LIMITS`]: with any number of spans the net misses
    /// the tangency there.
    pub corner: Option<f64>,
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
    /// The side of the net it lies along, as in [`FreeformEdge::side`]; none where the Face has no four sides or the
    /// first of them is undecided.
    pub side: Option<usize>,
}

/// An Edge that a net does not reach.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct EdgeMiss {
    /// The Edge, as it was before the rebuild.
    pub edge: EdgeId,
    /// How far the base net leaves it, or a Vertex at its ends, in mm.
    pub gap: f64,
    /// The most the gap may be, in mm: [`MAX_LOCAL_TOL`], or what the length of a short Edge there allows.
    pub most: f64,
    /// Whether the Face was to be cut where its sides jump ([`FreeformSpec::split`]) and could not be, because they
    /// jump in both directions of the net and cuts across both would cross.
    pub jumps_both_ways: bool,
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
    /// ([`FreeformBase`]). How far the Face with its edits lies off is [`FreeformFace::deviation`].
    pub base_deviation: f64,
    /// Per control point of the net whether a held Edge binds it; where the Face came off its Body only a seam does.
    pub bound: Vec<bool>,
    /// The new Surface S.
    pub surface: Arc<NurbsSurface>,
    /// Its Edges in the order of its sides with their conditions.
    pub edges: Vec<FreeformEdge>,
    /// Per entry of the Face, and then per stroke that moves control points, what it moved.
    pub entries: Vec<EntryReport>,
    /// The layer and the strokes of the Face as one layer in the space of the net; none where it has neither.
    pub layer: Option<EditLayer>,
    /// The share of the displacements of the last stroke that the bound control points leave; none without a stroke and
    /// for one that moves nothing.
    pub stroke_kept: Option<f64>,
    /// Why the Face came off its Body, as a sheet of its own; none where it stayed.
    pub off: Option<EdgeMiss>,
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
    Sides(Arc<SidesMap>),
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
            SquareMap::Box { frame, bounds } => rectangle_place(*frame, *bounds, s, t),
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
    /// Per rebuilt Face, in the order of the spec; a divided one with its pieces in the order along its cuts.
    pub faces: Vec<FreeformFace>,
    /// The cuts of divided Faces, those of one in their order.
    pub cuts: Vec<FreeformCut>,
    /// The Edges a condition was asked for that lie on no rebuilt Face.
    pub unused: Vec<EdgeId>,
    /// The sheets of the Faces that came off their Bodies, one per Face, each with the name of the Body it came off.
    pub sheets: Vec<BodyId>,
}

/// The planned rebuild of one Face, made from the unchanged World.
#[derive(Clone)]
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
    /// The Lane of the target its Edge is brought to.
    target: Option<LaneId>,
    /// The Lane across its Edge that it came apart from, because the Face of either came off its Body.
    beside: Option<LaneId>,
}

/// What the nets do not hold although it is asked.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
struct Released {
    /// The Faces that come off their Bodies, with all their Edges.
    faces: BTreeSet<FaceId>,
    /// Open Edges of other Faces, which go with the new Surface: nothing comes off there.
    edges: BTreeSet<EdgeId>,
}

/// What lies across an Edge from a Lane.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Across {
    /// Nothing: the Edge is open.
    Open,
    /// The same Face again: a seam, along which no Face comes off.
    Itself,
    /// Another Face.
    Other,
}

/// What lies across the Edge of `lane`.
fn across(lane: LaneRef<'_>) -> Across {
    match lane.partner() {
        None => Across::Open,
        Some(partner) if partner.face().id() == lane.face().id() => Across::Itself,
        Some(_) => Across::Other,
    }
}

/// A gap at an Edge against the most it may be there.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Gap {
    /// How far a trim lies from the Edge, or from a Vertex at its end, in mm.
    size: f64,
    /// The largest tolerance that the Edges which would have it bear ([`AnalysisEdgeRef::largest_tolerance_borne`]).
    most: f64,
}

impl Gap {
    /// The multiple of what it may be.
    fn excess(self) -> f64 {
        self.size / self.most
    }

    /// Of the two the larger multiple of what it may be; of equal ones this.
    fn worse(self, other: Gap) -> Gap {
        match total_order_key(self.excess()).cmp(&total_order_key(other.excess())) {
            Ordering::Less => other,
            Ordering::Equal | Ordering::Greater => self,
        }
    }

    /// Whether the Edges there cannot have it as their tolerance.
    fn is_too_far(self) -> bool {
        match compare_with_tolerance(self.size, MAX_LOCAL_TOL, LINEAR_RESOLUTION) {
            Comparison::Less => {
                compare_exact(
                    self.size,
                    self.most,
                    "a gap against the most the minimum size of an Edge leaves it, which is the rule checked",
                ) == Ordering::Greater
            }
            Comparison::Within | Comparison::Greater => true,
        }
    }
}

/// The Edge with the gap that is the largest multiple of what it may be, whatever their order; of equal ones the Edge
/// with the lowest ID.
fn worst_gap(gaps: impl IntoIterator<Item = (EdgeId, Gap)>) -> Option<(EdgeId, Gap)> {
    gaps.into_iter()
        .max_by_key(|&(edge, gap)| (total_order_key(gap.excess()), Reverse(edge)))
}

/// How far the trim `carried` on `surface` lies from the curve of `edge` or, at its ends, from the Vertices there: of
/// these gaps the worst against what the Edge bears, and at a Vertex every Edge that ends in it.
///
/// # Cost
/// A few evaluations per span of the Edge, and what the Edges at its Vertices bear.
fn gap_on(edge: EdgeRef<'_>, carried: &PCurve, surface: &Surface) -> Gap {
    let (t0, t1) = (edge.t0(), edge.t1());
    let along = Gap {
        size: edge.curve().deviation_on_surface(surface, carried, t0, t1),
        most: edge.largest_tolerance_borne(),
    };
    let ends = [(edge.start(), t0), (edge.end(), t1)];
    let at_ends = ends.into_iter().filter_map(|(vertex, t)| {
        let vertex = vertex?;
        let size = carried.eval_on(surface, t).dist(vertex.point());
        let around = vertex.edges().map(|edge| edge.largest_tolerance_borne());
        let gaps = around.map(move |most| Gap { size, most });
        gaps.reduce(Gap::worse)
    });
    at_ends.fold(along, Gap::worse)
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
        /// Shared with the reports of the nets made on it.
        map: Arc<SidesMap>,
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

impl Square<'_> {
    /// The map into the parameter plane alone.
    fn map(&self) -> SquareMap {
        match self {
            Square::Sides { map, .. } => SquareMap::Sides(Arc::clone(map)),
            Square::Rectangle { frame, bounds } => SquareMap::Box {
                frame: *frame,
                bounds: *bounds,
            },
        }
    }
}

/// Where the fits of a net take the points of its Face from.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Points {
    /// From its Surface, each at its place.
    Surface,
    /// From the lattice the Surface was read on once ([`Chart::lattice`]), as far as there is one: for a search, which
    /// fits many nets to one Face, all without softness. They are off by about
    /// [`FIT_ACCURACY`](pm_numerics::FIT_ACCURACY).
    Lattice,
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
    /// How far a net may leave the Face to run more evenly, in mm.
    softness: f64,
    /// See [`Chart::lattice`].
    lattice: OnceCell<Option<SquareLattice>>,
}

impl<'a> Chart<'a> {
    /// The chart of `face`, along its sides first. A missing or folded sides map leaves the rectangle to try, unless the
    /// corners are picked.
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
            }) if spec.corners.is_none() => return box_chart(world, face, spec, rebuilt),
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
            .grid(chart.surface, &s, &t)
            .map_err(|error| chart_error(face, error))
        {
            Err(FreeformError::NoChart {
                reason: NoChartReason::BoxMap,
                ..
            }) if spec.corners.is_none() => box_chart(world, face, spec, rebuilt),
            Err(error) => Err(error),
            Ok(_) => Ok(chart),
        }
    }

    /// The points of the Surface at a grid of places of the square, those along s and those along t, row by row.
    ///
    /// # Errors
    /// [`FreeformError::NoChart`] where the map folds or leaves the Surface at one of them.
    fn grid(&self, ss: &[f64], ts: &[f64]) -> Result<Vec<Vec3>, FreeformError> {
        let refused = |error| chart_error(self.face, error);
        Ok(match &self.square {
            Square::Sides { map, .. } => {
                let places = map.grid(self.surface, ss, ts).map_err(refused)?;
                places.into_iter().map(|uv| self.surface.eval(uv.x, uv.y)).collect()
            }
            Square::Rectangle { frame, bounds } => {
                let places = ss.iter().flat_map(|&s| ts.iter().map(move |&t| (s, t)));
                let value = FreeformBase::rectangle(self.surface, *frame, *bounds).map_err(refused)?;
                places.map(|(s, t)| value(s, t)).collect()
            }
        })
    }

    /// The points of the Face over the square, read once for all nets of a search: its cells end where a side goes from
    /// one piece to the next. None where no lattice follows the Face, or where the map folds or leaves the Surface at
    /// one of its places, which the fit of a net then tells.
    ///
    /// # Cost
    /// That of [`SquareLattice::new`] for the first call.
    fn lattice(&self) -> Option<&SquareLattice> {
        let read = || {
            let bends = [0, 1].map(|d| match &self.square {
                Square::Rectangle { .. } => Vec::new(),
                Square::Sides { map, .. } => map.bends(d),
            });
            let lattice = SquareLattice::new(|ss, ts| self.grid(ss, ts), [&bends[0], &bends[1]]);
            lattice.ok().flatten()
        };
        self.lattice.get_or_init(read).as_ref()
    }

    /// The lattice the points `points` come from; none where they are those of the Surface.
    fn lattice_of(&self, points: Points) -> Option<&SquareLattice> {
        match points {
            Points::Surface => None,
            Points::Lattice => {
                assert!(
                    equal_exact(&self.softness, &0.0, "a number of the user, none at 0"),
                    "a search fits nets without softness"
                );
                self.lattice()
            }
        }
    }

    /// What the fit of a net of `space` along the sides takes; none on a rectangle.
    fn input(&self, space: NetSpace, points: Points) -> Option<FreeformInput<'_>> {
        let Square::Sides { map, pieces, lever, .. } = &self.square else {
            return None;
        };
        Some(FreeformInput {
            surface: self.surface,
            map,
            lattice: self.lattice_of(points),
            space,
            pieces: pieces.clone(),
            lever: *lever,
            softness: self.softness,
        })
    }

    /// The base net of `space`.
    fn fit(&self, space: NetSpace, points: Points) -> Result<FreeformBase, FreeformError> {
        let face = self.face;
        let fitted = match (&self.square, self.lattice_of(points)) {
            (Square::Rectangle { .. }, Some(lattice)) => {
                FreeformBase::free(space, |ss, ts| lattice.grid(ss, ts), |s, t| lattice.point(s, t))
            }
            (Square::Rectangle { frame, bounds }, None) => {
                FreeformBase::in_box(self.surface, *frame, *bounds, space, self.softness)
            }
            (Square::Sides { .. }, _) => {
                let input = self.input(space, points);
                freeform_base(&input.expect("a square along sides has their input"))
            }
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
        let (Some(input), Square::Sides { edges, .. }) = (self.input(CORNER_SPACE, Points::Surface), &self.square)
        else {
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

    /// The Edges of the Face along the sides of the square, where every one of them lies there and once; none otherwise.
    fn whole_sides(&self) -> Option<SquareSides<'_>> {
        let Square::Sides { map, pieces, edges, .. } = &self.square else {
            return None;
        };
        let along: Vec<EdgeId> = edges.iter().flatten().copied().collect::<Option<_>>()?;
        let distinct: BTreeSet<EdgeId> = along.iter().copied().collect();
        if along.len() != self.edges.len() || distinct.len() != along.len() {
            return None;
        }
        Some(SquareSides {
            surface: self.surface,
            map,
            edges: [0, 1, 2, 3].map(|side| {
                let held = pieces[side].iter().map(Option::is_some);
                edges[side].iter().flatten().copied().zip(held).collect()
            }),
        })
    }

    /// Whether the Face is to be cut for nets of `space`, and where ([`FacePlan`]).
    fn face_plan(&self, world: &World, space: FreeformSpace) -> FacePlan<'_> {
        let Some(sides) = self.whole_sides() else {
            return FacePlan::Whole;
        };
        let jump = [0, 1].map(|d| sides.jump_along(world, d));
        if jump == [false, false] {
            return FacePlan::Whole;
        }
        // Whether the sides are met does not depend on the distance asked of the rest of the net.
        let Ok(search) = self.search(space.degree(), MAX_LOCAL_TOL, Points::Lattice, &Released::default()) else {
            return FacePlan::Whole;
        };
        let across = match [0, 1].map(|d| search.sides_met(d)) {
            [false, true] => 0,
            [true, false] => 1,
            [false, false] if jump == [true, true] => return FacePlan::JumpsBothWays,
            [true, true] | [false, false] => return FacePlan::Whole,
        };
        match sides.cuts(world, across) {
            Ok(cuts) if !cuts.is_empty() => FacePlan::Cut(FaceCuts { sides, across, cuts }),
            Ok(_) | Err(_) => FacePlan::Whole,
        }
    }

    /// The side and the piece of the square that the Edge `edge` is.
    fn place_of(&self, edge: EdgeId) -> Option<(usize, usize)> {
        let Square::Sides { edges, .. } = &self.square else {
            return None;
        };
        edges
            .iter()
            .enumerate()
            .find_map(|(side, row)| Some((side, row.iter().position(|&own| own == Some(edge))?)))
    }

    /// The Edge of a held piece of a side.
    fn edge_of(&self, side: usize, piece: usize) -> EdgeId {
        match &self.square {
            Square::Sides { edges, .. } => edges[side][piece].expect("a piece with a condition is an Edge"),
            Square::Rectangle { .. } => unreachable!("nothing is held on a rectangle"),
        }
    }

    /// Per side of the square the highest order one of its pieces is held to; none for a free side and one whose pieces
    /// are all `released`.
    fn orders(&self, released: &Released) -> [Option<usize>; SQUARE_SIDES] {
        match &self.square {
            Square::Sides { pieces, edges, .. } if !released.faces.contains(&self.face) => [0, 1, 2, 3].map(|k| {
                let held = pieces[k].iter().zip(&edges[k]).filter_map(|(piece, edge)| {
                    let is_released = edge.is_some_and(|edge| released.edges.contains(&edge));
                    piece.as_ref().filter(|_| !is_released)
                });
                held.map(|piece| piece.order).max()
            }),
            _ => [None; SQUARE_SIDES],
        }
    }

    /// Its Edges that are to stay where they are, each with its index and how far the base net `net` leaves it.
    fn gaps(&self, world: &World, net: &NurbsSurface) -> impl Iterator<Item = (EdgeId, usize, Gap)> {
        let surface = Surface::Nurbs(Arc::new(net.clone()));
        let staying = self.edges.iter().enumerate().filter(|(_, edge)| !edge.follows);
        staying.map(move |(k, edge)| {
            let gap = gap_on(world.edge(edge.edge), &self.lanes[k].carried, &surface);
            (edge.edge, k, gap)
        })
    }

    /// The search for the spans of its net at `degree` within `tolerance`: from the counts on that leave a row free
    /// between held sides, without those of `released`.
    fn search(
        &self,
        degree: [usize; 2],
        tolerance: f64,
        points: Points,
        released: &Released,
    ) -> Result<NetSearch, FreeformError> {
        let orders = self.orders(released);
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
        match self.lattice_of(points) {
            Some(lattice) => NetSearch::new(|ss, ts| Ok(lattice.grid(ss, ts)), wish),
            None => NetSearch::new(|ss, ts| self.grid(ss, ts), wish),
        }
    }

    /// The first net from the counts of `search` on that meets its tolerance and is ordered.
    fn settled(&self, search: &mut NetSearch, points: Points) -> Result<FreeformBase, FreeformError> {
        let face = self.face;
        let fit = |space| match self.fit(space, points) {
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
            NetSearchError::NotOrderedAtSides => FreeformError::SidesNotOrdered { face },
            NetSearchError::Failed(error) => error,
        })
    }

    /// The direction of the net that runs along the held Edge `edge`; none where the Face does not hold it.
    fn direction_along(&self, edge: EdgeId) -> Option<usize> {
        let held = |condition: &FreeformEdge| condition.edge == edge && condition.used.is_some();
        self.edges.iter().position(held).map(|k| self.lanes[k].axis)
    }

    /// Per control point of the net `net` whether it decides how the Face continues itself across a seam.
    fn bound_at_seams(&self, world: &World, net: &NurbsSurface) -> Vec<bool> {
        let knots = [net.u_knots(), net.v_knots()].map(Arc::clone);
        let Square::Sides { map, pieces, edges, .. } = &self.square else {
            return vec![false; knots[0].count() * knots[1].count()];
        };
        let is_seam = |edge: &Option<EdgeId>| {
            edge.is_some_and(|edge| world.edge(edge).lanes().any(|lane| across(lane) == Across::Itself))
        };
        let orders = [0, 1, 2, 3].map(|side| {
            let held = pieces[side].iter().zip(&edges[side]);
            held.map(|(piece, edge)| piece.as_ref().filter(|_| is_seam(edge)).map(|piece| piece.order))
                .collect::<Vec<_>>()
        });
        let bound = freeform_bound(map, &orders, &knots);
        bound.iter().map(Option::is_some).collect()
    }

    /// The edits applied to the base net `base` of `space`, and the Face and its boundary that follow, all of it where
    /// `released` takes the Face off its Body: then only the control points at its seams are bound, whose two sides hold
    /// each other.
    fn plan(
        &self,
        world: &World,
        edits: Option<&FreeformFaceEdits>,
        space: NetSpace,
        mut base: FreeformBase,
        released: &Released,
    ) -> Result<Plan, FreeformError> {
        let face = self.face;
        let mut edges = self.edges.clone();
        for (edge, planned, gap) in self.gaps(world, &base.surface) {
            if released.edges.contains(&edge) {
                edges[planned].left = Some(gap.size);
                edges[planned].follows = true;
            }
        }
        let mut off = None;
        if released.faces.contains(&face) {
            let gaps = self.gaps(world, &base.surface);
            let shared = gaps.filter(|&(_, k, _)| across(world.lane(self.lanes[k].lane)) == Across::Other);
            let (edge, gap) = worst_gap(shared.map(|(edge, _, gap)| (edge, gap)))
                .expect("a Face comes off its Body at an Edge to another Face");
            off = Some(EdgeMiss {
                edge,
                gap: gap.size,
                most: gap.most,
                jumps_both_ways: false,
            });
            for (bound, at_seam) in base.bound.iter_mut().zip(self.bound_at_seams(world, &base.surface)) {
                *bound &= at_seam;
            }
            edges.iter_mut().for_each(|condition| condition.follows = true);
        }
        let edited = match edits {
            None => None,
            Some(edits) => {
                let edits = FreeformEdits {
                    entries: &edits.entries,
                    layer: edits.layer.as_ref(),
                    strokes: &edits.strokes,
                };
                let edited = freeform_edited(&base.surface, space, &base.bound, &edits);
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
        let (surface, entries, layer, stroke_kept) = match edited {
            Some(edited) => (edited.surface, edited.entries, edited.layer, edited.stroke_kept),
            None => (base.surface.clone(), Vec::new(), None, None),
        };
        let segments = [0, 1].map(|along| freeform_places(space.degree[along], space.spans[along]).len() - 1);
        Ok(Plan {
            report: FreeformFace {
                face,
                direction: self.edges[0].edge,
                base: Arc::new(base.surface),
                base_deviation: base.deviation,
                bound: base.bound,
                surface: Arc::new(surface),
                edges,
                entries,
                layer,
                stroke_kept,
                off,
                own: NetSpace::of(self.surface),
                before: FaceBefore {
                    surface: self.surface.clone(),
                    map: self.square.map(),
                },
            },
            lanes: self.lanes.clone(),
            segments,
        })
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

/// The default condition of an Edge of a rebuilt Face and the one `spec` asks for, by default the first (see the
/// module).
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

/// Gives the nets on both sides of the cut `cut` the same smooth tangent planes along it
/// ([`FreeformInput::smooth_planes`]), so that they are tangent to each other: those of the Face before the cut, turned
/// at the ends into those of its sides. The sides jump there, and the tangent plane of the Face is not that of its sides
/// in their Vertices: a net tangent to it would miss them. The angles are the means of those both nets ask for, which
/// are the same but for the tolerances of the Vertices.
fn smooth_along_cut(charts: &mut [Chart<'_>], cut: EdgeId) {
    let places: Vec<(usize, usize, usize)> = charts
        .iter()
        .enumerate()
        .filter_map(|(k, chart)| chart.place_of(cut).map(|(side, piece)| (k, side, piece)))
        .collect();
    let mut ends: Vec<[CornerTurn; 2]> = Vec::new();
    for &(k, side, piece) in &places {
        let input = charts[k]
            .input(CORNER_SPACE, Points::Surface)
            .expect("a cut lies on a side");
        let [Some(start), Some(end)] = input.corner_turns(side, piece) else {
            return;
        };
        let mut turns = [start, end];
        turns.sort_by_key(|turn| total_order_key(turn.parameter));
        ends.push(turns);
    }
    let Some(first) = ends.first() else {
        return;
    };
    let turns = [0, 1].map(|k| CornerTurn {
        parameter: first[k].parameter,
        angle: ends.iter().map(|turns| turns[k].angle).sum::<f64>() / ends.len() as f64,
    });
    let (k, side, piece) = places[0];
    let input = charts[k].input(CORNER_SPACE, Points::Surface);
    let planes = input.expect("a cut lies on a side").smooth_planes(side, piece, turns);
    let Some(planes) = planes.map(Arc::new) else {
        return;
    };
    for (k, side, piece) in places {
        if let Square::Sides { pieces, .. } = &mut charts[k].square {
            let held = pieces[side][piece]
                .as_mut()
                .expect("a cut lies between two rebuilt Faces");
            held.planes = Some(Arc::clone(&planes));
        }
    }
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
        whole: edge.id(),
        default,
        used,
        target: brought.map(|target| target.edge),
        follows: used.is_none() || brought.is_some_and(|target| target.part.is_some()),
        left: None,
        side: None,
        joint: None,
        missed: Vec::new(),
        corner: None,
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
            planes: None,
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
        planes: None,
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

/// The pieces of a side given by its Lanes.
fn pieces_of(world: &World, side: &[LaneId]) -> Vec<SidePiece> {
    side.iter().map(|&lane| world.lane(lane).side_piece()).collect()
}

/// The Lanes of `face` along the four sides of its net, the first side the one its first direction runs along (see the
/// module). Picked corners say themselves where a side ends, also where it has a kink.
///
/// # Errors
/// [`FreeformError::NoChart`] or [`FreeformError::CornersNotOnFace`] for a Face without four sides,
/// [`FreeformError::DirectionNotOnFace`] and [`FreeformError::DirectionAmbiguous`] where the first is not decided.
fn net_sides(world: &World, face: FaceId, spec: &FreeformSpec) -> Result<[Vec<LaneId>; SQUARE_SIDES], FreeformError> {
    let f = world.face(face);
    let sides = match spec.corners {
        Some(corners) => <[Vec<LaneId>; SQUARE_SIDES]>::try_from(f.side_lanes_at(corners))
            .map_err(|_| FreeformError::CornersNotOnFace { face }),
        None => <[Vec<LaneId>; SQUARE_SIDES]>::try_from(f.side_lanes())
            .ok()
            .filter(|sides| sides.iter().all(|side| runs_smoothly(world, side)))
            .ok_or_else(|| without_sides(world, face)),
    };
    let mut sides = sides?;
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

/// The chart with the four chains of Lanes as the sides of the square.
fn sides_chart<'a>(
    world: &'a World,
    face: FaceId,
    spec: &FreeformSpec,
    rebuilt: &BTreeSet<FaceId>,
) -> Result<Chart<'a>, FreeformError> {
    let f = world.face(face);
    let side_lanes = net_sides(world, face, spec)?;
    let sides = side_lanes.each_ref().map(|side| pieces_of(world, side));
    let surface = f.surface();
    let map = SidesMap::new(surface, sides).map_err(|error| chart_error(face, error))?;
    // The conditions, piece by piece, and the box of the Faces involved.
    let mut bounds = f.space_box();
    let (mut edges, mut lanes) = (Vec::new(), Vec::new());
    let mut pieces: [Vec<Option<FreeformPiece<'_>>>; SQUARE_SIDES] = Default::default();
    let mut owners: [Vec<Option<EdgeId>>; SQUARE_SIDES] = Default::default();
    for (side, side_pieces) in pieces.iter_mut().enumerate() {
        for (piece, &id) in side_lanes[side].iter().enumerate() {
            let lane = world.lane(id);
            let boundary = boundary_piece(world, lane, spec, rebuilt, &mut bounds)?;
            owners[side].push(Some(boundary.condition.edge));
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
                beside: None,
            });
        }
    }
    Ok(Chart {
        face,
        surface,
        square: Square::Sides {
            map: Arc::new(map),
            pieces,
            edges: owners,
            lever: bounds.diagonal(),
        },
        edges,
        lanes,
        softness: spec.softness,
        lattice: OnceCell::new(),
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
            beside: None,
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
                    edges[i].side = Some(side);
                }
            }
        }
        Square::Sides {
            edges: positions.map(|row| {
                row.into_iter()
                    .map(|index| index.map(|i: usize| edges[i].edge))
                    .collect()
            }),
            map: Arc::new(map),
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
        softness: spec.softness,
        lattice: OnceCell::new(),
    })
}

/// The Face of a plan given its new Surface and its Lanes their curves on it.
fn lay(world: &mut World, plan: &Plan) {
    let face = plan.report.face;
    let surface = Surface::Nurbs(Arc::clone(&plan.report.surface));
    world.face_mut(face).set_surface(surface);
    world.face_mut(face).set_facing(Facing::Outward);
    for planned in &plan.lanes {
        world.lane_mut(planned.lane).set_pcurve(planned.carried.clone());
    }
}

/// The Edges that follow the Face of a plan given the curves of its Lanes ([`lay`]); a seam gets that of one of its two.
fn follow(world: &mut World, plan: &Plan) {
    let surface = Surface::Nurbs(Arc::clone(&plan.report.surface));
    let following = plan.lanes.iter().zip(&plan.report.edges);
    for (planned, _) in following.filter(|(_, condition)| condition.follows) {
        let curve = Curve::Surface(Arc::new(SurfaceCurve::new(surface.clone(), planned.carried.clone())));
        let edge = world.lane(planned.lane).edge().id();
        let mut edge = world.edge_mut(edge);
        edge.set_curve(curve);
        edge.set_tol(0.0);
    }
}

/// Takes the Faces of the plans that come off their Bodies off them ([`unknit`]), each as a sheet of its own, and notes
/// what the Lanes of the plans came apart from.
///
/// # Returns
/// The sheets.
fn take_off(world: &mut World, plans: &mut [Plan]) -> Vec<BodyId> {
    let off: BTreeSet<FaceId> = plans
        .iter()
        .filter(|plan| plan.report.off.is_some())
        .map(|plan| plan.report.face)
        .collect();
    for planned in plans.iter_mut().flat_map(|plan| &mut plan.lanes) {
        let lane = world.lane(planned.lane);
        let parts = |partner: &LaneRef<'_>| {
            let faces = [lane.face().id(), partner.face().id()];
            faces[0] != faces[1] && faces.iter().any(|face| off.contains(face))
        };
        planned.beside = lane.partner().filter(parts).map(|partner| partner.id());
    }
    unknit(world, &off.into_iter().collect::<Vec<_>>(), false, Name::clone)
}

/// Moves the Vertices of the rebuilt Faces where only Edges meet that follow them onto the new Surfaces, and returns
/// those whose tolerance has to cover ends of Edges: the others, and every one at a seam, where two sides of a net meet.
fn move_free_vertices(world: &mut World, plans: &[Plan]) -> BTreeSet<VertexId> {
    let free: BTreeSet<EdgeId> = plans
        .iter()
        .flat_map(|plan| plan.lanes.iter().zip(&plan.report.edges))
        .filter(|(_, condition)| condition.follows)
        .map(|(planned, _)| world.lane(planned.lane).edge().id())
        .collect();
    let mut moved: BTreeMap<VertexId, Vec3> = BTreeMap::new();
    let mut held: BTreeSet<VertexId> = BTreeSet::new();
    for plan in plans {
        for planned in &plan.lanes {
            let lane = world.lane(planned.lane);
            let Some(vertex) = lane.start_vertex() else {
                continue;
            };
            let is_free = vertex.edges().all(|edge| free.contains(&edge.id()));
            if is_free {
                // The Lane runs on the new Surface already: its start is the corner of the Vertex in the square.
                let st = lane.start_uv();
                moved.insert(vertex.id(), plan.report.surface.eval(st.x, st.y));
            }
            let is_at_seam = |edge: EdgeRef<'_>| edge.lanes().any(|lane| across(lane) == Across::Itself);
            if !is_free || vertex.edges().any(is_at_seam) {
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
pub(crate) fn farthest_off(gaps: impl IntoIterator<Item = (EdgeId, f64)>) -> Option<(EdgeId, f64)> {
    gaps.into_iter()
        .max_by_key(|&(edge, gap)| (total_order_key(gap), Reverse(edge)))
}

/// Why nets are not accepted.
///
/// Invariant: `error` is the fault of one of `edges`, or `edges` is empty. Established by [`take_gaps`] and
/// [`accept_continuity`], which look at the Edges, and by the conversion from every other failure.
#[derive(Clone, Debug)]
struct Refusal {
    /// The failure to tell: of several Edges at fault that of the worst.
    error: FreeformError,
    /// Every held Edge at fault with its own failure, which more spans may cure; empty where the failure is none of an
    /// Edge.
    edges: BTreeMap<EdgeId, FreeformError>,
    /// Per Edge too far off the rebuilt Faces that leave it; empty for every other fault.
    leaving: BTreeMap<EdgeId, BTreeSet<FaceId>>,
}

impl From<FreeformError> for Refusal {
    fn from(error: FreeformError) -> Self {
        Refusal {
            error,
            edges: BTreeMap::new(),
            leaving: BTreeMap::new(),
        }
    }
}

/// The Faces of the plans applied to the World whose own trim lies too far from the held Edge `edge`; all that have the
/// Edge where only a Vertex tells that it is off.
fn faces_leaving(world: &World, plans: &[Plan], edge: EdgeId) -> BTreeSet<FaceId> {
    let at_edge = plans.iter().flat_map(|plan| {
        let lanes = plan.lanes.iter().zip(&plan.report.edges);
        lanes
            .filter(|(_, condition)| condition.edge == edge && !condition.follows)
            .map(|(planned, _)| world.lane(planned.lane))
    });
    let at_edge: Vec<LaneRef<'_>> = at_edge.collect();
    let of = |lanes: &mut dyn Iterator<Item = &LaneRef<'_>>| lanes.map(|lane| lane.face().id()).collect();
    let is_leaving = |lane: &&LaneRef<'_>| gap_on(lane.edge(), lane.pcurve(), lane.face().surface()).is_too_far();
    let leaving: BTreeSet<FaceId> = of(&mut at_edge.iter().filter(is_leaving));
    match leaving.is_empty() {
        true => of(&mut at_edge.iter()),
        false => leaving,
    }
}

/// The refusal of a result with the held Edges `off`, each with a gap, in any order and with repetitions; none where
/// there are none. An Edge given twice counts with the gap that is the larger multiple of what it may be, and of all
/// Edges the one with the largest multiple is the worst.
fn too_far_off(world: &World, plans: &[Plan], off: impl IntoIterator<Item = (EdgeId, Gap)>) -> Option<Refusal> {
    let mut faults: BTreeMap<EdgeId, Gap> = BTreeMap::new();
    for (edge, gap) in off {
        let known = faults.entry(edge).or_insert(gap);
        *known = known.worse(gap);
    }
    let fault = |(edge, gap): (EdgeId, Gap)| FreeformError::EdgeOff {
        edge,
        gap: gap.size,
        most: gap.most,
    };
    let worst = worst_gap(faults.iter().map(|(&edge, &gap)| (edge, gap)))?;
    Some(Refusal {
        error: fault(worst),
        leaving: faults
            .keys()
            .map(|&edge| (edge, faces_leaving(world, plans, edge)))
            .collect(),
        edges: faults
            .into_iter()
            .map(|(edge, gap)| (edge, fault((edge, gap))))
            .collect(),
    })
}

/// Takes the gaps of the held Edges that stay where they are, of the seams, which stay closed also where they go with
/// their Face, and of the Vertices `held` at them as their tolerances, where every Edge bears them (see the module),
/// itself or in a Vertex at its end. Such an Edge may bound other Faces only and end in a Vertex of a rebuilt one.
///
/// Otherwise every Edge with a gap that is too large is at fault ([`too_far_off`]); a Vertex counts for the Edge with
/// the largest gap among the held ones at it.
fn take_gaps(world: &mut World, plans: &[Plan], held: &BTreeSet<VertexId>) -> Result<(), Refusal> {
    let edges: BTreeMap<EdgeId, f64> = plans
        .iter()
        .flat_map(|plan| plan.lanes.iter().zip(&plan.report.edges))
        .filter(|(planned, edge)| !edge.follows || across(world.lane(planned.lane)) == Across::Itself)
        .map(|(_, edge)| (edge.edge, world.edge(edge.edge).deviation()))
        .collect();
    // Per Vertex its gap and the Edge it counts for.
    let vertices: BTreeMap<VertexId, (f64, Option<EdgeId>)> = held
        .iter()
        .map(|&vertex| {
            let around = world.vertex(vertex).edges().map(|edge| edge.id());
            let farthest = farthest_off(around.filter_map(|edge| edges.get(&edge).map(|&own| (edge, own))));
            (
                vertex,
                (world.vertex(vertex).deviation(), farthest.map(|(edge, _)| edge)),
            )
        })
        .collect();
    let around = vertices.keys().flat_map(|&vertex| world.vertex(vertex).edges());
    let touched: BTreeSet<EdgeId> = around.map(|edge| edge.id()).chain(edges.keys().copied()).collect();
    let off = touched.into_iter().flat_map(|edge| {
        let most = world.edge(edge).largest_tolerance_borne();
        let own = edges.get(&edge).map(|&size| (edge, size));
        let ends = world.edge(edge).vertices().filter_map(|vertex| {
            let &(size, at_fault) = vertices.get(&vertex.id())?;
            Some((at_fault?, size))
        });
        own.into_iter()
            .chain(ends)
            .map(move |(at_fault, size)| (at_fault, Gap { size, most }))
    });
    if let Some(refusal) = too_far_off(world, plans, off.filter(|(_, gap)| gap.is_too_far())) {
        return Err(refusal);
    }
    for (edge, gap) in edges {
        world.edge_mut(edge).set_tol(gap);
    }
    for (vertex, (gap, _)) in vertices {
        world.vertex_mut(vertex).raise_tol(gap);
    }
    Ok(())
}

/// Of the orders `missed` of Edges the one to name or to cure first: of the lowest order the one missed by the most, of
/// equal ones that of the Edge with the lowest ID.
fn worst_missed(missed: impl IntoIterator<Item = (EdgeId, MissedOrder)>) -> Option<(EdgeId, MissedOrder)> {
    missed
        .into_iter()
        .min_by_key(|(edge, missed)| (missed.order, Reverse(total_order_key(missed.value)), *edge))
}

/// The parts of a shared Edge at whose ends its Faces are compared, `segments` at least: the places at which the smooth
/// flag is decided are among them.
fn joint_segments(segments: usize) -> usize {
    segments.next_multiple_of(CONVEXITY_SAMPLES - 1)
}

/// Stores whether the Edge `edge`, held to `order` between two Faces, is smooth by the tangency rule of the kernel, and
/// gives the orders up to `order` it misses by the kernel's rule, measured in `segments` parts at least.
///
/// The rule holds the angle between the Faces times their size against the tolerance of the Edge, and that tolerance
/// has one of two reasons:
/// - **the gap**, how far the Edge lies from its Faces, which it has from [`take_gaps`];
/// - **the turn**, angle times size, how far the Faces part by their angle: for an Edge held to G1 or more whose gap is
///   less, where the Edge bears it (see the module) and is smooth with it. It is an upper bound of the gap.
///
/// An Edge that is not smooth keeps the tolerance of its gap.
fn settle_tangency(world: &mut World, edge: EdgeId, order: Continuity, segments: usize) -> Vec<MissedOrder> {
    let segments = joint_segments(segments);
    let of_gap = world.edge(edge).tolerance();
    let mut missed = world.edge(edge).missed_continuity(order, segments);
    let turn = missed.iter().find(|missed| missed.order == Continuity::G1);
    // The resolution covers the rounding between the two measurements of the angle.
    let of_turn = turn
        .map(|turn| turn.gap + LINEAR_RESOLUTION)
        .filter(|&tol| !exceeds_local_tolerance(tol));
    if let Some(tol) = of_turn {
        world.edge_mut(edge).set_tol(tol);
    }
    world.edge_mut(edge).set_smooth(false);
    let bears = world.edge(edge).below_minimum_size().is_none();
    let smooth = bears && world.edge(edge).joins_smoothly_along(CONVEXITY_SAMPLES);
    world.edge_mut(edge).set_smooth(smooth);
    match of_turn {
        Some(tol) if smooth => missed.retain(|missed| missed.is_missed_with(tol)),
        Some(_) => world.edge_mut(edge).set_tol(of_gap),
        None => {}
    }
    missed
}

/// The smooth flags of the held Edges that two Faces share, by the tangency rule, the orders each misses into the
/// reports of its Faces, and the acceptance of their continuity within [`JOINT_LIMITS`] (see the module) where `sharp`
/// is given: the Edges of it may miss their tangency by more; without it none is refused. Of several Edges beyond the
/// limits the one [`worst_missed`] is named.
fn accept_continuity(world: &mut World, plans: &mut [Plan], sharp: Option<&BTreeSet<EdgeId>>) -> Result<(), Refusal> {
    let mut found: BTreeMap<EdgeId, Vec<MissedOrder>> = BTreeMap::new();
    for plan in plans.iter() {
        for (planned, condition) in plan.lanes.iter().zip(&plan.report.edges) {
            let (Some(order), edge) = (condition.used, condition.edge) else {
                continue;
            };
            // An Edge along which the Face came off is the one its neighbour kept, with one Lane.
            if found.contains_key(&edge) || world.edge(edge).lanes().count() < 2 {
                continue;
            }
            let missed = settle_tangency(world, edge, order, plan.segments[planned.axis]);
            found.insert(edge, missed);
        }
    }
    for condition in plans.iter_mut().flat_map(|plan| &mut plan.report.edges) {
        condition.missed = found.get(&condition.edge).cloned().unwrap_or_default();
    }
    let Some(sharp) = sharp else {
        return Ok(());
    };
    let beyond = |(&edge, missed): (&EdgeId, &Vec<MissedOrder>)| {
        let may_miss = |order: Continuity| order == Continuity::G1 && sharp.contains(&edge);
        let refused = missed
            .iter()
            .filter(|missed| !may_miss(missed.order) && !missed.is_within(&JOINT_LIMITS));
        worst_missed(refused.map(|&missed| (edge, missed)))
    };
    let beyond: Vec<(EdgeId, MissedOrder)> = found.iter().filter_map(beyond).collect();
    let fault = |(edge, MissedOrder { order, value, .. })| FreeformError::ContinuityMissed {
        edge,
        order,
        measured: value,
    };
    match worst_missed(beyond.iter().copied()) {
        Some(worst) => Err(Refusal {
            error: fault(worst),
            edges: beyond.into_iter().map(|missed| (missed.0, fault(missed))).collect(),
            leaving: BTreeMap::new(),
        }),
        None => Ok(()),
    }
}

/// Applies the plans to the World, the Faces that come off taken off their Bodies first, and accepts what the held Edges
/// show: their gaps, and their continuity, which goes into the reports of the plans and is judged as
/// [`accept_continuity`] says of `sharp`.
///
/// # Returns
/// The sheets of the Faces that came off.
fn accept(world: &mut World, plans: &mut [Plan], sharp: Option<&BTreeSet<EdgeId>>) -> Result<Vec<BodyId>, Refusal> {
    let sheets = take_off(world, plans);
    for plan in plans.iter() {
        lay(world, plan);
        follow(world, plan);
    }
    let held = move_free_vertices(world, plans);
    take_gaps(world, plans, &held)?;
    accept_continuity(world, plans, sharp)?;
    Ok(sheets)
}

/// Measures how far the Faces at the shared held Edges, at those along which they came apart and at the targets are from
/// continuing each other, into the reports of the plans applied to the World. What is missed at the last two is known
/// only by that and goes into the reports with it, as does how far an open Edge that was to stay went from its curve in
/// `before`, the World before the rebuild.
fn measure_joints(before: &World, world: &World, plans: &mut [Plan]) {
    let position = |gap: f64| MissedOrder {
        order: Continuity::G0,
        mismatch: gap,
        gap,
        value: gap,
    };
    let mut shared: BTreeMap<EdgeId, Option<JointMismatch>> = BTreeMap::new();
    for plan in plans {
        for (planned, condition) in plan.lanes.iter().zip(&mut plan.report.edges) {
            let Some(order) = condition.used else {
                continue;
            };
            let lane = world.lane(planned.lane);
            let segments = plan.segments[planned.axis];
            let Some(other) = planned.target.or(planned.beside) else {
                if condition.follows {
                    let gap = gap_on(before.edge(condition.edge), lane.pcurve(), lane.face().surface());
                    condition.missed = gap.is_too_far().then(|| position(gap.size)).into_iter().collect();
                } else {
                    let measured = || lane.edge().joint_mismatch(joint_segments(segments));
                    condition.joint = *shared.entry(condition.edge).or_insert_with(measured);
                }
                continue;
            };
            let joint = lane.joint_mismatch_to(world.lane(other), segments);
            let gap = match planned.target {
                // No Edge has the gap to another Body as its tolerance.
                Some(_) => Gap {
                    size: joint.gap,
                    most: MAX_LOCAL_TOL,
                },
                // What the Edge would have to bear were the two still joined there.
                None => {
                    let edge = before.edge(condition.edge);
                    let between = Gap {
                        size: joint.gap,
                        most: edge.largest_tolerance_borne(),
                    };
                    let sides = [lane, world.lane(other)];
                    let of_sides = sides.map(|side| gap_on(edge, side.pcurve(), side.face().surface()));
                    of_sides.into_iter().fold(between, Gap::worse)
                }
            };
            condition.missed = match gap.is_too_far() {
                true => vec![position(gap.size)],
                false => joint.missed(order, lane.edge().tolerance()),
            };
            condition.joint = Some(joint);
        }
    }
}

/// The Edges that no net of `charts` makes smooth by the kernel's rule, because its held sides contradict the tangency
/// at a corner, each with the angle there: those by which the angle parts the two Faces farther than the largest
/// tolerance of an Edge, over the lever of that rule
/// ([`AnalysisEdgeRef::missed_continuity`](pm_analysis::AnalysisEdgeRef::missed_continuity)).
///
/// The Edges `cuts` are none of them: the planes along a cut are turned into those of the sides at its ends.
fn contradicted(world: &World, charts: &[Chart<'_>], cuts: &BTreeSet<EdgeId>) -> BTreeMap<EdgeId, f64> {
    let is_beyond = |&(edge, angle): &(EdgeId, f64)| {
        let faces = world.edge(edge).lanes().map(|lane| lane.face().space_box());
        let lever = faces.reduce(|a, b| a.union(&b)).map_or(0.0, |bounds| bounds.diagonal());
        !agrees_to_order_within(1, angle, lever, MAX_LOCAL_TOL)
    };
    charts
        .iter()
        .flat_map(Chart::corner_mismatches)
        .filter(|(edge, _)| !cuts.contains(edge))
        .filter(is_beyond)
        .collect()
}

/// The search for the nets of several Faces that lie within a tolerance, are ordered and are accepted together.
struct JointSearch<'a> {
    world: &'a World,
    task: &'a Task,
    charts: &'a [Chart<'a>],
    degree: [usize; 2],
    tolerance: f64,
    points: Points,
    /// What no count holds.
    released: Released,
    /// The outcome of every try by the spans of the nets it began with, and by those it settled at.
    ///
    /// Invariant: the searches of all tries differ in nothing but their spans, and every try is accepted with the sharp
    /// cuts of now, so the spans decide the outcome. Established by [`JointSearch::attempt`], whose searches all come
    /// from one start, by [`JointSearch::accepted`], which forgets the tries with every new start, and by
    /// [`JointSearch::held`], which forgets them with every cut that becomes sharp.
    tried: BTreeMap<Vec<[usize; 2]>, Tried>,
    /// The cuts of the task that no count makes smooth.
    sharp: BTreeSet<EdgeId>,
}

/// Where a joint search stands after a try: the counts it settled at, and the plans accepted there or why they are
/// refused.
type Tried = (Vec<NetSearch>, Result<Vec<Plan>, Refusal>);

/// An accepted try: the counts and the plans.
type Accepted = (Vec<NetSearch>, Vec<Plan>);

/// Directions of nets whose spans grow together, each as (chart, direction).
type Group = Vec<(usize, usize)>;

/// The control points of the nets at the counts of `searches`.
fn net_points(searches: &[NetSearch]) -> usize {
    searches
        .iter()
        .map(|search| search.space().counts().iter().product::<usize>())
        .sum()
}

/// The held Edges of accepted plans that miss the tangency they are held to by the kernel's rule, except those of
/// `corners`, which no net makes smooth.
fn kinks(plans: &[Plan], corners: &BTreeMap<EdgeId, f64>) -> BTreeSet<EdgeId> {
    let edges = plans.iter().flat_map(|plan| &plan.report.edges);
    let is_kink = |condition: &&FreeformEdge| condition.missed.iter().any(|missed| missed.order == Continuity::G1);
    edges
        .filter(is_kink)
        .map(|condition| condition.edge)
        .filter(|edge| !corners.contains_key(edge))
        .collect()
}

/// The spans of the nets at the counts of `searches`.
fn net_spans(searches: &[NetSearch]) -> Vec<[usize; 2]> {
    searches.iter().map(|search| search.space().spans).collect()
}

impl JointSearch<'_> {
    /// Settles every net from the counts of `searches` on and accepts them together in a copy of the World.
    ///
    /// # Cost
    /// Per net the fits of its search and the measurement of its Edges; nothing for spans tried before.
    fn attempt(&mut self, mut searches: Vec<NetSearch>) -> Tried {
        let begun = net_spans(&searches);
        if let Some(tried) = self.tried.get(&begun) {
            return tried.clone();
        }
        let plans = self
            .charts
            .iter()
            .zip(&mut searches)
            .map(|(chart, search)| {
                let base = chart.settled(search, self.points)?;
                chart.plan(self.world, None, search.space(), base, &self.released)
            })
            .collect::<Result<Vec<_>, FreeformError>>()
            .map_err(Refusal::from);
        let result = plans.and_then(|mut plans| {
            accept(&mut self.world.clone(), &mut plans, Some(&self.sharp))?;
            Ok(plans)
        });
        self.tried
            .insert(net_spans(&searches), (searches.clone(), result.clone()));
        self.tried.insert(begun, (searches.clone(), result.clone()));
        (searches, result)
    }

    /// The directions of the nets whose spans run along the held Edge `edge` (`turn` 0), or across it (`turn` 1).
    fn directions(&self, edge: EdgeId, turn: usize) -> Group {
        let holds = |(k, chart): (usize, &Chart<'_>)| {
            let along = chart.direction_along(edge)?;
            Some((k, if turn == 0 { along } else { 1 - along }))
        };
        self.charts.iter().enumerate().filter_map(holds).collect()
    }

    /// The directions whose spans decide the continuity at `edge`, as groups that grow together: those along it, whose
    /// rows follow the Edge, and those across it, because the rows of the neighbouring sides end at its corners.
    fn deciding_continuity(&self, edge: EdgeId) -> [Group; 2] {
        [self.directions(edge, 0), self.directions(edge, 1)]
    }

    /// A try from `searches` on that `passes` lets through, with nets of at most `most_points` control points in all
    /// (none: any number) and more spans in the directions `groups`: where a group that grows alone passes, that with
    /// the fewest control points; otherwise all grow together, and then each goes back as far as `passes` allows. None
    /// where no count tried passes.
    ///
    /// Where the number of control points is bounded, the most spans within it are tried first: directions that do not
    /// pass with them are not followed.
    ///
    /// # Errors
    /// The first error of `passes`.
    ///
    /// # Cost
    /// About eight tries per group ([`passing_count`]), one where it is bounded and does not pass; and about as many
    /// again for all together and for each group that goes back.
    fn grown(
        &mut self,
        searches: &[NetSearch],
        groups: &[Group],
        most_points: Option<usize>,
        mut passes: impl FnMut(Tried) -> Result<Option<Tried>, FreeformError>,
    ) -> Result<Option<Tried>, FreeformError> {
        let raised = |groups: &[Group], levels: &[usize]| {
            let mut raised = searches.to_vec();
            for (group, &level) in groups.iter().zip(levels) {
                for &(k, d) in group {
                    let limit = most_spans(raised[k].space().degree[d]);
                    raised[k].raise(d, level.min(limit));
                }
            }
            raised
        };
        let holds = |searches: &[NetSearch], most: Option<usize>| most.is_none_or(|most| net_points(searches) <= most);
        let mut tried = |groups: &[Group], levels: &[usize], most_points: Option<usize>| {
            let passed = passes(self.attempt(raised(groups, levels)))?;
            Ok(passed.filter(|(searches, _)| holds(searches, most_points)))
        };
        let start: Vec<usize> = groups
            .iter()
            .map(|group| group.iter().map(|&(k, d)| searches[k].space().spans[d]).min())
            .map(|fewest| fewest.expect("a held Edge runs along a side of a net"))
            .collect();
        let limits = |groups: &[Group]| {
            let degrees = groups.iter().flatten().map(|&(k, d)| searches[k].space().degree[d]);
            degrees
                .map(most_spans)
                .max()
                .expect("a held Edge runs along a side of a net")
        };
        // The first level of `groups` above the lowest of their counts `start` that passes, no count below its start.
        let mut first = |groups: &[Group], start: &[usize], most_points: Option<usize>| {
            let at_least = |spans: usize| start.iter().map(|&count| count.max(spans)).collect::<Vec<_>>();
            let fewest = start.iter().min().expect("at least one group grows") + 1;
            let mut counts = (fewest..=limits(groups)).rev();
            let is_allowed = |&spans: &usize| holds(&raised(groups, &at_least(spans)), most_points);
            let Some(most) = counts.find(is_allowed) else {
                return Ok(None);
            };
            let mut attempt = |spans| {
                let levels = at_least(spans);
                Ok(tried(groups, &levels, most_points)?.map(|found| (levels, found)))
            };
            if most_points.is_some() && attempt(most)?.is_none() {
                return Ok(None);
            }
            passing_count(fewest, most, |spans| 2 * spans, attempt)
        };
        let mut best: Option<Tried> = None;
        for (group, &start) in groups.iter().zip(&start) {
            let fewer = best.as_ref().map(|(found, _)| net_points(found) - 1).or(most_points);
            best = first(std::slice::from_ref(group), &[start], fewer)?.map_or(best, |(_, found)| Some(found));
        }
        if best.is_some() || groups.len() < 2 {
            return Ok(best);
        }
        let Some((mut levels, mut found)) = first(groups, &start, most_points)? else {
            return Ok(None);
        };
        for group in 0..groups.len() {
            let alone = passing_count(
                start[group],
                levels[group],
                |spans| 2 * spans,
                |spans| {
                    let mut lowered = levels.clone();
                    lowered[group] = spans;
                    Ok(tried(groups, &lowered, most_points)?.map(|found| (spans, found)))
                },
            )?;
            (levels[group], found) = alone.expect("the counts found together pass again");
        }
        Ok(Some(found))
    }

    /// The first try after `searches`, which left `edge` with `fault`, in which that Edge no longer has it: one too far
    /// off is near enough, whatever its continuity; one that missed its continuity meets it. Other Edges may be at
    /// fault then, which is told of them, but not too far off where a continuity is cured: nothing is measured of it
    /// before every Edge is near enough.
    ///
    /// # Errors
    /// The fault of `edge` at the most spans tried where none cures it, alone and with the Faces that leave the Edge
    /// there, and every failure that says nothing of a count.
    fn cured(&mut self, searches: &[NetSearch], refusal: &Refusal, edge: EdgeId) -> Result<Tried, Refusal> {
        let is_gap = |fault: &FreeformError| matches!(fault, FreeformError::EdgeOff { .. });
        let fault = refusal.error;
        let is_far = is_gap(&fault);
        let along = self.directions(edge, 0);
        let of_edge = |error: FreeformError, faces: BTreeSet<FaceId>| Refusal {
            error,
            edges: BTreeMap::from([(edge, error)]),
            leaving: BTreeMap::from([(edge, faces)]),
        };
        // Where no count meets the sides by themselves, more spans do not bring the Edge nearer.
        let unmet = along.iter().filter(|&&(k, d)| !searches[k].sides_met(d));
        let unmet: BTreeSet<FaceId> = unmet.map(|&(k, _)| self.charts[k].face).collect();
        if is_far && !unmet.is_empty() {
            return Err(of_edge(fault, unmet));
        }
        let groups = if is_far {
            vec![along]
        } else {
            self.deciding_continuity(edge).to_vec()
        };
        let leaving = |refusal: &Refusal| refusal.leaving.get(&edge).cloned().unwrap_or_default();
        let mut last = of_edge(fault, leaving(refusal));
        let found = self.grown(searches, &groups, None, |(searches, result)| {
            let refusal = match result {
                Ok(accepted) => return Ok(Some((searches, Ok(accepted)))),
                Err(refusal) => refusal,
            };
            if let Some(own) = refusal.edges.get(&edge)
                && (!is_far || is_gap(own))
            {
                last = of_edge(*own, leaving(&refusal));
                return Ok(None);
            }
            match &refusal.error {
                FreeformError::ContinuityMissed { .. } => Ok(Some((searches, Err(refusal)))),
                FreeformError::EdgeOff { .. } => Ok(is_far.then_some((searches, Err(refusal)))),
                // The nets of other counts may lie within the tolerance and be ordered.
                FreeformError::Folds { .. }
                | FreeformError::ToleranceNotReached { .. }
                | FreeformError::NetNotOrdered { .. }
                | FreeformError::SidesNotOrdered { .. } => Ok(None),
                _ => Err(refusal.error),
            }
        })?;
        found.ok_or(last)
    }

    /// The first accepted try from the counts on that the Faces alone need. What no count holds is released, and the
    /// search begins anew, so that what was tried for its sake leaves no trace in the nets.
    ///
    /// # Errors
    /// What neither more spans nor a release cures: a missed continuity at the most spans tried, or the fault of a net.
    ///
    /// # Cost
    /// That of the tries, once per release.
    fn accepted(&mut self) -> Result<Accepted, Refusal> {
        loop {
            self.tried.clear();
            self.sharp.clear();
            let searches = self
                .charts
                .iter()
                .map(|chart| chart.search(self.degree, self.tolerance, self.points, &self.released))
                .collect::<Result<Vec<_>, _>>()?;
            let refusal = match self.held(searches) {
                Ok(accepted) => return Ok(accepted),
                Err(refusal) => refusal,
            };
            if !self.release(&refusal) {
                return Err(refusal);
            }
        }
    }

    /// The first accepted try from the counts of `searches` on. The counts never fall from one Edge at fault to the
    /// next, so the search ends. A cut that no count brings within the limits becomes a sharp Edge at the counts from
    /// which it was tried.
    ///
    /// # Errors
    /// What more spans do not cure: the fault of an Edge at the most spans tried, or that of a net.
    fn held(&mut self, searches: Vec<NetSearch>) -> Result<Accepted, Refusal> {
        let (mut searches, mut result) = self.attempt(searches);
        loop {
            let refusal = match result {
                Ok(plans) => return Ok((searches, plans)),
                Err(refusal) => refusal,
            };
            let (FreeformError::EdgeOff { edge, .. } | FreeformError::ContinuityMissed { edge, .. }) = refusal.error
            else {
                return Err(refusal);
            };
            (searches, result) = match self.cured(&searches, &refusal, edge) {
                Err(Refusal {
                    error: FreeformError::ContinuityMissed { edge: missed, .. },
                    ..
                }) if missed == edge && self.task.cuts.contains(&edge) => {
                    self.sharp.insert(edge);
                    self.tried.clear();
                    self.attempt(searches)
                }
                tried => tried?,
            };
        }
    }

    /// Releases what `refusal` says no count holds: at an Edge too far off the Faces that leave it, or the Edge itself
    /// where it is open; where the rows are ordered only with too few spans for the held sides, the Face, or its open
    /// Edges where it has no other. A piece of a cut Face holds all of them. False where that releases nothing new.
    fn release(&mut self, refusal: &Refusal) -> bool {
        let before = self.released.clone();
        let whole = |chart: &&Chart<'_>| !self.task.pieces.contains_key(&chart.face);
        for chart in self.charts.iter().filter(whole) {
            let is_asked = |edge: EdgeId| match refusal.error {
                FreeformError::EdgeOff { edge: off, .. } => {
                    edge == off
                        && refusal
                            .leaving
                            .get(&off)
                            .is_some_and(|faces| faces.contains(&chart.face))
                }
                FreeformError::SidesNotOrdered { face } => face == chart.face,
                _ => false,
            };
            let staying = chart.edges.iter().zip(&chart.lanes);
            let asked = staying
                .filter(|(condition, _)| !condition.follows && is_asked(condition.edge))
                .map(|(condition, planned)| (condition.edge, across(self.world.lane(planned.lane))));
            self.released.add(chart.face, asked);
        }
        self.released != before
    }

    /// The accepted try `best`, or one with at most [`SMOOTH_POINTS_PERCENT`] of its control points in which fewer Edges
    /// miss the tangency by the kernel's rule, as few as the tries reach. The Edges of `corners`, which no net makes
    /// smooth, do not count.
    fn smoothed(&mut self, mut best: Accepted, corners: &BTreeMap<EdgeId, f64>) -> Accepted {
        let most_points = net_points(&best.0) * SMOOTH_POINTS_PERCENT / 100;
        loop {
            let left = kinks(&best.1, corners);
            let groups: BTreeSet<Group> = left.iter().flat_map(|&edge| self.deciding_continuity(edge)).collect();
            if groups.is_empty() {
                return best;
            }
            // A net that fails for another reason is no better than the one there is.
            let is_smoother = |(searches, result): Tried| {
                Ok(result
                    .ok()
                    .filter(|plans| kinks(plans, corners).len() < left.len())
                    .map(|plans| (searches, Ok(plans))))
            };
            let groups: Vec<Group> = groups.into_iter().collect();
            match self.grown(&best.0, &groups, Some(most_points), is_smoother) {
                Ok(Some((searches, Ok(plans)))) => best = (searches, plans),
                _ => return best,
            }
        }
    }
}

impl Released {
    /// Releases the Edges `edges` of `face`, which it does not hold, each with what lies across it: at another Face the
    /// whole Face comes off, otherwise the open ones go with the net. A seam stays: nothing comes off there.
    fn add(&mut self, face: FaceId, edges: impl Iterator<Item = (EdgeId, Across)>) {
        let edges: Vec<(EdgeId, Across)> = edges.collect();
        if edges.iter().any(|&(_, across)| across == Across::Other) {
            self.faces.insert(face);
            return;
        }
        let open = edges.into_iter().filter(|&(_, across)| across == Across::Open);
        self.edges.extend(open.map(|(edge, _)| edge));
    }

    /// What the base nets `bases` of `charts` do not hold: the Edges they leave by more than a tolerance may bridge. The
    /// edits do not count: they move no control point that a held Edge binds, so where the base net holds an Edge every
    /// edited one does, and shaping a Face never changes whether it comes off. The pieces of `task` hold all their
    /// Edges.
    fn of(world: &World, task: &Task, charts: &[Chart<'_>], bases: &[FreeformBase]) -> Released {
        let mut released = Released::default();
        let bases = charts.iter().zip(bases);
        for (chart, base) in bases.filter(|(chart, _)| !task.pieces.contains_key(&chart.face)) {
            let missed = chart
                .gaps(world, &base.surface)
                .filter(|(_, _, gap)| gap.is_too_far())
                .map(|(edge, k, _)| (edge, across(world.lane(chart.lanes[k].lane))));
            released.add(chart.face, missed);
        }
        released
    }

    /// What of it is also in `other`.
    fn within(&self, other: &Released) -> Released {
        Released {
            faces: self.faces.intersection(&other.faces).copied().collect(),
            edges: self.edges.intersection(&other.edges).copied().collect(),
        }
    }
}

/// The World after a rebuild, with the plans applied to it, and the sheets of the Faces that came off.
type Made = (World, Vec<Plan>, Vec<BodyId>);

/// The nets of `spaces` on the charts `charts` of `task`, fitted to the Surfaces themselves, with its edits, accepted
/// in a copy of the World and judged as [`accept`] says of `sharp`. What the base nets of whole Faces miss is not held;
/// where `released` is given only as far as it says so. The rest of what the nets miss is refused.
fn made(
    world: &World,
    task: &Task,
    charts: &[Chart<'_>],
    spaces: &[NetSpace],
    sharp: Option<&BTreeSet<EdgeId>>,
    released: Option<&Released>,
) -> Result<Made, Refusal> {
    let fitted = charts.iter().zip(spaces);
    let bases = fitted
        .map(|(chart, &space)| chart.fit(space, Points::Surface))
        .collect::<Result<Vec<_>, _>>()?;
    let missed = Released::of(world, task, charts, &bases);
    let released = match released {
        Some(released) => missed.within(released),
        None => missed,
    };
    let mut plans = charts
        .iter()
        .zip(spaces)
        .zip(bases)
        .map(|((chart, &space), base)| chart.plan(world, task.spec.edits.get(&chart.face), space, base, &released))
        .collect::<Result<Vec<_>, _>>()?;
    let mut work = world.clone();
    let sheets = accept(&mut work, &mut plans, sharp)?;
    Ok((work, plans, sheets))
}

/// The nets of `degree` that the Faces of the plain `task` with the charts `charts` get within `tolerance` (see the
/// module), with their spaces.
fn sought(
    world: &World,
    task: &Task,
    charts: &[Chart<'_>],
    degree: [usize; 2],
    tolerance: f64,
) -> Result<(Vec<NetSpace>, Made), Refusal> {
    let corners = contradicted(world, charts, &task.cuts);
    // More spans do not cure a contradiction at a corner: no search is begun.
    let worst = corners
        .iter()
        .filter(|&(_, &angle)| is_beyond_limit(angle))
        .max_by_key(|&(&edge, &angle)| (total_order_key(angle), Reverse(edge)));
    if let Some((&edge, &angle)) = worst {
        return Err(FreeformError::CornerOffTangent { edge, angle }.into());
    }
    let found = |points: Points| {
        let mut joint = JointSearch {
            world,
            task,
            charts,
            degree,
            tolerance,
            points,
            released: Released::default(),
            tried: BTreeMap::new(),
            sharp: BTreeSet::new(),
        };
        let accepted = joint.accepted()?;
        let (searches, _) = joint.smoothed(accepted, &corners);
        let spaces: Vec<NetSpace> = searches.iter().map(NetSearch::space).collect();
        let made = made(world, task, charts, &spaces, Some(&joint.sharp), Some(&joint.released));
        Ok::<_, Refusal>((spaces, made))
    };
    match found(Points::Lattice)? {
        (spaces, Ok(made)) => Ok((spaces, made)),
        // A net at the bound of an acceptance may pass on the points of the lattice and not on the Surface.
        (_, Err(_)) => {
            let (spaces, made) = found(Points::Surface)?;
            Ok((spaces, made?))
        }
    }
}

/// Whether an angle between two tangent planes is beyond the one [`JOINT_LIMITS`] allow between two Faces.
fn is_beyond_limit(angle: f64) -> bool {
    match compare_with_tolerance(angle, JOINT_LIMITS.angle, ANGULAR_RESOLUTION) {
        Comparison::Greater => true,
        Comparison::Within | Comparison::Less => false,
    }
}

/// True if an Edge at an end of the Edge of `lane` rules out that the Face of the lane continues the one beside it with
/// G2, whatever its Surface: surfaces that meet with G2 bend alike in every direction, and a held Edge lies on the Face
/// with the Curve it has, so its curvature towards the normal is that of the Face in its direction. The curvatures
/// differ where they do both by the kernel's rule and by more than [`JOINT_LIMITS`] let a joint miss. False
/// where the Face beside is rebuilt too (its curvature is not decided) and where the Curve leaves its tangent plane (a
/// sharp Edge, at which G1 is ruled out already).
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
            let missed = MissedOrder::of_curvatures(own.dot(normal), bends, lever);
            missed.is_missed_with(edge.tolerance()) && !missed.is_within(&JOINT_LIMITS)
        })
}

/// `error`, which refuses the rebuild `task`, or the Edge whose order alone is the reason and why, where there is one:
///
/// - an Edge that misses the G2 or G3 it is held to in every net sought because of the Edges at its ends
///   ([`ends_differ`]);
/// - the first Edge of a Face, in the order of its Loop, with which no base net is regular, or none sought is ordered,
///   while one is with every Edge held to G1 at most;
/// - the first one that alone keeps the net from coming near enough, or brings the Face through another one, because of
///   the Edges at its ends.
///
/// # Cost
/// None for another error. For an Edge that misses its order a few evaluations; for a Face without a net the fit of
/// one, or a search, with every Edge at G1 and per Edge held to G2 or more up to the one named; for one through another
/// Face as many rebuilds, and none where the ends of no Edge differ.
fn explained(world: &World, task: &Task, error: FreeformError) -> FreeformError {
    let spec = &task.spec;
    let ends_at_fault = |(lane, order): (LaneRef<'_>, Continuity)| FreeformError::EndsDiffer {
        face: lane.face().id(),
        edge: lane.edge().id(),
        order,
    };
    match error {
        FreeformError::ContinuityMissed { edge, order, .. } if order.order() > Continuity::G1.order() => {
            let lanes = spec.faces.iter().flat_map(|&face| high_orders(world, face, spec));
            lanes
                .filter(|(lane, _)| lane.edge().id() == edge && ends_differ(*lane, spec))
                .map(ends_at_fault)
                .next()
                .unwrap_or(error)
        }
        FreeformError::Folds { face, entry: None }
        | FreeformError::NetNotOrdered { face, .. }
        | FreeformError::SidesNotOrdered { face } => {
            let any = high_orders(world, face, spec);
            match order_at_fault(world, face, task, &any, |tried| has_net(world, face, tried)) {
                Some((lane, order)) if ends_differ(lane, spec) => ends_at_fault((lane, order)),
                Some((lane, order)) => FreeformError::EdgeFolds {
                    face,
                    edge: lane.edge().id(),
                    order,
                },
                None => error,
            }
        }
        FreeformError::ToleranceNotReached { face, .. } => {
            let mut ends = high_orders(world, face, spec);
            ends.retain(|(lane, _)| ends_differ(*lane, spec));
            order_at_fault(world, face, task, &ends, |tried| has_net(world, face, tried)).map_or(error, ends_at_fault)
        }
        FreeformError::Crosses { face, other } => {
            let mut faces = [face, other].into_iter().filter(|face| spec.faces.contains(face));
            let at_fault = faces.find_map(|face| {
                let mut ends = high_orders(world, face, spec);
                ends.retain(|(lane, _)| ends_differ(*lane, spec));
                order_at_fault(world, face, task, &ends, |tried| rebuilt(world, tried).is_ok())
            });
            at_fault.map_or(error, ends_at_fault)
        }
        _ => error,
    }
}

/// The Lanes of `face`, in the order of its Loops, whose Edges are held to G2 or more, with those orders.
fn high_orders<'a>(world: &'a World, face: FaceId, spec: &FreeformSpec) -> Vec<(LaneRef<'a>, Continuity)> {
    let lanes = world.face(face).lanes();
    let held = lanes.filter_map(|lane| Some((lane, conditions(lane.edge(), spec).1?)));
    held.filter(|(_, order)| order.order() > Continuity::G1.order())
        .collect()
}

/// The first of `candidates`, Lanes of `face` held to G2 or more, whose order keeps the rebuild `task` from standing
/// while it stands with every Edge of the Face held to G1 at most: the first whose order does so alone, or where each
/// stands alone the first that does so beside those before it. None where the orders do not decide it.
///
/// # Cost
/// A call of `stands` with every Edge at G1, one per candidate up to the one that fails alone, and where none does up to
/// one more per candidate; none without candidates.
fn order_at_fault<'a>(
    world: &World,
    face: FaceId,
    task: &Task,
    candidates: &[(LaneRef<'a>, Continuity)],
    stands: impl Fn(&Task) -> bool,
) -> Option<(LaneRef<'a>, Continuity)> {
    let mut lowered = task.clone();
    let high = high_orders(world, face, &task.spec).into_iter();
    lowered
        .spec
        .conditions
        .extend(high.map(|(lane, _)| (lane.edge().id(), Some(Continuity::G1))));
    if candidates.is_empty() || !stands(&lowered) {
        return None;
    }
    let fails_alone = |(lane, order): &&(LaneRef<'_>, Continuity)| {
        let mut raised = lowered.clone();
        raised.spec.conditions.insert(lane.edge().id(), Some(*order));
        !stands(&raised)
    };
    let alone = candidates.iter().find(fails_alone);
    let mut together = lowered.clone();
    let fails_beside = |(lane, order): &&(LaneRef<'_>, Continuity)| {
        together.spec.conditions.insert(lane.edge().id(), Some(*order));
        !stands(&together)
    };
    alone.or_else(|| candidates.iter().find(fails_beside)).copied()
}

/// Whether the Face `face` has a base net where `task` rebuilds it: a regular one of the spans given or kept, or an
/// ordered one within the tolerance among those sought. As a search does, it looks at the Face without its joints and
/// edits ([`FreeformSpec::plain`]).
///
/// # Cost
/// The fit of a net or a search.
fn has_net(world: &World, face: FaceId, task: &Task) -> bool {
    let kept = task.spec.kept.get(&face).copied();
    let net = match (task.spec.space, kept) {
        (FreeformSpace::Tolerance { degree, tolerance }, None) => task.plain().chart(world, face).and_then(|chart| {
            let mut search = chart.search(degree, tolerance, Points::Lattice, &Released::default())?;
            chart.settled(&mut search, Points::Lattice)
        }),
        (FreeformSpace::Fixed(space), _) | (FreeformSpace::Tolerance { .. }, Some(space)) => {
            let chart = task.chart(world, face);
            chart.and_then(|chart| chart.fit(space, Points::Surface))
        }
    };
    net.is_ok()
}

/// How the net of a piece of a cut Face lies on it.
#[derive(Clone, Copy, Debug)]
struct PieceSides {
    /// The Edge its first direction runs along, as on the whole Face.
    direction: EdgeId,
    /// Its corners, where those of the whole Face are picked.
    corners: Option<[VertexId; SQUARE_SIDES]>,
}

/// A rebuild as it is carried out: of the Faces asked for, or of the pieces after the cuts.
///
/// Invariant: `spec` is of the World it is carried out in and has every piece among its Faces, without edits and
/// without a kept space; both Lanes of a cut lie in pieces of one Face. Established by [`Task::whole`] and
/// [`Task::in_pieces`].
#[derive(Clone, Debug)]
struct Task {
    /// The Faces and what is asked of them.
    spec: FreeformSpec,
    /// The pieces of cut Faces among them. They hold all their Edges: a piece does not come off without the others.
    pieces: BTreeMap<FaceId, PieceSides>,
    /// The cuts between them, held tangent, and sharp where no number of spans makes them so.
    cuts: BTreeSet<EdgeId>,
}

impl Task {
    /// The rebuild `spec` of its Faces as they are.
    fn whole(spec: &FreeformSpec) -> Task {
        Task {
            spec: spec.clone(),
            pieces: BTreeMap::new(),
            cuts: BTreeSet::new(),
        }
    }

    /// The rebuild `spec` after `division`, in the World `work` with the cuts: every part of a divided Edge has its
    /// condition and its joint, every piece the first direction of its Face and, where the corners are picked, those of
    /// its own Vertices that are a corner of the Face or an end of a cut.
    fn in_pieces(work: &World, spec: &FreeformSpec, division: &Division) -> Task {
        let mut spec = spec.clone();
        for split in &division.edges {
            if let Some(&asked) = spec.conditions.get(&split.edge) {
                spec.conditions.extend(split.pieces.iter().map(|&piece| (piece, asked)));
            }
            if let Some(&joint) = spec.joints.get(&split.edge) {
                spec.joints.extend(split.pieces.iter().map(|&piece| (piece, joint)));
            }
        }
        spec.faces = division.pieces.iter().map(|&(face, _)| face).collect();
        for cut in &division.cuts {
            spec.edits.remove(&cut.face);
            spec.kept.remove(&cut.face);
        }
        let cuts: BTreeSet<EdgeId> = division.cuts.iter().map(|cut| cut.edge).collect();
        let corners = spec.corners.take().map(|picked| {
            let ends = cuts
                .iter()
                .flat_map(|&cut| work.edge(cut).vertices().map(|vertex| vertex.id()));
            ends.chain(picked).collect::<BTreeSet<VertexId>>()
        });
        let corners_of = |piece: FaceId, corners: &BTreeSet<VertexId>| {
            let starts = work.face(piece).lanes().filter_map(|lane| lane.start_vertex());
            let at: Vec<VertexId> = starts
                .map(|vertex| vertex.id())
                .filter(|vertex| corners.contains(vertex))
                .collect();
            <[VertexId; SQUARE_SIDES]>::try_from(at).expect("a piece lies between two cuts, or a cut and a side")
        };
        let pieces = division.pieces.iter().filter_map(|&(piece, origin)| {
            let sides = PieceSides {
                direction: origin?.direction,
                corners: corners.as_ref().map(|corners| corners_of(piece, corners)),
            };
            Some((piece, sides))
        });
        Task {
            pieces: pieces.collect(),
            spec,
            cuts,
        }
    }

    /// The same as the Faces alone give it ([`FreeformSpec::plain`]).
    fn plain(&self) -> Task {
        Task {
            spec: self.spec.plain(),
            ..self.clone()
        }
    }

    /// The charts of `faces`, both pieces beside a cut held to common tangent planes along it ([`smooth_along_cut`])
    /// where both are among them.
    fn charts_of<'a>(&self, world: &'a World, faces: &[FaceId]) -> Result<Vec<Chart<'a>>, FreeformError> {
        let rebuilt: BTreeSet<FaceId> = self.spec.faces.iter().copied().collect();
        let chart = |&face: &FaceId| match self.pieces.get(&face) {
            None => Chart::new(world, face, &self.spec, &rebuilt),
            Some(sides) => {
                let spec = FreeformSpec {
                    direction: Some(sides.direction),
                    corners: sides.corners,
                    ..self.spec.clone()
                };
                Chart::new(world, face, &spec, &rebuilt)
            }
        };
        let mut charts = faces.iter().map(chart).collect::<Result<Vec<_>, _>>()?;
        for &cut in &self.cuts {
            smooth_along_cut(&mut charts, cut);
        }
        Ok(charts)
    }

    /// The charts of all its Faces, in their order.
    fn charts<'a>(&self, world: &'a World) -> Result<Vec<Chart<'a>>, FreeformError> {
        self.charts_of(world, &self.spec.faces)
    }

    /// The chart of the Face `face` alone, of a piece as it is beside the pieces across its cuts.
    fn chart<'a>(&self, world: &'a World, face: FaceId) -> Result<Chart<'a>, FreeformError> {
        let faces_at = |&cut: &EdgeId| world.edge(cut).lanes().map(|lane| lane.face().id()).collect::<Vec<_>>();
        let around = self.cuts.iter().map(faces_at).filter(|faces| faces.contains(&face));
        let mut faces: BTreeSet<FaceId> = around.flatten().collect();
        faces.insert(face);
        let charts = self.charts_of(world, &faces.into_iter().collect::<Vec<_>>())?;
        let own = charts.into_iter().find(|chart| chart.face == face);
        Ok(own.expect("a chart per Face asked for"))
    }
}

/// See [`crate::OperationsWorld::freeform`].
pub(crate) fn freeform(world: &mut World, spec: &FreeformSpec) -> Result<FreeformReport, FreeformError> {
    let distinct: BTreeSet<FaceId> = spec.faces.iter().copied().collect();
    assert!(
        !spec.faces.is_empty() && distinct.len() == spec.faces.len(),
        "a Freeform rebuilds distinct Faces, at least one"
    );
    assert!(
        spec.corners.is_none() || spec.faces.len() == 1,
        "corners are those of one Face"
    );
    assert!(
        spec.edits.keys().all(|face| distinct.contains(face)),
        "edits are those of a rebuilt Face"
    );
    let (work, report) = match spec.split {
        true => with_cuts(world, spec)?,
        false => {
            let task = Task::whole(spec);
            rebuilt(world, &task).map_err(|refusal| explained(world, &task, refusal.error))?
        }
    };
    *world = work;
    Ok(report)
}

/// The rebuild `spec`, its Faces cut where their held sides jump and no net meets them. A Face whose pieces do not hold
/// their Edges either, or give no nets, is rebuilt without its cuts: it comes off as one sheet with one net.
///
/// # Errors
/// Those of the last attempt, told of the Faces and Edges before the cuts, and [`FreeformError::EditsOnPieces`] for a
/// Face that has edits and stays cut.
///
/// # Cost
/// An attempt, and one more for every time that Faces lose their cuts, at most as many as there are Faces.
fn with_cuts(world: &World, spec: &FreeformSpec) -> Result<(World, FreeformReport), FreeformError> {
    let mut uncut: BTreeSet<FaceId> = BTreeSet::new();
    loop {
        let (cut, jump_both_ways) = division(world, spec, &uncut);
        let mark = |mut report: FreeformReport| {
            for face in &mut report.faces {
                if let Some(off) = &mut face.off {
                    off.jumps_both_ways = jump_both_ways.contains(&face.face);
                }
            }
            report
        };
        let Some((work, division)) = cut else {
            let task = Task::whole(spec);
            return match rebuilt(world, &task) {
                Ok((world, report)) => Ok((world, mark(report))),
                Err(refusal) => Err(explained(world, &task, refusal.error)),
            };
        };
        let task = Task::in_pieces(&work, spec, &division);
        match rebuilt(&work, &task) {
            Ok((world, report)) => {
                let is_edited = |face: FaceId| {
                    let edits = spec.edits.get(&face);
                    edits.is_some_and(|edits| *edits != FreeformFaceEdits::default())
                };
                if let Some(cut) = division.cuts.iter().find(|cut| is_edited(cut.face)) {
                    return Err(FreeformError::EditsOnPieces { face: cut.face });
                }
                return Ok((world, mark(before_cuts(report, &division))));
            }
            Err(refusal) => {
                let failed = failed_cuts(&work, &division, &refusal);
                if failed.is_empty() {
                    let error = explained(&work, &task, refusal.error);
                    let edge_before = |edge| division.edge_before(edge).unwrap_or(edge);
                    return Err(error.told_of(|face| division.face_before(face), edge_before));
                }
                uncut.extend(failed);
            }
        }
    }
}

/// The Faces whose cuts do not serve them, where the rebuild of the pieces of `division` in `work` was refused: those
/// with a piece that leaves one of its Edges, and those of which a piece or a cut is itself what the refusal names.
/// None where the refusal would be the same without the cuts.
fn failed_cuts(work: &World, division: &Division, refusal: &Refusal) -> BTreeSet<FaceId> {
    let mut pieces: BTreeSet<FaceId> = BTreeSet::new();
    match refusal.error {
        FreeformError::EdgeOff { edge, .. } => pieces.extend(refusal.leaving.get(&edge).into_iter().flatten()),
        FreeformError::SidesNotOrdered { face }
        | FreeformError::NoChart { face, .. }
        | FreeformError::DirectionAmbiguous { face } => {
            pieces.insert(face);
        }
        _ => {}
    }
    refusal.error.told_of(
        |face| face,
        |edge| {
            if division.edge_before(edge).is_none() {
                pieces.extend(work.edge(edge).lanes().map(|lane| lane.face().id()));
            }
            edge
        },
    );
    let cut: BTreeSet<FaceId> = division.cuts.iter().map(|cut| cut.face).collect();
    let faces = pieces.into_iter().map(|piece| division.face_before(piece));
    faces.filter(|face| cut.contains(face)).collect()
}

/// The report `report` of the pieces of `division` with its cuts, and with the Edges before them beside their parts.
fn before_cuts(mut report: FreeformReport, division: &Division) -> FreeformReport {
    let edge_before = |edge: EdgeId| division.edge_before(edge).unwrap_or(edge);
    let missed_at = |cut: EdgeId| {
        let mut edges = report.faces.iter().flat_map(|face| &face.edges);
        let edge = edges.find(|condition| condition.edge == cut);
        let missed = &edge.expect("a cut lies between two rebuilt Faces").missed;
        missed.iter().find(|missed| missed.order == Continuity::G1).copied()
    };
    let cuts = division.cuts.iter().map(|cut| FreeformCut {
        edge: cut.edge,
        face: cut.face,
        jumps: cut.jumps.clone(),
        missed: missed_at(cut.edge),
    });
    report.cuts = cuts.collect();
    for face in &mut report.faces {
        for condition in &mut face.edges {
            condition.whole = edge_before(condition.edge);
        }
        if let Some(off) = &mut face.off {
            off.edge = edge_before(off.edge);
        }
    }
    report
}

/// What becomes of a Face to rebuild before its net is fitted.
enum FacePlan<'a> {
    /// It stays whole: one net meets its held sides, they do not jump where none does, or no cut can be made. What its
    /// net misses is told or takes it off as for any other Face.
    Whole,
    /// It stays whole although no net meets its held sides: they jump in both directions of the net, and cuts across
    /// both would cross.
    JumpsBothWays,
    /// It is cut at the jumps of its sides ([`SquareSides::cuts`]) across the one direction of the net in which no count
    /// up to the most meets them.
    Cut(FaceCuts<'a>),
}

/// The World with the Faces of `spec` cut where their held sides jump, and what became of them; none where no Face is
/// to be cut. With it the Faces that stay whole because their sides jump both ways ([`FacePlan`]). The Faces `uncut`
/// stay whole, and so do those with an Edge that is brought to a target, whose side is that of the target. A Face
/// without a chart is none to cut: its rebuild tells what is wrong with it.
///
/// # Cost
/// Per Face its chart, and for one with a jump a search for the spans that meet its sides.
fn division(
    world: &World,
    spec: &FreeformSpec,
    uncut: &BTreeSet<FaceId>,
) -> (Option<(World, Division)>, BTreeSet<FaceId>) {
    let is_brought = |face: FaceId| {
        let mut edges = world.face(face).lanes().map(|lane| lane.edge());
        edges.any(|edge| joint_of(edge, spec).target.is_some())
    };
    let whole = Task::whole(spec).plain();
    let asked = spec.faces.iter().map(|&face| {
        let is_open_to_cuts = !uncut.contains(&face) && !is_brought(face);
        let chart = is_open_to_cuts.then(|| whole.chart(world, face).ok()).flatten();
        (face, chart)
    });
    let asked: Vec<(FaceId, Option<Chart<'_>>)> = asked.collect();
    let (mut found, mut jump_both_ways) = (Vec::new(), BTreeSet::new());
    for (face, chart) in &asked {
        let cuts = match chart.as_ref().map(|chart| chart.face_plan(world, spec.space)) {
            Some(FacePlan::Cut(cuts)) => Some(cuts),
            Some(FacePlan::Whole) | None => None,
            Some(FacePlan::JumpsBothWays) => {
                jump_both_ways.insert(*face);
                None
            }
        };
        found.push((*face, cuts));
    }
    if found.iter().all(|(_, cuts)| cuts.is_none()) {
        return (None, jump_both_ways);
    }
    let mut work = world.clone();
    let division = divided(&mut work, &found);
    (
        Some((work, division)).filter(|(_, division)| !division.cuts.is_empty()),
        jump_both_ways,
    )
}

/// The rebuild `task` in a copy of `world`, with the preconditions of [`freeform`]. Its report has no cuts, and every
/// Edge is a whole one: [`before_cuts`] adds what the World before them says.
///
/// # Errors
/// As the step that fails tells it; [`explained`] says which Edge is the reason where one is.
///
/// # Cost
/// That of [`crate::OperationsWorld::freeform`].
fn rebuilt(world: &World, task: &Task) -> Result<(World, FreeformReport), Refusal> {
    let spec = &task.spec;
    let charts = task.charts(world)?;
    let (work, mut plans, sheets) = match spec.space {
        FreeformSpace::Fixed(space) => made(world, task, &charts, &vec![space; charts.len()], None, None)?,
        FreeformSpace::Tolerance { degree, tolerance } if spec.is_plain() => {
            sought(world, task, &charts, degree, tolerance)?.1
        }
        FreeformSpace::Tolerance { degree, tolerance } => {
            let kept = |face: &FaceId| spec.kept.get(face).copied();
            let spaces = match spec.faces.iter().map(kept).collect::<Option<Vec<_>>>() {
                Some(spaces) => spaces,
                None => {
                    let plain = task.plain();
                    let (found, _) = sought(world, &plain, &plain.charts(world)?, degree, tolerance)?;
                    let own = spec.faces.iter().zip(found);
                    own.map(|(face, found)| kept(face).unwrap_or(found)).collect()
                }
            };
            made(world, task, &charts, &spaces, None, None)?
        }
    };
    let corners = contradicted(world, &charts, &task.cuts);
    for condition in plans.iter_mut().flat_map(|plan| &mut plan.report.edges) {
        condition.corner = corners
            .get(&condition.edge)
            .copied()
            .filter(|&angle| is_beyond_limit(angle));
    }
    measure_joints(world, &work, &mut plans);
    let on_faces: BTreeSet<EdgeId> = plans
        .iter()
        .flat_map(|plan| plan.report.edges.iter().map(|e| e.edge))
        .collect();
    let asked: BTreeSet<EdgeId> = spec.conditions.keys().chain(spec.joints.keys()).copied().collect();
    let unused = asked.difference(&on_faces).copied().collect();
    // A Face that came off is held against the Faces of the Body it came off, whose neighbours it touches.
    let whole = (!sheets.is_empty()).then(|| {
        let mut whole = world.clone();
        plans.iter().for_each(|plan| lay(&mut whole, plan));
        whole
    });
    let whole = whole.as_ref().unwrap_or(&work);
    let bodies: BTreeSet<_> = spec.faces.iter().map(|&face| whole.face(face).body().id()).collect();
    for body in bodies {
        if let Some((face, other)) = whole.body(body).crossing_faces_of(&spec.faces) {
            return Err(FreeformError::Crosses { face, other }.into());
        }
    }
    let report = FreeformReport {
        faces: plans.into_iter().map(|plan| plan.report).collect(),
        cuts: Vec::new(),
        unused,
        sheets,
    };
    Ok((work, report))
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
    let finest = space(last, last);
    let plain = FreeformSpec {
        faces: vec![face],
        space: finest.into(),
        ..spec.plain()
    };
    // The direction the finest net takes by default is the one every other net is measured in.
    let chart = Chart::new(world, face, &plain, &rebuilt)?;
    // The net of a space, where it and its held Edges stay within the tolerance.
    let fitted = |space: NetSpace| -> Result<Option<LightestNet>, FreeformError> {
        let near = |distance| compare_with_tolerance(distance, tolerance, LINEAR_RESOLUTION) != Comparison::Greater;
        let base = chart.fit(space, Points::Lattice)?;
        let plan = chart.plan(world, None, space, base, &Released::default())?;
        if !near(largest_gap(world, &plan)) {
            return Ok(None);
        }
        let deviation = plan.report.largest_deviation();
        Ok(near(deviation.distance).then_some(LightestNet {
            space,
            direction: plan.report.direction,
            deviation,
        }))
    };
    let fits = |u: usize, v: usize| match fitted(space(u, v)) {
        // A net too light for its held rows folds or has no unique fit: not light enough to fail, but no net.
        Err(FreeformError::Folds { .. } | FreeformError::NotConverged { .. }) => Ok(None),
        result => result,
    };
    if fitted(finest)?.is_none() {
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
