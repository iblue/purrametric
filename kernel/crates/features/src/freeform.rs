//! The Freeform feature, also Rebuild Face: chosen Faces rebuilt as B-spline nets of a chosen degree and number of
//! spans over their square maps, nearest to the Faces while every held Edge keeps its continuity, and the control
//! points of their nets moved ([`OperationsWorld::freeform`]). Every Face, Edge and Vertex keeps its name. The same
//! feature without edits is what the command Rebuild Face makes.
//!
//! A Face whose net does not reach an Edge that it shares with another Face comes off its Body, as the feature Unknit
//! takes it off ([`crate::UnknitFeature`]): a sheet `Body()` of this feature, with the same names. The feature succeeds
//! with a warning ([`FeatureWarning::TakenOff`]).
//!
//! What moves the control points of a Face comes in three lists that apply one after the other. The entries are moves
//! with numbers of their own, which variables can drive. The layer is one displacement per control point, the sum of
//! everything shaped by hand. The strokes are moves not yet summed: the report gives the layer and the strokes of a Face
//! as one layer in the space of the net, with which whoever edits replaces both.
//!
//! Where a Face is cut into pieces with a net each, because no net follows its sides, the pieces share the name of the
//! Face and the parts of a divided Edge that of the Edge, as after a split line. The Edge of a cut is named after the
//! Face and the Vertices of the input from which it runs, so it keeps its name while they do.
//!
//! An entry names control points by their indices in the net it was made on, its space: while the net keeps that
//! space, it moves the same control points whatever happens to the Face upstream; in another space it is expressed in
//! the current one (exactly where that contains it, by least squares otherwise, with a warning). So does a layer,
//! whose displacements lie in the axes of the Surface at its control points and turn with it.
//!
//! **Cost:** the operation dominates: per Face the base fit and the gaps and continuity of its held Edges. The report
//! the feature puts into its state adds the first derivatives of the base net at every control point, and the state
//! holds it (two nets and three directions per control point) as long as the part holds the state.

use std::cmp::Ordering;
use std::collections::BTreeMap;

use pm_expression::NumberKind;
use pm_geometric_algorithms::{
    EditEntry, EditFrame, EditLayer, EditStroke, EditTransform, Evening, Mirror, NetMotion, NetSpace, freeform_frames,
    freeform_rows,
};
use pm_geometry::{Continuity, Frame, MAX_NURBS_DEGREE};
use pm_naming::{EntityKind, Name, Reference, Token};
use pm_numerics::{LINEAR_RESOLUTION, Vec3, compare_exact};
use pm_operations::prelude::*;
use pm_operations::{
    EdgeJoint, EdgeMiss, FREEFORM_MAX_SPANS, FREEFORM_ONE_SPAN_DEGREE, FreeformEdge, FreeformEdgeChoice, FreeformError,
    FreeformFaceEdits, FreeformReport, FreeformSpace, FreeformSpec, JointTarget, LightestNet, TargetPart,
};
use pm_topology::{EdgeId, FaceId, VertexId};

use crate::error::{FeatureError, FeatureWarning, OperationError, OperationFailure, OperationKind, ParameterError};
use crate::feature::FeatureHeader;
use crate::held_references::{feature_accessors, holds_references};
use crate::parameter::{Coordinate, FeatureParameter, NumberSlot};
use crate::plane_choice::PlaneChoice;
use crate::reference::{Located, Need};
use crate::regeneration::Regeneration;

/// The number of corners of a net, and of the Vertices picked as such.
pub const FREEFORM_CORNERS: usize = 4;

/// The degree of a new net per direction, as the earlier application offered it.
pub const FREEFORM_DEFAULT_DEGREE: usize = 5;

/// The axes in which the offset of an entry, or a turn or a scaling, is given.
#[derive(Clone, Debug, PartialEq)]
pub enum FreeformFrame {
    /// The axes of the world.
    World,
    /// At every control point the unit derivative of the base net along its first direction, the normal × it and
    /// the outward normal.
    Surface,
    /// At every control point the directions of the two rows of the net through it, as the net is before the edit, and
    /// the outward normal of the base net ([`freeform_rows`]).
    Rows,
    /// Axes given as directions, e.g. those of the view a drag was made in: the first along `x`, the second at right
    /// angles to it in the plane of both, on the side of `y`, the third x × y.
    ///
    /// Invariant: `x` and `y` are finite, not zero and not parallel ([`Frame::new`] finds a frame). Established by
    /// whoever makes them.
    Axes {
        /// The first direction.
        x: Vec3,
        /// The direction that gives the plane of the first two axes.
        y: Vec3,
    },
    /// The x axis, the y axis and the normal of a plane.
    Plane(PlaneChoice),
}

holds_references!(FreeformFrame:
    FreeformFrame::World | FreeformFrame::Surface | FreeformFrame::Rows | FreeformFrame::Axes { .. } => [],
    FreeformFrame::Plane(plane) => [plane],
);

/// A move of a Freeform: control points of the net of a Face picked and moved together, with a falloff around them.
///
/// Invariant: none beyond its fields; the space, the points and the radius are checked when the feature regenerates,
/// so that a value out of range is a failure the user can repair.
///
/// # Cost
/// About 120 bytes and 16 per point.
#[derive(Clone, Debug, PartialEq)]
pub struct FreeformEntry {
    /// The Face whose net it moves, as its index among the references to the Faces, which gives one Face then.
    pub face: usize,
    /// The space of the net the entry was made on.
    pub space: NetSpace,
    /// The picked control points (i, j) of that net, i along the first direction.
    pub points: Vec<[usize; 2]>,
    /// The axes of the offset.
    pub frame: FreeformFrame,
    /// The offset in the axes of the frame, in mm.
    pub offset: Vec3,
    /// The falloff, in control points: the control points within it move by a share that falls to 0 at radius + 1.
    pub radius: f64,
    /// The plane the entry is mirrored about; none for no mirror.
    pub symmetric: Option<PlaneChoice>,
    /// False to leave the entry out without deleting it.
    pub enabled: bool,
}

holds_references!(FreeformEntry { frame, symmetric });

/// The displacements of all control points of the net of a Face.
///
/// Invariant: none beyond its fields; that there is one displacement per control point is checked when the feature
/// regenerates.
///
/// # Cost
/// 24 bytes per control point.
#[derive(Clone, Debug, PartialEq)]
pub struct FreeformLayer {
    /// The Face, as [`FreeformEntry::face`].
    pub face: usize,
    /// The displacements.
    pub layer: EditLayer,
}

/// What a stroke does to control points about a centre, in the axes of its frame.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum FreeformMotion {
    /// They turn about an axis through the centre.
    Turn {
        /// The axis.
        axis: Coordinate,
        /// The angle in radians, counter-clockwise looking against the axis.
        angle: f64,
    },
    /// They are stretched away from the centre.
    Scale {
        /// The axis along which alone they are; none for all directions alike.
        axis: Option<Coordinate>,
        /// The factor, not negative: 0 flattens them into the plane through the centre at right angles to the axis.
        factor: f64,
    },
}

impl FreeformMotion {
    /// The motion as the operation takes it.
    fn of_net(self) -> NetMotion {
        let index = |axis: Coordinate| match axis {
            Coordinate::X => 0,
            Coordinate::Y => 1,
            Coordinate::Z => 2,
        };
        match self {
            FreeformMotion::Turn { axis, angle } => NetMotion::Turn {
                axis: index(axis),
                angle,
            },
            FreeformMotion::Scale { axis, factor } => NetMotion::Scale {
                axis: axis.map(index),
                factor,
            },
        }
    }
}

/// Control points of the net of a Face turned or stretched together about a centre ([`EditTransform`]).
///
/// Invariant: none beyond its fields; they are checked when the feature regenerates.
#[derive(Clone, Debug, PartialEq)]
pub struct FreeformTransform {
    /// The Face, as [`FreeformEntry::face`].
    pub face: usize,
    /// The space of the net it was made on, which has to be the one the net of the Face has.
    pub space: NetSpace,
    /// The picked control points (i, j), at least one.
    pub points: Vec<[usize; 2]>,
    /// The axes of the motion.
    pub frame: FreeformFrame,
    /// The control point whose axes count where they differ from one to the next.
    pub at: [usize; 2],
    /// The control point that is the centre; none for the middle of the picked ones.
    pub centre: Option<[usize; 2]>,
    /// The falloff, as [`FreeformEntry::radius`].
    pub radius: f64,
    /// The motion.
    pub motion: FreeformMotion,
}

holds_references!(FreeformTransform { frame });

/// A change of the net of a Face not yet summed into its layer.
#[derive(Clone, Debug, PartialEq)]
pub enum FreeformStroke {
    /// Control points moved.
    Move(FreeformEntry),
    /// Control points turned or stretched.
    Transform(FreeformTransform),
    /// Control points brought to where the net runs evenly between the others.
    Even {
        /// The Face, as [`FreeformEntry::face`].
        face: usize,
        /// The space of the net it was made on, which has to be the one the net of the Face has.
        space: NetSpace,
        /// The control points (i, j).
        points: Vec<[usize; 2]>,
        /// Which part of the way they go.
        part: Evening,
        /// The share of the way, from 0 to 1.
        share: f64,
    },
}

holds_references!(FreeformStroke:
    FreeformStroke::Move(entry) => [entry],
    FreeformStroke::Transform(transform) => [transform],
    FreeformStroke::Even { .. } => [],
);

impl FreeformStroke {
    /// The Face it changes, as [`FreeformEntry::face`].
    fn face(&self) -> usize {
        match self {
            FreeformStroke::Move(entry) => entry.face,
            FreeformStroke::Transform(transform) => transform.face,
            FreeformStroke::Even { face, .. } => *face,
        }
    }

    /// The space of the net it was made on.
    fn space(&self) -> NetSpace {
        match self {
            FreeformStroke::Move(entry) => entry.space,
            FreeformStroke::Transform(transform) => transform.space,
            FreeformStroke::Even { space, .. } => *space,
        }
    }
}

/// The Edge the Edges of a condition are brought to.
#[derive(Clone, Debug, PartialEq)]
pub struct FreeformTarget {
    /// The Edge.
    pub edge: Reference,
    /// Which part of it.
    pub part: TargetPart,
}

holds_references!(FreeformTarget { edge });

/// The condition asked for the Edges a reference resolves to.
///
/// Invariant: none beyond its fields; the numbers are checked when the feature regenerates.
#[derive(Clone, Debug, PartialEq)]
pub struct FreeformCondition {
    /// The Edges.
    pub edge: Reference,
    /// The order of continuity they keep to what lies beside them, or to their target; none for free (open Edges only).
    pub condition: Option<Continuity>,
    /// What they are brought to; none to leave them where they are.
    pub target: Option<FreeformTarget>,
    /// The length of the derivative across, against the one the Face has: above 0, 1 to leave it.
    pub tension: f64,
    /// How far the third row slides along the derivative across, in distances of the first two rows; 0 to leave it.
    pub fullness: f64,
    /// The number of rows behind the held ones that follow them.
    pub blend: usize,
}

holds_references!(FreeformCondition { edge, target });

impl FreeformCondition {
    /// The condition `condition` for `edge`, its rows as the Face gives them.
    pub fn new(edge: Reference, condition: Option<Continuity>) -> FreeformCondition {
        FreeformCondition {
            edge,
            condition,
            target: None,
            tension: EdgeJoint::NONE.tension,
            fullness: EdgeJoint::NONE.fullness,
            blend: EdgeJoint::NONE.blend,
        }
    }
}

/// What a Freeform rebuilds and how: everything the user sets.
///
/// Invariant: none beyond its fields; the numbers and indices are checked when the feature regenerates.
#[derive(Clone, Debug, PartialEq)]
pub struct FreeformParameters {
    /// References to the Faces rebuilt, each on its own; each resolved with [`Need::Many`].
    pub faces: Vec<Reference>,
    /// The degree of the nets per direction and their spans, or the tolerance that finds them.
    pub space: FreeformSpace,
    /// The Edge along which the first direction runs, resolved with [`Need::One`]; none for the side along which the
    /// parameter u of the Surface changes most.
    pub direction: Option<Reference>,
    /// The four Vertices between the sides of the net, in any order, each resolved with [`Need::One`]; empty for the
    /// corners the Loop has. Only with one Face.
    pub corners: Vec<Reference>,
    /// How far the base nets may leave the Faces to run more evenly, in mm; 0 for the nearest nets.
    pub softness: f64,
    /// The conditions asked, each resolved with [`Need::Many`]; the Edges not named keep their defaults (free where open,
    /// G1 where smooth, G0 otherwise).
    pub edges: Vec<FreeformCondition>,
    /// The entries, in the order they apply.
    pub edits: Vec<FreeformEntry>,
    /// The plane about which the strokes that move, turn or stretch are mirrored, but for moves with a plane of their
    /// own; none for no mirror.
    pub symmetric: Option<PlaneChoice>,
    /// The layers, at most one per Face, after the entries.
    pub layers: Vec<FreeformLayer>,
    /// The strokes, in the order they apply, after the layers.
    pub strokes: Vec<FreeformStroke>,
    /// Whether a Face is cut into pieces with a net each where the curvature of its sides jumps so far that no net
    /// follows them.
    pub split: bool,
}

holds_references!(FreeformParameters {
    faces,
    direction,
    corners,
    edges,
    edits,
    symmetric,
    strokes
});

impl FreeformParameters {
    /// The rebuild of `faces` as nets of `space`, nearest to the Faces and without edits.
    pub fn new(faces: Vec<Reference>, space: impl Into<FreeformSpace>) -> FreeformParameters {
        FreeformParameters {
            faces,
            space: space.into(),
            direction: None,
            corners: Vec::new(),
            softness: 0.0,
            edges: Vec::new(),
            edits: Vec::new(),
            symmetric: None,
            layers: Vec::new(),
            strokes: Vec::new(),
            split: false,
        }
    }

    /// The space of the net of the Face number `face`: that asked, or, where a tolerance finds the spans, the one its
    /// first edit was made on, enabled or not ([`FreeformSpace::kept_by`]); none where a tolerance finds them and the
    /// Face has no edit. Entries come before layers, and layers before strokes.
    fn net_space(&self, face: usize) -> Option<NetSpace> {
        let entries = self.edits.iter().map(|entry| (entry.face, entry.space));
        let layers = self.layers.iter().map(|layer| (layer.face, layer.layer.space));
        let strokes = self.strokes.iter().map(|stroke| (stroke.face(), stroke.space()));
        let made_on = entries.chain(layers).chain(strokes).find(|&(of, _)| of == face);
        let space = made_on.map_or(self.space, |(_, space)| self.space.kept_by(space));
        match space {
            FreeformSpace::Fixed(space) => Some(space),
            FreeformSpace::Tolerance { .. } => None,
        }
    }
}

/// Faces rebuilt as nets, their control points moved (see the module).
///
/// Invariant: at least one reference to a Face. Established by [`FreeformFeature::new`]. The rest of the parameters is
/// checked when it regenerates.
///
/// # Cost
/// The header, the space and the lists: about 200 bytes plus 8 per Face, 48 per condition, the entries and the layers.
#[derive(Clone, Debug, PartialEq)]
pub struct FreeformFeature {
    header: FeatureHeader,
    parameters: FreeformParameters,
}

/// What a regenerated Freeform reports for its page and its view: the report of the operation and, per Face, the
/// frame of its base net at every control point.
///
/// Invariant: one entry of `edited_by`, `frames` and `rows` per rebuilt Face of `report`, one frame per control point
/// of its net.
/// Established by [`FreeformFeature::regenerate`], which puts it into the state it makes ([`crate::State::freeform`]).
#[derive(Clone, Debug)]
pub struct FreeformFeatureReport {
    /// What the operation did.
    pub report: FreeformReport,
    /// Per Face the index of the reference of the feature by which entries, layers and strokes name it: that of the
    /// first one that stands for this Face alone. None for the pieces of a Face that is cut and for the Faces of a
    /// reference that stands for several, which take none.
    pub edited_by: Vec<Option<usize>>,
    /// Per Face, row by row, the unit derivative of its base net along s, the outward normal × it and the outward
    /// normal.
    pub frames: Vec<Vec<[Vec3; 3]>>,
    /// Per Face, row by row, the directions of the two rows of the new net through the control point and the outward
    /// normal of the base net ([`freeform_rows`]).
    pub rows: Vec<Vec<[Vec3; 3]>>,
    /// Per entry of the feature the Face it moves, as its index in `report`, and its index among the entries of that Face;
    /// none for a disabled entry.
    pub entries: Vec<Option<(usize, usize)>>,
    /// Per entry of the feature the axes of its frame where they are the same at every control point: x, y and z of the
    /// world, or the x axis, the y axis and the normal of its plane, or the axes given; none for the frame of the
    /// surface and that of the rows, which differ per control point, and for a disabled entry.
    pub axes: Vec<Option<[Vec3; 3]>>,
}

/// The parameters of a Freeform checked and its references resolved: the input of the operation.
struct Resolved {
    spec: FreeformSpec,
    /// Per Face with edits the index of the entry of the feature for every entry the operation gets.
    entries: BTreeMap<FaceId, Vec<usize>>,
    /// Per reference of the feature the Faces it stands for.
    of_references: Vec<Vec<FaceId>>,
}

impl Resolved {
    /// The index of the first reference that stands for `face` alone; none where each that finds it finds others too.
    fn reference_to(&self, face: FaceId) -> Option<usize> {
        self.of_references.iter().position(|found| found[..] == [face])
    }
}

/// Checks the degree of a net or of an entry in both directions: from 1 to [`MAX_NURBS_DEGREE`].
fn check_degree(degree: [usize; 2]) -> Result<(), ParameterError> {
    match degree
        .into_iter()
        .find(|degree| !(1..=MAX_NURBS_DEGREE).contains(degree))
    {
        Some(value) => Err(ParameterError::DegreeOutOfRange { value }),
        None => Ok(()),
    }
}

/// Checks the tolerance of a net: finite and above the linear resolution, finer than which no distance is measured.
fn check_net_tolerance(tolerance: f64) -> Result<(), ParameterError> {
    ParameterError::check_length(tolerance)?;
    match compare_exact(
        tolerance,
        LINEAR_RESOLUTION,
        "a tolerance as given, checked against its range",
    ) {
        Ordering::Greater => Ok(()),
        Ordering::Less | Ordering::Equal => Err(ParameterError::NetToleranceTooFine { value: tolerance }),
    }
}

/// Checks the space of a net or of an entry: its degree ([`check_degree`]), spans from 1 to [`FREEFORM_MAX_SPANS`], one
/// span at a degree up to [`FREEFORM_ONE_SPAN_DEGREE`].
pub(crate) fn check_space(space: NetSpace) -> Result<(), ParameterError> {
    check_degree(space.degree)?;
    for (degree, spans) in space.degree.into_iter().zip(space.spans) {
        if !(1..=FREEFORM_MAX_SPANS).contains(&spans) {
            return Err(ParameterError::SpansOutOfRange { value: spans });
        }
        if degree <= FREEFORM_ONE_SPAN_DEGREE && spans > 1 {
            return Err(ParameterError::SpansBelowCubic { degree, spans });
        }
    }
    Ok(())
}

/// Checks a number of the user: finite, and where `least` is given not less than it.
fn in_range(value: f64, least: Option<f64>) -> bool {
    let reaches = |least| compare_exact(value, least, "a number as given, checked against its range") != Ordering::Less;
    value.is_finite() && least.is_none_or(reaches)
}

/// The first point of `points` outside a net of `space`.
fn outside(space: NetSpace, points: &[[usize; 2]]) -> Option<[usize; 2]> {
    let counts = space.counts();
    points.iter().find(|p| p[0] >= counts[0] || p[1] >= counts[1]).copied()
}

feature_accessors!(
    /// The references, in the order of the fields: the Faces, the direction (where there is one), the corners, per
    /// condition its Edges and its target (where there is one), then per entry and per stroke
    /// the plane of its frame and the plane of its mirror (where they are references).
    FreeformFeature { parameters }
);

impl FreeformFeature {
    /// The kinds of the planes of the frames and mirrors of the entries.
    pub const PLANE_KINDS: [EntityKind; 2] = PlaneChoice::KINDS;

    /// The feature named `name` (e.g. Freeform 1, drawn with [`crate::Part::new_feature_name`]), not suppressed, that
    /// cuts no Face ([`FreeformFeature::with_split`]).
    ///
    /// # Returns
    /// The feature; nothing is resolved or checked before it regenerates.
    ///
    /// # Preconditions
    /// At least one reference to a Face.
    ///
    /// # Examples
    /// ```
    /// use pm_features::{FREEFORM_DEFAULT_DEGREE, FreeformFeature, FreeformParameters};
    /// use pm_geometric_algorithms::NetSpace;
    /// use pm_naming::{EntityKind, Name, Reference, Token};
    ///
    /// let name = Name::numbered(None, Token::Freeform, 1);
    /// let face = Reference::restore(EntityKind::Face, Name::numbered(None, Token::Face, 1));
    /// let space = NetSpace { degree: [FREEFORM_DEFAULT_DEGREE; 2], spans: [1, 1] };
    /// let rebuild = FreeformFeature::new(name.clone(), FreeformParameters::new(vec![face.clone()], space));
    /// assert_eq!(rebuild.header().name(), &name);
    /// assert_eq!((&rebuild.parameters().faces, rebuild.parameters().space), (&vec![face], space.into()));
    /// ```
    pub fn new(name: Name, parameters: FreeformParameters) -> FreeformFeature {
        assert!(!parameters.faces.is_empty(), "a Freeform rebuilds at least one face");
        FreeformFeature {
            header: FeatureHeader::new(name),
            parameters,
        }
    }

    /// What the user set.
    pub fn parameters(&self) -> &FreeformParameters {
        &self.parameters
    }

    /// The numbers of the feature, to read or write: the tolerance of the nets where they have one, the softness, per
    /// condition its tension and its fullness, per entry the three coordinates of its offset and its falloff.
    pub(crate) fn numbers(&mut self) -> Vec<(FeatureParameter, NumberSlot<'_>)> {
        let parameters = &mut self.parameters;
        let mut numbers = Vec::with_capacity(2 + parameters.edges.len() * 2 + parameters.edits.len() * 4);
        if let FreeformSpace::Tolerance { tolerance, .. } = &mut parameters.space {
            numbers.push((FeatureParameter::Tolerance, NumberSlot::length(tolerance)));
        }
        numbers.push((FeatureParameter::Softness, NumberSlot::length(&mut parameters.softness)));
        for (k, condition) in parameters.edges.iter_mut().enumerate() {
            numbers.push((
                FeatureParameter::Tension(k),
                NumberSlot::Real(NumberKind::Plain, &mut condition.tension),
            ));
            numbers.push((
                FeatureParameter::Fullness(k),
                NumberSlot::Real(NumberKind::Plain, &mut condition.fullness),
            ));
        }
        for (k, entry) in parameters.edits.iter_mut().enumerate() {
            let offset = &mut entry.offset;
            numbers.push((
                FeatureParameter::MoveOffset(k, Coordinate::X),
                NumberSlot::length(&mut offset.x),
            ));
            numbers.push((
                FeatureParameter::MoveOffset(k, Coordinate::Y),
                NumberSlot::length(&mut offset.y),
            ));
            numbers.push((
                FeatureParameter::MoveOffset(k, Coordinate::Z),
                NumberSlot::length(&mut offset.z),
            ));
            numbers.push((
                FeatureParameter::MoveRadius(k),
                NumberSlot::Real(NumberKind::Plain, &mut entry.radius),
            ));
        }
        numbers
    }

    /// Regenerates the feature:
    ///
    /// 1. **Checking** the space of the net and of every edit ([`ParameterError::DegreeOutOfRange`],
    ///    [`ParameterError::SpansOutOfRange`], [`ParameterError::SpansBelowCubic`]) or the tolerance of the net
    ///    ([`ParameterError::LengthNotPositive`], [`ParameterError::NetToleranceTooFine`]), the points of every entry (at
    ///    least one, [`ParameterError::EntryWithoutPoints`]; inside its space, [`ParameterError::EntryPointOutside`])
    ///    and its falloff (finite and not negative, [`ParameterError::RadiusOutOfRange`]), and the same of every stroke
    ///    ([`ParameterError::InvalidStroke`]); the layers ([`ParameterError::InvalidLayer`]), the softness
    ///    ([`ParameterError::SoftnessOutOfRange`]), the numbers of the joints ([`ParameterError::JointOutOfRange`]) and
    ///    the number of corners ([`ParameterError::CornersNotFour`]).
    /// 2. **Resolving:** the Faces with [`Need::Many`], double hits removed; a reference whose Face is edited gives
    ///    exactly one, and corners are picked on one Face ([`ParameterError::EditsNeedOneFace`]). The direction and the
    ///    corners with [`Need::One`]; the Edges of the conditions with [`Need::Many`], a later condition on the same
    ///    Edge replacing an earlier one, their targets with [`Need::One`]; the planes of the entries as [`PlaneChoice`]
    ///    resolves them.
    /// 3. **Rebuilding** ([`OperationsWorld::freeform`]) with the enabled entries in their order, the layers and the
    ///    strokes. With a tolerance a net takes the fewest spans that meet it, until its Face has an edit: from then on it
    ///    keeps the spans of the net the first one was made on, enabled or not ([`FreeformSpace::kept_by`]). With
    ///    [`FreeformParameters::split`] a Face whose sides no net follows is cut; an entry on one that is cut is
    ///    refused ([`FreeformError::EditsOnPieces`]).
    /// 4. **Warning** for a condition on an Edge of no chosen Face ([`FeatureWarning::ConditionUnused`]), a Face that came
    ///    off its Body ([`FeatureWarning::TakenOff`]), an Edge of the others that misses its condition
    ///    ([`FeatureWarning::ContinuityMissed`]), an entry expressed by least squares
    ///    ([`FeatureWarning::EditsReplaced`]), an entry all of whose control points the held Edges bind
    ///    ([`FeatureWarning::EditsBound`]) and a net without a control point that they leave free
    ///    ([`FeatureWarning::NetBound`]). An Edge whose tangency the sides beside it contradict is told as that instead
    ///    ([`FeatureWarning::CornerOffTangent`]). What the Edges of a Face that came off miss is told by the report alone.
    /// 5. **Naming** the Edge of a cut after its Face and the Vertices it runs from, and what came off as for an
    ///    unknit: the sheets of the Faces that came off are `Body()` of the feature, and the two Edges an Edge became,
    ///    their Vertices and the sheets are told apart by the Faces they lie at.
    /// 6. **Reporting** into the state it makes ([`crate::State::freeform`], [`FreeformFeatureReport`]): per Face the
    ///    base net, the bound control points, the new net, the conditions of its Edges, what each entry moved, the
    ///    layer and the strokes as one layer, the reference by which edits name it, and the frames of the base net and
    ///    the directions of the rows of the new one at its control points; per entry where it is among those in use and
    ///    the axes of its frame where they are the same at every control point.
    ///
    /// # Errors
    /// The parameter errors above; [`FeatureError::Reference`] for a reference that does not resolve;
    /// [`FeatureError::Operation`] with [`OperationError::Freeform`] and the Face or Edge it names, its entry the index
    /// of the entry of the feature.
    ///
    /// # Cost
    /// See the module.
    pub fn regenerate(&self, ctx: &mut Regeneration<'_>) -> Result<(), FeatureError> {
        let (report, resolved) = self.rebuilt(ctx)?;
        let frames: Vec<Vec<[Vec3; 3]>> = report
            .faces
            .iter()
            .map(|face| freeform_frames(&face.base, &[face.base.u_knots().clone(), face.base.v_knots().clone()]))
            .collect();
        let rows = report
            .faces
            .iter()
            .zip(&frames)
            .map(|(face, frames)| {
                let counts = [face.surface.u_knots().count(), face.surface.v_knots().count()];
                freeform_rows(counts, face.surface.points(), frames)
            })
            .collect();
        let mut entries = vec![None; self.parameters.edits.len()];
        let mut axes = vec![None; self.parameters.edits.len()];
        for (at, face) in report.faces.iter().enumerate() {
            for (k, &entry) in resolved.entries.get(&face.face).into_iter().flatten().enumerate() {
                entries[entry] = Some((at, k));
                axes[entry] = match resolved.spec.edits[&face.face].entries[k].frame {
                    EditFrame::World => Some([Vec3::X, Vec3::Y, Vec3::Z]),
                    EditFrame::Plane { x, y, normal } => Some([x, y, normal]),
                    EditFrame::Surface | EditFrame::Rows => None,
                };
            }
        }
        let is_cut = |face: FaceId| report.cuts.iter().any(|cut| cut.face == face);
        let edited_by = report
            .faces
            .iter()
            .map(|face| resolved.reference_to(face.face).filter(|_| !is_cut(face.face)))
            .collect();
        ctx.state_mut().set_freeform(FreeformFeatureReport {
            report,
            edited_by,
            frames,
            rows,
            entries,
            axes,
        });
        Ok(())
    }

    /// The net with the fewest control points that stays within `tolerance` of the Face of the reference `face`, with the
    /// directions, corners and conditions of the feature ([`OperationsWorld::lightest_net`]); none where the finest one
    /// sought does not.
    ///
    /// # Errors
    /// As [`FreeformFeature::regenerate`]; a tolerance that is not above 0 is
    /// [`ParameterError::SoftnessOutOfRange`], an index beyond the references [`ParameterError::EditsNeedOneFace`].
    ///
    /// # Cost
    /// That of [`OperationsWorld::lightest_net`].
    pub(crate) fn lightest_net(
        &self,
        ctx: &mut Regeneration<'_>,
        face: usize,
        tolerance: f64,
    ) -> Result<Option<(LightestNet, Option<Name>)>, FeatureError> {
        self.check().map_err(FeatureError::Parameter)?;
        if compare_exact(tolerance, 0.0, "a tolerance as given, checked against its range") != Ordering::Greater
            || !tolerance.is_finite()
        {
            return Err(FeatureError::Parameter(ParameterError::SoftnessOutOfRange {
                value: tolerance,
            }));
        }
        let resolved = self.resolved(ctx)?;
        let of_reference = ctx.resolve_faces(face..(face + 1).min(self.parameters.faces.len()))?;
        let [chosen] = of_reference[..] else {
            return Err(FeatureError::Parameter(ParameterError::EditsNeedOneFace {
                count: of_reference.len(),
            }));
        };
        let world = ctx.state().world();
        let found = world.lightest_net(chosen, &resolved.spec, tolerance);
        let found = found.map_err(|error| self.failure(ctx, &resolved, error))?;
        Ok(found.map(|net| (net, world.edge_name(net.direction))))
    }

    /// The checks, the resolution and the operation of [`FreeformFeature::regenerate`].
    fn rebuilt(&self, ctx: &mut Regeneration<'_>) -> Result<(FreeformReport, Resolved), FeatureError> {
        self.check().map_err(FeatureError::Parameter)?;
        let resolved = self.resolved(ctx)?;
        let spec = &resolved.spec;
        let creator = ctx.creator().clone();
        let input = ctx.input();
        let report = ctx
            .operation(OperationKind::Freeform, |world| {
                let report = world.freeform(spec)?;
                for &sheet in &report.sheets {
                    world.body_mut(sheet).set_name(creator.created(Token::Body, Vec::new()));
                }
                for cut in &report.cuts {
                    let named = |name: Option<Name>| name.expect("the Faces and Vertices of the input have names");
                    let mut after = vec![named(input.world().face_name(cut.face))];
                    after.extend(cut.jumps.iter().map(|&vertex| named(input.world().vertex_name(vertex))));
                    let name = creator.created(Token::SplitLine, after);
                    world.edge_mut(cut.edge).set_name(name);
                }
                Ok(report)
            })
            .map_err(|error| self.failure(ctx, &resolved, error))?;
        let mut warnings = Vec::new();
        let world = ctx.state().world();
        let unused = report.unused.iter().filter_map(|&edge| world.edge_name(edge));
        warnings.extend(unused.map(|edge| FeatureWarning::ConditionUnused { edge }));
        warnings.extend(report.faces.iter().filter_map(|face| {
            let EdgeMiss {
                edge,
                gap,
                most,
                jumps_both_ways,
            } = face.off?;
            Some(FeatureWarning::TakenOff {
                face: world.face_name(face.face)?,
                edge: world.edge_name(edge)?,
                gap,
                most,
                jumps_both_ways,
            })
        }));
        // An Edge between two rebuilt Faces stands in the reports of both, alike. One along which a Face came off is told
        // with that Face.
        let mut conditions: BTreeMap<EdgeId, &FreeformEdge> = report
            .faces
            .iter()
            .flat_map(|face| face.edges.iter().map(|edge| (edge.edge, edge)))
            .collect();
        let off = report.faces.iter().filter(|face| face.off.is_some());
        for edge in off.flat_map(|face| &face.edges) {
            conditions.remove(&edge.edge);
        }
        for (&id, condition) in &conditions {
            let (Some(missed), Some(edge)) = (condition.missed.first(), world.edge_name(id)) else {
                continue;
            };
            warnings.push(match condition.corner {
                Some(angle) if missed.order == Continuity::G1 => FeatureWarning::CornerOffTangent { edge, angle },
                _ => FeatureWarning::ContinuityMissed {
                    edge,
                    order: missed.order,
                    measured: missed.value,
                },
            });
        }
        let bound = report.faces.iter().filter(|face| face.bound.iter().all(|&bound| bound));
        warnings.extend(bound.filter_map(|face| {
            Some(FeatureWarning::NetBound {
                face: world.face_name(face.face)?,
            })
        }));
        for face in &report.faces {
            let entries = resolved.entries.get(&face.face).into_iter().flatten();
            for (&index, entry) in entries.zip(&face.entries) {
                if entry.replaced {
                    warnings.push(FeatureWarning::EditsReplaced { entry: index });
                }
                if !entry.moved.is_empty() && entry.moved.iter().all(|&point| face.bound[point]) {
                    warnings.push(FeatureWarning::EditsBound { entry: index });
                }
            }
        }
        for warning in warnings {
            ctx.warn(warning);
        }
        Ok((report, resolved))
    }

    /// The Edges of the Faces of the feature with their conditions ([`OperationsWorld::freeform_edges`]) and names,
    /// before anything is rebuilt: also where the rebuild fails. What does not resolve is left out: an Edge has no
    /// condition of a reference that is lost, and the net no direction or corners.
    ///
    /// # Cost
    /// That of [`OperationsWorld::freeform_edges`].
    pub(crate) fn edges(&self, ctx: &mut Regeneration<'_>) -> Vec<(FreeformEdgeChoice, Option<Name>)> {
        let parameters = &self.parameters;
        let mut faces: Vec<FaceId> = Vec::new();
        for index in 0..parameters.faces.len() {
            for face in ctx.resolve_faces(index..index + 1).unwrap_or_default() {
                if !faces.contains(&face) {
                    faces.push(face);
                }
            }
        }
        let mut index = parameters.faces.len();
        let mut next = || {
            index += 1;
            index - 1
        };
        let mut spec = FreeformSpec::new(faces, parameters.space);
        spec.direction = parameters.direction.as_ref().and_then(|_| one_edge(ctx, next()).ok());
        if !parameters.corners.is_empty() {
            let at: Vec<usize> = parameters.corners.iter().map(|_| next()).collect();
            let at = <[usize; FREEFORM_CORNERS]>::try_from(at).ok();
            spec.corners = at.and_then(|at| corners(ctx, at).ok());
        }
        for condition in &parameters.edges {
            let Ok((edges, joint)) = asked(ctx, &mut next, condition) else {
                continue;
            };
            for edge in edges {
                spec.conditions.insert(edge, condition.condition);
                spec.joints.insert(edge, joint);
            }
        }
        let world = ctx.state().world();
        let choices = world.freeform_edges(&spec).into_iter();
        choices.map(|choice| (choice, world.edge_name(choice.edge))).collect()
    }

    /// The checks of the parameters (step 1 of [`FreeformFeature::regenerate`]).
    fn check(&self) -> Result<(), ParameterError> {
        let parameters = &self.parameters;
        match parameters.space {
            FreeformSpace::Fixed(space) => check_space(space)?,
            FreeformSpace::Tolerance { degree, tolerance } => {
                check_degree(degree)?;
                check_net_tolerance(tolerance)?;
            }
        }
        if !in_range(parameters.softness, Some(0.0)) {
            return Err(ParameterError::SoftnessOutOfRange {
                value: parameters.softness,
            });
        }
        if ![0, FREEFORM_CORNERS].contains(&parameters.corners.len()) {
            return Err(ParameterError::CornersNotFour {
                count: parameters.corners.len(),
            });
        }
        for (condition, joint) in parameters.edges.iter().enumerate() {
            let positive = compare_exact(joint.tension, 0.0, "a tension as given, checked against its range");
            let tension = joint.tension.is_finite() && positive == Ordering::Greater;
            if !tension || !joint.fullness.is_finite() {
                let value = if tension { joint.fullness } else { joint.tension };
                return Err(ParameterError::JointOutOfRange { condition, value });
            }
        }
        for (entry, e) in parameters.edits.iter().enumerate() {
            self.check_move(entry, e)?;
        }
        for (k, FreeformLayer { face, layer }) in parameters.layers.iter().enumerate() {
            check_space(layer.space)?;
            let [nu, nv] = layer.space.counts();
            let given = &layer.displacements;
            let valid = *face < parameters.faces.len()
                && given.len() == nu * nv
                && given.iter().all(|d| d.is_finite())
                && parameters.layers[..k].iter().all(|other| other.face != *face);
            if !valid {
                return Err(ParameterError::InvalidLayer { layer: k });
            }
        }
        for (stroke, s) in parameters.strokes.iter().enumerate() {
            let valid = match s {
                FreeformStroke::Move(entry) => self.check_move(stroke, entry).is_ok(),
                FreeformStroke::Transform(transform) => self.can_transform(transform),
                FreeformStroke::Even {
                    face,
                    space,
                    points,
                    share,
                    ..
                } => {
                    let to_one = compare_exact(*share, 1.0, "a share as given, checked against its range");
                    *face < parameters.faces.len()
                        && parameters.net_space(*face) == Some(*space)
                        && outside(*space, points).is_none()
                        && in_range(*share, Some(0.0))
                        && to_one != Ordering::Greater
                }
            };
            if !valid {
                return Err(ParameterError::InvalidStroke { stroke });
            }
        }
        Ok(())
    }

    /// Whether the turn or scaling `t` names a Face and control points of its net, and its numbers are in their ranges.
    fn can_transform(&self, t: &FreeformTransform) -> bool {
        let named = [t.at].into_iter().chain(t.centre);
        t.face < self.parameters.faces.len()
            && self.parameters.net_space(t.face) == Some(t.space)
            && !t.points.is_empty()
            && outside(t.space, &t.points).is_none()
            && named.into_iter().all(|point| outside(t.space, &[point]).is_none())
            && in_range(t.radius, Some(0.0))
            && match t.motion {
                FreeformMotion::Turn { angle, .. } => in_range(angle, None),
                FreeformMotion::Scale { factor, .. } => in_range(factor, Some(0.0)),
            }
    }

    /// The checks of the move `e`, the entry or stroke `entry`.
    fn check_move(&self, entry: usize, e: &FreeformEntry) -> Result<(), ParameterError> {
        check_space(e.space)?;
        if e.face >= self.parameters.faces.len() {
            return Err(ParameterError::EditsNeedOneFace { count: 0 });
        }
        if e.points.is_empty() {
            return Err(ParameterError::EntryWithoutPoints { entry });
        }
        if let Some(point) = outside(e.space, &e.points) {
            return Err(ParameterError::EntryPointOutside { entry, point });
        }
        if !in_range(e.radius, Some(0.0)) {
            return Err(ParameterError::RadiusOutOfRange { entry, value: e.radius });
        }
        Ok(())
    }

    /// The resolution of the references into the input of the operation (step 2 of [`FreeformFeature::regenerate`]).
    fn resolved(&self, ctx: &mut Regeneration<'_>) -> Result<Resolved, FeatureError> {
        let parameters = &self.parameters;
        let one_of = |faces: &[FaceId]| match faces {
            [face] => Ok(*face),
            _ => Err(FeatureError::Parameter(ParameterError::EditsNeedOneFace {
                count: faces.len(),
            })),
        };
        let mut of_references = Vec::with_capacity(parameters.faces.len());
        let mut faces: Vec<FaceId> = Vec::new();
        for index in 0..parameters.faces.len() {
            let found = ctx.resolve_faces(index..index + 1)?;
            faces.extend(
                found
                    .iter()
                    .filter(|face| !of_references.iter().flatten().any(|f| f == *face)),
            );
            of_references.push(found);
        }
        let mut index = parameters.faces.len();
        let mut next = || {
            index += 1;
            index - 1
        };
        let direction = match &parameters.direction {
            Some(_) => Some(one_edge(ctx, next())?),
            None => None,
        };
        let corners = match parameters.corners.is_empty() {
            true => None,
            false => {
                one_of(&faces)?;
                Some(corners(ctx, [next(), next(), next(), next()])?)
            }
        };
        let (mut conditions, mut joints) = (BTreeMap::new(), BTreeMap::new());
        for condition in &parameters.edges {
            let (edges, joint) = asked(ctx, &mut next, condition)?;
            for edge in edges {
                conditions.insert(edge, condition.condition);
                joints.insert(edge, joint);
            }
        }
        let mut edits: BTreeMap<FaceId, FreeformFaceEdits> = BTreeMap::new();
        let mut entries: BTreeMap<FaceId, Vec<usize>> = BTreeMap::new();
        for (k, entry) in parameters.edits.iter().enumerate() {
            let moved = resolved_move(ctx, &mut next, entry)?;
            if entry.enabled {
                let face = one_of(&of_references[entry.face])?;
                entries.entry(face).or_default().push(k);
                edits.entry(face).or_default().entries.push(moved);
            }
        }
        for (k, layer) in parameters.layers.iter().enumerate() {
            let own = edits.entry(one_of(&of_references[layer.face])?).or_default();
            if own.layer.replace(layer.layer.clone()).is_some() {
                // Two references to one Face, each with a layer.
                return Err(FeatureError::Parameter(ParameterError::InvalidLayer { layer: k }));
            }
        }
        let mirror = parameters
            .symmetric
            .as_ref()
            .map(|choice| mirror_about(ctx, &mut next, choice))
            .transpose()?;
        for stroke in &parameters.strokes {
            let made = match stroke {
                FreeformStroke::Move(entry) => {
                    let moved = resolved_move(ctx, &mut next, entry)?;
                    EditStroke::Move(EditEntry {
                        mirror: moved.mirror.or(mirror),
                        ..moved
                    })
                }
                FreeformStroke::Transform(transform) => EditStroke::Transform(EditTransform {
                    space: transform.space,
                    nodes: transform.points.clone(),
                    frame: resolved_frame(ctx, &mut next, &transform.frame)?,
                    at: transform.at,
                    centre: transform.centre,
                    motion: transform.motion.of_net(),
                    radius: transform.radius,
                    mirror,
                }),
                FreeformStroke::Even {
                    space,
                    points,
                    part,
                    share,
                    ..
                } => EditStroke::Even {
                    space: *space,
                    nodes: points.clone(),
                    part: *part,
                    share: *share,
                },
            };
            edits
                .entry(one_of(&of_references[stroke.face()])?)
                .or_default()
                .strokes
                .push(made);
        }
        let mut kept = BTreeMap::new();
        for (index, own) in of_references.iter().enumerate() {
            if let (Some(space), [face]) = (parameters.net_space(index), &own[..]) {
                kept.insert(*face, space);
            }
        }
        Ok(Resolved {
            spec: FreeformSpec {
                faces,
                space: parameters.space,
                direction,
                corners,
                conditions,
                joints,
                softness: parameters.softness,
                edits,
                kept,
                split: parameters.split,
            },
            entries,
            of_references,
        })
    }

    /// The failure of the feature for an error of the operation: the Face or the Edge it names, its entry the index
    /// of the entry of the feature.
    fn failure(&self, ctx: &Regeneration<'_>, resolved: &Resolved, error: FreeformError) -> FeatureError {
        let world = ctx.state().world();
        // A stroke that is not symmetric stands behind the entries: it is named as the entry it would become.
        let entry_of = |face: FaceId, entry: usize| {
            let own = resolved.entries.get(&face).and_then(|entries| entries.get(entry));
            own.copied().unwrap_or(self.parameters.edits.len())
        };
        let (error, object) = match error {
            FreeformError::NoChart { face, .. }
            | FreeformError::DirectionAmbiguous { face }
            | FreeformError::EditsOnPieces { face } => (error, world.face_name(face)),
            FreeformError::NotConverged { face }
            | FreeformError::CornersNotOnFace { face }
            | FreeformError::LayerFolds { face }
            | FreeformError::ToleranceNotReached { face, .. }
            | FreeformError::NetNotOrdered { face, .. }
            | FreeformError::SidesNotOrdered { face }
            | FreeformError::Crosses { face, .. } => (error, world.face_name(face)),
            FreeformError::Folds { face, entry } => (
                FreeformError::Folds {
                    face,
                    entry: entry.map(|entry| entry_of(face, entry)),
                },
                world.face_name(face),
            ),
            FreeformError::NotSymmetric { face, entry } => (
                FreeformError::NotSymmetric {
                    face,
                    entry: entry_of(face, entry),
                },
                world.face_name(face),
            ),
            FreeformError::DirectionNotOnFace { edge }
            | FreeformError::FreeOnSharedEdge { edge }
            | FreeformError::NoCommonTangentPlane { edge }
            | FreeformError::NoTarget { edge }
            | FreeformError::EdgeFolds { edge, .. }
            | FreeformError::EndsDiffer { edge, .. }
            | FreeformError::EdgeOff { edge, .. }
            | FreeformError::ContinuityMissed { edge, .. }
            | FreeformError::CornerOffTangent { edge, .. }
            | FreeformError::TargetRefused { edge, .. } => (error, world.edge_name(edge)),
        };
        let other = match error {
            FreeformError::Crosses { other, .. } => world.face_name(other),
            FreeformError::EdgeFolds { face, .. } | FreeformError::EndsDiffer { face, .. } => world.face_name(face),
            FreeformError::TargetRefused { target, .. } => world.edge_name(target),
            _ => None,
        };
        FeatureError::Operation(OperationFailure {
            operation: OperationKind::Freeform,
            error: OperationError::Freeform(error),
            objects: object.into_iter().chain(other).collect(),
            position: None,
        })
    }
}

/// The Vertices the references number `at` resolve to with [`Need::One`].
fn corners(
    ctx: &mut Regeneration<'_>,
    at: [usize; FREEFORM_CORNERS],
) -> Result<[VertexId; FREEFORM_CORNERS], FeatureError> {
    let mut corner = |index| match ctx.resolve(index, EntityKind::Vertex, Need::One)?.hits[0] {
        Located::Vertex(vertex) => Ok(vertex),
        other => panic!("a reference to a vertex resolves to vertices, not {other:?}"),
    };
    let [a, b, c, d] = at;
    Ok([corner(a)?, corner(b)?, corner(c)?, corner(d)?])
}

/// The Edges `condition` is asked for and the joint it asks there, its references resolved at the indices `next` gives:
/// as many are taken where one does not resolve.
fn asked(
    ctx: &mut Regeneration<'_>,
    next: &mut impl FnMut() -> usize,
    condition: &FreeformCondition,
) -> Result<(Vec<EdgeId>, EdgeJoint), FeatureError> {
    let at = next();
    let target = condition.target.as_ref().map(|target| (next(), target.part));
    let edges = ctx.resolve_edges(at..at + 1)?;
    let target = match target {
        Some((at, part)) => Some(JointTarget {
            edge: one_edge(ctx, at)?,
            part: Some(part),
        }),
        None => None,
    };
    let joint = EdgeJoint {
        target,
        tension: condition.tension,
        fullness: condition.fullness,
        blend: condition.blend,
    };
    Ok((edges, joint))
}

/// The Edge reference number `index` resolves to with [`Need::One`].
fn one_edge(ctx: &mut Regeneration<'_>, index: usize) -> Result<EdgeId, FeatureError> {
    match ctx.resolve(index, EntityKind::Edge, Need::One)?.hits[0] {
        Located::Edge(edge) => Ok(edge),
        other => panic!("a reference to an edge resolves to edges, not {other:?}"),
    }
}

/// The frame of the plane `choice`, a reference resolved at the index `next` gives.
fn frame_of(
    ctx: &mut Regeneration<'_>,
    next: &mut impl FnMut() -> usize,
    choice: &PlaneChoice,
) -> Result<Frame, FeatureError> {
    let at = choice.reference().map(|_| next());
    let input = ctx.input();
    let resolve = |_: &_| ctx.resolve_among(at.expect("a plane that is a reference"), &PlaneChoice::KINDS, Need::One);
    choice.chosen(input, resolve).map(|chosen| chosen.frame(false))
}

/// The mirror about the plane `choice`, a reference resolved at the index `next` gives.
fn mirror_about(
    ctx: &mut Regeneration<'_>,
    next: &mut impl FnMut() -> usize,
    choice: &PlaneChoice,
) -> Result<Mirror, FeatureError> {
    let frame = frame_of(ctx, next, choice)?;
    Ok(Mirror {
        origin: frame.origin(),
        normal: frame.z(),
    })
}

/// The axes of the operation for `frame`, its plane resolved at the index `next` gives.
fn resolved_frame(
    ctx: &mut Regeneration<'_>,
    next: &mut impl FnMut() -> usize,
    frame: &FreeformFrame,
) -> Result<EditFrame, FeatureError> {
    let plane = match frame {
        FreeformFrame::World => return Ok(EditFrame::World),
        FreeformFrame::Surface => return Ok(EditFrame::Surface),
        FreeformFrame::Rows => return Ok(EditFrame::Rows),
        FreeformFrame::Axes { x, y } => {
            Frame::new(Vec3::ZERO, x.cross(*y), *x).expect("the directions of a frame are not parallel")
        }
        FreeformFrame::Plane(choice) => frame_of(ctx, next, choice)?,
    };
    Ok(EditFrame::Plane {
        x: plane.x(),
        y: plane.y(),
        normal: plane.z(),
    })
}

/// The input of the operation for the move `entry`, its planes resolved at the indices `next` gives.
fn resolved_move(
    ctx: &mut Regeneration<'_>,
    next: &mut impl FnMut() -> usize,
    entry: &FreeformEntry,
) -> Result<EditEntry, FeatureError> {
    let frame = resolved_frame(ctx, next, &entry.frame)?;
    let mirror = match &entry.symmetric {
        Some(choice) => Some(mirror_about(ctx, next, choice)?),
        None => None,
    };
    Ok(EditEntry {
        space: entry.space,
        nodes: entry.points.clone(),
        frame,
        offset: entry.offset,
        radius: entry.radius,
        mirror,
    })
}
