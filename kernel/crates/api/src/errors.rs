//! The errors of the kernel on the wire: the one mapping of every error enum to an [`ErrorView`], and the requests a
//! session refuses as a whole ([`Refusal`]) to a [`RequestError`].
//!
//! # The code
//!
//! The code of an error is the path of its variants, outer to inner, joined by dots: each enum appends the name of
//! its variant and the enum inside it continues the path. The first segment names the kind of failure as the feature
//! reports it (`Parameter`, `Reference`, `Operation`, `Sketch`, `Check`), or `Internal` for a bug, `Reorder` for a
//! feature that cannot move, `Expression` for an expression without a value of its number, `Variable` for an error of
//! the table of variables. Examples: `Parameter.LengthNotPositive`, `Operation.Profile.GapAtCorner`,
//! `Internal.InvalidId`. The segments are the identifiers of the kernel's variants, so the UI's translations are keyed
//! by what the kernel names.
//!
//! The data follow the fields of the variants, outer to inner: names go to `objects`, numbers (indices, lengths,
//! angles) to `numbers`, a point in space to `position`. Every enum describes itself in [`Coded::describe`], so the
//! convention is written once and every error follows it.

use pm_analysis::MeasureError;
use pm_assembly::{AssemblyError, BuildFailure, Malformed, MateError, MateParameterError, Moved};
use pm_errors::{BugKind, BugPayload};
use pm_exchange::{ImportCell, StepError, StepWriteError, StlWriteError};
use pm_expression::{ExpressionError, Operation, Quantity, VariableError};
use pm_face_algorithms::{LineCrossingError, NoSides};
use pm_features::{
    BugReport, CheckError, CheckFailure, CurveFailure, DriverRefusal, FeatureError,
    FeatureParameter as KernelParameter, FeatureWarning, HoleMeasure, ImportFailure, LookError, OperationError,
    OperationFailure, ParameterError, ReferenceError, ReorderError, SubdFailure, VariableRefusal,
};
use pm_font::{FontError, MAX_FONT_BYTES};
use pm_fwpart::{Cause, Stop, TranslationError};
use pm_geometric_algorithms::{IntersectionError, MeowFailure};
use pm_geometry::{Continuity, JOINT_LIMITS};
use pm_naming::{Name, NameError};
use pm_numerics::{LINEAR_RESOLUTION, Vec3};
use pm_operations::{
    BandError, BesideEnd, BlendError, BlendUnsupported, BooleanError, ClosedGap, ExtendError, FREEFORM_MAX_SPANS,
    FreeformError, GapClosing, GroupError, ImportError, KnitError, LoftError, MeowError, NetFailure, NoChartReason,
    OffsetFacesError, OpenEnd, ParameterCutError, PatchError, PipeCutError, PlanarError, ProfileError, RebuildError,
    SkinError, SweepEnd, SweepError, TargetReason, ThickenError, Undecided,
};
use pm_protocol::error::RequestError;
use pm_protocol::subd::SubdErrorView;
use pm_protocol::{ErrorView, PROTOCOL_VERSION};
use pm_sketch::{MAX_POLYGON_SIDES, MIN_POLYGON_SIDES, SketchError, ValueRange};
use pm_topology::ImageError;

use crate::form::wire_parameter;
use crate::interference::InterferenceRefusal;
use crate::names::NameTable;

/// Percent per share: a unit conversion.
const PERCENT: f64 = 100.0;

/// The name of a level of continuity in a code, and the value `measured` of it ([`pm_analysis::MissedOrder::value`]) as
/// the user reads it: a gap in mm, an angle in degrees, a relative difference of curvatures or of their rates in percent.
fn level_number(level: Continuity, measured: f64) -> (&'static str, f64) {
    match level {
        Continuity::G0 => ("G0", measured),
        Continuity::G1 => ("G1", measured.to_degrees()),
        Continuity::G2 => ("G2", measured * PERCENT),
        Continuity::G3 => ("G3", measured * PERCENT),
    }
}

/// The code and the data of an error while it is described.
#[derive(Debug, Default)]
pub struct ErrorData {
    segments: Vec<&'static str>,
    objects: Vec<Name>,
    numbers: Vec<f64>,
    position: Option<Vec3>,
}

impl ErrorData {
    /// The data of an error as it describes itself.
    fn of(error: &impl Coded) -> ErrorData {
        let mut data = ErrorData::default();
        error.describe(&mut data);
        data
    }

    /// Appends a segment of the code.
    fn segment(&mut self, segment: &'static str) -> &mut ErrorData {
        self.segments.push(segment);
        self
    }

    /// Appends objects.
    fn objects<'a>(&mut self, names: impl IntoIterator<Item = &'a Name>) -> &mut ErrorData {
        self.objects.extend(names.into_iter().cloned());
        self
    }

    /// Appends a number.
    fn number(&mut self, value: f64) -> &mut ErrorData {
        self.numbers.push(value);
        self
    }

    /// Appends an index as a number ([`index_number`]).
    fn index(&mut self, index: usize) -> &mut ErrorData {
        self.numbers.push(index_number(index));
        self
    }
}

/// An error of the kernel that describes itself for the wire by the convention of the module.
pub trait Coded {
    /// Appends the segment of the variant and its data, then those of the error inside it.
    fn describe(&self, data: &mut ErrorData);
}

/// The wire form of an error; its objects are numbered in `names`.
///
/// # Cost
/// O(segments + objects + numbers), plus the numbering of new names.
pub fn error_view(error: &impl Coded, names: &mut NameTable) -> ErrorView {
    let data = ErrorData::of(error);
    ErrorView {
        code: data.segments.join("."),
        objects: names.ids(&data.objects),
        numbers: data.numbers,
        position: data.position.map(<[f64; 3]>::from),
    }
}

impl Coded for FeatureError {
    fn describe(&self, data: &mut ErrorData) {
        match self {
            FeatureError::Parameter(error) => {
                data.segment("Parameter");
                error.describe(data);
            }
            FeatureError::Reference(index, error) => {
                data.segment("Reference");
                error.describe(data);
                data.index(*index);
            }
            FeatureError::Operation(failure) => failure.describe(data),
            FeatureError::Sketch(error) => error.describe(data),
            FeatureError::Check(failure) => failure.describe(data),
            FeatureError::Optimization(failure) => {
                use pm_features::optimization::solver::Failure;
                data.segment("Optimization").segment(match failure {
                    Failure::Solid => "Solid",
                    Failure::ForeignFace => "ForeignFace",
                    Failure::Direction => "Direction",
                    Failure::Material => "Material",
                    Failure::Quantity => "Quantity",
                    Failure::Resolution => "Resolution",
                    Failure::Shapes => "Shapes",
                    Failure::Conflict => "Conflict",
                    Failure::Fixture => "Fixture",
                    Failure::Load => "Load",
                    Failure::FlatFace => "FlatFace",
                    Failure::Circle => "Circle",
                    Failure::Disconnected => "Disconnected",
                    Failure::Equilibrium => "Equilibrium",
                    Failure::Convergence => "Convergence",
                    Failure::Mass => "Mass",
                    Failure::Stress => "Stress",
                    Failure::Displacement => "Displacement",
                    Failure::Unsupported => "Unsupported",
                    Failure::Region => "Region",
                    Failure::Surface => "Surface",
                });
            }
            FeatureError::Subd(failure) => {
                data.segment("Subd");
                failure.describe(data);
            }
            FeatureError::Import(failure) => {
                data.segment("Import");
                failure.describe(data);
            }
            FeatureError::Curve(failure) => {
                data.segment("Curve");
                failure.describe(data);
            }
            FeatureError::Internal(report) => report.describe(data),
            // The copy and the seed feature first, then the error of the seed feature there, so that the UI tells
            // where the error of the seed feature arose and words it as it words the error of any feature.
            FeatureError::Instance { index, feature, error } => {
                match index {
                    Some((first, second)) => data
                        .segment("Instance")
                        .objects([feature])
                        .number(f64::from(*first))
                        .number(f64::from(*second)),
                    None => data.segment("Image").objects([feature]),
                };
                error.describe(data);
            }
        }
    }
}

/// `Step` with the error of the reader, `Invalid` with the index of the body in the file and the number of findings of
/// the check.
impl Coded for ImportFailure {
    fn describe(&self, data: &mut ErrorData) {
        match self {
            ImportFailure::Step(error) => {
                data.segment("Step");
                error.describe(data);
            }
            ImportFailure::Invalid { body, findings } => {
                data.segment("Invalid").index(*body).index(findings.len());
            }
        }
    }
}

/// The number of the instance of the file where the reader names one (`Missing`, `Malformed`, `Unsupported`,
/// `Nurbs`), the byte offset of a `Syntax` error; the texts for the developer are not on the wire.
impl Coded for StepError {
    fn describe(&self, data: &mut ErrorData) {
        match self {
            StepError::Syntax(error) => {
                data.segment("Syntax").index(error.offset);
            }
            StepError::Missing(instance) => {
                data.segment("Missing").number(instance_number(*instance));
            }
            StepError::Malformed(instance, _) => {
                data.segment("Malformed").number(instance_number(*instance));
            }
            StepError::Unsupported(instance, _) => {
                data.segment("Unsupported").number(instance_number(*instance));
            }
            StepError::Units(_) => {
                data.segment("Units");
            }
            StepError::NoBody => {
                data.segment("NoBody");
            }
            StepError::Nurbs(instance, _) => {
                data.segment("Nurbs").number(instance_number(*instance));
            }
            StepError::Import(error) => {
                data.segment("Import");
                error.describe(data);
            }
        }
    }
}

/// The index of the edge, face or vertex in the boundary description of the file, and a measured distance or deviation
/// after it; `OutOfTolerance` with the kind of the object as a segment of its own.
impl Coded for ImportError {
    fn describe(&self, data: &mut ErrorData) {
        match self {
            ImportError::VertexOffCurve { edge, distance } => {
                data.segment("VertexOffCurve").index(*edge).number(*distance);
            }
            ImportError::EmptyEdge(edge) => {
                data.segment("EmptyEdge").index(*edge);
            }
            ImportError::UnsupportedCurve(edge) => {
                data.segment("UnsupportedCurve").index(*edge);
            }
            ImportError::UnsupportedSurface(face) => {
                data.segment("UnsupportedSurface").index(*face);
            }
            ImportError::Seam(face) => {
                data.segment("Seam").index(*face);
            }
            ImportError::NonManifold(edge) => {
                data.segment("NonManifold").index(*edge);
            }
            ImportError::Fit { face, .. } => {
                data.segment("Fit").index(*face);
            }
            ImportError::Unbounded(face) => {
                data.segment("Unbounded").index(*face);
            }
            ImportError::OutsideModel { coordinate } => {
                data.segment("OutsideModel")
                    .number(*coordinate)
                    .number(pm_numerics::MODEL_EXTENT);
            }
            ImportError::OutOfTolerance { cell, deviation } => {
                let (kind, index) = match cell {
                    ImportCell::Body(i) => ("Body", i),
                    ImportCell::Face(i) => ("Face", i),
                    ImportCell::Edge(i) => ("Edge", i),
                    ImportCell::Vertex(i) => ("Vertex", i),
                };
                data.segment("OutOfTolerance")
                    .segment(kind)
                    .index(*index)
                    .number(*deviation);
            }
        }
    }
}

/// The number of an instance of a STEP file as a number of the data of an error. The numbers of a file a model is read
/// from lie far below 2⁵³, where `f64` stops being exact.
fn instance_number(instance: u64) -> f64 {
    instance as f64
}

/// The places of `TurnsBack`, `SourceAlongDirection`, `ProjectionSeveral` and `ProjectionBranches` are the position of
/// the error, which the preview marks; the number of chains of `ProjectionSeveral` is its number.
impl Coded for CurveFailure {
    fn describe(&self, data: &mut ErrorData) {
        match self {
            CurveFailure::TurnsBack { at } => {
                data.segment("TurnsBack");
                data.position = Some(*at);
            }
            CurveFailure::NotAChain { curves } => {
                data.segment("NotAChain").objects(curves);
            }
            CurveFailure::NotOneChain { chains } => {
                data.segment("NotOneChain").objects(chains);
            }
            CurveFailure::ProjectionNoDirection { sources } => {
                data.segment("ProjectionNoDirection").objects(sources);
            }
            CurveFailure::SourceAlongDirection { source, at } => {
                data.segment("SourceAlongDirection").objects([source]);
                data.position = Some(*at);
            }
            CurveFailure::SourceImageOverlaps { sources } => {
                data.segment("SourceImageOverlaps").objects(sources);
            }
            CurveFailure::ProjectionMisses => {
                data.segment("ProjectionMisses");
            }
            CurveFailure::ProjectionSeveral { faces, count, at } => {
                data.segment("ProjectionSeveral").objects(faces).index(*count);
                data.position = Some(*at);
            }
            CurveFailure::ProjectionBranches { faces, at } => {
                data.segment("ProjectionBranches").objects(faces);
                data.position = Some(*at);
            }
            CurveFailure::FaceOnProjection { face, source } => {
                data.segment("FaceOnProjection").objects([face, source]);
            }
            CurveFailure::ProjectionFailed { faces } => {
                data.segment("ProjectionFailed").objects(faces);
            }
            CurveFailure::NoInput => {
                data.segment("NoInput");
            }
            CurveFailure::DegreeOutOfRange {
                degree,
                lowest,
                highest,
            } => {
                data.segment("DegreeOutOfRange")
                    .number(f64::from(*degree))
                    .number(f64::from(*lowest))
                    .number(f64::from(*highest));
            }
            CurveFailure::CountOutOfRange { count, fewest, most } => {
                data.segment("CountOutOfRange")
                    .number(f64::from(*count))
                    .number(f64::from(*fewest))
                    .number(f64::from(*most));
            }
            CurveFailure::ToleranceBelowResolution { tolerance } => {
                data.segment("ToleranceBelowResolution").number(*tolerance);
            }
            CurveFailure::TangentNotHeld { end } => {
                data.segment("TangentNotHeld").index(*end);
            }
            CurveFailure::RebuildFailed => {
                data.segment("RebuildFailed");
            }
            CurveFailure::WeightNotPositive { index } => {
                data.segment("WeightNotPositive").index(*index);
            }
            CurveFailure::EditedCurveSingular { at } => {
                data.segment("EditedCurveSingular");
                data.position = Some(*at);
            }
        }
    }
}

impl Coded for SubdFailure {
    fn describe(&self, data: &mut ErrorData) {
        match self {
            SubdFailure::Fold { faces } => {
                data.segment("Fold").objects(faces);
            }
            SubdFailure::Degenerate { faces } => {
                data.segment("Degenerate").objects(faces);
            }
            SubdFailure::ZeroVolume { face } => {
                data.segment("ZeroVolume").objects([face]);
            }
            SubdFailure::FanUnsupported { vertex } => {
                data.segment("FanUnsupported").objects([vertex]);
            }
            SubdFailure::NotAChain { curves } => {
                data.segment("NotAChain").objects(curves);
            }
            SubdFailure::NotOneChain { chains } => {
                data.segment("NotOneChain").objects(chains);
            }
            SubdFailure::NoFaceBeside { target } => {
                data.segment("NoFaceBeside").objects([target]);
            }
            SubdFailure::FaceWithoutSides { face, reason } => {
                let (variant, number) = match *reason {
                    NoSides::Corners(count) => ("FaceCorners", Some(count)),
                    NoSides::RimCorners(count) => ("FaceRimCorners", Some(count)),
                    NoSides::Loops(count) => ("FaceLoops", Some(count)),
                    NoSides::Rings => ("FaceRings", None),
                };
                data.segment(variant).objects([face]);
                if let Some(count) = number {
                    data.number(count as f64);
                }
            }
            SubdFailure::MatchChainGone { index, vertices } => {
                data.segment("MatchChainGone").objects(vertices).index(*index);
            }
            SubdFailure::Match { index, error, elements } => {
                data.segment("Match");
                let (variant, parameter) = crate::subd_errors::cage_error_code(error);
                data.segment(variant);
                if let Some(parameter) = parameter {
                    data.segment(parameter);
                }
                data.objects(elements).index(*index);
                for number in error.numbers() {
                    data.number(number);
                }
            }
        }
    }
}

impl Coded for ParameterError {
    fn describe(&self, data: &mut ErrorData) {
        match self {
            ParameterError::ProfileIsPath(region) => {
                data.segment("ProfileIsPath").objects([region]);
            }
            ParameterError::ProfileInSpace(sketch) => {
                data.segment("ProfileInSpace").objects([sketch]);
            }
            ParameterError::ProfileFromDifferentSketches(sketches) => {
                data.segment("ProfileFromDifferentSketches").objects(sketches);
            }
            ParameterError::EndInSketchPlane { vertex } => {
                data.segment("EndInSketchPlane").objects([vertex]);
            }
            ParameterError::EndOnWrongSide { vertex, distance } => {
                data.segment("EndOnWrongSide").objects([vertex]).number(*distance);
            }
            ParameterError::EndPlaneAlongDirection => {
                data.segment("EndPlaneAlongDirection");
            }
            ParameterError::EndTrimsSurface => {
                data.segment("EndTrimsSurface");
            }
            ParameterError::EndNotForShape => {
                data.segment("EndNotForShape");
            }
            ParameterError::ToleranceAboveBound { tolerance, bound } => {
                data.segment("ToleranceAboveBound").number(*tolerance).number(*bound);
            }
            ParameterError::SurfaceCrossesItself => {
                data.segment("SurfaceCrossesItself");
            }
            ParameterError::DraftAngleOutOfRange { angle } => {
                data.segment("DraftAngleOutOfRange").number(*angle);
            }
            ParameterError::DraftOnSurface => {
                data.segment("DraftOnSurface");
            }
            ParameterError::DraftOblique => {
                data.segment("DraftOblique");
            }
            ParameterError::DirectionInSketchPlane => {
                data.segment("DirectionInSketchPlane");
            }
            ParameterError::ConicShapeOutOfRange { rho } => {
                data.segment("ConicShapeOutOfRange").number(*rho);
            }
            ParameterError::CurvatureShapeOutOfRange { shape } => {
                data.segment("CurvatureShapeOutOfRange").number(*shape);
            }
            ParameterError::EndPlaneNotAhead { distance } => {
                data.segment("EndPlaneNotAhead").number(*distance);
            }
            ParameterError::EndFaceUnsupported { face } => {
                data.segment("EndFaceUnsupported").objects([face]);
            }
            ParameterError::EndNotReached(regions) => {
                data.segment("EndNotReached").objects(regions);
            }
            ParameterError::NoBodyToGoThrough => {
                data.segment("NoBodyToGoThrough");
            }
            ParameterError::BodiesBehindSketch { distance } => {
                data.segment("BodiesBehindSketch").number(*distance);
            }
            ParameterError::LengthNotPositive { length } => {
                data.segment("LengthNotPositive").number(*length);
            }
            ParameterError::AngleNotPositive { angle } => {
                data.segment("AngleNotPositive").number(*angle);
            }
            ParameterError::AngleAboveFullTurn { angle } => {
                data.segment("AngleAboveFullTurn").number(*angle);
            }
            ParameterError::TooFewSections => {
                data.segment("TooFewSections");
            }
            ParameterError::SectionNotConnected { sketch } => {
                data.segment("SectionNotConnected").objects([sketch]);
            }
            ParameterError::ProfileOfSketchAndEdges => {
                data.segment("ProfileOfSketchAndEdges");
            }
            ParameterError::ProfileBranches(edges) => {
                data.segment("ProfileBranches").objects(edges);
            }
            ParameterError::ProfileInNoPlane => {
                data.segment("ProfileInNoPlane");
            }
            ParameterError::ProfileWithoutSide => {
                data.segment("ProfileWithoutSide");
            }
            ParameterError::ProfileAlongPath => {
                data.segment("ProfileAlongPath");
            }
            ParameterError::SectionBranches(edges) => {
                data.segment("SectionBranches").objects(edges);
            }
            ParameterError::SectionsOpenAndClosed => {
                data.segment("SectionsOpenAndClosed");
            }
            ParameterError::ThinLoft => {
                data.segment("ThinLoft");
            }
            ParameterError::StartNotOnSection => {
                data.segment("StartNotOnSection");
            }
            ParameterError::ConnectionNotOnSection { connection } => {
                data.segment("ConnectionNotOnSection").number(f64::from(*connection));
            }
            ParameterError::GuideNotCurve { guide } => {
                data.segment("GuideNotCurve").objects([guide]);
            }
            ParameterError::GuidesBranch(curves) => {
                data.segment("GuidesBranch").objects(curves);
            }
            ParameterError::PointWithGuides => {
                data.segment("PointWithGuides");
            }
            ParameterError::PointBesideOpenSections => {
                data.segment("PointBesideOpenSections");
            }
            ParameterError::DistanceNegative { distance } => {
                data.segment("DistanceNegative").number(*distance);
            }
            ParameterError::PlaneUndetermined => {
                data.segment("PlaneUndetermined");
            }
            ParameterError::CurvesInNoPlane { deviation } => {
                data.segment("CurvesInNoPlane").number(*deviation);
            }
            ParameterError::NoAxis { object } => {
                data.segment("NoAxis").objects([object]);
            }
            ParameterError::NoCurve { object } => {
                data.segment("NoCurve").objects([object]);
            }
            ParameterError::ScaleNotPositive { factor } => {
                data.segment("ScaleNotPositive").number(*factor);
            }
            ParameterError::HelixSize {
                pitch,
                height,
                revolutions,
            } => {
                data.segment("HelixSize")
                    .number(*pitch)
                    .number(*height)
                    .number(*revolutions);
            }
            ParameterError::HelixTaper { taper } => {
                data.segment("HelixTaper").number(*taper);
            }
            ParameterError::HelixRadius { radius } => {
                data.segment("HelixRadius").number(*radius);
            }
            ParameterError::ShareOutOfRange { share } => {
                data.segment("ShareOutOfRange").number(*share);
            }
            ParameterError::StrengthOutOfRange { strength } => {
                data.segment("StrengthOutOfRange").number(*strength);
            }
            ParameterError::GuidesWithThinPlate => {
                data.segment("GuidesWithThinPlate");
            }
            ParameterError::DegreeOutOfRange { value } => {
                data.segment("DegreeOutOfRange").index(*value);
            }
            ParameterError::SpansOutOfRange { value } => {
                data.segment("SpansOutOfRange").index(*value);
            }
            ParameterError::NetToleranceTooFine { value } => {
                data.segment("NetToleranceTooFine")
                    .number(*value)
                    .number(LINEAR_RESOLUTION);
            }
            ParameterError::SpansBelowCubic { degree, spans } => {
                data.segment("SpansBelowCubic").index(*degree).index(*spans);
            }
            ParameterError::RadiusOutOfRange { entry, value } => {
                data.segment("RadiusOutOfRange").index(entry + 1).number(*value);
            }
            ParameterError::SoftnessOutOfRange { value } => {
                data.segment("SoftnessOutOfRange").number(*value);
            }
            ParameterError::CornersNotFour { count } => {
                data.segment("CornersNotFour").index(*count);
            }
            ParameterError::JointOutOfRange { condition, value } => {
                data.segment("JointOutOfRange").index(condition + 1).number(*value);
            }
            ParameterError::InvalidLayer { layer } => {
                data.segment("InvalidLayer").index(layer + 1);
            }
            ParameterError::InvalidStroke { stroke } => {
                data.segment("InvalidStroke").index(stroke + 1);
            }
            ParameterError::EditsNeedOneFace { count } => {
                data.segment("EditsNeedOneFace").index(*count);
            }
            ParameterError::EntryWithoutPoints { entry } => {
                data.segment("EntryWithoutPoints").index(entry + 1);
            }
            ParameterError::EntryPointOutside { entry, point } => {
                data.segment("EntryPointOutside")
                    .index(entry + 1)
                    .index(point[0])
                    .index(point[1]);
            }
            ParameterError::LengthUnmeasured { object } => {
                data.segment("LengthUnmeasured").objects([object]);
            }
            ParameterError::NotPlanarFace { face } => {
                data.segment("NotPlanarFace").objects([face]);
            }
            ParameterError::SilhouetteUnsupported { face } => {
                data.segment("SilhouetteUnsupported").objects([face]);
            }
            ParameterError::ProjectionUnsupported { edge } => {
                data.segment("ProjectionUnsupported").objects([edge]);
            }
            ParameterError::EdgeInTwoSets { edge, sets } => {
                data.segment("EdgeInTwoSets").objects([edge]);
                for &set in sets {
                    data.index(set);
                }
            }
            ParameterError::NothingToBlend => {
                data.segment("NothingToBlend");
            }
            ParameterError::ControlWithoutValue { set, control } => {
                data.segment("ControlWithoutValue").index(*set).index(*control);
            }
            ParameterError::ControlFractionOutOfRange { fraction } => {
                data.segment("ControlFractionOutOfRange").number(*fraction);
            }
            ParameterError::ControlsCoincide { set, controls } => {
                data.segment("ControlsCoincide").index(*set);
                for &control in controls {
                    data.index(control);
                }
            }
            ParameterError::LengthNegative { length } => {
                data.segment("LengthNegative").number(*length);
            }
            ParameterError::ChamferAngleOutOfRange { angle } => {
                data.segment("ChamferAngleOutOfRange").number(*angle);
            }
            ParameterError::NotPierced { curve } => {
                data.segment("NotPierced").objects([curve]);
            }
            ParameterError::PierceTied { curve } => {
                data.segment("PierceTied").objects([curve]);
            }
            ParameterError::PierceFailed { edge, near } => {
                data.segment("PierceFailed").objects([edge]);
                data.position = Some(*near);
            }
            ParameterError::SectionFailed { face, near } => {
                data.segment("SectionFailed").objects([face]);
                data.position = Some(*near);
            }
            ParameterError::SketchOnFaces { sketch } => {
                data.segment("SketchOnFaces").objects([sketch]);
            }
            ParameterError::CopySpace { sketch } => {
                data.segment("CopySpace").objects([sketch]);
            }
            ParameterError::NotTangent { face } => {
                data.segment("NotTangent").objects([face]);
            }
            ParameterError::NoFlattening(faces) => {
                data.segment("NoFlattening").objects(faces);
            }
            ParameterError::DevelopmentsDoNotFit(paths) => {
                data.segment("DevelopmentsDoNotFit");
                for path in paths {
                    data.objects(path).index(path.len());
                }
            }
            ParameterError::NoSmoothCover { face, point } => {
                data.segment("NoSmoothCover").objects([face]);
                data.position = Some(*point);
            }
            ParameterError::FlatteningOverlaps(faces) => {
                data.segment("FlatteningOverlaps").objects(faces);
            }
            ParameterError::FlatteningFolds(faces) => {
                data.segment("FlatteningFolds").objects(faces);
            }
            ParameterError::FlatteningFails { face } => {
                data.segment("FlatteningFails").objects([face]);
            }
            ParameterError::NothingSplit { sketch } => {
                data.segment("NothingSplit").objects([sketch]);
            }
            ParameterError::LineCutsNothing { face } => {
                data.segment("LineCutsNothing").objects([face]);
            }
            ParameterError::EmptyScope => {
                data.segment("EmptyScope");
            }
            ParameterError::NoEdges => {
                data.segment("NoEdges");
            }
            ParameterError::NoRimFaces => {
                data.segment("NoRimFaces");
            }
            ParameterError::NotSolid { body } => {
                data.segment("NotSolid").objects([body]);
            }
            ParameterError::EveryFaceOpen { body } => {
                data.segment("EveryFaceOpen").objects([body]);
            }
            ParameterError::NoRoomForWalls { body } => {
                data.segment("NoRoomForWalls").objects([body]);
            }
            ParameterError::NothingLeft { body } => {
                data.segment("NothingLeft").objects([body]);
            }
            ParameterError::OnlyBlends { faces } => {
                data.segment("OnlyBlends").objects(faces);
            }
            ParameterError::NoPivot { face } => {
                data.segment("NoPivot").objects([face]);
            }
            ParameterError::NoNeutralCurve { face } => {
                data.segment("NoNeutralCurve").objects([face]);
            }
            ParameterError::NotDraftable { face } => {
                data.segment("NotDraftable").objects([face]);
            }
            ParameterError::NotSheet { body } => {
                data.segment("NotSheet").objects([body]);
            }
            ParameterError::NothingTrimmed(sheets) => {
                data.segment("NothingTrimmed").objects(sheets);
            }
            ParameterError::NothingDivided(sheets) => {
                data.segment("NothingDivided").objects(sheets);
            }
            ParameterError::NothingEnclosed(sheets) => {
                data.segment("NothingEnclosed").objects(sheets);
            }
            ParameterError::PiecesCrowded(faces) => {
                data.segment("PiecesCrowded").objects(faces);
            }
            ParameterError::NothingToUnknit(objects) => {
                data.segment("NothingToUnknit").objects(objects);
            }
            ParameterError::NoContact(regions) => {
                data.segment("NoContact").objects(regions);
            }
            ParameterError::RibOpen(entities) => {
                data.segment("RibOpen").objects(entities);
            }
            ParameterError::RibWithin(entities) => {
                data.segment("RibWithin").objects(entities);
            }
            ParameterError::NothingRemoved => {
                data.segment("NothingRemoved");
            }
            ParameterError::NoOverlap(bodies) => {
                data.segment("NoOverlap").objects(bodies);
            }
            ParameterError::TooFewBodies { count } => {
                data.segment("TooFewBodies").number(*count as f64);
            }
            ParameterError::BodyInBothRoles { body } => {
                data.segment("BodyInBothRoles").objects([body]);
            }
            ParameterError::NothingMerged(bodies) => {
                data.segment("NothingMerged").objects(bodies);
            }
            ParameterError::NoDirection { object } => {
                data.segment("NoDirection").objects([object]);
            }
            ParameterError::NoAxisLine { object } => {
                data.segment("NoAxisLine").objects([object]);
            }
            ParameterError::InstanceCountZero => {
                data.segment("InstanceCountZero");
            }
            ParameterError::MotionUndetermined => {
                data.segment("MotionUndetermined");
            }
            ParameterError::DirectionsParallel => {
                data.segment("DirectionsParallel");
            }
            ParameterError::SkipSeed => {
                data.segment("SkipSeed");
            }
            ParameterError::TooFewFeatures { count } => {
                data.segment("TooFewFeatures").index(*count);
            }
            ParameterError::TooFewPlanes { count } => {
                data.segment("TooFewPlanes").index(*count);
            }
            ParameterError::ReferenceParallel => {
                data.segment("ReferenceParallel");
            }
            ParameterError::ReferenceBehind { distance } => {
                data.segment("ReferenceBehind").number(*distance);
            }
            ParameterError::TooManyInstances { count, limit } => {
                data.segment("TooManyInstances")
                    .number(*count as f64)
                    .number(f64::from(*limit));
            }
            ParameterError::IncrementNotApplicable => {
                data.segment("IncrementNotApplicable");
            }
            ParameterError::VarySketchWithoutDimension => {
                data.segment("VarySketchWithoutDimension");
            }
            ParameterError::GeometryVaried => {
                data.segment("GeometryVaried");
            }
            ParameterError::VariedNotSeed { feature } => {
                data.segment("VariedNotSeed").objects([feature]);
            }
            ParameterError::NoSuchParameter { feature } => {
                data.segment("NoSuchParameter").objects([feature]);
            }
            ParameterError::SeedNotBefore { feature } => {
                data.segment("SeedNotBefore").objects([feature]);
            }
            ParameterError::NotPatternable { feature } => {
                data.segment("NotPatternable").objects([feature]);
            }
            ParameterError::HoleMeasureNotPositive { measure, value } => {
                data.segment("HoleMeasureNotPositive")
                    .segment(hole_measure(*measure))
                    .number(*value);
            }
            ParameterError::HoleAngleNotBelowHalfTurn { measure, angle } => {
                data.segment("HoleAngleNotBelowHalfTurn")
                    .segment(hole_measure(*measure))
                    .number(*angle);
            }
            ParameterError::HoleAngleAboveHalfTurn { measure, angle } => {
                data.segment("HoleAngleAboveHalfTurn")
                    .segment(hole_measure(*measure))
                    .number(*angle);
            }
            ParameterError::HeadNotWiderThanBore { head, bore } => {
                data.segment("HeadNotWiderThanBore").number(*head).number(*bore);
            }
            ParameterError::HeadTooDeep { head, depth } => {
                data.segment("HeadTooDeep").number(*head).number(*depth);
            }
            ParameterError::ThreadNotWiderThanBore { major, bore } => {
                data.segment("ThreadNotWiderThanBore").number(*major).number(*bore);
            }
            ParameterError::ThreadTooDeep { thread, depth } => {
                data.segment("ThreadTooDeep").number(*thread).number(*depth);
            }
            ParameterError::HoleStartUndecided { point, face } => {
                data.segment("HoleStartUndecided").objects([point, face]);
            }
        }
    }
}

/// The code of why an intersection failed, the last segment of the code of the error that carries it.
fn intersection_why(why: &IntersectionError) -> &'static str {
    match why {
        IntersectionError::NotConverged(_) => "NotConverged",
        IntersectionError::Coincident(_) => "Coincident",
        IntersectionError::Tangential(_) => "Tangential",
        IntersectionError::Unsupported(_) => "Unsupported",
    }
}

/// The code of a measure of a hole, a segment of the code of its error.
fn hole_measure(measure: HoleMeasure) -> &'static str {
    match measure {
        HoleMeasure::Diameter => "Diameter",
        HoleMeasure::Depth => "Depth",
        HoleMeasure::HeadDiameter => "HeadDiameter",
        HoleMeasure::HeadDepth => "HeadDepth",
        HoleMeasure::HeadAngle => "HeadAngle",
        HoleMeasure::TipAngle => "TipAngle",
        HoleMeasure::ThreadDiameter => "ThreadDiameter",
        HoleMeasure::ThreadPitch => "ThreadPitch",
        HoleMeasure::ThreadDepth => "ThreadDepth",
    }
}

/// Without the segment `Reference`: a reference fails inside a feature ([`FeatureError::Reference`]) and when the
/// session makes one, and both add it.
impl Coded for ReferenceError {
    fn describe(&self, data: &mut ErrorData) {
        match self {
            ReferenceError::Ambiguous => {
                data.segment("Ambiguous");
            }
            ReferenceError::WrongKind => {
                data.segment("WrongKind");
            }
            ReferenceError::Lost => {
                data.segment("Lost");
            }
            ReferenceError::NotFlat { deviation } => {
                data.segment("NotFlat").number(*deviation);
            }
            ReferenceError::Unclear(candidates) => {
                data.segment("Unclear").objects(candidates);
            }
            ReferenceError::NotSingle(hits) => {
                data.segment("NotSingle").objects(hits);
            }
        }
    }
}

impl Coded for OperationFailure {
    fn describe(&self, data: &mut ErrorData) {
        data.segment("Operation");
        match &self.error {
            OperationError::Profile(error) => {
                data.segment("Profile");
                error.describe(data);
            }
            OperationError::Sweep(error) => {
                data.segment("Sweep");
                error.describe(data);
            }
            OperationError::Loft(error) => {
                data.segment("Loft");
                error.describe(data);
            }
            OperationError::Boolean(error) => {
                data.segment("Boolean");
                error.describe(data);
            }
            OperationError::Blend(error) => {
                data.segment("Blend");
                error.describe(data);
            }
            OperationError::Extend(error) => {
                data.segment("Extend").segment(match error {
                    ExtendError::NotBoundary(_) => "NotBoundary",
                    ExtendError::EdgeEnds(_) => "EdgeEnds",
                    ExtendError::NotConverged(_) => "NotConverged",
                    ExtendError::SurfaceEnds(_, pm_geometry::DomainLimit::Folds) => "SurfaceFolds",
                    ExtendError::SurfaceEnds(..) => "SurfaceEnds",
                    ExtendError::SidesDoNotMeet(_) => "SidesDoNotMeet",
                    ExtendError::CrossesItself(_) => "CrossesItself",
                    ExtendError::TargetNotReached(_) => "TargetNotReached",
                    ExtendError::CornerNotBuilt(_) => "CornerNotBuilt",
                });
            }
            OperationError::Patch(error) => {
                data.segment("Patch").segment(match error {
                    PatchError::DoesNotClose(_) => "DoesNotClose",
                    PatchError::OpenWound(_) => "OpenWound",
                    PatchError::NotCovered(_) => "NotCovered",
                    PatchError::Crosses(..) => "Crosses",
                    PatchError::Skin(SkinError::SurfaceEnds(_)) => "SurfaceEnds",
                    PatchError::Skin(SkinError::Collapses(_)) => "Collapses",
                    PatchError::Skin(
                        SkinError::VertexSplits(_)
                        | SkinError::VertexEnds { .. }
                        | SkinError::OverlapsAtRim(_)
                        | SkinError::Unclosed(_),
                    ) => "DoesNotClose",
                    PatchError::Skin(SkinError::EdgeLost(_)) => "EdgeEnds",
                    PatchError::Skin(SkinError::Steps(_)) => "Steps",
                    PatchError::Skin(SkinError::Crosses(..)) => "Crosses",
                    PatchError::Skin(SkinError::LoopsPass(_)) => "LoopsPass",
                });
            }
            OperationError::OffsetFaces(OffsetFacesError::NothingLeft { reach, .. }) => {
                data.segment("Offset").segment("NothingLeft").number(*reach);
            }
            OperationError::OffsetFaces(OffsetFacesError::Skin(error)) | OperationError::Skin(error) => {
                skin_numbers(error, data);
                data.segment("Offset").segment(skin_segment(error));
            }
            OperationError::UnevenWall(_) => {
                data.segment("Offset").segment("UnevenWall");
            }
            OperationError::Rebuild(error) => {
                data.segment("Offset").segment(match error {
                    RebuildError::InTheWay(_) => "BlendInTheWay",
                    RebuildError::Fails(..) => "Blend",
                });
            }
            OperationError::Image(error) => {
                data.segment("Image");
                error.describe(data);
            }
            OperationError::Band(error) => {
                data.segment("Band").segment(match error {
                    BandError::EdgeNotOnFaces(_) => "EdgeNotOnFaces",
                    BandError::TooWide(..) => "TooWide",
                    BandError::LeavesSurface(_) => "LeavesSurface",
                    BandError::EndNotFound(_) => "EndNotFound",
                    BandError::OffsetFailed(_) => "OffsetFailed",
                });
            }
            OperationError::Thicken(error) => {
                match error {
                    ThickenError::FacesPart { angle, .. } => {
                        data.number(*angle);
                    }
                    ThickenError::Skin(error) => skin_numbers(error, data),
                    ThickenError::SidesDoNotClose(_) | ThickenError::SideFails(_) => {}
                }
                data.segment("Thicken").segment(match error {
                    // The two images of one face, on the two sides of the sheet.
                    ThickenError::Skin(SkinError::Crosses(a, b)) if a == b => "LayersCross",
                    ThickenError::Skin(error) => skin_segment(error),
                    ThickenError::FacesPart { .. } => "FacesPart",
                    ThickenError::SidesDoNotClose(_) => "SidesDoNotClose",
                    ThickenError::SideFails(_) => "SideFails",
                });
            }
            OperationError::ParameterCut(error) => {
                data.segment("ParameterCut");
                match &**error {
                    ParameterCutError::AtPole => {
                        data.segment("AtPole");
                    }
                    ParameterCutError::IntersectionFailed(why) => {
                        data.segment("IntersectionFailed").segment(intersection_why(why));
                    }
                    ParameterCutError::Crowded(GroupError::ToleranceExceeded(_, needed)) => {
                        data.segment("ToleranceExceeded").number(*needed);
                    }
                    ParameterCutError::Crowded(GroupError::BelowMinimumSize(..)) => {
                        data.segment("BelowMinimumSize");
                    }
                }
            }
            OperationError::Knit(error) => {
                data.segment("Knit");
                match &**error {
                    KnitError::Apart(_) => {
                        data.segment("Apart");
                    }
                    KnitError::Crosses(..) => {
                        data.segment("Crosses");
                    }
                    KnitError::NonManifold(_) => {
                        data.segment("NonManifold");
                    }
                    KnitError::NotOrientable(_) => {
                        data.segment("NotOrientable");
                    }
                    KnitError::NotClosed(_) => {
                        data.segment("NotClosed");
                    }
                    KnitError::Tangent(_) => {
                        data.segment("Tangent");
                    }
                    KnitError::Pinched(_) => {
                        data.segment("Pinched");
                    }
                    KnitError::Unresolved(_) => {
                        data.segment("Unresolved");
                    }
                    KnitError::ToleranceExceeded(_, needed) => {
                        data.segment("ToleranceExceeded").number(*needed);
                    }
                    KnitError::BelowMinimumSize(..) => {
                        data.segment("BelowMinimumSize");
                    }
                    KnitError::SeamedRing(_) => {
                        data.segment("SeamedRing");
                    }
                    KnitError::IntersectionFailed(_, why) => {
                        data.segment("IntersectionFailed").segment(intersection_why(why));
                    }
                }
            }
            OperationError::Planar(error) => {
                data.segment("Planar");
                match error {
                    PlanarError::NotClosed(open) => open.describe(data),
                    PlanarError::NotAChain(_) => {
                        data.segment("NotAChain");
                    }
                    PlanarError::Crosses(..) => {
                        data.segment("Crosses");
                    }
                    PlanarError::NoArea(_) => {
                        data.segment("NoArea");
                    }
                    PlanarError::NotPlanar(Some(_)) => {
                        data.segment("NotPlanar");
                    }
                    PlanarError::NotPlanar(None) => {
                        data.segment("NoPlane");
                    }
                }
            }
            OperationError::PipeCut(error) => {
                data.segment("PipeCut");
                match &**error {
                    PipeCutError::Folds(_, radius) => {
                        data.segment("Folds").number(*radius);
                    }
                    PipeCutError::UnsupportedEdge(_) => {
                        data.segment("UnsupportedEdge");
                    }
                    PipeCutError::Cusp(_) => {
                        data.segment("Cusp");
                    }
                    PipeCutError::IntersectionFailed(_, why) => {
                        data.segment("IntersectionFailed").segment(intersection_why(why));
                    }
                    PipeCutError::ToleranceExceeded(_, needed) => {
                        data.segment("ToleranceExceeded").number(*needed);
                    }
                    PipeCutError::BelowMinimumSize(..) => {
                        data.segment("BelowMinimumSize");
                    }
                    PipeCutError::SeamedRing(_) => {
                        data.segment("SeamedRing");
                    }
                    PipeCutError::NoRing(_) => {
                        data.segment("NoRing");
                    }
                }
            }
            OperationError::Freeform(error) => {
                data.segment("Freeform");
                match *error {
                    FreeformError::NoChart { reason, .. } => {
                        data.segment("NoChart").segment(match reason {
                            NoChartReason::Pole => "Pole",
                            NoChartReason::Wraps => "Wraps",
                            NoChartReason::OutsideSurface => "OutsideSurface",
                            NoChartReason::Tube => "Tube",
                            NoChartReason::BoxMap => "BoxMap",
                        });
                    }
                    FreeformError::DirectionNotOnFace { .. } => {
                        data.segment("DirectionNotOnFace");
                    }
                    FreeformError::DirectionAmbiguous { .. } => {
                        data.segment("DirectionAmbiguous");
                    }
                    FreeformError::FreeOnSharedEdge { .. } => {
                        data.segment("FreeOnSharedEdge");
                    }
                    FreeformError::EditsOnPieces { .. } => {
                        data.segment("EditsOnPieces");
                    }
                    FreeformError::NoCommonTangentPlane { .. } => {
                        data.segment("NoCommonTangentPlane");
                    }
                    FreeformError::NoTarget { .. } => {
                        data.segment("NoTarget");
                    }
                    FreeformError::EdgeOff { gap, most, .. } => {
                        data.segment("EdgeOff").number(gap).number(most);
                    }
                    FreeformError::TargetRefused { reason, .. } => {
                        data.segment("TargetRefused").segment(match reason {
                            TargetReason::Shared => "Shared",
                            TargetReason::OnRebuilt => "OnRebuilt",
                            TargetReason::NoFace => "NoFace",
                            TargetReason::NothingBeside => "NothingBeside",
                        });
                    }
                    FreeformError::CornersNotOnFace { .. } => {
                        data.segment("CornersNotOnFace");
                    }
                    FreeformError::LayerFolds { .. } => {
                        data.segment("LayerFolds");
                    }
                    FreeformError::EdgeFolds { order, .. } => {
                        data.segment("EdgeFolds").segment(level_number(order, 0.0).0);
                    }
                    FreeformError::EndsDiffer { order, .. } => {
                        data.segment("EndsDiffer").segment(level_number(order, 0.0).0);
                    }
                    FreeformError::ContinuityMissed { order, measured, .. } => {
                        let (level, measured) = level_number(order, measured);
                        let (_, limit) = level_number(order, JOINT_LIMITS.of(order));
                        data.segment("ContinuityMissed")
                            .segment(level)
                            .number(measured)
                            .number(limit);
                    }
                    FreeformError::CornerOffTangent { angle, .. } => {
                        // In degrees, as the user reads angles.
                        data.segment("CornerOffTangent").number(angle.to_degrees());
                    }
                    FreeformError::Folds { entry: None, .. } => {
                        data.segment("BaseFolds");
                    }
                    FreeformError::Folds { entry: Some(entry), .. } => {
                        data.segment("Folds").index(entry + 1);
                    }
                    FreeformError::Crosses { .. } => {
                        data.segment("Crosses");
                    }
                    FreeformError::NotSymmetric { entry, .. } => {
                        data.segment("NotSymmetric").index(entry + 1);
                    }
                    FreeformError::ToleranceNotReached { deviation, .. } => {
                        data.segment("ToleranceNotReached")
                            .number(deviation)
                            .index(FREEFORM_MAX_SPANS);
                    }
                    FreeformError::NetNotOrdered {
                        deviation: Some(deviation),
                        ..
                    } => {
                        data.segment("NetNotOrdered")
                            .number(deviation)
                            .index(FREEFORM_MAX_SPANS);
                    }
                    FreeformError::NetNotOrdered { deviation: None, .. } => {
                        data.segment("NetNeverOrdered").index(FREEFORM_MAX_SPANS);
                    }
                    FreeformError::SidesNotOrdered { .. } => {
                        data.segment("SidesNotOrdered").index(FREEFORM_MAX_SPANS);
                    }
                    FreeformError::NotConverged { .. } => {
                        data.segment("NotConverged");
                    }
                }
            }
            OperationError::Meow(MeowError::Net(failure)) => {
                data.segment("Meow").segment("Net").segment(match failure {
                    NetFailure::NoSides => "NoSides",
                    NetFailure::OffPiece { .. } => "OffPiece",
                    NetFailure::Folds => "Folds",
                    NetFailure::NotFitted => "NotFitted",
                });
                if let NetFailure::OffPiece { gap, .. } = failure {
                    data.number(*gap);
                }
            }
            OperationError::Meow(error) => {
                data.segment("Meow");
                match error {
                    MeowError::Net(_) => unreachable!("the arm before takes the nets"),
                    MeowError::NotClosed(open) => open.describe(data),
                    MeowError::NotAChain(_) => {
                        data.segment("NotAChain");
                    }
                    MeowError::TooManyChains => {
                        data.segment("TooManyChains");
                    }
                    MeowError::Fill(failure) => failure.describe(data),
                    MeowError::OverGap(gap, failure) => {
                        // The code of the failure follows whole, as of an error that is wrapped.
                        data.segment("OverGap").number(gap.length);
                        data.segment("Operation").segment("Meow");
                        failure.describe(data);
                    }
                }
            }
            OperationError::LineCrossings(error) => {
                data.segment("LineCrossings");
                match error {
                    LineCrossingError::InSurface(_) => {
                        data.segment("InSurface");
                    }
                    LineCrossingError::IntersectionFailed(_, why) => {
                        data.segment("IntersectionFailed").segment(intersection_why(why));
                    }
                }
            }
        }
        data.objects(&self.objects);
        data.position = self.position;
    }
}

/// The piece whose end is loose and what lies next to it come as the objects of the failure, the end as its position.
impl Coded for OpenEnd {
    fn describe(&self, data: &mut ErrorData) {
        data.segment("NotClosed");
        match &self.beside {
            BesideEnd::Nothing => {}
            BesideEnd::Apart { distance, .. } => {
                data.segment("Apart").number(*distance);
            }
            BesideEnd::On { closes: true, .. } => {
                data.segment("OnClosed");
            }
            BesideEnd::On { closes: false, .. } => {
                data.segment("OnPiece");
            }
        }
    }
}

impl Coded for MeowFailure {
    fn describe(&self, data: &mut ErrorData) {
        data.segment(match self {
            MeowFailure::NoDomain => "NoDomain",
            MeowFailure::Singular => "Singular",
            MeowFailure::ContinuityNotMet => "ContinuityNotMet",
            MeowFailure::Folds => "Folds",
            MeowFailure::Surface => "Surface",
            MeowFailure::Invalid => "Invalid",
            MeowFailure::OffEdges => "OffEdges",
        });
    }
}

impl Coded for ProfileError {
    fn describe(&self, data: &mut ErrorData) {
        match self {
            ProfileError::GapAtCorner { r#loop, corner } => {
                data.segment("GapAtCorner").index(*r#loop).index(*corner);
            }
        }
    }
}

/// The edge of `Unsupported` and `DraftCollapses` and the edges of `TouchesAxis`, `DraftCrosses` and `CrossesItself`
/// come as objects of the failure, which the feature translated into their names.
impl Coded for SweepError {
    fn describe(&self, data: &mut ErrorData) {
        match self {
            SweepError::TooShort(height) => {
                data.segment("TooShort").number(*height);
            }
            SweepError::CrossesAxis(segment) => {
                data.segment("CrossesAxis").number(f64::from(*segment));
            }
            SweepError::Unsupported(_, segment) => {
                data.segment("Unsupported").number(f64::from(*segment));
            }
            SweepError::UnsupportedPath(segment) => {
                data.segment("UnsupportedPath").number(f64::from(*segment));
            }
            SweepError::TangentAlongDirection(segment) => {
                data.segment("TangentAlongDirection").number(f64::from(*segment));
            }
            SweepError::PathCorner(joint) => {
                data.segment("PathCorner").number(f64::from(*joint));
            }
            SweepError::Reverses(segment) => {
                data.segment("Reverses").number(f64::from(*segment));
            }
            SweepError::AlongProfile(segment) => {
                data.segment("AlongProfile").number(f64::from(*segment));
            }
            SweepError::ClosedPath => {
                data.segment("ClosedPath");
            }
            SweepError::Folds(segment) => {
                data.segment("Folds").number(f64::from(*segment));
            }
            SweepError::TurnsOverlap(segment) => {
                data.segment("TurnsOverlap").number(f64::from(*segment));
            }
            SweepError::MeetsItself(segment, other) => {
                data.segment("MeetsItself")
                    .number(f64::from(*segment))
                    .number(f64::from(*other));
            }
            SweepError::TwistDoesNotClose => {
                data.segment("TwistDoesNotClose");
            }
            SweepError::TouchesAxis(..) => {
                data.segment("TouchesAxis");
            }
            SweepError::DraftCollapses(_) => {
                data.segment("DraftCollapses");
            }
            SweepError::DraftCrosses(..) => {
                data.segment("DraftCrosses");
            }
            SweepError::CrossesItself(..) => {
                data.segment("CrossesItself");
            }
        }
    }
}

/// A section by its index in the order of the loft, a matched piece by its number through the chains of loops, as data;
/// the sketch of a section comes as an object of the failure, which the feature translated. The end of `Reverses` is a
/// segment of its own, as the ends of a sweep are no numbers.
impl Coded for LoftError {
    fn describe(&self, data: &mut ErrorData) {
        match self {
            LoftError::SectionAlongLoft(section) => {
                data.segment("SectionAlongLoft").number(f64::from(*section));
            }
            LoftError::LoopCountMismatch(section) => {
                data.segment("LoopCountMismatch").number(f64::from(*section));
            }
            LoftError::HolesAmbiguous(section) => {
                data.segment("HolesAmbiguous").number(f64::from(*section));
            }
            LoftError::TooShort(section) => {
                data.segment("TooShort").number(f64::from(*section));
            }
            LoftError::PieceTooShort(section) => {
                data.segment("PieceTooShort").number(f64::from(*section));
            }
            LoftError::EndsAmbiguous(section) => {
                data.segment("EndsAmbiguous").number(f64::from(*section));
            }
            LoftError::SectionFolds(section) => {
                data.segment("SectionFolds").number(f64::from(*section));
            }
            LoftError::ConnectionsCross { section, .. } => {
                data.segment("ConnectionsCross").number(f64::from(*section));
            }
            LoftError::GuideMissesSection { guide, section } => {
                data.segment("GuideMissesSection")
                    .number(f64::from(*guide))
                    .number(f64::from(*section));
            }
            LoftError::GuideMeetsSectionTwice { guide, section } => {
                data.segment("GuideMeetsSectionTwice")
                    .number(f64::from(*guide))
                    .number(f64::from(*section));
            }
            LoftError::GuideReverses { guide, section, .. } => {
                data.segment("GuideReverses")
                    .number(f64::from(*guide))
                    .number(f64::from(*section));
            }
            LoftError::GuideTurnsBack { guide, .. } => {
                data.segment("GuideTurnsBack").number(f64::from(*guide));
            }
            LoftError::GuideCorner { guide, joint } => {
                data.segment("GuideCorner")
                    .number(f64::from(*guide))
                    .number(f64::from(*joint));
            }
            LoftError::Reverses { end, .. } => {
                data.segment("Reverses").segment(end_segment(*end));
            }
            LoftError::Folds { piece, .. } => {
                data.segment("Folds").number(f64::from(*piece));
            }
            LoftError::NotConverged(piece) => {
                data.segment("NotConverged").number(f64::from(*piece));
            }
            LoftError::CrossesItself => {
                data.segment("CrossesItself");
            }
            LoftError::PointTooNear(end) => {
                data.segment("PointTooNear").segment(end_segment(*end));
            }
            LoftError::HolesToPoint(end) => {
                data.segment("HolesToPoint").segment(end_segment(*end));
            }
        }
    }
}

/// Appends the numbers of a failure of a skin: how far its faces have moved when a vertex is gone, in mm.
fn skin_numbers(error: &SkinError, data: &mut ErrorData) {
    if let SkinError::VertexEnds { at, .. } = error {
        data.number(*at);
    }
}

/// The segment of the code of a failure of a skin, behind that of the operation that took the skin.
fn skin_segment(error: &SkinError) -> &'static str {
    match error {
        SkinError::SurfaceEnds(_) => "SurfaceEnds",
        SkinError::Collapses(_) => "Collapses",
        SkinError::VertexSplits(_) => "VertexSplits",
        SkinError::VertexEnds { .. } => "VertexEnds",
        SkinError::OverlapsAtRim(_) => "OverlapsAtRim",
        SkinError::EdgeLost(_) => "EdgeLost",
        SkinError::Steps(_) => "Steps",
        SkinError::Crosses(..) => "Crosses",
        SkinError::LoopsPass(_) => "LoopsPass",
        SkinError::Unclosed(_) => "Unclosed",
    }
}

/// The segment of the code of an end of a loft: `Start` or `End`, as the ends of a sweep are no numbers.
fn end_segment(end: SweepEnd) -> &'static str {
    match end {
        SweepEnd::Start => "Start",
        SweepEnd::End => "End",
    }
}

/// The objects and the place of a boolean come from the feature, which translates its IDs; here only the code and the
/// numbers.
impl Coded for BooleanError {
    fn describe(&self, data: &mut ErrorData) {
        match self {
            BooleanError::OpenOperand(_) => {
                data.segment("OpenOperand");
            }
            BooleanError::ToleranceExceeded(_, needed) => {
                data.segment("ToleranceExceeded").number(*needed);
            }
            BooleanError::BelowMinimumSize(..) => {
                data.segment("BelowMinimumSize");
            }
            BooleanError::NotManifold(_) => {
                data.segment("NotManifold");
            }
            BooleanError::Touching(..) => {
                data.segment("Touching");
            }
            BooleanError::SheetOperands(_) => {
                data.segment("SheetOperands");
            }
            BooleanError::NotDividing(_) => {
                data.segment("NotDividing");
            }
            BooleanError::SeamedRing(_) => {
                data.segment("SeamedRing");
            }
            BooleanError::Unresolved(_) => {
                data.segment("Unresolved");
            }
            BooleanError::IntersectionFailed(_, why) => {
                data.segment("IntersectionFailed").segment(intersection_why(why));
            }
        }
    }
}

/// The objects and the place of a blend come from the feature, which translates its IDs; here only the code.
impl Coded for BlendError {
    fn describe(&self, data: &mut ErrorData) {
        match self {
            BlendError::LaminarEdge(_) => {
                data.segment("LaminarEdge");
            }
            BlendError::SlitEdge(_) => {
                data.segment("SlitEdge");
            }
            BlendError::SmoothEdge(_) => {
                data.segment("SmoothEdge");
            }
            BlendError::TooSmall(_) => {
                data.segment("TooSmall");
            }
            BlendError::ChainConflict(_) => {
                data.segment("ChainConflict");
            }
            BlendError::Consumed(_) => {
                data.segment("Consumed");
            }
            BlendError::CannotRunOut(..) => {
                data.segment("CannotRunOut");
            }
            BlendError::AngleMisses(..) => {
                data.segment("AngleMisses");
            }
            BlendError::NoSection(_, stop) => {
                data.segment(if stop.rejection.is_some() {
                    "UnresolvedSection"
                } else {
                    "TooBig"
                });
            }
            BlendError::NoCap(_) => {
                data.segment("NoCap");
            }
            BlendError::SheetOpen(..) => {
                data.segment("SheetOpen");
            }
            BlendError::WallBeyondEnd(..) => {
                data.segment("WallBeyondEnd");
            }
            BlendError::CornerFailed(_) => {
                data.segment("CornerFailed");
            }
            BlendError::IntersectionFailed(..) => {
                data.segment("IntersectionFailed");
            }
            BlendError::Overflow(..) => {
                data.segment("Overflow");
            }
            BlendError::TakesAnotherEdge(..) => {
                data.segment("TakesAnotherEdge");
            }
            BlendError::CannotExtend(..) => {
                data.segment("CannotExtend");
            }
            BlendError::UnverifiedBoundary(..) => {
                data.segment("UnverifiedBoundary");
            }
            BlendError::ToleranceExceeded(_, needed) => {
                data.segment("ToleranceExceeded").number(*needed);
            }
            BlendError::BelowMinimumSize(..) => {
                data.segment("BelowMinimumSize");
            }
            BlendError::Unclosed(..) => {
                data.segment("Unclosed");
            }
            BlendError::WrongMaterial(..) => {
                data.segment("WrongMaterial");
            }
            BlendError::Breakthrough(_) => {
                data.segment("Breakthrough");
            }
            BlendError::ConsumesBody(_) => {
                data.segment("ConsumesBody");
            }
            BlendError::SplitsBody(_) => {
                data.segment("SplitsBody");
            }
            BlendError::ControlOffRun(_) => {
                data.segment("ControlOffRun");
            }
            BlendError::ControlsCoincide(..) => {
                data.segment("ControlsCoincide");
            }
            BlendError::CourseWithoutLength(_) => {
                data.segment("CourseWithoutLength");
            }
            BlendError::NotManifold(_) => {
                data.segment("NotManifold");
            }
            BlendError::Unsupported(reason) => {
                data.segment("Unsupported");
                data.segment(match reason {
                    BlendUnsupported::RunOut(_) => "RunOut",
                    BlendUnsupported::Surface(_) => "Surface",
                    BlendUnsupported::Overflow(..) => "Overflow",
                    BlendUnsupported::Vertex(_) => "Vertex",
                    BlendUnsupported::Strip(_) => "Strip",
                    BlendUnsupported::Support(..) => "Support",
                    BlendUnsupported::Ring(_) => "Ring",
                    BlendUnsupported::Fold(_) => "Fold",
                    BlendUnsupported::Crease(_) => "Crease",
                });
            }
        }
    }
}

impl Coded for SketchError {
    fn describe(&self, data: &mut ErrorData) {
        data.segment("Sketch");
        match self {
            SketchError::Overconstrained(constraints) => {
                data.segment("Overconstrained").objects(constraints);
            }
            SketchError::Against(constraints) => {
                data.segment("Against").objects(constraints);
            }
            SketchError::ArcDiameterTooSmall(arc) => {
                data.segment("ArcDiameterTooSmall").objects([arc]);
            }
            SketchError::NotConverged(worst) => {
                data.segment("NotConverged").objects(worst);
            }
            SketchError::Unknown(name) => {
                data.segment("Unknown").objects([name]);
            }
            SketchError::WrongEntityKind(name) => {
                data.segment("WrongEntityKind").objects([name]);
            }
            SketchError::Degenerate(name) => {
                data.segment("Degenerate").objects([name]);
            }
            SketchError::NoDirection(name) => {
                data.segment("NoDirection").objects([name]);
            }
            SketchError::OutOfRange(range) => {
                data.segment("OutOfRange").segment(match range {
                    ValueRange::NonNegative => "NonNegative",
                    ValueRange::Positive => "Positive",
                    ValueRange::HalfTurn => "HalfTurn",
                    ValueRange::BelowFullTurn => "BelowFullTurn",
                    ValueRange::Fraction => "Fraction",
                });
            }
            SketchError::WrongQuantity { dimension, found } => {
                data.segment("WrongQuantity")
                    .segment(quantity_segment(*found))
                    .objects([dimension]);
            }
            SketchError::NoShape => {
                data.segment("NoShape");
            }
            SketchError::PolygonSides { sides } => {
                data.segment("PolygonSides").number(f64::from(*sides));
                for limit in [MIN_POLYGON_SIDES, MAX_POLYGON_SIDES] {
                    data.number(f64::from(limit));
                }
            }
            SketchError::NotOnEntity { point, entity } => {
                data.segment("NotOnEntity").objects([point, entity]);
            }
            SketchError::NoSharedEnd { a, b } => {
                data.segment("NoSharedEnd").objects([a, b]);
            }
            SketchError::NoIntersection(name) => {
                data.segment("NoIntersection").objects([name]);
            }
            SketchError::IntersectionFailed { a, b } => {
                data.segment("IntersectionFailed").objects([a, b]);
            }
            SketchError::Crowded(names) => {
                data.segment("Crowded").objects(names);
            }
            SketchError::BelowMinimumSize(names) => {
                data.segment("BelowMinimumSize").objects(names);
            }
            SketchError::NotAChain(names) => {
                data.segment("NotAChain").objects(names);
            }
            SketchError::Derived(name) => {
                data.segment("Derived").objects([name]);
            }
            SketchError::Held(name) => {
                data.segment("Held").objects([name]);
            }
            SketchError::Origin => {
                data.segment("Origin");
            }
            SketchError::PlanarOnly(name) => {
                data.segment("PlanarOnly").objects(name.iter());
            }
            SketchError::NotInOnePlane(names) => {
                data.segment("NotInOnePlane").objects(names);
            }
            SketchError::SpatialOnly(name) => {
                data.segment("SpatialOnly").objects([name]);
            }
            SketchError::Lost(names) => {
                data.segment("Lost").objects(names);
            }
            SketchError::LeavesFaces(name) => {
                data.segment("LeavesFaces").objects([name]);
            }
            SketchError::NoImage(name) => {
                data.segment("NoImage").objects([name]);
            }
            SketchError::SourceOutside(name) => {
                data.segment("SourceOutside").objects([name]);
            }
            SketchError::AlreadyMirrored(name) => {
                data.segment("AlreadyMirrored").objects([name]);
            }
            SketchError::NotRepeatable(name) => {
                data.segment("NotRepeatable").objects([name]);
            }
            SketchError::InstanceCount { count, limit } => {
                data.segment("InstanceCount")
                    .number(*count as f64)
                    .number(f64::from(*limit));
            }
            SketchError::SkipSeed => {
                data.segment("SkipSeed");
            }
            SketchError::PatternOfItself(name) => {
                data.segment("PatternOfItself").objects([name]);
            }
            SketchError::FollowsSource(name) => {
                data.segment("FollowsSource").objects([name]);
            }
            SketchError::OffsetOfItself(name) => {
                data.segment("OffsetOfItself").objects([name]);
            }
            SketchError::FollowsSeed(name) => {
                data.segment("FollowsSeed").objects([name]);
            }
            SketchError::StepOfPattern(name) => {
                data.segment("StepOfPattern").objects([name]);
            }
            SketchError::NotOnFaces(name) => {
                data.segment("NotOnFaces").objects([name]);
            }
            SketchError::NoOtherTurn(name) => {
                data.segment("NoOtherTurn").objects([name]);
            }
            SketchError::OverlapsItself(name) => {
                data.segment("OverlapsItself").objects([name]);
            }
            SketchError::NotOffsettable(name) => {
                data.segment("NotOffsettable").objects([name]);
            }
            SketchError::WallTooThick(name) => {
                data.segment("WallTooThick").objects([name]);
            }
            SketchError::WallCornerOpen(names) => {
                data.segment("WallCornerOpen").objects(names);
            }
            SketchError::WallReverses(names) => {
                data.segment("WallReverses").objects(names);
            }
            SketchError::KnotMultiplicity(name) => {
                data.segment("KnotMultiplicity").objects([name]);
            }
            SketchError::DegreeLimit(name) => {
                data.segment("DegreeLimit").objects([name]);
            }
            SketchError::NotCubic(name) => {
                data.segment("NotCubic").objects([name]);
            }
            SketchError::OnlyTangent(name) => {
                data.segment("OnlyTangent").objects([name]);
            }
            SketchError::MeetsTwice(name) => {
                data.segment("MeetsTwice").objects([name]);
            }
        }
    }
}

/// The code of the first violation, the body and then the objects and numbers of every violation, so that the UI
/// can mark every place.
impl Coded for CheckFailure {
    fn describe(&self, data: &mut ErrorData) {
        data.segment("Check");
        if let Some(first) = self.errors.first() {
            data.segment(match first {
                CheckError::EdgeTooShort { .. } => "EdgeTooShort",
                CheckError::LoopsCoincide { .. } => "LoopsCoincide",
                CheckError::LoopsCross { .. } => "LoopsCross",
                CheckError::MeetsItself { .. } => "MeetsItself",
                CheckError::MeetingUndecided { .. } => "MeetingUndecided",
                CheckError::RunsThroughItself { .. } => "RunsThroughItself",
                CheckError::SelfMeetingUndecided { .. } => "SelfMeetingUndecided",
            });
        }
        data.objects([&self.body]);
        for error in &self.errors {
            match error {
                CheckError::EdgeTooShort { edge, length } => {
                    data.objects([edge]).number(*length);
                }
                CheckError::LoopsCoincide { face, edges } | CheckError::LoopsCross { face, edges } => {
                    data.objects([face, &edges[0], &edges[1]]);
                }
                CheckError::MeetsItself { objects } | CheckError::MeetingUndecided { objects } => {
                    data.objects(objects);
                }
                CheckError::RunsThroughItself { object } | CheckError::SelfMeetingUndecided { object } => {
                    data.objects([object]);
                }
            }
        }
    }
}

/// The warning `warning` as data, as an error of the kernel: a code with the objects it names and, where it has one, its
/// place. The
/// text comes from the UI, as for an error, under `warning.<code>`.
pub fn warning_view(warning: &FeatureWarning, names: &mut NameTable) -> ErrorView {
    match warning {
        FeatureWarning::SweepSelfIntersecting { regions } => ErrorView {
            code: "Sweep.SelfIntersecting".to_string(),
            objects: regions.iter().map(|r| names.id(r)).collect(),
            numbers: Vec::new(),
            position: None,
        },
        FeatureWarning::CopyWithoutEffect { index, feature } => ErrorView {
            code: if index.is_some() {
                "Pattern.InstanceWithoutEffect"
            } else {
                "Mirror.ImageWithoutEffect"
            }
            .to_string(),
            objects: vec![names.id(feature)],
            numbers: index.map_or_else(Vec::new, |(first, second)| vec![f64::from(first), f64::from(second)]),
            position: None,
        },
        FeatureWarning::ToleranceNotReached {
            deviation,
            tolerance,
            count,
        } => ErrorView {
            code: "Curve.ToleranceNotReached".to_string(),
            objects: Vec::new(),
            numbers: vec![*deviation, *tolerance, index_number(*count)],
            position: None,
        },
        FeatureWarning::PlaneNearCurves { deviation } => ErrorView {
            code: "Plane.CurvesNotFlat".to_string(),
            objects: Vec::new(),
            numbers: vec![*deviation],
            position: None,
        },
        FeatureWarning::MovesMatchedByPlace { moves, count } => ErrorView {
            code: "Curve.MovesMatchedByPlace".to_string(),
            objects: Vec::new(),
            numbers: std::iter::once(*count)
                .chain(moves.iter().copied())
                .map(index_number)
                .collect(),
            position: None,
        },
        FeatureWarning::RibPartlyOpen { entities } => ErrorView {
            code: "Rib.PartlyOpen".to_string(),
            objects: entities.iter().map(|e| names.id(e)).collect(),
            numbers: Vec::new(),
            position: None,
        },
        FeatureWarning::GuideEdgeTaken { edge } => ErrorView {
            code: "Loft.GuideEdgeTaken".to_string(),
            objects: vec![names.id(edge)],
            numbers: Vec::new(),
            position: None,
        },
        FeatureWarning::BoundaryGapClosed(ClosedGap {
            between,
            at,
            length,
            closing,
        }) => ErrorView {
            code: match closing {
                GapClosing::Rim => "Meow.GapClosedAlongRim",
                GapClosing::Line => "Meow.GapClosedByLine",
                GapClosing::Vertex => "Meow.GapClosedByVertex",
            }
            .to_string(),
            objects: between.iter().map(|source| names.id(source)).collect(),
            numbers: vec![*length],
            position: Some([at.x, at.y, at.z]),
        },
        FeatureWarning::ConditionUnused { edge } => ErrorView {
            code: "Freeform.ConditionUnused".to_string(),
            objects: vec![names.id(edge)],
            numbers: Vec::new(),
            position: None,
        },
        FeatureWarning::TakenOff {
            face,
            edge,
            gap,
            most,
            jumps_both_ways,
        } => ErrorView {
            code: match jumps_both_ways {
                false => "Freeform.TakenOff",
                true => "Freeform.TakenOffUncut",
            }
            .to_string(),
            objects: vec![names.id(face), names.id(edge)],
            numbers: vec![*gap, *most],
            position: None,
        },
        FeatureWarning::ContinuityMissed { edge, order, measured } => ErrorView {
            code: format!("Freeform.ContinuityMissed.{}", level_number(*order, *measured).0),
            objects: vec![names.id(edge)],
            numbers: vec![level_number(*order, *measured).1],
            position: None,
        },
        FeatureWarning::CornerOffTangent { edge, angle } => ErrorView {
            code: "Freeform.CornerOffTangent".to_string(),
            objects: vec![names.id(edge)],
            // In degrees, as the user reads angles.
            numbers: vec![angle.to_degrees()],
            position: None,
        },
        FeatureWarning::EditsReplaced { entry } => ErrorView {
            code: "Freeform.EditsReplaced".to_string(),
            objects: Vec::new(),
            numbers: vec![index_number(entry + 1)],
            position: None,
        },
        FeatureWarning::EditsBound { entry } => ErrorView {
            code: "Freeform.EditsBound".to_string(),
            objects: Vec::new(),
            numbers: vec![index_number(entry + 1)],
            position: None,
        },
        FeatureWarning::NetBound { face } => ErrorView {
            code: "Freeform.NetBound".to_string(),
            objects: vec![names.id(face)],
            numbers: Vec::new(),
            position: None,
        },
    }
}

/// An index or a count as a number of the data of an error; those of a model are far below 2⁵³, where `f64` stops
/// being exact.
fn index_number(index: usize) -> f64 {
    index as f64
}

/// `Internal.<kind>`, the objects the bug named, and the number of its reproduction file.
impl Coded for BugReport {
    fn describe(&self, data: &mut ErrorData) {
        describe_bug(self.kind, &self.objects, data);
        // The number of a reproduction file counts the bugs of one sink, far below 2⁵³.
        data.number(self.id.number as f64);
    }
}

/// A bug outside a feature, caught at the boundary of a request: `Internal.<kind>` and the objects it named. It has
/// no reproduction file, because only a feature has an input to reproduce it on.
impl Coded for BugPayload {
    fn describe(&self, data: &mut ErrorData) {
        describe_bug(self.kind, &self.objects, data);
    }
}

/// `Internal` and the kind of a bug, with the objects it names: the code of a bug, as a report or as caught.
fn describe_bug(kind: BugKind, objects: &[Name], data: &mut ErrorData) {
    data.segment("Internal").segment(kind.name()).objects(objects);
}

impl Coded for ReorderError {
    fn describe(&self, data: &mut ErrorData) {
        data.segment("Reorder");
        match self {
            ReorderError::DependsOn(feature) => {
                data.segment("DependsOn").objects([feature]);
            }
        }
    }
}

/// Why the session refuses a request as a whole; the session's state stays as it was. Carries the kernel's errors,
/// which become an [`ErrorView`] only when the reply is written, with the names of the state that is kept.
#[derive(Clone, Debug)]
pub enum Refusal {
    /// The request does not decode, or names something the session does not have. The detail is for developers.
    BadRequest(String),
    /// The kernel does not implement what is asked, by the code of what is missing (e.g. `Sketch.Constraint`).
    Unsupported(&'static str),
    /// The request does not fit the session's state, by the code of the state it needs (e.g. `SketchOpen`).
    WrongState(&'static str),
    /// A sketch operation failed.
    Sketch(SketchError),
    /// The handshake names another protocol version than the kernel's.
    ProtocolVersion,
    /// A feature cannot move.
    Reorder(ReorderError),
    /// A reference of a new parameter cannot be made: the object cannot be found again reliably. Its code is
    /// `Reference.<variant>`.
    Reference(ReferenceError),
    /// A reference of a new parameter names an object the session knows but the input of the feature does not: one
    /// the feature itself creates (e.g. a vertex of its own preview) or a later feature. A choice of the user, not an
    /// error of the application, so not a bad request. Its code is `Reference.NotInInput`, with the object.
    NotInInput(Name),
    /// A reference of a new parameter names an object that no longer exists where the feature builds: everything its
    /// name is made of lies before the feature, yet the input does not carry it, e.g. a line deleted from its sketch
    /// after a loft connected to it. Its code is `Reference.Lost`, with the object.
    Lost(Name),
    /// An object chosen for a sketch does not fit it, e.g. a face whose silhouette the kernel cannot outline. Its code
    /// is `Parameter.<variant>`, as the feature would report it.
    Parameter(ParameterError),
    /// A body could not be measured: an integral over its faces does not converge to the accuracy of a measurement.
    /// Its code is `Measure.Area` or `Measure.MassProperties`, with the body.
    Measure {
        /// The body.
        body: Name,
        /// Which integral did not converge.
        error: MeasureError,
    },
    /// A face or an edge could not be inspected by a tool of the Evaluate tab: a computation of the analysis did not
    /// converge or has no value there. Its code is `Measure.<computation>`, e.g. `Measure.Length`, with the object.
    Inspect {
        /// The face or edge.
        object: Name,
        /// Which computation failed.
        error: InspectError,
    },
    /// A look is not valid. Its code is `Look.<field>`, with the value that is not valid as a number (none for the
    /// code of the material).
    Look(LookError),
    /// The solids could not be written as a file for other systems. Its code is `Export.<variant>` of the error of the
    /// writer (`Export.NoSolid`, `Export.NotSolid`, `Export.Surface`, `Export.Curve`, `Export.Region`, `Export.Gap`,
    /// `Export.Seam`), with the name of the body, the face or the edge it names, if it names one that has a name.
    Export(StepWriteError, Option<Name>),
    /// The solids could not be written as an STL file. Its code is `ExportStl.<variant>` of the error of the writer:
    /// `ExportStl.NoSolid`; `ExportStl.NotSolid` with the body; `ExportStl.TooFine` with the finest deviation in mm;
    /// `ExportStl.Incomplete` with the face; `ExportStl.TooLarge` with the most triangles of a file of the format;
    /// `ExportStl.Rounding` with the face. The name is that of the body or the face it names.
    ExportStl(StlWriteError, Option<Name>),
    /// The font of a text could not be taken or the text not be set in it. Its code is `Font.<variant>`
    /// (`Font.Missing`, `Font.Unsupported`, `Font.Malformed`, `Font.TooLarge` with the largest size in bytes,
    /// `Font.TooComplex`, `Font.Taken`, `Font.RightToLeft` with the code point of the character).
    Font(FontError),
    /// A request on the open cage names something the cage does not have or an operation on it fails. Its code is
    /// `Cage.<variant>`, `Obj.<variant>` or `Request.<variant>` ([`crate::subd_errors`]), with the elements it names;
    /// the elements of the cage are no names, so the error is already in its wire form.
    Subd(SubdErrorView),
    /// Geometry a tool of the open cage takes from the model cannot be had: a reference that does not resolve, curves
    /// that make no chain, a target without a Face beside it. Its code is the code of the error as a feature would report
    /// it ([`FeatureError`]), with the objects at fault.
    Model(FeatureError),
    /// An expression typed for a number of an edit or for a dimension or a number of instances of the open sketch has
    /// no value of the number. Its code is `Expression.<variant>`, with the places in the text.
    Expression {
        /// The number of the feature; none for a number of the sketch.
        number: Option<KernelParameter>,
        /// Why.
        error: ExpressionError,
    },
    /// An assembly file cannot be opened. Its code is `File.<variant>`: `File.Format`, `File.Version` with the
    /// version, `File.PoseNotRigid` with the component, and for definitions that break the invariant of a document
    /// `File.DefinitionCycle`, `File.DefinitionMissing` or `File.DefinitionUnused` with the definition's id.
    AssemblyFile(crate::file::assembly::AssemblyFileError),
    /// An edit of an assembly is refused or something derived from it fails. Its code is that of the
    /// [`AssemblyError`] (e.g. `Definition.Cycle`, `Reference.Lost`), with its objects and numbers. An error that
    /// wraps another (`Pattern`, `Mirror.PlaneLost`, `InContext.Lost`) has its own objects first, then the code, the
    /// objects and the numbers of the wrapped error; a reference into an occurrence has the objects of its
    /// [`ReferenceError`] first, then the names of the occurrence path, outermost first.
    Assembly(AssemblyError),
    /// The variables of the part cannot be changed as asked: the table has errors (the code of the first,
    /// `Variable.<variant>` with its row), a variable in use is missing (`Variable.InUse` with its row and the features
    /// that use it), or a feature cannot take its new values (the code of its error, with the feature first).
    Variables(VariableRefusal),
    /// A request of interference detection cannot be answered: a sheet asked for (`Interference.NotSolid` with the
    /// body), or a pair whose region was asked for could not be classified (`Interference.Undecided.…`).
    Interference(InterferenceRefusal),
    /// A file of the earlier application is not translated as a whole. Its code is `Translation.<variant>`:
    /// `Translation.NotLocated` for a file the earlier kernel has not located, `Translation.Malformed` for content
    /// that is no such file or holds the other kind of document, `Translation.Unsupported` for a file located as
    /// another version or with variables the kernel does not take. The text of the error is for developers and stays
    /// off the wire.
    Translation(TranslationError),
}

/// Names from a message or a file that do not form a name are a request that does not decode.
impl From<NameError> for Refusal {
    fn from(error: NameError) -> Refusal {
        Refusal::BadRequest(error.to_string())
    }
}

/// The wire form of a refusal: the errors of the model as [`RequestError::Refused`] with their objects.
///
/// # Cost
/// That of [`error_view`] for an error of the model, O(1) otherwise.
pub fn request_error(refusal: &Refusal, names: &mut NameTable) -> RequestError {
    match refusal {
        Refusal::BadRequest(detail) => RequestError::BadRequest { detail: detail.clone() },
        Refusal::Unsupported(code) => RequestError::Unsupported { code: code.to_string() },
        Refusal::WrongState(code) => RequestError::WrongState { code: code.to_string() },
        Refusal::Sketch(error) => RequestError::Sketch {
            error: error_view(error, names),
        },
        Refusal::ProtocolVersion => RequestError::ProtocolVersion {
            kernel: PROTOCOL_VERSION,
        },
        Refusal::Reorder(error) => RequestError::Refused {
            error: error_view(error, names),
        },
        Refusal::Reference(error) => RequestError::Refused {
            error: error_view(&MadeReference(error), names),
        },
        Refusal::NotInInput(object) => RequestError::Refused {
            error: error_view(&NotInInput(object), names),
        },
        Refusal::Lost(object) => RequestError::Refused {
            error: error_view(&LostObject(object), names),
        },
        Refusal::Parameter(error) => RequestError::Refused {
            error: error_view(&FeatureError::Parameter(error.clone()), names),
        },
        Refusal::Measure { body, error } => RequestError::Refused {
            error: error_view(
                &Unmeasured(
                    body,
                    match error {
                        MeasureError::Area => "Area",
                        MeasureError::MassProperties => "MassProperties",
                    },
                ),
                names,
            ),
        },
        Refusal::Inspect { object, error } => RequestError::Refused {
            error: error_view(
                &Unmeasured(
                    object,
                    match error {
                        InspectError::Area => "Area",
                        InspectError::Length => "Length",
                        InspectError::Crossings => "Crossings",
                        InspectError::Curvature => "Curvature",
                    },
                ),
                names,
            ),
        },
        Refusal::Look(error) => RequestError::Refused {
            error: error_view(error, names),
        },
        Refusal::Export(error, object) => RequestError::Refused {
            error: error_view(&Unexported(error, object.as_ref()), names),
        },
        Refusal::ExportStl(error, object) => RequestError::Refused {
            error: error_view(&UnexportedStl(error, object.as_ref()), names),
        },
        Refusal::Font(error) => RequestError::Refused {
            error: error_view(error, names),
        },
        Refusal::Subd(error) => RequestError::Subd { error: error.clone() },
        Refusal::Model(error) => RequestError::Refused {
            error: error_view(error, names),
        },
        Refusal::Expression { number, error } => RequestError::Expression {
            number: number.map(wire_parameter),
            error: error_view(error, names),
        },
        Refusal::Variables(refusal) => RequestError::Refused {
            error: error_view(refusal, names),
        },
        Refusal::Translation(error) => RequestError::Refused {
            error: error_view(error, names),
        },
        Refusal::AssemblyFile(error) => RequestError::Refused {
            error: error_view(error, names),
        },
        Refusal::Assembly(error) => RequestError::Refused {
            error: error_view(error, names),
        },
        Refusal::Interference(refusal) => RequestError::Refused {
            error: error_view(refusal, names),
        },
    }
}

/// `Interference.Undecided.Operation.Boolean.<the code of the boolean's failure>` with the objects and the place it
/// names (the code of that failure in a feature, wrapped), or `Interference.Undecided.Measure` where a measure of the
/// region did not converge.
impl Coded for Undecided {
    fn describe(&self, data: &mut ErrorData) {
        data.segment("Interference").segment("Undecided");
        match self {
            Undecided::Classification {
                error,
                objects,
                position,
            } => {
                data.segment("Operation").segment("Boolean");
                error.describe(data);
                data.objects(objects);
                data.position = *position;
            }
            Undecided::Measure(_) => {
                data.segment("Measure");
            }
        }
    }
}

/// `Interference.NotSolid` with the body, or the code of the undecided pair.
impl Coded for InterferenceRefusal {
    fn describe(&self, data: &mut ErrorData) {
        match self {
            InterferenceRefusal::NotSolid(body) => {
                data.segment("Interference").segment("NotSolid").objects([body]);
            }
            InterferenceRefusal::Undecided(undecided) => undecided.describe(data),
        }
    }
}

impl Coded for ImageError {
    fn describe(&self, data: &mut ErrorData) {
        data.segment(match self {
            ImageError::Surface(_) => "Surface",
            ImageError::Curve(_) | ImageError::PCurve(_) => "Curve",
            ImageError::EdgeTolerance(_) | ImageError::VertexTolerance(_) => "Tolerance",
        });
    }
}

impl Coded for BuildFailure {
    fn describe(&self, data: &mut ErrorData) {
        match self {
            BuildFailure::Feature(failure) => failure.error.describe(data),
            BuildFailure::Image(error) => {
                data.segment("Definition").segment("MirrorImage");
                error.describe(data);
            }
        }
    }
}

/// An object a step of an exploded view moves that is not there: an occurrence that is gone or suppressed, or a body
/// its definition does not have. Its code is `Explode.Missing`, its objects the step, the names of the occurrence's
/// path and the body.
pub(crate) struct ExplodeMissing<'a> {
    /// The step.
    pub step: &'a Name,
    /// What it moves.
    pub moved: &'a Moved,
}

impl Coded for ExplodeMissing<'_> {
    fn describe(&self, data: &mut ErrorData) {
        data.segment("Explode")
            .segment("Missing")
            .objects([self.step])
            .objects(self.moved.path.names())
            .objects(&self.moved.body);
    }
}

/// `Translation.<variant>`: why a file of the earlier application, or one of its features, is not translated. The
/// text of the reason is for developers and no data of the code.
impl Coded for TranslationError {
    fn describe(&self, data: &mut ErrorData) {
        data.segment("Translation").segment(match self {
            TranslationError::Unsupported(_) => "Unsupported",
            TranslationError::Unresolved(_) => "Unresolved",
            TranslationError::Malformed(_) => "Malformed",
            TranslationError::NotLocated => "NotLocated",
        });
    }
}

/// The old feature a translation stopped at, as the cause of the stop on the wire.
pub struct StoppedAt<'a> {
    /// The stop.
    pub stop: &'a Stop,
    /// Whether the feature of the kernel that failed is an object of the cause: where the reply carries the part it
    /// belongs to.
    pub named: bool,
}

/// The code of the reason for a feature that is not translated ([`TranslationError`]), `Translation.Failed` for one
/// whose feature of the kernel failed, with that feature as its object where it is named. The numbers of every code
/// are the position of the old feature in the list of its file, from 1, and the number of features behind it.
impl Coded for StoppedAt<'_> {
    fn describe(&self, data: &mut ErrorData) {
        match &self.stop.cause {
            Cause::NotTranslated(error) => error.describe(data),
            Cause::Failed(failure) => {
                data.segment("Translation").segment("Failed");
                if self.named {
                    data.objects([&failure.feature_name]);
                }
            }
        }
        data.index(self.stop.position + 1).index(self.stop.left);
    }
}

/// A defect of the file is coded `File.<what>`: its format, its version, a pose, and the definitions it lists that form
/// no document (a cycle, a missing or an unused one). Any other error of the document it describes keeps its own code,
/// as an edit would report it.
impl Coded for crate::file::assembly::AssemblyFileError {
    fn describe(&self, data: &mut ErrorData) {
        use crate::file::assembly::AssemblyFileError as E;
        match self {
            E::Format => {
                data.segment("File").segment("Format");
            }
            E::Version { version } => {
                data.segment("File").segment("Version").number(f64::from(*version));
            }
            E::PoseNotRigid { component } => {
                data.segment("File").segment("PoseNotRigid").objects([component]);
            }
            E::Document(AssemblyError::DefinitionCycle { definition }) => {
                data.segment("File")
                    .segment("DefinitionCycle")
                    .number(f64::from(definition.0));
            }
            E::Document(AssemblyError::DefinitionMissing { definition }) => {
                data.segment("File")
                    .segment("DefinitionMissing")
                    .number(f64::from(definition.0));
            }
            E::Document(AssemblyError::DefinitionUnused { definition }) => {
                data.segment("File")
                    .segment("DefinitionUnused")
                    .number(f64::from(definition.0));
            }
            E::Document(other) => {
                other.describe(data);
            }
        }
    }
}

impl Coded for AssemblyError {
    fn describe(&self, data: &mut ErrorData) {
        match self {
            AssemblyError::DefinitionCycle { definition } => {
                data.segment("Definition")
                    .segment("Cycle")
                    .number(f64::from(definition.0));
            }
            AssemblyError::DefinitionMissing { definition } => {
                data.segment("Definition")
                    .segment("Missing")
                    .number(f64::from(definition.0));
            }
            AssemblyError::DefinitionUnused { definition } => {
                data.segment("Definition")
                    .segment("Unused")
                    .number(f64::from(definition.0));
            }
            AssemblyError::NotAPartDefinition { definition } => {
                data.segment("Definition")
                    .segment("NotAPart")
                    .number(f64::from(definition.0));
            }
            AssemblyError::MirrorImagePlaced { definition } => {
                data.segment("Definition")
                    .segment("MirrorPlaced")
                    .number(f64::from(definition.0));
            }
            AssemblyError::ContentKind { definition } => {
                data.segment("Definition")
                    .segment("ContentKind")
                    .number(f64::from(definition.0));
            }
            AssemblyError::Malformed(malformed) => {
                data.segment("Assembly").segment("Malformed").segment(match malformed {
                    Malformed::DefinitionIds => "DefinitionIds",
                    Malformed::RootNotAssembly => "RootNotAssembly",
                    Malformed::MirrorOfMirror => "MirrorOfMirror",
                    Malformed::TwoMirrors => "TwoMirrors",
                    Malformed::Names => "Names",
                    Malformed::Counters => "Counters",
                    Malformed::Seeds => "Seeds",
                    Malformed::Carriers => "Carriers",
                    Malformed::MirrorPlaced => "MirrorPlaced",
                    Malformed::Mates => "Mates",
                });
            }
            AssemblyError::Mate(error) => {
                error.describe(data);
            }
            AssemblyError::ComponentLost { path } => {
                data.segment("Reference").segment("Lost");
                data.objects(path.names());
            }
            AssemblyError::Suppressed { path } => {
                data.segment("Reference").segment("Suppressed");
                data.objects(path.names());
            }
            AssemblyError::Reference { path, error } => {
                data.segment("Reference");
                error.describe(data);
                data.objects(path.names());
            }
            AssemblyError::NotAPart { path } => {
                data.segment("Component").segment("NotAPart");
                data.objects(path.names());
            }
            AssemblyError::UnknownName { name } => {
                data.segment("Assembly").segment("UnknownName").objects([name]);
            }
            AssemblyError::PoseOutside => {
                data.segment("Component").segment("PoseOutside");
            }
            AssemblyError::Pattern { pattern, error } => {
                data.segment("Pattern").objects([pattern]);
                error.describe(data);
            }
            AssemblyError::PatternUnsupported { pattern } => {
                data.segment("Assembly")
                    .segment("PatternUnsupported")
                    .objects([pattern]);
            }
            AssemblyError::MirrorPlane { mirror, error } => {
                data.segment("Mirror").segment("PlaneLost").objects([mirror]);
                error.describe(data);
            }
            AssemblyError::NotASeed { owner } => {
                data.segment("Assembly").segment("NotASeed").objects([owner]);
            }
            AssemblyError::InContextLost { feature, error } => {
                data.segment("InContext").segment("Lost").objects([feature]);
                error.describe(data);
            }
            AssemblyError::InContextItself => {
                data.segment("InContext").segment("Itself");
            }
            AssemblyError::InContextMixed => {
                data.segment("InContext").segment("Mixed");
            }
            AssemblyError::InContextTaken { path, error } => {
                data.segment("InContext").segment("Taken").objects([path.last()]);
                error.describe(data);
            }
            AssemblyError::InContextElsewhere { path } => {
                data.segment("InContext").segment("Elsewhere").objects([path.last()]);
            }
            AssemblyError::Sketch(error) => {
                error.describe(data);
            }
            AssemblyError::NotComputed { feature } => {
                data.segment("InContext").segment("NotComputed").objects([feature]);
            }
            AssemblyError::InterferenceUndecided(undecided) => {
                undecided.describe(data);
            }
            AssemblyError::ExplodeMotion => {
                data.segment("Explode").segment("Motion");
            }
            AssemblyError::Measure { definition, error } => {
                data.segment("Definition")
                    .segment("Measure")
                    .segment(match error {
                        MeasureError::Area => "Area",
                        MeasureError::MassProperties => "MassProperties",
                    })
                    .number(f64::from(definition.0));
            }
        }
    }
}

impl Coded for MateError {
    fn describe(&self, data: &mut ErrorData) {
        match self {
            MateError::Unsupported { mate, .. } => {
                data.segment("Mate").segment("Unsupported").objects([mate]);
            }
            MateError::SameOccurrence { mate } => {
                data.segment("Mate").segment("SameOccurrence").objects([mate]);
            }
            MateError::RadiiDiffer { mate, ra, rb } => {
                data.segment("Mate")
                    .segment("RadiiDiffer")
                    .objects([mate])
                    .number(*ra)
                    .number(*rb);
            }
            MateError::Conflict { mates, residual } => {
                data.segment("Mate")
                    .segment("Conflict")
                    .objects(mates)
                    .number(*residual);
            }
            MateError::Unsolved { mates } => {
                data.segment("Mate").segment("Unsolved").objects(mates);
            }
            MateError::LimitsUnsettled { mates } => {
                data.segment("Mate").segment("LimitsUnsettled").objects(mates);
            }
            MateError::Reference { mate, error } => {
                data.segment("Mate").segment("Reference").objects([mate]);
                error.describe(data);
            }
            MateError::SidesMixed { mate } => {
                data.segment("Mate").segment("SidesMixed").objects([mate]);
            }
            MateError::NotAGroove { mate } => {
                data.segment("Mate").segment("NotAGroove").objects([mate]);
            }
            MateError::NotPlanar { mate } => {
                data.segment("Mate").segment("NotPlanar").objects([mate]);
            }
            MateError::NotAChain { mate } => {
                data.segment("Mate").segment("NotAChain").objects([mate]);
            }
            MateError::FootLost { mate } => {
                data.segment("Mate").segment("FootLost").objects([mate]);
            }
            MateError::FootAmbiguous { mate } => {
                data.segment("Mate").segment("FootAmbiguous").objects([mate]);
            }
            MateError::NotASlot { mate } => {
                data.segment("Mate").segment("NotASlot").objects([mate]);
            }
            MateError::Parameter { mate, error } => {
                data.segment("Parameter");
                match *error {
                    MateParameterError::DistanceNegative { value } => {
                        data.segment("DistanceNegative").objects([mate]).number(value);
                    }
                    MateParameterError::AngleOutOfRange { value } => {
                        data.segment("AngleOutOfRange").objects([mate]).number(value);
                    }
                    MateParameterError::LimitsReversed { min, max } => {
                        data.segment("LimitsReversed").objects([mate]).number(min).number(max);
                    }
                    MateParameterError::ShareOutOfRange { value } => {
                        data.segment("ShareOutOfRange").objects([mate]).number(value);
                    }
                    MateParameterError::CouplerRatioZero { value } => {
                        data.segment("CouplerRatioZero").objects([mate]).number(value);
                    }
                    MateParameterError::RatioNotPositive { value } => {
                        data.segment("RatioNotPositive").objects([mate]).number(value);
                    }
                    MateParameterError::PitchNotPositive { value } => {
                        data.segment("PitchNotPositive").objects([mate]).number(value);
                    }
                    MateParameterError::Malformed => {
                        data.segment("MateMalformed").objects([mate]);
                    }
                }
            }
        }
    }
}

impl Coded for ExpressionError {
    fn describe(&self, data: &mut ErrorData) {
        data.segment("Expression");
        match self {
            ExpressionError::Syntax { at } => {
                data.segment("Syntax").index(*at);
            }
            ExpressionError::UnknownName { at, len } => {
                data.segment("UnknownName").index(*at).index(*len);
            }
            ExpressionError::Quantities { at } => {
                data.segment("Quantities").index(*at);
            }
            ExpressionError::WrongQuantity { found } => {
                data.segment("WrongQuantity").segment(quantity_segment(*found));
            }
            ExpressionError::NoValue { operation, at } => {
                data.segment("NoValue")
                    .segment(match operation {
                        Operation::Divide => "Divide",
                        Operation::Power => "Power",
                        Operation::Root => "Root",
                        Operation::Tangent => "Tangent",
                        Operation::Overflow => "Overflow",
                    })
                    .index(*at);
            }
            ExpressionError::NotACount { value } => {
                data.segment("NotACount").number(*value);
            }
        }
    }
}

/// The segment of a quantity in a code.
fn quantity_segment(quantity: Quantity) -> &'static str {
    match quantity {
        Quantity::Plain => "Plain",
        Quantity::Length => "Length",
        Quantity::Angle => "Angle",
    }
}

impl Coded for VariableError {
    fn describe(&self, data: &mut ErrorData) {
        data.segment("Variable");
        match self {
            VariableError::BadName { row } => {
                data.segment("BadName").index(*row);
            }
            VariableError::Reserved { row } => {
                data.segment("Reserved").index(*row);
            }
            VariableError::Duplicate { row } => {
                data.segment("Duplicate").index(*row);
            }
            VariableError::Expression { row, error } => {
                data.index(*row);
                error.describe(data);
            }
            VariableError::Cycle { row } => {
                data.segment("Cycle").index(*row);
            }
            VariableError::Upstream { row, on } => {
                data.segment("Upstream").index(*row).index(*on);
            }
        }
    }
}

impl Coded for VariableRefusal {
    fn describe(&self, data: &mut ErrorData) {
        match self {
            VariableRefusal::Table(errors) => errors
                .first()
                .expect("a table is refused with its errors, at least one")
                .describe(data),
            VariableRefusal::InUse { row, users } => {
                data.segment("Variable").segment("InUse").objects(users).index(*row);
            }
            VariableRefusal::Feature { feature, refusal } => {
                data.objects([feature]);
                refusal.describe(data);
            }
        }
    }
}

impl Coded for DriverRefusal {
    fn describe(&self, data: &mut ErrorData) {
        match self {
            DriverRefusal::Missing { .. } => {
                data.segment("Driver").segment("Missing");
            }
            DriverRefusal::Number { error, .. } => error.describe(data),
            DriverRefusal::Dimension { dimension, error } => {
                data.objects([dimension]);
                error.describe(data);
            }
            DriverRefusal::OutOfRange { object, range } => {
                data.objects([object]);
                SketchError::OutOfRange(*range).describe(data);
            }
            DriverRefusal::Pattern { pattern, error } => {
                data.objects([pattern]);
                error.describe(data);
            }
            &DriverRefusal::InstanceCount {
                ref pattern,
                count,
                limit,
            } => {
                data.objects([pattern]);
                SketchError::InstanceCount { count, limit }.describe(data);
            }
        }
    }
}

impl Coded for FontError {
    fn describe(&self, data: &mut ErrorData) {
        data.segment("Font");
        match self {
            FontError::Missing(_) => {
                data.segment("Missing");
            }
            FontError::Unsupported(_) => {
                data.segment("Unsupported");
            }
            FontError::Malformed(_) => {
                data.segment("Malformed");
            }
            FontError::TooLarge => {
                data.segment("TooLarge").number(MAX_FONT_BYTES as f64);
            }
            FontError::TooComplex => {
                data.segment("TooComplex");
            }
            FontError::Taken(_) => {
                data.segment("Taken");
            }
            FontError::RightToLeft(c) => {
                data.segment("RightToLeft").number(f64::from(u32::from(*c)));
            }
        }
    }
}

/// Which computation of an inspection of the Evaluate tab failed for a face or an edge.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum InspectError {
    /// The area of a face.
    Area,
    /// The length of an edge or of a piece of it.
    Length,
    /// The places where a parameter line of a face meets its boundary.
    Crossings,
    /// The curvature of a face, whose surface is singular around the point.
    Curvature,
}

/// Solids that could not be written as a file for other systems: `Export.<variant>` with the object it names.
struct Unexported<'a>(&'a StepWriteError, Option<&'a Name>);

impl Coded for Unexported<'_> {
    fn describe(&self, data: &mut ErrorData) {
        data.segment("Export").segment(match self.0 {
            StepWriteError::NoSolid => "NoSolid",
            StepWriteError::NotSolid(_) => "NotSolid",
            StepWriteError::Surface(_) => "Surface",
            StepWriteError::Curve(_) => "Curve",
            StepWriteError::Region(_) => "Region",
            StepWriteError::Gap(_) => "Gap",
            StepWriteError::Seam(_) => "Seam",
        });
        data.objects(self.1);
    }
}

/// Solids that could not be written as an STL file: `ExportStl.<variant>` with the object or the number it names.
struct UnexportedStl<'a>(&'a StlWriteError, Option<&'a Name>);

impl Coded for UnexportedStl<'_> {
    fn describe(&self, data: &mut ErrorData) {
        data.segment("ExportStl");
        match *self.0 {
            StlWriteError::NoSolid => {
                data.segment("NoSolid");
            }
            StlWriteError::NotSolid(_) => {
                data.segment("NotSolid");
            }
            StlWriteError::TooFine(finest) => {
                data.segment("TooFine").number(finest);
            }
            StlWriteError::Incomplete(_) => {
                data.segment("Incomplete");
            }
            StlWriteError::TooLarge(most) => {
                data.segment("TooLarge").number(most as f64);
            }
            StlWriteError::Rounding(_) => {
                data.segment("Rounding");
            }
        }
        data.objects(self.1);
    }
}

/// An object that could not be measured: `Measure.<computation>` with the object.
struct Unmeasured<'a>(&'a Name, &'static str);

impl Coded for Unmeasured<'_> {
    fn describe(&self, data: &mut ErrorData) {
        data.segment("Measure").segment(self.1).objects([self.0]);
    }
}

impl Coded for LookError {
    fn describe(&self, data: &mut ErrorData) {
        data.segment("Look");
        match self {
            LookError::MaterialCode(_) => {
                data.segment("Material");
            }
            LookError::Color(value) => {
                data.segment("Color").number(*value);
            }
            LookError::Roughness(value) => {
                data.segment("Roughness").number(*value);
            }
            LookError::Layer(value) => {
                data.segment("Layer").number(*value);
            }
            LookError::ToolDiameter(value) => {
                data.segment("ToolDiameter").number(*value);
            }
            LookError::Scale(value) => {
                data.segment("Scale").number(*value);
            }
        }
    }
}

/// A reference that could not be made: `Reference.<variant>`.
struct MadeReference<'a>(&'a ReferenceError);

impl Coded for MadeReference<'_> {
    fn describe(&self, data: &mut ErrorData) {
        data.segment("Reference");
        self.0.describe(data);
    }
}

/// An object that is not in the input of the feature that refers to it: `Reference.NotInInput` with the object.
struct NotInInput<'a>(&'a Name);

impl Coded for NotInInput<'_> {
    fn describe(&self, data: &mut ErrorData) {
        data.segment("Reference").segment("NotInInput").objects([self.0]);
    }
}

/// An object that no longer exists where the feature that refers to it builds: `Reference.Lost` with the object.
struct LostObject<'a>(&'a Name);

impl Coded for LostObject<'_> {
    fn describe(&self, data: &mut ErrorData) {
        data.segment("Reference").segment("Lost").objects([self.0]);
    }
}

#[cfg(test)]
mod tests {
    use pm_errors::BugId;
    use pm_features::OperationKind;
    use pm_naming::Token;

    use super::*;

    fn face() -> Name {
        Name::numbered(None, Token::Extrude, 1)
    }

    #[test]
    fn an_error_of_an_assembly_codes_its_path_after_the_objects_of_the_wrapped_error() {
        use crate::file::assembly::AssemblyFileError;
        use pm_assembly::{DefinitionId, OccurrencePath};
        let mut names = NameTable::new();
        let (outer, inner) = (
            Name::numbered(None, Token::Component, 2),
            Name::numbered(None, Token::Component, 1),
        );
        let path = OccurrencePath::new(vec![outer.clone(), inner.clone()]);
        let candidates = vec![face()];
        let error = AssemblyError::Reference {
            path: path.clone(),
            error: ReferenceError::Unclear(candidates),
        };
        let view = error_view(&error, &mut names);
        assert_eq!(view.code, "Reference.Unclear");
        assert_eq!(view.objects, names.ids(&[face(), outer.clone(), inner.clone()]));
        let view = error_view(&AssemblyError::ComponentLost { path }, &mut names);
        assert_eq!(view.code, "Reference.Lost", "a lost component is a lost reference");
        let pattern = Name::numbered(None, Token::ComponentLinearPattern, 1);
        let error = AssemblyError::Pattern {
            pattern: pattern.clone(),
            error: FeatureError::Parameter(ParameterError::LengthNotPositive { length: -2.0 }),
        };
        let view = error_view(&error, &mut names);
        assert_eq!(view.code, "Pattern.Parameter.LengthNotPositive");
        assert_eq!((view.objects, view.numbers), (names.ids(&[pattern]), vec![-2.0]));
        let view = error_view(
            &AssemblyFileError::PoseNotRigid {
                component: outer.clone(),
            },
            &mut names,
        );
        assert_eq!(
            (view.code.as_str(), view.objects),
            ("File.PoseNotRigid", names.ids(&[outer]))
        );
        let cycle = AssemblyFileError::Document(AssemblyError::DefinitionCycle {
            definition: DefinitionId(4),
        });
        let view = error_view(&cycle, &mut names);
        assert_eq!((view.code.as_str(), view.numbers), ("File.DefinitionCycle", vec![4.0]));
        let view = error_view(
            &AssemblyError::DefinitionCycle {
                definition: DefinitionId(4),
            },
            &mut names,
        );
        assert_eq!(
            view.code, "Definition.Cycle",
            "an edit names the cycle outside of a file"
        );
        let placed = AssemblyFileError::Document(AssemblyError::MirrorImagePlaced {
            definition: DefinitionId(3),
        });
        let view = error_view(&placed, &mut names);
        assert_eq!(
            (view.code.as_str(), view.numbers),
            ("Definition.MirrorPlaced", vec![3.0]),
            "an error of the document a file describes keeps its own code"
        );
        let unmeasured = AssemblyError::Measure {
            definition: DefinitionId(2),
            error: MeasureError::Area,
        };
        let view = error_view(&unmeasured, &mut names);
        assert_eq!(
            (view.code.as_str(), view.numbers),
            ("Definition.Measure.Area", vec![2.0]),
            "a definition that cannot be measured is told apart from a body of the part"
        );
    }

    #[test]
    fn a_mate_error_names_its_mates_before_the_objects_and_numbers_of_its_cause() {
        use pm_assembly::{ElementKind, MateCode, OccurrencePath};
        let mut names = NameTable::new();
        let (first, second) = (
            Name::numbered(None, Token::Mate, 1),
            Name::numbered(None, Token::Mate, 2),
        );
        let component = Name::numbered(None, Token::Component, 3);
        let unsupported = MateError::Unsupported {
            mate: first.clone(),
            kind: MateCode::Coincident,
            a: ElementKind::Point,
            b: ElementKind::Plane,
        };
        let view = error_view(&AssemblyError::Mate(Box::new(unsupported)), &mut names);
        assert_eq!(
            (view.code.as_str(), view.objects, view.numbers),
            ("Mate.Unsupported", names.ids(std::slice::from_ref(&first)), vec![])
        );
        let conflict = MateError::Conflict {
            mates: vec![first.clone(), second.clone()],
            residual: 2.5,
        };
        let view = error_view(&conflict, &mut names);
        assert_eq!(
            (view.code.as_str(), view.objects, view.numbers),
            ("Mate.Conflict", names.ids(&[first.clone(), second]), vec![2.5]),
            "every mate of a conflict is named"
        );
        let lost = MateError::Reference {
            mate: first.clone(),
            error: Box::new(AssemblyError::ComponentLost {
                path: OccurrencePath::top(component.clone()),
            }),
        };
        let view = error_view(&lost, &mut names);
        assert_eq!(
            (view.code.as_str(), view.objects),
            ("Mate.Reference.Reference.Lost", names.ids(&[first.clone(), component])),
            "the mate, then the cause with its objects"
        );
        let reversed = MateError::Parameter {
            mate: first.clone(),
            error: MateParameterError::LimitsReversed { min: 3.0, max: 1.0 },
        };
        let view = error_view(&reversed, &mut names);
        assert_eq!(
            (view.code.as_str(), view.objects, view.numbers),
            (
                "Parameter.LimitsReversed",
                names.ids(std::slice::from_ref(&first)),
                vec![3.0, 1.0]
            ),
            "a parameter of a mate is coded as a parameter of a feature"
        );
        // The codes of the further roles and of the feet on paths name the mate alone.
        let mate = || first.clone();
        for (error, code) in [
            (MateError::SidesMixed { mate: mate() }, "Mate.SidesMixed"),
            (MateError::NotAGroove { mate: mate() }, "Mate.NotAGroove"),
            (MateError::NotPlanar { mate: mate() }, "Mate.NotPlanar"),
            (MateError::NotAChain { mate: mate() }, "Mate.NotAChain"),
            (MateError::FootLost { mate: mate() }, "Mate.FootLost"),
            (MateError::FootAmbiguous { mate: mate() }, "Mate.FootAmbiguous"),
            (MateError::NotASlot { mate: mate() }, "Mate.NotASlot"),
        ] {
            let view = error_view(&error, &mut names);
            assert_eq!(
                (view.code.as_str(), view.objects, view.numbers),
                (code, names.ids(std::slice::from_ref(&first)), vec![])
            );
        }
        for (error, code, value) in [
            (
                MateParameterError::ShareOutOfRange { value: 1.2 },
                "Parameter.ShareOutOfRange",
                1.2,
            ),
            (
                MateParameterError::CouplerRatioZero { value: 0.0 },
                "Parameter.CouplerRatioZero",
                0.0,
            ),
            (
                MateParameterError::RatioNotPositive { value: -2.0 },
                "Parameter.RatioNotPositive",
                -2.0,
            ),
            (
                MateParameterError::PitchNotPositive { value: 0.0 },
                "Parameter.PitchNotPositive",
                0.0,
            ),
        ] {
            let view = error_view(&MateError::Parameter { mate: mate(), error }, &mut names);
            assert_eq!(
                (view.code.as_str(), view.objects, view.numbers),
                (code, names.ids(std::slice::from_ref(&first)), vec![value])
            );
        }
    }

    #[test]
    fn the_offset_of_a_solid_and_the_round_it_cannot_build_again_are_coded_with_their_objects() {
        // The failures of a Move Face on the ball and the column: the moved faces no longer meet along an edge, the
        // edges of a face pass each other, a round taken out cannot be built again; and that of a Hollow whose wall is
        // uneven. Each names its objects.
        use pm_arena::Id;
        use pm_operations::{BlendError, RebuildError, SkinFace};
        use pm_topology::{EdgeId, FaceId, VertexId};
        let mut names = NameTable::new();
        let round = Name::numbered(None, Token::Fillet, 1);
        let cases = [
            (
                OperationError::Skin(SkinError::EdgeLost(EdgeId::from_index(11))),
                face(),
                "Operation.Offset.EdgeLost",
            ),
            (
                OperationError::Skin(SkinError::LoopsPass(FaceId::from_index(13))),
                face(),
                "Operation.Offset.LoopsPass",
            ),
            (
                OperationError::Skin(SkinError::SurfaceEnds(FaceId::from_index(0))),
                face(),
                "Operation.Offset.SurfaceEnds",
            ),
            (
                OperationError::UnevenWall(SkinFace::Step(EdgeId::from_index(7))),
                face(),
                "Operation.Offset.UnevenWall",
            ),
            (
                OperationError::OffsetFaces(OffsetFacesError::Skin(SkinError::SurfaceEnds(FaceId::from_index(0)))),
                face(),
                "Operation.Offset.SurfaceEnds",
            ),
            (
                OperationError::Thicken(ThickenError::Skin(SkinError::Crosses(
                    SkinFace::Image(FaceId::from_index(0)),
                    SkinFace::Image(FaceId::from_index(0)),
                ))),
                face(),
                "Operation.Thicken.LayersCross",
            ),
            (
                OperationError::Rebuild(RebuildError::Fails(
                    vec![FaceId::from_index(16)],
                    Box::new(BlendError::NoCap(VertexId::from_index(4))),
                )),
                round.clone(),
                "Operation.Offset.Blend",
            ),
            (
                OperationError::Rebuild(RebuildError::InTheWay(FaceId::from_index(16))),
                round,
                "Operation.Offset.BlendInTheWay",
            ),
        ];
        for (error, object, code) in cases {
            let failure = OperationFailure {
                operation: OperationKind::OffsetSolid,
                error,
                objects: vec![object.clone()],
                position: None,
            };
            let view = error_view(&FeatureError::Operation(failure), &mut names);
            assert_eq!(view.code, code);
            assert_eq!(view.objects, vec![names.id(&object)], "{code}");
        }
    }

    #[test]
    fn a_vertex_that_is_gone_on_the_way_tells_how_far_its_faces_had_moved() {
        use pm_arena::Id;
        use pm_topology::VertexId;

        let error = SkinError::VertexEnds {
            vertex: VertexId::from_index(4),
            at: 1.25,
        };
        for (operation, error, code) in [
            (
                OperationKind::OffsetFaces,
                OperationError::OffsetFaces(OffsetFacesError::Skin(error)),
                "Operation.Offset.VertexEnds",
            ),
            (
                OperationKind::Thicken,
                OperationError::Thicken(ThickenError::Skin(error)),
                "Operation.Thicken.VertexEnds",
            ),
        ] {
            let mut names = NameTable::new();
            let failure = OperationFailure {
                operation,
                error,
                objects: vec![face()],
                position: None,
            };
            let view = error_view(&FeatureError::Operation(failure), &mut names);
            assert_eq!((view.code.as_str(), view.numbers), (code, vec![1.25]));
        }
    }

    #[test]
    fn faces_that_part_in_a_wall_tell_their_edge_the_place_and_the_angle() {
        use pm_arena::Id;
        use pm_topology::EdgeId;

        let mut names = NameTable::new();
        let at = Vec3::new(1.0, 2.0, 3.0);
        let error = ThickenError::FacesPart {
            edge: EdgeId::from_index(3),
            at: 0.5,
            angle: 2.5,
        };
        let failure = OperationFailure {
            operation: OperationKind::Thicken,
            error: OperationError::Thicken(error),
            objects: vec![face()],
            position: Some(at),
        };
        let view = error_view(&FeatureError::Operation(failure), &mut names);
        assert_eq!(
            (view.code.as_str(), view.objects, view.numbers, view.position),
            (
                "Operation.Thicken.FacesPart",
                names.ids(&[face()]),
                vec![2.5],
                Some([1.0, 2.0, 3.0])
            ),
        );
    }

    #[test]
    fn an_offset_of_which_nothing_is_left_tells_its_widest_face_and_from_which_distance_on() {
        use pm_arena::Id;
        use pm_topology::FaceId;

        let mut names = NameTable::new();
        let error = OffsetFacesError::NothingLeft {
            face: FaceId::from_index(3),
            reach: 2.5,
        };
        let failure = OperationFailure {
            operation: OperationKind::OffsetFaces,
            error: OperationError::OffsetFaces(error),
            objects: vec![face()],
            position: None,
        };
        let view = error_view(&FeatureError::Operation(failure), &mut names);
        assert_eq!(
            (view.code.as_str(), view.objects, view.numbers),
            ("Operation.Offset.NothingLeft", names.ids(&[face()]), vec![2.5]),
        );
    }

    #[test]
    fn extending_to_a_fold_identifies_the_surface_and_distinguishes_a_boundary_crossing() {
        use pm_arena::Id;
        use pm_geometry::DomainLimit;
        use pm_topology::FaceId;

        let mut names = NameTable::new();
        let id = FaceId::from_index(1);
        let object = face();
        for (error, code) in [
            (
                ExtendError::SurfaceEnds(id, DomainLimit::Folds),
                "Operation.Extend.SurfaceFolds",
            ),
            (
                ExtendError::SurfaceEnds(id, DomainLimit::Pole),
                "Operation.Extend.SurfaceEnds",
            ),
            (ExtendError::CrossesItself(id), "Operation.Extend.CrossesItself"),
        ] {
            let failure = OperationFailure {
                operation: OperationKind::ExtendEdges,
                error: OperationError::Extend(error),
                objects: vec![object.clone()],
                position: None,
            };
            let view = error_view(&FeatureError::Operation(failure), &mut names);
            assert_eq!(view.code, code);
            assert_eq!(view.objects, vec![names.id(&object)]);
        }
    }

    #[test]
    fn the_code_is_the_path_of_the_variants() {
        let mut names = NameTable::new();
        let view = error_view(
            &FeatureError::Parameter(ParameterError::LengthNotPositive { length: -2.0 }),
            &mut names,
        );
        assert_eq!(view.code, "Parameter.LengthNotPositive");
        assert_eq!(view.numbers, vec![-2.0]);
        assert!(view.objects.is_empty());
        let view = error_view(
            &FeatureError::Parameter(ParameterError::DistanceNegative { distance: -3.0 }),
            &mut names,
        );
        assert_eq!(
            (view.code.as_str(), view.numbers),
            ("Parameter.DistanceNegative", vec![-3.0])
        );
        let failure = OperationFailure {
            operation: OperationKind::PlanarSheet,
            error: OperationError::Profile(ProfileError::GapAtCorner { r#loop: 1, corner: 4 }),
            objects: vec![face()],
            position: Some(Vec3::new(1.0, 2.0, 3.0)),
        };
        let view = error_view(&FeatureError::Operation(failure), &mut names);
        assert_eq!(view.code, "Operation.Profile.GapAtCorner");
        assert_eq!(view.numbers, vec![1.0, 4.0]);
        assert_eq!(view.objects, vec![names.id(&face())]);
        assert_eq!(view.position, Some([1.0, 2.0, 3.0]));
    }

    #[test]
    fn a_loft_codes_a_section_by_its_index_with_its_sketch_and_an_end_as_a_segment() {
        let mut names = NameTable::new();
        let sketch = Name::numbered(None, Token::Sketch, 2);
        let failure = |error, objects| {
            FeatureError::Operation(OperationFailure {
                operation: OperationKind::Loft,
                error: OperationError::Loft(Box::new(error)),
                objects,
                position: None,
            })
        };
        let view = error_view(
            &failure(LoftError::LoopCountMismatch(1), vec![sketch.clone()]),
            &mut names,
        );
        assert_eq!(view.code, "Operation.Loft.LoopCountMismatch");
        assert_eq!(view.numbers, vec![1.0]);
        assert_eq!(view.objects, vec![names.id(&sketch)]);
        let view = error_view(
            &failure(
                LoftError::Reverses {
                    end: SweepEnd::End,
                    at: Vec3::ZERO,
                },
                vec![sketch.clone()],
            ),
            &mut names,
        );
        assert_eq!(view.code, "Operation.Loft.Reverses.End");
        assert!(view.numbers.is_empty());
        let view = error_view(
            &failure(
                LoftError::Folds {
                    piece: 3,
                    at: Vec3::ZERO,
                },
                Vec::new(),
            ),
            &mut names,
        );
        assert_eq!((view.code.as_str(), view.numbers), ("Operation.Loft.Folds", vec![3.0]));
        let view = error_view(
            &FeatureError::Parameter(ParameterError::SectionNotConnected { sketch: sketch.clone() }),
            &mut names,
        );
        assert_eq!(view.code, "Parameter.SectionNotConnected");
        assert_eq!(view.objects, vec![names.id(&sketch)]);
        let view = error_view(&FeatureError::Parameter(ParameterError::TooFewSections), &mut names);
        assert_eq!(view.code, "Parameter.TooFewSections");
        let view = error_view(
            &failure(
                LoftError::ConnectionsCross {
                    section: 1,
                    at: Vec3::new(1.0, 2.0, 3.0),
                },
                vec![sketch.clone()],
            ),
            &mut names,
        );
        assert_eq!(view.code, "Operation.Loft.ConnectionsCross");
        assert_eq!(view.numbers, vec![1.0]);
        assert_eq!(view.objects, vec![names.id(&sketch)]);
        let view = error_view(
            &FeatureError::Parameter(ParameterError::ConnectionNotOnSection { connection: 2 }),
            &mut names,
        );
        assert_eq!(
            (view.code.as_str(), view.numbers),
            ("Parameter.ConnectionNotOnSection", vec![2.0])
        );
        let guide = Name::numbered(None, Token::Arc, 4);
        let view = error_view(
            &failure(
                LoftError::GuideMissesSection { guide: 0, section: 1 },
                vec![sketch.clone(), guide.clone()],
            ),
            &mut names,
        );
        assert_eq!(
            (view.code.as_str(), view.numbers, view.objects),
            (
                "Operation.Loft.GuideMissesSection",
                vec![0.0, 1.0],
                vec![names.id(&sketch), names.id(&guide)]
            )
        );
        let view = error_view(
            &failure(LoftError::GuideMeetsSectionTwice { guide: 0, section: 0 }, Vec::new()),
            &mut names,
        );
        assert_eq!(view.code, "Operation.Loft.GuideMeetsSectionTwice");
        let at = Vec3::ZERO;
        let reverses = LoftError::GuideReverses {
            guide: 2,
            section: 1,
            at,
        };
        let view = error_view(&failure(reverses, Vec::new()), &mut names);
        assert_eq!(
            (view.code.as_str(), view.numbers),
            ("Operation.Loft.GuideReverses", vec![2.0, 1.0])
        );
        let view = error_view(
            &failure(LoftError::GuideTurnsBack { guide: 2, at }, Vec::new()),
            &mut names,
        );
        assert_eq!(
            (view.code.as_str(), view.numbers),
            ("Operation.Loft.GuideTurnsBack", vec![2.0])
        );
        let view = error_view(
            &FeatureError::Parameter(ParameterError::GuideNotCurve { guide: guide.clone() }),
            &mut names,
        );
        assert_eq!(
            (view.code.as_str(), view.objects),
            ("Parameter.GuideNotCurve", vec![names.id(&guide)])
        );
        let line = Name::numbered(None, Token::Line, 2);
        let view = error_view(
            &failure(
                LoftError::GuideCorner { guide: 1, joint: 2 },
                vec![guide.clone(), line.clone()],
            ),
            &mut names,
        );
        assert_eq!(
            (view.code.as_str(), view.numbers, view.objects),
            (
                "Operation.Loft.GuideCorner",
                vec![1.0, 2.0],
                vec![names.id(&guide), names.id(&line)]
            )
        );
        let view = error_view(
            &FeatureError::Parameter(ParameterError::GuidesBranch(vec![guide.clone(), line.clone()])),
            &mut names,
        );
        assert_eq!(
            (view.code.as_str(), view.objects),
            ("Parameter.GuidesBranch", vec![names.id(&guide), names.id(&line)])
        );
    }

    #[test]
    fn a_profile_crossing_a_wall_names_both_participants_at_the_violation() {
        let edge = Name::numbered(None, Token::Line, 3);
        let point = Vec3::new(1.0, 2.0, 3.0);
        let error = BlendError::WrongMaterial(
            <pm_topology::EdgeId as pm_arena::Id>::from_index(3),
            <pm_topology::FaceId as pm_arena::Id>::from_index(4),
            point,
            pm_numerics::Range::new(-2.0, -1.0),
        );
        let failure = OperationFailure {
            operation: OperationKind::Blend,
            error: OperationError::Blend(Box::new(error)),
            objects: vec![edge.clone(), face()],
            position: Some(point),
        };
        let mut names = NameTable::new();
        let view = error_view(&FeatureError::Operation(failure), &mut names);
        assert_eq!(view.code, "Operation.Blend.WrongMaterial");
        assert_eq!(view.objects, vec![names.id(&edge), names.id(&face())]);
        assert_eq!(view.position, Some([1.0, 2.0, 3.0]));
    }

    #[test]
    fn a_second_rim_in_a_corner_is_named_after_the_edge_of_its_chain() {
        let [chosen, second] = [3, 4].map(|n| Name::numbered(None, Token::Line, n));
        let error = BlendError::TakesAnotherEdge(
            <pm_topology::EdgeId as pm_arena::Id>::from_index(3),
            <pm_topology::EdgeId as pm_arena::Id>::from_index(4),
        );
        let failure = OperationFailure {
            operation: OperationKind::Blend,
            error: OperationError::Blend(Box::new(error)),
            objects: vec![chosen.clone(), second.clone()],
            position: None,
        };
        let mut names = NameTable::new();
        let view = error_view(&FeatureError::Operation(failure), &mut names);
        assert_eq!(view.code, "Operation.Blend.TakesAnotherEdge");
        assert_eq!(view.objects, vec![names.id(&chosen), names.id(&second)]);
    }

    #[test]
    fn an_end_in_front_of_a_wall_is_named_by_its_vertex_and_the_wall() {
        let end = Name::numbered(None, Token::Point, 5);
        let error = BlendError::WallBeyondEnd(
            <pm_topology::VertexId as pm_arena::Id>::from_index(3),
            <pm_topology::FaceId as pm_arena::Id>::from_index(4),
            [Vec3::X, Vec3::Y],
        );
        let failure = OperationFailure {
            operation: OperationKind::Blend,
            error: OperationError::Blend(Box::new(error)),
            objects: vec![end.clone(), face()],
            position: Some(Vec3::X),
        };
        let mut names = NameTable::new();
        let view = error_view(&FeatureError::Operation(failure), &mut names);
        assert_eq!(view.code, "Operation.Blend.WallBeyondEnd");
        assert_eq!(view.objects, vec![names.id(&end), names.id(&face())]);
        assert_eq!(view.position, Some([1.0, 0.0, 0.0]));
    }

    #[test]
    fn an_end_in_the_opening_of_a_sheet_is_named_by_its_vertex_and_the_free_edge() {
        let (end, free) = (
            Name::numbered(None, Token::Point, 5),
            Name::numbered(None, Token::Line, 6),
        );
        let error = BlendError::SheetOpen(
            <pm_topology::VertexId as pm_arena::Id>::from_index(3),
            <pm_topology::EdgeId as pm_arena::Id>::from_index(4),
        );
        let failure = OperationFailure {
            operation: OperationKind::Blend,
            error: OperationError::Blend(Box::new(error)),
            objects: vec![end.clone(), free.clone()],
            position: Some(Vec3::X),
        };
        let mut names = NameTable::new();
        let view = error_view(&FeatureError::Operation(failure), &mut names);
        assert_eq!(view.code, "Operation.Blend.SheetOpen");
        assert_eq!(view.objects, vec![names.id(&end), names.id(&free)]);
        assert_eq!(view.position, Some([1.0, 0.0, 0.0]));
    }

    #[test]
    fn an_unverified_boundary_does_not_claim_a_tolerance_violation() {
        let edge = <pm_topology::EdgeId as pm_arena::Id>::from_index(3);
        let interval = pm_geometric_algorithms::UnverifiedInterval {
            range: pm_numerics::Range::new(0.0, 1.0),
            point: Vec3::ZERO,
            measured: 0.0,
            upper: None,
            tolerance: pm_numerics::LINEAR_RESOLUTION,
        };
        let error = BlendError::UnverifiedBoundary(pm_operations::SewPartner::Edge(edge), Box::new(interval));
        assert_eq!(error_view(&error, &mut NameTable::new()).code, "UnverifiedBoundary");
    }

    #[test]
    fn an_unresolved_section_does_not_report_a_size_limit() {
        use pm_geometry::{SectionRejection, SectionStop};
        let edge = <pm_topology::EdgeId as pm_arena::Id>::from_index(3);
        let mut names = NameTable::new();
        let mut code = |stop| error_view(&BlendError::NoSection(edge, stop), &mut names).code;
        let failure = SectionRejection::Solve {
            at: 1.0,
            error: pm_numerics::SolveError::Singular,
        };
        assert_eq!(code(SectionStop::limit(0.75)), "TooBig");
        assert_eq!(code(SectionStop::unresolved(0.75, failure)), "UnresolvedSection");
    }

    #[test]
    fn a_blend_names_what_it_does_not_resolve_yet_and_a_fillet_its_sets() {
        let mut names = NameTable::new();
        let vertex = Name::numbered(None, Token::Point, 2);
        let failure = OperationFailure {
            operation: OperationKind::Blend,
            error: OperationError::Blend(Box::new(BlendError::Unsupported(BlendUnsupported::Vertex(
                <pm_topology::VertexId as pm_arena::Id>::from_index(3),
            )))),
            objects: vec![vertex.clone()],
            position: None,
        };
        let view = error_view(&FeatureError::Operation(failure), &mut names);
        assert_eq!(view.code, "Operation.Blend.Unsupported.Vertex");
        assert_eq!(view.objects, vec![names.id(&vertex)]);
        let edge = Name::numbered(None, Token::Line, 3);
        let view = error_view(
            &FeatureError::Parameter(ParameterError::EdgeInTwoSets {
                edge: edge.clone(),
                sets: vec![0, 2],
            }),
            &mut names,
        );
        assert_eq!(view.code, "Parameter.EdgeInTwoSets");
        assert_eq!(view.objects, vec![names.id(&edge)]);
        assert_eq!(view.numbers, vec![0.0, 2.0]);
    }

    #[test]
    fn a_curve_that_gives_a_point_no_one_place_to_pierce_the_plane_is_named() {
        let mut names = NameTable::new();
        let curve = Name::numbered(None, Token::Line, 3);
        for (error, code) in [
            (
                ParameterError::NotPierced { curve: curve.clone() },
                "Parameter.NotPierced",
            ),
            (
                ParameterError::PierceTied { curve: curve.clone() },
                "Parameter.PierceTied",
            ),
        ] {
            let view = error_view(&FeatureError::Parameter(error), &mut names);
            assert_eq!(view.code, code);
            assert_eq!(view.objects, vec![names.id(&curve)]);
        }
    }

    #[test]
    fn a_failed_pierce_names_its_edge_and_where() {
        let mut names = NameTable::new();
        let edge = Name::numbered(None, Token::Line, 3);
        let view = error_view(
            &FeatureError::Parameter(ParameterError::PierceFailed {
                edge: edge.clone(),
                near: Vec3::new(4.0, 5.0, 6.0),
            }),
            &mut names,
        );
        assert_eq!(view.code, "Parameter.PierceFailed");
        assert_eq!(view.objects, vec![names.id(&edge)]);
        assert_eq!(view.position, Some([4.0, 5.0, 6.0]));
        let view = error_view(
            &FeatureError::Parameter(ParameterError::SectionFailed {
                face: edge.clone(),
                near: Vec3::new(1.0, 2.0, 3.0),
            }),
            &mut names,
        );
        assert_eq!(view.code, "Parameter.SectionFailed");
        assert_eq!(view.objects, vec![names.id(&edge)]);
        assert_eq!(view.position, Some([1.0, 2.0, 3.0]));
        let view = error_view(
            &FeatureError::Parameter(ParameterError::ProjectionUnsupported { edge: edge.clone() }),
            &mut names,
        );
        assert_eq!(view.code, "Parameter.ProjectionUnsupported");
        assert_eq!(view.objects, vec![names.id(&edge)]);
    }

    #[test]
    fn a_reference_error_keeps_the_index_of_the_reference() {
        let mut names = NameTable::new();
        let view = error_view(
            &FeatureError::Reference(2, ReferenceError::NotSingle(vec![face()])),
            &mut names,
        );
        assert_eq!(view.code, "Reference.NotSingle");
        assert_eq!(view.numbers, vec![2.0]);
        assert_eq!(view.objects.len(), 1);
    }

    #[test]
    fn sketch_errors_and_bugs_have_their_first_segment() {
        let mut names = NameTable::new();
        let sketch = error_view(&SketchError::Crowded(vec![face()]), &mut names);
        assert_eq!(sketch.code, "Sketch.Crowded");
        let report = BugReport {
            id: BugId { number: 7 },
            version: String::new(),
            kind: BugKind::DuplicateName,
            module: None,
            feature: 0,
            operation: None,
            objects: vec![face()],
        };
        let bug = error_view(&FeatureError::Internal(report), &mut names);
        assert_eq!(bug.code, "Internal.DuplicateName");
        assert_eq!(bug.numbers, vec![7.0]);
    }

    #[test]
    fn a_check_failure_lists_every_violation() {
        let mut names = NameTable::new();
        let edge = |n| Name::numbered(None, Token::Line, n);
        let failure = CheckFailure {
            body: face(),
            errors: vec![
                CheckError::EdgeTooShort {
                    edge: edge(1),
                    length: 0.001,
                },
                CheckError::EdgeTooShort {
                    edge: edge(2),
                    length: 0.002,
                },
            ],
        };
        let view = error_view(&FeatureError::Check(failure), &mut names);
        assert_eq!(view.code, "Check.EdgeTooShort");
        assert_eq!(view.objects.len(), 3);
        assert_eq!(view.numbers, vec![0.001, 0.002]);
    }

    #[test]
    fn a_check_failure_names_the_face_and_the_edges_of_loops_on_each_other() {
        let mut names = NameTable::new();
        let edge = |n| Name::numbered(None, Token::Line, n);
        let failure = CheckFailure {
            body: face(),
            errors: vec![CheckError::LoopsCoincide {
                face: face(),
                edges: [edge(1), edge(2)],
            }],
        };
        let view = error_view(&FeatureError::Check(failure), &mut names);
        assert_eq!(view.code, "Check.LoopsCoincide");
        assert_eq!(view.objects.len(), 4);
        assert!(view.numbers.is_empty());
    }

    #[test]
    fn a_check_failure_names_the_face_and_the_edges_of_loops_that_cross() {
        let mut names = NameTable::new();
        let edge = |n| Name::numbered(None, Token::Line, n);
        let failure = CheckFailure {
            body: face(),
            errors: vec![CheckError::LoopsCross {
                face: face(),
                edges: [edge(1), edge(2)],
            }],
        };
        let view = error_view(&FeatureError::Check(failure), &mut names);
        assert_eq!(view.code, "Check.LoopsCross");
        // The body, then the face and the two edges.
        assert_eq!(view.objects.len(), 4);
        assert_eq!(
            view.objects[1..],
            [names.id(&face()), names.id(&edge(1)), names.id(&edge(2))]
        );
        assert!(view.numbers.is_empty());
    }

    #[test]
    fn a_warning_is_a_code_with_its_objects() {
        let mut names = NameTable::new();
        let warning = FeatureWarning::SweepSelfIntersecting { regions: vec![face()] };
        let view = warning_view(&warning, &mut names);
        assert_eq!(view.code, "Sweep.SelfIntersecting");
        assert_eq!(view.objects.len(), 1);
        assert!(view.numbers.is_empty() && view.position.is_none());
        let lines = vec![
            Name::numbered(None, Token::Line, 1),
            Name::numbered(None, Token::Line, 2),
        ];
        let warning = FeatureWarning::RibPartlyOpen {
            entities: lines.clone(),
        };
        let view = warning_view(&warning, &mut names);
        assert_eq!(view.code, "Rib.PartlyOpen");
        assert_eq!(view.objects, lines.iter().map(|l| names.id(l)).collect::<Vec<_>>());
        assert!(view.numbers.is_empty() && view.position.is_none());
    }

    #[test]
    fn a_freeform_codes_its_failures_and_warnings_with_entries_numbered_from_one() {
        use pm_arena::Id;
        use pm_geometry::{Continuity, JOINT_LIMITS};
        use pm_topology::{EdgeId, FaceId};

        let mut names = NameTable::new();
        let (face_id, edge) = (FaceId::from_index(1), EdgeId::from_index(2));
        let operation = |error| {
            FeatureError::Operation(OperationFailure {
                operation: OperationKind::Freeform,
                error: OperationError::Freeform(error),
                objects: vec![face()],
                position: None,
            })
        };
        for (error, code, numbers) in [
            (
                FreeformError::NoChart {
                    face: face_id,
                    reason: NoChartReason::Pole,
                },
                "Operation.Freeform.NoChart.Pole",
                vec![],
            ),
            (
                FreeformError::EdgeOff {
                    edge,
                    gap: 0.25,
                    most: 0.125,
                },
                "Operation.Freeform.EdgeOff",
                vec![0.25, 0.125],
            ),
            (
                FreeformError::ToleranceNotReached {
                    face: face_id,
                    deviation: 0.5,
                },
                "Operation.Freeform.ToleranceNotReached",
                vec![0.5, 50.0],
            ),
            (
                FreeformError::NetNotOrdered {
                    face: face_id,
                    deviation: Some(0.25),
                },
                "Operation.Freeform.NetNotOrdered",
                vec![0.25, 50.0],
            ),
            (
                FreeformError::NetNotOrdered {
                    face: face_id,
                    deviation: None,
                },
                "Operation.Freeform.NetNeverOrdered",
                vec![50.0],
            ),
            (
                FreeformError::TargetRefused {
                    edge,
                    target: edge,
                    reason: TargetReason::NothingBeside,
                },
                "Operation.Freeform.TargetRefused.NothingBeside",
                vec![],
            ),
            (
                FreeformError::EdgeFolds {
                    face: face_id,
                    edge,
                    order: Continuity::G3,
                },
                "Operation.Freeform.EdgeFolds.G3",
                vec![],
            ),
            (
                FreeformError::EndsDiffer {
                    face: face_id,
                    edge,
                    order: Continuity::G2,
                },
                "Operation.Freeform.EndsDiffer.G2",
                vec![],
            ),
            (
                FreeformError::ContinuityMissed {
                    edge,
                    order: Continuity::G1,
                    measured: std::f64::consts::FRAC_PI_2,
                },
                "Operation.Freeform.ContinuityMissed.G1",
                vec![90.0, JOINT_LIMITS.angle.to_degrees()],
            ),
            (
                FreeformError::ContinuityMissed {
                    edge,
                    order: Continuity::G2,
                    measured: 0.25,
                },
                "Operation.Freeform.ContinuityMissed.G2",
                vec![25.0, 0.5],
            ),
            (
                FreeformError::SidesNotOrdered { face: face_id },
                "Operation.Freeform.SidesNotOrdered",
                vec![50.0],
            ),
            (
                FreeformError::EditsOnPieces { face: face_id },
                "Operation.Freeform.EditsOnPieces",
                vec![],
            ),
            (
                FreeformError::CornerOffTangent {
                    edge,
                    angle: std::f64::consts::FRAC_PI_2,
                },
                "Operation.Freeform.CornerOffTangent",
                vec![90.0],
            ),
            (
                FreeformError::Folds {
                    face: face_id,
                    entry: None,
                },
                "Operation.Freeform.BaseFolds",
                vec![],
            ),
            (
                FreeformError::Folds {
                    face: face_id,
                    entry: Some(2),
                },
                "Operation.Freeform.Folds",
                vec![3.0],
            ),
            (
                FreeformError::NotSymmetric {
                    face: face_id,
                    entry: 0,
                },
                "Operation.Freeform.NotSymmetric",
                vec![1.0],
            ),
        ] {
            let view = error_view(&operation(error), &mut names);
            assert_eq!((view.code.as_str(), view.numbers), (code, numbers));
            assert_eq!(view.objects, vec![names.id(&face())]);
        }
        for (error, code, numbers) in [
            (
                ParameterError::SpansBelowCubic { degree: 2, spans: 3 },
                "Parameter.SpansBelowCubic",
                vec![2.0, 3.0],
            ),
            (
                ParameterError::JointOutOfRange {
                    condition: 0,
                    value: -2.0,
                },
                "Parameter.JointOutOfRange",
                vec![1.0, -2.0],
            ),
            (
                ParameterError::NetToleranceTooFine { value: 1e-7 },
                "Parameter.NetToleranceTooFine",
                vec![1e-7, LINEAR_RESOLUTION],
            ),
            (
                ParameterError::RadiusOutOfRange { entry: 1, value: -1.0 },
                "Parameter.RadiusOutOfRange",
                vec![2.0, -1.0],
            ),
            (
                ParameterError::EntryPointOutside {
                    entry: 0,
                    point: [4, 7],
                },
                "Parameter.EntryPointOutside",
                vec![1.0, 4.0, 7.0],
            ),
            (
                ParameterError::CurvesInNoPlane { deviation: 2.5 },
                "Parameter.CurvesInNoPlane",
                vec![2.5],
            ),
        ] {
            let view = error_view(&FeatureError::Parameter(error), &mut names);
            assert_eq!((view.code.as_str(), view.numbers), (code, numbers));
        }
        let view = warning_view(&FeatureWarning::PlaneNearCurves { deviation: 0.02 }, &mut names);
        assert_eq!((view.code.as_str(), view.numbers), ("Plane.CurvesNotFlat", vec![0.02]));
        let other = Name::numbered(None, Token::Line, 1);
        for (closing, code) in [
            (GapClosing::Rim, "Meow.GapClosedAlongRim"),
            (GapClosing::Line, "Meow.GapClosedByLine"),
            (GapClosing::Vertex, "Meow.GapClosedByVertex"),
        ] {
            let gap = ClosedGap {
                between: [face(), other.clone()],
                at: Vec3::new(1.0, 2.0, 3.0),
                length: 0.04,
                closing,
            };
            let view = warning_view(&FeatureWarning::BoundaryGapClosed(gap), &mut names);
            assert_eq!(
                view,
                ErrorView {
                    code: code.to_string(),
                    objects: vec![names.id(&face()), names.id(&other)],
                    numbers: vec![0.04],
                    position: Some([1.0, 2.0, 3.0]),
                }
            );
        }
        let gap = ClosedGap {
            between: [face(), other],
            at: Vec3::ZERO,
            length: 0.005,
            closing: GapClosing::Line,
        };
        let failure = OperationFailure {
            operation: OperationKind::MeowFill,
            objects: gap.between.to_vec(),
            position: Some(gap.at),
            error: OperationError::Meow(MeowError::OverGap(Box::new(gap), MeowFailure::OffEdges)),
        };
        let view = error_view(&FeatureError::Operation(failure), &mut names);
        assert_eq!(view.code, "Operation.Meow.OverGap.Operation.Meow.OffEdges");
        assert_eq!((view.objects.len(), view.numbers), (2, vec![0.005]));
        let view = warning_view(&FeatureWarning::GuideEdgeTaken { edge: face() }, &mut names);
        assert_eq!(
            (view.code.as_str(), view.objects),
            ("Loft.GuideEdgeTaken", vec![names.id(&face())])
        );
        let view = warning_view(&FeatureWarning::ConditionUnused { edge: face() }, &mut names);
        assert_eq!(
            (view.code.as_str(), view.objects),
            ("Freeform.ConditionUnused", vec![names.id(&face())])
        );
        let missed = FeatureWarning::ContinuityMissed {
            edge: face(),
            order: Continuity::G1,
            measured: std::f64::consts::FRAC_PI_2,
        };
        let view = warning_view(&missed, &mut names);
        assert_eq!(
            (view.code.as_str(), view.numbers),
            ("Freeform.ContinuityMissed.G1", vec![90.0])
        );
        let missed = FeatureWarning::ContinuityMissed {
            edge: face(),
            order: Continuity::G2,
            measured: 0.25,
        };
        assert_eq!(warning_view(&missed, &mut names).numbers, vec![25.0]);
        let off = FeatureWarning::CornerOffTangent {
            edge: face(),
            angle: std::f64::consts::FRAC_PI_2,
        };
        let view = warning_view(&off, &mut names);
        assert_eq!(
            (view.code.as_str(), view.numbers),
            ("Freeform.CornerOffTangent", vec![90.0])
        );
        for (jumps_both_ways, code) in [(false, "Freeform.TakenOff"), (true, "Freeform.TakenOffUncut")] {
            let taken_off = FeatureWarning::TakenOff {
                face: face(),
                edge: Name::numbered(None, Token::Line, 1),
                gap: 0.25,
                most: 0.125,
                jumps_both_ways,
            };
            let view = warning_view(&taken_off, &mut names);
            let objects = vec![names.id(&face()), names.id(&Name::numbered(None, Token::Line, 1))];
            assert_eq!(
                (view.code.as_str(), view.objects, view.numbers),
                (code, objects, vec![0.25, 0.125])
            );
        }
        let view = warning_view(&FeatureWarning::NetBound { face: face() }, &mut names);
        assert_eq!(
            (view.code.as_str(), view.objects),
            ("Freeform.NetBound", vec![names.id(&face())])
        );
        for (warning, code) in [
            (FeatureWarning::EditsReplaced { entry: 0 }, "Freeform.EditsReplaced"),
            (FeatureWarning::EditsBound { entry: 0 }, "Freeform.EditsBound"),
        ] {
            let view = warning_view(&warning, &mut names);
            assert_eq!((view.code.as_str(), view.numbers), (code, vec![1.0]));
        }
    }

    #[test]
    fn a_pipe_cut_codes_its_failures_with_the_radius_and_the_tolerance_they_name() {
        use pm_arena::Id;
        use pm_numerics::Vec3;
        use pm_topology::{EdgeId, FaceId, VertexId};

        let mut names = NameTable::new();
        let (edge, vertex) = (EdgeId::from_index(1), VertexId::from_index(2));
        for (error, code, numbers) in [
            (PipeCutError::Folds(edge, 2.5), "Operation.PipeCut.Folds", vec![2.5]),
            (
                PipeCutError::UnsupportedEdge(edge),
                "Operation.PipeCut.UnsupportedEdge",
                vec![],
            ),
            (PipeCutError::Cusp(vertex), "Operation.PipeCut.Cusp", vec![]),
            (
                PipeCutError::ToleranceExceeded(Vec3::ZERO, 0.25),
                "Operation.PipeCut.ToleranceExceeded",
                vec![0.25],
            ),
            (
                PipeCutError::BelowMinimumSize(vertex, VertexId::from_index(3)),
                "Operation.PipeCut.BelowMinimumSize",
                vec![],
            ),
            (PipeCutError::SeamedRing(edge), "Operation.PipeCut.SeamedRing", vec![]),
            (
                PipeCutError::NoRing(FaceId::from_index(4)),
                "Operation.PipeCut.NoRing",
                vec![],
            ),
        ] {
            let failure = FeatureError::Operation(OperationFailure {
                operation: OperationKind::PipeCut,
                error: OperationError::PipeCut(Box::new(error)),
                objects: vec![face()],
                position: None,
            });
            let view = error_view(&failure, &mut names);
            assert_eq!((view.code.as_str(), view.numbers), (code, numbers));
            assert_eq!(view.objects, vec![names.id(&face())]);
        }
    }

    #[test]
    fn a_cut_along_a_line_of_a_surface_codes_its_failures_with_the_tolerance_they_name() {
        use pm_arena::Id;
        use pm_numerics::Vec3;
        use pm_topology::VertexId;

        let mut names = NameTable::new();
        let (a, b) = (VertexId::from_index(1), VertexId::from_index(2));
        for (error, code, numbers) in [
            (ParameterCutError::AtPole, "Operation.ParameterCut.AtPole", vec![]),
            (
                ParameterCutError::Crowded(GroupError::ToleranceExceeded(Vec3::ZERO, 0.25)),
                "Operation.ParameterCut.ToleranceExceeded",
                vec![0.25],
            ),
            (
                ParameterCutError::Crowded(GroupError::BelowMinimumSize(a, b)),
                "Operation.ParameterCut.BelowMinimumSize",
                vec![],
            ),
        ] {
            let failure = FeatureError::Operation(OperationFailure {
                operation: OperationKind::ParameterCut,
                error: OperationError::ParameterCut(Box::new(error)),
                objects: vec![face()],
                position: None,
            });
            let view = error_view(&failure, &mut names);
            assert_eq!((view.code.as_str(), view.numbers), (code, numbers));
            assert_eq!(view.objects, vec![names.id(&face())]);
        }
    }

    #[test]
    fn a_mutual_trim_codes_what_does_not_divide_what_crowds_and_a_piece_without_area() {
        use pm_arena::Id;
        use pm_topology::FaceId;

        let mut names = NameTable::new();
        let parameter = FeatureError::Parameter;
        for (error, code) in [
            (
                parameter(ParameterError::NothingDivided(vec![face()])),
                "Parameter.NothingDivided",
            ),
            (
                parameter(ParameterError::PiecesCrowded(vec![face()])),
                "Parameter.PiecesCrowded",
            ),
            (
                FeatureError::Operation(OperationFailure {
                    operation: OperationKind::MutualTrim,
                    error: OperationError::Knit(Box::new(KnitError::Unresolved(FaceId::from_index(1)))),
                    objects: vec![face()],
                    position: None,
                }),
                "Operation.Knit.Unresolved",
            ),
        ] {
            let view = error_view(&error, &mut names);
            assert_eq!((view.code.as_str(), view.objects), (code, vec![names.id(&face())]));
        }
    }

    #[test]
    fn an_enclose_codes_what_closes_nothing_and_faces_that_leave_no_region_between_them() {
        use pm_arena::Id;
        use pm_topology::FaceId;

        let mut names = NameTable::new();
        let ids = vec![FaceId::from_index(1)];
        let failed = |error: KnitError| {
            FeatureError::Operation(OperationFailure {
                operation: OperationKind::Enclose,
                error: OperationError::Knit(Box::new(error)),
                objects: vec![face()],
                position: None,
            })
        };
        for (error, code) in [
            (
                FeatureError::Parameter(ParameterError::NothingEnclosed(vec![face()])),
                "Parameter.NothingEnclosed",
            ),
            (failed(KnitError::Tangent(ids.clone())), "Operation.Knit.Tangent"),
            (failed(KnitError::Pinched(ids)), "Operation.Knit.Pinched"),
        ] {
            let view = error_view(&error, &mut names);
            assert_eq!((view.code.as_str(), view.objects), (code, vec![names.id(&face())]));
        }
    }

    #[test]
    fn a_rib_that_finds_no_space_codes_the_entities_of_its_chain() {
        let mut names = NameTable::new();
        let lines = vec![
            Name::numbered(None, Token::Line, 1),
            Name::numbered(None, Token::Line, 2),
        ];
        for (error, code) in [
            (ParameterError::RibOpen(lines.clone()), "Parameter.RibOpen"),
            (ParameterError::RibWithin(lines.clone()), "Parameter.RibWithin"),
        ] {
            let view = error_view(&FeatureError::Parameter(error), &mut names);
            assert_eq!(view.code, code);
            assert_eq!(view.objects, lines.iter().map(|l| names.id(l)).collect::<Vec<_>>());
            assert!(view.numbers.is_empty());
        }
    }

    #[test]
    fn an_export_that_fails_is_refused_with_the_variant_of_the_writer_and_its_object() {
        use pm_arena::Id;
        use pm_topology::{BodyId, EdgeId, FaceId};

        let mut names = NameTable::new();
        let cases = [
            (StepWriteError::NoSolid, None, "Export.NoSolid"),
            (
                StepWriteError::NotSolid(BodyId::from_index(0)),
                Some(face()),
                "Export.NotSolid",
            ),
            (
                StepWriteError::Surface(FaceId::from_index(2)),
                Some(face()),
                "Export.Surface",
            ),
            (StepWriteError::Curve(EdgeId::from_index(5)), None, "Export.Curve"),
            (
                StepWriteError::Region(FaceId::from_index(1)),
                Some(face()),
                "Export.Region",
            ),
            (StepWriteError::Gap(EdgeId::from_index(4)), Some(face()), "Export.Gap"),
            (StepWriteError::Seam(FaceId::from_index(3)), Some(face()), "Export.Seam"),
        ];
        for (error, object, code) in cases {
            let refusal = Refusal::Export(error, object.clone());
            let RequestError::Refused { error } = request_error(&refusal, &mut names) else {
                panic!("a refusal for a reason of the model");
            };
            assert_eq!(error.code, code);
            assert_eq!(error.objects, names.ids(object.as_slice()));
        }
    }

    #[test]
    fn an_stl_export_that_fails_is_refused_with_the_variant_of_the_writer_its_object_and_its_number() {
        use pm_arena::Id;
        use pm_topology::{BodyId, FaceId};

        let mut names = NameTable::new();
        let cases = [
            (StlWriteError::NoSolid, None, "ExportStl.NoSolid", vec![]),
            (
                StlWriteError::NotSolid(BodyId::from_index(0)),
                Some(face()),
                "ExportStl.NotSolid",
                vec![],
            ),
            (StlWriteError::TooFine(0.0125), None, "ExportStl.TooFine", vec![0.0125]),
            (
                StlWriteError::Incomplete(FaceId::from_index(2)),
                Some(face()),
                "ExportStl.Incomplete",
                vec![],
            ),
            (
                StlWriteError::TooLarge(5_368_707),
                None,
                "ExportStl.TooLarge",
                vec![5_368_707.0],
            ),
            (
                StlWriteError::Rounding(FaceId::from_index(3)),
                Some(face()),
                "ExportStl.Rounding",
                vec![],
            ),
        ];
        for (error, object, code, numbers) in cases {
            let refusal = Refusal::ExportStl(error, object.clone());
            let RequestError::Refused { error } = request_error(&refusal, &mut names) else {
                panic!("a refusal for a reason of the model");
            };
            assert_eq!(error.code, code);
            assert_eq!(error.objects, names.ids(object.as_slice()));
            assert_eq!(error.numbers, numbers);
        }
    }

    #[test]
    fn a_body_that_cannot_be_measured_is_refused_with_the_integral_and_the_body() {
        let mut names = NameTable::new();
        let refusal = Refusal::Measure {
            body: face(),
            error: MeasureError::MassProperties,
        };
        let RequestError::Refused { error } = request_error(&refusal, &mut names) else {
            panic!("a refusal for a reason of the model");
        };
        assert_eq!(error.code, "Measure.MassProperties");
        assert_eq!(error.objects, vec![names.id(&face())]);
        let area = Refusal::Measure {
            body: face(),
            error: MeasureError::Area,
        };
        let RequestError::Refused { error } = request_error(&area, &mut names) else {
            panic!("a refusal for a reason of the model");
        };
        assert_eq!(error.code, "Measure.Area");
    }

    #[test]
    fn refusals_become_request_errors() {
        let mut names = NameTable::new();
        assert_eq!(
            request_error(&Refusal::Unsupported("Evaluate.View"), &mut names),
            RequestError::Unsupported {
                code: "Evaluate.View".to_string()
            }
        );
        let RequestError::Refused { error } =
            request_error(&Refusal::Reorder(ReorderError::DependsOn(face())), &mut names)
        else {
            panic!("a refused change of the model")
        };
        assert_eq!(error.code, "Reorder.DependsOn");
        assert_eq!(error.objects, vec![names.id(&face())], "the feature it depends on");
        let RequestError::Refused { error } =
            request_error(&Refusal::Reference(ReferenceError::NotSingle(vec![face()])), &mut names)
        else {
            panic!("a refused change of the model")
        };
        assert_eq!(error.code, "Reference.NotSingle");
        assert_eq!(error.objects, vec![names.id(&face())]);
        assert!(error.numbers.is_empty(), "a reference being made has no index");
        let RequestError::Refused { error } = request_error(&Refusal::NotInInput(face()), &mut names) else {
            panic!("a refused change of the model")
        };
        assert_eq!(error.code, "Reference.NotInInput");
        assert_eq!(error.objects, vec![names.id(&face())]);
        let RequestError::Refused { error } = request_error(&Refusal::Lost(face()), &mut names) else {
            panic!("a refused change of the model")
        };
        assert_eq!(error.code, "Reference.Lost");
        assert_eq!(error.objects, vec![names.id(&face())]);
        let RequestError::Refused { error } = request_error(
            &Refusal::Parameter(ParameterError::NotPlanarFace { face: face() }),
            &mut names,
        ) else {
            panic!("a refused change of the model")
        };
        assert_eq!(error.code, "Parameter.NotPlanarFace");
        assert_eq!(
            request_error(&Refusal::ProtocolVersion, &mut names),
            RequestError::ProtocolVersion {
                kernel: PROTOCOL_VERSION
            }
        );
        let RequestError::Sketch { error } =
            request_error(&Refusal::Sketch(SketchError::NotConverged(None)), &mut names)
        else {
            panic!("a sketch error")
        };
        assert_eq!(error.code, "Sketch.NotConverged");
    }

    #[test]
    fn an_error_in_an_instance_names_the_instance_and_the_seed_feature_before_its_own_code() {
        let mut names = NameTable::new();
        let seed = Name::numbered(None, Token::Extrude, 3);
        let inner = FeatureError::Parameter(ParameterError::LengthNotPositive { length: -2.0 });
        let view = error_view(
            &FeatureError::Instance {
                index: Some((2, 1)),
                feature: seed.clone(),
                error: Box::new(inner.clone()),
            },
            &mut names,
        );
        assert_eq!(view.code, "Instance.Parameter.LengthNotPositive");
        assert_eq!(view.objects, vec![names.id(&seed)]);
        assert_eq!(view.numbers, vec![2.0, 1.0, -2.0]);
        let image = error_view(
            &FeatureError::Instance {
                index: None,
                feature: seed.clone(),
                error: Box::new(inner),
            },
            &mut names,
        );
        assert_eq!(image.code, "Image.Parameter.LengthNotPositive");
        assert_eq!(image.numbers, vec![-2.0]);
    }
}
