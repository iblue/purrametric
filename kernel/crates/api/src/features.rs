//! The features on the wire: the one place where a [`FeatureSpec`] becomes a feature of the kernel and back, where a
//! [`FeatureEdit`] changes a part, and where a part becomes a [`PartView`].

use std::cmp::Ordering;
use std::sync::Arc;

use pm_features::prelude::*;
use pm_features::{
    AngleFrom as KernelAngleFrom, AngularSpacing as KernelSpacing, AxisChoice as KernelAxisChoice,
    BaseAxis as KernelBaseAxis, BasePlane as KernelPlane, BooleanFeature, BooleanSpec,
    ChamferCorner as KernelChamferCorner, ChamferFeature, ChamferMeasure as KernelChamferMeasure,
    ChamferSet as KernelChamferSet, CircularDirection as KernelCircular, CircularSecond as KernelSecond,
    ControlMove as KernelControlMove, ControlPlace as KernelControlPlace, Coordinate as KernelCoordinate,
    CutWithSurfaceFeature, DeleteBodyFeature, DeleteFaceFeature, DeleteFaceOption as KernelDeleteFaceOption,
    Draft as KernelDraft, DraftFeature, EditCurveFeature, EndCondition as KernelEnd, EndObject,
    ExtendEnd as KernelExtendEnd, ExtendShape as KernelExtendShape, ExtendSurfaceFeature,
    ExtrudeExtent as KernelExtent, ExtrudeFeature, ExtrudeStart as KernelStart, FaceMotion as KernelFaceMotion,
    FaceScope, Fairing as KernelFairing, Feature, FeatureError, FeatureFailure, FeatureParameter as KernelParameter,
    FilletControl, FilletCrossSection, FilletFeature, FilletSet, FreeformCondition, FreeformEntry, FreeformFeature,
    FreeformFrame as KernelFreeformFrame, HelixFeature, HelixSize as KernelHelixSize, HoleEnd as KernelHoleEnd,
    HoleFeature, HoleHead as KernelHoleHead, HoleShape as KernelHoleShape, HoleStart as KernelHoleStart, HollowFeature,
    HollowSide as KernelHollowSide, ImportFeature, KnitFeature, KnitResult as KernelKnitResult,
    LinearDirection as KernelLinear, LipFeature, LipKind as KernelLipKind, LoftConnection, LoftConnectors, LoftFeature,
    LoftPoints, MeowBoundary, MeowNurbsFeature, MirrorFeature, ModifiedInstance as KernelModified,
    Motion as KernelMotion, MotionAxes as KernelMotionAxes, MotionSpace as KernelMotionSpace, MoveFaceFeature,
    MoveFrame as KernelMoveFrame, OfTwo as KernelOfTwo, OffsetSurfaceFeature, OutlinePoint, Overflow as KernelOverflow,
    ParameterGeometry, ParameterLocation, Part, PatternFeature, PatternLayout, PipeCutFeature, PlanarSurfaceFeature,
    PlaneChoice as KernelChoice, PlaneDefinition as KernelDefinition, PlaneFeature, PlaneMiddle as KernelMiddle,
    PlanePick as KernelPick, PointChoice as KernelPoint, PointDefinition as KernelPointDefinition, PointFeature,
    ProfilePoint, ProfileResult as KernelResult, ProjectCurveFeature, ProjectionSense as KernelSense, ReferenceError,
    RevolveExtent as KernelRevolveExtent, RevolveFeature, RibFeature, Seed as KernelSeed, SizeKind, SketchFeature,
    SketchMotion as KernelSketchMotion, SketchPlacement, SketchResult as KernelSketchResult, SplitLineFeature, State,
    SubdFeature, SurfacePlacement, SweepFeature, ThickenFeature, ThickenSide as KernelThickenSide, ThinWall,
    Thread as KernelThread, ThreadDesignation as KernelThreadDesignation, ThreadExtent as KernelThreadExtent,
    ThreadStandard as KernelThreadStandard, ToolOperation as KernelOperation, TransformFeature,
    TransformPlacement as KernelTransformPlacement, TransformSketchFeature, Transition as KernelTransition,
    TrimKeep as KernelTrimKeep, TrimSurfaceFeature, TrimTool as KernelTrimTool, UpTo as KernelUpTo,
    UpToGiven as KernelUpToGiven, Variation as KernelVariation, VariedNumber as KernelNumber, Vary as KernelVary,
    copy_of, resolve_faces, seed_numbers,
};
use pm_geometric_algorithms::{NetSpace, Rebuild as KernelRebuild, RebuildMethod as KernelRebuildMethod};
use pm_geometry::CarriedParameters;
use pm_naming::{EntityKind, Name, Reference, Token};
use pm_numerics::{Range, Vec2, Vec3, compare_exact};
use pm_operations::{GuideInfluence as KernelInfluence, Propagation};
use pm_protocol::NameId;
use pm_protocol::appearance::AppearanceTarget;
use pm_protocol::feature::{
    AngleFrom, AngularSpacing, AxisChoice, BaseAxis, BasePlane, BooleanOperation, ChamferCorner,
    ChamferMeasure as WireChamferMeasure, ChamferSet as WireChamferSet, CircularDirection, CircularSecond,
    ControlMarkerView, ControlMove, ControlPlace as WireControlPlace, Coordinate, CurveFitView, CurvePreviewView,
    CurveRebuild, DeleteFaceOption, DeviationView, DirectionMarkerView, Draft, EditCurveView, EndCondition, ExtendEnd,
    ExtendShape, ExtrudeExtent, ExtrudeStart, FaceMotion, Fairing, FeatureParameter, FeatureSpec,
    FilletControl as WireFilletControl, FilletCrossSection as WireCrossSection, FilletPreviewView,
    FilletSet as WireFilletSet, FilletSizeKind, FilletTransition, FreeformEdgeSpec, FreeformEdgeView,
    FreeformEntrySpec, FreeformEntryView, FreeformFaceView, FreeformFrame, FreeformView, GuideInfluence, HelixSize,
    HoleEnd, HoleHead, HoleShape, HoleStart, HollowSide, InstanceIndex, InstanceMarkerView, KnitResult,
    LinearDirection, LipKind, LoftConnectionSpec, LoftConnectorView, LoftConnectorsView, MeowPieceSpec,
    ModifiedInstance, Motion, MotionAxes, MotionSpace, MoveFrame, MoveTargetView, OfTwo, OutlinePointView, Overflow,
    ParameterGeometryView, ParameterValue, ParameterView, PlaneChoice, PlaneDefinition, PlaneMiddle, PlanePick,
    PointChoice, PointDefinition, ProfilePointSpec, ProfileResult, ProjectionRebuild, ProjectionSense, PropagatesOver,
    RebuildMethod, RevolveExtent, Seed, SeedParameterView, SketchMotion, SketchResult, SpringView,
    SubdFaces as WireSubdFaces, SurfaceOrigin, ThickenSide, ThinWallSpec, Thread, ThreadDesignation, ThreadExtent,
    ThreadStandard, ToolOperation, TransformPlacement, TrimKeep, TrimTool, UpTo, UpToGiven, Variation, VariedNumber,
    Vary,
};
use pm_protocol::part::{BasePlaneView, FeatureEdit, FeatureStatus, FeatureView, PartView};
use pm_protocol::sketch::FrameView;
use pm_sketch::{Sketch, SketchSpace, SurfacePlace};
use pm_subd::{Cage, SubdFaces};
use pm_topology::FaceId;

use crate::errors::{Refusal, error_view, warning_view};
use crate::evaluate::{kernel_level, level_view};
use crate::names::NameTable;
use crate::sketch::{frame_view, known};
use crate::{DISPLAY_ANGLE, DISPLAY_CHORD};

/// The base planes, in the order the UI lists them.
pub const BASE_PLANES: [BasePlane; 3] = [BasePlane::Top, BasePlane::Front, BasePlane::Right];

/// The kernel's base plane.
pub fn kernel_plane(plane: BasePlane) -> KernelPlane {
    match plane {
        BasePlane::Top => KernelPlane::Top,
        BasePlane::Front => KernelPlane::Front,
        BasePlane::Right => KernelPlane::Right,
    }
}

/// The wire form of a base plane.
pub fn wire_plane(plane: KernelPlane) -> BasePlane {
    match plane {
        KernelPlane::Top => BasePlane::Top,
        KernelPlane::Front => BasePlane::Front,
        KernelPlane::Right => BasePlane::Right,
    }
}

/// The wire form of the measure of a chamfer.
fn wire_measure(measure: KernelChamferMeasure) -> WireChamferMeasure {
    match measure {
        KernelChamferMeasure::Equal { width } => WireChamferMeasure::Equal { width },
        KernelChamferMeasure::TwoOffsets { first, second, flip } => {
            WireChamferMeasure::TwoOffsets { first, second, flip }
        }
        KernelChamferMeasure::OffsetAngle { width, angle, flip } => {
            WireChamferMeasure::OffsetAngle { width, angle, flip }
        }
    }
}

/// The kernel's form of the measure of a chamfer.
fn kernel_measure(measure: WireChamferMeasure) -> KernelChamferMeasure {
    match measure {
        WireChamferMeasure::Equal { width } => KernelChamferMeasure::Equal { width },
        WireChamferMeasure::TwoOffsets { first, second, flip } => {
            KernelChamferMeasure::TwoOffsets { first, second, flip }
        }
        WireChamferMeasure::OffsetAngle { width, angle, flip } => {
            KernelChamferMeasure::OffsetAngle { width, angle, flip }
        }
    }
}

/// The kernel's choice of what a fillet does where a round overflows a sharp edge.
pub fn kernel_overflow(overflow: Overflow) -> KernelOverflow {
    match overflow {
        Overflow::ByConvexity => KernelOverflow::ByConvexity,
        Overflow::KeepEdge => KernelOverflow::KeepEdge,
        Overflow::KeepEdgeOrFallback => KernelOverflow::KeepEdgeOrFallback,
        Overflow::KeepSurface => KernelOverflow::KeepSurface,
    }
}

/// The body the tangential edges of a feature are read from, for the protocol; a feature without propagation
/// names the default.
fn wire_propagates_over(propagation: Propagation) -> PropagatesOver {
    match propagation {
        Propagation::BodyAsGiven => PropagatesOver::BodyAsGiven,
        Propagation::None | Propagation::BodyAsRounded => PropagatesOver::BodyAsRounded,
    }
}

/// The propagation of a feature from its flag and the body its tangential edges are read from.
fn kernel_propagation(propagate: bool, over: PropagatesOver) -> Propagation {
    match (propagate, over) {
        (false, _) => Propagation::None,
        (true, PropagatesOver::BodyAsGiven) => Propagation::BodyAsGiven,
        (true, PropagatesOver::BodyAsRounded) => Propagation::BodyAsRounded,
    }
}

/// The wire form of what a chamfer builds where three of its chamfers close a corner.
fn wire_chamfer_corner(corner: KernelChamferCorner) -> ChamferCorner {
    match corner {
        KernelChamferCorner::Face => ChamferCorner::Face,
        KernelChamferCorner::Mitre => ChamferCorner::Mitre,
    }
}

/// The kernel's choice of what a chamfer builds where three of its chamfers close a corner.
fn kernel_chamfer_corner(corner: ChamferCorner) -> KernelChamferCorner {
    match corner {
        ChamferCorner::Face => KernelChamferCorner::Face,
        ChamferCorner::Mitre => KernelChamferCorner::Mitre,
    }
}

/// The wire form of what a fill is faired by.
fn wire_fairing(fairing: KernelFairing) -> Fairing {
    match fairing {
        KernelFairing::MeowNurbs => Fairing::MeowNurbs,
        KernelFairing::ThinPlate => Fairing::ThinPlate,
    }
}

/// The kernel's fairing of a fill.
fn kernel_fairing(fairing: Fairing) -> KernelFairing {
    match fairing {
        Fairing::MeowNurbs => KernelFairing::MeowNurbs,
        Fairing::ThinPlate => KernelFairing::ThinPlate,
    }
}

/// The wire form of what a fillet does where a round overflows a sharp edge.
pub fn wire_overflow(overflow: KernelOverflow) -> Overflow {
    match overflow {
        KernelOverflow::ByConvexity => Overflow::ByConvexity,
        KernelOverflow::KeepEdge => Overflow::KeepEdge,
        KernelOverflow::KeepEdgeOrFallback => Overflow::KeepEdgeOrFallback,
        KernelOverflow::KeepSurface => Overflow::KeepSurface,
    }
}

/// The kernel's cross section of the rounds of a fillet.
pub fn kernel_cross_section(section: WireCrossSection) -> FilletCrossSection {
    match section {
        WireCrossSection::Circular => FilletCrossSection::Circular,
        WireCrossSection::Conic { rho } => FilletCrossSection::Conic { rho },
        WireCrossSection::Curvature { shape, g3 } => FilletCrossSection::Curvature { shape, g3 },
    }
}

/// The wire form of the cross section of the rounds of a fillet.
pub fn wire_cross_section(section: FilletCrossSection) -> WireCrossSection {
    match section {
        FilletCrossSection::Circular => WireCrossSection::Circular,
        FilletCrossSection::Conic { rho } => WireCrossSection::Conic { rho },
        FilletCrossSection::Curvature { shape, g3 } => WireCrossSection::Curvature { shape, g3 },
    }
}

/// The kernel's form of what the size of the sets of a fillet measures.
pub fn kernel_size_kind(kind: FilletSizeKind) -> SizeKind {
    match kind {
        FilletSizeKind::Radius => SizeKind::Radius,
        FilletSizeKind::ChordWidth => SizeKind::ChordWidth,
    }
}

/// The wire form of what the size of the sets of a fillet measures.
pub fn wire_size_kind(kind: SizeKind) -> FilletSizeKind {
    match kind {
        SizeKind::Radius => FilletSizeKind::Radius,
        SizeKind::ChordWidth => FilletSizeKind::ChordWidth,
    }
}

/// The kernel's form of the transition of the courses of a fillet.
pub fn kernel_transition(transition: FilletTransition) -> KernelTransition {
    match transition {
        FilletTransition::Straight => KernelTransition::Straight,
        FilletTransition::Smooth => KernelTransition::Smooth,
    }
}

/// The wire form of the transition of the courses of a fillet.
pub fn wire_transition(transition: KernelTransition) -> FilletTransition {
    match transition {
        KernelTransition::Straight => FilletTransition::Straight,
        KernelTransition::Smooth => FilletTransition::Smooth,
    }
}

/// The base planes with their frames, for the handshake.
pub fn base_plane_views() -> Vec<BasePlaneView> {
    BASE_PLANES
        .iter()
        .map(|&plane| BasePlaneView {
            plane,
            frame: frame_view(&kernel_plane(plane).frame(false)),
        })
        .collect()
}

/// The part as the feature tree shows it: every feature with its parameters, the feature that consumes it and how its
/// last regeneration went, `failure` being the failure of that regeneration.
///
/// # Cost
/// O(features), the consumers ([`Part::consumers`]), plus the numbering of new names.
pub fn part_view(
    part: &Part,
    failure: Option<&FeatureFailure>,
    can_undo: bool,
    can_redo: bool,
    names: &mut NameTable,
) -> PartView {
    let computed = part.first_uncomputed().unwrap_or(part.rollback());
    let consumers = part.consumers();
    let features = part
        .features()
        .iter()
        .enumerate()
        .map(|(at, feature)| FeatureView {
            name: names.id(feature.name()),
            spec: feature_spec(feature, names),
            drivers: crate::variables::driver_views(feature),
            suppressed: feature.is_suppressed(),
            hidden: feature.is_hidden(),
            consumed_by: consumers[at].map(|by| names.id(part.features()[by].name())),
            status: match failure {
                _ if at < computed => FeatureStatus::Ok,
                Some(f) if f.feature == at => FeatureStatus::Failed {
                    error: error_view(&f.error, names),
                },
                _ => FeatureStatus::NotComputed,
            },
            warnings: part.warnings(at).iter().map(|w| warning_view(w, names)).collect(),
        })
        .collect();
    PartView {
        features,
        rollback: index(part.rollback()),
        can_undo,
        can_redo,
        appearance: Box::new(crate::appearance::appearance_view(
            part.appearance(),
            part.current(),
            names,
        )),
        variables: crate::variables::variable_value_views(part),
    }
}

/// A position in the list of features as the wire counts it; a part has far fewer than `u32::MAX` features.
fn index(at: usize) -> u32 {
    u32::try_from(at).expect("a part has fewer than u32::MAX features")
}

/// The draft of a side of an extrusion on the wire.
fn draft_view(draft: KernelDraft) -> Draft {
    Draft {
        angle: draft.angle,
        outward: draft.outward,
    }
}

/// The draft of a side of an extrusion in the kernel.
fn kernel_draft(draft: Draft) -> KernelDraft {
    KernelDraft {
        angle: draft.angle,
        outward: draft.outward,
    }
}

/// The parameters of a feature as the UI sets them.
pub fn feature_spec(feature: &Feature, names: &mut NameTable) -> FeatureSpec {
    match feature {
        Feature::Sketch(f) => match f.placement() {
            SketchPlacement::Plane { choice, flip } => FeatureSpec::Sketch {
                placement: choice_view(choice, names),
                flip: *flip,
            },
            SketchPlacement::Space => FeatureSpec::SpatialSketch,
            SketchPlacement::Faces { faces, origin } => FeatureSpec::SurfaceSketch {
                faces: faces.iter().map(|r| names.id(r.name())).collect(),
                origin: surface_origin_view(origin),
            },
        },
        Feature::TransformSketch(f) => FeatureSpec::TransformSketch {
            source: names.id(f.source().name()),
            result: match f.result() {
                KernelSketchResult::Move => SketchResult::Move,
                KernelSketchResult::Copy(_) => SketchResult::Copy,
                KernelSketchResult::Link => SketchResult::Link,
            },
            placement: match f.placement() {
                KernelTransformPlacement::Source => TransformPlacement::Source,
                KernelTransformPlacement::Plane { choice, flip } => TransformPlacement::Plane {
                    placement: choice_view(choice, names),
                    flip: *flip,
                },
                KernelTransformPlacement::Faces { faces, origin } => TransformPlacement::Faces {
                    faces: faces.iter().map(|r| names.id(r.name())).collect(),
                    origin: surface_origin_view(origin),
                },
                KernelTransformPlacement::Space => TransformPlacement::Space,
            },
            origin: f.origin().map(|p| point_view(p, names)),
            axes: match f.axes() {
                KernelMotionAxes::Sketch => MotionAxes::Sketch,
                KernelMotionAxes::World => MotionAxes::World,
            },
            motion: {
                let motion = f.motion();
                SketchMotion {
                    shift: motion.shift.into(),
                    axis: wire_coordinate(motion.axis),
                    angle: motion.angle,
                }
            },
        },
        Feature::Extrude(f) => FeatureSpec::Extrude {
            profile: f.profile().iter().map(|r| names.id(r.name())).collect(),
            extent: match f.extent() {
                KernelExtent::OneSide(end) => ExtrudeExtent::OneSide {
                    end: end_view(end, names),
                },
                KernelExtent::TwoSides { first, second } => ExtrudeExtent::TwoSides {
                    first: end_view(first, names),
                    second: end_view(second, names),
                },
                KernelExtent::Symmetric(length) => ExtrudeExtent::Symmetric { length: *length },
            },
            flip: f.flip(),
            result: result_view(f.result(), names),
            start: match f.start() {
                KernelStart::Sketch => ExtrudeStart::Sketch,
                KernelStart::Offset(distance) => ExtrudeStart::Offset { distance },
            },
            draft: f.draft().map(draft_view),
            second_draft: f.second_draft().map(draft_view),
            direction: f.direction().map(|d| axis_view(d, names)),
        },
        Feature::Revolve(f) => FeatureSpec::Revolve {
            profile: f.profile().iter().map(|r| names.id(r.name())).collect(),
            axis: Some(names.id(f.axis().name())),
            extent: match *f.extent() {
                KernelRevolveExtent::OneSide(angle) => RevolveExtent::OneSide { angle },
                KernelRevolveExtent::TwoSides { first, second } => RevolveExtent::TwoSides { first, second },
                KernelRevolveExtent::Symmetric(angle) => RevolveExtent::Symmetric { angle },
            },
            flip: f.flip(),
            result: result_view(f.result(), names),
        },
        Feature::Sweep(f) => FeatureSpec::Sweep {
            profile: f.profile().iter().map(|r| names.id(r.name())).collect(),
            path: f.path().iter().map(|r| names.id(r.name())).collect(),
            twist: f.twist(),
            result: result_view(f.result(), names),
            direction: f.direction().map(|d| axis_view(d, names)),
        },
        Feature::Loft(f) => FeatureSpec::Loft {
            profile: f.profile().iter().map(|r| names.id(r.name())).collect(),
            start: f.start().map(|r| names.id(r.name())),
            connections: f
                .connections()
                .iter()
                .map(|c| LoftConnectionSpec {
                    points: c
                        .points
                        .iter()
                        .map(|p| ProfilePointSpec {
                            entity: names.id(p.entity.name()),
                            at: p.at,
                        })
                        .collect(),
                })
                .collect(),
            guides: f.guides().iter().map(|r| names.id(r.name())).collect(),
            radial: f.radial_alignment(),
            influence: match f.influence() {
                KernelInfluence::ToNextSharp => GuideInfluence::ToNextSharp,
                KernelInfluence::ToNextGuide => GuideInfluence::ToNextGuide,
            },
            first_point: f.points().first.as_ref().map(|p| point_view(p, names)),
            last_point: f.points().last.as_ref().map(|p| point_view(p, names)),
            result: result_view(f.result(), names),
        },
        Feature::Boolean(f) => {
            let mut ids = |refs: &[Reference]| refs.iter().map(|r| names.id(r.name())).collect();
            FeatureSpec::Boolean {
                operation: match f.spec() {
                    BooleanSpec::Unite(bodies) => BooleanOperation::Unite { bodies: ids(bodies) },
                    BooleanSpec::Subtract {
                        targets,
                        tools,
                        keep_tools,
                    } => BooleanOperation::Subtract {
                        targets: ids(targets),
                        tools: ids(tools),
                        keep_tools: *keep_tools,
                    },
                    BooleanSpec::Intersect(bodies) => BooleanOperation::Intersect { bodies: ids(bodies) },
                },
            }
        }
        Feature::Fillet(f) => FeatureSpec::Fillet {
            sets: f
                .sets()
                .iter()
                .map(|s| WireFilletSet {
                    targets: s.targets.iter().map(|r| names.id(r.name())).collect(),
                    size: s.size,
                    controls: s
                        .controls
                        .iter()
                        .map(|c| WireFilletControl {
                            place: match &c.place {
                                KernelControlPlace::Vertex(v) => WireControlPlace::Vertex {
                                    vertex: names.id(v.name()),
                                },
                                KernelControlPlace::Along { edge, from, fraction } => WireControlPlace::Along {
                                    edge: names.id(edge.name()),
                                    from: from.as_ref().map(|r| names.id(r.name())),
                                    fraction: *fraction,
                                },
                            },
                            size: c.size,
                            rho: c.rho,
                        })
                        .collect(),
                })
                .collect(),
            size_kind: wire_size_kind(f.size_kind()),
            propagate: f.propagate(),
            propagates_over: wire_propagates_over(f.propagation()),
            overflow: wire_overflow(f.overflow()),
            cross_section: wire_cross_section(f.cross_section()),
            transition: wire_transition(f.transition()),
        },
        Feature::Chamfer(f) => FeatureSpec::Chamfer {
            sets: f
                .sets()
                .iter()
                .map(|s| WireChamferSet {
                    targets: s.targets.iter().map(|r| names.id(r.name())).collect(),
                    measure: wire_measure(s.measure),
                })
                .collect(),
            propagate: f.propagate(),
            propagates_over: wire_propagates_over(f.propagation()),
            corner: wire_chamfer_corner(f.corner()),
        },
        Feature::Plane(f) => FeatureSpec::Plane {
            definition: definition_view(f.definition(), names),
            flip: f.flip(),
        },
        Feature::Point(f) => FeatureSpec::Point {
            definition: match f.definition() {
                KernelPointDefinition::OnCurve { curve, share } => PointDefinition::OnCurve {
                    curve: Some(names.id(curve.name())),
                    share: *share,
                },
            },
        },
        Feature::Helix(f) => FeatureSpec::Helix {
            circle: Some(names.id(f.circle().name())),
            size: match f.size() {
                KernelHelixSize::PitchRevolutions { pitch, revolutions } => {
                    HelixSize::PitchRevolutions { pitch, revolutions }
                }
                KernelHelixSize::HeightRevolutions { height, revolutions } => {
                    HelixSize::HeightRevolutions { height, revolutions }
                }
                KernelHelixSize::HeightPitch { height, pitch } => HelixSize::HeightPitch { height, pitch },
            },
            taper: f.taper(),
            left_handed: f.is_left_handed(),
            start_angle: f.start_angle(),
            reverse: f.is_reversed(),
        },
        Feature::ProjectCurve(f) => FeatureSpec::ProjectCurve {
            source: f.source().iter().map(|r| names.id(r.name())).collect(),
            along: f.along().map(|choice| choice_view(choice, names)),
            faces: match f.faces() {
                FaceScope::Every => None,
                FaceScope::Chosen(faces) => Some(faces.iter().map(|r| names.id(r.name())).collect()),
            },
            sense: match f.sense() {
                KernelSense::Both => ProjectionSense::Both,
                KernelSense::Along => ProjectionSense::Along,
                KernelSense::Against => ProjectionSense::Against,
            },
            rebuild: f
                .rebuild_degree_and_tolerance()
                .map(|(degree, tolerance)| ProjectionRebuild { degree, tolerance }),
        },
        Feature::EditCurve(f) => FeatureSpec::EditCurve {
            inputs: f.inputs().iter().map(|r| names.id(r.name())).collect(),
            rebuild: rebuild_view(f.rebuild()),
            moves: f.moves().iter().map(|m| move_view(m, names)).collect(),
            flatten_onto: f.flatten_onto().map(|choice| choice_view(choice, names)),
        },
        Feature::Mirror(f) => FeatureSpec::Mirror {
            plane: choice_view(f.plane(), names),
            seed: seed_view(f.seed(), names),
            propagate: f.propagate(),
        },
        Feature::Pattern(f) => pattern_view(f, names),
        Feature::DeleteFace(f) => FeatureSpec::DeleteFace {
            faces: f.faces().iter().map(|r| names.id(r.name())).collect(),
            option: match f.option() {
                KernelDeleteFaceOption::Delete => DeleteFaceOption::Delete,
                KernelDeleteFaceOption::Patch => DeleteFaceOption::Patch,
            },
        },
        Feature::DeleteBody(f) => FeatureSpec::DeleteBody {
            bodies: f.bodies().iter().map(|r| names.id(r.name())).collect(),
        },
        Feature::SplitLine(f) => FeatureSpec::SplitLine {
            sketch: Some(names.id(f.sketch().name())),
        },
        Feature::Subd(f) => FeatureSpec::Subd {
            faces: match f.faces() {
                SubdFaces::Merged => WireSubdFaces::Merged,
                SubdFaces::PerCageFace => WireSubdFaces::PerCageFace,
            },
        },
        Feature::Import(f) => FeatureSpec::Import {
            file: f.file().to_string(),
            text: None,
        },
        Feature::TrimSurface(f) => FeatureSpec::TrimSurface {
            targets: f.targets().iter().map(|r| names.id(r.name())).collect(),
            tool: trim_tool_view(f.tool(), names),
            keep: trim_keep_view(f.keep()),
        },
        Feature::CutWithSurface(f) => FeatureSpec::CutWithSurface {
            targets: f.targets().iter().map(|r| names.id(r.name())).collect(),
            tool: trim_tool_view(f.tool(), names),
            keep: trim_keep_view(f.keep()),
        },
        Feature::ExtendSurface(f) => FeatureSpec::ExtendSurface {
            edges: f.edges().iter().map(|r| names.id(r.name())).collect(),
            shape: match f.shape() {
                KernelExtendShape::SameSurface => ExtendShape::SameSurface,
                KernelExtendShape::Linear => ExtendShape::Linear,
                KernelExtendShape::Soft => ExtendShape::Soft,
            },
            end: match f.end() {
                KernelExtendEnd::Distance(distance) => ExtendEnd::Distance { distance: *distance },
                KernelExtendEnd::UpToSurface(plane) => ExtendEnd::UpToSurface {
                    plane: choice_view(plane, names),
                },
            },
        },
        Feature::OffsetSurface(f) => FeatureSpec::OffsetSurface {
            faces: f.faces().iter().map(|r| names.id(r.name())).collect(),
            distance: f.distance(),
            flip: f.flip(),
        },
        Feature::PlanarSurface(f) => FeatureSpec::PlanarSurface {
            boundary: f.boundary().iter().map(|r| names.id(r.name())).collect(),
        },
        Feature::MeowNurbs(f) => FeatureSpec::MeowNurbs {
            boundary: f
                .boundary()
                .iter()
                .map(|b| MeowPieceSpec {
                    piece: names.id(b.piece.name()),
                    continuity: level_view(b.continuity),
                })
                .collect(),
            guides: f.guides().iter().map(|r| names.id(r.name())).collect(),
            strength: f.strength(),
            fairing: wire_fairing(f.fairing()),
        },
        Feature::Freeform(f) => {
            let wire = |n: usize| u32::try_from(n).expect("a degree, a number of spans or an index fits 32 bits");
            FeatureSpec::Freeform {
                faces: f.faces().iter().map(|r| names.id(r.name())).collect(),
                degree: f.space().degree.map(wire),
                spans: f.space().spans.map(wire),
                direction: f.direction().map(|r| names.id(r.name())),
                edges: f
                    .edges()
                    .iter()
                    .map(|c| FreeformEdgeSpec {
                        edge: names.id(c.edge.name()),
                        condition: c.condition.map(level_view),
                    })
                    .collect(),
                edits: f
                    .edits()
                    .iter()
                    .map(|e| FreeformEntrySpec {
                        degree: e.space.degree.map(wire),
                        spans: e.space.spans.map(wire),
                        points: e.points.iter().map(|p| p.map(wire)).collect(),
                        frame: match &e.frame {
                            KernelFreeformFrame::World => FreeformFrame::World,
                            KernelFreeformFrame::Surface => FreeformFrame::Surface,
                            KernelFreeformFrame::Plane(plane) => FreeformFrame::Plane {
                                plane: choice_view(plane, names),
                            },
                        },
                        offset: e.offset.into(),
                        radius: e.radius,
                        symmetric: e.symmetric.as_ref().map(|plane| choice_view(plane, names)),
                        enabled: e.enabled,
                    })
                    .collect(),
            }
        }
        Feature::Knit(f) => FeatureSpec::Knit {
            bodies: f.sheets().iter().map(|r| names.id(r.name())).collect(),
            result: match f.result() {
                KernelKnitResult::Sheet => KnitResult::Sheet,
                KernelKnitResult::Solid => KnitResult::Solid,
            },
            tolerance: f.tolerance(),
        },
        Feature::Thicken(f) => FeatureSpec::Thicken {
            bodies: f.sheets().iter().map(|r| names.id(r.name())).collect(),
            thickness: f.thickness(),
            side: match f.side() {
                KernelThickenSide::Front => ThickenSide::Front,
                KernelThickenSide::Behind => ThickenSide::Behind,
                KernelThickenSide::Both => ThickenSide::Both,
            },
        },
        Feature::Transform(f) => FeatureSpec::Transform {
            bodies: f.bodies().iter().map(|r| names.id(r.name())).collect(),
            motion: motion_view(f.motion(), names),
            copy: f.copy(),
        },
        Feature::Hollow(f) => FeatureSpec::Hollow {
            faces: f.faces().iter().map(|r| names.id(r.name())).collect(),
            bodies: f.bodies().iter().map(|r| names.id(r.name())).collect(),
            thickness: f.thickness(),
            side: match f.side() {
                KernelHollowSide::Inside => HollowSide::Inside,
                KernelHollowSide::Outside => HollowSide::Outside,
            },
        },
        Feature::MoveFace(f) => FeatureSpec::MoveFace {
            faces: f.faces().iter().map(|r| names.id(r.name())).collect(),
            distance: f.distance(),
            flip: f.flip(),
            motion: {
                let motion = f.motion();
                FaceMotion {
                    space: match motion.space {
                        KernelMotionSpace::World => MotionSpace::World,
                        KernelMotionSpace::Face => MotionSpace::Face,
                    },
                    shift: motion.shift.into(),
                    axis: wire_coordinate(motion.axis),
                    angle: motion.angle,
                    factor: motion.factor,
                }
            },
        },
        Feature::Lip(f) => FeatureSpec::Lip {
            kind: match f.kind() {
                KernelLipKind::Lip => LipKind::Lip,
                KernelLipKind::Groove => LipKind::Groove,
            },
            rim: f.rim().iter().map(|r| names.id(r.name())).collect(),
            edges: f.edges().iter().map(|r| names.id(r.name())).collect(),
            width: f.width(),
            height: f.height(),
            propagate: f.propagate(),
        },
        Feature::PipeCut(f) => FeatureSpec::PipeCut {
            edges: f.edges().iter().map(|r| names.id(r.name())).collect(),
            faces: f.faces().iter().map(|r| names.id(r.name())).collect(),
            radius: f.radius(),
        },
        Feature::Draft(f) => FeatureSpec::Draft {
            neutral: choice_view(f.neutral(), names),
            faces: f.faces().iter().map(|r| names.id(r.name())).collect(),
            angle: f.angle(),
            flip: f.flip(),
            propagate: f.propagate(),
        },
        Feature::Hole(f) => FeatureSpec::Hole {
            locations: f.locations().iter().map(|r| names.id(r.name())).collect(),
            shape: wire_hole_shape(f.shape()),
            start: match f.start() {
                KernelHoleStart::Part => HoleStart::Part,
                KernelHoleStart::Sketch => HoleStart::Sketch,
            },
            end: match f.end() {
                KernelHoleEnd::Blind(depth) => HoleEnd::Blind { depth },
                KernelHoleEnd::ThroughAll => HoleEnd::ThroughAll,
            },
            flip: f.flip(),
            scope: f.scope().iter().map(|r| names.id(r.name())).collect(),
            thread: f.thread().map(wire_thread),
        },
        Feature::Rib(f) => FeatureSpec::Rib {
            profile: f.profile().iter().map(|r| names.id(r.name())).collect(),
            wall: wall_view(f.wall()),
            flip: f.flip(),
            scope: f.scope().iter().map(|r| names.id(r.name())).collect(),
        },
    }
}

/// The wire form of the shape of a hole.
fn wire_hole_shape(shape: &KernelHoleShape) -> HoleShape {
    HoleShape {
        diameter: shape.diameter,
        head: match shape.head {
            KernelHoleHead::Plain => HoleHead::Plain,
            KernelHoleHead::Counterbore { diameter, depth } => HoleHead::Counterbore { diameter, depth },
            KernelHoleHead::Countersink { diameter, angle } => HoleHead::Countersink { diameter, angle },
        },
        tip_angle: shape.tip_angle,
    }
}

/// The kernel's shape of a hole from the wire.
fn kernel_hole_shape(shape: &HoleShape) -> KernelHoleShape {
    KernelHoleShape {
        diameter: shape.diameter,
        head: match shape.head {
            HoleHead::Plain => KernelHoleHead::Plain,
            HoleHead::Counterbore { diameter, depth } => KernelHoleHead::Counterbore { diameter, depth },
            HoleHead::Countersink { diameter, angle } => KernelHoleHead::Countersink { diameter, angle },
        },
        tip_angle: shape.tip_angle,
    }
}

/// The wire form of a cosmetic thread.
pub(crate) fn wire_thread(thread: &KernelThread) -> Thread {
    Thread {
        major_diameter: thread.major_diameter,
        pitch: thread.pitch,
        extent: match thread.extent {
            KernelThreadExtent::Full => ThreadExtent::Full,
            KernelThreadExtent::Depth(depth) => ThreadExtent::Depth { depth },
        },
        designation: thread.designation.as_ref().map(|d| ThreadDesignation {
            standard: match d.standard {
                KernelThreadStandard::Iso => ThreadStandard::Iso,
                KernelThreadStandard::Ansi => ThreadStandard::Ansi,
            },
            size: d.size.clone(),
            engagement: d.engagement,
        }),
    }
}

/// The kernel's cosmetic thread from the wire.
fn kernel_thread(thread: &Thread) -> KernelThread {
    KernelThread {
        major_diameter: thread.major_diameter,
        pitch: thread.pitch,
        extent: match thread.extent {
            ThreadExtent::Full => KernelThreadExtent::Full,
            ThreadExtent::Depth { depth } => KernelThreadExtent::Depth(depth),
        },
        designation: thread.designation.as_ref().map(|d| KernelThreadDesignation {
            standard: match d.standard {
                ThreadStandard::Iso => KernelThreadStandard::Iso,
                ThreadStandard::Ansi => KernelThreadStandard::Ansi,
            },
            size: d.size.clone(),
            engagement: d.engagement,
        }),
    }
}

/// The wire form of the choice of a plane.
fn definition_view(definition: &KernelDefinition, names: &mut NameTable) -> PlaneDefinition {
    match definition {
        KernelDefinition::Offset {
            base,
            distance,
            reverse,
        } => PlaneDefinition::Offset {
            base: choice_view(base, names),
            distance: *distance,
            reverse: *reverse,
        },
        KernelDefinition::ThroughPoint { base, point } => PlaneDefinition::ThroughPoint {
            base: choice_view(base, names),
            point: point_view(point, names),
        },
        KernelDefinition::ThreePoints { points } => PlaneDefinition::ThreePoints {
            points: [
                point_view(&points[0], names),
                point_view(&points[1], names),
                point_view(&points[2], names),
            ],
        },
        KernelDefinition::NormalToLine { line, point } => PlaneDefinition::NormalToLine {
            line: Some(names.id(line.name())),
            point: point_view(point, names),
        },
        KernelDefinition::NormalToCurve { curve, point } => PlaneDefinition::NormalToCurve {
            curve: Some(names.id(curve.name())),
            point: point_view(point, names),
        },
        KernelDefinition::Middle { of } => PlaneDefinition::Middle {
            of: match of {
                KernelMiddle::Planes {
                    first,
                    second,
                    other_bisector,
                } => PlaneMiddle::Planes {
                    first: choice_view(first, names),
                    second: choice_view(second, names),
                    other_bisector: *other_bisector,
                },
                KernelMiddle::Line { line } => PlaneMiddle::Line {
                    line: Some(names.id(line.name())),
                },
                KernelMiddle::Points { first, second } => PlaneMiddle::Points {
                    first: point_view(first, names),
                    second: point_view(second, names),
                },
            },
        },
        KernelDefinition::AtAngle {
            line,
            from,
            angle,
            reverse,
        } => PlaneDefinition::AtAngle {
            line: Some(axis_view(line, names)),
            from: from.as_ref().map(|from| match from {
                KernelAngleFrom::Plane(plane) => AngleFrom::Plane {
                    plane: choice_view(plane, names),
                },
                KernelAngleFrom::Point(point) => AngleFrom::Point {
                    point: point_view(point, names),
                },
                KernelAngleFrom::Line(line) => AngleFrom::Line {
                    line: names.id(line.name()),
                },
            }),
            angle: *angle,
            reverse: *reverse,
        },
        KernelDefinition::Fixed { point, normal } => PlaneDefinition::Fixed {
            point: (*point).into(),
            normal: (*normal).into(),
        },
    }
}

/// The names a definition of a construction plane refers to.
fn definition_names(definition: &PlaneDefinition) -> Vec<NameId> {
    let plane = PlaneChoice::reference;
    let point = PointChoice::reference;
    match definition {
        PlaneDefinition::Offset { base, .. } => plane(base).into_iter().collect(),
        PlaneDefinition::ThroughPoint { base, point: through } => {
            plane(base).into_iter().chain(point(through)).collect()
        }
        PlaneDefinition::ThreePoints { points } => points.iter().filter_map(point).collect(),
        PlaneDefinition::NormalToLine { line, point: through }
        | PlaneDefinition::NormalToCurve {
            curve: line,
            point: through,
        } => line.iter().copied().chain(point(through)).collect(),
        PlaneDefinition::Middle { of } => match of {
            PlaneMiddle::Planes { first, second, .. } => plane(first).into_iter().chain(plane(second)).collect(),
            PlaneMiddle::Line { line } => line.iter().copied().collect(),
            PlaneMiddle::Points { first, second } => point(first).into_iter().chain(point(second)).collect(),
        },
        PlaneDefinition::AtAngle { line, from, .. } => {
            let other = match from {
                None => None,
                Some(AngleFrom::Plane { plane: on }) => plane(on),
                Some(AngleFrom::Point { point: on }) => point(on),
                Some(AngleFrom::Line { line: second }) => Some(*second),
            };
            line.and_then(|line| line.name()).into_iter().chain(other).collect()
        }
        PlaneDefinition::Fixed { .. } => Vec::new(),
    }
}

/// The wire form of the place on Faces that goes to (0, 0) of a sketch on them.
fn surface_origin_view(origin: &SurfacePlace) -> SurfaceOrigin {
    SurfaceOrigin::Place {
        face: origin.face,
        uv: origin.parameters.uv.into(),
        ranges: origin.parameters.ranges.map(|r| r.map(|r| [r.lo(), r.hi()])),
    }
}

/// The wire form of a choice of a point.
fn point_view(choice: &KernelPoint, names: &mut NameTable) -> PointChoice {
    match choice {
        KernelPoint::Origin => PointChoice::Origin,
        KernelPoint::On(reference) => PointChoice::On {
            reference: names.id(reference.name()),
        },
    }
}

/// The wire form of the seed of a pattern or a mirror.
fn seed_view(seed: &KernelSeed, names: &mut NameTable) -> Seed {
    match seed {
        KernelSeed::Bodies { bodies, operation } => Seed::Bodies {
            bodies: bodies.iter().map(|r| names.id(r.name())).collect(),
            operation: operation_view(operation, names),
        },
        KernelSeed::Features(features) => Seed::Features {
            features: features.iter().map(|f| names.id(f)).collect(),
            geometry: false,
        },
        KernelSeed::Geometry(features) => Seed::Features {
            features: features.iter().map(|f| names.id(f)).collect(),
            geometry: true,
        },
        KernelSeed::Planes(planes) => Seed::Planes {
            planes: planes.iter().map(|r| names.id(r.name())).collect(),
        },
    }
}

/// The seed of a pattern or a mirror from its wire form: the bodies and the planes as references in `input`, the
/// features by their names, which the feature looks for among the features before it when it regenerates.
///
/// # Errors
/// Those of making a reference to a body or a plane; [`Refusal::BadRequest`] for a number the session never gave.
fn kernel_seed(seed: &Seed, input: &mut Input<'_>, names: &NameTable) -> Result<KernelSeed, Refusal> {
    match seed {
        Seed::Bodies { bodies, operation } => Ok(KernelSeed::Bodies {
            bodies: bodies
                .iter()
                .map(|&id| reference(id, input, names))
                .collect::<Result<_, _>>()?,
            operation: kernel_operation(operation, input, names)?,
        }),
        Seed::Planes { planes } => Ok(KernelSeed::Planes(
            planes
                .iter()
                .map(|&id| reference(id, input, names))
                .collect::<Result<_, _>>()?,
        )),
        Seed::Features { features, geometry } => {
            let features = features.iter().map(|&id| known(id, names)).collect::<Result<_, _>>()?;
            Ok(if *geometry {
                KernelSeed::Geometry(features)
            } else {
                KernelSeed::Features(features)
            })
        }
    }
}

/// The wire form of a pattern: a linear or a circular pattern by its layout.
fn pattern_view(f: &PatternFeature, names: &mut NameTable) -> FeatureSpec {
    let seed = seed_view(f.seed(), names);
    let skip = f
        .skip()
        .iter()
        .map(|&(first, second)| InstanceIndex { first, second })
        .collect();
    match f.layout() {
        PatternLayout::Linear {
            first,
            second,
            seed_only,
        } => FeatureSpec::LinearPattern {
            seed,
            first: linear_view(first, names),
            second: second.as_ref().map(|d| linear_view(d, names)),
            seed_only: *seed_only,
            skip,
            propagate: f.propagate(),
            vary: vary_view(f.vary(), names),
        },
        PatternLayout::Circular {
            axis,
            flip,
            first,
            second,
        } => FeatureSpec::CircularPattern {
            seed,
            axis: axis_view(axis, names),
            flip: *flip,
            first: circular_view(first),
            second: second.as_ref().map(second_view),
            skip,
            propagate: f.propagate(),
            vary: vary_view(f.vary(), names),
        },
    }
}

/// The wire form of a direction of a linear pattern.
pub(crate) fn linear_view(d: &KernelLinear, names: &mut NameTable) -> LinearDirection {
    LinearDirection {
        direction: axis_view(&d.direction, names),
        flip: d.flip,
        spacing: d.spacing,
        count: d.count,
        up_to: d.up_to.as_ref().map(|u| UpTo {
            reference: names.id(u.reference.name()),
            offset: u.offset,
            reverse_offset: u.reverse_offset,
            given: match u.given {
                KernelUpToGiven::Spacing => UpToGiven::Spacing,
                KernelUpToGiven::Count => UpToGiven::Count,
            },
            from: u.from.as_ref().map(|r| names.id(r.name())),
        }),
        increment: d.increment,
        vary_sketch: d.vary_sketch,
    }
}

/// The wire form of the second arm of a circular pattern.
pub(crate) fn second_view(second: &KernelSecond) -> CircularSecond {
    match second {
        KernelSecond::Symmetric => CircularSecond::Symmetric,
        KernelSecond::Own(direction) => CircularSecond::Own {
            direction: circular_view(direction),
        },
    }
}

/// The wire form of an arm of a circular pattern.
pub(crate) fn circular_view(direction: &KernelCircular) -> CircularDirection {
    CircularDirection {
        spacing: match direction.spacing {
            KernelSpacing::Instance(angle) => AngularSpacing::Instance { angle },
            KernelSpacing::Equal(total) => AngularSpacing::Equal { total },
        },
        count: direction.count,
        increment: direction.increment,
    }
}

/// The wire form of a choice of a direction or an axis.
pub(crate) fn axis_view(choice: &KernelAxisChoice, names: &mut NameTable) -> AxisChoice {
    match choice {
        KernelAxisChoice::Base(axis) => AxisChoice::Base {
            axis: wire_base_axis(*axis),
        },
        KernelAxisChoice::On(reference) => AxisChoice::On {
            reference: names.id(reference.name()),
        },
        KernelAxisChoice::Dimension(dimension) => AxisChoice::Dimension {
            dimension: names.id(dimension),
        },
    }
}

/// The wire form of the motion of a transform.
fn motion_view(motion: &KernelMotion, names: &mut NameTable) -> Motion {
    match motion {
        KernelMotion::Translate(vector) => Motion::Translate {
            vector: (*vector).into(),
        },
        KernelMotion::Along {
            direction,
            distance,
            flip,
        } => Motion::Along {
            direction: axis_view(direction, names),
            distance: *distance,
            flip: *flip,
        },
        KernelMotion::Between { from, to } => Motion::Between {
            from: point_view(from, names),
            to: point_view(to, names),
        },
        KernelMotion::Rotate { axis, angle, flip } => Motion::Rotate {
            axis: axis_view(axis, names),
            angle: *angle,
            flip: *flip,
        },
        KernelMotion::Scale { centre, factor } => Motion::Scale {
            centre: point_view(centre, names),
            factor: *factor,
        },
    }
}

/// The wire form of a choice of a plane.
/// The wire form of the rebuild of an Edit Curve.
fn rebuild_view(rebuild: &KernelRebuild) -> CurveRebuild {
    CurveRebuild {
        degree: rebuild.degree,
        method: match rebuild.method {
            KernelRebuildMethod::Count(count) => RebuildMethod::Count { count },
            KernelRebuildMethod::Tolerance(tolerance) => RebuildMethod::Tolerance { tolerance },
        },
        hold_ends: rebuild.hold_ends,
        hold_tangents: rebuild.hold_tangents,
        keep_corners: rebuild.keep_corners,
    }
}

/// The wire form of a move of a control point of an Edit Curve.
fn move_view(m: &KernelControlMove, names: &mut NameTable) -> ControlMove {
    ControlMove {
        index: m.index(),
        of: m.of(),
        share: m.share(),
        frame: match m.frame() {
            KernelMoveFrame::World => MoveFrame::World,
            KernelMoveFrame::Curve => MoveFrame::Curve,
        },
        offset: m.offset().into(),
        to: m.to().map(|r| names.id(r.name())),
        weight: m.weight(),
        active: m.is_active(),
    }
}

fn choice_view(choice: &KernelChoice, names: &mut NameTable) -> PlaneChoice {
    match choice {
        KernelChoice::Base(plane) => PlaneChoice::Base {
            plane: wire_plane(*plane),
        },
        KernelChoice::On(reference) => PlaneChoice::On {
            reference: names.id(reference.name()),
        },
    }
}

/// The wire form of the tool of a trim surface or a cut with surface feature.
fn trim_tool_view(tool: &KernelTrimTool, names: &mut NameTable) -> TrimTool {
    match tool {
        KernelTrimTool::Bodies(bodies) => TrimTool::Bodies {
            bodies: bodies.iter().map(|r| names.id(r.name())).collect(),
        },
        KernelTrimTool::Plane(plane) => TrimTool::Plane {
            plane: choice_view(plane, names),
        },
    }
}

/// The wire form of the side a trim surface or a cut with surface feature keeps.
fn trim_keep_view(keep: KernelTrimKeep) -> TrimKeep {
    match keep {
        KernelTrimKeep::Front => TrimKeep::Front,
        KernelTrimKeep::Behind => TrimKeep::Behind,
    }
}

/// The wire form of what a feature builds from its profile.
fn result_view(result: &KernelResult, names: &mut NameTable) -> ProfileResult {
    match result {
        KernelResult::Solid(operation) => ProfileResult::Solid {
            operation: operation_view(operation, names),
        },
        KernelResult::Thin { operation, wall } => ProfileResult::Thin {
            operation: operation_view(operation, names),
            wall: wall_view(*wall),
        },
        KernelResult::Surface => ProfileResult::Surface,
    }
}

/// The wire form of the thickness of a wall.
fn wall_view(wall: ThinWall) -> ThinWallSpec {
    match wall {
        ThinWall::Front(thickness) => ThinWallSpec::Front { thickness },
        ThinWall::Back(thickness) => ThinWallSpec::Back { thickness },
        ThinWall::Symmetric(thickness) => ThinWallSpec::Symmetric { thickness },
        ThinWall::TwoSides { front, back } => ThinWallSpec::TwoSides { front, back },
    }
}

/// The thickness of a wall from its wire form.
fn kernel_wall(wall: ThinWallSpec) -> ThinWall {
    match wall {
        ThinWallSpec::Front { thickness } => ThinWall::Front(thickness),
        ThinWallSpec::Back { thickness } => ThinWall::Back(thickness),
        ThinWallSpec::Symmetric { thickness } => ThinWall::Symmetric(thickness),
        ThinWallSpec::TwoSides { front, back } => ThinWall::TwoSides { front, back },
    }
}

/// The wire form of the result kind of a feature with tools.
fn operation_view(operation: &KernelOperation, names: &mut NameTable) -> ToolOperation {
    let mut scope = |refs: &[Reference]| refs.iter().map(|r| names.id(r.name())).collect();
    match operation {
        KernelOperation::NewBody => ToolOperation::NewBody,
        KernelOperation::Add(refs) => ToolOperation::Add { scope: scope(refs) },
        KernelOperation::Remove(refs) => ToolOperation::Remove { scope: scope(refs) },
        KernelOperation::Intersect(refs) => ToolOperation::Intersect { scope: scope(refs) },
    }
}

/// The wire form of an end condition: an end up to an object as the kind of its object, with its offset.
fn end_view(end: &KernelEnd, names: &mut NameTable) -> EndCondition {
    match end {
        KernelEnd::Blind(length) => EndCondition::Blind { length: *length },
        KernelEnd::UpTo { object, offset } => {
            let offset = *offset;
            match object {
                EndObject::Vertex(vertex) => EndCondition::UpToVertex {
                    vertex: names.id(vertex.name()),
                    offset,
                },
                EndObject::Face(face) => EndCondition::UpToFace {
                    face: choice_view(face, names),
                    offset,
                },
                EndObject::Next => EndCondition::UpToNext { offset },
                EndObject::Body(body) => EndCondition::UpToBody {
                    body: names.id(body.name()),
                    offset,
                },
            }
        }
        KernelEnd::ThroughAll => EndCondition::ThroughAll,
    }
}

/// The kind of feature the parameters describe, the token of its name.
fn kind_of(spec: &FeatureSpec) -> Token {
    match spec {
        FeatureSpec::Sketch { .. } => Token::Sketch,
        FeatureSpec::SpatialSketch => Token::SpatialSketch,
        FeatureSpec::SurfaceSketch { .. } => Token::SurfaceSketch,
        FeatureSpec::TransformSketch { .. } => Token::TransformSketch,
        FeatureSpec::Extrude { .. } => Token::Extrude,
        FeatureSpec::Revolve { .. } => Token::Revolve,
        FeatureSpec::Sweep { .. } => Token::Sweep,
        FeatureSpec::Loft { .. } => Token::Loft,
        FeatureSpec::Boolean { .. } => Token::Boolean,
        FeatureSpec::Fillet { .. } => Token::Fillet,
        FeatureSpec::Chamfer { .. } => Token::Chamfer,
        FeatureSpec::Plane { .. } => Token::Plane,
        FeatureSpec::Point { .. } => Token::ConstructionPoint,
        FeatureSpec::Helix { .. } => Token::Helix,
        FeatureSpec::ProjectCurve { .. } => Token::ProjectCurve,
        FeatureSpec::EditCurve { .. } => Token::EditCurve,
        FeatureSpec::Hole { .. } => Token::Hole,
        FeatureSpec::Rib { .. } => Token::Rib,
        FeatureSpec::Mirror { .. } => Token::Mirror,
        FeatureSpec::LinearPattern { .. } => Token::LinearPattern,
        FeatureSpec::CircularPattern { .. } => Token::CircularPattern,
        FeatureSpec::DeleteFace { .. } => Token::DeleteFace,
        FeatureSpec::DeleteBody { .. } => Token::DeleteBody,
        FeatureSpec::TrimSurface { .. } => Token::TrimSurface,
        FeatureSpec::CutWithSurface { .. } => Token::CutWithSurface,
        FeatureSpec::ExtendSurface { .. } => Token::ExtendSurface,
        FeatureSpec::OffsetSurface { .. } => Token::OffsetSurface,
        FeatureSpec::PlanarSurface { .. } => Token::PlanarSurface,
        FeatureSpec::MeowNurbs { .. } => Token::MeowNurbs,
        FeatureSpec::Freeform { .. } => Token::Freeform,
        FeatureSpec::Knit { .. } => Token::Knit,
        FeatureSpec::Thicken { .. } => Token::Thicken,
        FeatureSpec::Transform { .. } => Token::Transform,
        FeatureSpec::Hollow { .. } => Token::Hollow,
        FeatureSpec::MoveFace { .. } => Token::MoveFace,
        FeatureSpec::Lip { .. } => Token::Lip,
        FeatureSpec::PipeCut { .. } => Token::PipeCut,
        FeatureSpec::Draft { .. } => Token::Draft,
        FeatureSpec::SplitLine { .. } => Token::SplitLine,
        FeatureSpec::Subd { .. } => Token::Subd,
        FeatureSpec::Import { .. } => Token::Import,
    }
}

/// The feature named `name` with the parameters `spec`; its references are made in `input`, the state the feature
/// regenerates on, which is only computed if the parameters have references. A sketch keeps the content of
/// `previous` (applying the spec to an existing sketch feature changes only where it lies); a new sketch is empty.
///
/// # Errors
/// [`Refusal::BadRequest`] for an extrusion, revolution, sweep or loft without regions, a revolution without an axis,
/// a sweep without a path, a fillet or a chamfer without sets or a set without targets, or a name the session did not
/// give;
/// [`Refusal::NotInInput`] or [`Refusal::Lost`] for an object that is not in `input` (see [`Input::missing`]);
/// [`Refusal::Reference`] for an object that cannot be
/// found again reliably; [`Refusal::WrongState`] with `InputComputed` if `input` cannot be computed.
pub fn build_feature(
    spec: &FeatureSpec,
    name: pm_naming::Name,
    previous: Option<&Feature>,
    input: &mut Input<'_>,
    names: &NameTable,
) -> Result<Feature, Refusal> {
    match spec {
        FeatureSpec::Sketch { placement, flip } => {
            let placement = kernel_choice(placement, input, names)?;
            // The frame of the stored sketch does not matter: the feature places the sketch at every regeneration,
            // and a new sketch has no coordinates yet. The frame of Top is a right-handed one at hand.
            let sketch = match previous {
                Some(Feature::Sketch(f)) => f.sketch().clone(),
                _ => Sketch::new(name.clone(), KernelPlane::Top.frame(false)),
            };
            Ok(Feature::Sketch(SketchFeature::new(name, placement, *flip, sketch)))
        }
        FeatureSpec::SpatialSketch => {
            // The frame of the stored sketch does not matter, as for a sketch in a plane: the feature places it in the
            // frame of the world.
            let sketch = match previous {
                Some(Feature::Sketch(f)) if f.sketch().space() == SketchSpace::Spatial => f.sketch().clone(),
                _ => Sketch::new_spatial(name.clone(), KernelPlane::Top.frame(false)),
            };
            Ok(Feature::Sketch(SketchFeature::spatial(name, sketch)))
        }
        FeatureSpec::SurfaceSketch { faces, origin } => {
            let (faces, origin, placement) = laid_faces(faces, origin, input, names)?;
            let sketch = match previous {
                Some(Feature::Sketch(f)) if f.sketch().boundary().is_some() => f.sketch().clone(),
                _ => Sketch::new_on_faces(name.clone(), placement.frame(), placement.clone(), placement.boundary())
                    .map_err(Refusal::Sketch)?,
            };
            Ok(Feature::Sketch(SketchFeature::placed(
                name,
                SketchPlacement::Faces { faces, origin },
                sketch,
            )))
        }
        FeatureSpec::TransformSketch {
            source,
            result,
            placement,
            origin,
            axes,
            motion,
        } => {
            // A copy of the same source keeps its sketch, as the sketcher edited it, and its reference to the source: it
            // takes nothing of it anew, so that it is changed also where the source is gone.
            let kept = match previous {
                Some(Feature::TransformSketch(f)) if *result == SketchResult::Copy => f
                    .copy()
                    .filter(|_| names.name(*source) == Some(f.source().name()))
                    .map(|sketch| (f.source().clone(), sketch.clone())),
                _ => None,
            };
            let source = match &kept {
                Some((source, _)) => source.clone(),
                None => reference(*source, input, names)?,
            };
            if source.kind() != EntityKind::Sketch {
                return Err(Refusal::BadRequest(
                    "a Transform Sketch transforms a sketch".to_string(),
                ));
            }
            let placement = match placement {
                TransformPlacement::Source => KernelTransformPlacement::Source,
                TransformPlacement::Plane { placement, flip } => KernelTransformPlacement::Plane {
                    choice: kernel_choice(placement, input, names)?,
                    flip: *flip,
                },
                TransformPlacement::Faces { faces, origin } => {
                    let (faces, origin, _) = laid_faces(faces, origin, input, names)?;
                    KernelTransformPlacement::Faces { faces, origin }
                }
                TransformPlacement::Space => KernelTransformPlacement::Space,
            };
            let result = match result {
                SketchResult::Move if !matches!(placement, KernelTransformPlacement::Source) => {
                    return Err(Refusal::BadRequest("a moved sketch lies where it lies".to_string()));
                }
                SketchResult::Move => KernelSketchResult::Move,
                SketchResult::Link => KernelSketchResult::Link,
                SketchResult::Copy => KernelSketchResult::Copy(match kept {
                    Some((_, sketch)) => sketch,
                    None => {
                        let state = input.state()?;
                        let entry = state
                            .sketch(source.name())
                            .expect("a reference of kind Sketch made in the input names a sketch there");
                        Arc::new(copy_of(entry, &name).map_err(Refusal::Sketch)?)
                    }
                }),
            };
            let origin = origin.as_ref().map(|p| kernel_point(p, input, names)).transpose()?;
            let axes = match axes {
                MotionAxes::Sketch => KernelMotionAxes::Sketch,
                MotionAxes::World => KernelMotionAxes::World,
            };
            let motion = KernelSketchMotion {
                shift: Vec3::from(motion.shift),
                axis: kernel_coordinate(motion.axis),
                angle: motion.angle,
            };
            Ok(Feature::TransformSketch(TransformSketchFeature::new(
                name, source, result, placement, origin, axes, motion,
            )))
        }
        FeatureSpec::Extrude {
            profile,
            extent,
            flip,
            result,
            start,
            draft,
            second_draft,
            direction,
        } => {
            let profile = references(
                profile,
                "an extrusion extrudes at least one region or curve",
                input,
                names,
            )?;
            let result = kernel_result(result, input, names)?;
            let mut end = |end: &EndCondition| -> Result<KernelEnd, Refusal> {
                let (object, offset) = match end {
                    EndCondition::Blind { length } => return Ok(KernelEnd::Blind(*length)),
                    EndCondition::ThroughAll => return Ok(KernelEnd::ThroughAll),
                    EndCondition::UpToVertex { vertex, offset } => {
                        (EndObject::Vertex(reference(*vertex, input, names)?), *offset)
                    }
                    EndCondition::UpToFace { face, offset } => {
                        (EndObject::Face(kernel_choice(face, input, names)?), *offset)
                    }
                    EndCondition::UpToNext { offset } => (EndObject::Next, *offset),
                    EndCondition::UpToBody { body, offset } => {
                        (EndObject::Body(reference(*body, input, names)?), *offset)
                    }
                };
                if !offset.is_finite() {
                    return Err(Refusal::BadRequest(
                        "the offset of an end of an extrusion is not finite".to_string(),
                    ));
                }
                Ok(KernelEnd::UpTo { object, offset })
            };
            let extent = match extent {
                ExtrudeExtent::OneSide { end: e } => KernelExtent::OneSide(end(e)?),
                ExtrudeExtent::TwoSides { first, second } => KernelExtent::TwoSides {
                    first: end(first)?,
                    second: end(second)?,
                },
                ExtrudeExtent::Symmetric { length } => KernelExtent::Symmetric(*length),
            };
            let start = match *start {
                ExtrudeStart::Sketch => KernelStart::Sketch,
                ExtrudeStart::Offset { distance } => KernelStart::Offset(distance),
            };
            if second_draft.is_some() && !matches!(extent, KernelExtent::TwoSides { .. }) {
                return Err(Refusal::BadRequest(
                    "only an extrusion of two sides has a second draft".to_string(),
                ));
            }
            let direction = direction.map(|d| kernel_axis(&d, input, names)).transpose()?;
            let feature = ExtrudeFeature::new(name, profile, extent, *flip, result)
                .with_start(start)
                .with_drafts(draft.map(kernel_draft), second_draft.map(kernel_draft))
                .with_direction(direction);
            Ok(Feature::Extrude(feature))
        }
        FeatureSpec::Revolve {
            profile,
            axis,
            extent,
            flip,
            result,
        } => {
            let profile = references(profile, "a revolution turns at least one region or curve", input, names)?;
            let result = kernel_result(result, input, names)?;
            let axis = axis.ok_or_else(|| Refusal::BadRequest("a revolution turns about an axis".to_string()))?;
            let axis = reference(axis, input, names)?;
            let extent = match *extent {
                RevolveExtent::OneSide { angle } => KernelRevolveExtent::OneSide(angle),
                RevolveExtent::TwoSides { first, second } => KernelRevolveExtent::TwoSides { first, second },
                RevolveExtent::Symmetric { angle } => KernelRevolveExtent::Symmetric(angle),
            };
            Ok(Feature::Revolve(RevolveFeature::new(
                name, profile, axis, extent, *flip, result,
            )))
        }
        FeatureSpec::Sweep {
            profile,
            path,
            twist,
            result,
            direction,
        } => {
            let profile = references(profile, "a sweep sweeps at least one region or curve", input, names)?;
            let result = kernel_result(result, input, names)?;
            let path = references(path, "a sweep follows a path of at least one entity", input, names)?;
            let direction = direction.map(|d| kernel_axis(&d, input, names)).transpose()?;
            let feature = SweepFeature::new(name, profile, path, *twist, result).with_direction(direction);
            Ok(Feature::Sweep(feature))
        }
        FeatureSpec::Loft {
            profile,
            start,
            connections,
            guides,
            radial,
            influence,
            first_point,
            last_point,
            result,
        } => {
            let profile = references(profile, "a loft lofts at least one region or curve", input, names)?;
            let start = start.map(|start| reference(start, input, names)).transpose()?;
            let connections = connections
                .iter()
                .map(|c| {
                    let points = c
                        .points
                        .iter()
                        .map(|p| {
                            Ok(ProfilePoint {
                                entity: reference(p.entity, input, names)?,
                                at: p.at,
                            })
                        })
                        .collect::<Result<_, Refusal>>()?;
                    Ok(LoftConnection { points })
                })
                .collect::<Result<_, Refusal>>()?;
            let guides = guides
                .iter()
                .map(|&g| reference(g, input, names))
                .collect::<Result<_, Refusal>>()?;
            let mut point = |p: &Option<PointChoice>| p.as_ref().map(|p| kernel_point(p, input, names)).transpose();
            let points = LoftPoints {
                first: point(first_point)?,
                last: point(last_point)?,
            };
            let result = kernel_result(result, input, names)?;
            let influence = match influence {
                GuideInfluence::ToNextSharp => KernelInfluence::ToNextSharp,
                GuideInfluence::ToNextGuide => KernelInfluence::ToNextGuide,
            };
            Ok(Feature::Loft(
                LoftFeature::new(name, profile, start, connections, guides, points, result)
                    .with_influence(influence)
                    .with_radial_alignment(*radial),
            ))
        }
        FeatureSpec::Boolean { operation } => {
            let mut list = |ids: &[NameId]| -> Result<Vec<Reference>, Refusal> {
                ids.iter().map(|&id| reference(id, input, names)).collect()
            };
            let spec = match operation {
                BooleanOperation::Unite { bodies } => BooleanSpec::Unite(list(bodies)?),
                BooleanOperation::Subtract {
                    targets,
                    tools,
                    keep_tools,
                } => BooleanSpec::Subtract {
                    targets: list(targets)?,
                    tools: list(tools)?,
                    keep_tools: *keep_tools,
                },
                BooleanOperation::Intersect { bodies } => BooleanSpec::Intersect(list(bodies)?),
            };
            Ok(Feature::Boolean(BooleanFeature::new(name, spec)))
        }
        FeatureSpec::Fillet {
            sets,
            size_kind,
            propagate,
            propagates_over,
            overflow,
            cross_section,
            transition,
        } => {
            if sets.is_empty() {
                return Err(Refusal::BadRequest("a fillet has at least one set".to_string()));
            }
            let sets = sets
                .iter()
                .map(|s| {
                    let controls = s
                        .controls
                        .iter()
                        .map(|c| {
                            Ok(FilletControl {
                                place: match c.place {
                                    WireControlPlace::Vertex { vertex } => {
                                        KernelControlPlace::Vertex(reference(vertex, input, names)?)
                                    }
                                    WireControlPlace::Along { edge, from, fraction } => KernelControlPlace::Along {
                                        edge: reference(edge, input, names)?,
                                        from: match from {
                                            Some(v) => Some(reference(v, input, names)?),
                                            None => first_vertex(edge, input, names)?,
                                        },
                                        fraction,
                                    },
                                },
                                size: c.size,
                                rho: c.rho,
                            })
                        })
                        .collect::<Result<_, Refusal>>()?;
                    Ok(FilletSet {
                        targets: references(&s.targets, "a set of a fillet rounds at least one edge", input, names)?,
                        size: s.size,
                        controls,
                    })
                })
                .collect::<Result<_, Refusal>>()?;
            Ok(Feature::Fillet(
                FilletFeature::new(name, sets, *propagate)
                    .with_propagation(kernel_propagation(*propagate, *propagates_over))
                    .with_overflow(kernel_overflow(*overflow))
                    .with_size_kind(kernel_size_kind(*size_kind))
                    .with_cross_section(kernel_cross_section(*cross_section))
                    .with_transition(kernel_transition(*transition)),
            ))
        }
        FeatureSpec::Chamfer {
            sets,
            propagate,
            propagates_over,
            corner,
        } => {
            if sets.is_empty() {
                return Err(Refusal::BadRequest("a chamfer has at least one set".to_string()));
            }
            let sets = sets
                .iter()
                .map(|s| {
                    Ok(KernelChamferSet {
                        targets: references(&s.targets, "a set of a chamfer cuts at least one edge", input, names)?,
                        measure: kernel_measure(s.measure),
                    })
                })
                .collect::<Result<_, Refusal>>()?;
            Ok(Feature::Chamfer(
                ChamferFeature::new(name, sets, *propagate)
                    .with_propagation(kernel_propagation(*propagate, *propagates_over))
                    .with_corner(kernel_chamfer_corner(*corner)),
            ))
        }
        FeatureSpec::Plane { definition, flip } => {
            let definition = kernel_definition(definition, input, names)?;
            Ok(Feature::Plane(PlaneFeature::new(name, definition, *flip)))
        }
        FeatureSpec::Point { definition } => {
            let definition = match definition {
                PointDefinition::OnCurve { curve, share } => KernelPointDefinition::OnCurve {
                    curve: awaited(*curve, CONSTRUCTION_REFERENCE, input, names)?,
                    share: *share,
                },
            };
            Ok(Feature::Point(PointFeature::new(name, definition)))
        }
        FeatureSpec::Helix {
            circle,
            size,
            taper,
            left_handed,
            start_angle,
            reverse,
        } => {
            let circle = awaited(*circle, CONSTRUCTION_REFERENCE, input, names)?;
            let size = match *size {
                HelixSize::PitchRevolutions { pitch, revolutions } => {
                    KernelHelixSize::PitchRevolutions { pitch, revolutions }
                }
                HelixSize::HeightRevolutions { height, revolutions } => {
                    KernelHelixSize::HeightRevolutions { height, revolutions }
                }
                HelixSize::HeightPitch { height, pitch } => KernelHelixSize::HeightPitch { height, pitch },
            };
            if !start_angle.is_finite() {
                return Err(Refusal::BadRequest(format!("the start angle {start_angle} of a helix")));
            }
            Ok(Feature::Helix(HelixFeature::new(
                name,
                circle,
                size,
                *taper,
                *left_handed,
                *start_angle,
                *reverse,
            )))
        }
        FeatureSpec::ProjectCurve {
            source,
            along,
            faces,
            sense,
            rebuild,
        } => {
            let source = references(source, "a projection needs the curves to project", input, names)?;
            let along = along.map(|plane| kernel_choice(&plane, input, names)).transpose()?;
            let faces = match faces {
                None => FaceScope::Every,
                Some(faces) => FaceScope::Chosen(references(faces, "a projection needs its Faces", input, names)?),
            };
            let sense = match sense {
                ProjectionSense::Both => KernelSense::Both,
                ProjectionSense::Along => KernelSense::Along,
                ProjectionSense::Against => KernelSense::Against,
            };
            let rebuild = rebuild
                .map(|r| {
                    finite_tolerance(r.tolerance)?;
                    Ok::<_, Refusal>(ProjectCurveFeature::rebuild_within(r.degree, r.tolerance))
                })
                .transpose()?;
            Ok(Feature::ProjectCurve(
                ProjectCurveFeature::new(name, source, along, faces, sense).with_rebuild(rebuild),
            ))
        }
        FeatureSpec::EditCurve {
            inputs,
            rebuild,
            moves,
            flatten_onto,
        } => {
            let inputs = inputs
                .iter()
                .map(|&id| reference(id, input, names))
                .collect::<Result<_, _>>()?;
            let rebuild = kernel_rebuild(rebuild)?;
            let moves = moves
                .iter()
                .map(|m| kernel_move(m, input, names))
                .collect::<Result<_, _>>()?;
            let flatten_onto = flatten_onto
                .map(|plane| kernel_choice(&plane, input, names))
                .transpose()?;
            Ok(Feature::EditCurve(EditCurveFeature::new(
                name,
                inputs,
                rebuild,
                moves,
                flatten_onto,
            )))
        }
        FeatureSpec::Mirror { plane, seed, propagate } => {
            let plane = kernel_choice(plane, input, names)?;
            let seed = kernel_seed(seed, input, names)?;
            Ok(Feature::Mirror(MirrorFeature::new(name, plane, seed, *propagate)))
        }
        FeatureSpec::LinearPattern {
            seed,
            first,
            second,
            seed_only,
            skip,
            propagate,
            vary,
        } => {
            let mut linear = |d: &LinearDirection| -> Result<KernelLinear, Refusal> {
                let up_to = match &d.up_to {
                    Some(u) => Some(KernelUpTo {
                        reference: reference(u.reference, input, names)?,
                        offset: u.offset,
                        reverse_offset: u.reverse_offset,
                        given: match u.given {
                            UpToGiven::Spacing => KernelUpToGiven::Spacing,
                            UpToGiven::Count => KernelUpToGiven::Count,
                        },
                        from: u.from.map(|id| reference(id, input, names)).transpose()?,
                    }),
                    None => None,
                };
                Ok(kernel_linear(d, kernel_axis(&d.direction, input, names)?, up_to))
            };
            let layout = PatternLayout::Linear {
                first: linear(first)?,
                second: second.as_ref().map(&mut linear).transpose()?,
                seed_only: *seed_only,
            };
            let seed = kernel_seed(seed, input, names)?;
            Ok(Feature::Pattern(
                PatternFeature::new(name, layout, seed, kernel_skip(skip), *propagate)
                    .with_vary(kernel_vary(vary, names)?),
            ))
        }
        FeatureSpec::CircularPattern {
            seed,
            axis,
            flip,
            first,
            second,
            skip,
            propagate,
            vary,
        } => {
            let layout = PatternLayout::Circular {
                axis: kernel_axis(axis, input, names)?,
                flip: *flip,
                first: kernel_circular(first),
                second: second.as_ref().map(kernel_second),
            };
            let seed = kernel_seed(seed, input, names)?;
            Ok(Feature::Pattern(
                PatternFeature::new(name, layout, seed, kernel_skip(skip), *propagate)
                    .with_vary(kernel_vary(vary, names)?),
            ))
        }
        FeatureSpec::DeleteFace { faces, option } => {
            let faces = references(faces, "a delete face feature removes at least one face", input, names)?;
            let option = match option {
                DeleteFaceOption::Delete => KernelDeleteFaceOption::Delete,
                DeleteFaceOption::Patch => KernelDeleteFaceOption::Patch,
            };
            Ok(Feature::DeleteFace(DeleteFaceFeature::new(name, faces, option)))
        }
        FeatureSpec::DeleteBody { bodies } => {
            let bodies = references(bodies, "a delete body feature removes at least one body", input, names)?;
            Ok(Feature::DeleteBody(DeleteBodyFeature::new(name, bodies)))
        }
        FeatureSpec::SplitLine { sketch } => Ok(Feature::SplitLine(SplitLineFeature::new(
            name,
            awaited(*sketch, "a split line needs its sketch", input, names)?,
        ))),
        FeatureSpec::Subd { faces } => {
            // The cage is edited in the mode of the cage and not part of the spec: applying the spec to a Subd feature
            // keeps its cage, and a new one has none.
            let cage = match previous {
                Some(Feature::Subd(f)) => f.cage().clone(),
                _ => Arc::new(Cage::new()),
            };
            let faces = match faces {
                WireSubdFaces::Merged => SubdFaces::Merged,
                WireSubdFaces::PerCageFace => SubdFaces::PerCageFace,
            };
            Ok(Feature::Subd(SubdFeature::new(name, cage, faces)))
        }
        FeatureSpec::Import { file, text } => {
            // The text is sent only where it changes: without it, the import keeps the text it holds.
            let text: Arc<str> = match (text, previous) {
                (Some(text), _) => Arc::from(text.as_str()),
                (None, Some(Feature::Import(f))) => f.text().clone(),
                (None, _) => {
                    return Err(Refusal::BadRequest(
                        "a new import needs the text of its file".to_string(),
                    ));
                }
            };
            Ok(Feature::Import(ImportFeature::new(name, file.clone(), text)))
        }
        FeatureSpec::Transform { bodies, motion, copy } => {
            let bodies = references(bodies, "a transform moves at least one body", input, names)?;
            let motion = kernel_motion(motion, input, names)?;
            Ok(Feature::Transform(TransformFeature::new(name, bodies, motion, *copy)))
        }
        FeatureSpec::TrimSurface { targets, tool, keep } => {
            let targets = references(targets, "a trim surface feature trims at least one sheet", input, names)?;
            let tool = kernel_trim_tool(tool, "a trim surface feature trims at one body at least", input, names)?;
            Ok(Feature::TrimSurface(TrimSurfaceFeature::new(
                name,
                targets,
                tool,
                kernel_trim_keep(*keep),
            )))
        }
        FeatureSpec::CutWithSurface { targets, tool, keep } => {
            let targets = references(
                targets,
                "a cut with surface feature cuts at least one solid",
                input,
                names,
            )?;
            let tool = kernel_trim_tool(
                tool,
                "a cut with surface feature cuts at one body at least",
                input,
                names,
            )?;
            Ok(Feature::CutWithSurface(CutWithSurfaceFeature::new(
                name,
                targets,
                tool,
                kernel_trim_keep(*keep),
            )))
        }
        FeatureSpec::ExtendSurface { edges, shape, end } => {
            let edges = references(
                edges,
                "an extend surface feature extends at least one edge",
                input,
                names,
            )?;
            let shape = match shape {
                ExtendShape::SameSurface => KernelExtendShape::SameSurface,
                ExtendShape::Linear => KernelExtendShape::Linear,
                ExtendShape::Soft => KernelExtendShape::Soft,
            };
            let end = match end {
                ExtendEnd::Distance { distance } => KernelExtendEnd::Distance(*distance),
                ExtendEnd::UpToSurface { plane } => KernelExtendEnd::UpToSurface(kernel_choice(plane, input, names)?),
            };
            Ok(Feature::ExtendSurface(ExtendSurfaceFeature::new(
                name, edges, shape, end,
            )))
        }
        FeatureSpec::OffsetSurface { faces, distance, flip } => {
            let faces = references(
                faces,
                "an offset surface feature offsets at least one face",
                input,
                names,
            )?;
            Ok(Feature::OffsetSurface(OffsetSurfaceFeature::new(
                name, faces, *distance, *flip,
            )))
        }
        FeatureSpec::PlanarSurface { boundary } => {
            let boundary = references(
                boundary,
                "a planar surface is bounded by at least one curve",
                input,
                names,
            )?;
            Ok(Feature::PlanarSurface(PlanarSurfaceFeature::new(name, boundary)))
        }
        FeatureSpec::MeowNurbs {
            boundary,
            guides,
            strength,
            fairing,
        } => {
            if boundary.is_empty() {
                return Err(Refusal::BadRequest(
                    "a meowNURBS fill is bounded by at least one piece".to_string(),
                ));
            }
            let boundary = boundary
                .iter()
                .map(|p| {
                    Ok(MeowBoundary {
                        piece: reference(p.piece, input, names)?,
                        continuity: kernel_level(p.continuity),
                    })
                })
                .collect::<Result<Vec<_>, Refusal>>()?;
            let guides = guides
                .iter()
                .map(|&id| reference(id, input, names))
                .collect::<Result<Vec<_>, _>>()?;
            Ok(Feature::MeowNurbs(
                MeowNurbsFeature::new(name, boundary, guides, *strength).with_fairing(kernel_fairing(*fairing)),
            ))
        }
        FeatureSpec::Freeform {
            faces,
            degree,
            spans,
            direction,
            edges,
            edits,
        } => {
            let faces = references(faces, "a Freeform rebuilds at least one face", input, names)?;
            let index = |n: u32| usize::try_from(n).expect("a number on the wire fits an index");
            let space = |degree: &[u32; 2], spans: &[u32; 2]| NetSpace {
                degree: degree.map(index),
                spans: spans.map(index),
            };
            let direction = direction.map(|id| reference(id, input, names)).transpose()?;
            let edges = edges
                .iter()
                .map(|c| {
                    Ok(FreeformCondition {
                        edge: reference(c.edge, input, names)?,
                        condition: c.condition.map(kernel_level),
                    })
                })
                .collect::<Result<Vec<_>, Refusal>>()?;
            let edits = edits
                .iter()
                .map(|e| {
                    let offset = Vec3::from(e.offset);
                    if !offset.is_finite() {
                        return Err(Refusal::BadRequest(format!("the entry {e:?} of a Freeform")));
                    }
                    let frame = match &e.frame {
                        FreeformFrame::World => KernelFreeformFrame::World,
                        FreeformFrame::Surface => KernelFreeformFrame::Surface,
                        FreeformFrame::Plane { plane } => {
                            KernelFreeformFrame::Plane(kernel_choice(plane, input, names)?)
                        }
                    };
                    Ok(FreeformEntry {
                        space: space(&e.degree, &e.spans),
                        points: e.points.iter().map(|p| p.map(index)).collect(),
                        frame,
                        offset,
                        radius: e.radius,
                        symmetric: e
                            .symmetric
                            .map(|plane| kernel_choice(&plane, input, names))
                            .transpose()?,
                        enabled: e.enabled,
                    })
                })
                .collect::<Result<Vec<_>, Refusal>>()?;
            Ok(Feature::Freeform(FreeformFeature::new(
                name,
                faces,
                space(degree, spans),
                direction,
                edges,
                edits,
            )))
        }
        FeatureSpec::Knit {
            bodies,
            result,
            tolerance,
        } => {
            let sheets = references(bodies, "a knit feature joins at least one surface body", input, names)?;
            let result = match result {
                KnitResult::Sheet => KernelKnitResult::Sheet,
                KnitResult::Solid => KernelKnitResult::Solid,
            };
            Ok(Feature::Knit(
                KnitFeature::new(name, sheets, result).with_tolerance(*tolerance),
            ))
        }
        FeatureSpec::Thicken {
            bodies,
            thickness,
            side,
        } => {
            let sheets = references(
                bodies,
                "a thicken feature thickens at least one surface body",
                input,
                names,
            )?;
            let side = match side {
                ThickenSide::Front => KernelThickenSide::Front,
                ThickenSide::Behind => KernelThickenSide::Behind,
                ThickenSide::Both => KernelThickenSide::Both,
            };
            Ok(Feature::Thicken(ThickenFeature::new(name, sheets, *thickness, side)))
        }
        FeatureSpec::Hollow {
            faces,
            bodies,
            thickness,
            side,
        } => {
            if faces.is_empty() && bodies.is_empty() {
                return Err(Refusal::BadRequest(
                    "a hollow feature opens at least one face or hollows at least one solid".to_string(),
                ));
            }
            let faces = faces
                .iter()
                .map(|&id| reference(id, input, names))
                .collect::<Result<Vec<Reference>, Refusal>>()?;
            let bodies = bodies
                .iter()
                .map(|&id| reference(id, input, names))
                .collect::<Result<Vec<Reference>, Refusal>>()?;
            let side = match side {
                HollowSide::Inside => KernelHollowSide::Inside,
                HollowSide::Outside => KernelHollowSide::Outside,
            };
            Ok(Feature::Hollow(HollowFeature::new(
                name, faces, bodies, *thickness, side,
            )))
        }
        FeatureSpec::MoveFace {
            faces,
            distance,
            flip,
            motion,
        } => {
            let faces = references(faces, "a move face feature moves at least one face", input, names)?;
            let motion = KernelFaceMotion {
                space: match motion.space {
                    MotionSpace::World => KernelMotionSpace::World,
                    MotionSpace::Face => KernelMotionSpace::Face,
                },
                shift: Vec3::from(motion.shift),
                axis: kernel_coordinate(motion.axis),
                angle: motion.angle,
                factor: motion.factor,
            };
            Ok(Feature::MoveFace(
                MoveFaceFeature::new(name, faces, *distance, *flip).with_motion(motion),
            ))
        }
        FeatureSpec::Lip {
            kind,
            rim,
            edges,
            width,
            height,
            propagate,
        } => {
            // Empty lists are taken: the feature fails with its own error when it regenerates.
            let rim = rim
                .iter()
                .map(|&id| reference(id, input, names))
                .collect::<Result<Vec<Reference>, Refusal>>()?;
            let edges = edges
                .iter()
                .map(|&id| reference(id, input, names))
                .collect::<Result<Vec<Reference>, Refusal>>()?;
            let kind = match kind {
                LipKind::Lip => KernelLipKind::Lip,
                LipKind::Groove => KernelLipKind::Groove,
            };
            Ok(Feature::Lip(LipFeature::new(
                name, kind, rim, edges, *width, *height, *propagate,
            )))
        }
        FeatureSpec::PipeCut { edges, faces, radius } => {
            // Empty lists are taken: the feature fails with its own error when it regenerates.
            let edges = edges
                .iter()
                .map(|&id| reference(id, input, names))
                .collect::<Result<Vec<Reference>, Refusal>>()?;
            let faces = faces
                .iter()
                .map(|&id| reference(id, input, names))
                .collect::<Result<Vec<Reference>, Refusal>>()?;
            Ok(Feature::PipeCut(PipeCutFeature::new(name, edges, faces, *radius)))
        }
        FeatureSpec::Draft {
            neutral,
            faces,
            angle,
            flip,
            propagate,
        } => {
            let neutral = kernel_choice(neutral, input, names)?;
            let faces = references(faces, "a draft feature drafts at least one face", input, names)?;
            Ok(Feature::Draft(DraftFeature::new(
                name, neutral, faces, *angle, *flip, *propagate,
            )))
        }
        FeatureSpec::Hole {
            locations,
            shape,
            start,
            end,
            flip,
            scope,
            thread,
        } => {
            let locations = references(locations, "a hole stands at at least one point", input, names)?;
            let scope = scope
                .iter()
                .map(|&id| reference(id, input, names))
                .collect::<Result<Vec<_>, Refusal>>()?;
            Ok(Feature::Hole(HoleFeature::new(
                name,
                locations,
                kernel_hole_shape(shape),
                match start {
                    HoleStart::Part => KernelHoleStart::Part,
                    HoleStart::Sketch => KernelHoleStart::Sketch,
                },
                match *end {
                    HoleEnd::Blind { depth } => KernelHoleEnd::Blind(depth),
                    HoleEnd::ThroughAll => KernelHoleEnd::ThroughAll,
                },
                *flip,
                scope,
                thread.as_ref().map(kernel_thread),
            )))
        }
        FeatureSpec::Rib {
            profile,
            wall,
            flip,
            scope,
        } => {
            let profile = references(profile, "a rib grows from at least one curve", input, names)?;
            let scope = scope
                .iter()
                .map(|&id| reference(id, input, names))
                .collect::<Result<Vec<_>, Refusal>>()?;
            Ok(Feature::Rib(RibFeature::new(
                name,
                profile,
                kernel_wall(*wall),
                *flip,
                scope,
            )))
        }
    }
}

/// The kernel's definition of a construction plane, its references made in `input`.
///
/// # Errors
/// Those of [`reference`].
fn kernel_definition(
    definition: &PlaneDefinition,
    input: &mut Input<'_>,
    names: &NameTable,
) -> Result<KernelDefinition, Refusal> {
    Ok(match definition {
        PlaneDefinition::Offset {
            base,
            distance,
            reverse,
        } => KernelDefinition::Offset {
            base: kernel_choice(base, input, names)?,
            distance: *distance,
            reverse: *reverse,
        },
        PlaneDefinition::ThroughPoint { base, point } => KernelDefinition::ThroughPoint {
            base: kernel_choice(base, input, names)?,
            point: kernel_point(point, input, names)?,
        },
        PlaneDefinition::ThreePoints { points: [a, b, c] } => KernelDefinition::ThreePoints {
            points: [
                kernel_point(a, input, names)?,
                kernel_point(b, input, names)?,
                kernel_point(c, input, names)?,
            ],
        },
        PlaneDefinition::NormalToLine { line, point } => KernelDefinition::NormalToLine {
            line: awaited(*line, CONSTRUCTION_REFERENCE, input, names)?,
            point: kernel_point(point, input, names)?,
        },
        PlaneDefinition::NormalToCurve { curve, point } => KernelDefinition::NormalToCurve {
            curve: awaited(*curve, CONSTRUCTION_REFERENCE, input, names)?,
            point: kernel_point(point, input, names)?,
        },
        PlaneDefinition::Middle { of } => KernelDefinition::Middle {
            of: match of {
                PlaneMiddle::Planes {
                    first,
                    second,
                    other_bisector,
                } => KernelMiddle::Planes {
                    first: kernel_choice(first, input, names)?,
                    second: kernel_choice(second, input, names)?,
                    other_bisector: *other_bisector,
                },
                PlaneMiddle::Line { line } => KernelMiddle::Line {
                    line: awaited(*line, CONSTRUCTION_REFERENCE, input, names)?,
                },
                PlaneMiddle::Points { first, second } => KernelMiddle::Points {
                    first: kernel_point(first, input, names)?,
                    second: kernel_point(second, input, names)?,
                },
            },
        },
        PlaneDefinition::AtAngle {
            line,
            from,
            angle,
            reverse,
        } => KernelDefinition::AtAngle {
            line: kernel_axis(
                line.as_ref()
                    .ok_or_else(|| Refusal::BadRequest(CONSTRUCTION_REFERENCE.to_string()))?,
                input,
                names,
            )?,
            from: match from {
                None => None,
                Some(AngleFrom::Plane { plane }) => Some(KernelAngleFrom::Plane(kernel_choice(plane, input, names)?)),
                Some(AngleFrom::Point { point }) => Some(KernelAngleFrom::Point(kernel_point(point, input, names)?)),
                Some(AngleFrom::Line { line }) => Some(KernelAngleFrom::Line(reference(*line, input, names)?)),
            },
            angle: *angle,
            reverse: *reverse,
        },
        PlaneDefinition::Fixed { point, normal } => KernelDefinition::Fixed {
            point: Vec3::from(*point),
            normal: Vec3::from(*normal),
        },
    })
}

/// The ways to make a construction plane of the objects `picks` ([`KernelDefinition::of_picks`],
/// [`RequestBody::PlaneWays`]), in the input of the plane feature `feature` of `part` or, for a new plane, of a feature
/// inserted at the marker. A way with a free number takes it from `distance` (in mm) or `angle` (in rad).
///
/// # Errors
/// [`Refusal::BadRequest`] for a feature the part does not have, a number the session never gave or an object picked
/// twice; those of [`Input::state`] and of [`reference`].
///
/// # Cost
/// That of [`KernelDefinition::of_picks`] and of [`Input::state`].
///
/// [`RequestBody::PlaneWays`]: pm_protocol::RequestBody::PlaneWays
pub fn plane_ways(
    part: &Part,
    feature: Option<NameId>,
    picks: &[PlanePick],
    (distance, angle): (f64, f64),
    names: &mut NameTable,
) -> Result<Vec<PlaneDefinition>, Refusal> {
    let twice = (1..picks.len()).any(|i| picks[..i].contains(&picks[i]));
    if twice {
        return Err(Refusal::BadRequest("an object is picked twice for a plane".to_string()));
    }
    let at = match feature {
        Some(feature) => feature_at(part, feature, names)?,
        None => part.rollback(),
    };
    let mut input = Input::new(part, at);
    let picks = picks
        .iter()
        .map(|pick| {
            Ok(match pick {
                PlanePick::Base { plane } => KernelPick::Base(kernel_plane(*plane)),
                PlanePick::Origin => KernelPick::Origin,
                PlanePick::On { reference: on } => KernelPick::On(reference(*on, &mut input, names)?),
            })
        })
        .collect::<Result<Vec<KernelPick>, Refusal>>()?;
    let ways = KernelDefinition::of_picks(input.state()?, &picks, distance, angle);
    Ok(ways.iter().map(|way| definition_view(way, names)).collect())
}

/// What a construction plane, point or curve lacks without the object it is built on.
const CONSTRUCTION_REFERENCE: &str = "a construction object needs its line or curve";

/// The reference to an object a draft awaits until it is picked (the line or the curve of a construction plane or
/// point, the circle of a helix, the sketch of a split line), made in `input`; `missing` says what lacks without one.
///
/// # Errors
/// [`Refusal::BadRequest`] with `missing` without one; those of [`reference`].
fn awaited(
    name: Option<NameId>,
    missing: &str,
    input: &mut Input<'_>,
    names: &NameTable,
) -> Result<Reference, Refusal> {
    let name = name.ok_or_else(|| Refusal::BadRequest(missing.to_string()))?;
    reference(name, input, names)
}

/// The kernel's choice of a point, its reference made in `input`.
///
/// # Errors
/// Those of [`reference`].
fn kernel_point(choice: &PointChoice, input: &mut Input<'_>, names: &NameTable) -> Result<KernelPoint, Refusal> {
    Ok(match choice {
        PointChoice::Origin => KernelPoint::Origin,
        PointChoice::On { reference: on } => KernelPoint::On(reference(*on, input, names)?),
    })
}

/// The kernel's choice of a plane, its reference made in `input`.
///
/// # Errors
/// Those of [`reference`].
/// A tolerance of a rebuild as the kernel takes it: finite. Whether it lies above the linear resolution the feature
/// decides when it regenerates.
///
/// # Errors
/// [`Refusal::BadRequest`] for a tolerance that is not finite.
fn finite_tolerance(tolerance: f64) -> Result<(), Refusal> {
    match tolerance.is_finite() {
        true => Ok(()),
        false => Err(Refusal::BadRequest(format!("the tolerance {tolerance} of a rebuild"))),
    }
}

/// The kernel's form of the rebuild of an Edit Curve. The degree and the count are checked when the feature
/// regenerates.
///
/// # Errors
/// [`Refusal::BadRequest`] for a tolerance that is not finite.
fn kernel_rebuild(rebuild: &CurveRebuild) -> Result<KernelRebuild, Refusal> {
    let method = match rebuild.method {
        RebuildMethod::Count { count } => KernelRebuildMethod::Count(count),
        RebuildMethod::Tolerance { tolerance } => {
            finite_tolerance(tolerance)?;
            KernelRebuildMethod::Tolerance(tolerance)
        }
    };
    Ok(KernelRebuild {
        degree: rebuild.degree,
        method,
        hold_ends: rebuild.hold_ends,
        hold_tangents: rebuild.hold_tangents,
        keep_corners: rebuild.keep_corners,
    })
}

/// The kernel's form of a move of a control point of an Edit Curve. Whether its weight is positive the feature decides
/// when it regenerates.
///
/// # Errors
/// [`Refusal::BadRequest`] for an index not below the count, a share outside [0, 1], an offset or a weight that is not
/// finite; the errors of the reference to its point.
fn kernel_move(m: &ControlMove, input: &mut Input<'_>, names: &NameTable) -> Result<KernelControlMove, Refusal> {
    let offset = Vec3::from(m.offset);
    if !KernelControlMove::holds(m.index, m.of, m.share) || !offset.is_finite() || !m.weight.is_none_or(f64::is_finite)
    {
        return Err(Refusal::BadRequest(format!("the move {m:?} of a control point")));
    }
    let to = m.to.map(|id| reference(id, input, names)).transpose()?;
    let frame = match m.frame {
        MoveFrame::World => KernelMoveFrame::World,
        MoveFrame::Curve => KernelMoveFrame::Curve,
    };
    Ok(KernelControlMove::new(m.index, m.of, m.share)
        .with_offset(frame, offset)
        .with_to(to)
        .with_weight(m.weight)
        .with_active(m.active))
}

fn kernel_choice(choice: &PlaneChoice, input: &mut Input<'_>, names: &NameTable) -> Result<KernelChoice, Refusal> {
    Ok(match choice {
        PlaneChoice::Base { plane } => KernelChoice::Base(kernel_plane(*plane)),
        PlaneChoice::On { reference: on } => KernelChoice::On(reference(*on, input, names)?),
    })
}

/// The kernel's tool of a trim surface or a cut with surface feature, its references made in `input`.
///
/// # Errors
/// [`Refusal::BadRequest`] with `empty` for a tool of no bodies; those of [`reference`].
fn kernel_trim_tool(
    tool: &TrimTool,
    empty: &str,
    input: &mut Input<'_>,
    names: &NameTable,
) -> Result<KernelTrimTool, Refusal> {
    Ok(match tool {
        TrimTool::Bodies { bodies } => KernelTrimTool::Bodies(references(bodies, empty, input, names)?),
        TrimTool::Plane { plane } => KernelTrimTool::Plane(kernel_choice(plane, input, names)?),
    })
}

/// The kernel's side of a trim surface or a cut with surface feature.
fn kernel_trim_keep(keep: TrimKeep) -> KernelTrimKeep {
    match keep {
        TrimKeep::Front => KernelTrimKeep::Front,
        TrimKeep::Behind => KernelTrimKeep::Behind,
    }
}

/// The kernel's choice of a direction or an axis, its reference made in `input`.
///
/// # Errors
/// Those of [`reference`].
fn kernel_axis(choice: &AxisChoice, input: &mut Input<'_>, names: &NameTable) -> Result<KernelAxisChoice, Refusal> {
    Ok(match choice {
        AxisChoice::Base { axis } => KernelAxisChoice::Base(kernel_base_axis(*axis)),
        AxisChoice::On { reference: on } => KernelAxisChoice::On(reference(*on, input, names)?),
        AxisChoice::Dimension { dimension } => KernelAxisChoice::Dimension(known(*dimension, names)?),
    })
}

/// The kernel's motion of a transform, its references made in `input`.
///
/// # Errors
/// Those of [`reference`].
fn kernel_motion(motion: &Motion, input: &mut Input<'_>, names: &NameTable) -> Result<KernelMotion, Refusal> {
    Ok(match motion {
        Motion::Translate { vector } => KernelMotion::Translate(Vec3::from(*vector)),
        Motion::Along {
            direction,
            distance,
            flip,
        } => KernelMotion::Along {
            direction: kernel_axis(direction, input, names)?,
            distance: *distance,
            flip: *flip,
        },
        Motion::Between { from, to } => KernelMotion::Between {
            from: kernel_point(from, input, names)?,
            to: kernel_point(to, input, names)?,
        },
        Motion::Rotate { axis, angle, flip } => KernelMotion::Rotate {
            axis: kernel_axis(axis, input, names)?,
            angle: *angle,
            flip: *flip,
        },
        Motion::Scale { centre, factor } => KernelMotion::Scale {
            centre: kernel_point(centre, input, names)?,
            factor: *factor,
        },
    })
}

/// The kernel's base axis.
pub(crate) fn kernel_base_axis(axis: BaseAxis) -> KernelBaseAxis {
    match axis {
        BaseAxis::X => KernelBaseAxis::X,
        BaseAxis::Y => KernelBaseAxis::Y,
        BaseAxis::Z => KernelBaseAxis::Z,
    }
}

/// The wire form of a base axis.
pub(crate) fn wire_base_axis(axis: KernelBaseAxis) -> BaseAxis {
    match axis {
        KernelBaseAxis::X => BaseAxis::X,
        KernelBaseAxis::Y => BaseAxis::Y,
        KernelBaseAxis::Z => BaseAxis::Z,
    }
}

/// The kernel's direction of a linear pattern of the numbers of `d`, running along `direction`, with the end
/// `up_to`: the choices, which name objects, are made by the caller in the state they are chosen in.
pub(crate) fn kernel_linear(
    d: &LinearDirection,
    direction: KernelAxisChoice,
    up_to: Option<KernelUpTo>,
) -> KernelLinear {
    KernelLinear {
        direction,
        flip: d.flip,
        spacing: d.spacing,
        count: d.count,
        up_to,
        increment: d.increment,
        vary_sketch: d.vary_sketch,
    }
}

/// The kernel's second arm of a circular pattern.
pub(crate) fn kernel_second(second: &CircularSecond) -> KernelSecond {
    match second {
        CircularSecond::Symmetric => KernelSecond::Symmetric,
        CircularSecond::Own { direction } => KernelSecond::Own(kernel_circular(direction)),
    }
}

/// The kernel's arm of a circular pattern.
pub(crate) fn kernel_circular(direction: &CircularDirection) -> KernelCircular {
    KernelCircular {
        spacing: match direction.spacing {
            AngularSpacing::Instance { angle } => KernelSpacing::Instance(angle),
            AngularSpacing::Equal { total } => KernelSpacing::Equal(total),
        },
        count: direction.count,
        increment: direction.increment,
    }
}

/// The kernel's indices of the instances to skip.
fn kernel_skip(skip: &[InstanceIndex]) -> Vec<(u32, u32)> {
    skip.iter().map(|i| (i.first, i.second)).collect()
}

/// The kernel's result kind with the references of its scope made in `input`.
///
/// # Errors
/// Those of [`reference`].
fn kernel_operation(
    operation: &ToolOperation,
    input: &mut Input<'_>,
    names: &NameTable,
) -> Result<KernelOperation, Refusal> {
    let mut scope = |ids: &[NameId]| -> Result<Vec<Reference>, Refusal> {
        ids.iter().map(|&id| reference(id, input, names)).collect()
    };
    Ok(match operation {
        ToolOperation::NewBody => KernelOperation::NewBody,
        ToolOperation::Add { scope: ids } => KernelOperation::Add(scope(ids)?),
        ToolOperation::Remove { scope: ids } => KernelOperation::Remove(scope(ids)?),
        ToolOperation::Intersect { scope: ids } => KernelOperation::Intersect(scope(ids)?),
    })
}

/// What a feature builds from its profile, from its wire form: a solid or a wall with the references of its scope, or
/// a surface.
///
/// # Errors
/// Those of [`kernel_operation`].
fn kernel_result(result: &ProfileResult, input: &mut Input<'_>, names: &NameTable) -> Result<KernelResult, Refusal> {
    Ok(match result {
        ProfileResult::Solid { operation } => KernelResult::Solid(kernel_operation(operation, input, names)?),
        ProfileResult::Thin { operation, wall } => KernelResult::Thin {
            operation: kernel_operation(operation, input, names)?,
            wall: kernel_wall(*wall),
        },
        ProfileResult::Surface => KernelResult::Surface,
    })
}

/// The references to the objects named `ids` in `input`, at least one.
///
/// # Errors
/// [`Refusal::BadRequest`] with `empty` for no name; those of [`reference`].
fn references(
    ids: &[NameId],
    empty: &str,
    input: &mut Input<'_>,
    names: &NameTable,
) -> Result<Vec<Reference>, Refusal> {
    if ids.is_empty() {
        return Err(Refusal::BadRequest(empty.to_string()));
    }
    ids.iter().map(|&id| reference(id, input, names)).collect()
}

/// The place of the origin of a Surface Sketch on its Faces `faces` (per reference the Faces it resolves to) in
/// `state`: the place given, or the place of the Faces of its reference nearest to the point given
/// ([`SurfacePlacement::place_near`]).
///
/// # Errors
/// [`Refusal::BadRequest`] for a Face beyond the Faces, a place or point that is not finite, or a range of the data
/// that is not finite or not wider than a point.
fn surface_origin(origin: &SurfaceOrigin, faces: &[Vec<FaceId>], state: &State) -> Result<SurfacePlace, Refusal> {
    let face = match *origin {
        SurfaceOrigin::Place { face, .. } | SurfaceOrigin::Near { face, .. } => face,
    };
    let bad = || {
        Refusal::BadRequest(format!(
            "the origin {origin:?} lies on no place of Face {face} of {}",
            faces.len()
        ))
    };
    if face as usize >= faces.len() {
        return Err(bad());
    }
    match *origin {
        SurfaceOrigin::Place { face, uv, ranges } => {
            let parameters = carried_parameters(uv, ranges).ok_or_else(bad)?;
            Ok(SurfacePlace { face, parameters })
        }
        SurfaceOrigin::Near { face, point } => {
            let point = Vec3::from(point);
            if !point.is_finite() {
                return Err(bad());
            }
            Ok(SurfacePlacement::place_near(state, faces, face, point))
        }
    }
}

/// The carried parameters ([`CarriedParameters`]) of the parameters `uv` with the ranges `ranges` as a request or a
/// file gives them; none where `uv` or a range is not finite or a range is not wider than a point.
pub(crate) fn carried_parameters(uv: [f64; 2], ranges: [Option<[f64; 2]>; 2]) -> Option<CarriedParameters> {
    let uv = Vec2::from(uv);
    if !uv.is_finite() {
        return None;
    }
    let mut checked = [None; 2];
    for (k, range) in ranges.into_iter().enumerate() {
        if let Some([lo, hi]) = range {
            let wide = lo.is_finite()
                && hi.is_finite()
                && compare_exact(lo, hi, "the ends of a range as a request or a file gives them") == Ordering::Less;
            if !wide {
                return None;
            }
            checked[k] = Some(Range::new(lo, hi));
        }
    }
    Some(CarriedParameters { uv, ranges: checked })
}

/// The Faces `faces` with the origin `origin` on them as a sketch on Faces takes them, made in `input`: their
/// references, the place of the origin and the Faces laid flat from it. The Faces are laid flat before the feature is
/// made, so that a set that cannot be is refused as a whole.
///
/// # Errors
/// [`Refusal::BadRequest`] without Faces; those of [`references`], of [`surface_origin`] and of laying the Faces flat
/// ([`placement_refusal`]).
///
/// # Cost
/// The resolution of the Faces and their flattening.
fn laid_faces(
    faces: &[NameId],
    origin: &SurfaceOrigin,
    input: &mut Input<'_>,
    names: &NameTable,
) -> Result<(Vec<Reference>, SurfacePlace, Arc<SurfacePlacement>), Refusal> {
    let faces = references(faces, "a sketch on Faces lies on at least one Face", input, names)?;
    let state = input.state()?;
    let resolved = resolve_faces(&faces, state).map_err(placement_refusal)?;
    let origin = surface_origin(origin, &resolved, state)?;
    let placement = Arc::new(SurfacePlacement::new(state, &resolved, &origin).map_err(placement_refusal)?);
    Ok((faces, origin, placement))
}

/// The refusal of a set of Faces whose references do not resolve or that cannot be laid flat, as the feature would
/// report it.
fn placement_refusal(error: FeatureError) -> Refusal {
    match error {
        FeatureError::Parameter(e) => Refusal::Parameter(e),
        FeatureError::Reference(_, e) => Refusal::Reference(e),
        FeatureError::Sketch(e) => Refusal::Sketch(e),
        other => {
            panic!("Faces are resolved and laid flat or refused with their references or parameters, got {other:?}")
        }
    }
}

/// The vertex a place inside the edge `id` is measured from where the user gave none: the start of the edge in the
/// input, where the name is one edge with a start; none for a ring edge, which has no vertex, and for a name that is
/// not one edge there, which the feature then reports.
///
/// # Errors
/// Those of [`reference`] for the edge.
fn first_vertex(id: NameId, input: &mut Input<'_>, names: &NameTable) -> Result<Option<Reference>, Refusal> {
    let name = known(id, names)?;
    let state = input.state()?;
    let start = match state.candidates(&name, EntityKind::Edge)[..] {
        [pm_features::Located::Edge(edge)] => state.world().edge(edge).start().map(|v| v.id()),
        _ => None,
    };
    let Some(vertex) = start else {
        return Ok(None);
    };
    Reference::new(state, state.name_of(pm_features::Located::Vertex(vertex)))
        .map(Some)
        .map_err(Refusal::Reference)
}

/// The reference to the object named `id` in `input`.
///
/// # Errors
/// [`Refusal::NotInInput`] or [`Refusal::Lost`] if the object is not in the input of the feature (see
/// [`Input::missing`]); [`Refusal::Reference`] if it cannot be found again reliably; [`Refusal::BadRequest`] for a
/// number the session never gave.
fn reference(id: NameId, input: &mut Input<'_>, names: &NameTable) -> Result<Reference, Refusal> {
    let name = known(id, names)?;
    match Reference::new(input.state()?, name.clone()) {
        Ok(reference) => Ok(reference),
        Err(ReferenceError::Lost) => Err(input.missing(name)),
        Err(other) => Err(Refusal::Reference(other)),
    }
}

/// Every name a change of the feature list refers to, in the order of its fields, each once.
pub fn names_in_edit(edit: &FeatureEdit) -> Vec<NameId> {
    let mut found = Vec::new();
    let spec = match edit {
        FeatureEdit::Insert { spec, .. } => Some(spec),
        FeatureEdit::Replace { feature, spec, .. } => {
            found.push(*feature);
            Some(spec)
        }
        FeatureEdit::Remove { feature }
        | FeatureEdit::Move { feature, .. }
        | FeatureEdit::Suppress { feature, .. }
        | FeatureEdit::Hide { feature, .. } => {
            found.push(*feature);
            None
        }
        FeatureEdit::SetAppearance { target, .. } => {
            match target {
                AppearanceTarget::Part => {}
                AppearanceTarget::Features { features } => found.extend(features),
                AppearanceTarget::Faces { faces } => found.extend(faces),
            }
            None
        }
        FeatureEdit::SetRollback { .. } | FeatureEdit::ResetAppearance | FeatureEdit::SetVariables { .. } => None,
    };
    match spec {
        Some(FeatureSpec::Sketch {
            placement: PlaneChoice::On { reference },
            ..
        }) => found.push(*reference),
        Some(FeatureSpec::Sketch { .. } | FeatureSpec::SpatialSketch) => {}
        Some(FeatureSpec::SurfaceSketch { faces, .. }) => found.extend(faces),
        Some(FeatureSpec::TransformSketch {
            source,
            placement,
            origin,
            ..
        }) => {
            found.push(*source);
            match placement {
                TransformPlacement::Plane {
                    placement: PlaneChoice::On { reference },
                    ..
                } => found.push(*reference),
                TransformPlacement::Faces { faces, .. } => found.extend(faces),
                TransformPlacement::Source | TransformPlacement::Plane { .. } | TransformPlacement::Space => {}
            }
            found.extend(origin.as_ref().and_then(PointChoice::reference));
        }
        Some(FeatureSpec::Plane { definition, .. }) => found.extend(definition_names(definition)),
        Some(FeatureSpec::Point { definition }) => found.extend(definition.references()),
        Some(FeatureSpec::Helix { circle, .. }) => found.extend(circle),
        Some(FeatureSpec::ProjectCurve {
            source, along, faces, ..
        }) => {
            found.extend(source);
            found.extend(along.and_then(|plane| plane.reference()));
            found.extend(faces.iter().flatten());
        }
        Some(FeatureSpec::EditCurve {
            inputs,
            moves,
            flatten_onto,
            ..
        }) => {
            found.extend(inputs);
            found.extend(moves.iter().filter_map(|m| m.to));
            found.extend(flatten_onto.and_then(|plane| plane.reference()));
        }
        Some(FeatureSpec::Extrude {
            profile,
            extent,
            result,
            direction,
            ..
        }) => {
            found.extend(profile);
            let ends = match extent {
                ExtrudeExtent::OneSide { end } => vec![end],
                ExtrudeExtent::TwoSides { first, second } => vec![first, second],
                ExtrudeExtent::Symmetric { .. } => vec![],
            };
            found.extend(ends.into_iter().filter_map(EndCondition::reference));
            found.extend(direction.and_then(|d| d.name()));
            found.extend(result.scope());
        }
        Some(FeatureSpec::Revolve {
            profile, axis, result, ..
        }) => {
            found.extend(profile);
            found.extend(*axis);
            found.extend(result.scope());
        }
        Some(FeatureSpec::Sweep {
            profile,
            path,
            result,
            direction,
            ..
        }) => {
            found.extend(profile);
            found.extend(path);
            found.extend(direction.and_then(|d| d.name()));
            found.extend(result.scope());
        }
        Some(FeatureSpec::Loft {
            profile,
            start,
            connections,
            guides,
            first_point,
            last_point,
            result,
            ..
        }) => {
            found.extend(profile);
            found.extend(*start);
            found.extend(connections.iter().flat_map(|c| c.points.iter().map(|p| p.entity)));
            found.extend(guides);
            found.extend(first_point.iter().chain(last_point).filter_map(PointChoice::reference));
            found.extend(result.scope());
        }
        Some(FeatureSpec::Boolean { operation }) => match operation {
            BooleanOperation::Unite { bodies } | BooleanOperation::Intersect { bodies } => found.extend(bodies),
            BooleanOperation::Subtract { targets, tools, .. } => found.extend(targets.iter().chain(tools)),
        },
        Some(FeatureSpec::Fillet { sets, .. }) => {
            found.extend(sets.iter().flat_map(|s| s.targets.iter().copied()));
            found.extend(sets.iter().flat_map(|s| &s.controls).flat_map(|c| c.place.names()));
        }
        Some(FeatureSpec::Chamfer { sets, .. }) => found.extend(sets.iter().flat_map(|s| s.targets.iter().copied())),
        Some(FeatureSpec::Hole { locations, scope, .. }) => found.extend(locations.iter().chain(scope)),
        Some(FeatureSpec::Rib { profile, scope, .. }) => found.extend(profile.iter().chain(scope)),
        Some(FeatureSpec::Mirror { plane, seed, .. }) => {
            found.extend(plane.reference());
            found.extend(seed.names());
        }
        Some(FeatureSpec::LinearPattern {
            seed,
            first,
            second,
            vary,
            ..
        }) => {
            for direction in std::iter::once(first).chain(second) {
                found.extend(direction.direction.name());
                found.extend(
                    direction
                        .up_to
                        .iter()
                        .flat_map(|u| std::iter::once(u.reference).chain(u.from)),
                );
            }
            found.extend(seed.names());
            found.extend(vary_names(vary));
        }
        Some(FeatureSpec::CircularPattern { seed, axis, vary, .. }) => {
            found.extend(axis.name());
            found.extend(seed.names());
            found.extend(vary_names(vary));
        }
        Some(FeatureSpec::DeleteFace { faces, .. }) => found.extend(faces),
        Some(FeatureSpec::DeleteBody { bodies }) => found.extend(bodies),
        Some(FeatureSpec::SplitLine { sketch }) => found.extend(sketch),
        Some(FeatureSpec::Subd { .. }) | Some(FeatureSpec::Import { .. }) => {}
        Some(FeatureSpec::Transform { bodies, motion, .. }) => {
            found.extend(bodies);
            found.extend(motion.names());
        }
        Some(FeatureSpec::TrimSurface { targets, tool, .. })
        | Some(FeatureSpec::CutWithSurface { targets, tool, .. }) => {
            found.extend(tool.references());
            found.extend(targets);
        }
        Some(FeatureSpec::ExtendSurface { edges, end, .. }) => {
            found.extend(edges);
            if let ExtendEnd::UpToSurface { plane } = end {
                found.extend(plane.reference());
            }
        }
        Some(FeatureSpec::OffsetSurface { faces, .. }) | Some(FeatureSpec::MoveFace { faces, .. }) => {
            found.extend(faces)
        }
        Some(FeatureSpec::Draft { neutral, faces, .. }) => {
            found.extend(neutral.reference());
            found.extend(faces);
        }
        Some(FeatureSpec::PlanarSurface { boundary }) => found.extend(boundary),
        Some(FeatureSpec::MeowNurbs { boundary, guides, .. }) => {
            found.extend(boundary.iter().map(|p| p.piece));
            found.extend(guides);
        }
        Some(FeatureSpec::Freeform {
            faces,
            direction,
            edges,
            edits,
            ..
        }) => {
            found.extend(faces);
            found.extend(direction);
            found.extend(edges.iter().map(|c| c.edge));
            for entry in edits {
                if let FreeformFrame::Plane { plane } = entry.frame {
                    found.extend(plane.reference());
                }
                found.extend(entry.symmetric.and_then(|plane| plane.reference()));
            }
        }
        Some(FeatureSpec::Knit { bodies, .. }) | Some(FeatureSpec::Thicken { bodies, .. }) => found.extend(bodies),
        Some(FeatureSpec::Hollow { faces, bodies, .. }) => {
            found.extend(faces);
            found.extend(bodies);
        }
        Some(FeatureSpec::Lip { rim, edges, .. }) => {
            found.extend(rim);
            found.extend(edges);
        }
        Some(FeatureSpec::PipeCut { edges, faces, .. }) => {
            found.extend(edges);
            found.extend(faces);
        }
        None => {}
    }
    let mut seen = std::collections::BTreeSet::new();
    found.retain(|id| seen.insert(*id));
    found
}

/// The index of the feature named `id`.
///
/// # Errors
/// [`Refusal::BadRequest`] if the name is no feature of the part.
pub fn feature_at(part: &Part, id: NameId, names: &NameTable) -> Result<usize, Refusal> {
    let name = known(id, names)?;
    part.position(&name)
        .ok_or_else(|| Refusal::BadRequest(format!("{} is no feature of the part", name.to_text())))
}

/// The lengths and angles of the feature that `edit` inserts or replaces in `part` (the part with the edit applied and
/// regenerated), with where their marks stand in the state before it ([`Feature::parameter_marks`]), for the reply to a
/// preview. Empty for other edits, if the state before the feature is not computed (a feature before it fails), and
/// if the references the locations need do not resolve: the status of the feature tells the user why then.
///
/// # Cost
/// That of [`Feature::parameter_marks`]; finding a replaced feature is O(features).
pub fn parameter_views(part: &Part, edit: &FeatureEdit, names: &NameTable) -> Vec<ParameterView> {
    let locations = edited_at(part, edit, names)
        .and_then(|at| Some((&part.features()[at], part.state_before(at)?)))
        .and_then(|(feature, input)| feature.parameter_marks(input).ok())
        .unwrap_or_default();
    locations.iter().map(parameter_view).collect()
}

/// Where the manipulator of the motion of the feature stands that `edit` inserts or replaces in `part` (the part with
/// the edit applied and regenerated), in the state before it ([`Feature::manipulator`]), for the reply to a preview.
/// None for other edits and for features without such a motion, if the state before the feature is not computed, and
/// if the frame is not found (a reference does not resolve, the middle of the faces has no quadrature): the status of
/// the feature tells the user why then.
///
/// # Cost
/// That of [`Feature::manipulator`]; finding a replaced feature is O(features).
pub fn manipulator_view(part: &Part, edit: &FeatureEdit, names: &NameTable) -> Option<FrameView> {
    let at = edited_at(part, edit, names)?;
    let input = part.state_before(at)?;
    let frame = part.features()[at].manipulator(input).ok()??;
    Some(crate::sketch::frame_view(&frame))
}

/// The connectors of the loft that `edit` inserts or replaces in `part` (the part with the edit applied and
/// regenerated), in the state before it, its outlines sampled at [`DISPLAY_CHORD`] and [`DISPLAY_ANGLE`]
/// ([`Feature::loft_connectors`]), for the reply to a preview. None for other edits and other features, if the state
/// before the feature is not computed, and if its sections cannot be matched: the status of the feature tells the user
/// why then.
///
/// # Cost
/// That of [`Feature::loft_connectors`]; finding a replaced feature is O(features).
pub fn connector_views(part: &Part, edit: &FeatureEdit, names: &mut NameTable) -> Option<LoftConnectorsView> {
    let at = edited_at(part, edit, names)?;
    let input = part.state_before(at)?;
    let connectors = part.features()[at]
        .loft_connectors(input, DISPLAY_CHORD, DISPLAY_ANGLE)
        .ok()??;
    Some(connectors_view(&connectors, names))
}

/// The markers of the instances of the pattern that `edit` inserts or replaces in `part` (the part with the edit applied
/// and regenerated), in the state before it ([`Feature::pattern_markers`]), for the reply to a preview. Empty for other
/// edits and other features, if the state before the feature is not computed, and if the instances cannot be placed:
/// the status of the feature tells the user why then.
///
/// # Cost
/// That of [`Feature::pattern_markers`]; finding a replaced feature is O(features).
pub fn marker_views(part: &Part, edit: &FeatureEdit, names: &NameTable) -> Vec<InstanceMarkerView> {
    let markers = edited_at(part, edit, names)
        .and_then(|at| Some((at, part.state_before(at)?)))
        .and_then(|(at, input)| {
            let features = part.features();
            features[at].pattern_markers(input, &features[..at]).ok().flatten()
        })
        .unwrap_or_default();
    markers
        .iter()
        .map(|marker| InstanceMarkerView {
            index: InstanceIndex {
                first: marker.index.0,
                second: marker.index.1,
            },
            position: marker.point.into(),
        })
        .collect()
}

/// The control places and the springs of the fillet that `edit` inserts or replaces in `part` (the part with the edit
/// applied), in the state before it ([`Feature::fillet_markers`], [`Feature::fillet_springs`]), for the reply to a
/// preview; none for other edits and other features, and where the state before the fillet is not computed or it has
/// neither: no controls or none that can be placed, and no springs to show.
///
/// # Cost
/// That of [`Feature::fillet_markers`] and [`Feature::fillet_springs`].
pub fn fillet_preview_view(part: &Part, edit: &FeatureEdit, names: &mut NameTable) -> Option<FilletPreviewView> {
    let at = edited_at(part, edit, names)?;
    let input = part.state_before(at)?;
    let features = part.features();
    let markers = features[at]
        .fillet_markers(input, &features[..at])
        .ok()
        .flatten()
        .unwrap_or_default();
    let springs = features[at]
        .fillet_springs(input, &features[..at])
        .ok()
        .flatten()
        .unwrap_or_default();
    if markers.is_empty() && springs.is_empty() {
        return None;
    }
    let index = |i: usize| u32::try_from(i).expect("an index of a set or a control fits in 32 bits");
    Some(FilletPreviewView {
        springs: springs
            .iter()
            .map(|s| SpringView {
                set: index(s.set),
                distance: s.distance,
                angle: s.angle,
            })
            .collect(),
        controls: markers
            .iter()
            .map(|m| ControlMarkerView {
                set: index(m.set),
                control: m.control.map(index),
                position: m.point.into(),
                vertex: m.vertex.as_ref().map(|v| names.id(v)),
                value: m.size,
                rho: m.rho,
            })
            .collect(),
    })
}

/// What the curve feature that `edit` inserts or replaces in `part` (the part with the edit applied) reports for its
/// page ([`pm_features::CurveReport::of`] of its curve in the state after it, and the report of an Edit Curve that its
/// regeneration handed out with the curve, [`pm_features::CurveEntry::edit`]), with the direction of a projection in
/// the state before it ([`Feature::projection_direction`]); none for other edits and other features. Where the curve
/// fails the report counts nothing and only the direction is given, where it resolves.
///
/// # Cost
/// The length of the curve, a copy of the report of an Edit Curve, and for a projection the resolution of its source
/// and plane: no rebuild.
pub fn curve_preview_view(part: &Part, edit: &FeatureEdit, names: &NameTable) -> Option<CurvePreviewView> {
    let at = edited_at(part, edit, names)?;
    let features = part.features();
    let name = features[at].name();
    let direction = part
        .state_before(at)
        .and_then(|input| features[at].projection_direction(input, &features[..at]))
        .map(|(at, direction)| DirectionMarkerView {
            at: at.into(),
            direction: direction.into(),
        });
    let entry = part.state_after(at).and_then(|state| match state.locate(name) {
        Some(pm_features::Located::Curve(c)) => Some(state.curve_at(c)),
        _ => None,
    });
    let report = entry.map(pm_features::CurveReport::of);
    let count = |n: usize| u32::try_from(n).expect("a curve has fewer than 2³² pieces");
    let edit = entry.and_then(pm_features::CurveEntry::edit).map(edit_curve_view);
    match (report, direction) {
        (None, None) => None,
        (report, direction) => Some(CurvePreviewView {
            pieces: report.map_or(0, |r| count(r.pieces)),
            corners: report.map_or(0, |r| count(r.corners)),
            length: report.and_then(|r| r.length),
            closed: report.is_some_and(|r| r.closed),
            direction,
            fit: report.and_then(|r| r.fit).map(|fit| CurveFitView {
                count: count(fit.count),
                deviation: fit.deviation,
            }),
            edit,
        }),
    }
}

/// The nets of the Freeform that `edit` inserts or replaces in `part` (the part with the edit applied), from the report
/// its regeneration put into the state after it ([`pm_features::State::freeform`]); none for other edits and other
/// features, and where the Freeform fails. The Faces and Edges it names keep their IDs and names through the feature.
///
/// # Cost
/// O(control points) for the view: no rebuild.
pub fn freeform_preview_view(part: &Part, edit: &FeatureEdit, names: &mut NameTable) -> Option<FreeformView> {
    let at = edited_at(part, edit, names)?;
    let state = part.state_after(at)?;
    let report = state.freeform()?;
    let world = state.world();
    let wire = |n: usize| u32::try_from(n).expect("a net has fewer than 2³² control points");
    let id = |name: Option<pm_naming::Name>, names: &mut NameTable| {
        names.id(&name.expect("the faces and edges of a regenerated state are named"))
    };
    let faces = report
        .report
        .faces
        .iter()
        .zip(&report.frames)
        .map(|(face, frames)| {
            let points = |net: &pm_geometry::NurbsSurface| net.points().iter().map(|&p| p.into()).collect();
            let level = |condition: Option<pm_geometry::Continuity>| condition.map(level_view);
            FreeformFaceView {
                face: id(world.face_name(face.face), names),
                direction: id(world.edge_name(face.direction), names),
                counts: [face.surface.u_knots().count(), face.surface.v_knots().count()].map(wire),
                nodes: points(&face.surface),
                base: points(&face.base),
                bound: face.bound.clone(),
                frames: frames.iter().map(|axes| axes.map(|axis| axis.into())).collect(),
                edges: face
                    .edges
                    .iter()
                    .map(|e| FreeformEdgeView {
                        edge: id(world.edge_name(e.edge), names),
                        default: level(e.default),
                        used: level(e.used),
                    })
                    .collect(),
                entries: report
                    .entries
                    .iter()
                    .zip(&report.axes)
                    .map(|(entry, axes)| {
                        entry.map(|k| {
                            let done = &face.entries[k];
                            FreeformEntryView {
                                moved: done.moved.iter().map(|&i| wire(i)).collect(),
                                kept: done.kept,
                                replaced: done.replaced,
                                axes: axes.map(|axes| axes.map(|axis| axis.into())),
                            }
                        })
                    })
                    .collect(),
            }
        })
        .collect();
    Some(FreeformView { faces })
}

/// The wire form of the report of an Edit Curve.
fn edit_curve_view(report: &pm_features::EditCurveReport) -> EditCurveView {
    let index = |i: usize| u32::try_from(i).expect("a curve has fewer than 2³² control points");
    let points = |points: &[Vec3]| points.iter().map(|&p| p.into()).collect();
    EditCurveView {
        degree: index(report.degree),
        base: points(&report.base),
        points: points(&report.points),
        weights: report.weights.clone(),
        shares: report.shares.clone(),
        frames: report.frames.iter().map(|axes| axes.map(Into::into)).collect(),
        moves: report
            .moves
            .iter()
            .map(|target| MoveTargetView {
                point: index(target.point),
                by_place: target.by_place,
            })
            .collect(),
        corners: report.corners.iter().map(|&c| index(c)).collect(),
        base_deviation: report.base_deviation,
        edited_deviation: report.edited_deviation,
        deviations: report
            .deviations
            .iter()
            .map(|&(at, deviation)| DeviationView {
                at: at.into(),
                deviation,
            })
            .collect(),
        reached: report.reached,
    }
}

/// The numbers of the seed of the pattern that `edit` inserts or replaces in `part` (the part with the edit applied),
/// each with its value ([`pm_features::seed_numbers`]), for the reply to a preview; empty for other edits, other
/// features, patterns of bodies or planes, and where the state before the pattern is not computed.
///
/// # Cost
/// O(features) to find the seed features, and their numbers.
pub fn seed_parameter_views(part: &Part, edit: &FeatureEdit, names: &mut NameTable) -> Vec<SeedParameterView> {
    let Some(at) = edited_at(part, edit, names) else {
        return Vec::new();
    };
    let (features, Some(input)) = (part.features(), part.state_before(at)) else {
        return Vec::new();
    };
    let Feature::Pattern(pattern) = &features[at] else {
        return Vec::new();
    };
    let seeds: Vec<&Feature> = features[..at]
        .iter()
        .filter(|f| pattern.seed().features().contains(f.name()))
        .collect();
    seed_numbers(&seeds, input)
        .into_iter()
        .map(|n| SeedParameterView {
            feature: names.id(&n.feature),
            number: wire_number(&n.number, names),
            value: n.value,
            kind: crate::variables::number_kind_view(n.kind),
        })
        .collect()
}

/// The wire form of the connectors of a loft.
fn connectors_view(connectors: &LoftConnectors, names: &mut NameTable) -> LoftConnectorsView {
    let mut point = |p: &OutlinePoint| OutlinePointView {
        entity: names.id(&p.entity),
        at: p.at,
        position: p.position.into(),
    };
    LoftConnectorsView {
        outlines: connectors
            .outlines
            .iter()
            .map(|outline| outline.iter().map(&mut point).collect())
            .collect(),
        closed: connectors.closed,
        connectors: connectors
            .connectors
            .iter()
            .map(|c| LoftConnectorView {
                points: c.points.iter().map(&mut point).collect(),
                connection: c
                    .connection
                    .map(|i| u32::try_from(i).expect("a loft has fewer than 2³² connections")),
                fixed: c.fixed,
                anchor: c
                    .anchor
                    .map(|i| u32::try_from(i).expect("a radial matching has two sections")),
            })
            .collect(),
    }
}

/// The index of the feature that `edit` inserts or replaces in `part`, the part with the edit applied; none for other
/// edits and for a replaced feature the part does not hold.
fn edited_at(part: &Part, edit: &FeatureEdit, names: &NameTable) -> Option<usize> {
    match edit {
        // The marker moves behind an inserted feature.
        FeatureEdit::Insert { .. } => part.rollback().checked_sub(1),
        FeatureEdit::Replace { feature, .. } => feature_at(part, *feature, names).ok(),
        FeatureEdit::Remove { .. }
        | FeatureEdit::Move { .. }
        | FeatureEdit::Suppress { .. }
        | FeatureEdit::Hide { .. }
        | FeatureEdit::SetAppearance { .. }
        | FeatureEdit::ResetAppearance
        | FeatureEdit::SetRollback { .. }
        | FeatureEdit::SetVariables { .. } => None,
    }
}

/// The features the instances to vary of a pattern name, in their order.
fn vary_names(vary: &Vary) -> Vec<NameId> {
    vary.variations
        .iter()
        .map(|v| v.feature)
        .chain(vary.modified.iter().flat_map(|m| m.values.iter().map(|v| v.feature)))
        .collect()
}

/// The index of a set of a fillet or a chamfer on the wire.
fn wire_set(set: usize) -> u32 {
    u32::try_from(set).expect("the sets of a feature are numbered on the wire")
}

/// The wire form of a coordinate of a number of a feature.
fn wire_coordinate(axis: KernelCoordinate) -> Coordinate {
    match axis {
        KernelCoordinate::X => Coordinate::X,
        KernelCoordinate::Y => Coordinate::Y,
        KernelCoordinate::Z => Coordinate::Z,
    }
}

/// The kernel's form of a coordinate of a number of a feature.
fn kernel_coordinate(axis: Coordinate) -> KernelCoordinate {
    match axis {
        Coordinate::X => KernelCoordinate::X,
        Coordinate::Y => KernelCoordinate::Y,
        Coordinate::Z => KernelCoordinate::Z,
    }
}

/// The wire form of a number of a feature's parameters.
pub fn wire_parameter(parameter: KernelParameter) -> FeatureParameter {
    let of_two = |which: KernelOfTwo| match which {
        KernelOfTwo::First => OfTwo::First,
        KernelOfTwo::Second => OfTwo::Second,
    };
    match parameter {
        KernelParameter::Extent => FeatureParameter::Extent,
        KernelParameter::First => FeatureParameter::First,
        KernelParameter::Second => FeatureParameter::Second,
        KernelParameter::Size(set) => FeatureParameter::Size { set: wire_set(set) },
        KernelParameter::ChamferFirst(set) => FeatureParameter::ChamferFirst { set: wire_set(set) },
        KernelParameter::ChamferSecond(set) => FeatureParameter::ChamferSecond { set: wire_set(set) },
        KernelParameter::ChamferAngle(set) => FeatureParameter::ChamferAngle { set: wire_set(set) },
        KernelParameter::ControlSize(set, control) => FeatureParameter::ControlSize {
            set: wire_set(set),
            control: wire_set(control),
        },
        KernelParameter::ControlRho(set, control) => FeatureParameter::ControlRho {
            set: wire_set(set),
            control: wire_set(control),
        },
        KernelParameter::ControlFraction(set, control) => FeatureParameter::ControlFraction {
            set: wire_set(set),
            control: wire_set(control),
        },
        KernelParameter::Distance => FeatureParameter::Distance,
        KernelParameter::Angle => FeatureParameter::Angle,
        KernelParameter::Twist => FeatureParameter::Twist,
        KernelParameter::HoleDiameter => FeatureParameter::HoleDiameter,
        KernelParameter::HoleDepth => FeatureParameter::HoleDepth,
        KernelParameter::HeadDiameter => FeatureParameter::HeadDiameter,
        KernelParameter::HeadDepth => FeatureParameter::HeadDepth,
        KernelParameter::EndOffset(side) => FeatureParameter::EndOffset { side: of_two(side) },
        KernelParameter::StartOffset => FeatureParameter::StartOffset,
        KernelParameter::Draft => FeatureParameter::Draft,
        KernelParameter::SecondDraft => FeatureParameter::SecondDraft,
        KernelParameter::ConicShape => FeatureParameter::ConicShape,
        KernelParameter::CurvatureShape => FeatureParameter::CurvatureShape,
        KernelParameter::HeadAngle => FeatureParameter::HeadAngle,
        KernelParameter::TipAngle => FeatureParameter::TipAngle,
        KernelParameter::ThreadDiameter => FeatureParameter::ThreadDiameter,
        KernelParameter::ThreadPitch => FeatureParameter::ThreadPitch,
        KernelParameter::ThreadDepth => FeatureParameter::ThreadDepth,
        KernelParameter::Engagement => FeatureParameter::Engagement,
        KernelParameter::Pitch => FeatureParameter::Pitch,
        KernelParameter::Height => FeatureParameter::Height,
        KernelParameter::Width => FeatureParameter::Width,
        KernelParameter::Revolutions => FeatureParameter::Revolutions,
        KernelParameter::Taper => FeatureParameter::Taper,
        KernelParameter::StartAngle => FeatureParameter::StartAngle,
        KernelParameter::Spacing(direction) => FeatureParameter::Spacing {
            direction: of_two(direction),
        },
        KernelParameter::Count(direction) => FeatureParameter::Count {
            direction: of_two(direction),
        },
        KernelParameter::Increment(direction) => FeatureParameter::Increment {
            direction: of_two(direction),
        },
        KernelParameter::UpToOffset(direction) => FeatureParameter::UpToOffset {
            direction: of_two(direction),
        },
        KernelParameter::ModifiedPlace(entry, direction) => FeatureParameter::ModifiedPlace {
            entry: wire_set(entry),
            direction: of_two(direction),
        },
        KernelParameter::Thickness => FeatureParameter::Thickness,
        KernelParameter::SecondThickness => FeatureParameter::SecondThickness,
        KernelParameter::Strength => FeatureParameter::Strength,
        KernelParameter::Vector(axis) => FeatureParameter::Vector {
            axis: wire_coordinate(axis),
        },
        KernelParameter::Factor => FeatureParameter::Factor,
        KernelParameter::Share => FeatureParameter::Share,
        KernelParameter::Degree => FeatureParameter::Degree,
        KernelParameter::ControlPoints => FeatureParameter::ControlPoints,
        KernelParameter::Tolerance => FeatureParameter::Tolerance,
        KernelParameter::MoveOffset(entry, axis) => FeatureParameter::MoveOffset {
            entry: wire_set(entry),
            axis: wire_coordinate(axis),
        },
        KernelParameter::MoveWeight(entry) => FeatureParameter::MoveWeight { entry: wire_set(entry) },
        KernelParameter::MoveRadius(entry) => FeatureParameter::MoveRadius { entry: wire_set(entry) },
    }
}

/// The kernel's form of a number of a feature's parameters from the wire.
pub fn kernel_parameter(parameter: FeatureParameter) -> KernelParameter {
    let set = |set: u32| usize::try_from(set).expect("a set index on the wire fits an index");
    let of_two = |which: OfTwo| match which {
        OfTwo::First => KernelOfTwo::First,
        OfTwo::Second => KernelOfTwo::Second,
    };
    match parameter {
        FeatureParameter::Extent => KernelParameter::Extent,
        FeatureParameter::First => KernelParameter::First,
        FeatureParameter::Second => KernelParameter::Second,
        FeatureParameter::Size { set: s } => KernelParameter::Size(set(s)),
        FeatureParameter::ChamferFirst { set: s } => KernelParameter::ChamferFirst(set(s)),
        FeatureParameter::ChamferSecond { set: s } => KernelParameter::ChamferSecond(set(s)),
        FeatureParameter::ChamferAngle { set: s } => KernelParameter::ChamferAngle(set(s)),
        FeatureParameter::ControlSize { set: s, control } => KernelParameter::ControlSize(set(s), set(control)),
        FeatureParameter::ControlRho { set: s, control } => KernelParameter::ControlRho(set(s), set(control)),
        FeatureParameter::ControlFraction { set: s, control } => KernelParameter::ControlFraction(set(s), set(control)),
        FeatureParameter::Distance => KernelParameter::Distance,
        FeatureParameter::Angle => KernelParameter::Angle,
        FeatureParameter::Twist => KernelParameter::Twist,
        FeatureParameter::HoleDiameter => KernelParameter::HoleDiameter,
        FeatureParameter::HoleDepth => KernelParameter::HoleDepth,
        FeatureParameter::HeadDiameter => KernelParameter::HeadDiameter,
        FeatureParameter::HeadDepth => KernelParameter::HeadDepth,
        FeatureParameter::EndOffset { side } => KernelParameter::EndOffset(of_two(side)),
        FeatureParameter::StartOffset => KernelParameter::StartOffset,
        FeatureParameter::Draft => KernelParameter::Draft,
        FeatureParameter::SecondDraft => KernelParameter::SecondDraft,
        FeatureParameter::ConicShape => KernelParameter::ConicShape,
        FeatureParameter::CurvatureShape => KernelParameter::CurvatureShape,
        FeatureParameter::HeadAngle => KernelParameter::HeadAngle,
        FeatureParameter::TipAngle => KernelParameter::TipAngle,
        FeatureParameter::ThreadDiameter => KernelParameter::ThreadDiameter,
        FeatureParameter::ThreadPitch => KernelParameter::ThreadPitch,
        FeatureParameter::ThreadDepth => KernelParameter::ThreadDepth,
        FeatureParameter::Engagement => KernelParameter::Engagement,
        FeatureParameter::Pitch => KernelParameter::Pitch,
        FeatureParameter::Height => KernelParameter::Height,
        FeatureParameter::Width => KernelParameter::Width,
        FeatureParameter::Revolutions => KernelParameter::Revolutions,
        FeatureParameter::Taper => KernelParameter::Taper,
        FeatureParameter::StartAngle => KernelParameter::StartAngle,
        FeatureParameter::Spacing { direction } => KernelParameter::Spacing(of_two(direction)),
        FeatureParameter::Count { direction } => KernelParameter::Count(of_two(direction)),
        FeatureParameter::Increment { direction } => KernelParameter::Increment(of_two(direction)),
        FeatureParameter::UpToOffset { direction } => KernelParameter::UpToOffset(of_two(direction)),
        FeatureParameter::ModifiedPlace { entry, direction } => {
            KernelParameter::ModifiedPlace(set(entry), of_two(direction))
        }
        FeatureParameter::Thickness => KernelParameter::Thickness,
        FeatureParameter::SecondThickness => KernelParameter::SecondThickness,
        FeatureParameter::Strength => KernelParameter::Strength,
        FeatureParameter::Vector { axis } => KernelParameter::Vector(kernel_coordinate(axis)),
        FeatureParameter::Factor => KernelParameter::Factor,
        FeatureParameter::Share => KernelParameter::Share,
        FeatureParameter::Degree => KernelParameter::Degree,
        FeatureParameter::ControlPoints => KernelParameter::ControlPoints,
        FeatureParameter::Tolerance => KernelParameter::Tolerance,
        FeatureParameter::MoveOffset { entry, axis } => {
            KernelParameter::MoveOffset(set(entry), kernel_coordinate(axis))
        }
        FeatureParameter::MoveWeight { entry } => KernelParameter::MoveWeight(set(entry)),
        FeatureParameter::MoveRadius { entry } => KernelParameter::MoveRadius(set(entry)),
    }
}

/// The wire form of a number of a seed that can vary.
fn wire_number(number: &KernelNumber, names: &mut NameTable) -> VariedNumber {
    match number {
        KernelNumber::Parameter(parameter) => VariedNumber::Parameter {
            parameter: wire_parameter(*parameter),
        },
        KernelNumber::Dimension(dimension) => VariedNumber::Dimension {
            dimension: names.id(dimension),
        },
    }
}

/// The kernel's form of a number of a seed that can vary, from the wire.
///
/// # Errors
/// [`Refusal::BadRequest`] for a number the session never gave.
fn kernel_number(number: &VariedNumber, names: &NameTable) -> Result<KernelNumber, Refusal> {
    Ok(match number {
        VariedNumber::Parameter { parameter } => KernelNumber::Parameter(kernel_parameter(*parameter)),
        VariedNumber::Dimension { dimension } => KernelNumber::Dimension(known(*dimension, names)?),
    })
}

/// The wire form of the instances to vary of a pattern.
fn vary_view(vary: &KernelVary, names: &mut NameTable) -> Vary {
    Vary {
        variations: vary
            .variations
            .iter()
            .map(|v| Variation {
                feature: names.id(&v.feature),
                number: wire_number(&v.number, names),
                first: v.increments.0,
                second: v.increments.1,
            })
            .collect(),
        modified: vary
            .modified
            .iter()
            .map(|m| ModifiedInstance {
                index: InstanceIndex {
                    first: m.index.0,
                    second: m.index.1,
                },
                first: m.place.0,
                second: m.place.1,
                values: m
                    .values
                    .iter()
                    .map(|(feature, number, value)| ParameterValue {
                        feature: names.id(feature),
                        number: wire_number(number, names),
                        value: *value,
                    })
                    .collect(),
            })
            .collect(),
    }
}

/// The kernel's form of the instances to vary from the wire; the features by their names.
///
/// # Errors
/// [`Refusal::BadRequest`] for a number the session never gave.
fn kernel_vary(vary: &Vary, names: &NameTable) -> Result<KernelVary, Refusal> {
    Ok(KernelVary {
        variations: vary
            .variations
            .iter()
            .map(|v| {
                Ok(KernelVariation {
                    feature: known(v.feature, names)?,
                    number: kernel_number(&v.number, names)?,
                    increments: (v.first, v.second),
                })
            })
            .collect::<Result<_, Refusal>>()?,
        modified: vary
            .modified
            .iter()
            .map(|m| {
                Ok(KernelModified {
                    index: (m.index.first, m.index.second),
                    place: (m.first, m.second),
                    values: m
                        .values
                        .iter()
                        .map(|v| Ok((known(v.feature, names)?, kernel_number(&v.number, names)?, v.value)))
                        .collect::<Result<_, Refusal>>()?,
                })
            })
            .collect::<Result<_, Refusal>>()?,
    })
}

fn parameter_view(location: &ParameterLocation) -> ParameterView {
    let parameter = wire_parameter(location.parameter);
    let geometry = match location.geometry {
        ParameterGeometry::Direction { frame } => ParameterGeometryView::Direction {
            frame: frame_view(&frame),
        },
        ParameterGeometry::Linear { frame, rate } => ParameterGeometryView::Linear {
            frame: frame_view(&frame),
            rate,
        },
        ParameterGeometry::Angular { frame, radius, rate } => ParameterGeometryView::Angular {
            frame: frame_view(&frame),
            radius,
            rate,
        },
    };
    ParameterView { parameter, geometry }
}

/// The input of `features[at]` (the empty state for the first), the state its references are made in. Computed when
/// a reference asks for it, on a clone of the part if the part has not computed it, e.g. behind the rollback marker.
pub struct Input<'a> {
    part: &'a Part,
    at: usize,
    state: Option<State>,
}

impl<'a> Input<'a> {
    /// The input of `part.features()[at]`, or of a feature inserted at `at`.
    pub fn new(part: &'a Part, at: usize) -> Input<'a> {
        Input { part, at, state: None }
    }

    /// The state.
    ///
    /// # Errors
    /// [`Refusal::WrongState`] with `InputComputed` if a feature before fails, so that the input does not exist.
    ///
    /// # Cost
    /// The first time a clone of the state (O(bodies + sketches)) and, if it is not computed, the regeneration of the
    /// features before.
    pub fn state(&mut self) -> Result<&State, Refusal> {
        if self.state.is_none() {
            let state = match self.part.state_before(self.at) {
                Some(state) => state.clone(),
                None => {
                    let mut clone = self.part.clone();
                    clone.set_rollback(self.at);
                    if let Some(from) = clone.first_uncomputed() {
                        clone
                            .regenerate(from)
                            .map_err(|_| Refusal::WrongState("InputComputed"))?;
                    }
                    clone
                        .state_before(self.at)
                        .expect("every feature before the marker is computed after a successful regeneration")
                        .clone()
                }
            };
            self.state = Some(state);
        }
        Ok(self.state.as_ref().expect("set above"))
    }

    /// Why an object the input does not carry cannot be referred to, by the features its name is made of
    /// ([`Name::features`]): [`Refusal::NotInInput`] if one of them does not lie before the input (the feature itself,
    /// a later one, or one the part does not have yet, e.g. a feature being inserted), so that the object comes into
    /// being only there; [`Refusal::Lost`] if all lie before it, so that the object existed there once and no longer
    /// does (e.g. an entity deleted from its sketch, a face removed by a feature in between).
    ///
    /// # Cost
    /// O(nodes of the name + features of the part).
    pub fn missing(&self, name: pm_naming::Name) -> Refusal {
        let before = |feature: &pm_naming::Name| self.part.position(feature).is_some_and(|at| at < self.at);
        if name.features().iter().all(before) {
            Refusal::Lost(name)
        } else {
            Refusal::NotInInput(name)
        }
    }
}

/// The feature at `at` with the sketch the sketcher edits ([`Feature::edited_sketch`]): a sketch feature, or a
/// Transform Sketch that makes a copy.
///
/// # Preconditions
/// `at` < the number of features.
///
/// # Errors
/// [`Refusal::BadRequest`] if the feature there edits no sketch.
pub fn sketch_feature(part: &Part, at: usize) -> Result<&Feature, Refusal> {
    let feature = &part.features()[at];
    match feature.edited_sketch() {
        Some(_) => Ok(feature),
        None => Err(Refusal::BadRequest(format!(
            "{} edits no sketch",
            feature.name().to_text()
        ))),
    }
}

/// Applies an edit to the part; the caller regenerates it.
///
/// A construction feature the edit makes consumed ([`Part::consumers`]) is hidden, e.g. the sketch of a new
/// extrusion or the plane a new sketch lies on, and one the edit leaves unconsumed is shown again, e.g. the sketch of
/// a deleted extrusion. As systems on the market do, the input of a feature disappears into it. A sketch or
/// plane consumed before and after the edit keeps whether it is hidden, which the user may have changed to go on
/// working with it.
///
/// # Errors
/// [`Refusal::BadRequest`] for a feature that does not exist, a feature to hide that shows nothing of its own
/// ([`Feature::is_hideable`]) or a position outside the list, and those of [`build_feature`] and [`Input::state`];
/// [`Refusal::Reorder`] for a feature that cannot move there.
///
/// # Cost
/// The input of the changed feature if its parameters have references (see [`Input::state`]) plus O(features) and
/// twice the consumers ([`Part::consumers`]).
pub fn apply_edit(part: &mut Part, edit: &FeatureEdit, names: &NameTable) -> Result<(), Refusal> {
    let consumed_before = consumed(part);
    apply_change(part, edit, names)?;
    follow_consumption(part, &consumed_before);
    Ok(())
}

/// The names of the construction features of `part` that a feature consumes ([`Part::consumers`]), sorted.
///
/// # Cost
/// The consumers, a clone of a name per consumed feature and the sort.
fn consumed(part: &Part) -> Vec<Name> {
    let mut names: Vec<Name> = part
        .consumers()
        .iter()
        .zip(part.features())
        .filter(|(consumer, _)| consumer.is_some())
        .map(|(_, feature)| feature.name().clone())
        .collect();
    names.sort();
    names
}

/// Hides every construction feature of `part` a feature consumes that was not consumed before (`before`, the names
/// [`consumed`] gave then), and shows every one that was consumed before and is not any more; see [`apply_edit`].
///
/// # Cost
/// [`consumed`] and a binary search in both lists per feature.
fn follow_consumption(part: &mut Part, before: &[Name]) {
    let after = consumed(part);
    let changes: Vec<(usize, bool)> = part
        .features()
        .iter()
        .enumerate()
        .filter_map(|(at, feature)| {
            let name = feature.name();
            match (before.binary_search(name).is_ok(), after.binary_search(name).is_ok()) {
                (false, true) => Some((at, true)),
                (true, false) => Some((at, false)),
                (true, true) | (false, false) => None,
            }
        })
        .collect();
    for (at, hidden) in changes {
        part.hide(at, hidden);
    }
}

/// The features whose own construction geometry the views of an edit show whether the
/// part hides it or not: the feature the edit inserts or replaces, which is what the user is editing, and the
/// construction features it consumes ([`Feature::consumes`]). For an inserted feature what it consumes in
/// `edited`, the part with the edit applied; for a replaced one also what it consumed in `part`, the part before the
/// edit, so that a sketch stays in the set while the user takes its regions out of the feature. Empty for the other
/// edits.
///
/// # Cost
/// The consumed names of one or two features.
pub(crate) fn shown_in_edit(part: &Part, edited: &Part, edit: &FeatureEdit, names: &NameTable) -> Vec<Name> {
    let mut shown = edited_at(edited, edit, names).map_or_else(Vec::new, |at| {
        let feature = &edited.features()[at];
        let mut shown = vec![feature.name().clone()];
        shown.extend(feature.consumes());
        shown
    });
    if let FeatureEdit::Replace { feature, .. } = edit
        && let Ok(at) = feature_at(part, *feature, names)
    {
        shown.extend(part.features()[at].consumes());
    }
    shown
}

/// The change of [`apply_edit`] itself, before the consumed inputs follow it.
///
/// # Errors
/// Those of [`apply_edit`].
fn apply_change(part: &mut Part, edit: &FeatureEdit, names: &NameTable) -> Result<(), Refusal> {
    match edit {
        FeatureEdit::Insert { spec, expressions } => {
            let kind = kind_of(spec);
            let name = part.new_feature_name(kind);
            let feature = build_feature(spec, name, None, &mut Input::new(part, part.rollback()), names)?;
            let feature = crate::variables::with_expressions(feature, expressions, part.variable_values())?;
            part.insert(feature);
        }
        FeatureEdit::Replace {
            feature,
            spec,
            expressions,
        } => {
            let at = feature_at(part, *feature, names)?;
            let old = &part.features()[at];
            if kind_of(spec) != old.kind() {
                return Err(Refusal::BadRequest(format!(
                    "the parameters of {} are of another kind",
                    old.name().to_text()
                )));
            }
            let old = old.clone();
            let new = build_feature(spec, old.name().clone(), Some(&old), &mut Input::new(part, at), names)?;
            let mut new = crate::variables::with_expressions(new, expressions, part.variable_values())?;
            new.adopt_settings(&old);
            part.replace(at, new);
        }
        FeatureEdit::Remove { feature } => {
            let at = feature_at(part, *feature, names)?;
            part.remove(at);
        }
        FeatureEdit::Move { feature, to } => {
            let at = feature_at(part, *feature, names)?;
            let to = *to as usize;
            if to >= part.features().len() {
                return Err(Refusal::BadRequest(format!("position {to} lies outside the list")));
            }
            part.move_feature(at, to).map_err(Refusal::Reorder)?;
        }
        FeatureEdit::Suppress { feature, suppressed } => {
            let at = feature_at(part, *feature, names)?;
            part.suppress(at, *suppressed);
        }
        FeatureEdit::Hide { feature, hidden } => {
            let at = feature_at(part, *feature, names)?;
            let target = &part.features()[at];
            if !target.is_hideable() {
                return Err(Refusal::BadRequest(format!(
                    "{} shows nothing of its own to hide",
                    target.name().to_text()
                )));
            }
            part.hide(at, *hidden);
        }
        FeatureEdit::SetAppearance { target, look } => {
            crate::appearance::set_appearance(part, target, look.as_ref(), names)?;
        }
        FeatureEdit::ResetAppearance => part.replace_appearance(pm_features::Appearance::default()),
        FeatureEdit::SetRollback { position } => {
            let position = *position as usize;
            if position > part.features().len() {
                return Err(Refusal::BadRequest(format!(
                    "the marker {position} lies outside the list"
                )));
            }
            part.set_rollback(position);
        }
        FeatureEdit::SetVariables { variables, renames } => {
            crate::variables::set_variables(part, variables, renames)?;
        }
    }
    Ok(())
}
