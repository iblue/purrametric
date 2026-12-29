//! The form of a feature: the one place where a feature of the kernel becomes a [`FeatureSpec`] and back.
//!
//! The wire and the file describe a feature by the same type and differ in how they name an object. Whoever converts says
//! so by [`WriteObjects`] and [`ReadObjects`]: the session names objects by the numbers it gave the UI, the file by
//! indices into its table of names.

use pm_features::{
    AngleFrom as KernelAngleFrom, AngularSpacing as KernelSpacing, AxisChoice as KernelAxisChoice,
    BaseAxis as KernelBaseAxis, BasePlane as KernelPlane, BooleanFeature, BooleanSpec,
    ChamferCorner as KernelChamferCorner, ChamferFeature, ChamferMeasure as KernelChamferMeasure,
    ChamferSet as KernelChamferSet, CircularDirection as KernelCircular, CircularSecond as KernelSecond,
    ControlMove as KernelControlMove, ControlPlace as KernelControlPlace, Coordinate as KernelCoordinate,
    CutWithSurfaceFeature, DeleteBodyFeature, DeleteFaceFeature, DeleteFaceOption as KernelDeleteFaceOption,
    Draft as KernelDraft, DraftFeature, EditCurveFeature, EncloseFeature, EndCondition as KernelEnd, EndObject,
    ExtendEnd as KernelExtendEnd, ExtendShape as KernelExtendShape, ExtendSurfaceFeature,
    ExtrudeExtent as KernelExtent, ExtrudeFeature, ExtrudeStart as KernelStart, FaceMotion as KernelFaceMotion,
    FaceScope, Fairing as KernelFairing, Feature, FeatureParameter as KernelParameter, FilletControl,
    FilletCrossSection, FilletFeature, FilletSet, FreeformCondition, FreeformEntry, FreeformFeature,
    FreeformFrame as KernelFreeformFrame, FreeformLayer, FreeformMotion as KernelFreeformMotion, FreeformParameters,
    FreeformStroke, FreeformTarget, FreeformTransform, HelixFeature, HelixSize as KernelHelixSize,
    HoleEnd as KernelHoleEnd, HoleFeature, HoleHead as KernelHoleHead, HoleShape as KernelHoleShape,
    HoleStart as KernelHoleStart, HollowFeature, HollowSide as KernelHollowSide, KnitFeature,
    KnitResult as KernelKnitResult, LinearDirection as KernelLinear, LipFeature, LipKind as KernelLipKind,
    LoftConnection, LoftFeature, LoftPoints, MeowBoundary, MeowNurbsFeature, MirrorFeature,
    ModifiedInstance as KernelModified, Motion as KernelMotion, MotionAxes as KernelMotionAxes,
    MotionSpace as KernelMotionSpace, MoveFaceFeature, MoveFrame as KernelMoveFrame, MutualTrimFeature,
    OfTwo as KernelOfTwo, OffsetSurfaceFeature, Overflow as KernelOverflow, PatternFeature, PatternLayout,
    PiecePick as KernelPiecePick, PipeCutFeature, PlanarSurfaceFeature, PlaneChoice as KernelChoice,
    PlaneDefinition as KernelDefinition, PlaneFeature, PlaneMiddle as KernelMiddle, PointChoice as KernelPoint,
    PointDefinition as KernelPointDefinition, PointFeature, ProfilePoint, ProfileResult as KernelResult,
    ProjectCurveFeature, ProjectionSense as KernelSense, RevolveExtent as KernelRevolveExtent, RevolveFeature,
    RibFeature, Seed as KernelSeed, SizeKind, SketchMotion as KernelSketchMotion, SketchPlacement,
    SketchResult as KernelSketchResult, SplitAlong, SplitLineFeature, SurfaceLine as KernelSurfaceLine, SweepFeature,
    SweepOrientation as KernelSweepOrientation, ThickenFeature, ThickenSide as KernelThickenSide, ThinWall,
    Thread as KernelThread, ThreadDesignation as KernelThreadDesignation, ThreadExtent as KernelThreadExtent,
    ThreadStandard as KernelThreadStandard, ToolOperation as KernelOperation, TransformFeature,
    TransformPlacement as KernelTransformPlacement, TransformSketchFeature, Transition as KernelTransition,
    TrimKeep as KernelTrimKeep, TrimSurfaceFeature, TrimTool as KernelTrimTool, UnknitFeature, UpTo as KernelUpTo,
    UpToGiven as KernelUpToGiven, Variation as KernelVariation, VariedNumber as KernelNumber, Vary as KernelVary,
};
use pm_geometric_algorithms::{
    EditLayer, Evening, NetSpace, Rebuild as KernelRebuild, RebuildMethod as KernelRebuildMethod,
};
use pm_geometry::{Frame, ParameterAxis};
use pm_naming::{EntityKind, Name, Reference};
use pm_numerics::Vec3;
use pm_operations::{FreeformSpace, GuideInfluence as KernelInfluence, Propagation, TargetPart};
use pm_protocol::assembly::ComponentPatternLayout;
use pm_protocol::feature::{
    AngleFrom, AngularSpacing, AxisChoice, BaseAxis, BasePlane, BooleanOperation, ChamferCorner,
    ChamferMeasure as WireChamferMeasure, ChamferSet as WireChamferSet, CircularDirection, CircularSecond, ControlMove,
    ControlPlace as WireControlPlace, Coordinate, CurveRebuild, DeleteFaceOption, Draft, EndCondition, ExtendEnd,
    ExtendShape, ExtrudeExtent, ExtrudeStart, FaceMotion, Fairing, FeatureParameter, FeatureSpec,
    FilletControl as WireFilletControl, FilletCrossSection as WireCrossSection, FilletSet as WireFilletSet,
    FilletSizeKind, FilletTransition, FreeformEdgeSpec, FreeformEntrySpec, FreeformEvening, FreeformFrame,
    FreeformLayerSpec, FreeformMotion, FreeformSpans, FreeformStrokeSpec, FreeformTargetPart, FreeformTargetSpec,
    GuideInfluence, HelixSize, HoleEnd, HoleHead, HoleShape, HoleStart, HollowSide, InstanceIndex, KnitResult,
    LinearDirection, LipKind, LoftConnectionSpec, MeowPieceSpec, ModifiedInstance, Motion, MotionAxes, MotionSpace,
    MoveFrame, OfTwo, Overflow, ParameterValue, PiecePick, PlaneChoice, PlaneDefinition, PlaneMiddle, PointChoice,
    PointDefinition, ProfilePointSpec, ProfileResult, ProjectionRebuild, ProjectionSense, PropagatesOver,
    RebuildMethod, RevolveExtent, Seed, SketchMotion, SketchResult, SubdFaces as WireSubdFaces, SurfaceLine,
    SurfaceOrigin, SurfaceParameter, SweepOrientation, ThickenSide, ThinWallSpec, Thread, ThreadDesignation,
    ThreadExtent, ThreadStandard, ToolOperation, TransformPlacement, TrimKeep, TrimTool, UpTo, UpToGiven, Variation,
    VariedNumber, Vary,
};
use pm_sketch::SurfacePlace;
use pm_subd::SubdFaces;

use crate::errors::Refusal;
use crate::evaluate::{kernel_level, level_view};
use crate::features::space_view;

/// How a form names the objects of a feature, for writing it.
pub(crate) trait WriteObjects {
    /// What stands for a reference to an object of the model.
    type Reference;
    /// What stands for a name alone: of a seed feature, of a dimension.
    type Name;

    /// What stands for `reference`.
    fn reference(&mut self, reference: &Reference) -> Self::Reference;

    /// What stands for `name`.
    fn name(&mut self, name: &Name) -> Self::Name;
}

/// How a form names the objects of a feature, for reading it.
pub(crate) trait ReadObjects {
    /// What stands for a reference to an object of the model.
    type Reference: std::fmt::Debug;
    /// What stands for a name alone: of a seed feature, of a dimension.
    type Name;

    /// The reference `form` stands for.
    ///
    /// # Errors
    /// A refusal where it stands for none.
    fn reference(&mut self, form: &Self::Reference) -> Result<Reference, Refusal>;

    /// The reference `form` stands for to a piece that a feature makes on its way and picks from, which no state holds.
    ///
    /// # Errors
    /// A refusal where it stands for no name.
    fn piece(&mut self, form: &Self::Reference) -> Result<Reference, Refusal>;

    /// The name `form` stands for.
    ///
    /// # Errors
    /// A refusal where it stands for none.
    fn name(&mut self, form: &Self::Name) -> Result<Name, Refusal>;

    /// The vertex a place inside `edge` is measured from where the form names none.
    ///
    /// # Errors
    /// Those of [`ReadObjects::reference`].
    fn first_vertex(&mut self, edge: &Self::Reference) -> Result<Option<Reference>, Refusal>;

    /// The Faces of a sketch on them, and the place of its origin.
    ///
    /// # Errors
    /// A refusal for no Faces or an origin at no place of them; those of [`ReadObjects::reference`].
    fn placed_faces(
        &mut self,
        faces: &[Self::Reference],
        origin: &SurfaceOrigin,
    ) -> Result<(Vec<Reference>, SurfacePlace), Refusal>;
}

/// What a construction plane, point or curve lacks without the object it is built on.
const CONSTRUCTION_REFERENCE: &str = "a construction object needs its line or curve";

/// The kernel's base plane.
pub(crate) fn kernel_plane(plane: BasePlane) -> KernelPlane {
    match plane {
        BasePlane::Top => KernelPlane::Top,
        BasePlane::Front => KernelPlane::Front,
        BasePlane::Right => KernelPlane::Right,
    }
}

/// The form of a base plane.
pub(crate) fn wire_plane(plane: KernelPlane) -> BasePlane {
    match plane {
        KernelPlane::Top => BasePlane::Top,
        KernelPlane::Front => BasePlane::Front,
        KernelPlane::Right => BasePlane::Right,
    }
}

/// The form of the measure of a chamfer.
pub(crate) fn wire_measure(measure: KernelChamferMeasure) -> WireChamferMeasure {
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
pub(crate) fn kernel_measure(measure: WireChamferMeasure) -> KernelChamferMeasure {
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
pub(crate) fn kernel_overflow(overflow: Overflow) -> KernelOverflow {
    match overflow {
        Overflow::ByConvexity => KernelOverflow::ByConvexity,
        Overflow::KeepEdge => KernelOverflow::KeepEdge,
        Overflow::KeepEdgeOrFallback => KernelOverflow::KeepEdgeOrFallback,
        Overflow::KeepSurface => KernelOverflow::KeepSurface,
    }
}

/// The body the tangential edges of a feature are read from, for the protocol; a feature without propagation
/// names the default.
pub(crate) fn wire_propagates_over(propagation: Propagation) -> PropagatesOver {
    match propagation {
        Propagation::BodyAsGiven => PropagatesOver::BodyAsGiven,
        Propagation::None | Propagation::BodyAsRounded => PropagatesOver::BodyAsRounded,
    }
}

/// The propagation of a feature from its flag and the body its tangential edges are read from.
pub(crate) fn kernel_propagation(propagate: bool, over: PropagatesOver) -> Propagation {
    match (propagate, over) {
        (false, _) => Propagation::None,
        (true, PropagatesOver::BodyAsGiven) => Propagation::BodyAsGiven,
        (true, PropagatesOver::BodyAsRounded) => Propagation::BodyAsRounded,
    }
}

/// The form of what a chamfer builds where three of its chamfers close a corner.
pub(crate) fn wire_chamfer_corner(corner: KernelChamferCorner) -> ChamferCorner {
    match corner {
        KernelChamferCorner::Face => ChamferCorner::Face,
        KernelChamferCorner::Mitre => ChamferCorner::Mitre,
    }
}

/// The kernel's choice of what a chamfer builds where three of its chamfers close a corner.
pub(crate) fn kernel_chamfer_corner(corner: ChamferCorner) -> KernelChamferCorner {
    match corner {
        ChamferCorner::Face => KernelChamferCorner::Face,
        ChamferCorner::Mitre => KernelChamferCorner::Mitre,
    }
}

/// The form of what a fill is faired by.
pub(crate) fn wire_fairing(fairing: KernelFairing) -> Fairing {
    match fairing {
        KernelFairing::MeowNurbs => Fairing::MeowNurbs,
        KernelFairing::ThinPlate => Fairing::ThinPlate,
    }
}

/// The kernel's fairing of a fill.
pub(crate) fn kernel_fairing(fairing: Fairing) -> KernelFairing {
    match fairing {
        Fairing::MeowNurbs => KernelFairing::MeowNurbs,
        Fairing::ThinPlate => KernelFairing::ThinPlate,
    }
}

/// The form of what a fillet does where a round overflows a sharp edge.
pub(crate) fn wire_overflow(overflow: KernelOverflow) -> Overflow {
    match overflow {
        KernelOverflow::ByConvexity => Overflow::ByConvexity,
        KernelOverflow::KeepEdge => Overflow::KeepEdge,
        KernelOverflow::KeepEdgeOrFallback => Overflow::KeepEdgeOrFallback,
        KernelOverflow::KeepSurface => Overflow::KeepSurface,
    }
}

/// The kernel's cross section of the rounds of a fillet.
pub(crate) fn kernel_cross_section(section: WireCrossSection) -> FilletCrossSection {
    match section {
        WireCrossSection::Circular => FilletCrossSection::Circular,
        WireCrossSection::Conic { rho } => FilletCrossSection::Conic { rho },
        WireCrossSection::Curvature { shape, g3 } => FilletCrossSection::Curvature { shape, g3 },
    }
}

/// The form of the cross section of the rounds of a fillet.
pub(crate) fn wire_cross_section(section: FilletCrossSection) -> WireCrossSection {
    match section {
        FilletCrossSection::Circular => WireCrossSection::Circular,
        FilletCrossSection::Conic { rho } => WireCrossSection::Conic { rho },
        FilletCrossSection::Curvature { shape, g3 } => WireCrossSection::Curvature { shape, g3 },
    }
}

/// The kernel's form of what the size of the sets of a fillet measures.
pub(crate) fn kernel_size_kind(kind: FilletSizeKind) -> SizeKind {
    match kind {
        FilletSizeKind::Radius => SizeKind::Radius,
        FilletSizeKind::ChordWidth => SizeKind::ChordWidth,
    }
}

/// The form of what the size of the sets of a fillet measures.
pub(crate) fn wire_size_kind(kind: SizeKind) -> FilletSizeKind {
    match kind {
        SizeKind::Radius => FilletSizeKind::Radius,
        SizeKind::ChordWidth => FilletSizeKind::ChordWidth,
    }
}

/// The kernel's form of the transition of the courses of a fillet.
pub(crate) fn kernel_transition(transition: FilletTransition) -> KernelTransition {
    match transition {
        FilletTransition::Straight => KernelTransition::Straight,
        FilletTransition::Smooth => KernelTransition::Smooth,
    }
}

/// The form of the transition of the courses of a fillet.
pub(crate) fn wire_transition(transition: KernelTransition) -> FilletTransition {
    match transition {
        KernelTransition::Straight => FilletTransition::Straight,
        KernelTransition::Smooth => FilletTransition::Smooth,
    }
}

/// The form of the draft of a side of an extrusion.
pub(crate) fn draft_view(draft: KernelDraft) -> Draft {
    Draft {
        angle: draft.angle,
        outward: draft.outward,
    }
}

/// The draft of a side of an extrusion in the kernel.
pub(crate) fn kernel_draft(draft: Draft) -> KernelDraft {
    KernelDraft {
        angle: draft.angle,
        outward: draft.outward,
    }
}

/// The parameters of a feature as the UI sets them.
pub(crate) fn feature_spec<O: WriteObjects>(feature: &Feature, to: &mut O) -> FeatureSpec<O::Reference, O::Name> {
    match feature {
        Feature::Sketch(f) => match f.placement() {
            SketchPlacement::Plane { choice, flip } => FeatureSpec::Sketch {
                placement: choice_view(choice, to),
                flip: *flip,
            },
            SketchPlacement::Space => FeatureSpec::SpatialSketch,
            SketchPlacement::Faces { faces, origin } => FeatureSpec::SurfaceSketch {
                faces: faces.iter().map(|r| to.reference(r)).collect(),
                origin: surface_origin_view(origin),
            },
        },
        Feature::TransformSketch(f) => FeatureSpec::TransformSketch {
            source: to.reference(f.source()),
            result: match f.result() {
                KernelSketchResult::Move => SketchResult::Move,
                KernelSketchResult::Copy(_) => SketchResult::Copy,
                KernelSketchResult::Link => SketchResult::Link,
            },
            placement: match f.placement() {
                KernelTransformPlacement::Source => TransformPlacement::Source,
                KernelTransformPlacement::Plane { choice, flip } => TransformPlacement::Plane {
                    placement: choice_view(choice, to),
                    flip: *flip,
                },
                KernelTransformPlacement::Faces { faces, origin } => TransformPlacement::Faces {
                    faces: faces.iter().map(|r| to.reference(r)).collect(),
                    origin: surface_origin_view(origin),
                },
                KernelTransformPlacement::Space => TransformPlacement::Space,
            },
            origin: f.origin().map(|p| point_view(p, to)),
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
            profile: f.profile().iter().map(|r| to.reference(r)).collect(),
            extent: match f.extent() {
                KernelExtent::OneSide(end) => ExtrudeExtent::OneSide { end: end_view(end, to) },
                KernelExtent::TwoSides { first, second } => ExtrudeExtent::TwoSides {
                    first: end_view(first, to),
                    second: end_view(second, to),
                },
                KernelExtent::Symmetric(length) => ExtrudeExtent::Symmetric { length: *length },
            },
            flip: f.flip(),
            result: result_view(f.result(), to),
            start: match f.start() {
                KernelStart::Sketch => ExtrudeStart::Sketch,
                KernelStart::Offset(distance) => ExtrudeStart::Offset { distance },
            },
            draft: f.draft().map(draft_view),
            second_draft: f.second_draft().map(draft_view),
            direction: f.direction().map(|d| axis_view(d, to)),
        },
        Feature::Revolve(f) => FeatureSpec::Revolve {
            profile: f.profile().iter().map(|r| to.reference(r)).collect(),
            axis: Some(to.reference(f.axis())),
            extent: match *f.extent() {
                KernelRevolveExtent::OneSide(angle) => RevolveExtent::OneSide { angle },
                KernelRevolveExtent::TwoSides { first, second } => RevolveExtent::TwoSides { first, second },
                KernelRevolveExtent::Symmetric(angle) => RevolveExtent::Symmetric { angle },
            },
            flip: f.flip(),
            result: result_view(f.result(), to),
        },
        Feature::Sweep(f) => FeatureSpec::Sweep {
            profile: f.profile().iter().map(|r| to.reference(r)).collect(),
            path: f.path().iter().map(|r| to.reference(r)).collect(),
            twist: f.twist(),
            result: result_view(f.result(), to),
            direction: f.direction().map(|d| axis_view(d, to)),
            orientation: match f.orientation() {
                KernelSweepOrientation::FollowsPath => SweepOrientation::FollowsPath,
                KernelSweepOrientation::Kept => SweepOrientation::Kept,
            },
        },
        Feature::Loft(f) => FeatureSpec::Loft {
            profile: f.profile().iter().map(|r| to.reference(r)).collect(),
            start: f.start().map(|r| to.reference(r)),
            connections: f
                .connections()
                .iter()
                .map(|c| LoftConnectionSpec {
                    points: c
                        .points
                        .iter()
                        .map(|p| ProfilePointSpec {
                            entity: to.reference(&p.entity),
                            at: p.at,
                        })
                        .collect(),
                })
                .collect(),
            guides: f.guides().iter().map(|r| to.reference(r)).collect(),
            radial: f.radial_alignment(),
            influence: match f.influence() {
                KernelInfluence::ToNextSharp => GuideInfluence::ToNextSharp,
                KernelInfluence::ToNextGuide => GuideInfluence::ToNextGuide,
            },
            first_point: f.points().first.as_ref().map(|p| point_view(p, to)),
            last_point: f.points().last.as_ref().map(|p| point_view(p, to)),
            result: result_view(f.result(), to),
        },
        Feature::Boolean(f) => {
            let mut ids = |refs: &[Reference]| refs.iter().map(|r| to.reference(r)).collect();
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
                    targets: s.targets.iter().map(|r| to.reference(r)).collect(),
                    size: s.size,
                    controls: s
                        .controls
                        .iter()
                        .map(|c| WireFilletControl {
                            place: match &c.place {
                                KernelControlPlace::Vertex(v) => WireControlPlace::Vertex {
                                    vertex: to.reference(v),
                                },
                                KernelControlPlace::Along { edge, from, fraction } => WireControlPlace::Along {
                                    edge: to.reference(edge),
                                    from: from.as_ref().map(|r| to.reference(r)),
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
                    targets: s.targets.iter().map(|r| to.reference(r)).collect(),
                    measure: wire_measure(s.measure),
                })
                .collect(),
            propagate: f.propagate(),
            propagates_over: wire_propagates_over(f.propagation()),
            corner: wire_chamfer_corner(f.corner()),
        },
        Feature::Plane(f) => FeatureSpec::Plane {
            definition: definition_view(f.definition(), to),
            flip: f.flip(),
        },
        Feature::Point(f) => FeatureSpec::Point {
            definition: match f.definition() {
                KernelPointDefinition::OnCurve { curve, share } => PointDefinition::OnCurve {
                    curve: Some(to.reference(curve)),
                    share: *share,
                },
            },
        },
        Feature::Helix(f) => FeatureSpec::Helix {
            circle: Some(to.reference(f.circle())),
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
            source: f.source().iter().map(|r| to.reference(r)).collect(),
            along: f.along().map(|choice| choice_view(choice, to)),
            faces: match f.faces() {
                FaceScope::Every => None,
                FaceScope::Chosen(faces) => Some(faces.iter().map(|r| to.reference(r)).collect()),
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
            inputs: f.inputs().iter().map(|r| to.reference(r)).collect(),
            rebuild: rebuild_view(f.rebuild()),
            moves: f.moves().iter().map(|m| move_view(m, to)).collect(),
            flatten_onto: f.flatten_onto().map(|choice| choice_view(choice, to)),
        },
        Feature::Mirror(f) => FeatureSpec::Mirror {
            plane: choice_view(f.plane(), to),
            seed: seed_view(f.seed(), to),
            propagate: f.propagate(),
        },
        Feature::Pattern(f) => pattern_view(f, to),
        Feature::DeleteFace(f) => FeatureSpec::DeleteFace {
            faces: f.faces().iter().map(|r| to.reference(r)).collect(),
            option: match f.option() {
                KernelDeleteFaceOption::Delete => DeleteFaceOption::Delete,
                KernelDeleteFaceOption::Patch => DeleteFaceOption::Patch,
            },
        },
        Feature::DeleteBody(f) => FeatureSpec::DeleteBody {
            bodies: f.bodies().iter().map(|r| to.reference(r)).collect(),
        },
        Feature::SplitLine(f) => match f.along() {
            SplitAlong::Sketch(sketch) => FeatureSpec::SplitLine {
                sketch: Some(to.reference(sketch)),
                line: None,
            },
            SplitAlong::SurfaceLine(line) => FeatureSpec::SplitLine {
                sketch: None,
                line: Some(SurfaceLine {
                    face: Some(to.reference(&line.face)),
                    held: match line.held {
                        ParameterAxis::U => SurfaceParameter::U,
                        ParameterAxis::V => SurfaceParameter::V,
                    },
                    share: line.share,
                }),
            },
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
            targets: f.targets().iter().map(|r| to.reference(r)).collect(),
            tool: trim_tool_view(f.tool(), to),
            keep: trim_keep_view(f.keep()),
        },
        Feature::CutWithSurface(f) => FeatureSpec::CutWithSurface {
            targets: f.targets().iter().map(|r| to.reference(r)).collect(),
            tool: trim_tool_view(f.tool(), to),
            keep: trim_keep_view(f.keep()),
        },
        Feature::ExtendSurface(f) => FeatureSpec::ExtendSurface {
            edges: f.edges().iter().map(|r| to.reference(r)).collect(),
            shape: match f.shape() {
                KernelExtendShape::SameSurface => ExtendShape::SameSurface,
                KernelExtendShape::Linear => ExtendShape::Linear,
                KernelExtendShape::Soft => ExtendShape::Soft,
            },
            end: match f.end() {
                KernelExtendEnd::Distance(distance) => ExtendEnd::Distance { distance: *distance },
                KernelExtendEnd::UpToSurface(plane) => ExtendEnd::UpToSurface {
                    plane: choice_view(plane, to),
                },
            },
        },
        Feature::OffsetSurface(f) => FeatureSpec::OffsetSurface {
            faces: f.faces().iter().map(|r| to.reference(r)).collect(),
            distance: f.distance(),
            flip: f.flip(),
        },
        Feature::PlanarSurface(f) => FeatureSpec::PlanarSurface {
            boundary: f.boundary().iter().map(|r| to.reference(r)).collect(),
        },
        Feature::MeowNurbs(f) => FeatureSpec::MeowNurbs {
            boundary: f
                .boundary()
                .iter()
                .map(|b| MeowPieceSpec {
                    piece: to.reference(&b.piece),
                    continuity: level_view(b.continuity),
                })
                .collect(),
            guides: f.guides().iter().map(|r| to.reference(r)).collect(),
            strength: f.strength(),
            fairing: wire_fairing(f.fairing()),
            net: f.net().map(space_view),
        },
        Feature::Freeform(f) => {
            let p = f.parameters();
            FeatureSpec::Freeform {
                faces: p.faces.iter().map(|r| to.reference(r)).collect(),
                degree: p.space.degree().map(wire_net),
                spans: match p.space {
                    FreeformSpace::Fixed(space) => FreeformSpans::Fixed(space.spans.map(wire_net)),
                    FreeformSpace::Tolerance { tolerance, .. } => FreeformSpans::Tolerance { tolerance },
                },
                direction: p.direction.as_ref().map(|r| to.reference(r)),
                corners: p.corners.iter().map(|r| to.reference(r)).collect(),
                softness: p.softness,
                edges: p
                    .edges
                    .iter()
                    .map(|c| FreeformEdgeSpec {
                        edge: to.reference(&c.edge),
                        condition: c.condition.map(level_view),
                        target: c.target.as_ref().map(|target| FreeformTargetSpec {
                            edge: to.reference(&target.edge),
                            part: match target.part {
                                TargetPart::Whole => FreeformTargetPart::Whole,
                                TargetPart::Beside => FreeformTargetPart::Beside,
                            },
                        }),
                        tension: c.tension,
                        fullness: c.fullness,
                        blend: wire_net(c.blend),
                    })
                    .collect(),
                edits: p.edits.iter().map(|e| entry_spec(e, to)).collect(),
                layers: p.layers.iter().map(|l| layer_spec(l.face, &l.layer)).collect(),
                symmetric: p.symmetric.as_ref().map(|plane| choice_view(plane, to)),
                strokes: p
                    .strokes
                    .iter()
                    .map(|stroke| match stroke {
                        FreeformStroke::Move(entry) => FreeformStrokeSpec::Move {
                            entry: entry_spec(entry, to),
                        },
                        FreeformStroke::Transform(t) => FreeformStrokeSpec::Transform {
                            face: wire_net(t.face),
                            degree: t.space.degree.map(wire_net),
                            spans: t.space.spans.map(wire_net),
                            points: t.points.iter().map(|p| p.map(wire_net)).collect(),
                            frame: net_frame_view(&t.frame, to),
                            at: t.at.map(wire_net),
                            centre: t.centre.map(|p| p.map(wire_net)),
                            radius: t.radius,
                            motion: match t.motion {
                                KernelFreeformMotion::Turn { axis, angle } => FreeformMotion::Turn {
                                    axis: wire_coordinate(axis),
                                    angle,
                                },
                                KernelFreeformMotion::Scale { axis, factor } => FreeformMotion::Scale {
                                    axis: axis.map(wire_coordinate),
                                    factor,
                                },
                            },
                        },
                        FreeformStroke::Even {
                            face,
                            space,
                            points,
                            part,
                            share,
                        } => FreeformStrokeSpec::Even {
                            face: wire_net(*face),
                            degree: space.degree.map(wire_net),
                            spans: space.spans.map(wire_net),
                            points: points.iter().map(|p| p.map(wire_net)).collect(),
                            part: match part {
                                Evening::Full => FreeformEvening::Full,
                                Evening::Height => FreeformEvening::Height,
                                Evening::Flow => FreeformEvening::Flow,
                            },
                            share: *share,
                        },
                    })
                    .collect(),
                split: p.split,
            }
        }
        Feature::Knit(f) => FeatureSpec::Knit {
            bodies: f.sheets().iter().map(|r| to.reference(r)).collect(),
            result: match f.result() {
                KernelKnitResult::Sheet => KnitResult::Sheet,
                KernelKnitResult::Solid => KnitResult::Solid,
            },
            tolerance: f.tolerance(),
        },
        Feature::Unknit(f) => FeatureSpec::Unknit {
            faces: f.faces().iter().map(|r| to.reference(r)).collect(),
            bodies: f.bodies().iter().map(|r| to.reference(r)).collect(),
            together: f.together(),
            keep: f.keep(),
        },
        Feature::Thicken(f) => FeatureSpec::Thicken {
            bodies: f.sheets().iter().map(|r| to.reference(r)).collect(),
            thickness: f.thickness(),
            side: match f.side() {
                KernelThickenSide::Front => ThickenSide::Front,
                KernelThickenSide::Behind => ThickenSide::Behind,
                KernelThickenSide::Both => ThickenSide::Both,
            },
        },
        Feature::Transform(f) => FeatureSpec::Transform {
            bodies: f.bodies().iter().map(|r| to.reference(r)).collect(),
            motion: motion_view(f.motion(), to),
            copy: f.copy(),
        },
        Feature::Hollow(f) => FeatureSpec::Hollow {
            faces: f.faces().iter().map(|r| to.reference(r)).collect(),
            bodies: f.bodies().iter().map(|r| to.reference(r)).collect(),
            thickness: f.thickness(),
            side: match f.side() {
                KernelHollowSide::Inside => HollowSide::Inside,
                KernelHollowSide::Outside => HollowSide::Outside,
            },
        },
        Feature::MoveFace(f) => FeatureSpec::MoveFace {
            faces: f.faces().iter().map(|r| to.reference(r)).collect(),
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
            rim: f.rim().iter().map(|r| to.reference(r)).collect(),
            edges: f.edges().iter().map(|r| to.reference(r)).collect(),
            width: f.width(),
            height: f.height(),
            propagate: f.propagate(),
        },
        Feature::PipeCut(f) => FeatureSpec::PipeCut {
            edges: f.edges().iter().map(|r| to.reference(r)).collect(),
            faces: f.faces().iter().map(|r| to.reference(r)).collect(),
            radius: f.radius(),
        },
        Feature::OptimizeTopology(f) => FeatureSpec::OptimizeTopology {
            study: Box::new(crate::optimization::spec(f.parameters(), to)),
        },
        Feature::MutualTrim(f) => FeatureSpec::MutualTrim {
            sheets: f.sheets().iter().map(|r| to.reference(r)).collect(),
            solid: f.solid().map(|r| to.reference(r)),
            picks: f.picks().iter().map(|r| to.reference(r)).collect(),
            meaning: pick_view(f.meaning()),
            join: f.join(),
        },
        Feature::Enclose(f) => FeatureSpec::Enclose {
            sheets: f.sheets().iter().map(|r| to.reference(r)).collect(),
            solids: f.solids().iter().map(|r| to.reference(r)).collect(),
            picks: f.picks().iter().map(|r| to.reference(r)).collect(),
            meaning: pick_view(f.meaning()),
        },
        Feature::Draft(f) => FeatureSpec::Draft {
            neutral: choice_view(f.neutral(), to),
            faces: f.faces().iter().map(|r| to.reference(r)).collect(),
            angle: f.angle(),
            flip: f.flip(),
            propagate: f.propagate(),
        },
        Feature::Hole(f) => FeatureSpec::Hole {
            locations: f.locations().iter().map(|r| to.reference(r)).collect(),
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
            scope: f.scope().iter().map(|r| to.reference(r)).collect(),
            thread: f.thread().map(wire_thread),
        },
        Feature::Rib(f) => FeatureSpec::Rib {
            profile: f.profile().iter().map(|r| to.reference(r)).collect(),
            wall: wall_view(f.wall()),
            flip: f.flip(),
            scope: f.scope().iter().map(|r| to.reference(r)).collect(),
        },
    }
}

/// The form of the shape of a hole.
pub(crate) fn wire_hole_shape(shape: &KernelHoleShape) -> HoleShape {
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

/// The kernel's shape of a hole.
pub(crate) fn kernel_hole_shape(shape: &HoleShape) -> KernelHoleShape {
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

/// The form of a cosmetic thread.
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

/// The kernel's cosmetic thread.
pub(crate) fn kernel_thread(thread: &Thread) -> KernelThread {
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

/// The form of the choice of a plane.
pub(crate) fn definition_view<O: WriteObjects>(
    definition: &KernelDefinition,
    to: &mut O,
) -> PlaneDefinition<O::Reference, O::Name> {
    match definition {
        KernelDefinition::Offset {
            base,
            distance,
            reverse,
        } => PlaneDefinition::Offset {
            base: choice_view(base, to),
            distance: *distance,
            reverse: *reverse,
        },
        KernelDefinition::ThroughPoint { base, point } => PlaneDefinition::ThroughPoint {
            base: choice_view(base, to),
            point: point_view(point, to),
        },
        KernelDefinition::ThreePoints { points } => PlaneDefinition::ThreePoints {
            points: [
                point_view(&points[0], to),
                point_view(&points[1], to),
                point_view(&points[2], to),
            ],
        },
        KernelDefinition::NormalToLine { line, point } => PlaneDefinition::NormalToLine {
            line: Some(to.reference(line)),
            point: point_view(point, to),
        },
        KernelDefinition::NormalToCurve { curve, point } => PlaneDefinition::NormalToCurve {
            curve: Some(to.reference(curve)),
            point: point_view(point, to),
        },
        KernelDefinition::OfCurves { curves } => PlaneDefinition::OfCurves {
            curves: curves.iter().map(|curve| to.reference(curve)).collect(),
        },
        KernelDefinition::Middle { of } => PlaneDefinition::Middle {
            of: match of {
                KernelMiddle::Planes {
                    first,
                    second,
                    other_bisector,
                } => PlaneMiddle::Planes {
                    first: choice_view(first, to),
                    second: choice_view(second, to),
                    other_bisector: *other_bisector,
                },
                KernelMiddle::Line { line } => PlaneMiddle::Line {
                    line: Some(to.reference(line)),
                },
                KernelMiddle::Points { first, second } => PlaneMiddle::Points {
                    first: point_view(first, to),
                    second: point_view(second, to),
                },
            },
        },
        KernelDefinition::AtAngle {
            line,
            from,
            angle,
            reverse,
        } => PlaneDefinition::AtAngle {
            line: Some(axis_view(line, to)),
            from: from.as_ref().map(|from| match from {
                KernelAngleFrom::Plane(plane) => AngleFrom::Plane {
                    plane: choice_view(plane, to),
                },
                KernelAngleFrom::Point(point) => AngleFrom::Point {
                    point: point_view(point, to),
                },
                KernelAngleFrom::Line(line) => AngleFrom::Line {
                    line: to.reference(line),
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

/// The form of the place on Faces that goes to (0, 0) of a sketch on them.
pub(crate) fn surface_origin_view(origin: &SurfacePlace) -> SurfaceOrigin {
    SurfaceOrigin::Place {
        face: origin.face,
        uv: origin.parameters.uv.into(),
        ranges: origin.parameters.ranges.map(|r| r.map(|r| [r.lo(), r.hi()])),
    }
}

/// The form of a choice of a point.
pub(crate) fn point_view<O: WriteObjects>(choice: &KernelPoint, to: &mut O) -> PointChoice<O::Reference> {
    match choice {
        KernelPoint::Origin => PointChoice::Origin,
        KernelPoint::On(reference) => PointChoice::On {
            reference: to.reference(reference),
        },
    }
}

/// The form of the seed of a pattern or a mirror.
pub(crate) fn seed_view<O: WriteObjects>(seed: &KernelSeed, to: &mut O) -> Seed<O::Reference, O::Name> {
    match seed {
        KernelSeed::Bodies { bodies, operation } => Seed::Bodies {
            bodies: bodies.iter().map(|r| to.reference(r)).collect(),
            operation: operation_view(operation, to),
        },
        KernelSeed::Features(features) => Seed::Features {
            features: features.iter().map(|f| to.name(f)).collect(),
            geometry: false,
        },
        KernelSeed::Geometry(features) => Seed::Features {
            features: features.iter().map(|f| to.name(f)).collect(),
            geometry: true,
        },
        KernelSeed::Planes(planes) => Seed::Planes {
            planes: planes.iter().map(|r| to.reference(r)).collect(),
        },
    }
}

/// The seed of a pattern or a mirror from its form: the bodies and the planes as references, the
/// features by their names, which the feature looks for among the features before it when it regenerates.
///
/// # Errors
/// Those of `read`.
pub(crate) fn kernel_seed<O: ReadObjects>(
    seed: &Seed<O::Reference, O::Name>,
    read: &mut O,
) -> Result<KernelSeed, Refusal> {
    match seed {
        Seed::Bodies { bodies, operation } => Ok(KernelSeed::Bodies {
            bodies: bodies.iter().map(|id| read.reference(id)).collect::<Result<_, _>>()?,
            operation: kernel_operation(operation, read)?,
        }),
        Seed::Planes { planes } => Ok(KernelSeed::Planes(
            planes.iter().map(|id| read.reference(id)).collect::<Result<_, _>>()?,
        )),
        Seed::Features { features, geometry } => {
            let features = features.iter().map(|id| read.name(id)).collect::<Result<_, _>>()?;
            Ok(if *geometry {
                KernelSeed::Geometry(features)
            } else {
                KernelSeed::Features(features)
            })
        }
    }
}

/// The form of a pattern: a linear or a circular pattern by its layout.
pub(crate) fn pattern_view<O: WriteObjects>(f: &PatternFeature, to: &mut O) -> FeatureSpec<O::Reference, O::Name> {
    let seed = seed_view(f.seed(), to);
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
            first: linear_view(first, to),
            second: second.as_ref().map(|d| linear_view(d, to)),
            seed_only: *seed_only,
            skip,
            propagate: f.propagate(),
            vary: vary_view(f.vary(), to),
        },
        PatternLayout::Circular {
            axis,
            flip,
            first,
            second,
        } => FeatureSpec::CircularPattern {
            seed,
            axis: axis_view(axis, to),
            flip: *flip,
            first: circular_view(first),
            second: second.as_ref().map(second_view),
            skip,
            propagate: f.propagate(),
            vary: vary_view(f.vary(), to),
        },
    }
}

/// The form of a direction of a linear pattern.
pub(crate) fn linear_view<O: WriteObjects>(d: &KernelLinear, to: &mut O) -> LinearDirection<O::Reference, O::Name> {
    LinearDirection {
        direction: axis_view(&d.direction, to),
        flip: d.flip,
        spacing: d.spacing,
        count: d.count,
        up_to: d.up_to.as_ref().map(|u| UpTo {
            reference: to.reference(&u.reference),
            offset: u.offset,
            reverse_offset: u.reverse_offset,
            given: match u.given {
                KernelUpToGiven::Spacing => UpToGiven::Spacing,
                KernelUpToGiven::Count => UpToGiven::Count,
            },
            from: u.from.as_ref().map(|r| to.reference(r)),
        }),
        increment: d.increment,
        vary_sketch: d.vary_sketch,
    }
}

/// The form of the second arm of a circular pattern.
pub(crate) fn second_view(second: &KernelSecond) -> CircularSecond {
    match second {
        KernelSecond::Symmetric => CircularSecond::Symmetric,
        KernelSecond::Own(direction) => CircularSecond::Own {
            direction: circular_view(direction),
        },
    }
}

/// The form of an arm of a circular pattern.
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

/// The form of a choice of a direction or an axis.
pub(crate) fn axis_view<O: WriteObjects>(choice: &KernelAxisChoice, to: &mut O) -> AxisChoice<O::Reference, O::Name> {
    match choice {
        KernelAxisChoice::Base(axis) => AxisChoice::Base {
            axis: wire_base_axis(*axis),
        },
        KernelAxisChoice::On(reference) => AxisChoice::On {
            reference: to.reference(reference),
        },
        KernelAxisChoice::Dimension(dimension) => AxisChoice::Dimension {
            dimension: to.name(dimension),
        },
    }
}

/// The form of the motion of a transform.
pub(crate) fn motion_view<O: WriteObjects>(motion: &KernelMotion, to: &mut O) -> Motion<O::Reference, O::Name> {
    match motion {
        KernelMotion::Translate(vector) => Motion::Translate {
            vector: (*vector).into(),
        },
        KernelMotion::Along {
            direction,
            distance,
            flip,
        } => Motion::Along {
            direction: axis_view(direction, to),
            distance: *distance,
            flip: *flip,
        },
        KernelMotion::Between { from, to: end } => Motion::Between {
            from: point_view(from, to),
            to: point_view(end, to),
        },
        KernelMotion::Rotate { axis, angle, flip } => Motion::Rotate {
            axis: axis_view(axis, to),
            angle: *angle,
            flip: *flip,
        },
        KernelMotion::Scale { centre, factor } => Motion::Scale {
            centre: point_view(centre, to),
            factor: *factor,
        },
    }
}

/// The form of the rebuild of an Edit Curve.
pub(crate) fn rebuild_view(rebuild: &KernelRebuild) -> CurveRebuild {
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

/// The form of a move of a control point of an Edit Curve.
pub(crate) fn move_view<O: WriteObjects>(m: &KernelControlMove, to: &mut O) -> ControlMove<O::Reference> {
    ControlMove {
        index: m.index(),
        of: m.of(),
        share: m.share(),
        frame: match m.frame() {
            KernelMoveFrame::World => MoveFrame::World,
            KernelMoveFrame::Curve => MoveFrame::Curve,
        },
        offset: m.offset().into(),
        to: m.to().map(|r| to.reference(r)),
        weight: m.weight(),
        active: m.is_active(),
    }
}

/// What picking a piece means, for the wire.
fn pick_view(meaning: KernelPiecePick) -> PiecePick {
    match meaning {
        KernelPiecePick::Keep => PiecePick::Keep,
        KernelPiecePick::Drop => PiecePick::Drop,
    }
}

/// What picking a piece means, from the wire.
fn pick(meaning: PiecePick) -> KernelPiecePick {
    match meaning {
        PiecePick::Keep => KernelPiecePick::Keep,
        PiecePick::Drop => KernelPiecePick::Drop,
    }
}

/// The form of a choice of a plane.
pub(crate) fn choice_view<O: WriteObjects>(choice: &KernelChoice, to: &mut O) -> PlaneChoice<O::Reference> {
    match choice {
        KernelChoice::Base(plane) => PlaneChoice::Base {
            plane: wire_plane(*plane),
        },
        KernelChoice::On(reference) => PlaneChoice::On {
            reference: to.reference(reference),
        },
    }
}

/// The form of the tool of a trim surface or a cut with surface feature.
pub(crate) fn trim_tool_view<O: WriteObjects>(tool: &KernelTrimTool, to: &mut O) -> TrimTool<O::Reference> {
    match tool {
        KernelTrimTool::Bodies(bodies) => TrimTool::Bodies {
            bodies: bodies.iter().map(|r| to.reference(r)).collect(),
        },
        KernelTrimTool::Plane(plane) => TrimTool::Plane {
            plane: choice_view(plane, to),
        },
    }
}

/// The form of the side a trim surface or a cut with surface feature keeps.
pub(crate) fn trim_keep_view(keep: KernelTrimKeep) -> TrimKeep {
    match keep {
        KernelTrimKeep::Front => TrimKeep::Front,
        KernelTrimKeep::Behind => TrimKeep::Behind,
    }
}

/// The form of what a feature builds from its profile.
pub(crate) fn result_view<O: WriteObjects>(result: &KernelResult, to: &mut O) -> ProfileResult<O::Reference> {
    match result {
        KernelResult::Solid(operation) => ProfileResult::Solid {
            operation: operation_view(operation, to),
        },
        KernelResult::Thin { operation, wall } => ProfileResult::Thin {
            operation: operation_view(operation, to),
            wall: wall_view(*wall),
        },
        KernelResult::Surface => ProfileResult::Surface,
    }
}

/// The form of the thickness of a wall.
pub(crate) fn wall_view(wall: ThinWall) -> ThinWallSpec {
    match wall {
        ThinWall::Front(thickness) => ThinWallSpec::Front { thickness },
        ThinWall::Back(thickness) => ThinWallSpec::Back { thickness },
        ThinWall::Symmetric(thickness) => ThinWallSpec::Symmetric { thickness },
        ThinWall::TwoSides { front, back } => ThinWallSpec::TwoSides { front, back },
    }
}

/// The thickness of a wall from its form.
pub(crate) fn kernel_wall(wall: ThinWallSpec) -> ThinWall {
    match wall {
        ThinWallSpec::Front { thickness } => ThinWall::Front(thickness),
        ThinWallSpec::Back { thickness } => ThinWall::Back(thickness),
        ThinWallSpec::Symmetric { thickness } => ThinWall::Symmetric(thickness),
        ThinWallSpec::TwoSides { front, back } => ThinWall::TwoSides { front, back },
    }
}

/// The form of the result kind of a feature with tools.
pub(crate) fn operation_view<O: WriteObjects>(operation: &KernelOperation, to: &mut O) -> ToolOperation<O::Reference> {
    let mut scope = |refs: &[Reference]| refs.iter().map(|r| to.reference(r)).collect();
    match operation {
        KernelOperation::NewBody => ToolOperation::NewBody,
        KernelOperation::Add(refs) => ToolOperation::Add { scope: scope(refs) },
        KernelOperation::Remove(refs) => ToolOperation::Remove { scope: scope(refs) },
        KernelOperation::Intersect(refs) => ToolOperation::Intersect { scope: scope(refs) },
    }
}

/// The form of an end condition: an end up to an object as the kind of its object, with its offset.
pub(crate) fn end_view<O: WriteObjects>(end: &KernelEnd, to: &mut O) -> EndCondition<O::Reference> {
    match end {
        KernelEnd::Blind(length) => EndCondition::Blind { length: *length },
        KernelEnd::UpTo { object, offset } => {
            let offset = *offset;
            match object {
                EndObject::Vertex(vertex) => EndCondition::UpToVertex {
                    vertex: to.reference(vertex),
                    offset,
                },
                EndObject::Face(face) => EndCondition::UpToFace {
                    face: choice_view(face, to),
                    offset,
                },
                EndObject::Next => EndCondition::UpToNext { offset },
                EndObject::Body(body) => EndCondition::UpToBody {
                    body: to.reference(body),
                    offset,
                },
            }
        }
        KernelEnd::ThroughAll => EndCondition::ThroughAll,
    }
}

/// The kernel's definition of a construction plane, its references read by `read`.
///
/// # Errors
/// Those of `read`.
pub(crate) fn kernel_definition<O: ReadObjects>(
    definition: &PlaneDefinition<O::Reference, O::Name>,
    read: &mut O,
) -> Result<KernelDefinition, Refusal> {
    Ok(match definition {
        PlaneDefinition::Offset {
            base,
            distance,
            reverse,
        } => KernelDefinition::Offset {
            base: kernel_choice(base, read)?,
            distance: *distance,
            reverse: *reverse,
        },
        PlaneDefinition::ThroughPoint { base, point } => KernelDefinition::ThroughPoint {
            base: kernel_choice(base, read)?,
            point: kernel_point(point, read)?,
        },
        PlaneDefinition::ThreePoints { points: [a, b, c] } => KernelDefinition::ThreePoints {
            points: [kernel_point(a, read)?, kernel_point(b, read)?, kernel_point(c, read)?],
        },
        PlaneDefinition::NormalToLine { line, point } => KernelDefinition::NormalToLine {
            line: awaited(line.as_ref(), CONSTRUCTION_REFERENCE, read)?,
            point: kernel_point(point, read)?,
        },
        PlaneDefinition::NormalToCurve { curve, point } => KernelDefinition::NormalToCurve {
            curve: awaited(curve.as_ref(), CONSTRUCTION_REFERENCE, read)?,
            point: kernel_point(point, read)?,
        },
        PlaneDefinition::OfCurves { curves } => KernelDefinition::OfCurves {
            curves: curves
                .iter()
                .map(|curve| read.reference(curve))
                .collect::<Result<_, _>>()?,
        },
        PlaneDefinition::Middle { of } => KernelDefinition::Middle {
            of: match of {
                PlaneMiddle::Planes {
                    first,
                    second,
                    other_bisector,
                } => KernelMiddle::Planes {
                    first: kernel_choice(first, read)?,
                    second: kernel_choice(second, read)?,
                    other_bisector: *other_bisector,
                },
                PlaneMiddle::Line { line } => KernelMiddle::Line {
                    line: awaited(line.as_ref(), CONSTRUCTION_REFERENCE, read)?,
                },
                PlaneMiddle::Points { first, second } => KernelMiddle::Points {
                    first: kernel_point(first, read)?,
                    second: kernel_point(second, read)?,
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
                read,
            )?,
            from: match from {
                None => None,
                Some(AngleFrom::Plane { plane }) => Some(KernelAngleFrom::Plane(kernel_choice(plane, read)?)),
                Some(AngleFrom::Point { point }) => Some(KernelAngleFrom::Point(kernel_point(point, read)?)),
                Some(AngleFrom::Line { line }) => Some(KernelAngleFrom::Line(read.reference(line)?)),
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

/// The reference to an object a draft awaits until it is picked (the line or the curve of a construction plane or
/// point, the circle of a helix, the sketch of a split line), read by `read`; `missing` says what lacks without one.
///
/// # Errors
/// [`Refusal::BadRequest`] with `missing` without one; those of `read`.
pub(crate) fn awaited<O: ReadObjects>(
    name: Option<&O::Reference>,
    missing: &str,
    read: &mut O,
) -> Result<Reference, Refusal> {
    let name = name.ok_or_else(|| Refusal::BadRequest(missing.to_string()))?;
    read.reference(name)
}

/// The kernel's choice of a point, its reference read by `read`.
///
/// # Errors
/// Those of `read`.
pub(crate) fn kernel_point<O: ReadObjects>(
    choice: &PointChoice<O::Reference>,
    read: &mut O,
) -> Result<KernelPoint, Refusal> {
    Ok(match choice {
        PointChoice::Origin => KernelPoint::Origin,
        PointChoice::On { reference: on } => KernelPoint::On(read.reference(on)?),
    })
}

/// A tolerance of a rebuild as the kernel takes it: finite. Whether it lies above the linear resolution the feature
/// decides when it regenerates.
///
/// # Errors
/// [`Refusal::BadRequest`] for a tolerance that is not finite.
pub(crate) fn finite_tolerance(tolerance: f64) -> Result<(), Refusal> {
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
pub(crate) fn kernel_rebuild(rebuild: &CurveRebuild) -> Result<KernelRebuild, Refusal> {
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
pub(crate) fn kernel_move<O: ReadObjects>(
    m: &ControlMove<O::Reference>,
    read: &mut O,
) -> Result<KernelControlMove, Refusal> {
    let offset = Vec3::from(m.offset);
    if !KernelControlMove::holds(m.index, m.of, m.share) || !offset.is_finite() || !m.weight.is_none_or(f64::is_finite)
    {
        return Err(Refusal::BadRequest(format!("the move {m:?} of a control point")));
    }
    let to = m.to.as_ref().map(|id| read.reference(id)).transpose()?;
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

/// The kernel's choice of a plane, its reference read by `read`.
///
/// # Errors
/// Those of `read`.
pub(crate) fn kernel_choice<O: ReadObjects>(
    choice: &PlaneChoice<O::Reference>,
    read: &mut O,
) -> Result<KernelChoice, Refusal> {
    Ok(match choice {
        PlaneChoice::Base { plane } => KernelChoice::Base(kernel_plane(*plane)),
        PlaneChoice::On { reference: on } => KernelChoice::On(read.reference(on)?),
    })
}

/// The kernel's tool of a trim surface or a cut with surface feature, its references read by `read`.
///
/// # Errors
/// [`Refusal::BadRequest`] with `empty` for a tool of no bodies; those of `read`.
pub(crate) fn kernel_trim_tool<O: ReadObjects>(
    tool: &TrimTool<O::Reference>,
    empty: &str,
    read: &mut O,
) -> Result<KernelTrimTool, Refusal> {
    Ok(match tool {
        TrimTool::Bodies { bodies } => KernelTrimTool::Bodies(references(bodies, empty, read)?),
        TrimTool::Plane { plane } => KernelTrimTool::Plane(kernel_choice(plane, read)?),
    })
}

/// The kernel's side of a trim surface or a cut with surface feature.
pub(crate) fn kernel_trim_keep(keep: TrimKeep) -> KernelTrimKeep {
    match keep {
        TrimKeep::Front => KernelTrimKeep::Front,
        TrimKeep::Behind => KernelTrimKeep::Behind,
    }
}

/// The kernel's choice of a direction or an axis, its reference read by `read`.
///
/// # Errors
/// Those of `read`.
pub(crate) fn kernel_axis<O: ReadObjects>(
    choice: &AxisChoice<O::Reference, O::Name>,
    read: &mut O,
) -> Result<KernelAxisChoice, Refusal> {
    Ok(match choice {
        AxisChoice::Base { axis } => KernelAxisChoice::Base(kernel_base_axis(*axis)),
        AxisChoice::On { reference: on } => KernelAxisChoice::On(read.reference(on)?),
        AxisChoice::Dimension { dimension } => KernelAxisChoice::Dimension(read.name(dimension)?),
    })
}

/// The kernel's motion of a transform, its references read by `read`.
///
/// # Errors
/// Those of `read`.
pub(crate) fn kernel_motion<O: ReadObjects>(
    motion: &Motion<O::Reference, O::Name>,
    read: &mut O,
) -> Result<KernelMotion, Refusal> {
    Ok(match motion {
        Motion::Translate { vector } => KernelMotion::Translate(Vec3::from(*vector)),
        Motion::Along {
            direction,
            distance,
            flip,
        } => KernelMotion::Along {
            direction: kernel_axis(direction, read)?,
            distance: *distance,
            flip: *flip,
        },
        Motion::Between { from, to } => KernelMotion::Between {
            from: kernel_point(from, read)?,
            to: kernel_point(to, read)?,
        },
        Motion::Rotate { axis, angle, flip } => KernelMotion::Rotate {
            axis: kernel_axis(axis, read)?,
            angle: *angle,
            flip: *flip,
        },
        Motion::Scale { centre, factor } => KernelMotion::Scale {
            centre: kernel_point(centre, read)?,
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

/// The form of a base axis.
pub(crate) fn wire_base_axis(axis: KernelBaseAxis) -> BaseAxis {
    match axis {
        KernelBaseAxis::X => BaseAxis::X,
        KernelBaseAxis::Y => BaseAxis::Y,
        KernelBaseAxis::Z => BaseAxis::Z,
    }
}

/// The kernel's direction of a linear pattern of the numbers of `d`, running along `direction`, with the end
/// `up_to`: the choices, which name objects, are made by the caller in the state they are chosen in.
pub(crate) fn kernel_linear<R, N>(
    d: &LinearDirection<R, N>,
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
pub(crate) fn kernel_skip(skip: &[InstanceIndex]) -> Vec<(u32, u32)> {
    skip.iter().map(|i| (i.first, i.second)).collect()
}

/// The kernel's result kind with the references of its scope read by `read`.
///
/// # Errors
/// Those of `read`.
pub(crate) fn kernel_operation<O: ReadObjects>(
    operation: &ToolOperation<O::Reference>,
    read: &mut O,
) -> Result<KernelOperation, Refusal> {
    let mut scope =
        |ids: &[O::Reference]| -> Result<Vec<Reference>, Refusal> { ids.iter().map(|id| read.reference(id)).collect() };
    Ok(match operation {
        ToolOperation::NewBody => KernelOperation::NewBody,
        ToolOperation::Add { scope: ids } => KernelOperation::Add(scope(ids)?),
        ToolOperation::Remove { scope: ids } => KernelOperation::Remove(scope(ids)?),
        ToolOperation::Intersect { scope: ids } => KernelOperation::Intersect(scope(ids)?),
    })
}

/// What a feature builds from its profile, from its form: a solid or a wall with the references of its scope, or
/// a surface.
///
/// # Errors
/// Those of [`kernel_operation`].
pub(crate) fn kernel_result<O: ReadObjects>(
    result: &ProfileResult<O::Reference>,
    read: &mut O,
) -> Result<KernelResult, Refusal> {
    Ok(match result {
        ProfileResult::Solid { operation } => KernelResult::Solid(kernel_operation(operation, read)?),
        ProfileResult::Thin { operation, wall } => KernelResult::Thin {
            operation: kernel_operation(operation, read)?,
            wall: kernel_wall(*wall),
        },
        ProfileResult::Surface => KernelResult::Surface,
    })
}

/// The references `ids` stand for, at least one.
///
/// # Errors
/// [`Refusal::BadRequest`] with `empty` for no name; those of `read`.
pub(crate) fn references<O: ReadObjects>(
    ids: &[O::Reference],
    empty: &str,
    read: &mut O,
) -> Result<Vec<Reference>, Refusal> {
    if ids.is_empty() {
        return Err(Refusal::BadRequest(empty.to_string()));
    }
    ids.iter().map(|id| read.reference(id)).collect()
}

/// The references the names `faces` and `bodies` stand for, of a feature that takes either: at least one in both.
///
/// # Errors
/// [`Refusal::BadRequest`] with `empty` where both are empty; those of `read`.
fn faces_or_bodies<O: ReadObjects>(
    faces: &[O::Reference],
    bodies: &[O::Reference],
    empty: &str,
    read: &mut O,
) -> Result<(Vec<Reference>, Vec<Reference>), Refusal> {
    if faces.is_empty() && bodies.is_empty() {
        return Err(Refusal::BadRequest(empty.to_string()));
    }
    let mut each = |ids: &[O::Reference]| ids.iter().map(|id| read.reference(id)).collect::<Result<_, _>>();
    Ok((each(faces)?, each(bodies)?))
}

/// The form of the index of a set of a fillet or a chamfer.
pub(crate) fn wire_set(set: usize) -> u32 {
    u32::try_from(set).expect("the sets of a feature are numbered on the wire")
}

/// The form of a coordinate of a number of a feature.
pub(crate) fn wire_coordinate(axis: KernelCoordinate) -> Coordinate {
    match axis {
        KernelCoordinate::X => Coordinate::X,
        KernelCoordinate::Y => Coordinate::Y,
        KernelCoordinate::Z => Coordinate::Z,
    }
}

/// The kernel's form of a coordinate of a number of a feature.
pub(crate) fn kernel_coordinate(axis: Coordinate) -> KernelCoordinate {
    match axis {
        Coordinate::X => KernelCoordinate::X,
        Coordinate::Y => KernelCoordinate::Y,
        Coordinate::Z => KernelCoordinate::Z,
    }
}

/// The form of a number of a feature's parameters.
pub(crate) fn wire_parameter(parameter: KernelParameter) -> FeatureParameter {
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
        KernelParameter::Softness => FeatureParameter::Softness,
        KernelParameter::Tension(condition) => FeatureParameter::Tension {
            condition: wire_set(condition),
        },
        KernelParameter::Fullness(condition) => FeatureParameter::Fullness {
            condition: wire_set(condition),
        },
    }
}

/// The kernel's number of a feature's parameters.
pub(crate) fn kernel_parameter(parameter: FeatureParameter) -> KernelParameter {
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
        FeatureParameter::Softness => KernelParameter::Softness,
        FeatureParameter::Tension { condition } => KernelParameter::Tension(set(condition)),
        FeatureParameter::Fullness { condition } => KernelParameter::Fullness(set(condition)),
    }
}

/// A number of a net of a Freeform (a degree, a number of spans or of rows, an index) on the wire.
pub(crate) fn wire_net(n: usize) -> u32 {
    u32::try_from(n).expect("a number of a net fits 32 bits")
}

/// The kernel's number for one of a net of a Freeform on the wire.
fn kernel_net(n: u32) -> usize {
    usize::try_from(n).expect("a number on the wire fits an index")
}

/// The kernel's space of a net of a degree and a number of spans per direction on the wire.
fn kernel_space(degree: &[u32; 2], spans: &[u32; 2]) -> NetSpace {
    NetSpace {
        degree: degree.map(kernel_net),
        spans: spans.map(kernel_net),
    }
}

/// The form of a layer of a Freeform on the Face of the index `face`.
pub(crate) fn layer_spec(face: usize, layer: &EditLayer) -> FreeformLayerSpec {
    FreeformLayerSpec {
        face: wire_net(face),
        degree: layer.space.degree.map(wire_net),
        spans: layer.space.spans.map(wire_net),
        displacements: layer.displacements.iter().map(|&d| d.into()).collect(),
    }
}

/// The form of a move of a Freeform.
fn entry_spec<O: WriteObjects>(e: &FreeformEntry, to: &mut O) -> FreeformEntrySpec<O::Reference> {
    FreeformEntrySpec {
        face: wire_net(e.face),
        degree: e.space.degree.map(wire_net),
        spans: e.space.spans.map(wire_net),
        points: e.points.iter().map(|p| p.map(wire_net)).collect(),
        frame: net_frame_view(&e.frame, to),
        offset: e.offset.into(),
        radius: e.radius,
        symmetric: e.symmetric.as_ref().map(|plane| choice_view(plane, to)),
        enabled: e.enabled,
    }
}

/// The form of the axes of a move, a turn or a scaling of a Freeform.
fn net_frame_view<O: WriteObjects>(frame: &KernelFreeformFrame, to: &mut O) -> FreeformFrame<O::Reference> {
    match frame {
        KernelFreeformFrame::World => FreeformFrame::World,
        KernelFreeformFrame::Surface => FreeformFrame::Surface,
        KernelFreeformFrame::Rows => FreeformFrame::Rows,
        KernelFreeformFrame::Axes { x, y } => FreeformFrame::Axes {
            x: (*x).into(),
            y: (*y).into(),
        },
        KernelFreeformFrame::Plane(plane) => FreeformFrame::Plane {
            plane: choice_view(plane, to),
        },
    }
}

/// The kernel's axes of a move, a turn or a scaling of a Freeform.
///
/// # Errors
/// [`Refusal::BadRequest`] for directions that span no plane, and those of its plane.
fn kernel_net_frame<O: ReadObjects>(
    frame: &FreeformFrame<O::Reference>,
    read: &mut O,
) -> Result<KernelFreeformFrame, Refusal> {
    Ok(match frame {
        FreeformFrame::World => KernelFreeformFrame::World,
        FreeformFrame::Surface => KernelFreeformFrame::Surface,
        FreeformFrame::Rows => KernelFreeformFrame::Rows,
        FreeformFrame::Axes { x, y } => {
            let (x, y) = (Vec3::from(*x), Vec3::from(*y));
            let normal = x.cross(y);
            let spans = x.is_finite()
                && y.is_finite()
                && normal.normalized().is_some()
                && Frame::new(Vec3::ZERO, normal, x).is_some();
            if !spans {
                return Err(Refusal::BadRequest(format!("the axes {x:?} and {y:?} of a Freeform")));
            }
            KernelFreeformFrame::Axes { x, y }
        }
        FreeformFrame::Plane { plane } => KernelFreeformFrame::Plane(kernel_choice(plane, read)?),
    })
}

/// The kernel's move of a Freeform.
///
/// # Errors
/// [`Refusal::BadRequest`] for an offset that is not finite, and those of its axes and its plane.
fn kernel_entry<O: ReadObjects>(e: &FreeformEntrySpec<O::Reference>, read: &mut O) -> Result<FreeformEntry, Refusal> {
    let offset = Vec3::from(e.offset);
    if !offset.is_finite() {
        return Err(Refusal::BadRequest(format!("the entry {:?} of a Freeform", e.points)));
    }
    let frame = kernel_net_frame(&e.frame, read)?;
    Ok(FreeformEntry {
        face: kernel_net(e.face),
        space: kernel_space(&e.degree, &e.spans),
        points: e.points.iter().map(|p| p.map(kernel_net)).collect(),
        frame,
        offset,
        radius: e.radius,
        symmetric: e
            .symmetric
            .as_ref()
            .map(|plane| kernel_choice(plane, read))
            .transpose()?,
        enabled: e.enabled,
    })
}

/// The form of a number of a seed that can vary.
pub(crate) fn wire_number<O: WriteObjects>(number: &KernelNumber, to: &mut O) -> VariedNumber<O::Name> {
    match number {
        KernelNumber::Parameter(parameter) => VariedNumber::Parameter {
            parameter: wire_parameter(*parameter),
        },
        KernelNumber::Dimension(dimension) => VariedNumber::Dimension {
            dimension: to.name(dimension),
        },
    }
}

/// The kernel's number of a seed that can vary.
///
/// # Errors
/// Those of `read`.
pub(crate) fn kernel_number<O: ReadObjects>(
    number: &VariedNumber<O::Name>,
    read: &mut O,
) -> Result<KernelNumber, Refusal> {
    Ok(match number {
        VariedNumber::Parameter { parameter } => KernelNumber::Parameter(kernel_parameter(*parameter)),
        VariedNumber::Dimension { dimension } => KernelNumber::Dimension(read.name(dimension)?),
    })
}

/// The form of the instances to vary of a pattern.
pub(crate) fn vary_view<O: WriteObjects>(vary: &KernelVary, to: &mut O) -> Vary<O::Name> {
    Vary {
        variations: vary
            .variations
            .iter()
            .map(|v| Variation {
                feature: to.name(&v.feature),
                number: wire_number(&v.number, to),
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
                        feature: to.name(feature),
                        number: wire_number(number, to),
                        value: *value,
                    })
                    .collect(),
            })
            .collect(),
    }
}

/// The kernel's instances to vary; the features by their names.
///
/// # Errors
/// Those of `read`.
pub(crate) fn kernel_vary<O: ReadObjects>(vary: &Vary<O::Name>, read: &mut O) -> Result<KernelVary, Refusal> {
    Ok(KernelVary {
        variations: vary
            .variations
            .iter()
            .map(|v| {
                Ok(KernelVariation {
                    feature: read.name(&v.feature)?,
                    number: kernel_number(&v.number, read)?,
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
                        .map(|v| Ok((read.name(&v.feature)?, kernel_number(&v.number, read)?, v.value)))
                        .collect::<Result<_, Refusal>>()?,
                })
            })
            .collect::<Result<_, Refusal>>()?,
    })
}

/// The kernel's choice of what a face of the bodies of a Subd feature may reach across.
pub(crate) fn kernel_subd_faces(faces: WireSubdFaces) -> SubdFaces {
    match faces {
        WireSubdFaces::Merged => SubdFaces::Merged,
        WireSubdFaces::PerCageFace => SubdFaces::PerCageFace,
    }
}

/// The parameters of a Transform Sketch, all but its source read: what a copy holds decides whoever stores the copy.
pub(crate) struct SketchTransform<'a, R> {
    /// The sketch transformed.
    pub source: &'a R,
    /// What the feature makes.
    pub result: SketchResult,
    /// Where a copy lies before the motion.
    pub placement: KernelTransformPlacement,
    origin: Option<KernelPoint>,
    axes: KernelMotionAxes,
    motion: KernelSketchMotion,
}

/// The parameters `spec` of a Transform Sketch, its objects but the source read by `read`.
///
/// # Preconditions
/// `spec` is that of a Transform Sketch.
///
/// # Errors
/// [`Refusal::BadRequest`] for a move away from where the sketch lies; those of `read`.
pub(crate) fn sketch_transform<'a, O: ReadObjects>(
    spec: &'a FeatureSpec<O::Reference, O::Name>,
    read: &mut O,
) -> Result<SketchTransform<'a, O::Reference>, Refusal> {
    let FeatureSpec::TransformSketch {
        source,
        result,
        placement,
        origin,
        axes,
        motion,
    } = spec
    else {
        panic!("the parameters of a Transform Sketch");
    };
    let placement = match placement {
        TransformPlacement::Source => KernelTransformPlacement::Source,
        TransformPlacement::Plane { placement, flip } => KernelTransformPlacement::Plane {
            choice: kernel_choice(placement, read)?,
            flip: *flip,
        },
        TransformPlacement::Faces { faces, origin } => {
            let (faces, origin) = read.placed_faces(faces, origin)?;
            KernelTransformPlacement::Faces { faces, origin }
        }
        TransformPlacement::Space => KernelTransformPlacement::Space,
    };
    if *result == SketchResult::Move && !matches!(placement, KernelTransformPlacement::Source) {
        return Err(Refusal::BadRequest("a moved sketch lies where it lies".to_string()));
    }
    Ok(SketchTransform {
        source,
        result: *result,
        placement,
        origin: origin.as_ref().map(|p| kernel_point(p, read)).transpose()?,
        axes: match axes {
            MotionAxes::Sketch => KernelMotionAxes::Sketch,
            MotionAxes::World => KernelMotionAxes::World,
        },
        motion: KernelSketchMotion {
            shift: Vec3::from(motion.shift),
            axis: kernel_coordinate(motion.axis),
            angle: motion.angle,
        },
    })
}

impl<R> SketchTransform<'_, R> {
    /// The feature named `name` that transforms `source` into `result`.
    pub(crate) fn feature(self, name: Name, source: Reference, result: KernelSketchResult) -> Feature {
        Feature::TransformSketch(TransformSketchFeature::new(
            name,
            source,
            result,
            self.placement,
            self.origin,
            self.axes,
            self.motion,
        ))
    }
}

/// `source` as the source of a Transform Sketch.
///
/// # Errors
/// [`Refusal::BadRequest`] for an object that is no sketch.
pub(crate) fn transformed_sketch(source: Reference) -> Result<Reference, Refusal> {
    match source.kind() {
        EntityKind::Sketch => Ok(source),
        _ => Err(Refusal::BadRequest(
            "a Transform Sketch transforms a sketch".to_string(),
        )),
    }
}

/// The form of the layout of a component pattern.
pub(crate) fn layout_view<O: WriteObjects>(
    layout: &PatternLayout,
    to: &mut O,
) -> ComponentPatternLayout<O::Reference, O::Name> {
    match layout {
        PatternLayout::Linear {
            first,
            second,
            seed_only,
        } => ComponentPatternLayout::Linear {
            first: linear_view(first, to),
            second: second.as_ref().map(|d| linear_view(d, to)),
            seed_only: *seed_only,
        },
        PatternLayout::Circular {
            axis,
            flip,
            first,
            second,
        } => ComponentPatternLayout::Circular {
            axis: axis_view(axis, to),
            flip: *flip,
            first: circular_view(first),
            second: second.as_ref().map(second_view),
        },
    }
}

/// The layout of a component pattern of its form, every direction with its choice and its end made by `linear`, the axis
/// by `axis`: how a direction is chosen differs between the wire and the file.
///
/// # Errors
/// Those of `linear` and of `axis`.
pub(crate) fn kernel_layout<R, N>(
    layout: &ComponentPatternLayout<R, N>,
    mut linear: impl FnMut(&LinearDirection<R, N>, usize) -> Result<KernelLinear, Refusal>,
    axis: impl FnOnce(&AxisChoice<R, N>) -> Result<KernelAxisChoice, Refusal>,
) -> Result<PatternLayout, Refusal> {
    Ok(match layout {
        ComponentPatternLayout::Linear {
            first,
            second,
            seed_only,
        } => PatternLayout::Linear {
            first: linear(first, 0)?,
            second: second.as_ref().map(|d| linear(d, 1)).transpose()?,
            seed_only: *seed_only,
        },
        ComponentPatternLayout::Circular {
            axis: chosen,
            flip,
            first,
            second,
        } => PatternLayout::Circular {
            axis: axis(chosen)?,
            flip: *flip,
            first: kernel_circular(first),
            second: second.as_ref().map(kernel_second),
        },
    })
}

/// The kernel's direction of a linear pattern, its objects read by `read`.
///
/// # Errors
/// Those of `read`.
pub(crate) fn kernel_direction<O: ReadObjects>(
    d: &LinearDirection<O::Reference, O::Name>,
    read: &mut O,
) -> Result<KernelLinear, Refusal> {
    let up_to = match &d.up_to {
        Some(u) => Some(KernelUpTo {
            reference: read.reference(&u.reference)?,
            offset: u.offset,
            reverse_offset: u.reverse_offset,
            given: match u.given {
                UpToGiven::Spacing => KernelUpToGiven::Spacing,
                UpToGiven::Count => KernelUpToGiven::Count,
            },
            from: u.from.as_ref().map(|id| read.reference(id)).transpose()?,
        }),
        None => None,
    };
    Ok(kernel_linear(d, kernel_axis(&d.direction, read)?, up_to))
}

/// The feature named `name` with the parameters `spec`, its objects read by `read`.
///
/// # Preconditions
/// `spec` holds everything of the feature: it is none whose content lies beside it (a sketch, a cage, the text of an
/// import), which whoever stores that content builds.
///
/// # Errors
/// [`Refusal::BadRequest`] for a list that needs an object and has none, an awaited object that is missing, or a number
/// the kernel does not take; those of `read`.
pub(crate) fn feature_of<O: ReadObjects>(
    spec: &FeatureSpec<O::Reference, O::Name>,
    name: Name,
    read: &mut O,
) -> Result<Feature, Refusal> {
    match spec {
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
            let profile = references(profile, "an extrusion extrudes at least one region or curve", read)?;
            let result = kernel_result(result, read)?;
            let mut end = |end: &EndCondition<O::Reference>| -> Result<KernelEnd, Refusal> {
                let (object, offset) = match end {
                    EndCondition::Blind { length } => return Ok(KernelEnd::Blind(*length)),
                    EndCondition::ThroughAll => return Ok(KernelEnd::ThroughAll),
                    EndCondition::UpToVertex { vertex, offset } => {
                        (EndObject::Vertex(read.reference(vertex)?), *offset)
                    }
                    EndCondition::UpToFace { face, offset } => (EndObject::Face(kernel_choice(face, read)?), *offset),
                    EndCondition::UpToNext { offset } => (EndObject::Next, *offset),
                    EndCondition::UpToBody { body, offset } => (EndObject::Body(read.reference(body)?), *offset),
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
            let direction = direction.as_ref().map(|d| kernel_axis(d, read)).transpose()?;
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
            let profile = references(profile, "a revolution turns at least one region or curve", read)?;
            let result = kernel_result(result, read)?;
            let axis = axis
                .as_ref()
                .ok_or_else(|| Refusal::BadRequest("a revolution turns about an axis".to_string()))?;
            let axis = read.reference(axis)?;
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
            orientation,
        } => {
            let profile = references(profile, "a sweep sweeps at least one region or curve", read)?;
            let result = kernel_result(result, read)?;
            let path = references(path, "a sweep follows a path of at least one entity", read)?;
            let direction = direction.as_ref().map(|d| kernel_axis(d, read)).transpose()?;
            let orientation = match orientation {
                SweepOrientation::FollowsPath => KernelSweepOrientation::FollowsPath,
                SweepOrientation::Kept => KernelSweepOrientation::Kept,
            };
            let feature = SweepFeature::new(name, profile, path, *twist, result)
                .with_direction(direction)
                .with_orientation(orientation);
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
            let profile = references(profile, "a loft lofts at least one region or curve", read)?;
            let start = start.as_ref().map(|start| read.reference(start)).transpose()?;
            let connections = connections
                .iter()
                .map(|c| {
                    let points = c
                        .points
                        .iter()
                        .map(|p| {
                            Ok(ProfilePoint {
                                entity: read.reference(&p.entity)?,
                                at: p.at,
                            })
                        })
                        .collect::<Result<_, Refusal>>()?;
                    Ok(LoftConnection { points })
                })
                .collect::<Result<_, Refusal>>()?;
            let guides = guides
                .iter()
                .map(|g| read.reference(g))
                .collect::<Result<_, Refusal>>()?;
            let mut point =
                |p: &Option<PointChoice<O::Reference>>| p.as_ref().map(|p| kernel_point(p, read)).transpose();
            let points = LoftPoints {
                first: point(first_point)?,
                last: point(last_point)?,
            };
            let result = kernel_result(result, read)?;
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
            let mut list = |ids: &[O::Reference]| -> Result<Vec<Reference>, Refusal> {
                ids.iter().map(|id| read.reference(id)).collect()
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
                                place: match &c.place {
                                    WireControlPlace::Vertex { vertex } => {
                                        KernelControlPlace::Vertex(read.reference(vertex)?)
                                    }
                                    WireControlPlace::Along { edge, from, fraction } => KernelControlPlace::Along {
                                        edge: read.reference(edge)?,
                                        from: match from {
                                            Some(v) => Some(read.reference(v)?),
                                            None => read.first_vertex(edge)?,
                                        },
                                        fraction: *fraction,
                                    },
                                },
                                size: c.size,
                                rho: c.rho,
                            })
                        })
                        .collect::<Result<_, Refusal>>()?;
                    Ok(FilletSet {
                        targets: references(&s.targets, "a set of a fillet rounds at least one edge", read)?,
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
                        targets: references(&s.targets, "a set of a chamfer cuts at least one edge", read)?,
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
            let definition = kernel_definition(definition, read)?;
            Ok(Feature::Plane(PlaneFeature::new(name, definition, *flip)))
        }
        FeatureSpec::Point { definition } => {
            let definition = match definition {
                PointDefinition::OnCurve { curve, share } => KernelPointDefinition::OnCurve {
                    curve: awaited(curve.as_ref(), CONSTRUCTION_REFERENCE, read)?,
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
            let circle = awaited(circle.as_ref(), CONSTRUCTION_REFERENCE, read)?;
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
            let source = references(source, "a projection needs the curves to project", read)?;
            let along = along.as_ref().map(|plane| kernel_choice(plane, read)).transpose()?;
            let faces = match faces {
                None => FaceScope::Every,
                Some(faces) => FaceScope::Chosen(references(faces, "a projection needs its Faces", read)?),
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
            let inputs = inputs.iter().map(|id| read.reference(id)).collect::<Result<_, _>>()?;
            let rebuild = kernel_rebuild(rebuild)?;
            let moves = moves.iter().map(|m| kernel_move(m, read)).collect::<Result<_, _>>()?;
            let flatten_onto = flatten_onto
                .as_ref()
                .map(|plane| kernel_choice(plane, read))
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
            let plane = kernel_choice(plane, read)?;
            let seed = kernel_seed(seed, read)?;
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
            let layout = PatternLayout::Linear {
                first: kernel_direction(first, read)?,
                second: second.as_ref().map(|d| kernel_direction(d, read)).transpose()?,
                seed_only: *seed_only,
            };
            let seed = kernel_seed(seed, read)?;
            Ok(Feature::Pattern(
                PatternFeature::new(name, layout, seed, kernel_skip(skip), *propagate)
                    .with_vary(kernel_vary(vary, read)?),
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
                axis: kernel_axis(axis, read)?,
                flip: *flip,
                first: kernel_circular(first),
                second: second.as_ref().map(kernel_second),
            };
            let seed = kernel_seed(seed, read)?;
            Ok(Feature::Pattern(
                PatternFeature::new(name, layout, seed, kernel_skip(skip), *propagate)
                    .with_vary(kernel_vary(vary, read)?),
            ))
        }
        FeatureSpec::DeleteFace { faces, option } => {
            let faces = references(faces, "a delete face feature removes at least one face", read)?;
            let option = match option {
                DeleteFaceOption::Delete => KernelDeleteFaceOption::Delete,
                DeleteFaceOption::Patch => KernelDeleteFaceOption::Patch,
            };
            Ok(Feature::DeleteFace(DeleteFaceFeature::new(name, faces, option)))
        }
        FeatureSpec::DeleteBody { bodies } => {
            let bodies = references(bodies, "a delete body feature removes at least one body", read)?;
            Ok(Feature::DeleteBody(DeleteBodyFeature::new(name, bodies)))
        }
        FeatureSpec::SplitLine { sketch, line } => {
            let along = match (sketch, line) {
                (Some(_), Some(_)) => {
                    let both = "a split line splits along a sketch or along a line of a surface, not both";
                    return Err(Refusal::BadRequest(both.to_string()));
                }
                (sketch, None) => SplitAlong::Sketch(awaited(sketch.as_ref(), "a split line needs its sketch", read)?),
                (None, Some(line)) => SplitAlong::SurfaceLine(KernelSurfaceLine {
                    face: awaited(line.face.as_ref(), "a split line along a surface needs its face", read)?,
                    held: match line.held {
                        SurfaceParameter::U => ParameterAxis::U,
                        SurfaceParameter::V => ParameterAxis::V,
                    },
                    share: line.share,
                }),
            };
            Ok(Feature::SplitLine(SplitLineFeature::new(name, along)))
        }
        FeatureSpec::Transform { bodies, motion, copy } => {
            let bodies = references(bodies, "a transform moves at least one body", read)?;
            let motion = kernel_motion(motion, read)?;
            Ok(Feature::Transform(TransformFeature::new(name, bodies, motion, *copy)))
        }
        FeatureSpec::TrimSurface { targets, tool, keep } => {
            let targets = references(targets, "a trim surface feature trims at least one sheet", read)?;
            let tool = kernel_trim_tool(tool, "a trim surface feature trims at one body at least", read)?;
            Ok(Feature::TrimSurface(TrimSurfaceFeature::new(
                name,
                targets,
                tool,
                kernel_trim_keep(*keep),
            )))
        }
        FeatureSpec::CutWithSurface { targets, tool, keep } => {
            let targets = references(targets, "a cut with surface feature cuts at least one solid", read)?;
            let tool = kernel_trim_tool(tool, "a cut with surface feature cuts at one body at least", read)?;
            Ok(Feature::CutWithSurface(CutWithSurfaceFeature::new(
                name,
                targets,
                tool,
                kernel_trim_keep(*keep),
            )))
        }
        FeatureSpec::ExtendSurface { edges, shape, end } => {
            let edges = references(edges, "an extend surface feature extends at least one edge", read)?;
            let shape = match shape {
                ExtendShape::SameSurface => KernelExtendShape::SameSurface,
                ExtendShape::Linear => KernelExtendShape::Linear,
                ExtendShape::Soft => KernelExtendShape::Soft,
            };
            let end = match end {
                ExtendEnd::Distance { distance } => KernelExtendEnd::Distance(*distance),
                ExtendEnd::UpToSurface { plane } => KernelExtendEnd::UpToSurface(kernel_choice(plane, read)?),
            };
            Ok(Feature::ExtendSurface(ExtendSurfaceFeature::new(
                name, edges, shape, end,
            )))
        }
        FeatureSpec::OffsetSurface { faces, distance, flip } => {
            let faces = references(faces, "an offset surface feature offsets at least one face", read)?;
            Ok(Feature::OffsetSurface(OffsetSurfaceFeature::new(
                name, faces, *distance, *flip,
            )))
        }
        FeatureSpec::PlanarSurface { boundary } => {
            let boundary = references(boundary, "a planar surface is bounded by at least one curve", read)?;
            Ok(Feature::PlanarSurface(PlanarSurfaceFeature::new(name, boundary)))
        }
        FeatureSpec::MeowNurbs {
            boundary,
            guides,
            strength,
            fairing,
            net,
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
                        piece: read.reference(&p.piece)?,
                        continuity: kernel_level(p.continuity),
                    })
                })
                .collect::<Result<Vec<_>, Refusal>>()?;
            let guides = guides
                .iter()
                .map(|id| read.reference(id))
                .collect::<Result<Vec<_>, _>>()?;
            Ok(Feature::MeowNurbs(
                MeowNurbsFeature::new(name, boundary, guides, *strength)
                    .with_fairing(kernel_fairing(*fairing))
                    .with_net(net.map(|net| kernel_space(&net.degree, &net.spans))),
            ))
        }
        FeatureSpec::Freeform {
            faces,
            degree,
            spans,
            direction,
            corners,
            softness,
            edges,
            edits,
            layers,
            symmetric,
            strokes,
            split,
        } => {
            let faces = references(faces, "a Freeform rebuilds at least one face", read)?;
            let space = match spans {
                FreeformSpans::Fixed(spans) => kernel_space(degree, spans).into(),
                FreeformSpans::Tolerance { tolerance } => FreeformSpace::Tolerance {
                    degree: degree.map(kernel_net),
                    tolerance: *tolerance,
                },
            };
            let corners = corners
                .iter()
                .map(|id| read.reference(id))
                .collect::<Result<Vec<_>, _>>()?;
            let direction = direction.as_ref().map(|id| read.reference(id)).transpose()?;
            let edges = edges
                .iter()
                .map(|c| {
                    let target = match &c.target {
                        Some(target) => Some(FreeformTarget {
                            edge: read.reference(&target.edge)?,
                            part: match target.part {
                                FreeformTargetPart::Whole => TargetPart::Whole,
                                FreeformTargetPart::Beside => TargetPart::Beside,
                            },
                        }),
                        None => None,
                    };
                    Ok(FreeformCondition {
                        edge: read.reference(&c.edge)?,
                        condition: c.condition.map(kernel_level),
                        target,
                        tension: c.tension,
                        fullness: c.fullness,
                        blend: kernel_net(c.blend),
                    })
                })
                .collect::<Result<Vec<_>, Refusal>>()?;
            let edits = edits
                .iter()
                .map(|e| kernel_entry(e, read))
                .collect::<Result<Vec<_>, _>>()?;
            let layers = layers
                .iter()
                .map(|l| FreeformLayer {
                    face: kernel_net(l.face),
                    layer: EditLayer {
                        space: kernel_space(&l.degree, &l.spans),
                        displacements: l.displacements.iter().map(|&d| Vec3::from(d)).collect(),
                    },
                })
                .collect();
            let symmetric = symmetric.as_ref().map(|plane| kernel_choice(plane, read)).transpose()?;
            let strokes = strokes
                .iter()
                .map(|stroke| match stroke {
                    FreeformStrokeSpec::Move { entry } => Ok(FreeformStroke::Move(kernel_entry(entry, read)?)),
                    FreeformStrokeSpec::Transform {
                        face,
                        degree,
                        spans,
                        points,
                        frame,
                        at,
                        centre,
                        radius,
                        motion,
                    } => Ok(FreeformStroke::Transform(FreeformTransform {
                        face: kernel_net(*face),
                        space: kernel_space(degree, spans),
                        points: points.iter().map(|p| p.map(kernel_net)).collect(),
                        frame: kernel_net_frame(frame, read)?,
                        at: at.map(kernel_net),
                        centre: centre.map(|p| p.map(kernel_net)),
                        radius: *radius,
                        motion: match *motion {
                            FreeformMotion::Turn { axis, angle } => KernelFreeformMotion::Turn {
                                axis: kernel_coordinate(axis),
                                angle,
                            },
                            FreeformMotion::Scale { axis, factor } => KernelFreeformMotion::Scale {
                                axis: axis.map(kernel_coordinate),
                                factor,
                            },
                        },
                    })),
                    FreeformStrokeSpec::Even {
                        face,
                        degree,
                        spans,
                        points,
                        part,
                        share,
                    } => Ok(FreeformStroke::Even {
                        face: kernel_net(*face),
                        space: kernel_space(degree, spans),
                        points: points.iter().map(|p| p.map(kernel_net)).collect(),
                        part: match part {
                            FreeformEvening::Full => Evening::Full,
                            FreeformEvening::Height => Evening::Height,
                            FreeformEvening::Flow => Evening::Flow,
                        },
                        share: *share,
                    }),
                })
                .collect::<Result<Vec<_>, Refusal>>()?;
            Ok(Feature::Freeform(FreeformFeature::new(
                name,
                FreeformParameters {
                    faces,
                    space,
                    direction,
                    corners,
                    softness: *softness,
                    edges,
                    edits,
                    layers,
                    symmetric,
                    strokes,
                    split: *split,
                },
            )))
        }
        FeatureSpec::Knit {
            bodies,
            result,
            tolerance,
        } => {
            let sheets = references(bodies, "a knit feature joins at least one surface body", read)?;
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
            let sheets = references(bodies, "a thicken feature thickens at least one surface body", read)?;
            let side = match side {
                ThickenSide::Front => KernelThickenSide::Front,
                ThickenSide::Behind => KernelThickenSide::Behind,
                ThickenSide::Both => KernelThickenSide::Both,
            };
            Ok(Feature::Thicken(ThickenFeature::new(name, sheets, *thickness, side)))
        }
        FeatureSpec::Unknit {
            faces,
            bodies,
            together,
            keep,
        } => {
            let rule = "an unknit feature takes at least one face off or one body apart";
            let (faces, bodies) = faces_or_bodies(faces, bodies, rule, read)?;
            Ok(Feature::Unknit(UnknitFeature::new(
                name, faces, bodies, *together, *keep,
            )))
        }
        FeatureSpec::Hollow {
            faces,
            bodies,
            thickness,
            side,
        } => {
            let rule = "a hollow feature opens at least one face or hollows at least one solid";
            let (faces, bodies) = faces_or_bodies(faces, bodies, rule, read)?;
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
            let faces = references(faces, "a move face feature moves at least one face", read)?;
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
                .map(|id| read.reference(id))
                .collect::<Result<Vec<Reference>, Refusal>>()?;
            let edges = edges
                .iter()
                .map(|id| read.reference(id))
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
                .map(|id| read.reference(id))
                .collect::<Result<Vec<Reference>, Refusal>>()?;
            let faces = faces
                .iter()
                .map(|id| read.reference(id))
                .collect::<Result<Vec<Reference>, Refusal>>()?;
            Ok(Feature::PipeCut(PipeCutFeature::new(name, edges, faces, *radius)))
        }
        FeatureSpec::OptimizeTopology { study } => {
            let p = crate::optimization::parameters(study, read)?;
            let feature = pm_features::optimization::OptimizationFeature::new(name, p);
            Ok(Feature::OptimizeTopology(Box::new(feature)))
        }
        FeatureSpec::MutualTrim {
            sheets,
            solid,
            picks,
            meaning,
            join,
        } => {
            let sheets = references(sheets, "a mutual trim trims at least one sheet", read)?;
            let solid = solid.as_ref().map(|id| read.reference(id)).transpose()?;
            let picks = picks.iter().map(|id| read.piece(id)).collect::<Result<_, _>>()?;
            Ok(Feature::MutualTrim(
                MutualTrimFeature::new(name, sheets, solid)
                    .with_picks(picks, pick(*meaning))
                    .with_join(*join),
            ))
        }
        FeatureSpec::Enclose {
            sheets,
            solids,
            picks,
            meaning,
        } => {
            let sheets = references(sheets, "at least one sheet encloses a region", read)?;
            let solids = solids.iter().map(|id| read.reference(id)).collect::<Result<_, _>>()?;
            let picks = picks.iter().map(|id| read.piece(id)).collect::<Result<_, _>>()?;
            Ok(Feature::Enclose(
                EncloseFeature::new(name, sheets, solids).with_picks(picks, pick(*meaning)),
            ))
        }
        FeatureSpec::Draft {
            neutral,
            faces,
            angle,
            flip,
            propagate,
        } => {
            let neutral = kernel_choice(neutral, read)?;
            let faces = references(faces, "a draft feature drafts at least one face", read)?;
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
            let locations = references(locations, "a hole stands at at least one point", read)?;
            let scope = scope
                .iter()
                .map(|id| read.reference(id))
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
            let profile = references(profile, "a rib grows from at least one curve", read)?;
            let scope = scope
                .iter()
                .map(|id| read.reference(id))
                .collect::<Result<Vec<_>, Refusal>>()?;
            Ok(Feature::Rib(RibFeature::new(
                name,
                profile,
                kernel_wall(*wall),
                *flip,
                scope,
            )))
        }
        FeatureSpec::Sketch { .. }
        | FeatureSpec::SpatialSketch
        | FeatureSpec::SurfaceSketch { .. }
        | FeatureSpec::TransformSketch { .. }
        | FeatureSpec::Subd { .. }
        | FeatureSpec::Import { .. } => panic!("the content of {} lies beside its parameters", name.to_text()),
    }
}
