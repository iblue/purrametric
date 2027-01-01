//! Features: the part with its list of features, their regeneration, references to the model and the names of the
//! objects features create.
//!
//! A feature translates its parameters into calls of operations. It resolves references to the model for that and
//! gives the new faces their names; at the end of every feature the feature layer names the new edges and vertices,
//! tells same-named objects apart and updates the index of names ([`Namer`]).
//!
//! # The boundary
//!
//! The part runs every feature inside [`pm_errors::Bug::guard`] and records it with [`pm_trace::Trace::record`]. A
//! feature fails completely or not at all: a failure is a [`FeatureError`] with data, a bug of the kernel is caught,
//! its reproduction file goes to the [`BugSink`] of the application, and the feature fails with
//! [`FeatureError::Internal`]. The state before the feature stays intact, because the feature worked on a clone of
//! the world.
//!
//! # Names
//!
//! Names depend only on what a feature creates, never on how it is implemented. Operations invent no names: every new
//! face gets its name from the feature, and the creator is always the feature, never an internal call of an
//! operation. Sources are names (e.g. the entity of a side face), never a running number in the order of an
//! algorithm.
//!
//! Present are the features Sketch, Extrude, Revolve, Sweep and Loft, with every result kind (a new body, or added to,
//! removed from or intersected with the bodies of a scope; Extrude, Revolve and Sweep also as a surface, sheets from
//! the contours of regions and curves), the boolean feature, the fillet, the chamfer, the hole with its cosmetic
//! thread, the construction plane, the mirror of bodies, the linear and circular patterns of bodies, the transform
//! that moves or copies bodies and the import of the bodies of a STEP file.
#![cfg_attr(dylint_lib = "float_comparison", deny(float_comparison))]

mod appearance;
mod axis_choice;
mod blend_targets;
mod boolean_feature;
mod chamfer;
mod copies;
mod curves;
mod cut_with_surface;
mod cutting;
mod delete_body;
mod delete_face;
mod derive;
mod draft;
mod drivers;
mod edge_piece;
mod edit_curve;
mod enclose;
mod error;
mod extend_surface;
mod extrude;
mod facing;
mod feature;
mod fillet;
mod freeform;
mod geometry_seed;
mod held_references;
mod helix_feature;
mod hole;
mod hollow;
mod import;
mod index;
mod knit;
mod lip;
mod local_face;
mod loft_feature;
mod meownurbs;
mod mirror;
mod move_face;
mod mutual_trim;
mod namer;
mod offset_surface;
pub mod optimization;
mod parameter;
mod part;
mod pattern;
mod piece_picks;
mod pipe_cut;
mod planar_surface;
mod plane_choice;
mod plane_feature;
mod plane_picks;
mod point_feature;
mod project_curve;
mod reference;
mod regeneration;
mod revolve;
mod rib;
mod seed;
mod seed_at_once;
mod sketch_feature;
mod sketch_piece;
mod split_line;
mod state;
mod subd;
mod subd_geometry;
mod surface_laid;
mod surface_placement;
mod surface_regions;
mod sweep_feature;
mod thicken;
mod thread;
mod tool;
mod transform;
mod transform_sketch;
mod trim_surface;
mod unknit;

pub use appearance::{Appearance, AppearanceTarget, BuildDirection, Look, LookAxis, LookError, MATERIAL_CODE_MAX};
pub use axis_choice::{AxisChoice, BaseAxis, ChosenAxis};
pub use boolean_feature::{BooleanFeature, BooleanSpec};
pub use chamfer::{ChamferCorner, ChamferFeature, ChamferMeasure, ChamferSet};
pub use copies::{CopyOf, Creator};
pub use curves::{ChainFailure, CurveEntry, CurveFailure, CurveFit, PieceOnFace, curve_piece_names};
pub use cut_with_surface::CutWithSurfaceFeature;
pub use delete_body::DeleteBodyFeature;
pub use delete_face::{DeleteFaceFeature, DeleteFaceOption};
pub use draft::DraftFeature;
pub use drivers::{DriverRefusal, VariableRefusal};
pub use edge_piece::EdgePiece;
pub use edit_curve::{ControlMove, EditCurveFeature, EditCurveReport, MoveFrame, MoveTarget};
pub use enclose::EncloseFeature;
pub use error::{
    BugFile, BugReport, BugSink, CheckError, CheckFailure, FeatureError, FeatureFailure, FeatureWarning, HoleMeasure,
    OperationError, OperationFailure, OperationKind, ParameterError,
};
pub use extend_surface::{ExtendEnd, ExtendShape, ExtendSurfaceFeature};
pub use extrude::{Draft, EndCondition, EndObject, ExtrudeExtent, ExtrudeFeature, ExtrudeStart};
pub use feature::{Feature, FeatureHeader};
pub use fillet::{
    CURVATURE_SHAPE_MAX, CURVATURE_SHAPE_MIN, ControlMarker, ControlPlace, DEFAULT_CONTROL_FRACTION,
    DEFAULT_CURVATURE_SHAPE, FilletControl, FilletCrossSection, FilletFeature, FilletSet, Overflow, SizeKind, Springs,
    Transition,
};
pub use freeform::{
    FREEFORM_CORNERS, FREEFORM_DEFAULT_DEGREE, FreeformCondition, FreeformEntry, FreeformFeature,
    FreeformFeatureReport, FreeformFrame, FreeformLayer, FreeformMotion, FreeformParameters, FreeformStroke,
    FreeformTarget, FreeformTransform,
};
pub use helix_feature::{HelixFeature, HelixSize};
pub use hole::{HoleEnd, HoleFeature, HoleHead, HoleShape, HoleStart, STANDARD_DRILL_POINT_ANGLE};
pub use hollow::{HollowFeature, HollowSide};
pub use import::{ImportFailure, ImportFeature};
pub use index::{IndexChange, IndexEntry, NameIndex};
pub use knit::{KnitFeature, KnitResult};
pub use lip::{LipFeature, LipKind};
pub use loft_feature::{
    LoftConnection, LoftConnector, LoftConnectors, LoftFeature, LoftPoints, OutlinePoint, ProfilePoint,
};
pub use meownurbs::{MeowBoundary, MeowNurbsFeature};
pub use mirror::MirrorFeature;
pub use move_face::{FaceMotion, MotionSpace, MoveFaceFeature};
pub use mutual_trim::MutualTrimFeature;
pub use namer::Namer;
pub use offset_surface::OffsetSurfaceFeature;
pub use parameter::{Coordinate, FeatureParameter, OfTwo, ParameterGeometry, ParameterLocation};
pub use part::{Part, ReorderError};
pub use pattern::{
    AngularSpacing, CircularDirection, CircularSecond, InstanceMarker, LinearDirection, MAX_INSTANCES,
    ModifiedInstance, PatternFeature, PatternLayout, Reach, SEED, UpTo, UpToGiven, Variation, Vary,
};
pub use piece_picks::{PiecePick, TrimPiece};
pub use pipe_cut::PipeCutFeature;
pub use planar_surface::PlanarSurfaceFeature;
pub use plane_choice::{BasePlane, ChosenPlane, PlaneChoice, PlanePlace, PointChoice};
pub use plane_feature::{AngleFrom, PlaneDefinition, PlaneFeature, PlaneMiddle};
pub use plane_picks::PlanePick;
pub use pm_geometric_algorithms::Fairing;
pub use pm_operations::SweepOrientation;
pub use pm_oriented_geometry::SmoothNeighbours;
pub use point_feature::{PointDefinition, PointFeature};
pub use project_curve::{CurveReport, FaceScope, ProjectCurveFeature, ProjectionSense};
pub use reference::{FeaturesReference, Located, Need, ReferenceError, Resolution};
pub use regeneration::Regeneration;
pub use revolve::{RevolveExtent, RevolveFeature};
pub use rib::RibFeature;
pub use seed::{Seed, SeedNumber, VariedNumber, seed_numbers};
pub use sketch_feature::{SketchFeature, SketchPlacement, resolve_faces};
pub use split_line::{SplitAlong, SplitLineFeature, SurfaceLine};
pub use state::{PlacedCurve, PlacedSketch, PlaneEntry, PointEntry, SketchEntry, SketchPlace, State};
pub use subd::{SubdDefinition, SubdFailure, SubdFeature, SubdMatch};
pub use subd_geometry::{SUBD_CURVE_KINDS, SurfaceTargets};
pub use surface_laid::{BentFace, BentStage, LaidFace, LaidFaces, LaidRegion};
pub use surface_placement::{ImagePiece, PlacedFace, SurfacePlacement};
pub use surface_regions::{PiecesUnderRegions, SurfaceRegion, SurfaceRegions};
pub use sweep_feature::SweepFeature;
pub use thicken::{ThickenFeature, ThickenSide};
pub use thread::{Thread, ThreadDesignation, ThreadEntry, ThreadExtent, ThreadPlacement, ThreadStandard};
pub use tool::{ProfileResult, THROUGH_ALL_MARGIN, ThinWall, ToolOperation};
pub use transform::{Motion, TransformFeature};
pub use transform_sketch::{
    MotionAxes, SketchMotion, SketchResult, TransformPlacement, TransformSketchFeature, copy_losses, copy_of,
};
pub use trim_surface::{TrimKeep, TrimSurfaceFeature, TrimTool};
pub use unknit::UnknitFeature;

/// The extensions of the features, to import with `use pm_features::prelude::*`.
pub mod prelude {
    pub use crate::reference::FeaturesReference;
}

/// The version of the kernel in bug reports and reproduction files: the version of this crate, the same for every
/// crate of the kernel. A build that needs to tell commits apart sets the version of the workspace.
pub const KERNEL_VERSION: &str = env!("CARGO_PKG_VERSION");

#[cfg(test)]
mod appearance_tests;
#[cfg(test)]
mod between_circles_tests;
#[cfg(test)]
mod chamfer_tests;
#[cfg(test)]
mod conic_sketch_tests;
#[cfg(test)]
mod consumption_tests;
#[cfg(test)]
mod cut_tests;
#[cfg(test)]
mod delete_tests;
#[cfg(test)]
mod draft_tests;
#[cfg(test)]
mod edge_piece_tests;
#[cfg(test)]
mod enclose_tests;
#[cfg(test)]
mod extend_tests;
#[cfg(test)]
mod extrude_curves_tests;
#[cfg(test)]
mod extrude_direction_tests;
#[cfg(test)]
mod extrude_draft_tests;
#[cfg(test)]
mod extrude_start_tests;
#[cfg(test)]
mod extrude_tests;
#[cfg(test)]
mod extrude_up_to_tests;
#[cfg(test)]
mod facing_tests;
#[cfg(test)]
mod fillet_tests;
#[cfg(test)]
mod freeform_tests;
#[cfg(test)]
mod helix_tests;
#[cfg(test)]
mod hole_tests;
#[cfg(test)]
mod hollow_tests;
#[cfg(test)]
mod import_tests;
#[cfg(test)]
mod kept_sweep_tests;
#[cfg(test)]
mod knit_tests;
#[cfg(test)]
mod lip_tests;
#[cfg(test)]
mod loft_chain_tests;
#[cfg(test)]
mod loft_edge_tests;
#[cfg(test)]
mod loft_tests;
#[cfg(test)]
mod meownurbs_tests;
#[cfg(test)]
mod mirror_tests;
#[cfg(test)]
mod move_face_sweep_tests;
#[cfg(test)]
mod move_face_tests;
#[cfg(test)]
mod mutual_trim_tests;
#[cfg(test)]
mod offset_surface_tests;
#[cfg(test)]
mod pattern_tests;
#[cfg(test)]
mod piece_tests;
#[cfg(test)]
mod pipe_cut_tests;
#[cfg(test)]
mod planar_tests;
#[cfg(test)]
mod plane_picks_tests;
#[cfg(test)]
mod plane_tests;
#[cfg(test)]
mod point_tests;
#[cfg(test)]
mod project_curve_tests;
#[cfg(test)]
mod rib_tests;
#[cfg(test)]
mod seed_at_once_tests;
#[cfg(test)]
mod seed_tests;
#[cfg(test)]
mod sketch_mirror_tests;
#[cfg(test)]
mod sketch_pattern_tests;
#[cfg(test)]
mod spatial_regions_tests;
#[cfg(test)]
mod spline_tests;
#[cfg(test)]
mod split_line_tests;
#[cfg(test)]
mod subd_names_tests;
#[cfg(test)]
mod subd_tests;
#[cfg(test)]
mod surface_extrude_tests;
#[cfg(test)]
mod surface_regions_tests;
#[cfg(test)]
mod surface_sketch_tests;
#[cfg(test)]
mod surface_sketch_use_tests;
#[cfg(test)]
mod surface_tests;
#[cfg(test)]
mod sweep_spline_tests;
#[cfg(test)]
mod tests;
#[cfg(test)]
mod thicken_tests;
#[cfg(test)]
mod thin_tests;
#[cfg(test)]
mod tool_tests;
#[cfg(test)]
mod transform_sketch_tests;
#[cfg(test)]
mod transform_tests;
#[cfg(test)]
mod trim_tests;
#[cfg(test)]
mod unknit_tests;
#[cfg(test)]
mod variables_tests;
