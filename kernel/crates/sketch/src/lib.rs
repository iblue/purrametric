//! Sketches: points, entities and constraints in a plane, the solver that satisfies the constraints, and the regions
//! and profiles the entities bound, the paths and contours they form, and the pieces their curves are cut into.
//!
//! The sketch depends only on what it needs (geometric algorithms, geometry, numerics, names, arena, trace), not on
//! topology or any layer above, so it can be compiled on its own and run e.g. as WebAssembly in the front end while
//! the rest of the kernel runs in the back end.
//!
//! # Model
//!
//! A [`Sketch`] is an immutable value: a coordinate system (its [`Frame`](pm_geometry::Frame), handed over by the
//! sketch feature), points with coordinates, entities that refer to points instead of storing coordinates, and
//! constraints. Two entities that meet share the same point; there is no constraint "point on point". The solved
//! coordinates and radii are both the result of the last solve and the start values of the next one, so that the
//! solver picks the solution nearest to what the user sees.
//!
//! Geometry from outside the sketch (edges, vertices and faces of the model, entities and points of other sketches)
//! enters through derivations ([`Derivation`]): fixed points and entities named after their sources, which constraints
//! use like any other. The sketch holds references to the sources and what they yield, but resolves nothing; the
//! sketch feature brings the derivations up to date at every regeneration. A copy of a sketch keeps what belongs to it
//! and holds what it takes from outside ([`Sketch::copy_content`]).
//!
//! A pattern ([`SketchPattern`]) repeats entities along a step or about a point: it owns the points and entities of its
//! instances, which constraints use like any other and which follow the seed.
//!
//! A sketch is planar or spatial ([`SketchSpace`]). The points of a planar sketch lie in the plane z = 0 of its frame,
//! and z is no unknown. A spatial sketch has x, y and z of every point as unknowns and takes points, lines, arcs (in
//! the plane of their three points) and splines; what works in the plane (circles, ellipses, conics, texts, the shapes
//! but the arcs, mirrors, patterns about a point, derivations but Convert) it refuses with
//! [`SketchError::PlanarOnly`]. Its flat closed contours bound regions, each in its own plane ([`Region::plane`]). An arc is tangent in it only to a curve it shares an end with
//! ([`SketchError::NoSharedEnd`]). It is split, trimmed and extended where curves meet in space. The constraints are the same in both; a condition at a point has a row per
//! coordinate, a condition across a direction one row per component across it (one in the plane, two in space), and
//! distances from lines and angles have no side or sense in space. Ellipses, splines and texts take fewer constraints
//! and edits than lines and arcs: an ellipse and a text are not extended, a text is not split or trimmed and takes no
//! constraint of its own, an ellipse takes a point on it, a spline by control points a point on it and continuity at
//! its ends, and a spline through points a point on it and tangency and perpendicularity at its ends, by the legs of
//! its handles ([`Sketch::relate_spline_ends`]). A text is one entity with many curves, the strokes of its outline,
//! which the sketch names after the text.
//!
//! # Interface
//!
//! Objects live in arenas under internal IDs; to the outside every point, entity, constraint, region and piece has a
//! [`Name`](pm_naming::Name). Editing takes names and returns names. Every edit changes, solves and (except dragging)
//! analyses in one step and returns a new sketch or an error; the old sketch stays as it was, a half-changed sketch
//! does not exist. Edits arrive in batches ([`Sketch::edit`]) that apply completely or not at all.
//!
//! # Determinism
//!
//! The solver is deterministic: the same input (including the start values) and the same version give the same
//! results on every platform. Unknowns, equations and every list are in the order of the IDs, which is the order in
//! which the objects were created; nothing iterates a hash map and nothing runs in threads.
#![cfg_attr(dylint_lib = "float_comparison", deny(float_comparison))]

mod analysis;
mod arc_anew;
mod before;
mod behind;
mod bridge;
mod chamfer;
mod conic_joint;
mod conics_put_back;
mod constraint;
mod content;
mod contours;
mod copies;
mod corner;
mod curve;
mod curve_change;
mod curve_on_faces;
mod cut;
mod cut_corner;
mod cut_off;
mod derivation;
mod detach;
mod dimension;
mod drag;
mod edit;
mod end_legs;
mod end_relation;
mod entity;
mod error;
mod fillet;
mod flat;
mod followed;
mod graph;
mod hanging;
mod history;
mod id;
mod images;
mod lengths;
mod linked;
mod loops;
mod mirror;
mod moving_curve;
mod offset;
mod order;
mod own_nodes;
mod own_offset;
mod parallel;
mod path;
mod pattern;
mod pieces;
mod place;
mod profiles;
mod quantity;
mod refusal;
mod regions;
mod released;
mod runs_on;
mod shape;
mod shoulder;
mod sight;
mod sketch;
mod snap_points;
mod solve;
mod sources;
mod spline_edit;
mod system;
mod taken;
mod text;
mod tracking;
mod wall;

#[cfg(test)]
mod random_conics_tests;
#[cfg(test)]
mod sequence_tests;
#[cfg(test)]
mod spline_sequence_tests;

#[cfg(test)]
mod spatial_sequence_tests;

#[cfg(test)]
mod test_support;

#[cfg(test)]
mod flat_tests;

#[cfg(test)]
mod sketch_tests;

#[cfg(test)]
mod pieces_tests;

#[cfg(test)]
mod regions_tests;
#[cfg(test)]
mod wall_tests;

#[cfg(test)]
mod axis_pattern_tests;
#[cfg(test)]
mod chamfer_tests;
#[cfg(test)]
mod conic_fillet_tests;
#[cfg(test)]
mod conic_operations_tests;
#[cfg(test)]
mod conic_tests;
#[cfg(test)]
mod continuity_tests;
#[cfg(test)]
mod control_point_tests;
#[cfg(test)]
mod copies_tests;
#[cfg(test)]
mod count_tests;
#[cfg(test)]
mod curve_on_faces_tests;
#[cfg(test)]
mod curve_pattern_tests;
#[cfg(test)]
mod detach_tests;
#[cfg(test)]
mod dissolve_tests;
#[cfg(test)]
mod end_legs_tests;
#[cfg(test)]
mod end_relation_tests;
#[cfg(test)]
mod extend_tests;
#[cfg(test)]
mod fixed_curve_tests;
#[cfg(test)]
mod linked_tests;
#[cfg(test)]
mod metric_tests;
#[cfg(test)]
mod mirror_tests;
#[cfg(test)]
mod model_tangency_tests;
#[cfg(test)]
mod own_offset_tests;
#[cfg(test)]
mod pattern_tests;
#[cfg(test)]
mod perpendicular_tests;
#[cfg(test)]
mod place_tests;
#[cfg(test)]
mod point_on_spline_tests;
#[cfg(test)]
mod refusal_tests;
#[cfg(test)]
mod released_tests;
#[cfg(test)]
mod sources_tests;
#[cfg(test)]
mod spatial_tests;

#[cfg(test)]
mod spline_tests;

#[cfg(test)]
mod far_start_tests;
#[cfg(test)]
mod runs_on_back_tests;
#[cfg(test)]
mod runs_on_conics_tests;
#[cfg(test)]
mod runs_on_images_tests;
#[cfg(test)]
mod runs_on_tests;
#[cfg(test)]
mod taken_tests;
#[cfg(test)]
mod text_tests;

#[cfg(test)]
mod trim_tests;

pub use analysis::SketchAnalysis;
pub use bridge::{BridgeContact, BridgeEnd};
pub use chamfer::{CHAMFER_CREATES, ChamferSize};
pub use constraint::{Constraint, GeometricConstraint, SketchConstraint, ValueConstraint, ValueRange};
pub use content::{
    ContentConstraint, ContentDerivation, ContentEntity, ContentFaces, ContentInstance, ContentPattern, ContentPoint,
    SketchContent,
};
pub use contours::SketchContour;
pub use curve::{EntityCurve, NamedCurve};
pub use curve_on_faces::CurveOnFaces;
pub use derivation::{
    Derivation, DerivationKind, Derived, DerivedAlias, DerivedEntity, DerivedKey, DerivedPoint, OffsetSides, Wholes,
};
pub use detach::CopyLoss;
pub use dimension::{DimensionCandidate, DimensionGeometry, MeasuredDimension};
pub use edit::{FIRST_YIELDED, SPLIT_PIECES, SketchEdit, SketchRef, SplitPlace};
pub use entity::{
    ArcEntity, CLOSED_CONTROL_POINTS, CLOSED_SPLINE_POINTS, CircleEntity, ConicEntity, ControlPointSplineEntity,
    EllipseEntity, EllipticalArcEntity, Entity, EntityGeometry, FixedCurveEntity, FixedPlaneEntity,
    InterpolatingSplineEntity, LineEntity, MIDDLE_SHARE, OPEN_SPLINE_POINTS, PointEntity, RoundEntity, SketchPoint,
    TurnCopy,
};
pub use error::SketchError;
pub use fillet::FILLET_CREATES;
pub use flat::{RegionGap, SketchRegions};
pub use graph::{Arrangement, ArrangementEdge, EntityIntersection, OtherCurve};
pub use history::SketchHistory;
pub use id::{ConstraintId, DerivationId, EntityId, PatternId, SketchObject, SketchPointId};
pub use linked::Followed;
pub use loops::{EntityPiece, SketchLoop, SketchSegment};
pub use offset::AreaBeside;
pub use own_offset::OffsetSource;
pub use path::SketchPath;
pub use pattern::{
    AngularDirection, AngularStep, CurveDirection, CurveSpacing, InstanceOf, LinearDirection, LinearStep,
    MAX_PATTERN_INSTANCES, PatternAngle, PatternAxis, PatternDirection, PatternExpressions, PatternLayout,
    PatternNumbers, PatternPlace, PatternSpec, SketchPattern, Spacing, StepSpec, Steps,
};
pub use pieces::SketchPiece;
pub use place::{FacesLaidFlat, KeptTurns, PointPlace, SurfacePlace};
pub use profiles::SketchProfile;
pub use regions::Region;
pub use released::ReleasedEntity;
pub use shape::{MAX_POLYGON_SIDES, MIN_POLYGON_SIDES, Shape};
pub use sight::Pointer;
pub use sketch::{FramePlane, Sketch, SketchSpace};
pub use snap_points::{SegmentEnd, SnapAxis, SnapCurve, SnapKind, SnapPoint, snap_points};
pub use solve::DragPull;
pub use sources::PointOnSource;
pub use taken::SourceInUse;
pub use text::{TEXT_HEIGHT_EM, TextContent, TextEntity, stroke_index, stroke_name};
pub use wall::{ContourFoot, ContourSide};

use pm_numerics::{ANGULAR_RESOLUTION, CONSTRAINT_RESOLUTION, CONSTRAINT_TARGET, Comparison, classify};

/// Guard added to every length that a residual or a derivative divides by, in mm, so that the division stays finite
/// when points coincide.
///
/// 10⁻⁴ times the constraint target: far below every length that matters for the solution, so it changes no residual
/// noticeably (relative change below 10⁻⁸ for lengths above the linear resolution). Depends on the constraint target.
pub const LENGTH_GUARD: f64 = 1e-4 * CONSTRAINT_TARGET;

/// Sine of the angle below which two lines count as parallel for a dimension between them: their distance is offered,
/// not their angle.
///
/// 10⁻³, about 0.06°: lines a user draws or constrains as parallel lie far closer, lines drawn at an angle far apart.
/// Depends on what a user takes for parallel, not on a tolerance of the kernel.
pub const PARALLEL_SINE: f64 = 1e-3;

/// Difference of signed curvature, in 1/mm, below which two curves leaving a node in the same direction count as
/// equally curved.
///
/// Two curves whose curvatures differ by this turn apart by less than the angular resolution per millimetre of arc;
/// curves that agree in direction and curvature this closely touch to second order and should have been recognised
/// as lying on each other. Depends on the angular resolution.
pub const CURVATURE_RESOLUTION: f64 = ANGULAR_RESOLUTION;

/// The sense of the signed area `signed_area` in the plane of the sketch, spread over the extent `size`: its sign,
/// `Within` where |signed_area| ≤ [`CONSTRAINT_RESOLUTION`] · `size`, i.e. where the area is no wider than the sketch
/// resolution across that extent and does not tell its sense.
///
/// The rule for areas and quantities of the second order in the plane of the sketch (the sense of an arc by the
/// triangle of its points, the orientation of a cycle of the regions or of a chain to offset): the constraint
/// resolution times the size. The plane of the sketch is solved to the constraint resolution, finer than the linear
/// resolution of the kernel, so that what is solved lies surely within the linear resolution; a decision about the
/// solved positions themselves has that resolution. Where a quantity is handed to the kernel (a length against the
/// minimum size of a feature), the linear resolution holds instead. E.g. an arc of radius 0.5 over a chord of 0.005 has
/// a sagitta of 6.25 · 10⁻⁶, above the constraint resolution: a curve, which lies on its chord within the linear
/// resolution and is one edge with it in the regions.
///
/// # Preconditions
/// `signed_area` is not NaN; `size` ≥ 0 and finite.
///
/// # Cost
/// O(1).
pub(crate) fn area_sense(signed_area: f64, size: f64) -> Comparison {
    classify(signed_area, CONSTRAINT_RESOLUTION * size)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn an_area_no_wider_than_the_sketch_resolution_has_no_sense() {
        let size = 10.0;
        assert_eq!(
            area_sense(2.0 * CONSTRAINT_RESOLUTION * size, size),
            Comparison::Greater
        );
        assert_eq!(area_sense(-2.0 * CONSTRAINT_RESOLUTION * size, size), Comparison::Less);
        assert_eq!(area_sense(CONSTRAINT_RESOLUTION * size, size), Comparison::Within);
        assert_eq!(
            area_sense(-0.5 * CONSTRAINT_RESOLUTION * size, size),
            Comparison::Within
        );
        assert_eq!(area_sense(0.0, 0.0), Comparison::Within);
    }
}
