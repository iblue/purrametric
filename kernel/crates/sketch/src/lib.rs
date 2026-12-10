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
//! sketch feature brings the derivations up to date at every regeneration.
//!
//! A sketch is planar or spatial ([`SketchSpace`]). The points of a planar sketch lie in the plane z = 0 of its frame,
//! and z is no unknown. A spatial sketch has x, y and z of every point as unknowns and takes points, lines, arcs (in
//! the plane of their three points) and splines through fit points; what works in the plane (circles, ellipses,
//! texts, shapes, split, trim, extend, derivations, tangency of an arc anywhere but at a shared end, regions) it
//! refuses with [`SketchError::PlanarOnly`] or, for regions, has none. The constraints are
//! the same in both; a condition at a point has a row per coordinate, a condition across a direction one row per
//! component across it (one in the plane, two in space), and distances from lines and angles have no side or sense in
//! space. Ellipses, splines and texts take fewer constraints and edits than lines and arcs: only a line and an arc are
//! extended, a text is not split or trimmed and takes no constraint of its own, an ellipse takes a point on it, a
//! spline by control points continuity at its ends, and a spline through points tangency and perpendicularity at its
//! ends, by the legs of its handles ([`Sketch::relate_spline_ends`]).
//! A text is one entity with many curves, the strokes of its outline, which the sketch names after the text.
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
mod bridge;
mod constraint;
mod content;
mod contours;
mod copies;
mod curve;
mod curve_on_faces;
mod cut;
mod derivation;
mod dimension;
mod edit;
mod end_relation;
mod entity;
mod error;
mod fillet;
mod graph;
mod history;
mod id;
mod lengths;
mod loops;
mod offset;
mod order;
mod path;
mod pieces;
mod place;
mod profiles;
mod quantity;
mod regions;
mod shape;
mod sketch;
mod snap_points;
mod solve;
mod sources;
mod spline_edit;
mod system;
mod text;
mod wall;

#[cfg(test)]
mod test_support;

#[cfg(test)]
mod sketch_tests;

#[cfg(test)]
mod pieces_tests;

#[cfg(test)]
mod regions_tests;
#[cfg(test)]
mod wall_tests;

#[cfg(test)]
mod continuity_tests;
#[cfg(test)]
mod control_point_tests;
#[cfg(test)]
mod copies_tests;
#[cfg(test)]
mod curve_on_faces_tests;
#[cfg(test)]
mod end_relation_tests;
#[cfg(test)]
mod fixed_curve_tests;
#[cfg(test)]
mod metric_tests;
#[cfg(test)]
mod place_tests;
#[cfg(test)]
mod sources_tests;
#[cfg(test)]
mod spatial_tests;

#[cfg(test)]
mod spline_tests;

#[cfg(test)]
mod text_tests;

pub use analysis::SketchAnalysis;
pub use bridge::{BridgeContact, BridgeEnd};
pub use constraint::{Constraint, GeometricConstraint, SketchConstraint, ValueConstraint, ValueRange};
pub use content::{ContentConstraint, ContentDerivation, ContentEntity, ContentFaces, ContentPoint, SketchContent};
pub use contours::SketchContour;
pub use curve::{EntityCurve, NamedCurve};
pub use curve_on_faces::CurveOnFaces;
pub use derivation::{Derivation, DerivationKind, Derived, DerivedEntity, DerivedKey, DerivedPoint};
pub use dimension::{DimensionCandidate, DimensionGeometry, MeasuredDimension};
pub use edit::{FIRST_YIELDED, SPLIT_PIECES, SketchEdit, SketchRef, SplitPlace};
pub use entity::{
    ArcEntity, CLOSED_CONTROL_POINTS, CLOSED_SPLINE_POINTS, CircleEntity, ControlPointSplineEntity, EllipseEntity,
    EllipticalArcEntity, Entity, EntityGeometry, FixedCurveEntity, FixedPlaneEntity, InterpolatingSplineEntity,
    LineEntity, MIDDLE_SHARE, OPEN_SPLINE_POINTS, PointEntity, RoundEntity, SketchPoint, TurnCopy,
};
pub use error::SketchError;
pub use fillet::FILLET_CREATES;
pub use graph::{Arrangement, ArrangementEdge, EntityIntersection};
pub use history::SketchHistory;
pub use id::{ConstraintId, DerivationId, EntityId, SketchObject, SketchPointId};
pub use loops::{SketchLoop, SketchSegment};
pub use path::SketchPath;
pub use pieces::SketchPiece;
pub use place::{FacesLaidFlat, PointPlace, SurfacePlace};
pub use profiles::SketchProfile;
pub use regions::Region;
pub use shape::{MAX_POLYGON_SIDES, MIN_POLYGON_SIDES, Shape};
pub use sketch::{FramePlane, Sketch, SketchSpace};
pub use snap_points::{SnapAxis, SnapCurve, SnapKind, SnapPoint, SourcePoints, snap_points};
pub use solve::DragPull;
pub use sources::PointOnSource;
pub use text::{TEXT_HEIGHT_EM, TextContent, TextEntity, stroke_index, stroke_name};
pub use wall::{ContourFoot, ContourSide};

use pm_numerics::{ANGULAR_RESOLUTION, Comparison, SKETCH_RESOLUTION, SKETCH_TARGET, classify};

/// Weight of the coordinates of a dragged point in the solver; every other unknown has the weight 1.
///
/// The solver seeks the solution closest to the anchors in the weighted norm, the dragged point at its target and
/// every other unknown where it is, so a heavy unknown stays near its target and the rest of the sketch follows the
/// dragged point instead of holding it back. 10⁴ leaves the dragged point behind its target by about 10⁻⁴ of how far
/// a coordinate that follows it moves, below what a user sees, while the system stays well conditioned (the weights
/// enter the matrix of the step as their inverses, so 10⁴ costs four of the sixteen digits of `f64`).
pub const DRAG_WEIGHT: f64 = 1e4;

/// Guard added to every length that a residual or a derivative divides by, in mm, so that the division stays finite
/// when points coincide.
///
/// 10⁻⁴ times the sketch target: far below every length that matters for the solution, so it changes no residual
/// noticeably (relative change below 10⁻⁸ for lengths above the linear resolution). Depends on the sketch target.
pub const LENGTH_GUARD: f64 = 1e-4 * SKETCH_TARGET;

/// Relative size below which a pivot of the QR decomposition of the Jacobian, or a component of a direction of its
/// null space, counts as zero in the analysis.
///
/// The residuals are lengths and the unknowns are lengths, so the Jacobian is dimensionless. At a solved sketch the
/// residuals are at most the sketch resolution, and rows that are dependent at the exact solution differ by about the
/// residual per millimetre of lever; a smaller threshold would count redundant constraints as independent only
/// because the solution is not exact. The sketch resolution per millimetre is that bound; genuine pivots of sketches
/// whose sizes lie between the minimum feature size and metres are orders of magnitude larger. Depends on the sketch
/// resolution.
pub const ANALYSIS_RATIO: f64 = SKETCH_RESOLUTION;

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
/// `Within` where |signed_area| ≤ [`SKETCH_RESOLUTION`] · `size`, i.e. where the area is no wider than the sketch
/// resolution across that extent and does not tell its sense.
///
/// The rule for areas and quantities of the second order in the plane of the sketch (the sense of an arc by the
/// triangle of its points, the orientation of a cycle of the regions or of a chain to offset): the sketch resolution
/// times the size. The plane of the sketch is solved to the sketch resolution, finer than the linear resolution of the
/// kernel, so that what is solved lies surely within the linear resolution; a decision about the solved positions
/// themselves has that resolution. Where a quantity is handed to the kernel (a length against the minimum size of a
/// feature), the linear resolution holds instead. E.g. an arc of radius 0.5 over a chord of 0.005 has a sagitta of
/// 6.25 · 10⁻⁶, above the sketch resolution: a curve, which lies on its chord within the linear resolution and is one
/// edge with it in the regions.
///
/// # Preconditions
/// `signed_area` is not NaN; `size` ≥ 0 and finite.
///
/// # Cost
/// O(1).
pub(crate) fn area_sense(signed_area: f64, size: f64) -> Comparison {
    classify(signed_area, SKETCH_RESOLUTION * size)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn an_area_no_wider_than_the_sketch_resolution_has_no_sense() {
        let size = 10.0;
        assert_eq!(area_sense(2.0 * SKETCH_RESOLUTION * size, size), Comparison::Greater);
        assert_eq!(area_sense(-2.0 * SKETCH_RESOLUTION * size, size), Comparison::Less);
        assert_eq!(area_sense(SKETCH_RESOLUTION * size, size), Comparison::Within);
        assert_eq!(area_sense(-0.5 * SKETCH_RESOLUTION * size, size), Comparison::Within);
        assert_eq!(area_sense(0.0, 0.0), Comparison::Within);
    }
}
