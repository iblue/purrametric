//! Geometric algorithms: intersections, projections and the creation of geometry on untrimmed curves and surfaces,
//! and the building blocks several layers above share: sampling curves into polylines and the constrained Delaunay
//! triangulation of a region in the plane ([`Triangulation`]), and the mesh of triangles in space with shared points
//! ([`TriangleMesh`]). It draws curves for the trace ([`TracedCurve`], [`TracedPCurve`]). This layer knows geometry
//! and numerics but no topology.
//!
//! # Form of the calls
//!
//! The algorithms are extensions of the enums of the geometry ([`GeometricAlgorithmsCurve`],
//! [`GeometricAlgorithmsSurface`], [`GeometricAlgorithmsPCurve`], exported in the [`prelude`]), e.g.
//! `curve.intersect_curve(&other, t0, t1, s0, s1, tol)` or `surface.project(point, uv)`; the geometry knows nothing
//! of them. Every extension distinguishes the types with a `match`:
//!
//! - **Without a wildcard.** Every combination is written out, also those computed by the general numerical way (then
//!   the arm calls the general algorithm). For a new type the compiler reports every place that must decide how to
//!   treat it; with a wildcard it would land silently in the slow general path.
//! - **Every unordered pair once.** For operations on two objects of the same class every pair is implemented once,
//!   with the earlier variant of the enum first; the reverse order swaps the arguments and the result (`swapped`), so
//!   that both orders give the same values.
//!
//! # Tolerances
//!
//! The algorithms get tolerances as parameters. They decide with them (crossing, touching or overlapping) but remember
//! nothing; the callers record the decision in the topology and ask every question only once. Where an operation asks
//! the same question of surfaces twice, as the second boolean of a feature asks the pairs of faces the first one asked,
//! it keeps the answers for its own time and that of the operation after it ([`IntersectionAnswers`]).
//!
//! # Preconditions
//!
//! A violated precondition is a bug of the caller; the layer aborts with `assert!` or `panic!` like the geometry
//! below it.
#![cfg_attr(dylint_lib = "float_comparison", deny(float_comparison))]

mod align;
mod answers;
mod blend_build;
#[cfg(test)]
mod blend_fixtures;
mod branch_through;
mod chain_offset;
mod check;
mod corner_round;
mod create;
mod curve_curve;
mod curve_distance;
mod curve_surface;
mod departure;
mod draft;
#[cfg(test)]
mod draft_tests;
mod enclosed_surface;
mod fair_net;
mod fewest_spans;
#[cfg(test)]
mod fitted_between_tests;
mod flatten;
mod flattening;
mod freeform;
mod freeform_deviation;
mod freeform_edits;
#[cfg(test)]
mod freeform_tests;
mod image;
#[cfg(test)]
mod image_tests;
#[cfg(test)]
mod imported_edge_tests;
mod line_crossing;
#[cfg(test)]
mod lying_tests;
mod march;
mod meeting;
mod meownurbs;
mod net_search;
mod offset;
mod overlay;
mod passing_count;
mod patch_tree;
mod planar_loop;
mod plane_crossing;
mod rebuild;
mod result;
mod sample;
mod screw_section;
mod smooth;
mod spine;
mod square_lattice;
mod surface_axial;
mod surface_crest;
mod surface_distance;
mod surface_lift;
mod surface_offset;
mod surface_relation;
mod surface_special;
mod surface_straight;
mod surface_surface;
mod surface_sweep;
#[cfg(test)]
mod surface_test_support;
mod surface_traced;
mod swept_path;
#[cfg(test)]
mod touching_tests;
mod traced;
mod triangle_mesh;
mod triangulation;

pub use align::LoopPiece;
pub use answers::{CurveQuestion, IntersectionAnswers, SharedSurfaces};
pub use blend_build::{
    BLEND_MARCH_HALVINGS, BallAlong, BlendRidge, ContactContinuation, ContactCrossing, ContactPath, ContactWay,
    CurvatureBounds, ExposedSection, FittedCurvatureStrip, GeometricAlgorithmsBlendBuild,
    GeometricAlgorithmsBlendSurface, GeometricAlgorithmsBlended, GeometricAlgorithmsCurvatureStrip, OnTheWay, Room,
    RowsBeyond, SectionCurve, SectionStep, SectionWalk, SoughtContact, SupportSearch, WalkDirection, WalkEnd,
    run_out_opening,
};
pub use chain_offset::{ChainOffsetError, Join, MovedFrom, MovedPiece};
pub use check::{GeometricAlgorithmsSurfaceCurve, UnverifiedClearance};
pub use corner_round::{CornerRound, CornerRoundError};
pub use create::{Extruded, GuidedEnd, Lofted, Revolved, SweptAlong, guided_loft, loft, reference_section};
pub use curve_curve::{PreparedPCurve, Zone};
pub use curve_distance::{CurveFoot, PreparedCurve};
pub use departure::{GeometricAlgorithmsSurfaceGraph, SpringZone};
pub use draft::{Draft, DraftRefusal};
pub use enclosed_surface::EnclosedSurface;
pub use fewest_spans::{LineFit, LineSpans, SpanWish, fewest_spans, line_fit};
pub use flatten::Flattened;
pub use flattening::{
    ANGLE_DISTANCE_RATIO, ANGLE_HALVINGS, Bending, BentFlat, CUT_TOLERANCE, FLATTENINGS_KEPT, FacesMetric,
    FlatCrossing, FlatCurve, FlatImage, FlatJoin, FlatLane, FlatOrigin, FlatPatch, FlatPath, FlatPiece, FlatPlace,
    Flattening, FlatteningError, JOIN_PARTS, LaidMesh, LargestChange, METRIC_FADE_SHARE, PROBE_DEPTH, PROBE_OFFSET,
    PartInReach, PiecesError, STRAIN_ACCURACY_SHARE, SWEEP_PARTS, Turns,
};
pub use freeform::{
    CornerTurn, FREEFORM_MAX_ORDER, FreeformBase, FreeformFitError, FreeformInput, FreeformJoint, FreeformPiece,
    NetSpace, OtherSide, SmoothPlanes, freeform_base, freeform_bound, freeform_places, rectangle_place,
};
pub use freeform_deviation::{FreeformDeviation, FreeformDistance};
pub use freeform_edits::{
    EditEntry, EditFrame, EditLayer, EditStroke, EditTransform, EntryReport, Evening, FoldingEdit, FreeformEditError,
    FreeformEdited, FreeformEdits, Mirror, NetMotion, entry_displacements, freeform_edited, freeform_frames,
    freeform_rows,
};
pub use image::CurveImage;
pub use march::IntersectionContinuation;
pub use meeting::{AtDistance, BisectorCurve, CornerLoss, EdgeImage, LiftedCurve, LiftedPoint, MeetingPoint};
pub use meownurbs::{
    Fairing, FillEdge, GuideCurve, Guides, MeowBeside, MeowEdge, MeowEdgeKind, MeowFailure, MeowFill, MeowSource,
    meow_fill, thin_plate_fill,
};
pub use net_search::{NetSearch, NetSearchError, NetWish};
pub use offset::{Foot, OffsetError, OffsetPoint, Offsets};
pub use overlay::{Overlay, OverlayBase, OverlayCorner};
pub use passing_count::passing_count;
pub use planar_loop::{CONTAINMENT_PROBE_DEPTH, PlanarLoop, PlanarPiece, RAY_OVERSHOOT_FACTOR};
pub use pm_geometry::{UnverifiedContact, UnverifiedInterval};
pub use rebuild::{REBUILD_MIN_DEGREE, Rebuild, RebuildError, RebuildMethod, Rebuilt, RebuiltCorner, RebuiltPlace};
pub use result::{
    BranchEnds, BranchGuess, BranchNear, CoincidentRegion, Contact, CurveIntersection, CurveOverlap, CurvePoint,
    CurveSurfaceIntersection, CurveSurfacePoint, CurveSurfaceSection, DistanceCheck, Hints, IntersectionBranch,
    IntersectionError, IntersectionPoint, Lying, Orientation, Origin, PointKind, SearchRegion, SurfaceIntersection,
    UncertainReason, UncertainRegion, Verify,
};
pub use square_lattice::SquareLattice;
pub use surface_distance::PreparedSurface;
pub use surface_offset::{SurfaceOffset, SurfaceOffsetError};
pub use surface_traced::SUBDIVISION_MAX_PAIRS;
pub use swept_path::{PathEnd, RunSections, SweptPath, SweptRun};
pub use traced::{TracedCurve, TracedPCurve, TracedPieces, TracedUvBoxes, TracedUvPoints, TracedUvSegments};
pub use triangle_mesh::TriangleMesh;
pub use triangulation::{Polygon, Sheet, Side, Triangulation, TriangulationError};

use pm_geometry::{
    BlendSection, BlendStart, BlendSupport, BlendSurfaceError, Blended, Carrier, Continuation, Curve, CurveChain,
    CurveContinuation, CurveEval, DomainLimit, Frame, Frame2, Line, NormalSide, NurbsCurve, NurbsSurface, PCurve,
    Plane, SidesMap, Singularity, Surface, SweepMotion,
};
use std::cmp::Ordering;
use std::sync::Arc;

use pm_numerics::{
    Box2, Box3, Comparison, LINEAR_RESOLUTION, SolveError, TARGET_DIVISOR, TENTH, Vec2, Vec3, classify, compare_exact,
};

/// Start values per span (per direction of a span area) for the search of the smallest or largest distance.
///
/// Assumption: the distance of two smooth shapes has only few local extrema on a cubic span, and 8 start values hit
/// every basin. Analytic types have spans of a quarter period (angles) or one span (lengths), on which the distance
/// has at most one extremum of each kind. A spline that turns sharply has basins between two start values: the
/// projections onto a curve and onto a polynomial or rational surface find them by a check of the whole span
/// ([`GeometricAlgorithmsCurve::project`], [`GeometricAlgorithmsSurface::project`]), and the intersection of two curves
/// finds the crossings in them by the stretches between start values that it scans against each other alone
/// ([`GeometricAlgorithmsCurve::intersect_curve`]); every other search over start values misses them.
pub const DISTANCE_SAMPLES: usize = 8;

/// Target of Newton when projecting a point: the residual (C − p) · C′ (or its two components on a surface) below
/// this times the speed |C′| at the start, so the foot is accurate to about this distance along the curve, in mm.
///
/// A thousandth of the linear resolution ([`TARGET_DIVISOR`] below a [`TENTH`] of it), like the target of the corrector
/// of intersection curves: a projection then uses up nothing of a tolerance, and it lies two orders above the spacing
/// of `f64` numbers at the edge of the model space (about 10⁻¹⁰ mm), so that Newton reaches it surely. Depends on the
/// linear resolution and on the model space.
pub const PROJECTION_TARGET: f64 = LINEAR_RESOLUTION / TENTH / TARGET_DIVISOR;

/// By how much nearer than the foot a projection found another place must be for the projection to go on to it, in mm:
/// a tenth ([`TENTH`]) of the linear resolution, below which two places are equally far. A point within it of the curve
/// has its foot. Above the target of the feet themselves ([`PROJECTION_TARGET`]) by two orders, so that what Newton
/// leaves of a foot is no nearer place.
pub const NEARER_FOOT_MARGIN: f64 = LINEAR_RESOLUTION / TENTH;

/// Distance, in tolerances, at which two curves count as separated when the contact at a common point is
/// classified: on each side of the point the curves are followed until they lie this far apart, and the sides of
/// the separation decide between crossing and touching.
///
/// Twice the tolerance, so that a separation within the tolerance (the curves still count as touching there) never
/// decides, and the step there is short enough that no other common point lies between. Depends on nothing else.
pub const CONTACT_PROBE_FACTOR: f64 = 2.0;

/// The extension of the geometric algorithms on [`Curve`]: intersection with another curve, projection, largest
/// distance, and the creation of geometry that needs a decision with a tolerance.
pub trait GeometricAlgorithmsCurve {
    /// Whether the Curve is proved to have signed clearance at least
    /// `minimum` from the support towards `side` throughout `interval`.
    /// A failed bound leaves the question open.
    ///
    /// # Preconditions
    /// The finite interval lies on the Curve. The minimum is finite.
    ///
    /// # Cost
    /// A Taylor piece and a signed level per interval, halving up to
    /// [`pm_geometry::FIT_MAX_SPANS`] intervals at parameter resolution.
    /// Storage for the spans and a stack proportional to subdivision depth.
    fn proves_clearance(
        &self,
        interval: pm_numerics::Range,
        support: pm_geometry::Implicit<'_>,
        side: NormalSide,
        minimum: f64,
    ) -> bool;

    /// The surface the curve sweeps along `vector`, with the curves in its parameter plane of its rims. A plane for a
    /// line, a cylinder where a circle or an ellipse sweeps one within `tol`, otherwise an extrusion, also for a conic
    /// swept within its plane: that surface lies in the plane and is regular wherever the tangent of the conic does
    /// not run along `vector`, which the caller keeps out of the range it uses. See [`Extruded`].
    ///
    /// # Preconditions
    /// `vector` is not zero; a line is not parallel to `vector`; `tol` > 0.
    fn extrude(&self, vector: Vec3, tol: f64) -> Extruded;

    /// The surface the curve sweeps over [t0, t1] turning about `axis` by `angle` (counterclockwise looking against the
    /// direction of the axis), with the curves in its parameter plane of its rims: a plane, cylinder, cone, sphere or
    /// torus where the shape is one within `tol`. See [`Revolved`].
    ///
    /// Takes the range of the curve, which decides which of its arcs is revolved (for a circle that crosses the axis,
    /// a lemon or an apple), and the angle, for the rim of the turned curve; returns the curves of the rims with the
    /// surface, as the extrusion does. A NURBS curve, rational or not, sweeps its NURBS surface of revolution within
    /// [`pm_numerics::FIT_ACCURACY`] ([`pm_geometry::NurbsSurface::revolution`]), with its pole at an end within `tol`
    /// of the axis. An ellipse ending on the axis uses a cubic meridian with the same angles and a pole there
    /// ([`pm_geometry::Ellipse::revolution_at_axis`]). Empty for a failed fit, or for an ellipse off the axis
    /// or a curve on a surface. Their turn is the sweep surface along a circle about the
    /// axis ([`pm_geometry::SweepSurface::along`]), which the caller builds.
    ///
    /// # Preconditions
    /// t0 < t1; 0 < `angle` ≤ 2π; `tol` > 0; the curve over [t0, t1] lies within `tol` in a plane through the axis, or
    /// is a line across the axis ([`GeometricAlgorithmsCurve::is_meridian`]), on one side of the axis and not on it
    /// (its ends may lie on it); a circle crosses the half plane of the curve.
    ///
    /// # Cost
    /// O(1): three evaluations, an arc tangent and a sine and cosine; for a NURBS curve the piece over the range and its
    /// surface of revolution ([`pm_geometry::NurbsSurface::revolution`]). At an elliptical pole, one additional
    /// cubic interpolation along the meridian before the same construction.
    fn revolve(&self, t0: f64, t1: f64, axis: &Line, angle: f64, tol: f64) -> Option<Revolved>;

    /// True if the curve over [t0, t1] lies within `tol` in a plane through `axis` (a meridian plane of the turn about
    /// it), or is a line across the axis, whose turn sweeps the plane it lies in: the curves whose surface of
    /// revolution [`GeometricAlgorithmsCurve::revolve`] builds. A line runs across the axis where its height along it
    /// changes by at most `tol`; a NURBS curve lies in the plane where the control points of its piece do; an ellipse
    /// and a curve on a surface lie in none here.
    ///
    /// # Preconditions
    /// t0 < t1; `axis` has a unit direction; the curve does not lie on the axis.
    ///
    /// # Cost
    /// O(1): three evaluations; for a NURBS curve its piece over the range.
    ///
    /// # Examples
    /// ```
    /// use pm_geometric_algorithms::prelude::*;
    /// use pm_geometry::{Curve, Line};
    /// use pm_numerics::Vec3;
    ///
    /// // About the y axis: a line along y beside it lies in a plane through it, a line along x below it runs across
    /// // it, a line along (1, 1, 0) below it does neither.
    /// let axis = Line::new(Vec3::ZERO, Vec3::Y);
    /// let line = |direction: Vec3| Curve::Line(Line::new(Vec3::new(0.0, 0.0, -1.0), direction));
    /// assert!(line(Vec3::Y).is_meridian(0.0, 1.0, &axis, 1e-9));
    /// assert!(line(Vec3::X).is_meridian(0.0, 1.0, &axis, 1e-9));
    /// let oblique = Vec3::new(1.0, 1.0, 0.0) * (1.0 / 2f64.sqrt());
    /// assert!(!line(oblique).is_meridian(0.0, 1.0, &axis, 1e-9));
    /// ```
    fn is_meridian(&self, t0: f64, t1: f64, axis: &Line, tol: f64) -> bool;

    /// The surface the curve over [t0, t1] sweeps carried by `motion` from the start of the motion, where it lies, to the
    /// parameter `to` of its spine (see [`pm_geometry::SweepSurface`]), with the curves in its parameter plane of its
    /// rims and side lines: a cylinder about a straight spine or a torus about a circular one whose frame lies across
    /// its direction ([`pm_geometry::SweepMotion::lies_across`]) where the curve is a circle in the normal plane with its
    /// centre on the spine within `tol`; for a line carried without twist, a plane along a straight spine (unless the
    /// line runs along it) and, along such a circular spine, the cylinder or the cone its turn about the axis of the
    /// circle gives where the line lies in a plane through that axis on one side of it; by a motion that does not turn
    /// the curve ([`pm_geometry::SweepMotion::translating`]) the extrusion of the curve along a straight spine or of
    /// the spine along a straight curve, and the NURBS surface of two NURBS curves
    /// ([`pm_geometry::NurbsSurface::translational`]); otherwise a sweep surface. See [`SweptAlong`].
    ///
    /// # Parameters
    /// - `t0`: the start of the range of the curve, in whose middle the orientation is read.
    /// - `t1`: the end of that range.
    /// - `motion`: the motion that carries the curve, from the parameter of its spine where the curve lies
    ///   ([`pm_geometry::SweepMotion::at`]).
    /// - `to`: the parameter of the spine where the piece ends; below the start it runs against the parameter of the
    ///   spine.
    /// - `tol`: the distance within which a circle counts as a ring about the spine, in model units.
    ///
    /// # Returns
    /// The surface with the curves of its rims (v = at and v = to) and side lines (u fixed, parameter v).
    ///
    /// # Preconditions
    /// Those of [`pm_geometry::SweepSurface::along`]; t0 ≤ t1; `to` is not the start of the motion; `tol` > 0.
    ///
    /// # Cost
    /// One sweep surface and the first derivatives of it once.
    ///
    /// # Examples
    /// ```
    /// use pm_geometric_algorithms::prelude::*;
    /// use pm_geometry::{Circle, Curve, Frame, Line, Surface, SweepMotion, Twist};
    /// use pm_numerics::Vec3;
    ///
    /// // A ring about a straight spine sweeps a cylinder, whatever the twist.
    /// let spine = Curve::Line(Line::new(Vec3::ZERO, Vec3::Z));
    /// let ring = Curve::Circle(Circle::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame"), 2.0));
    /// let motion = SweepMotion::new(spine, Vec3::X, 0.0, Twist::Rate(0.3));
    /// let s = ring.sweep_along(0.0, 6.0, &motion, 5.0, 1e-6);
    /// assert!(matches!(s.surface, Surface::Cylinder(_)));
    /// ```
    fn sweep_along(&self, t0: f64, t1: f64, motion: &SweepMotion, to: f64, tol: f64) -> SweptAlong;

    /// The curve in the parameter plane of `plane` with the same parameter: exact, because the map into the plane is
    /// affine (an isometry); with the bound of the distance by which the conversion moves the points of the curve
    /// over [t0, t1] onto the plane, at most the linear resolution. The caller carries it into the deviation or the
    /// tolerance of what it builds from the curve: the curve in the plane lies that far from the curve.
    ///
    /// # Preconditions
    /// Over [t0, t1] the curve lies provably in the plane within the linear resolution, as [`Self::in_plane`] decides
    /// it; t0 ≤ t1, both finite.
    fn on_plane(&self, plane: &Plane, t0: f64, t1: f64) -> (PCurve, f64);

    /// The curve in the parameter plane of `plane` with the same parameter and the bound of the distance by which its
    /// points move onto the plane, exact as [`Self::on_plane`], if it lies provably in the plane: if every point of it
    /// lies within the linear resolution of the plane by the decision of the plane
    /// ([`pm_geometry::Curve::height_against`]), so that the conversion is the same curve: a line and a NURBS curve
    /// over [t0, t1], a circle and an ellipse over their whole turn, which the conversion keeps a conic in the plane;
    /// a tilt counts by its lever, the radius of a conic or the range of a line. Empty otherwise: for a curve on a
    /// surface, a curve whose points leave the plane by more than the linear resolution, and one whose distance lies
    /// at the linear resolution, where the decision is not made. Whoever needs a curve in the parameter plane in any
    /// case fits one with [`Self::pcurve_on`] where this is empty.
    ///
    /// # Preconditions
    /// t0 ≤ t1, both finite; the range of a closed curve may be a whole period.
    ///
    /// # Examples
    /// ```
    /// use std::f64::consts::TAU;
    ///
    /// use pm_geometric_algorithms::prelude::*;
    /// use pm_geometry::{Circle, Curve, Frame, Plane};
    /// use pm_numerics::Vec3;
    ///
    /// let plane = Plane::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel"));
    /// // Tilted by 4·10⁻¹¹ with a radius of 16: its points lie 6.4·10⁻¹⁰ off the plane, within the resolution.
    /// let axis = Vec3::new(4e-11, 0.0, 1.0);
    /// let circle = Curve::Circle(Circle::new(Frame::new(Vec3::ZERO, axis, Vec3::X).expect("not parallel"), 16.0));
    /// let (_, shift) = circle.in_plane(&plane, 0.0, TAU).expect("in the plane");
    /// assert!(shift > 6.3e-10 && shift < 6.5e-10);
    /// ```
    fn in_plane(&self, plane: &Plane, t0: f64, t1: f64) -> Option<(PCurve, f64)>;

    /// ½ ∫ C × C′ dt over [t0, t1] for any curve: the closed form where the curve has one
    /// ([`Curve::area_vector`]: a line, a circle, an ellipse, a NURBS curve without weights), otherwise the integral by
    /// adaptive quadrature over the spans of the curve. Projected onto a direction it is the area the ray from the
    /// origin sweeps along the curve seen along that direction; summed over a closed loop, the area the loop encloses
    /// ([`PlanarLoop::signed_area`]).
    ///
    /// # Parameters
    /// - `t0`: the start of the range of the curve.
    /// - `t1`: the end of that range.
    /// - `target`: the accuracy of each component in mm², for a curve without a closed form.
    ///
    /// # Returns
    /// The vector, in mm².
    ///
    /// # Preconditions
    /// t0 ≤ t1, both finite, within the domain of the curve; `target` > 0.
    ///
    /// # Errors
    /// [`SolveError::NotConverged`] where the quadrature of a span does not converge.
    ///
    /// # Cost
    /// O(1) with a closed form; otherwise 15 evaluations of the first derivative per subinterval of the quadrature.
    ///
    /// # Examples
    /// ```
    /// use pm_geometric_algorithms::prelude::*;
    /// use pm_geometry::{Curve, Line};
    /// use pm_numerics::Vec3;
    ///
    /// // From (2, 0, 0) to (2, 3, 0): the triangle with the origin has the area 3, seen from +z.
    /// let line = Curve::Line(Line::new(Vec3::new(2.0, 0.0, 0.0), Vec3::Y));
    /// let swept = line.area_vector_over(0.0, 3.0, 1e-9).expect("a closed form");
    /// assert!((swept.dot(Vec3::Z) - 3.0).abs() < 1e-12);
    /// ```
    fn area_vector_over(&self, t0: f64, t1: f64, target: f64) -> Result<Vec3, SolveError>;

    /// The curve in the parameter plane of `surface` on which the curve lies, over [t0, t1], with the same parameter,
    /// where it has no closed form (e.g. an ellipse on a cylinder): the inverse of the surface at the points of the
    /// curve (on a surface without an inverse in closed form their feet, sought from the point before), unrolled along
    /// it (a periodic coordinate runs on across the seam), fitted until it lies
    /// within [`pm_numerics::FIT_ACCURACY`] in space. At a pole at an end of the range the longitude is the limit along
    /// the curve. `closed`: the range is one period of the curve, and the result is periodic with the winding of the
    /// unrolled coordinates over it. With the largest deviation of the fit, measured in space. The fit is that of the
    /// surface ([`pm_geometry::Surface::fit_pcurve`]), which holds the curve in the domain of the surface, at a pole.
    ///
    /// # Preconditions
    /// The curve lies on the surface within the linear resolution over the range (a curve beside it gets the curve of
    /// the feet of its points, whose distance the caller measures) and passes through no pole of it inside the range;
    /// the range is finite, and one period of the curve if `closed`.
    ///
    /// # Errors
    /// [`IntersectionError::NotConverged`] if the fit does not reach its accuracy.
    ///
    /// # Cost
    /// A table of the inverse at [`pm_geometry::FIT_SAMPLES_PER_SPAN`] places per span of the curve, refined where it
    /// turns fast, and the fit: a few rounds of least squares with the inverse at twice as many places per span.
    fn pcurve_on(&self, surface: &Surface, t0: f64, t1: f64, closed: bool) -> Result<(PCurve, f64), IntersectionError>;

    /// The curve in the parameter plane of `surface` as [`GeometricAlgorithmsCurve::pcurve_on`] gives it over an open
    /// range, begun at a place that is known: the point at `t0` is sought from `near` instead of over the whole
    /// surface. A periodic coordinate begins in the turn nearest to `near`.
    ///
    /// # Parameters
    /// - `surface`: the surface the curve lies on.
    /// - `t0`: the start of the range of the curve.
    /// - `t1`: the end of that range.
    /// - `near`: the (u, v) of a place of the surface near the point at `t0`, such as that of a vertex the curve
    ///   begins at or beside.
    ///
    /// # Returns
    /// The curve with the parameter of this one, and the largest deviation of the fit in mm.
    ///
    /// # Preconditions
    /// Those of [`GeometricAlgorithmsCurve::pcurve_on`]; the nearest point of the surface to the point at `t0` is the
    /// one Newton reaches from `near`.
    ///
    /// # Errors
    /// Those of [`GeometricAlgorithmsCurve::pcurve_on`].
    ///
    /// # Cost
    /// That of [`GeometricAlgorithmsCurve::pcurve_on`] without the search for the first point, which on a surface
    /// without an inverse in closed form asks the boxes of all its span areas. Only where Newton does not converge from
    /// `near` the surface is searched all the same.
    ///
    /// # Examples
    /// ```
    /// use pm_geometric_algorithms::prelude::*;
    /// use pm_geometry::{Curve, Cylinder, Frame, Line, PCurveEval, Surface};
    /// use pm_numerics::{Vec2, Vec3};
    /// use std::f64::consts::TAU;
    ///
    /// // A ruling of a cylinder about z at u = 0, begun at a place in its second turn.
    /// let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    /// let around = Surface::Cylinder(Cylinder::new(frame, 2.0));
    /// let ruling = Curve::Line(Line::new(Vec3::new(2.0, 0.0, 0.0), Vec3::Z));
    /// let near = Vec2::new(TAU + 0.1, 0.0);
    /// let (on_it, deviation) = ruling.pcurve_on_from(&around, 0.0, 5.0, near).expect("it lies on the cylinder");
    /// assert!((on_it.eval(5.0) - Vec2::new(TAU, 5.0)).length() < 1e-9 && deviation < 1e-9);
    /// ```
    fn pcurve_on_from(
        &self,
        surface: &Surface,
        t0: f64,
        t1: f64,
        near: Vec2,
    ) -> Result<(PCurve, f64), IntersectionError>;

    /// The curve over [t0, t1] as a cubic NURBS curve with the same parameter, fitted until it lies within
    /// [`pm_numerics::FIT_ACCURACY`] of the curve in space ([`pm_geometry::Nurbs::fit`]); with `closed` periodic over
    /// the range ([`pm_geometry::Nurbs::fit_closed`]). With the largest deviation measured. For a curve that has no
    /// form where it goes, e.g. a curve on a surface written to a file. The fit starts at the breaks of
    /// [`GeometricAlgorithmsCurve::pcurve_on`]: the spans of the curve, without one shorter in space than the accuracy.
    ///
    /// # Parameters
    /// - `t0`: the start of the range fitted.
    /// - `t1`: its end.
    /// - `closed`: the range is one period after which the curve repeats ([`CurveEval::repeat`]); the fit is then
    ///   periodic, so that it runs on across t1 as the curve does.
    ///
    /// # Returns
    /// The NURBS curve, its knots over [t0, t1], and the largest deviation measured.
    ///
    /// # Preconditions
    /// t0 < t1, both finite; the curve is defined over the range; with `closed`, the curve repeats after t1 − t0.
    ///
    /// # Errors
    /// [`IntersectionError::NotConverged`] at the middle of the range if the fit does not reach its accuracy.
    ///
    /// # Cost
    /// The spans of the curve and a few rounds of least squares with the curve at
    /// 2 · [`pm_geometry::FIT_SAMPLES_PER_SPAN`] places per span.
    ///
    /// # Examples
    /// ```
    /// use std::sync::Arc;
    ///
    /// use pm_geometric_algorithms::prelude::*;
    /// use pm_geometry::{Curve, CurveEval, Cylinder, Frame, NurbsCurve2, PCurve, Surface, SurfaceCurve};
    /// use pm_numerics::{FIT_ACCURACY, Vec2, Vec3};
    ///
    /// // A helix as a curve on a cylinder: a line in its parameter plane, no form in space but its points.
    /// let cylinder = Surface::Cylinder(Cylinder::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("frame"), 5.0));
    /// let line = NurbsCurve2::from_c2_quintics(
    ///     &[0.0, 1.0],
    ///     &[std::array::from_fn(|k| Vec2::new(k as f64, 0.6 * k as f64))],
    ///     None,
    /// )
    /// .expect("regular");
    /// let helix = Curve::Surface(Arc::new(SurfaceCurve::new(cylinder, PCurve::Nurbs2(Arc::new(line)))));
    /// let (fitted, error) = helix.fitted(0.0, 1.0, false).expect("a smooth curve");
    /// assert!(error <= FIT_ACCURACY);
    /// assert!(fitted.eval(0.3).dist(helix.eval(0.3)) < 2.0 * FIT_ACCURACY);
    /// ```
    fn fitted(&self, t0: f64, t1: f64, closed: bool) -> Result<(NurbsCurve, f64), IntersectionError>;

    /// The spine of a sweep along the curve over [t0, t1]: the curve a sweep carries a profile along in its place, one
    /// rule for every sweep. The curve itself where it has its fourth and fifth derivatives in closed form
    /// ([`Curve::has_higher_derivatives`]), which the frame of the sweep needs, with the deviation 0; otherwise (a
    /// curve on a surface that is no straight line in the parameter plane of a cylinder or a cone, a helix, a circle or
    /// a generator) its fit in space with the same parameter, within [`pm_numerics::FIT_ACCURACY`] of it at the places
    /// of measurement and [`pm_geometry::FIT_TRUE_ACCURACY`] between them: with `closed` periodic over the range,
    /// otherwise with the point and the first derivative of the curve held at both ends
    /// ([`pm_geometry::Nurbs::fit_with_ends`]), so that the spine starts and ends as the curve does and meets its
    /// neighbours in a chain as the curve does. With the deviation measured.
    ///
    /// Who carries the deviation: the sweep builds every Face, Edge and Vertex it makes on the one spine, so they agree
    /// with each other exactly; they lie within the deviation of where the curve would put them, which is below the
    /// linear resolution, the least tolerance of an Edge and a Vertex. A point of the profile at a distance from the
    /// spine moves as well by that distance times the angle by which the frame of the fit turns away from that of the
    /// curve: a deviation of the shape, the same for every Face of the sweep.
    ///
    /// # Parameters
    /// - `t0`: the start of the range of the sweep.
    /// - `t1`: its end.
    /// - `closed`: the range is one period after which the curve repeats, a closed path of a single curve.
    ///
    /// # Returns
    /// The spine, with the same parameter over [t0, t1], and its largest deviation from the curve measured.
    ///
    /// # Preconditions
    /// t0 < t1, both finite; the curve is defined and regular over the range; with `closed`, the curve repeats after
    /// t1 − t0.
    ///
    /// # Errors
    /// [`IntersectionError::NotConverged`] at the middle of the range if the fit does not reach its accuracy.
    ///
    /// # Cost
    /// A clone of the curve where it is its own spine (a pointer for a NURBS curve), otherwise the fit of
    /// [`GeometricAlgorithmsCurve::fitted`] and the first derivative at both ends.
    ///
    /// # Examples
    /// ```
    /// use std::sync::Arc;
    ///
    /// use pm_geometric_algorithms::prelude::*;
    /// use pm_geometry::{
    ///     Circle, Curve, CurveEval, ExtrusionSurface, Frame, Line2, OffsetSurface, PCurve, Surface, SurfaceCurve,
    /// };
    /// use pm_numerics::{FIT_ACCURACY, Vec2, Vec3};
    ///
    /// // A diagonal on the offset of an extruded circle: a curve on a procedural surface, taken by its fit.
    /// let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    /// let base = Surface::Extrusion(Arc::new(ExtrusionSurface::new(Curve::Circle(Circle::new(frame, 2.0)), Vec3::Z)));
    /// let offset = Surface::Offset(Arc::new(OffsetSurface::on(base, 0.5).expect("an offset")));
    /// let diagonal = PCurve::Line2(Line2::new(Vec2::ZERO, Vec2::new(1.0, 1.0)));
    /// let curve = Curve::Surface(Arc::new(SurfaceCurve::new(offset, diagonal)));
    /// let (spine, error) = curve.spine(0.0, 1.0, false).expect("a smooth curve");
    /// assert!(!curve.has_higher_derivatives() && spine.has_higher_derivatives() && error <= FIT_ACCURACY);
    /// assert!(spine.eval(0.0).dist(curve.eval(0.0)) < 1e-12);
    /// assert!(spine.derivative(1.0).dist(curve.derivative(1.0)) < 1e-12);
    /// ```
    fn spine(&self, t0: f64, t1: f64, closed: bool) -> Result<(Curve, f64), IntersectionError>;

    /// The curve over [t0, t1] moved along the unit vector `direction` onto `plane`, which `direction` leaves: its
    /// exact image where it has one ([`Curve::projected_along`]), else the image of its fit in space with the same
    /// parameter, the point and the first derivative of the curve held at both ends, so that the images of curves in
    /// a chain meet as the curves do (as the spine does, [`GeometricAlgorithmsCurve::spine`]): for a curve on a
    /// surface, a conic whose plane holds `direction`, and a NURBS curve whose exact image is not provably regular.
    /// The one rule for whoever reads curves over a plane along a direction, e.g. a projected curve and the extrusion
    /// of curves that lie in no plane.
    ///
    /// # Returns
    /// The image with the map of the parameter and its deviation ([`CurveImage`]); none where the image of the fit is
    /// not provably regular either.
    ///
    /// # Preconditions
    /// t0 < t1, both finite; `direction` is a unit vector that leaves the plane; no tangent of the curve over the
    /// range runs along `direction` (a line along it has no image).
    ///
    /// # Errors
    /// [`IntersectionError::NotConverged`] at the middle of the range if the fit does not reach its accuracy.
    ///
    /// # Cost
    /// That of [`Curve::projected_along`] for a curve with an exact image; otherwise the fit of
    /// [`GeometricAlgorithmsCurve::fitted`] and the image of the fit, O(control points) and one allocation.
    ///
    /// # Examples
    /// ```
    /// use std::sync::Arc;
    ///
    /// use pm_geometric_algorithms::prelude::*;
    /// use pm_geometry::{Curve, CurveEval, Cylinder, Frame, NurbsCurve2, PCurve, Plane, Surface, SurfaceCurve};
    /// use pm_numerics::{FIT_ACCURACY, Vec2, Vec3};
    ///
    /// // A helix on a cylinder about z, moved along z onto the plane z = 0: an arc of the circle of the cylinder,
    /// // taken of the fit of the helix, which has no exact image.
    /// let cylinder = Surface::Cylinder(Cylinder::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("frame"), 5.0));
    /// let line = NurbsCurve2::from_c2_quintics(
    ///     &[0.0, 1.0],
    ///     &[std::array::from_fn(|k| Vec2::new(k as f64, 0.6 * k as f64))],
    ///     None,
    /// )
    /// .expect("regular");
    /// let helix = Curve::Surface(Arc::new(SurfaceCurve::new(cylinder, PCurve::Nurbs2(Arc::new(line)))));
    /// let plane = Plane::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("frame"));
    /// let image = helix.image_along(0.0, 1.0, Vec3::Z, &plane).expect("a smooth curve").expect("a regular image");
    /// assert!(image.deviation > 0.0 && image.deviation <= FIT_ACCURACY);
    /// let p = helix.eval(0.3);
    /// assert!(image.curve.eval(image.at(0.3)).dist(Vec3::new(p.x, p.y, 0.0)) <= 2.0 * FIT_ACCURACY);
    /// ```
    fn image_along(
        &self,
        t0: f64,
        t1: f64,
        direction: Vec3,
        plane: &Plane,
    ) -> Result<Option<CurveImage>, IntersectionError>;

    /// The curve of this curve on `surface` over `range` = [t0, t1] that continues `pcurve`, a curve of it on the
    /// surface that holds at `at` (the curve of a lane, at the end of its edge from which the range reaches beyond it):
    /// `pcurve` itself where it lies in the domain of the surface ([`pm_geometry::Surface::holds_pcurve`]) and within
    /// `tol` of the curve over the whole range as [`Self::deviation_on_surface`] measures it (an exact curve, which is
    /// defined beyond its edge), otherwise the fit of [`Self::pcurve_on`] over the range (a fitted curve holds only
    /// over the range it was fitted over, and the data of an intersection end where they end, before the range of a
    /// curve continued beyond them), moved by whole periods of the surface to where `pcurve` lies at `at`. With its
    /// deviation as [`Self::deviation_on_surface`] measures it.
    ///
    /// The result lies in the domain of the surface. Where `at` is a pole and the range lies beyond it, `pcurve` runs on
    /// out of the domain (a meridian beyond v = π/2), and the curve leaves the pole on the other side of it, half a
    /// turn on: the curve of a great circle there is the exact meridian, that of any other curve fitted.
    ///
    /// # Preconditions
    /// Those of [`Self::pcurve_on`] for an open range; t0 ≤ `at` ≤ t1; `tol` ≥ 0.
    ///
    /// # Errors
    /// [`IntersectionError::NotConverged`] if the fit does not reach its accuracy, and where the range runs past a pole
    /// of the surface or beyond another end of it: no one curve of the parameter plane passes a pole.
    ///
    /// # Cost
    /// The measure of [`Self::deviation_on_surface`]; where it exceeds `tol`, the fit of [`Self::pcurve_on`] and the
    /// measure once more.
    fn continued_pcurve(
        &self,
        surface: &Surface,
        pcurve: &PCurve,
        range: (f64, f64),
        at: f64,
        tol: f64,
    ) -> Result<(PCurve, f64), IntersectionError>;

    /// The parameters strictly inside (t0, t1) at which the curve, which lies on `surface`, runs through a pole of it
    /// ([`pm_geometry::SurfaceEval::poles`]: of a sphere, the apex of a cone), ascending: where the nearest point of the
    /// curve to the pole lies within `tol` of it, and no end of the range does. There the curve has to be split, since
    /// no one curve of the parameter plane passes a pole.
    ///
    /// # Preconditions
    /// Those of [`Self::project`]; `tol` ≥ 0. The range is no longer than one period of the curve: of two passages
    /// through one pole only the nearer is found.
    ///
    /// # Cost
    /// None on a surface without poles; otherwise a projection per pole.
    ///
    /// # Examples
    /// ```
    /// use std::f64::consts::FRAC_PI_2;
    ///
    /// use pm_geometric_algorithms::prelude::*;
    /// use pm_geometry::{Circle, Curve, Frame, Sphere, Surface};
    /// use pm_numerics::Vec3;
    ///
    /// let sphere = Surface::Sphere(Sphere::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel"), 10.0));
    /// // The great circle from +x over the north pole.
    /// let circle = Curve::Circle(Circle::new(Frame::new(Vec3::ZERO, -Vec3::Y, Vec3::X).expect("not parallel"), 10.0));
    /// let passed = circle.poles_passed(&sphere, 0.0, 3.0, 1e-5);
    /// assert!(passed.len() == 1 && (passed[0] - FRAC_PI_2).abs() < 1e-9);
    /// assert!(circle.poles_passed(&sphere, 0.0, FRAC_PI_2, 1e-5).is_empty(), "it ends there");
    /// ```
    fn poles_passed(&self, surface: &Surface, t0: f64, t1: f64, tol: f64) -> Vec<f64>;

    /// The box in the parameter plane of `surface` (one with an inverse, as for [`Self::pcurve_on`]) of its points
    /// within `reach` of the curve over [t0, t1]: the box of the curve unrolled along it as [`Self::pcurve_on`] unrolls
    /// it (its table of the inverse, without the fit) with the tops of the parabolas through its samples, grown in u
    /// and in v by `reach` over the smallest length of a unit step of the surface in that direction at the samples of
    /// the table ([`Surface::parameter_reach`]). Where the curve runs on the surface, e.g. the range of a search near
    /// it. Not a bound: the top of a parabola is an estimate, and the length of a step may be smaller elsewhere; at a
    /// pole (a step of length zero) the box grows by the width of the surface in that direction, and is unbounded in a
    /// periodic one.
    ///
    /// The box grows only within the range the definition of the surface gives (the knots of a NURBS surface, the
    /// sections of a loft, the data of a blend surface, the profile of an extrusion): beyond it the surface has no
    /// points of its own, only its continuation, and the curve itself stays in the box wherever it runs.
    ///
    /// # Preconditions
    /// As for [`Self::pcurve_on`]; `reach` ≥ 0.
    ///
    /// # Errors
    /// [`IntersectionError::NotConverged`] if the inverse cannot be followed along the curve.
    ///
    /// # Cost
    /// The table of [`Self::pcurve_on`] (the inverse at [`pm_geometry::FIT_SAMPLES_PER_SPAN`] places per span of the
    /// curve, refined where it turns fast) and the first derivatives of the surface at its samples.
    fn uv_box_on(&self, surface: &Surface, t0: f64, t1: f64, reach: f64) -> Result<Box2, IntersectionError>;

    /// The nearest point of the curve over [t0, t1] to `point`: (t, distance). Analytic types in closed form; in
    /// general [`DISTANCE_SAMPLES`] start values per span and Newton on the derivative of the squared distance from
    /// the local minima among them, the ends as candidates. The result is the smallest minimum, on equal distances the
    /// one with the smallest parameter, so that it does not depend on any order. The spans near the point are then
    /// asked for a place nearer by more than [`NEARER_FOOT_MARGIN`], which leads to its foot: on a NURBS curve the hull
    /// of the squared distance proves that there is none, so that a point of the curve is its own foot however the
    /// curve turns; on a curve on a surface the cubic pieces through the start values show it, up to what they stray
    /// from the curve (by the fourth power of the step between two start values). On a circle the foot of a point off
    /// its axis is the direction of the point about the centre, also for a point outside the plane of the circle.
    ///
    /// The one public way to project a point onto a curve; the closed forms, the general way and the projection
    /// continued from a nearby foot behind it stay private to this crate.
    ///
    /// # Parameters
    /// - `point`: the point to project.
    /// - `t0`: the start of the range of the curve the foot lies in; a foot beyond the range is the nearer end.
    /// - `t1`: the end of that range.
    ///
    /// # Returns
    /// The parameter of the foot in [t0, t1] and the distance of `point` from the curve there.
    ///
    /// # Preconditions
    /// t0 ≤ t1; the range is finite unless the curve is a line.
    ///
    /// # Cost
    /// O(1) for line and circle; otherwise a box per span, and for the spans whose box comes within the distance
    /// [`DISTANCE_SAMPLES`] evaluations, usually one Newton solve and the check, a few operations per coefficient of
    /// the squared distance; the allocations of the spans and of what the visited ones keep.
    ///
    /// # Examples
    /// ```
    /// use std::f64::consts::{FRAC_PI_4, TAU};
    ///
    /// use pm_geometric_algorithms::prelude::*;
    /// use pm_geometry::{Circle, Curve, Ellipse, Frame};
    /// use pm_numerics::{Vec3, sqrt};
    ///
    /// let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    /// // A point above the circle of radius 2, in the direction of 45° about its centre: the foot lies at 45°, at the
    /// // distance of the point from the circle point (√2, √2, 0).
    /// let circle = Curve::Circle(Circle::new(frame, 2.0));
    /// let (t, distance) = circle.project(Vec3::new(3.0, 3.0, 4.0), 0.0, TAU);
    /// assert!((t - FRAC_PI_4).abs() < 1e-12);
    /// let foot = Vec3::new(sqrt(2.0), sqrt(2.0), 0.0);
    /// assert!((distance - Vec3::new(3.0, 3.0, 4.0).dist(foot)).abs() < 1e-12);
    ///
    /// // The general way on an ellipse: a point on its major axis beyond its end has the end as its foot.
    /// let ellipse = Curve::Ellipse(Ellipse::new(frame, 3.0, 1.0));
    /// let (t, distance) = ellipse.project(Vec3::new(5.0, 0.0, 0.0), 0.0, TAU);
    /// assert!(t.abs() < 1e-9 || (t - TAU).abs() < 1e-9);
    /// assert!((distance - 2.0).abs() < 1e-9);
    /// ```
    fn project(&self, point: Vec3, t0: f64, t1: f64) -> (f64, f64);

    /// The foot of `point` on the curve over [t0, t1], found by Newton from `start` alone with the ends as
    /// candidates, with the derivatives of the curve there and how the foot moves with the point ([`CurveFoot`]): the
    /// projection onto a curve near a foot known from before, e.g. in a solver that moves the point a little at a
    /// time. Where Newton finds no minimum of the distance, as from the far side of a circle, the general projection
    /// ([`GeometricAlgorithmsCurve::project`]). A whole period of a periodic curve has no ends: the foot lies wherever
    /// the curve is nearest.
    ///
    /// # Preconditions
    /// t0 ≤ t1, finite; `start` lies in [t0, t1].
    ///
    /// # Cost
    /// Newton from one start value, two evaluations at the ends and one of two derivatives, no allocation; the
    /// general projection where Newton fails.
    ///
    /// # Examples
    /// ```
    /// use std::f64::consts::{FRAC_PI_2, PI};
    ///
    /// use pm_geometric_algorithms::prelude::*;
    /// use pm_geometry::{Circle, Curve, Frame};
    /// use pm_numerics::Vec3;
    ///
    /// // A point outside a circle of radius 2 at 90°: the foot lies at 90°, and moving the point along the tangent by
    /// // one moves the foot by 1 / 4 of a radian (twice the radius away, at half the angular speed).
    /// let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    /// let circle = Curve::Circle(Circle::new(frame, 2.0));
    /// let foot = circle.foot_near(Vec3::new(0.0, 4.0, 0.0), 0.0, PI, 1.0);
    /// assert!((foot.t - FRAC_PI_2).abs() < 1e-12);
    /// assert!((foot.rate.dot(Vec3::new(-1.0, 0.0, 0.0)) - 0.25).abs() < 1e-12);
    /// // Beyond an end the foot is the end, and it stays there.
    /// let end = circle.foot_near(Vec3::new(1.0, -3.0, 0.0), 0.0, PI, 1.0);
    /// assert_eq!((end.t, end.rate), (0.0, Vec3::ZERO));
    /// ```
    fn foot_near(&self, point: Vec3, t0: f64, t1: f64, start: f64) -> CurveFoot;

    /// The affine map s ↦ a·s + b from the parameter of `other` over [s0, s1] to that of this curve over [t0, t1], as
    /// (a, b), if `other` lies on this curve within `tol` there with parameters related so: a line on a line, a circle
    /// on the same circle, e.g. a contact curve of a blend that lies on an edge. The map comes from the projection of
    /// the middle and the ratio of the derivatives there, and is checked at the ends, the quarters and the middle.
    /// Empty if the curves part there, or their parameters are not related affinely.
    ///
    /// # Preconditions
    /// s0 < s1; t0 ≤ t1 as for [`GeometricAlgorithmsCurve::project`]; `tol` > 0.
    ///
    /// # Cost
    /// One projection and five evaluations of each curve.
    fn parameter_map(&self, t0: f64, t1: f64, other: &Curve, s0: f64, s1: f64, tol: f64) -> Option<(f64, f64)>;

    /// How many of `parameters`, in their order, give points of the curve that lie on `other` over [s0, s1] within
    /// `tol`: the run of samples at a corner where the curve meets `other` that belong to the corner. Where two curves
    /// touch at a corner the region between them has no width there, and a sample a hair from the corner (e.g. where
    /// the sampling breaks a circle at a quadrant point) can lie across the other curve within the tolerance; a
    /// polygon through it would cross itself. Whoever builds a polygon of a boundary leaves these samples out; the
    /// samples farther from the corner lie on the side of `other` the boundary decided.
    ///
    /// # Preconditions
    /// s0 ≤ s1, as for [`GeometricAlgorithmsCurve::project`]; `tol` > 0.
    ///
    /// # Cost
    /// A projection onto `other` per parameter up to the first that lies off it, usually one.
    fn leading_on(&self, parameters: impl IntoIterator<Item = f64>, other: &Curve, s0: f64, s1: f64, tol: f64)
    -> usize;

    /// The largest distance of the curve over [t0, t1] from the whole of `other`, measured by the projection of each
    /// point: the start values of [`GeometricAlgorithmsCurve::project`], from each a local maximum. Stops at the first
    /// point farther than `tol`. Not a proof: a deviation narrower than the spacing of the start values whose basin
    /// meets none stays undetected; but deterministic.
    ///
    /// # Preconditions
    /// t0 ≤ t1, finite; `tol` > 0; `other` is a line or a circle, or it has ends: a curve without a closed form is
    /// measured against over its principal range, and one that runs on without an end (a parameter line of a surface
    /// continued beyond its rims) has no finite one. A piece of such a curve is asked with
    /// [`GeometricAlgorithmsCurve::max_distance_to_piece`].
    fn max_distance_to_curve(&self, other: &Curve, t0: f64, t1: f64, tol: f64) -> DistanceCheck;

    /// The largest distance of the curve over [t0, t1] from `other` over [s0, s1], measured as by
    /// [`GeometricAlgorithmsCurve::max_distance_to_curve`] but by the projection onto the range of `other`, its ends
    /// included: whether two pieces of curves lie on each other, where the rest of `other` (e.g. the other side of a
    /// circle) must not count. The gap of a piece that nearly closes is found however narrow it is, where the curve
    /// runs on over it.
    ///
    /// # Preconditions
    /// t0 ≤ t1 and s0 ≤ s1, finite; `tol` > 0.
    ///
    /// # Cost
    /// As [`GeometricAlgorithmsCurve::max_distance_to_curve`], and three projections at the gap of a piece that nearly
    /// closes.
    fn max_distance_to_piece(&self, other: &Curve, t0: f64, t1: f64, s0: f64, s1: f64, tol: f64) -> DistanceCheck;

    /// Intersects the curve over [t0, t1] with `other` over [s0, s1]. `tol` decides between crossing, touching and
    /// overlapping. Closed forms for line × line, line × circle and circle × circle; otherwise the minima of the
    /// distance from start values on both curves. Overlap candidates come from those values and the geometric ends
    /// of the requested ranges, confirmed by the largest distance in both directions.
    ///
    /// # Preconditions
    /// t0 ≤ t1 and s0 ≤ s1, finite; `tol` > 0.
    ///
    /// # Errors
    /// [`IntersectionError::NotConverged`] if a solver finds no point near a candidate.
    fn intersect_curve(
        &self,
        other: &Curve,
        t0: f64,
        t1: f64,
        s0: f64,
        s1: f64,
        tol: f64,
    ) -> Result<CurveIntersection, IntersectionError>;

    /// [`GeometricAlgorithmsCurve::intersect_curve`] of two curves known to lie in a common plane, e.g. the curves of a
    /// sketch: a line or a circle against a curve without a closed form takes the roots and the extrema of the signed
    /// distance of that curve from it, which find two crossings closer than the start values of the general way (a
    /// flat crossing beside a common end, a shallow cut) where the distance without sign shows one minimum.
    ///
    /// # Parameters
    /// - `other`: the other curve.
    /// - `range`: the range of this curve.
    /// - `other_range`: the range of `other`.
    /// - `tol`: the distance within which the curves meet, in mm.
    /// - `normal`: the unit normal of the plane both curves lie in.
    ///
    /// # Returns
    /// The points and the sections as [`GeometricAlgorithmsCurve::intersect_curve`] gives them.
    ///
    /// # Preconditions
    /// Those of [`GeometricAlgorithmsCurve::intersect_curve`]; both curves lie in the plane through any of their
    /// points with the normal `normal`, within the tolerance.
    ///
    /// # Errors
    /// Those of [`GeometricAlgorithmsCurve::intersect_curve`].
    ///
    /// # Cost
    /// That of [`GeometricAlgorithmsCurve::intersect_curve`], the scan of a line or a circle by the signed distance in
    /// place of its start values.
    ///
    /// # Examples
    /// ```
    /// use pm_geometric_algorithms::prelude::*;
    /// use pm_geometry::{Circle, Curve, Frame, Line};
    /// use pm_numerics::Vec3;
    ///
    /// // A line through a circle of radius 2 in the plane z = 0 crosses it twice.
    /// let circle = Curve::Circle(Circle::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame"), 2.0));
    /// let line = Curve::Line(Line::new(Vec3::new(-5.0, 1.0, 0.0), Vec3::X));
    /// let x = line.intersect_curve_in_plane(&circle, (0.0, 10.0), (0.0, std::f64::consts::TAU), 1e-5, Vec3::Z);
    /// assert_eq!(x.expect("converges").points.len(), 2);
    /// ```
    fn intersect_curve_in_plane(
        &self,
        other: &Curve,
        range: (f64, f64),
        other_range: (f64, f64),
        tol: f64,
        normal: Vec3,
    ) -> Result<CurveIntersection, IntersectionError>;

    /// The points where the curve over `range` crosses or touches itself, and the sections where it lies on itself:
    /// the intersection of the curve with itself, without the trivial one of every point with itself.
    ///
    /// # Parameters
    /// - `range`: the range [t0, t1] of the curve.
    /// - `closed`: true if the curve is closed over the range, its end the joint with its start, which is then no
    ///   point where it meets itself.
    /// - `tol`: the distance within which the curve meets itself, in mm.
    /// - `normal`: the unit normal of the plane the curve lies in, to intersect its pieces there
    ///   ([`GeometricAlgorithmsCurve::intersect_curve_in_plane`]); none for a curve in space.
    ///
    /// # Returns
    /// The points with t < s (both parameters of the curve), ascending by t, and the sections with [t0, t1] before
    /// [s0, s1], as [`GeometricAlgorithmsCurve::intersect_curve`] gives them. None for a line, a circle, an ellipse
    /// or a helix whose turns lie apart. A range longer than the period of the curve lies on itself over what it runs
    /// through again. Where the curve turns more sharply than the tolerance, the sides of the turn
    /// lie within it of each other beside the corner: no place where the curve meets itself, if they part from there.
    /// Where they stay on each other up to an end of the curve, or all around a closed one, it lies on itself there.
    ///
    /// # Preconditions
    /// t0 < t1; the curve is regular; with `normal`, the curve lies in a
    /// plane with that normal within the tolerance.
    ///
    /// # Errors
    /// Those of [`GeometricAlgorithmsCurve::intersect_curve`] for a pair of its pieces.
    ///
    /// # Cost
    /// O(1) for a line, a circle, an ellipse and a helix whose turns lie apart. One cone for a NURBS curve whose
    /// control points run forward along one direction ([`pm_geometry::CurveEval::hull_tangent_cone`]). For any other
    /// curve its spans, a tangent cone per span and per halving, and an intersection per pair of pieces whose boxes
    /// meet, each of the spans along which the tangent stays within 40° of one direction, but for two neighbours
    /// without a corner between them, which meet only at their joint; for a sharp turn some 40 tangents to find it, and
    /// per place found a measurement whether the sides of a turn lie on each other there; allocations of the pieces,
    /// their cones and their tree.
    ///
    /// # Examples
    /// ```
    /// use std::sync::Arc;
    ///
    /// use pm_geometric_algorithms::prelude::*;
    /// use pm_geometry::{Curve, KnotVector, Nurbs};
    /// use pm_numerics::Vec3;
    ///
    /// // A cubic with a loop: its control points cross over, so the curve crosses itself once.
    /// let knots = Arc::new(KnotVector::new(3, vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0], false).expect("knots"));
    /// let points = vec![Vec3::new(0.0, 0.0, 0.0), Vec3::new(4.0, 2.0, 0.0), Vec3::new(-1.0, 2.0, 0.0), Vec3::new(3.0, 0.0, 0.0)];
    /// let curve = Curve::Nurbs(Arc::new(Nurbs::new(knots, points, vec![1.0; 4]).expect("a curve")));
    /// let x = curve.self_crossings((0.0, 1.0), false, 1e-5, Some(Vec3::Z)).expect("converges");
    /// assert_eq!(x.points.len(), 1);
    /// assert!(x.points[0].t < x.points[0].s);
    /// ```
    fn self_crossings(
        &self,
        range: (f64, f64),
        closed: bool,
        tol: f64,
        normal: Option<Vec3>,
    ) -> Result<CurveIntersection, IntersectionError>;

    /// [`GeometricAlgorithmsCurve::intersect_curve`], knowing with `beyond` what continues this curve and `other`
    /// (in that order) beyond the ends of their data by their definitions ([`Continuation`]), e.g. the continuations
    /// of two edges. The contact of a common point is decided by the curves along their whole extension: where the
    /// data of a curve end before the curves have parted ([`DomainLimit::EndOfData`]), it is followed along its
    /// continuation; without one (its entry of `beyond` gives none) the curve ends there. Each entry is asked once at
    /// most, and only where a contact is followed across an end of the data of its curve.
    ///
    /// A meeting whose point lies in one of `zones` is left out of the points and not classified: the caller asks for
    /// the meetings away from them (an end vertex of an edge, where the question of the vertex has the meeting). The
    /// candidates within the tolerance of such a meeting are left out with it, as they would be of a reported one.
    ///
    /// # Preconditions
    /// Those of [`GeometricAlgorithmsCurve::intersect_curve`], for the ranges `range` of this curve and `other_range`
    /// of `other`; each entry of `beyond` gives the continuation of its curve.
    ///
    /// # Errors
    /// Those of [`GeometricAlgorithmsCurve::intersect_curve`].
    ///
    /// # Cost
    /// That of [`GeometricAlgorithmsCurve::intersect_curve`]; where a contact is followed across an end of the data,
    /// the pieces of the continuation it asks for.
    fn intersect_curve_knowing(
        &self,
        other: &Curve,
        range: (f64, f64),
        other_range: (f64, f64),
        tol: f64,
        beyond: [&dyn Fn() -> Option<Arc<dyn Continuation>>; 2],
        zones: &[Zone],
    ) -> Result<CurveIntersection, IntersectionError>;

    /// Where the curve over `range` comes closest to `other` over `other_range`, if it comes within `within` of it:
    /// the parameter on this curve, the one on `other` and their distance; the ends of both ranges count. Empty if
    /// the curves stay farther apart than `within` everywhere. E.g. where a contact curve passes nearest to an edge,
    /// to tell a touch from a crossing.
    ///
    /// # Preconditions
    /// Both ranges ascend and are finite; `within` > 0.
    ///
    /// # Errors
    /// [`IntersectionError::NotConverged`] if a root search fails (only for values that are not numbers).
    ///
    /// # Cost
    /// The scans of the general intersection in both directions with `within` as the tolerance: only the spans of
    /// each curve that come within `within` of the other are sampled.
    fn closest_approach(
        &self,
        range: (f64, f64),
        other: &Curve,
        other_range: (f64, f64),
        within: f64,
    ) -> Result<Option<(f64, f64, f64)>, IntersectionError>;

    /// Where the curve over `range` and `other` over `other_range` meet within `within` next to where both are followed
    /// from, the parameters `at` on this curve and on `other`: the meeting with the shortest way to it along chords, at
    /// the place of it where they come closest. The parameters on both and their distance; empty where they do not meet.
    /// Two curves that run close beside each other may cross more than once; which crossing is the one sought is told
    /// by where they come from, not by which is the most exact.
    ///
    /// # Preconditions
    /// Those of [`GeometricAlgorithmsCurve::closest_approach`]; both curves are defined at `at`.
    ///
    /// # Errors
    /// Those of [`GeometricAlgorithmsCurve::closest_approach`].
    ///
    /// # Cost
    /// That of [`GeometricAlgorithmsCurve::closest_approach`] and a few evaluations per meeting.
    fn meeting_near(
        &self,
        range: (f64, f64),
        other: &Curve,
        other_range: (f64, f64),
        within: f64,
        at: (f64, f64),
    ) -> Result<Option<(f64, f64, f64)>, IntersectionError>;

    /// Intersects the curve over [t0, t1] with `surface` over the parameter range `uv`. `tol` decides between
    /// piercing, touching and lying on the surface. Closed forms for a line or a conic against a plane, a line against
    /// a cylinder, and a curve against a cylinder or an extrusion when it lies in a plane perpendicular to their
    /// direction or is a line along it; otherwise the general way: against a surface with a signed distance, for a
    /// curve with Taylor pieces, the band of the curve within the tolerance of the surface, decided by enclosures (a
    /// crossing, a touch where the second derivative of the distance is proven not to vanish, a section otherwise);
    /// else the signed distance at start values, whose section is the whole range. Every point and section says how
    /// it was decided ([`crate::Origin`]). Points whose foot lies outside `uv` are dropped; sections are not clipped to
    /// `uv` (their curve in the parameter plane holds over the whole section, and the caller trims them). A section
    /// without a closed form has its curve in the parameter plane fitted ([`GeometricAlgorithmsCurve::pcurve_on`]), with
    /// the deviation of the fit in its deviation.
    ///
    /// # Parameters
    /// - `surface`: the surface to intersect with.
    /// - `t0`: the start of the range of the curve.
    /// - `t1`: the end of the range of the curve.
    /// - `uv`: the parameter range of the surface; points whose foot lies outside it are dropped.
    /// - `tol`: the distance within which the curve counts as on the surface, in model units.
    ///
    /// # Returns
    /// The points where the curve pierces or touches the surface, ascending by t, and the sections where it lies on
    /// the surface, ascending by their start.
    ///
    /// # Preconditions
    /// t0 ≤ t1, finite; `uv` is not empty, and bounded in u for an extrusion whose profile is not periodic; `tol` > 0.
    ///
    /// # Errors
    /// [`IntersectionError::NotConverged`] if a root search fails (only for values that are not numbers), or where the
    /// enclosures of the band cannot decide a piece of the curve at the minimum size of a node, at its middle;
    /// [`IntersectionError::NotConverged`] also if the fit of a section does not reach its accuracy;
    /// [`IntersectionError::Unsupported`] for a section whose projection collapses to a point (a perpendicular segment
    /// wholly inside a plane's tolerance band).
    ///
    /// # Cost
    /// O(1) for the closed forms (a curve × curve intersection for the cross sections); otherwise
    /// O(spans · [`DISTANCE_SAMPLES`]) projections onto the surface and a root search per point, and the fit of a
    /// section.
    ///
    /// # Examples
    /// ```
    /// use std::f64::consts::TAU;
    ///
    /// use pm_geometric_algorithms::prelude::*;
    /// use pm_geometry::{Curve, Cylinder, Frame, Line, Surface};
    /// use pm_numerics::{Box2, LINEAR_RESOLUTION, Vec2, Vec3};
    ///
    /// // The x axis through a cylinder of radius 5 about the z axis: it pierces at x = ±5.
    /// let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    /// let cylinder = Surface::Cylinder(Cylinder::new(frame, 5.0));
    /// let line = Curve::Line(Line::new(Vec3::new(-10.0, 0.0, 0.0), Vec3::X));
    /// let uv = Box2::new(Vec2::new(0.0, -10.0), Vec2::new(TAU, 10.0));
    ///
    /// let hits = line
    ///     .intersect_surface(&cylinder, 0.0, 20.0, uv, LINEAR_RESOLUTION)
    ///     .expect("a closed form applies");
    /// assert_eq!(hits.points.len(), 2);
    /// assert!(hits.sections.is_empty());
    /// ```
    fn intersect_surface(
        &self,
        surface: &Surface,
        t0: f64,
        t1: f64,
        uv: Box2,
        tol: f64,
    ) -> Result<CurveSurfaceIntersection, IntersectionError>;

    /// [`GeometricAlgorithmsCurve::intersect_surface`], knowing more of the curve than its data: besides the carriers
    /// of the curve itself ([`Curve::carriers`]) the surfaces `known` it lies on with its curves there, e.g. the faces
    /// of the lanes of an edge with the curves of the lanes; and with `beyond` what continues it beyond the ends of
    /// its data by its definition ([`Continuation`]), e.g. the continuation of an edge.
    ///
    /// Where the general way would decide, a carrier whose surface is `surface` with its parameters moved
    /// ([`Surface::parameter_shift_onto`]) gives the section of the whole range with its curve moved onto `surface`
    /// (and by whole periods to where the fit of the general way starts), if the curve lies within `tol` of that curve
    /// at the start values of the general way: the same section as the general way within the tolerance, without the
    /// probes and the fit. The closed forms stay as they are.
    ///
    /// The contact of a point is decided by the curve along its whole extension. Where the data of the curve end
    /// before it has left the surface ([`DomainLimit::EndOfData`]), it is followed along its continuation; without
    /// one (`beyond` gives none) the curve ends there, and the point counts as piercing. `beyond` is asked once at
    /// most, and only where a contact is followed across an end of the data.
    ///
    /// # Preconditions
    /// Those of [`GeometricAlgorithmsCurve::intersect_surface`], for the range `range` of the curve; the curve of each
    /// carrier in `known` is defined over that range at the parameter of the curve; `beyond` gives the continuation
    /// of this curve.
    ///
    /// # Errors
    /// Those of [`GeometricAlgorithmsCurve::intersect_surface`].
    ///
    /// # Cost
    /// Per carrier a comparison of the surfaces; for the first one that `surface` shifts onto, one evaluation of the
    /// curve, of the curve of the carrier and of the surface per start value. Otherwise that of
    /// [`GeometricAlgorithmsCurve::intersect_surface`]; where a contact is followed across an end of the data, the
    /// pieces of the continuation it asks for.
    fn intersect_surface_knowing(
        &self,
        surface: &Surface,
        range: (f64, f64),
        uv: Box2,
        tol: f64,
        known: &[Carrier<'_>],
        beyond: &dyn Fn() -> Option<Arc<dyn Continuation>>,
    ) -> Result<CurveSurfaceIntersection, IntersectionError>;

    /// The curve beyond `from`, an end of the range it is used over, up to `target`, as the intersection of the
    /// surfaces of `carriers` it lies on, with its curves in their parameter planes. Where the curve and the curves of
    /// both carriers go on up to the target (a closed form, a NURBS curve continued at that end), they are the answer
    /// and nothing is intersected; a curve of a carrier that would go on only along the extension of a NURBS beyond its
    /// knots (a fit, which holds only over the range it was fitted over) is held over the range again, kept where it
    /// lies on its surface within [`pm_numerics::FIT_ACCURACY`] and fitted otherwise. Where the curve is the data of a
    /// branch of an intersection that end at the end of their data ([`DomainLimit::EndOfData`]) before the target, the
    /// answer is data of their own from that end of the data to the target, traced with the 2-jet of the three curves
    /// there as the first node (see the module `march`); the same question gives the same values. Either way the answer
    /// lies on both surfaces over its whole range.
    ///
    /// # Preconditions
    /// The curve lies on the surfaces of `carriers` with their curves at its parameter; `target` lies beyond `from` by
    /// more than the parameter resolution; the curve and the curves of both carriers are evaluated at `from`
    /// ([`CurveEval::evaluated_at`], the held ranges of the curves in the parameter planes).
    ///
    /// # Errors
    /// The reason why the curve or a curve of a carrier ends before the target where that end is not the end of data
    /// of an intersection (a pole, a singular point, a NURBS that is not surely regular beyond its knots); the reason
    /// why the intersection traced from the end of the data does not reach the target (the range of a surface ends,
    /// the surfaces stop meeting or touch: [`DomainLimit::Singular`]); [`DomainLimit::Singular`] where a curve of a
    /// carrier cannot be fitted over the range. Never a shorter continuation.
    ///
    /// # Cost
    /// O(1) where the curves go on as they are; a fit per curve of a carrier held again; otherwise tracing from the end
    /// of the data to the target, about 0.3 KB per node of the data built.
    fn continued_on(
        &self,
        carriers: [&Carrier<'_>; 2],
        from: f64,
        target: f64,
    ) -> Result<CurveContinuation, DomainLimit>;

    /// Trace the intersection of two carriers from `from`, following the sense of this Curve for increasing
    /// parameters. Returns only the new interval with its two PCurves in carrier order. The parameter starts
    /// at `from` with unit speed, even when this Curve has a different speed. Use the measured arc length of
    /// the result to place a point at a prescribed distance.
    ///
    /// # Preconditions
    /// The Curve and both PCurves are defined at `from`, the PCurves lie on their Surfaces there and
    /// `target` differs from `from` by more than the parameter resolution.
    ///
    /// # Errors
    /// [`DomainLimit::Singular`] for a stationary Curve, no transverse intersection with a determined
    /// direction, a corrected start farther than the linear resolution or a failed fit. Returns the limit
    /// reached by the intersection if it ends before `target`.
    ///
    /// # Cost
    /// A local correction and a trace up to the requested parameter, about 0.3 KB per guide node.
    fn intersection_from(
        &self,
        carriers: [&Carrier<'_>; 2],
        from: f64,
        target: f64,
    ) -> Result<CurveContinuation, DomainLimit>;

    /// The parameters of a polyline on the curve over [t0, t1], ascending, with t0 and t1: so dense that every chord
    /// deviates from the curve by at most `chord` and, with `angle`, the tangents at the ends of every chord differ
    /// by at most `angle`. Every span of the curve is halved until its pieces are fine, measured at the middle and the
    /// quarters of each piece. Not a proof (a wiggle narrower than a quarter of a piece stays undetected), but on the
    /// analytic types exact enough, because a span has at most one extremum of each kind; and deterministic.
    ///
    /// # Parameters
    /// - `t0`: the start of the range, always in the result.
    /// - `t1`: the end of the range, always in the result.
    /// - `chord`: the largest deviation of a chord from the curve, in model units.
    /// - `angle`: the largest angle between the tangents at the ends of a chord, in radians; `None` leaves it free, so
    ///   a straight piece stays one chord.
    ///
    /// # Returns
    /// The parameters of the polyline, ascending, with `t0` first and `t1` last.
    ///
    /// # Preconditions
    /// t0 ≤ t1, both finite; `chord` > 0; `angle` > 0 if given.
    ///
    /// # Cost
    /// O(points) evaluations, five per piece; one allocation for the result and one for the stack.
    ///
    /// # Examples
    /// ```
    /// use std::f64::consts::TAU;
    ///
    /// use pm_geometric_algorithms::prelude::*;
    /// use pm_geometry::{Circle, Curve, Frame};
    /// use pm_numerics::Vec3;
    ///
    /// let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    /// let circle = Curve::Circle(Circle::new(frame, 10.0));
    ///
    /// let coarse = circle.sample(0.0, TAU, 0.1, None);
    /// let fine = circle.sample(0.0, TAU, 0.001, None);
    /// assert_eq!(coarse[0], 0.0);
    /// assert_eq!(*coarse.last().expect("two ends at least"), TAU);
    /// assert!(fine.len() > coarse.len());
    /// ```
    fn sample(&self, t0: f64, t1: f64, chord: f64, angle: Option<f64>) -> Vec<f64>;

    /// As [`GeometricAlgorithmsCurve::sample`], but whole spans in a row that are fine together are one piece: fine at
    /// the boundaries, the middles and the quarters of all of them, and with `angle` the tangents at all their
    /// boundaries within `angle` of the first. The targets alone decide the points, not the spans: the same guarantees
    /// with no point at a boundary of a span that the targets do not ask for, and the points of
    /// [`GeometricAlgorithmsCurve::sample`] where every span asks for points of its own. For a polygon that needs
    /// nothing but the targets (the region of the mass properties); a mesh, whose refinement relies on boundaries no
    /// coarser than the spans, takes [`GeometricAlgorithmsCurve::sample`].
    ///
    /// # Preconditions
    /// As for [`GeometricAlgorithmsCurve::sample`].
    ///
    /// # Cost
    /// The points at the boundaries and the probes of all spans, with `angle` the tangents at the boundaries; per run
    /// of m spans O(m · log m) distances; the halving of a span as for [`GeometricAlgorithmsCurve::sample`].
    fn sample_runs(&self, t0: f64, t1: f64, chord: f64, angle: Option<f64>) -> Vec<f64>;

    /// The points of the curve at the parameters of [`GeometricAlgorithmsCurve::sample`]: the polyline that draws it.
    ///
    /// # Preconditions
    /// t0 ≤ t1, both finite; `chord` > 0; `angle` > 0 if given.
    ///
    /// # Cost
    /// The sampling and one evaluation per point; one more allocation.
    fn polyline(&self, t0: f64, t1: f64, chord: f64, angle: Option<f64>) -> Vec<Vec3>;

    /// True if the piece over [t0, t1] is longer than `tol`: its end or its middle lies farther than `tol` from its
    /// start. The middle counts too, so that a whole closed curve, whose ends are one point, is long. A chord is never
    /// longer than the arc it spans, so true proves the length greater than `tol` without measuring it; false proves
    /// nothing about the length, as a piece may leave its start and come back between these places.
    ///
    /// # Preconditions
    /// t0 ≤ t1, both finite; `tol` ≥ 0.
    ///
    /// # Cost
    /// Two evaluations if the end lies farther than `tol` from the start, otherwise three.
    fn is_longer_than(&self, t0: f64, t1: f64, tol: f64) -> bool;

    /// The largest distance between curve(t) and surface(pcurve(t)) at the same parameter over [t0, t1], the check
    /// of the geometry of a lane against the tolerance of its edge: measured at [`DISTANCE_SAMPLES`] places per span of
    /// both curves and at t0. Not a proof (a deviation narrower than the spacing stays undetected), but
    /// deterministic. Zero without a sample for a curve defined as `pcurve` on `surface` (a curve on a surface with
    /// that surface and that curve in the parameter plane): it is then evaluated by the same functions on the same
    /// values. Infinite where `pcurve` leaves the part of the parameter plane `surface` has data for
    /// ([`Surface::evaluated_at`]).
    ///
    /// # Preconditions
    /// t0 ≤ t1, both finite.
    ///
    /// # Cost
    /// O(spans · [`DISTANCE_SAMPLES`]) evaluations; one allocation for the spans. A comparison of the definitions,
    /// O(1) where they are shared, for a curve on a surface.
    fn deviation_on_surface(&self, surface: &Surface, pcurve: &PCurve, t0: f64, t1: f64) -> f64;

    /// Measure this Curve against two lifted PCurves in input order. Each result equals the
    /// individual [`Self::deviation_on_surface`] measurement, including for different span boundaries.
    ///
    /// # Preconditions
    /// Both representations are defined over the finite interval t0 ≤ t1.
    ///
    /// # Cost
    /// One shared pass of Curve evaluations for identical span boundaries. Otherwise two individual
    /// measurements. Storage is linear in the number of spans.
    fn deviations_on_surfaces(&self, sides: [(&Surface, &PCurve); 2], t0: f64, t1: f64) -> [f64; 2];

    /// Return a tolerance in `allowed` covering the separation from the PCurve image at every parameter.
    /// Use a point range to verify a fixed tolerance. When measuring a new tolerance, the result
    /// exceeds the larger of the lower limit and the measured maximum by at most
    /// [`pm_numerics::FIT_ACCURACY`]. The upper limit is a hard constraint.
    /// Identical definitions agree exactly. Between the joints of the parametrizations of both, where a derivative up
    /// to the order the enclosure reads may jump ([`pm_geometry::SEPARATION_ORDER`], [`Curve::parameter_joints`]),
    /// [`Curve::separations`] encloses the discrepancy on each interval. Subdivide
    /// inconclusive intervals up to the parameter resolution and the span budget of a fit.
    ///
    /// # Parameters
    /// - `surface` carries the second representation.
    /// - `pcurve` maps the spatial Curve parameter into that Surface.
    /// - `t0` and `t1` delimit the interval shared by the two representations.
    /// - `allowed` specifies the minimum and maximum permitted tolerance in length units.
    ///
    /// # Returns
    /// A certified tolerance for the entire requested interval.
    ///
    /// # Preconditions
    /// The requested interval is finite, ordered and in the domain of both Curves.
    /// The tolerance is finite and nonnegative.
    ///
    /// # Errors
    /// The first unverified interval and its upper bound if available.
    ///
    /// # Cost
    /// A pair of derivative evaluations per interval and the stack of a depth-first traversal.
    ///
    /// # Examples
    /// ```
    /// # use pm_geometry::{Frame, Plane, Surface};
    /// # use pm_numerics::Vec3;
    /// # let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("perpendicular axes");
    /// let plane = Surface::Plane(Plane::new(frame));
    /// use pm_geometric_algorithms::GeometricAlgorithmsCurve;
    /// use pm_geometry::{Curve, Line, Line2, PCurve};
    /// use pm_numerics::{LINEAR_RESOLUTION, Range, Vec2};
    ///
    /// let curve = Curve::Line(Line::new(Vec3::Y, Vec3::X));
    /// let path = PCurve::Line2(Line2::new(Vec2::Y, Vec2::X));
    /// let allowed = Range::point(LINEAR_RESOLUTION);
    /// // Both descriptions give (t, 1, 0), so the fixed tolerance suffices.
    /// let tolerance = curve.verified_on_surface(&plane, &path, 0.0, 3.0, allowed).expect("same line");
    /// assert_eq!(tolerance, LINEAR_RESOLUTION);
    /// ```
    fn verified_on_surface(
        &self,
        surface: &Surface,
        pcurve: &PCurve,
        t0: f64,
        t1: f64,
        allowed: pm_numerics::Range,
    ) -> Result<f64, UnverifiedInterval>;

    /// The measure of [`GeometricAlgorithmsCurve::deviation_on_surface`] at the parameters `at` only, with its place:
    /// (the largest distance between curve(t) and surface(pcurve(t)), the t where it is measured, the first of equal
    /// ones), for a check that samples fewer places than the spans ask for and reports where a curve leaves a surface
    /// it should lie on. Zero at the first parameter for a curve defined as `pcurve` on `surface`, as there.
    ///
    /// # Preconditions
    /// `at` is not empty; every parameter is finite.
    ///
    /// # Cost
    /// One evaluation of the curve, of the curve on the surface and of the surface per parameter; no allocation.
    fn worst_on_surface(&self, surface: &Surface, pcurve: &PCurve, at: &[f64]) -> (f64, f64);

    /// What the curve over [t0, t1] becomes when it is projected along the normal into the plane z = 0 of `frame`, in
    /// the coordinates of the frame (see [`Flattened`]): a point, a segment, a circle or an ellipse. A direction (of a
    /// line, of the normal of a conic) counts as parallel to the plane or to its normal if the sine of the angle times
    /// the diagonal of the box of the piece is at most `tol`, the rule for directions of the tolerance model. A NURBS
    /// curve is a point or a segment if the images of the points of its pieces in Bernstein form lie within `tol` of a
    /// point or of a line. Empty for every other NURBS curve and for an intersection curve, whose image is none of
    /// them.
    ///
    /// # Preconditions
    /// t0 ≤ t1, both finite; `tol` > 0.
    ///
    /// # Cost
    /// O(1): the box of the piece, a few evaluations, the eigenvalues of a 2 × 2 matrix for an ellipse. For a NURBS
    /// curve O(degree) per knot interval of the range for the points of its pieces and, where its image is a segment,
    /// the cost of [`pm_geometry::Nurbs::extent_along_tightly`].
    fn flatten(&self, t0: f64, t1: f64, frame: &Frame, tol: f64) -> Option<Flattened>;

    /// The parameters in [t0, t1] where the curve crosses or touches the plane z = 0 of `frame`, ascending: at most
    /// one for a line, two for a conic, in closed form. An end that lies within `tol` of the plane counts, unless the
    /// curve comes there from another crossing without leaving `tol`. None for a curve that lies parallel to the plane
    /// (in it or not), decided by the rule for directions of the tolerance model as in
    /// [`GeometricAlgorithmsCurve::flatten`]. An intersection curve by the general way of
    /// [`GeometricAlgorithmsCurve::intersect_surface`] against the plane.
    ///
    /// # Preconditions
    /// t0 ≤ t1, both finite; `tol` > 0.
    ///
    /// # Errors
    /// Those of [`GeometricAlgorithmsCurve::intersect_surface`], only for an intersection curve.
    ///
    /// # Cost
    /// O(1) for a line or a conic: the box of the piece and a few closed forms; for an intersection curve that of the
    /// general way.
    fn plane_crossings(&self, t0: f64, t1: f64, frame: &Frame, tol: f64) -> Result<Vec<f64>, IntersectionError>;
}

/// The extension of the geometric algorithms on [`Surface`]: projection, the alignment of a loop on a periodic
/// surface, and the surface of a blend between two supports.
pub trait GeometricAlgorithmsSurface {
    /// Prove that the image of `region` has signed distance at least `minimum`
    /// from `support`, measured towards `side`. A negative minimum allows
    /// penetration up to its magnitude. Returns the number of rectangles
    /// covering the image. Every point counts, including both boundaries.
    ///
    /// # Parameters
    /// - `region` specifies the rectangle on this Surface.
    /// - `support` supplies the implicit equation of the other Surface.
    /// - `side` specifies the sign of its normal for the measurement.
    /// - `minimum` gives the required signed clearance in length units.
    ///
    /// # Returns
    /// The number of rectangles on which the clearance was established.
    ///
    /// # Preconditions
    /// The nonempty finite rectangle lies in the domain of this Surface.
    /// The minimum is finite, in model units.
    ///
    /// # Errors
    /// [`UnverifiedClearance`] gives the first unresolved rectangle and
    /// its distance bounds. Only an upper bound below the minimum proves
    /// a violation on the whole reported rectangle. This can be a single
    /// point enclosed by the central Taylor coefficient. The proof can also stop without
    /// an enclosure, at parameter resolution or at [`pm_geometry::FIT_MAX_SPANS`].
    ///
    /// # Cost
    /// On a fitted band first [`BlendSurface::clearance_spans`]. A failed
    /// level can localize a counterexample to one span. The general
    /// proof over that span, and over the request where still needed,
    /// uses one derivative enclosure per initial smooth rectangle and
    /// at most four per bisection. The breadth-first queue holds at
    /// most [`pm_geometry::FIT_MAX_SPANS`] rectangles.
    ///
    /// # Examples
    /// ```
    /// # use pm_geometry::{Frame, Plane, Surface};
    /// # use pm_numerics::Vec3;
    /// # let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("perpendicular axes");
    /// let plane = Surface::Plane(Plane::new(frame));
    /// use pm_geometric_algorithms::GeometricAlgorithmsSurface;
    /// use pm_geometry::NormalSide;
    /// use pm_numerics::{Box2, Vec2};
    ///
    /// let frame = Frame::new(Vec3::Z, Vec3::Z, Vec3::X).expect("perpendicular axes");
    /// let top = Surface::Plane(Plane::new(frame));
    /// let region = Box2::new(Vec2::ZERO, Vec2::new(1.0, 2.0));
    /// let base = plane.implicit().expect("signed distance to a plane");
    /// // The planes are parallel and the upper one is one unit above the base.
    /// let count = top.verified_clearance(region, base, NormalSide::Positive, 0.5).expect("above the base");
    /// assert!(count > 0);
    /// ```
    fn verified_clearance(
        &self,
        region: Box2,
        support: pm_geometry::Implicit<'_>,
        side: NormalSide,
        minimum: f64,
    ) -> Result<usize, UnverifiedClearance>;

    /// The nearest point of the surface over `uv` to `point`: ((u, v), distance). The analytic surfaces in closed form
    /// from their inverse; otherwise [`DISTANCE_SAMPLES`]² start values per span area and Newton, the rim of `uv` as
    /// candidates. On equal distances the lexicographically smallest (u, v).
    ///
    /// On a NURBS surface and on the extrusion of a NURBS curve the foot is then compared with every place of the span
    /// areas near the point ([`pm_geometry::SquaredPatchDistance`]), so that no place is nearer by more than
    /// [`NEARER_FOOT_MARGIN`]. On a loft, an offset and a sweep a basin of the distance between two start values is
    /// missed.
    ///
    /// # Preconditions
    /// `uv` lies in the domain of the surface and is not empty; for an extrusion it is bounded in u unless the
    /// profile is periodic.
    fn project(&self, point: Vec3, uv: Box2) -> (Vec2, f64);

    /// The nearest point of the surface over `uv` to `point` ([`GeometricAlgorithmsSurface::project`]) where it lies
    /// within `reach`, for a caller to whom a surface farther away is no answer, e.g. whether a vertex lies on a face.
    ///
    /// # Parameters
    /// - `point`: the point, in the coordinates of the surface.
    /// - `uv`: the range of the surface searched.
    /// - `reach`: the largest distance that counts, in model units; a point exactly at it counts.
    ///
    /// # Returns
    /// ((u, v), distance) as [`GeometricAlgorithmsSurface::project`] gives them, to the bit; none where the distance
    /// is larger than `reach`.
    ///
    /// # Preconditions
    /// Those of [`GeometricAlgorithmsSurface::project`]; `reach` is not NaN.
    ///
    /// # Cost
    /// At most that of [`GeometricAlgorithmsSurface::project`]. On a surface searched by its span areas (NURBS, loft,
    /// guided loft, offset, straight, extrusion) a point farther than `reach` from the box of every area costs these
    /// boxes and no evaluation.
    ///
    /// # Examples
    /// ```
    /// use pm_geometric_algorithms::GeometricAlgorithmsSurface;
    /// use pm_geometry::{Frame, Plane, Surface};
    /// use pm_numerics::{Box2, Vec2, Vec3};
    ///
    /// let plane = Surface::Plane(Plane::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("perpendicular axes")));
    /// let square = Box2::new(Vec2::ZERO, Vec2::new(4.0, 4.0));
    /// // The point lies 3 above the plane: within 3, not within 2.
    /// let above = Vec3::new(1.0, 2.0, 3.0);
    /// assert_eq!(plane.project_within(above, square, 3.0), Some(plane.project(above, square)));
    /// assert_eq!(plane.project_within(above, square, 2.0), None);
    /// ```
    fn project_within(&self, point: Vec3, uv: Box2, reach: f64) -> Option<(Vec2, f64)>;

    /// Intersects the unbounded surfaces self (a) and `other` (b) within `region`, split at the points of `hints`
    /// and with its known branches taken over. `tol` decides between crossing, touching and lying on each other, and
    /// the positions (parallel, perpendicular, the same axis) by the rule for directions over the space of the region.
    /// Closed forms for two planes, two straight surfaces (plane, cylinder, extrusion) along the same direction, and a
    /// plane perpendicular to the direction of a cylinder or an extrusion; every other pair or position is traced, its
    /// branches intersection curves.
    ///
    /// # Parameters
    /// - `other`: the second surface, b; the receiver is a.
    /// - `region`: where to search: a range of parameters on each surface and a box in space. It is required because
    ///   the intersection of two unbounded surfaces can be unbounded.
    /// - `hints`: what the caller knows: points every branch is split at, branches to take over, points where the
    ///   surfaces touch, and the boxes of each range that hold all it asks about. [`Hints::default`] for none.
    /// - `tol`: the distance within which the surfaces count as meeting, in model units.
    ///
    /// # Returns
    /// The branches, the isolated points, the regions where the surfaces lie on each other, and the regions in which
    /// the search or tracing decided nothing ([`SurfaceIntersection::uncertain`]): a pair of the subdivision left open
    /// at its limit, a corrector that gives up while tracing, a branch end that no singular point explains, a touch
    /// along a curve across the region that nothing gives ([`UncertainReason::Flat`]). Outside those regions the result
    /// is complete, over the whole region or, where the hints name them, over the boxes the caller asks about
    /// ([`Hints::asked`]); a branch that runs into one ends on its rim at a point [`PointKind::Uncertain`], and a start
    /// point in one is not traced. Whether such a region matters is the caller's to decide, who knows which part of
    /// the search region it needs (see the intersection of two faces). Traced, contact is decided on the parts of the
    /// surfaces over the parameter ranges of the region, never on their continuations: where they lie on each other
    /// over an area of both, a region where they lie on each other; where they touch along a rim of both, a branch
    /// `Tangential`; where they share only a corner of a range, a point `Touching`.
    ///
    /// # Preconditions
    /// The parameter ranges of `region` are not empty, its space is finite and not empty, and its range of u is
    /// finite on an extrusion whose profile is not periodic; traced, the parameter ranges are finite where the
    /// surface is not periodic; the ends of an open known branch are indices into `hints.through`; `tol` > 0.
    ///
    /// # Errors
    /// [`IntersectionError::NotConverged`] if the intersection of the sections of a closed form fails, or where tracing
    /// meets values that are no numbers. Contact is no failure: neither [`IntersectionError::Coincident`] nor
    /// [`IntersectionError::Tangential`] comes from a traced pair.
    ///
    /// # Cost
    /// O(1) for the closed form, plus O(points of the hints · branches) projections for splitting; traced, that of
    /// the subdivision and of tracing (see [`SUBDIVISION_MAX_PAIRS`]).
    ///
    /// # Examples
    /// ```
    /// use std::f64::consts::TAU;
    ///
    /// use pm_geometric_algorithms::prelude::*;
    /// use pm_geometric_algorithms::{Hints, SearchRegion};
    /// use pm_geometry::{Frame, Plane, Surface, Torus};
    /// use pm_numerics::{Box2, Box3, LINEAR_RESOLUTION, Vec2, Vec3};
    ///
    /// // A plane 3 above the middle of a torus cuts it in two circles around the axis.
    /// let at = |z: f64| Frame::new(Vec3::new(0.0, 0.0, z), Vec3::Z, Vec3::X).expect("not parallel");
    /// let plane = Surface::Plane(Plane::new(at(3.0)));
    /// let torus = Surface::Torus(Torus::new(at(0.0), 20.0, 6.0));
    /// let region = SearchRegion {
    ///     uv_a: Box2::new(Vec2::new(-30.0, -30.0), Vec2::new(30.0, 30.0)),
    ///     uv_b: Box2::new(Vec2::new(0.0, 0.0), Vec2::new(TAU, TAU)),
    ///     space: Box3::new(Vec3::new(-30.0, -30.0, -30.0), Vec3::new(30.0, 30.0, 30.0)),
    /// };
    ///
    /// let result = plane
    ///     .intersect(&torus, &region, &Hints::default(), LINEAR_RESOLUTION)
    ///     .expect("a transversal cut");
    /// assert_eq!(result.branches.len(), 2);
    /// ```
    fn intersect(
        &self,
        other: &Surface,
        region: &SearchRegion,
        hints: &Hints,
        tol: f64,
    ) -> Result<SurfaceIntersection, IntersectionError>;

    /// What of the intersection of the unbounded surfaces self (a) and `other` (b) within `region` runs through the
    /// points `hints.through`: every branch through one of them, as far as it reaches within the region, and the touch
    /// along a curve through one of them. The rest of the region is not searched: a branch that passes none of the
    /// points is not in the result, and the result says nothing of it. For whoever knows points of the branch it
    /// needs, e.g. the vertices of an edge whose curve is to be the intersection of its two faces: the search of the
    /// region is most of the cost of an intersection where the surfaces nearly touch, and proves nothing about that
    /// branch.
    ///
    /// Where the surfaces know their intersection or a closed form applies, the result is that of
    /// [`GeometricAlgorithmsSurface::intersect`], all the region holds: nothing is searched there. A traced pair is
    /// traced from the points alone; a point that does not lie on both surfaces within `tol` starts nothing, and where
    /// the surfaces touch at a point, the touch through it is followed as the line of their least gap.
    ///
    /// # Parameters
    /// - `other`: the second surface, b; the receiver is a.
    /// - `region`: where to search: a range of parameters on each surface and a box in space. It is required because
    ///   the intersection of two unbounded surfaces can be unbounded.
    /// - `hints`: what the caller knows, as for [`GeometricAlgorithmsSurface::intersect`]; `hints.through` are the
    ///   points the branches asked for run through.
    /// - `tol`: the distance within which the surfaces count as meeting, in model units.
    ///
    /// # Returns
    /// The branches through the points, split at them, with the points and what tracing met on them; the regions in
    /// which tracing decided nothing ([`SurfaceIntersection::uncertain`]). It may hold more of the intersection than
    /// was asked (what a closed form gives, or the branches beside a touch through a point), never less of what runs
    /// through the points outside the undecided regions.
    ///
    /// # Preconditions
    /// As for [`GeometricAlgorithmsSurface::intersect`].
    ///
    /// # Errors
    /// As for [`GeometricAlgorithmsSurface::intersect`].
    ///
    /// # Cost
    /// O(1) for the closed form; traced, per point its critical point, where the surfaces touch there the line of
    /// their least gap through it with its band, and per branch its tracing. No subdivision of the region.
    ///
    /// # Examples
    /// ```
    /// use std::f64::consts::TAU;
    ///
    /// use pm_geometric_algorithms::prelude::*;
    /// use pm_geometric_algorithms::{BranchEnds, Hints, SearchRegion};
    /// use pm_geometry::{Frame, Sphere, Surface, Torus};
    /// use pm_numerics::{Box2, Box3, LINEAR_RESOLUTION, Vec2, Vec3};
    ///
    /// // A sphere of radius 5 about (20, 0, 5) cuts the tube of a torus (R = 20, r = 6) in a closed curve: traced,
    /// // since the centre of the sphere lies off the axis of the torus.
    /// let at = |p: Vec3| Frame::new(p, Vec3::Z, Vec3::X).expect("not parallel");
    /// let torus = Surface::Torus(Torus::new(at(Vec3::ZERO), 20.0, 6.0));
    /// let sphere = Surface::Sphere(Sphere::new(at(Vec3::new(20.0, 0.0, 5.0)), 5.0));
    /// let region = SearchRegion {
    ///     uv_a: Box2::new(Vec2::new(-1.0, 0.0), Vec2::new(1.0, TAU)),
    ///     uv_b: Box2::new(Vec2::new(0.0, -1.6), Vec2::new(TAU, 1.6)),
    ///     space: Box3::new(Vec3::new(5.0, -15.0, -10.0), Vec3::new(35.0, 15.0, 15.0)),
    /// };
    /// // A point of the curve is known. On the tube at the angle v about its centre circle, in the plane y = 0:
    /// // (20 + 6 cos v, 0, 6 sin v), at the distance 5 from the centre of the sphere where 36 − 60 sin v + 25 = 25:
    /// // sin v = 3/5, and on the outer side of the tube cos v = 4/5.
    /// let known = Vec3::new(24.8, 0.0, 3.6);
    /// let hints = Hints {
    ///     through: vec![known],
    ///     ..Hints::default()
    /// };
    ///
    /// let result = torus
    ///     .intersect_through(&sphere, &region, &hints, LINEAR_RESOLUTION)
    ///     .expect("a transversal cut");
    /// let through: Vec<_> = result
    ///     .branches
    ///     .iter()
    ///     .filter(|b| matches!(b.ends, BranchEnds::Open(s, e) if result.points[s].hint == Some(0) && s == e))
    ///     .collect();
    /// assert_eq!(through.len(), 1, "the closed curve, from the known point round to it");
    /// ```
    fn intersect_through(
        &self,
        other: &Surface,
        region: &SearchRegion,
        hints: &Hints,
        tol: f64,
    ) -> Result<SurfaceIntersection, IntersectionError>;

    /// The branch of the intersection of the unbounded surfaces self (a) and `other` (b) near `guess`, as far as it
    /// reaches within `region`, whole: not split where it was found. For whoever knows where the branch it needs runs
    /// but no point of it, e.g. an edge whose faces move: its new curve is the continuation of the old one, and which
    /// other branches the surfaces have nobody asks. The special case of [`GeometricAlgorithmsSurface::intersect`] of
    /// which one branch is used.
    ///
    /// 1. Newton pulls the point of the guess onto both surfaces within the ranges of the region, in the plane through
    ///    it perpendicular to the direction of the guess, from the parameters of the guess.
    /// 2. The surfaces are intersected: by what they know of each other or a closed form, otherwise traced from that
    ///    point alone. Nothing of the region is searched.
    /// 3. The branch is the one through that point.
    /// 4. Where it ends at one of the points `through`, at which the surfaces cross in two branches, it runs straight on:
    ///    it is continued by the half of the crossing opposite to the one it comes in on, and so on to its ends beyond
    ///    the last of these points.
    ///
    /// # Parameters
    /// - `other`: the second surface, b; the receiver is a.
    /// - `region`: how far the branch is followed: a range of parameters on each surface and a box in space.
    /// - `guess`: where the branch is expected.
    /// - `through`: points on the branch at which both surfaces have one normal, known to the caller, e.g. the image of
    ///   a vertex at which the two faces of a moved edge are tangent. A search would find such a point as a crossing of
    ///   two branches and end both there.
    /// - `tol`: the distance within which the surfaces count as meeting, in model units.
    ///
    /// # Returns
    /// The branch with the parameter of the point on it; through each point of `through` one curve with a continuous
    /// second derivative, quintic over the zone in which the surfaces lie within the tolerance of each other. None where
    /// the parameters of the guess lie outside the ranges of the region, where Newton finds no point within them, where
    /// no branch runs through the point (the surfaces touch there, or it lies in an undecided region), where more than
    /// one does (they cross there twice), and where the branch does not run straight through a point of `through` (the
    /// surfaces only touch there, or beyond it the branch lies outside the region).
    ///
    /// # Preconditions
    /// As for [`GeometricAlgorithmsSurface::intersect`]; the direction of the guess is a unit vector; every point of
    /// `through` lies on both surfaces within the tolerance, in their ranges.
    ///
    /// # Errors
    /// As for [`GeometricAlgorithmsSurface::intersect`].
    ///
    /// # Cost
    /// Newton with two or four unknowns; O(1) for the closed form; traced, the critical point of the distance near the
    /// point and the tracing of the branch, and per point of `through` the tracing of the four halves there. No
    /// subdivision of the region.
    ///
    /// # Examples
    /// ```
    /// use std::f64::consts::{FRAC_PI_2, TAU};
    ///
    /// use pm_geometric_algorithms::prelude::*;
    /// use pm_geometric_algorithms::{BranchEnds, BranchGuess, SearchRegion};
    /// use pm_geometry::{CurveEval, Cylinder, Frame, Surface};
    /// use pm_numerics::{Box2, Box3, LINEAR_RESOLUTION, Vec2, Vec3};
    ///
    /// // A cylinder of radius 1 about x pierces one of radius 2 about z in two closed curves, at x ≈ 2 and x ≈ −2.
    /// let at = |z: Vec3, x: Vec3| Frame::new(Vec3::ZERO, z, x).expect("not parallel");
    /// let thin = Surface::Cylinder(Cylinder::new(at(Vec3::X, Vec3::Y), 1.0));
    /// let thick = Surface::Cylinder(Cylinder::new(at(Vec3::Z, Vec3::X), 2.0));
    /// let region = SearchRegion {
    ///     uv_a: Box2::new(Vec2::new(0.0, -5.0), Vec2::new(TAU, 5.0)),
    ///     uv_b: Box2::new(Vec2::new(-1.6, -3.0), Vec2::new(1.6, 3.0)),
    ///     space: Box3::new(Vec3::new(-5.0, -3.0, -3.0), Vec3::new(5.0, 3.0, 3.0)),
    /// };
    /// // The one at x ≈ 2 is expected near (2, 0, 1), where the thin cylinder has its highest line, u = π / 2.
    /// let guess = BranchGuess {
    ///     point: Vec3::new(2.1, 0.0, 1.05),
    ///     along: Vec3::Y,
    ///     uv_a: Vec2::new(FRAC_PI_2, 2.1),
    ///     uv_b: Vec2::new(0.0, 1.05),
    /// };
    /// let found = thin
    ///     .branch_near(&thick, &region, &guess, &[], LINEAR_RESOLUTION)
    ///     .expect("a transversal cut")
    ///     .expect("a branch near the guess");
    /// let branch = &found.branch;
    /// assert_eq!(branch.ends, BranchEnds::Closed);
    /// // In the plane y = 0 it runs through (2, 0, 1).
    /// assert!(branch.curve.eval(found.at).dist(Vec3::new(2.0, 0.0, 1.0)) < 1e-6);
    /// ```
    fn branch_near(
        &self,
        other: &Surface,
        region: &SearchRegion,
        guess: &BranchGuess,
        through: &[Vec3],
        tol: f64,
    ) -> Result<Option<BranchNear>, IntersectionError>;

    /// The start values of a search over `uv`: [`DISTANCE_SAMPLES`] per span area and direction, the ends of the spans
    /// included, ascending in u, for each u ascending in v. E.g. the points [`GeometricAlgorithmsSurface::lying_at`]
    /// measures a surface at.
    ///
    /// # Preconditions
    /// `uv` is finite and not empty.
    ///
    /// # Cost
    /// The spans of the surface over `uv` and [`DISTANCE_SAMPLES`]² points per span area; three allocations.
    fn sample_points(&self, uv: Box2) -> Vec<Vec2>;

    /// How the surface at `points` (u, v) lies on `other` over `other_uv`, over the points a caller counts: those for
    /// which `inside` holds, and `inside_other` of their foot on `other` (its parameters there, the projection of the
    /// point onto `other`); e.g. the points two faces have in common, inside both. The geometric algorithms know no
    /// faces. Not a proof, but deterministic.
    ///
    /// [`Lying::Apart`] where a counted point lies farther than `tol` from `other`; otherwise [`Lying::On`] with the
    /// first counted point in the order of `points`, or [`Lying::NoCommonPoint`] where none is counted. The predicates
    /// are asked only where they can change the answer: until the first counted point is found, `inside` of each point
    /// and, where it holds, `inside_other` of its foot; afterwards both only for a point farther than `tol`. The
    /// first answer that settles [`Lying::Apart`] ends the search.
    ///
    /// # Parameters
    /// - `other`: the surface and the range of its parameters the projections search.
    /// - `points`: the points of the surface, in the order that decides which counted point is first.
    /// - `predicates`: `inside` and `inside_other`, pure questions; a search may ask them for any of the points or
    ///   none.
    /// - `verify`: [`Verify::FirstCounted`] ends the search at the first counted point, for two surfaces that are
    ///   known to be one set of points (equal definitions): no counted point lies farther than `tol` then, and the
    ///   projection of the points after the first would only confirm it.
    ///
    /// # Preconditions
    /// The points lie where the surface can be evaluated; `other_uv` as for [`GeometricAlgorithmsSurface::project`];
    /// `tol` > 0.
    ///
    /// # Cost
    /// A projection onto `other` per point once a counted one is found (before, only for those `inside`), and the
    /// predicates as above; no allocation of its own.
    ///
    /// # Examples
    /// ```
    /// use pm_geometric_algorithms::{GeometricAlgorithmsSurface, Lying, Verify};
    /// use pm_geometry::{Frame, Plane, Surface};
    /// use pm_numerics::{Box2, LINEAR_RESOLUTION, Vec2, Vec3};
    ///
    /// // The plane z = 0 on itself: the first point whose foot is counted, within the tolerance.
    /// let plane = Surface::Plane(Plane::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel")));
    /// let uv = Box2::new(Vec2::new(0.0, 0.0), Vec2::new(1.0, 1.0));
    /// let points = plane.sample_points(uv);
    /// let on = plane.lying_at((&plane, uv), points, (|_| true, |q| q.x > 0.5), LINEAR_RESOLUTION, Verify::EveryPoint);
    /// let Lying::On(p, q) = on else { panic!("{on:?}") };
    /// assert!(p.x > 0.5 && (p - q).length() < 1e-9);
    /// ```
    fn lying_at(
        &self,
        other: (&Surface, Box2),
        points: impl IntoIterator<Item = Vec2>,
        predicates: (impl Fn(Vec2) -> bool, impl Fn(Vec2) -> bool),
        tol: f64,
        verify: Verify,
    ) -> Lying;

    /// Where this surface and `other` cut across along a curve that lies on both: the first place of the curve at
    /// which their unit normals are not parallel within the angular resolution, the middle of the range first and then
    /// the samples of the curve in their order ([`DISTANCE_SAMPLES`] per span); none where they are parallel at all of
    /// them, and the surfaces touch along the curve. Surfaces that cross along a curve touch on it at isolated places
    /// at most, which all the samples cannot be; the ends and the middle can all be such places, as the start and the
    /// middle of a ring along which a surface and its mirror image meet where it crosses the mirror at a right angle.
    ///
    /// # Parameters
    /// - `other`: the other surface.
    /// - `curve`: the curve, in space.
    /// - `pcurves`: the curve in the parameter plane of this surface and in that of `other`, with the parameter of
    ///   `curve`.
    /// - `t0`: the start of the range of the curve.
    /// - `t1`: the end of that range.
    ///
    /// # Returns
    /// The parameter of the place where the surfaces cut across, or none where they touch along the whole range.
    ///
    /// # Preconditions
    /// The curves in the parameter planes lie on both surfaces over [t0, t1]; t0 ≤ t1, both finite.
    ///
    /// # Cost
    /// Per place asked, up to the first where the surfaces cut across, an evaluation of both curves in the parameter
    /// planes and a normal of each surface: one where they cut across at the middle, at most
    /// [`DISTANCE_SAMPLES`] per span of the curve and one more.
    ///
    /// # Examples
    /// ```
    /// use pm_geometric_algorithms::prelude::*;
    /// use pm_geometry::{Curve, Cylinder, Frame, Line, Line2, PCurve, Plane, Surface};
    /// use pm_numerics::{Vec2, Vec3};
    ///
    /// // A cylinder of radius 1 about z touches the plane x = 1 along the line x = 1, y = 0, and crosses the plane
    /// // through its axis, y = 0, along the line x = 1 of it.
    /// let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame");
    /// let cylinder = Surface::Cylinder(Cylinder::new(frame, 1.0));
    /// let line = Curve::Line(Line::new(Vec3::X, Vec3::Z));
    /// let on_cylinder = PCurve::Line2(Line2::new(Vec2::ZERO, Vec2::Y));
    /// let touching = Surface::Plane(Plane::new(Frame::new(Vec3::X, Vec3::X, Vec3::Y).expect("a frame")));
    /// let on_touching = PCurve::Line2(Line2::new(Vec2::ZERO, Vec2::Y));
    /// assert_eq!(cylinder.crossing_along(&touching, &line, [&on_cylinder, &on_touching], 0.0, 2.0), None);
    /// let crossing = Surface::Plane(Plane::new(Frame::new(Vec3::ZERO, Vec3::Y, Vec3::X).expect("a frame")));
    /// let on_crossing = PCurve::Line2(Line2::new(Vec2::new(1.0, 0.0), Vec2::new(0.0, -1.0)));
    /// assert_eq!(cylinder.crossing_along(&crossing, &line, [&on_cylinder, &on_crossing], 0.0, 2.0), Some(1.0));
    /// ```
    fn crossing_along(&self, other: &Surface, curve: &Curve, pcurves: [&PCurve; 2], t0: f64, t1: f64) -> Option<f64>;

    /// The curves of the pieces of a loop (or of a path) in the parameter plane, moved so that they form a chain:
    /// each piece from the second on is moved as a whole by the multiple of the period that connects its start (in
    /// the direction of travel) to the end of the previous one, and the whole chain so that the start of the first
    /// piece lies at `anchor` up to whole periods (where a path attaches), or without an anchor in [0, P), which
    /// makes the representation of a loop unique. Without a periodic direction the curves come back unchanged.
    ///
    /// Where two pieces meet at a pole, any copy of the next one meets the previous, and the chain runs along the pole
    /// between them: the next piece is moved so that it runs there the way that keeps the region of the loop on its
    /// side, by less than a period ([`Surface::pole_move`]), so that the chain with its moves along the poles is the
    /// boundary of the region in the parameter plane.
    ///
    /// # Parameters
    /// - `pieces`: the pieces in the direction of travel.
    /// - `anchor`: where the start of the first piece is to lie up to whole periods; empty for [0, P).
    /// - `left`: the region of the loop lies left of the pieces in the parameter plane (a face facing outwards).
    /// - `tol`: the distance within which a junction lies on a pole, the largest tolerance of the vertices of the
    ///   loop, in model units.
    ///
    /// # Preconditions
    /// Consecutive pieces meet up to a multiple of the period within the tolerance of their vertices, or at a pole
    /// (otherwise the caller made an error that `check_geometry` finds); the start of the first piece lies within the
    /// parameter resolution of `anchor` up to a multiple of the period.
    fn align_loop(&self, pieces: &[LoopPiece], anchor: Option<Vec2>, left: bool, tol: f64) -> Vec<PCurve>;

    /// Whether the unbounded surfaces self (a) and `other` (b) lie on each other within the search region of the
    /// space `space` and the parameter ranges `ranges` (on a, on b), by the closed forms of
    /// [`GeometricAlgorithmsSurface::intersect`] that decide it for the whole surfaces: two planes, and two surfaces of
    /// revolution about a common axis whose profiles lie on each other (cylinders, cones, spheres, tori of equal
    /// sizes). The orientation of their normals there, empty where they do not lie on each other, and for every other
    /// pair without tracing: two straight surfaces along the same direction can share only a piece of their profiles,
    /// and the rest is traced, which finds no such region.
    ///
    /// `ranges` is called only for a pair with a common axis, whose profiles the ranges bound; two planes and every
    /// pair without a common axis are decided by `space` alone.
    ///
    /// [`GeometricAlgorithmsSurface::intersect`] answers the same within a boolean, together with the
    /// curves where the surfaces cross; this is the question alone, e.g. whether two faces side by side can be one.
    ///
    /// # Preconditions
    /// Those of [`GeometricAlgorithmsSurface::intersect`] for the region of `space` and the ranges; the ranges cover
    /// the parts of the surfaces that lie in `space`.
    ///
    /// # Errors
    /// [`IntersectionError::NotConverged`] if the intersection of the profiles fails, or the curve of a circle beside
    /// a section of them that lies on each other: the answer of a pair does not depend on how cheaply it is asked.
    ///
    /// # Cost
    /// O(1): the closed form of two planes or of a common axis, and `ranges` once for a common axis. No curve in a
    /// parameter plane, except for a circle beside a section of the profiles that lie on each other.
    fn lies_on(
        &self,
        other: &Surface,
        space: Box3,
        ranges: impl FnOnce() -> [Box2; 2],
        tol: f64,
    ) -> Result<Option<Orientation>, IntersectionError>;

    /// True if [`GeometricAlgorithmsSurface::lies_on`] has a closed form for this pair: both surfaces are planes or
    /// surfaces of revolution. Without one its answer is empty over every space, so a caller whose space or ranges
    /// cost something can skip them.
    ///
    /// # Parameters
    /// - `other`: the second surface of the pair; the question is symmetric.
    ///
    /// # Returns
    /// False only if `lies_on` is empty for every space. True says nothing about the position of the surfaces.
    ///
    /// # Cost
    /// O(1), a look at the kinds of both surfaces.
    ///
    /// # Examples
    /// ```
    /// use pm_geometric_algorithms::GeometricAlgorithmsSurface;
    /// use pm_geometry::{Frame, Plane, Sphere, Surface};
    /// use pm_numerics::Vec3;
    ///
    /// let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("z and x are not parallel");
    /// let plane = Surface::Plane(Plane::new(frame));
    /// let sphere = Surface::Sphere(Sphere::new(frame, 2.0));
    /// // A plane and a sphere have a common axis, so the closed form can decide them, wherever they lie.
    /// assert!(plane.has_closed_form_with(&sphere));
    /// ```
    fn has_closed_form_with(&self, other: &Surface) -> bool;

    /// The geodesic of the surface that leaves the point at `from` in the direction `direction`, over the length
    /// `length`, as a curve in its parameter plane with the arc length in space as its parameter: at s the point
    /// reached after the length s ([`pm_geometry::Surface::geodesic`]). E.g. the path of an end of an edge that moves
    /// across the surface by a distance, perpendicular to itself.
    ///
    /// The line of the parameter plane from the start to the end where the path is one (on a plane, around or along a
    /// cylinder), taken where it lies within the accuracy of a fit of the exact path, measured in space; a fit
    /// otherwise.
    ///
    /// # Parameters
    /// - `from`: the parameters of the start.
    /// - `direction`: the unit tangent the path leaves in, in the tangent plane at `from`.
    /// - `length`: the length of the path in mm.
    ///
    /// # Returns
    /// The curve over [0, `length`] and its largest deviation from the exact path at the places it was measured at, in
    /// space, at most [`pm_numerics::FIT_ACCURACY`].
    ///
    /// # Preconditions
    /// `from` lies in the domain; `direction` is a unit vector in the tangent plane there; `length` > 0.
    ///
    /// # Errors
    /// [`OffsetError::SurfaceEnds`] with the reason where the surface ends before the length;
    /// [`OffsetError::NotConverged`] where the fit of the path does not reach its accuracy.
    ///
    /// # Cost
    /// A geodesic per place measured, a few dozen; for a fit those of its rounds as well.
    ///
    /// # Examples
    /// ```
    /// use pm_geometric_algorithms::prelude::*;
    /// use pm_geometry::{Cylinder, Frame, PCurveEval, Surface, SurfaceEval};
    /// use pm_numerics::{Vec2, Vec3};
    ///
    /// // Around a cylinder of radius 2 the path is a line of the parameter plane: 3 mm turn by 1.5 rad.
    /// let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    /// let cylinder = Surface::Cylinder(Cylinder::new(frame, 2.0));
    /// let around = cylinder.derivatives(0.0, 1.0, 1).at(1, 0).normalized().expect("regular");
    /// let (path, _) = cylinder.geodesic_curve(Vec2::new(0.0, 1.0), around, 3.0).expect("the cylinder goes on");
    /// assert!((path.eval(3.0) - Vec2::new(1.5, 1.0)).length() < 1e-9);
    /// ```
    fn geodesic_curve(&self, from: Vec2, direction: Vec3, length: f64) -> Result<(PCurve, f64), OffsetError>;

    /// The offset of the surface by `distance` over `region`: the surface of the points S(u, v) + distance · n(u, v),
    /// along the normal of the surface, with where a point of the surface lies on it in its parameter plane
    /// ([`SurfaceOffset`]). The surface a face lies on after it moved by a distance, e.g. the other side of a sheet
    /// that gets a thickness.
    ///
    /// | Surface | Offset | A point of the surface at (u, v) lies at |
    /// |---|---|---|
    /// | any, by the distance 0 | the surface itself | (u, v) |
    /// | plane | the plane moved along its normal | (u, v) |
    /// | cylinder, sphere | the same about the same axis or centre, the radius changed by the distance | (u, v) |
    /// | torus | the same with the minor radius changed by the distance | (u, v), whole turns along v where the offset meets its axis |
    /// | cone | the cone of the same axis and half angle through the moved points | (u, v) moved along v |
    /// | an offset surface | the offset of its base by both distances | (u, v) |
    /// | a surface that carries one ([`Surface::carries_offset`]) | the offset surface on it | (u, v) |
    /// | round of fixed radius | round between the offset supports or a fit along the original radii | (u, v) |
    /// | every other | a fit of S + distance · n over `region` | (u, v) |
    ///
    /// For a round, the normal is the radius of its exact cross section. The round between the moved supports
    /// must cover the region and agree with the points displaced on those radii within the linear resolution.
    /// If solving the sections is inconclusive, extension lacks a section or the round lies further off, fit the
    /// displaced points using the original sections. Where the distance reaches a centre of curvature on the
    /// side it moves to, the offset is no surface: its points run together there and it is turned inside out beyond.
    ///
    /// A round is compared with the distance by the radius of its balls and by the offsets of its supports. Its band
    /// may still fold between them, where the path of the centres of the balls bends more tightly than their new
    /// radius: a round is a blend surface, which can fold ([`Surface::can_fold`]). Whether it folds where the offset is
    /// used, the caller asks, who knows which part of the region that is: a fold in a part nobody uses does not matter.
    ///
    /// # Parameters
    /// - `distance`: the signed distance along the normal of the surface, in mm.
    /// - `region`: the region of the parameter plane of the surface the offset is needed over.
    ///
    /// # Returns
    /// The offset surface, the move of a point in the parameter plane, and the deviation of a fit or of a round.
    ///
    /// # Preconditions
    /// `distance` is finite; `region` is bounded and has a width in both directions where the offset is a fit.
    ///
    /// # Errors
    /// [`SurfaceOffsetError::Focal`] where the distance reaches a centre of curvature within the linear resolution, for
    /// a round the centres of its balls;
    /// [`SurfaceOffsetError::SurfaceEnds`] where the surface or its offset is not defined over the whole region;
    /// [`SurfaceOffsetError::NotConverged`] where the displaced points cannot be fitted to the required accuracy.
    /// For a round also the error of either support offset over the contacts of its cross sections.
    ///
    /// # Cost
    /// O(1) for a closed form; for a round the offsets of its two supports and the build of a blend surface along its
    /// edge. A fit costs [`pm_geometry::NurbsSurface::fit`] with second derivatives per sample and, for a round,
    /// one section solve per row of new samples.
    ///
    /// # Examples
    /// ```
    /// use pm_geometric_algorithms::prelude::*;
    /// use pm_geometry::{Cylinder, Frame, Surface, SurfaceEval};
    /// use pm_numerics::{Box2, Vec2, Vec3};
    ///
    /// // A cylinder of radius 5 whose normal points away from its axis, offset by 2: the cylinder of radius 7.
    /// let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    /// let cylinder = Surface::Cylinder(Cylinder::new(frame, 5.0));
    /// let region = Box2::new(Vec2::new(0.0, 0.0), Vec2::new(1.0, 10.0));
    /// let offset = cylinder.offset(2.0, region).expect("away from the axis");
    /// assert!(offset.surface.eval(0.0, 3.0).coincides(Vec3::new(7.0, 0.0, 3.0), 1e-12));
    /// assert_eq!(offset.shift, Vec2::ZERO);
    /// ```
    fn offset(&self, distance: f64, region: Box2) -> Result<SurfaceOffset, SurfaceOffsetError>;

    /// How far the surface over `region` can be offset to the side `side` before nothing of it is left: the largest
    /// distance from a place of the region along the normal to the first centre of curvature there. From it on the
    /// offset over the region is turned inside out at every place.
    ///
    /// # Returns
    /// The distance, exact for a cylinder, a sphere, a cone and a torus; for a round (a blend surface with a circle of
    /// one radius) the radius of its balls, a bound: where the edge it runs along bends more tightly nothing may be
    /// left before. None where a place of the region has no centre on that side, or where that is not known: for every
    /// other surface, and for a round that has no cross section where it is asked for one.
    ///
    /// # Parameters
    /// - `region`: the box of (u, v), not empty, in which every place is asked. The centres of these surfaces lie the
    ///   same all along u, so that the box of a face of one piece gives the reach of the face.
    ///
    /// # Cost
    /// O(1); for a round one cross section.
    ///
    /// # Examples
    /// ```
    /// use pm_geometric_algorithms::prelude::*;
    /// use pm_geometry::{Cylinder, Frame, NormalSide, Surface, Torus};
    /// use pm_numerics::{Box2, Vec2, Vec3};
    ///
    /// // The normals of a cylinder and of a torus point away from the axis and from the middle circle.
    /// let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    /// let region = Box2::new(Vec2::new(0.0, 3.0), Vec2::new(1.0, 3.2));
    /// let cylinder = Surface::Cylinder(Cylinder::new(frame, 3.0));
    /// assert_eq!(cylinder.offset_reach(NormalSide::Negative, region), Some(3.0));
    /// assert_eq!(cylinder.offset_reach(NormalSide::Positive, region), None);
    /// // The inside of a ring lies about its axis: 20 from it, less the 5 of the tube.
    /// let ring = Surface::Torus(Torus::new(frame, 20.0, 5.0));
    /// let reach = ring.offset_reach(NormalSide::Positive, region).expect("about its axis");
    /// assert!((15.0..15.3).contains(&reach));
    /// ```
    fn offset_reach(&self, side: NormalSide, region: Box2) -> Option<f64>;

    /// Whether the turns of a surface that a screw carries meet: two places of the surface over `region` are one point
    /// within `tol`, for a sweep by a screw ([`pm_geometry::SweepMotion::screw`]) and an offset surface on one, whose
    /// profile may lie in any plane or in none. E.g. the skin of a spring moved outward by more than half the gap
    /// between its turns. Decided on the section of the surface across its axis, which is one curve for the whole
    /// surface.
    ///
    /// # Returns
    /// None where the section does not tell it: for every other surface, for one that comes within `tol` of the axis of
    /// the screw or reaches half a turn around it from the start of its profile, and where no curve is fitted to the
    /// section.
    ///
    /// # Parameters
    /// - `region`: the box of (u, v) of which every two places are asked, along u at most a period.
    /// - `tol`: how near two places lie that meet, in mm.
    ///
    /// # Preconditions
    /// `region` is bounded and has a width in both directions; `tol` > 0.
    ///
    /// # Errors
    /// Those of [`GeometricAlgorithmsCurve::intersect_curve_in_plane`] for the section with itself.
    ///
    /// # Cost
    /// O(1) for a surface no screw carries. Otherwise the fit of the section, some hundred points of the surface, and
    /// the intersection of the section with itself and with a copy per turn that its extent along the axis spans.
    ///
    /// # Examples
    /// ```
    /// use std::{f64::consts::TAU, sync::Arc};
    ///
    /// use pm_geometric_algorithms::prelude::*;
    /// use pm_geometry::{Circle, Curve, Frame, Surface, SurfaceCurve, SweepSurface, Twist};
    /// use pm_numerics::{Box2, Vec2, Vec3};
    ///
    /// // A spring of two turns of the radius 30 that rise by 20 each, of a wire drawn in a plane through the axis.
    /// let axis = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    /// let helix = Curve::Surface(Arc::new(SurfaceCurve::helix(&axis, 30.0, 40.0, 2.0, false, 0.0)));
    /// let spring = |wire: f64| {
    ///     let round = Frame::new(Vec3::X * 30.0, Vec3::Y, Vec3::X).expect("not parallel");
    ///     let round = Curve::Circle(Circle::new(round, wire));
    ///     Surface::Sweep(Arc::new(SweepSurface::new(round, helix.clone(), Vec3::Z, 0.0, Twist::Rate(0.0))))
    /// };
    /// let region = Box2::new(Vec2::ZERO, Vec2::new(TAU, 1.0));
    /// assert_eq!(spring(9.9).screw_turns_meet(region, 1e-5), Ok(Some(false)));
    /// assert_eq!(spring(10.1).screw_turns_meet(region, 1e-5), Ok(Some(true)));
    /// // Less than a turn has nothing beside it.
    /// let short = Box2::new(Vec2::ZERO, Vec2::new(TAU, 0.4));
    /// assert_eq!(spring(10.1).screw_turns_meet(short, 1e-5), Ok(Some(false)));
    /// ```
    fn screw_turns_meet(&self, region: Box2, tol: f64) -> Result<Option<bool>, IntersectionError>;

    /// Whether the offset of the surface by `distance` is turned inside out at every place of `region`: the distance
    /// reaches a centre of curvature everywhere, or passes it, or comes to within the least size of a feature of it
    /// ([`GeometricAlgorithmsSurface::offset_reach`]). Such a surface has no offset anywhere in the region
    /// ([`GeometricAlgorithmsSurface::offset`]), and a face on it keeps no region where its body is offset. False where
    /// something is left, and where that is not known.
    ///
    /// # Parameters
    /// - `distance`: the signed distance along the normal of the surface, in mm.
    /// - `region`: as for [`GeometricAlgorithmsSurface::offset_reach`].
    ///
    /// # Preconditions
    /// `distance` is finite.
    ///
    /// # Cost
    /// That of [`GeometricAlgorithmsSurface::offset_reach`].
    ///
    /// # Examples
    /// ```
    /// use pm_geometric_algorithms::prelude::*;
    /// use pm_geometry::{Cone, Cylinder, Frame, Surface};
    /// use pm_numerics::{Box2, Vec2, Vec3};
    ///
    /// // A cylinder of radius 3 whose normal points away from its axis: towards the axis by 4 nothing is left of it.
    /// let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    /// let region = Box2::new(Vec2::new(0.0, 0.0), Vec2::new(1.0, 2.0));
    /// let cylinder = Surface::Cylinder(Cylinder::new(frame, 3.0));
    /// assert!(cylinder.inverted_over(-4.0, region));
    /// assert!(!cylinder.inverted_over(-2.0, region) && !cylinder.inverted_over(4.0, region));
    /// // Of a cone of that radius that opens, the wider end is left.
    /// assert!(!Surface::Cone(Cone::new(frame, 3.0, 0.5)).inverted_over(-4.0, region));
    /// ```
    fn inverted_over(&self, distance: f64, region: Box2) -> bool;

    /// The offset of the surface by `distance` over the parts `held` ([`GeometricAlgorithmsSurface::offset`]), with
    /// room around each: over as much of the parts `around` as the offset is a surface over. For what is followed
    /// along the border of what is held and needs the offset on either side of it, e.g. the intersection of two
    /// offsets along a new edge.
    ///
    /// A region given as parts is needed over its parts, not over all of their box, which may hold places beyond
    /// them where the surface has a centre of curvature closer than the distance: an offset surface is proven over
    /// each part; a closed form and a fit are a surface over the box of the parts, a fit being one rectangle.
    ///
    /// The offset over all of `around` is taken where there is one. Otherwise a closed form, which is a surface over
    /// all of its own domain, is the offset over `held` and keeps the part of the box of `around` it is defined over
    /// (a cone up to its apex, a torus about a negative middle radius up to its pole). A proven or fitted offset holds
    /// over the region it was made for: it is the offset over the largest region it is found over of those whose
    /// parts hold those of `held` and the same share of the room of each on every side, the share found by halving it
    /// three times, to an eighth of the room.
    ///
    /// # Parameters
    /// - `distance`: the signed distance along the normal of the surface, in mm.
    /// - `held`: the parts of the parameter plane of the surface the offset is needed over.
    /// - `around`: per part of `held`, that part with the room wanted around it.
    ///
    /// # Returns
    /// The offset, and the box of the parts of the parameter plane of the surface it is given over: that of `around`,
    /// or a box between those of `held` and `around`.
    ///
    /// # Preconditions
    /// `held` is not empty; those of [`GeometricAlgorithmsSurface::offset`] for every part; `around` has as many
    /// parts as `held`, each containing the part of `held` at its place.
    ///
    /// # Errors
    /// Those of [`GeometricAlgorithmsSurface::offset`] over the parts of `held`.
    ///
    /// # Cost
    /// That of [`GeometricAlgorithmsSurface::offset`] over the box of `around`, the proof of an offset surface per
    /// part; where that fails, over `held` as well, and for a proven or fitted offset over three regions between
    /// the two.
    ///
    /// # Examples
    /// ```
    /// use pm_geometric_algorithms::prelude::*;
    /// use pm_geometry::{Cone, Frame, Surface};
    /// use pm_numerics::{Box2, Vec2, Vec3};
    ///
    /// // A cone of radius 5 at its origin, offset towards its axis by 6: the offset has its apex above the origin.
    /// // Over v in [4, 6] it is a surface; of the room down to v = −1 it has what lies above its apex.
    /// let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    /// let cone = Surface::Cone(Cone::new(frame, 5.0, 0.4));
    /// let held = Box2::new(Vec2::new(0.0, 4.0), Vec2::new(1.0, 6.0));
    /// let around = Box2::new(Vec2::new(0.0, -1.0), Vec2::new(1.0, 7.0));
    /// assert!(cone.offset(-6.0, around).is_err());
    /// let (_, has) = cone.offset_with_room(-6.0, &[held], &[around]).expect("above the apex");
    /// assert!(has.min.y > -1.0 && has.min.y < 4.0);
    /// assert_eq!(has.max.y, 7.0);
    /// ```
    fn offset_with_room(
        &self,
        distance: f64,
        held: &[Box2],
        around: &[Box2],
    ) -> Result<(SurfaceOffset, Box2), SurfaceOffsetError>;

    /// The drafted surface of the surface about the neutral plane P of `draft`, and the map μ of the parameters that
    /// takes a point of the surface onto it: the ruled surface T(u, v) = N(u) + v · (cos α · d − sin α · m(u)) through
    /// the neutral curve N, where the rulings of the surface meet P, with d the pull, α the draft angle and m the unit
    /// direction in P across N out of the material, so that the part narrows along d. Each ruling of the surface turns
    /// about its foot on N onto the ruling of T there, and a point keeps its length along it: T(μ(u, v)) is the image of
    /// the point at (u, v). The kind of the surface decides:
    ///
    /// | Surface | Rulings and feet | Drafted surface | μ |
    /// |---|---|---|---|
    /// | plane, not parallel to P | its lines across the line L in which it meets P | the plane turned about L, its frame turned rigidly | the identity |
    /// | cylinder or cone about an axis along d, the cone reaching P off its apex | its generators; its circle in P | the cone of half angle α through that circle | u kept up to a shift; v from P, in the sense the cone widens |
    /// | extrusion along d whose profile lies in a plane across d | its lines along d; the profile moved into P | the sweep of the new ruling along the profile | the axes exchanged; v from P |
    /// | sweep of a line across a spine in a plane across d, without twist (a drafted surface) | its lines; where they meet P, at one parameter of the line | the sweep of the new ruling along that spine | u from P |
    /// | plane parallel to P, a ruling along P, a cone whose half does not reach P or has its apex in it | – | [`DraftRefusal::NoNeutralCurve`] | – |
    /// | any other surface, or one of the above along another direction | – | [`DraftRefusal::NotDraftable`] | – |
    ///
    /// The drafted surface of a surface ruled along a spine is the sweep of its ruling through the foot at one place of
    /// the spine, carried along it without twist ([`GeometricAlgorithmsCurve::sweep_along`]): a plane along a straight
    /// spine, the cone of the turn of the ruling about the axis of a circle, a sweep surface otherwise. Its spine is the
    /// curve the surface carries its rulings along, or any curve of the same frame: the circle of a cylinder or a cone
    /// in P, the profile of an extrusion (its fit over the range of `region` for a curve without its higher
    /// derivatives, [`GeometricAlgorithmsCurve::spine`]), the spine of the sweep. Where an axis, a direction or the
    /// plane of a profile lies along d within `tol`, the drafted surface is built about it, so that its rulings lie
    /// exactly across its spine; the neutral curve then lies within `tol` of P over the face.
    ///
    /// A drafted surface folds where v · sin α · κ = 1, κ the curvature of N bent around the material: a cone ends at
    /// its apex, a sweep surface where its rulings reach the centres of curvature of its spine. Over the range of the
    /// rulings from N to the far side of `region` the sweep is taken analytic only where no such fold lies in it, so
    /// that a region beyond a fold keeps the sweep surface, whose proof
    /// ([`pm_geometry::SweepSurface::runs_forward_over`]) refuses it. Proving the drafted surface regular over what a
    /// face needs of it is up to whoever builds on it.
    ///
    /// # Parameters
    /// - `region`: the region of the parameter plane of the face: the box whose size is the lever of the directions,
    ///   and whose range across the rulings places the ruling and the fit of a profile.
    /// - `draft`: the neutral plane, the pull and the angle.
    /// - `outside`: the side of the normal of the surface out of the material, the side the face faces.
    /// - `tol`: the tolerance of the decisions, a length: directions by angle times the size of `region` on the
    ///   surface, the radius of a cone at P.
    ///
    /// # Returns
    /// The drafted surface and μ, a map that keeps the axes of the parameter plane or exchanges them.
    ///
    /// # Preconditions
    /// `region` is bounded, not empty and lies in the domain of the surface; `tol` > 0.
    ///
    /// # Errors
    /// [`DraftRefusal::NoNeutralCurve`] and [`DraftRefusal::NotDraftable`] as in the table; `NotDraftable` as well where
    /// the fit of a profile does not reach its accuracy.
    ///
    /// # Cost
    /// The box of the surface over `region`, the frame of a motion and [`GeometricAlgorithmsCurve::sweep_along`]; for a
    /// profile without its higher derivatives its fit.
    ///
    /// # Examples
    /// ```
    /// use pm_geometric_algorithms::prelude::*;
    /// use pm_geometric_algorithms::Draft;
    /// use pm_geometry::{Cylinder, Frame, NormalSide, Surface, SurfaceEval};
    /// use pm_numerics::{Box2, Vec2, Vec3};
    ///
    /// // A boss of radius 10 drafted by 3° about its foot at z = 0 with the pull up: a cone narrowing upwards.
    /// let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    /// let boss = Surface::Cylinder(Cylinder::new(frame, 10.0));
    /// let region = Box2::new(Vec2::new(0.0, 0.0), Vec2::new(6.0, 20.0));
    /// let draft = Draft::new(Vec3::ZERO, Vec3::Z, 3f64.to_radians());
    /// let (cone, map) = boss.drafted(region, &draft, NormalSide::Positive, 1e-6).expect("a cone");
    /// assert!(matches!(cone, Surface::Cone(_)));
    /// // The foot stays; the top circle at the length 20 along the ruling lies 20 · sin 3° further in.
    /// let at = |u: f64, v: f64| {
    ///     let uv = map.global(Vec2::new(u, v));
    ///     cone.eval(uv.x, uv.y)
    /// };
    /// assert!(at(1.0, 0.0).dist(boss.eval(1.0, 0.0)) < 1e-9);
    /// let top = at(1.0, 20.0);
    /// assert!((Vec2::new(top.x, top.y).length() - (10.0 - 20.0 * 3f64.to_radians().sin())).abs() < 1e-9);
    /// ```
    fn drafted(
        &self,
        region: Box2,
        draft: &Draft,
        outside: NormalSide,
        tol: f64,
    ) -> Result<(Surface, Frame2), DraftRefusal>;

    /// The surface of a piece of a blend between `left` and `right` along `edge` over [t0, t1], with its contact and
    /// cross curves: folded where the types allow it, otherwise the procedural
    /// [`BlendSurface`](pm_geometry::BlendSurface) through [`Blended::new`], its first cross section found at `start`
    /// (see [`BlendSurface::new`](GeometricAlgorithmsBlendSurface::new)).
    ///
    /// Folding:
    ///
    /// 1. **Symmetry** of the edge (a line or a circle); folded only if `on_supports`, both supports keep their shape
    ///    under it ([`Surface::invariant_under`]) and the courses of the section are constant.
    /// 2. **Cross section at t0**, in the plane perpendicular to the edge at E = edge(t0) (for a rotation the half
    ///    plane through the axis): every support is a line or a circle there, moved by r to the side `centre` of its
    ///    normal; the centre M is where both meet, of two such points the one nearer to E. Every contact point is the
    ///    foot of M on its support.
    /// 3. **Surface:** for a translation the cylinder about the path of M with radius r, for a rotation the torus about
    ///    the axis with the major radius ρ(M) and the minor radius r, or the sphere about M where M lies on the axis
    ///    within the linear resolution (then taken onto it); where M lies beyond the axis by less than r, the lemon
    ///    torus with ρ(M) < 0, whose band folds beyond the axis ([`Blended::apex`]). A rotation with a contact point on
    ///    the far side of the axis does not fold unless M lies there too, nor one with a contact point on the axis
    ///    unless the surface is the sphere: such a blend is procedural. The frames are chosen so that u is the
    ///    parameter of the edge and the contact and cross curves are lines of constant parameter: the cylinder with the
    ///    frame (M − t0·d, −d, e) and the parameters (v, −u), the torus and the sphere with the frame (o + h(M)·z, z,
    ///    x) and (u, v + β), β the angle of e in the half plane.
    /// 4. **Facing of the normal:** the normal of the surface at the shoulder point against e.
    ///
    /// A chamfer follows steps 1 and 2 with one offset per support; its surface and map are those of the line through
    /// its contact points ([`Surface::fold_chord`]), a cone up to its apex where one of them lies beyond the axis on a
    /// plane or a sphere ([`Blended::apex`]). A chamfer that does not fold fails.
    ///
    /// # Parameters
    /// - `left`: the support at negative place on the cross section, with the side of its normal the centre lies on.
    /// - `right`: the support at positive place, likewise.
    /// - `section`: the shape of the cross section and the courses of its sizes along the edge, in model units.
    /// - `edge`: the curve the ball rolls along; its parameter becomes u of the blend.
    /// - `t0`: the start of the piece on `edge`; a folded blend takes its cross section here.
    /// - `t1`: the end of the piece. Only the procedural surface uses it, a folded one reaches along the whole edge.
    /// - `on_supports`: `edge` lies on both supports. Only the caller knows this from the topology; without it nothing
    ///   folds.
    /// - `start`: where the first cross section of a procedural surface is found. A folded blend ignores it.
    ///
    /// # Returns
    /// The blend. Folded, `surface` is a cylinder, torus or sphere (a chamfer: a plane, cone or cylinder) and
    /// `symmetry` is set; otherwise `surface` is a [`BlendSurface`](pm_geometry::BlendSurface) and `symmetry` is
    /// empty. With `normal_reversed` the normal of `surface` points towards the centre of the cross section instead of
    /// away from it.
    ///
    /// # Preconditions
    /// With `on_supports` the edge lies on both supports over its range; the left support lies at negative place on
    /// the cross section (see [`SupportSide`](pm_geometry::SupportSide)), otherwise a bug of the caller. A blend that
    /// does not fold also has t0 < t1 and a start at a cross section at t0 or t1.
    ///
    /// # Errors
    /// [`BlendSurfaceError::NoSection`] with the place that has no cross section. Folded this is always t0: no ball of
    /// the radius touches both supports on their sides, or its centre lies beyond the axis of the edge by the radius or
    /// more, where its tube no longer crosses the axis; for a chamfer also where its centre is not decided (supports
    /// nearly parallel) or a support ends at the axis before its contact point. Otherwise it is the first t without
    /// a cross section. [`BlendSurfaceError::TooNarrow`] for a chamfer whose contact points lie closer than the minimum
    /// size. [`BlendSurfaceError::Unsupported`] for a chamfer whose offsets vary, that lies on a curve or runs out, or
    /// whose chord lies beyond the axis without an apex.
    ///
    /// # Cost
    /// Folded O(1): the cross sections of the supports, the meeting of two lines or circles, a few evaluations; one
    /// small allocation for the points of the meeting besides the result. Otherwise that of
    /// [`BlendSurface::new`](GeometricAlgorithmsBlendSurface::new) and two contact curves.
    ///
    /// # Examples
    /// ```
    /// use std::sync::Arc;
    ///
    /// use pm_geometric_algorithms::prelude::*;
    /// use pm_geometry::{BlendSection, BlendStart, BlendSupport, Curve, Frame, Law, Line, NormalSide, Plane, Surface};
    /// use pm_numerics::{Vec2, Vec3};
    ///
    /// let plane = |origin, normal| Surface::Plane(Plane::new(Frame::new(origin, normal, Vec3::X).expect("a frame")));
    /// let front = plane(Vec3::ZERO, -Vec3::Y);
    /// let top = plane(Vec3::new(0.0, 0.0, 10.0), Vec3::Z);
    /// let edge = Curve::Line(Line::new(Vec3::new(0.0, 0.0, 10.0), Vec3::X));
    ///
    /// // A line between two planes keeps its shape along itself: the blend is a cylinder, and the ball of radius 2
    /// // sits at distance 2 behind both planes.
    /// let blended = Surface::blend(
    ///     &BlendSupport::Surface(front, NormalSide::Negative),
    ///     &BlendSupport::Surface(top, NormalSide::Negative),
    ///     &Arc::new(BlendSection::circular(Law::Constant(2.0))),
    ///     &edge,
    ///     0.0,
    ///     5.0,
    ///     true,
    ///     BlendStart::Edge([Vec2::ZERO, Vec2::ZERO]),
    /// )
    /// .expect("a ball of radius 2 fits between two perpendicular planes");
    /// assert!(matches!(blended.surface, Surface::Cylinder(_)));
    /// assert!(blended.centre_at(3.0).dist(Vec3::new(3.0, 2.0, 8.0)) < 1e-12);
    /// ```
    #[allow(
        clippy::too_many_arguments,
        reason = "the parameters of a blend surface, as the geometry names them, and the start of its Newton"
    )]
    fn blend(
        left: &BlendSupport,
        right: &BlendSupport,
        section: &Arc<BlendSection>,
        edge: &Curve,
        t0: f64,
        t1: f64,
        on_supports: bool,
        start: BlendStart,
    ) -> Result<Blended, BlendSurfaceError>;

    /// [`Surface::blend`] over `range` = (t0, t1) of an edge that opens towards `opening` at t0: the direction from the
    /// edge between its two faces, which of two balls that touch both supports equally near the edge lie on that side.
    /// Where the supports are tangent along the edge (a blade of material between a plane and a cylinder), the
    /// surfaces go on beyond the edge, and the ball beside the faces lies as near as the one between them; only the
    /// faces tell them apart. A blend surface along an edge that `continuation` continues beyond the ends of the data
    /// of its curve lies along its pieces there
    /// ([`BlendSurface::new_continued`](GeometricAlgorithmsBlendSurface::new_continued)).
    ///
    /// # Preconditions
    /// As for [`Surface::blend`]; `continuation` continues `edge`.
    ///
    /// # Errors
    /// As for [`Surface::blend`].
    ///
    /// # Cost
    /// As for [`Surface::blend`].
    #[allow(
        clippy::too_many_arguments,
        reason = "the parameters of a blend surface, as the geometry names them, and the start of its Newton"
    )]
    fn blend_opening(
        left: &BlendSupport,
        right: &BlendSupport,
        section: &Arc<BlendSection>,
        edge: &Curve,
        range: (f64, f64),
        on_supports: bool,
        start: BlendStart,
        opening: Option<Vec3>,
        continuation: Option<Arc<dyn Continuation>>,
    ) -> Result<Blended, BlendSurfaceError>;

    /// The surface over `region` as a bicubic NURBS surface with the same parameters, fitted until it lies within
    /// `accuracy` of the surface in space ([`NurbsSurface::fit_within`]), periodic in a direction in which `region` is one period of the surface. With the largest deviation measured. For a surface that has no form
    /// where it goes, e.g. a procedural surface written to a file. The fit starts at the spans of the surface, without
    /// a boundary within the parameter resolution of the one before or of the end.
    ///
    /// # Parameters
    /// - `region`: the region of the parameter plane fitted, the knot range of the result.
    /// - `accuracy`: the largest deviation at the places of measurement, in mm; between them it is at most
    ///   [`pm_geometry::FIT_BETWEEN_PLACES`] times that.
    ///
    /// # Returns
    /// The NURBS surface and the largest deviation measured.
    ///
    /// # Preconditions
    /// `region` is bounded, lies in the domain of the surface and has a width in both directions; `accuracy` is positive.
    ///
    /// # Errors
    /// [`IntersectionError::NotConverged`] at the middle of `region` if the fit does not reach its accuracy, e.g. at a
    /// pole the fit can only come close to.
    ///
    /// # Cost
    /// That of [`NurbsSurface::fit_within`], with the surface as the exact points.
    ///
    /// # Examples
    /// ```
    /// use pm_geometric_algorithms::prelude::*;
    /// use pm_geometry::{Frame, Sphere, Surface, SurfaceEval};
    /// use pm_numerics::{Box2, FIT_ACCURACY, Vec2, Vec3};
    ///
    /// // A zone of a sphere, all the way around: periodic in u, fitted to the accuracy.
    /// let sphere = Surface::Sphere(Sphere::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("frame"), 10.0));
    /// let zone = Box2::new(Vec2::new(0.0, -0.5), Vec2::new(std::f64::consts::TAU, 0.5));
    /// let (fitted, error) = sphere.fitted(zone, FIT_ACCURACY).expect("a smooth surface");
    /// assert!(error <= FIT_ACCURACY);
    /// assert!(fitted.u_knots().is_periodic());
    /// assert!(fitted.eval(1.0, 0.2).dist(sphere.eval(1.0, 0.2)) < 2.0 * FIT_ACCURACY);
    /// ```
    fn fitted(&self, region: Box2, accuracy: f64) -> Result<(NurbsSurface, f64), IntersectionError>;

    /// The surface between four sides in its parameter plane as a bicubic NURBS surface over the unit square, fitted
    /// until it lies within `accuracy` of the surface in space: at (s, t) for the surface at the point (s, t) of the
    /// map of the sides ([`SidesMap::point`]). For a surface that is regular between the sides but not over the whole
    /// rectangle around them, which [`GeometricAlgorithmsSurface::fitted`] fits: e.g. a round whose section folds
    /// beyond a side that runs across it at a slant. The fit starts where a side goes from one piece to the next
    /// ([`SidesMap::bends`]).
    ///
    /// # Parameters
    /// - `map`: the map of the sides on this surface.
    /// - `accuracy`: as in [`GeometricAlgorithmsSurface::fitted`].
    ///
    /// # Returns
    /// The NURBS surface, whose normal S_s × S_t points along that of the surface where the sides run round a positive
    /// area of the parameter plane and against it otherwise, and the largest deviation measured.
    ///
    /// # Preconditions
    /// `map` was made on this surface; `accuracy` is positive.
    ///
    /// # Errors
    /// [`IntersectionError::NotConverged`] at the middle of the map if the map folds or leaves the domain of the
    /// surface, or if the fit does not reach its accuracy, e.g. where the surface or the map is not regular or a side
    /// has a kink.
    ///
    /// # Cost
    /// That of [`NurbsSurface::fit_within`], with a point of the map (four curves in the parameter plane) and of the
    /// surface as an exact point.
    ///
    /// # Examples
    /// ```
    /// use pm_geometric_algorithms::prelude::*;
    /// use pm_geometry::{Cylinder, Frame, Line2, PCurve, SidePiece, SidesMap, Surface, SurfaceEval};
    /// use pm_numerics::{FIT_ACCURACY, Vec2, Vec3};
    ///
    /// // A part of a cylinder between two rulings, its lower end slanted in the parameter plane.
    /// let cylinder = Surface::Cylinder(Cylinder::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("frame"), 10.0));
    /// let side = |from: Vec2, to: Vec2| {
    ///     let length = (to - from).length();
    ///     let curve = PCurve::Line2(Line2::new(from, (to - from) * (1.0 / length)));
    ///     vec![SidePiece { curve, t0: 0.0, t1: length, reversed: false }]
    /// };
    /// let c = [Vec2::new(0.0, 0.0), Vec2::new(1.0, 2.0), Vec2::new(1.0, 5.0), Vec2::new(0.0, 5.0)];
    /// let map = SidesMap::new(&cylinder, [0, 1, 2, 3].map(|k| side(c[k], c[(k + 1) % 4]))).expect("four sides");
    /// let (fitted, error) = cylinder.fitted_between(&map, FIT_ACCURACY).expect("a smooth surface");
    /// assert!(error <= FIT_ACCURACY);
    /// let uv = map.point(0.3, 0.6);
    /// assert!(fitted.eval(0.3, 0.6).dist(cylinder.eval(uv.x, uv.y)) < 2.0 * FIT_ACCURACY);
    /// ```
    fn fitted_between(&self, map: &SidesMap, accuracy: f64) -> Result<(NurbsSurface, f64), IntersectionError>;

    /// The same surface with data over a larger window, where its data end before its definition does
    /// ([`DomainLimit::EndOfData`]): a blend surface with the next chunk of its fit beyond each such end
    /// ([`GeometricAlgorithmsBlendSurface::extended`]). The surface of whoever needs it beyond its data, e.g. of a
    /// face that grows; asked again, the window grows again, each chunk twice as long as the one before it. Empty
    /// for a surface whose definition gives no more: every surface that is not a blend surface (it is defined
    /// wherever its domain reaches), a blend surface around a closed edge, and one whose data end for reasons of
    /// their own (no cross section beyond, the extent of the model).
    ///
    /// # Cost
    /// The fit of one chunk per end of a blend surface; O(1) otherwise.
    ///
    /// # Examples
    /// ```
    /// use pm_geometric_algorithms::prelude::*;
    /// use pm_geometry::{Frame, Plane, Surface};
    /// use pm_numerics::Vec3;
    ///
    /// // A plane is defined everywhere: it has no window to enlarge.
    /// let plane = Surface::Plane(Plane::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel")));
    /// assert!(plane.with_more_data().is_none());
    /// ```
    fn with_more_data(&self) -> Option<Surface>;

    /// This surface with data over the range of u of `region` as well, where its data are a window of its definition
    /// that does not hold that range (a blend surface on an open edge): the surface extended to its window and that
    /// range together ([`GeometricAlgorithmsBlendSurface::extended`]), up to where its definition ends. The surface of
    /// a face one of whose curves lies on more of it than the face had: a face holds the data its curves lie on. Empty
    /// where the data hold the range, ends within the parameter resolution counting as held, and for a surface without
    /// a window.
    ///
    /// # Preconditions
    /// `region` is finite in u.
    ///
    /// # Cost
    /// O(1) where the data hold the range; else the chunks the surface lacks.
    ///
    /// # Examples
    /// ```
    /// use pm_geometric_algorithms::prelude::*;
    /// use pm_geometry::{Frame, Plane, Surface};
    /// use pm_numerics::{Box2, Vec2, Vec3};
    ///
    /// // A plane has no window: it holds every region.
    /// let plane = Surface::Plane(Plane::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel")));
    /// assert!(plane.with_data_over(Box2::new(Vec2::new(-1e6, 0.0), Vec2::new(1e6, 1.0))).is_none());
    /// ```
    fn with_data_over(&self, region: Box2) -> Option<Surface>;
}

/// The extension of the geometric algorithms on [`PCurve`].
pub trait GeometricAlgorithmsPCurve {
    /// The curve in space this curve describes on `plane`, with the same parameter; the mirror of
    /// [`GeometricAlgorithmsCurve::on_plane`]. Exact, because the map of the plane is affine: a line, a circle or an
    /// ellipse folds to its analytic type, a side of an intersection curve becomes a curve on the plane.
    ///
    /// # Preconditions
    /// A line has a direction of length 1 within the angular resolution, because a line in space has the arc length
    /// as parameter.
    fn on(&self, plane: &Plane) -> Curve;

    /// Intersects the curve over [t0, t1] with `other` over [s0, s1] in the parameter plane, as
    /// [`GeometricAlgorithmsCurve::intersect_curve`] does in space: both curves are carried onto the plane z = 0, where
    /// (u, v) are (x, y), and intersected there; the positions of the result are (u, v, 0). `tol` is a distance in the
    /// parameter plane, converted by the caller. Lying in one plane, a line against a curve without a closed form is
    /// intersected by the signed distance of the curve from the line, without projections onto the curve. A pair
    /// without a closed form is intersected over the hull of the spans of each curve that the other reaches within the
    /// tolerance (a line by its segment), which finds the same within the tolerance as the whole ranges.
    ///
    /// A line and a circle meet any curve at a `tol` as fine as the numbers hold. Two other curves are measured by
    /// projections, which are accurate to [`PROJECTION_TARGET`]: at a finer `tol` a crossing of them can go unreported.
    ///
    /// # Preconditions
    /// As for [`GeometricAlgorithmsPCurve::on`] (a line has a direction of length 1) and for
    /// [`GeometricAlgorithmsCurve::intersect_curve`].
    ///
    /// # Errors
    /// As for [`GeometricAlgorithmsCurve::intersect_curve`].
    ///
    /// # Cost
    /// Without a closed form the spans of both curves and a box per span, then the general way over the hulls; a long
    /// curve that a short one meets in a few spans costs those spans, not its whole range.
    fn intersect_pcurve(
        &self,
        other: &PCurve,
        t0: f64,
        t1: f64,
        s0: f64,
        s1: f64,
        tol: f64,
    ) -> Result<CurveIntersection, IntersectionError>;

    /// Interior parameters where this PCurve meets the specified Surface
    /// parameter lines. Each isolated crossing or touch contributes its
    /// parameter. An overlap contributes both ends. Omit meetings within
    /// parameter resolution of either end of the requested interval.
    ///
    /// # Parameters
    /// - `interval` is the part of this PCurve to intersect.
    /// - `shift` translates this PCurve into the coordinates of the lines.
    /// - `lines` are the parameter lines in the target frame.
    ///
    /// # Returns
    /// Increasing parameters of the PCurve. Coincident meetings at parameter
    /// resolution contribute one cut, even across several lines.
    ///
    /// # Preconditions
    /// The finite, increasing interval lies in the PCurve domain. Its span
    /// boxes are finite. The PCurve meets the requirements of [`Self::intersect_pcurve`].
    ///
    /// # Errors
    /// [`SolveError::NotConverged`] if a line intersection fails.
    ///
    /// # Cost
    /// For s spans and m lines, O(sm) box tests; per surviving
    /// pair a root search on a span along which the coordinate is
    /// monotone, else one [`Self::intersect_prepared`]. For k meetings,
    /// O(k log k) to unite overlaps and sort. O(s + m + k) storage.
    /// No span computation or result allocation without lines.
    ///
    /// # Examples
    /// ```
    /// use pm_geometric_algorithms::GeometricAlgorithmsPCurve;
    /// use pm_geometry::{Line2, ParameterAxis, PCurve, Singularity, SingularityKind};
    /// use pm_numerics::Vec2;
    /// let path = PCurve::Line2(Line2::new(Vec2::ZERO, Vec2::X));
    /// let joint = Singularity::new(ParameterAxis::V, 0.5, SingularityKind::Joint(3));
    /// assert_eq!(path.parameter_crossings((0.0, 1.0), Vec2::ZERO, &[joint]), Ok(vec![0.5]));
    /// ```
    fn parameter_crossings(
        &self,
        interval: (f64, f64),
        shift: Vec2,
        lines: &[Singularity],
    ) -> Result<Vec<f64>, SolveError>;

    /// [`GeometricAlgorithmsPCurve::intersect_pcurve`] of the curve over [t0, t1] with `other` over the range it is
    /// prepared for ([`PreparedPCurve`]), for the many intersections with one curve: the result is the same, and what
    /// `other` keeps (the boxes of its spans, its image in the plane z = 0) is built once for all of them.
    ///
    /// # Parameters
    /// - `other`: the second curve, prepared over its range.
    /// - `t0`: the start of the range of this curve.
    /// - `t1`: its end.
    /// - `tol`: the distance within which the curves count as meeting, in the parameter plane.
    ///
    /// # Returns
    /// What [`GeometricAlgorithmsPCurve::intersect_pcurve`] returns: the positions are (u, v, 0).
    ///
    /// # Preconditions
    /// As for [`GeometricAlgorithmsPCurve::intersect_pcurve`].
    ///
    /// # Errors
    /// As for [`GeometricAlgorithmsPCurve::intersect_pcurve`].
    ///
    /// # Cost
    /// That of [`GeometricAlgorithmsPCurve::intersect_pcurve`] without what `other` has kept.
    ///
    /// # Examples
    /// ```
    /// use pm_geometric_algorithms::{GeometricAlgorithmsPCurve, PreparedPCurve};
    /// use pm_geometry::{Line2, PCurve};
    /// use pm_numerics::{LINEAR_RESOLUTION, Vec2};
    ///
    /// let across = PCurve::Line2(Line2::new(Vec2::new(1.0, -1.0), Vec2::new(0.0, 1.0)));
    /// let u_axis = PreparedPCurve::new(PCurve::Line2(Line2::new(Vec2::ZERO, Vec2::new(1.0, 0.0))), 0.0, 2.0);
    /// // The line u = 1 meets the u axis once, 1 along each of them.
    /// let x = across.intersect_prepared(&u_axis, 0.0, 2.0, LINEAR_RESOLUTION).expect("converges");
    /// assert_eq!(x.points.len(), 1);
    /// assert!((x.points[0].t - 1.0).abs() < 1e-9 && (x.points[0].s - 1.0).abs() < 1e-9);
    /// ```
    fn intersect_prepared(
        &self,
        other: &PreparedPCurve,
        t0: f64,
        t1: f64,
        tol: f64,
    ) -> Result<CurveIntersection, IntersectionError>;

    /// Whether this curve over [t0, t1] comes within `tol` of `other` over its range: whether
    /// [`GeometricAlgorithmsPCurve::intersect_prepared`] finds a point or a section, for a caller that does not ask
    /// where. True as well where the intersection fails, which leaves a meeting possible.
    ///
    /// # Preconditions
    /// As for [`GeometricAlgorithmsPCurve::intersect_prepared`].
    ///
    /// # Cost
    /// For a line against a NURBS curve O(degree) per piece of it, unless they come near each other only between the
    /// ends of its pieces and without a clean crossing; otherwise that of
    /// [`GeometricAlgorithmsPCurve::intersect_prepared`].
    ///
    /// # Examples
    /// ```
    /// use pm_geometric_algorithms::{GeometricAlgorithmsPCurve, PreparedPCurve};
    /// use pm_geometry::{Line2, PCurve};
    /// use pm_numerics::{LINEAR_RESOLUTION, Vec2};
    ///
    /// let u_axis = PreparedPCurve::new(PCurve::Line2(Line2::new(Vec2::ZERO, Vec2::X)), 0.0, 2.0);
    /// let across = PCurve::Line2(Line2::new(Vec2::new(1.0, -1.0), Vec2::Y));
    /// assert!(across.touches(&u_axis, 0.0, 2.0, LINEAR_RESOLUTION));
    /// assert!(!across.touches(&u_axis, 0.0, 0.5, LINEAR_RESOLUTION), "it ends below the axis");
    /// ```
    fn touches(&self, other: &PreparedPCurve, t0: f64, t1: f64, tol: f64) -> bool;

    /// The points and curves at a distance from this curve on `surface`, over [t0, t1] and beyond: the curve is
    /// continued beyond each end by the path of the surface with its direction and geodesic curvature there. For a
    /// boundary that moves between two places at two distances ([`Offsets::curve`]), and for the place at which a
    /// point lies at a distance ([`Offsets::point`]).
    ///
    /// # Parameters
    /// - `surface`: the surface in whose parameter plane the curve lies.
    /// - `t0`: the start of the range of the curve.
    /// - `t1`: the end of that range.
    ///
    /// # Returns
    /// The offsets of the curve ([`Offsets`]); nothing is computed beyond the two ends of the range.
    ///
    /// # Preconditions
    /// t0 < t1, both finite; the curve lies in the domain of `surface` over [t0, t1].
    ///
    /// # Errors
    /// [`OffsetError::SurfaceEnds`] where the surface has no normal at an end of the range;
    /// [`OffsetError::NotRegular`] where the curve has no tangent there.
    ///
    /// # Cost
    /// The second derivatives of the curve and of the surface at both ends.
    ///
    /// # Examples
    /// ```
    /// use pm_geometric_algorithms::Foot;
    /// use pm_geometric_algorithms::prelude::*;
    /// use pm_geometry::{Frame, Line2, PCurve, PCurveEval, Plane, Surface};
    /// use pm_numerics::{Vec2, Vec3};
    ///
    /// // A line along +u on a plane, from u = 0 to 10. Its left is +v.
    /// let plane = Surface::Plane(Plane::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel")));
    /// let line = PCurve::Line2(Line2::new(Vec2::ZERO, Vec2::new(1.0, 0.0)));
    /// let offsets = line.offsets_on(&plane, 0.0, 10.0).expect("regular");
    ///
    /// // 2 beyond its end and 3 to its left.
    /// let point = offsets.point(12.0, 3.0).expect("the plane goes on");
    /// assert!((point.uv - Vec2::new(12.0, 3.0)).length() < 1e-12);
    ///
    /// // From 3 to its left at its start to 5 at a place 2 beyond its end: a line that rises by 2 over 12.
    /// let (from, to) = (Foot { t: 0.0, distance: 3.0 }, Foot { t: 12.0, distance: 5.0 });
    /// let (rising, _) = offsets.curve(from, to, false).expect("the plane goes on");
    /// assert!((rising.eval(6.0) - Vec2::new(6.0, 4.0)).length() < 1e-6);
    /// ```
    fn offsets_on<'a>(&'a self, surface: &'a Surface, t0: f64, t1: f64) -> Result<Offsets<'a>, OffsetError>;

    /// [`GeometricAlgorithmsPCurve::offsets_on`] with the tangents, the speed and the curvature of `curve`, the same
    /// curve in space: for the lane of an edge, whose curve in space is the more exact of the two.
    ///
    /// # Parameters
    /// - `surface`: the surface in whose parameter plane the curve lies.
    /// - `curve`: the curve in space.
    /// - `t0`: the start of the range of the curve.
    /// - `t1`: the end of that range.
    ///
    /// # Returns
    /// The offsets of the curve.
    ///
    /// # Preconditions
    /// Those of [`GeometricAlgorithmsPCurve::offsets_on`]; `curve` lies at each parameter of the range where this curve
    /// does on the surface, within the tolerance of the edge.
    ///
    /// # Errors
    /// Those of [`GeometricAlgorithmsPCurve::offsets_on`].
    ///
    /// # Cost
    /// That of [`GeometricAlgorithmsPCurve::offsets_on`].
    ///
    /// # Examples
    /// ```
    /// use pm_geometric_algorithms::prelude::*;
    /// use pm_geometry::{Curve, Frame, Line, Line2, PCurve, Plane, Surface};
    /// use pm_numerics::{Vec2, Vec3};
    ///
    /// let plane = Surface::Plane(Plane::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel")));
    /// let line = PCurve::Line2(Line2::new(Vec2::ZERO, Vec2::new(1.0, 0.0)));
    /// let edge = Curve::Line(Line::new(Vec3::ZERO, Vec3::X));
    /// let offsets = line.offsets_along(&plane, &edge, 0.0, 10.0).expect("regular");
    /// let point = offsets.point(4.0, 3.0).expect("the plane goes on");
    /// assert!((point.uv - Vec2::new(4.0, 3.0)).length() < 1e-12);
    /// ```
    fn offsets_along<'a>(
        &'a self,
        surface: &'a Surface,
        curve: &'a Curve,
        t0: f64,
        t1: f64,
    ) -> Result<Offsets<'a>, OffsetError>;

    /// As [`GeometricAlgorithmsCurve::sample`], with the deviation measured in the parameter plane, e.g. for the
    /// boundaries of the regions of a sketch.
    ///
    /// # Preconditions
    /// t0 ≤ t1, both finite; `chord` > 0; `angle` > 0 if given.
    fn sample(&self, t0: f64, t1: f64, chord: f64, angle: Option<f64>) -> Vec<f64>;

    /// As [`GeometricAlgorithmsCurve::sample`] for the curve mapped onto `surface`, surface(pcurve(t)): the deviation
    /// of the chords and the angle of the tangents measured in space, e.g. to draw the curve of a lane.
    ///
    /// # Preconditions
    /// t0 ≤ t1, both finite; `chord` > 0; `angle` > 0 if given; the curve lies in the domain of `surface` over
    /// [t0, t1].
    ///
    /// # Cost
    /// O(points) evaluations of curve and surface, five per piece; one allocation for the result and one for the
    /// stack.
    fn sample_on(&self, surface: &Surface, t0: f64, t1: f64, chord: f64, angle: Option<f64>) -> Vec<f64>;

    /// As [`GeometricAlgorithmsPCurve::sample`], the polyline in the parameter plane, with the deviation of its chords
    /// from the curve measured on `surface`: a deviation in the plane counts by the largest stretch of the surface
    /// there, the factor by which it moves the point of the surface at most (to first order). E.g. the boundary of the
    /// region of a face within a distance on the face, where a straight piece in the plane stays one chord however the
    /// surface bends over it.
    ///
    /// # Preconditions
    /// t0 ≤ t1, both finite; `chord` > 0; `angle` > 0 if given; the curve lies in the domain of `surface` over
    /// [t0, t1].
    ///
    /// # Cost
    /// O(points) evaluations of the curve and of the first derivatives of the surface, five per piece; one allocation
    /// for the result and one for the stack.
    ///
    /// # Examples
    /// ```
    /// use std::f64::consts::TAU;
    ///
    /// use pm_geometric_algorithms::prelude::*;
    /// use pm_geometry::{Circle2, Frame, Frame2, Line2, PCurve, Sphere, Surface};
    /// use pm_numerics::{Vec2, Vec3};
    ///
    /// let sphere = Surface::Sphere(Sphere::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame"), 100.0));
    /// // A meridian is straight in the plane: one chord, however the sphere bends along it.
    /// let meridian = PCurve::Line2(Line2::new(Vec2::new(1.0, -1.0), Vec2::Y));
    /// assert_eq!(meridian.sample_measured_on(&sphere, 0.0, 2.0, 1e-5, None).len(), 2);
    /// // A deviation of a circle in the plane counts a hundred times as much on the sphere of radius 100: about ten
    /// // times the points, as the deviation of a chord falls with the square of its length.
    /// let circle = PCurve::Circle2(Circle2::new(Frame2::new(Vec2::ZERO, Vec2::X, Vec2::Y), 0.5));
    /// let on = circle.sample_measured_on(&sphere, 0.0, TAU, 1e-4, None).len();
    /// let plane = circle.sample(0.0, TAU, 1e-4, None).len();
    /// assert!(on > 4 * plane, "{on} against {plane}");
    /// ```
    fn sample_measured_on(&self, surface: &Surface, t0: f64, t1: f64, chord: f64, angle: Option<f64>) -> Vec<f64>;
}

/// The extension of the geometric algorithms on [`CurveChain`]: the chain as a sweep carries something along it
/// ([`Self::spines`]), the chain moved sideways in its plane ([`Self::offset_in`]), the circle that rounds a corner of
/// it ([`Self::round_corner`]), the chain rebuilt as one B-spline ([`Self::rebuilt`]), and the chain without the joints
/// that are none of its shape ([`Self::smoothed`]).
pub trait GeometricAlgorithmsChain {
    /// The chain with every piece the spine of a sweep over its range ([`GeometricAlgorithmsCurve::spine`]), in the
    /// same order and direction of travel and with the same ranges: what a sweep along the chain carries its profile
    /// along, for every sweep (of a profile, of a control cage). A piece whose curve is its own spine stays as it is; a
    /// curve on a surface without its higher derivatives in closed form becomes its fit with its ends held, or a
    /// periodic fit where it is the lone piece of a closed chain. The joints of the chain, decided by the points and
    /// the tangents of the pieces there, are those of the chain given.
    ///
    /// # Returns
    /// The chain of spines.
    ///
    /// # Errors
    /// The position in the chain of the first piece whose fit does not reach its accuracy.
    ///
    /// # Cost
    /// A clone of every curve (a pointer for a NURBS curve and a curve on a surface); per piece that is fitted, the fit
    /// of [`GeometricAlgorithmsCurve::spine`].
    ///
    /// # Examples
    /// ```
    /// use pm_geometric_algorithms::prelude::*;
    /// use pm_geometry::{ChainPiece, Curve, CurveChain, Line};
    /// use pm_numerics::Vec3;
    ///
    /// // A line is its own spine: the chain stays as it is.
    /// let line = Curve::Line(Line::new(Vec3::ZERO, Vec3::X));
    /// let chain = CurveChain::new(vec![ChainPiece::new(line, 0.0, 2.0, false)], false);
    /// assert_eq!(chain.spines().expect("a line"), chain);
    /// ```
    fn spines(&self) -> Result<CurveChain, usize>;

    /// The offset of the chain in `plane` by `distance`: every piece moved sideways, to the left of the chain seen
    /// from the side the normal of the plane points to for a positive distance and to its right for a negative one,
    /// and the moved pieces joined again at the corners by `join`. At a corner where the moved ends coincide they
    /// join there; elsewhere they join at the crossing of the moved neighbours, each continued naturally beyond its
    /// ends (a line straight on, a circle as that circle, any other curve along the circle of its curvature at its
    /// end), that lies nearest to the corner; with [`Join::Round`] the outer side of a corner is an arc about it
    /// instead. At the ends of an open chain the moved pieces end on the normals of the chain. The whole rule with its
    /// table of corners stands in the module [`chain_offset`](crate::Join).
    ///
    /// # Parameters
    /// - `plane`: the plane the chain lies in.
    /// - `distance`: the distance in mm, signed by the side.
    /// - `join`: how the outer side of a corner is closed.
    ///
    /// # Returns
    /// The moved pieces in the order and direction of the chain, each with the piece or the corner it comes from and
    /// the points of its joints, which neighbours share ([`MovedPiece`]); a closed chain gives a closed offset, an open
    /// one an open offset.
    ///
    /// # Preconditions
    /// The chain lies in `plane` within the linear resolution and every piece is regular over its range; `distance`
    /// is finite and not 0.
    ///
    /// # Errors
    /// [`ChainOffsetError::NotRegular`] where a moved piece is not regular (the distance reaches a centre of
    /// curvature on its side); [`ChainOffsetError::NoCrossing`] where the moved neighbours of a corner do not cross,
    /// or cross in two points at the same distance from it; [`ChainOffsetError::Reverses`] where the chain runs back
    /// the way it came at a corner; [`ChainOffsetError::Vanishes`] where the joints of a moved piece meet or pass each
    /// other.
    ///
    /// # Cost
    /// Per piece a moved curve between its joints, in closed form for a line and a circle (no evaluation of the
    /// plane) and a fit otherwise; per corner that is no tangent the crossings of the moved neighbours, in closed form
    /// where both are lines and circles, and a fit of each other piece there.
    ///
    /// # Examples
    /// ```
    /// use pm_geometric_algorithms::prelude::*;
    /// use pm_geometric_algorithms::Join;
    /// use pm_geometry::{ChainPiece, Curve, CurveChain, Frame, Line, Plane};
    /// use pm_numerics::Vec3;
    ///
    /// // An open corner of two lines of length 10, offset by 2 to its inner side: both cut back by 2 at the corner.
    /// let plane = Plane::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel"));
    /// let along_x = ChainPiece::new(Curve::Line(Line::new(Vec3::ZERO, Vec3::X)), 0.0, 10.0, false);
    /// let along_y = ChainPiece::new(Curve::Line(Line::new(Vec3::new(10.0, 0.0, 0.0), Vec3::Y)), 0.0, 10.0, false);
    /// let chain = CurveChain::new(vec![along_x, along_y], false);
    /// let moved = chain.offset_in(&plane, 2.0, Join::Mitre).expect("an offset");
    /// assert!(moved[0].end.dist(Vec3::new(8.0, 2.0, 0.0)) < 1e-9);
    /// // Both pieces share the point of their joint.
    /// assert_eq!(moved[0].end, moved[1].start);
    /// ```
    fn offset_in(&self, plane: &Plane, distance: f64, join: Join) -> Result<Vec<MovedPiece>, ChainOffsetError>;

    /// The circle of `radius` that rounds the corner between piece `corner` and the next one: on the side to which the
    /// chain turns there, touching both. Of several circles that touch them it is the one that grows out of the corner
    /// with its radius (see the module `corner_round`), for curves of every kind; how a piece runs beyond its contact
    /// does not matter.
    ///
    /// # Parameters
    /// - `plane`: the plane the two pieces lie in.
    /// - `corner`: the index of the piece that ends at the corner.
    /// - `radius`: the radius of the circle.
    ///
    /// # Returns
    /// The centre, and where the circle touches the two pieces.
    ///
    /// # Preconditions
    /// The two pieces lie in `plane` within the linear resolution and meet; `corner` is not the last piece; `radius` is
    /// finite and beyond the linear resolution.
    ///
    /// # Errors
    /// [`CornerRoundError::NoCorner`] where the chain goes straight on or back, over the size of the circle within the
    /// linear resolution; the other kinds where the circle stops to grow before it has the radius.
    ///
    /// # Cost
    /// One step for two lines; otherwise about one per 0.1 rad that a contact turns along its curve, each a few
    /// evaluations of both curves up to their second derivatives. A radius that has no circle costs up to some hundred.
    ///
    /// # Examples
    /// ```
    /// use pm_geometric_algorithms::prelude::*;
    /// use pm_geometric_algorithms::CornerRoundError;
    /// use pm_geometry::{ChainPiece, Curve, CurveChain, Frame, Line, Plane};
    /// use pm_numerics::Vec3;
    ///
    /// // Two lines of the length 10 that meet at a right angle in (10, 0).
    /// let plane = Plane::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel"));
    /// let along_x = ChainPiece::new(Curve::Line(Line::new(Vec3::ZERO, Vec3::X)), 0.0, 10.0, false);
    /// let along_y = ChainPiece::new(Curve::Line(Line::new(Vec3::new(10.0, 0.0, 0.0), Vec3::Y)), 0.0, 10.0, false);
    /// let chain = CurveChain::new(vec![along_x, along_y], false);
    /// let round = chain.round_corner(&plane, 0, 2.0).expect("both are longer than 2");
    /// assert!(round.center.dist(Vec3::new(8.0, 2.0, 0.0)) < 1e-7);
    /// assert!(round.touches[0].dist(Vec3::new(8.0, 0.0, 0.0)) < 1e-7);
    /// assert_eq!(chain.round_corner(&plane, 0, 12.0), Err(CornerRoundError::Short { piece: 0 }));
    /// ```
    fn round_corner(&self, plane: &Plane, corner: usize, radius: f64) -> Result<CornerRound, CornerRoundError>;

    /// The chain rebuilt as one B-spline of the degree of `rebuild`, by least squares (see the module of the rebuild):
    /// knots over [0, 1] in the share of the arc length, a knot of multiplicity p with its control point held on every
    /// kept joint, the simple knots spread over the stretches between them by their lengths; ends and tangents held as
    /// `rebuild` says on an open chain; periodic on a closed one, begun at the first kept joint where there is one. The
    /// fit at the parameter s stands for the chain at the share s of its length, at places evenly in arc length; a
    /// fixed number of rounds moves the parameters of the places to their feet on the fit, the ends of the stretches
    /// keeping theirs. With a count, that many control points; with a tolerance, a count whose fit lies within it and
    /// whose predecessor's does not, or the closest fit found where even the most miss it.
    ///
    /// # Parameters
    /// - `kept`: the joints kept as corners, ascending, each the start of a piece (1 to pieces − 1 on an open chain, 0
    ///   to pieces − 1 on a closed one of several pieces): the caller's choice by `keep_corners` and the joints of the
    ///   chain.
    /// - `rebuild`: the degree, the method and what is held; `keep_corners` is not read.
    ///
    /// # Returns
    /// The data, the control points on the kept corners, the deviation both ways, whether a tolerance was reached and
    /// the places fitted.
    ///
    /// # Errors
    /// [`RebuildError::Singular`] for least squares without a unique solution; [`RebuildError::TangentNotHeld`] where a
    /// held tangent comes out with a length that is not above the linear resolution; [`RebuildError::NotConverged`]
    /// where a length or a parameter by arc length cannot be found, or a fit is not regular, so that the feet of its
    /// places cannot be found.
    ///
    /// # Preconditions
    /// A degree from [`REBUILD_MIN_DEGREE`] to the highest degree of a NURBS; a count from [`Rebuild::fewest`] to
    /// [`Rebuild::most`]; a tolerance above the linear resolution beyond [`pm_numerics::FIT_ACCURACY`]; `kept`
    /// ascending joints of the chain.
    ///
    /// # Cost
    /// Per fit a least squares within its band, O(m · (p + 1)²) for m places and degree p, once and again in each
    /// round of the correction with a foot per place, and the deviation once; a search for a parameter by arc length
    /// per place. The tolerance method about 2 log₂ n fits for n control points.
    ///
    /// # Examples
    /// ```
    /// use pm_geometric_algorithms::prelude::*;
    /// use pm_geometric_algorithms::{Rebuild, RebuildMethod};
    /// use pm_geometry::{ChainPiece, Curve, CurveChain, Line};
    /// use pm_numerics::Vec3;
    ///
    /// // Two lines in an L, the corner kept: a quadratic knot of multiplicity 2 at the corner, whose control point lies
    /// // on it; each leg a straight span, so the fit lies on the chain.
    /// let leg = |from: Vec3, along: Vec3| ChainPiece::new(Curve::Line(Line::new(from, along)), 0.0, 4.0, false);
    /// let chain = CurveChain::new(vec![leg(Vec3::ZERO, Vec3::X), leg(Vec3::new(4.0, 0.0, 0.0), Vec3::Y)], false);
    /// let rebuild = Rebuild {
    ///     degree: 2,
    ///     method: RebuildMethod::Count(5),
    ///     hold_ends: true,
    ///     hold_tangents: false,
    ///     keep_corners: true,
    /// };
    /// let rebuilt = chain.rebuilt(&[1], &rebuild).expect("a fit");
    /// assert_eq!(rebuilt.count(), 5);
    /// assert_eq!(rebuilt.corners()[0].point, 2);
    /// assert!(rebuilt.data().points()[2].dist(Vec3::new(4.0, 0.0, 0.0)) < 1e-12);
    /// assert!(rebuilt.deviation() < 1e-9);
    /// ```
    fn rebuilt(&self, kept: &[usize], rebuild: &Rebuild) -> Result<Rebuilt, RebuildError>;

    /// The chain in as few pieces as follow it within `tol`: pieces that one C2 cubic follows become this cubic, and only
    /// the joints that are part of the shape stay, a corner or a jump of the curvature. E.g. a curve of a file that its
    /// system fitted by a cubic per span. See the module of the smoothing for the rule.
    ///
    /// # Parameters
    /// - `tol`: the distance, in model units, within which a curve stands for the pieces whose place it takes. A joint at
    ///   which the pieces lie farther apart, or turn by an angle that moves the shorter one farther, stays.
    ///
    /// # Returns
    /// The chain from the same start to the same end. A piece between two joints that stay is the piece given; a cubic runs
    /// by arc length from 0 in the direction of travel. A closed chain without a joint of its shape is one periodic curve.
    /// Any other closed chain keeps its first joint; if that is the only one left, the result is open and ends where it
    /// begins. A chain with an arc length that does not converge comes back as it is.
    ///
    /// # Preconditions
    /// `tol` > 0.
    ///
    /// # Cost
    /// O(spans) per round of cuts: an arc length per span once, then a system of the cubic and a few feet per span. One
    /// round where the cubic follows the whole chain.
    ///
    /// # Examples
    /// ```
    /// use std::sync::Arc;
    ///
    /// use pm_geometric_algorithms::prelude::*;
    /// use pm_geometry::{ChainPiece, Curve, CurveChain, CurveEval, NurbsCurve};
    /// use pm_numerics::{Vec3, cos, sin};
    ///
    /// // A quarter of a circle of radius 10 as 16 cubics with its points and tangents: the curvature jumps at each joint.
    /// let step = std::f64::consts::FRAC_PI_2 / 16.0;
    /// let on = |i: usize| Vec3::new(cos(step * i as f64), sin(step * i as f64), 0.0) * 10.0;
    /// let third = |i: usize| Vec3::Z.cross(on(i)) * (step / 3.0);
    /// let cubic = |i: usize| vec![on(i), on(i) + third(i), on(i + 1) - third(i + 1), on(i + 1)];
    /// let pieces = (0..16)
    ///     .map(|i| Curve::Nurbs(Arc::new(NurbsCurve::bezier(cubic(i)).expect("regular"))))
    ///     .map(|curve| ChainPiece::new(curve, 0.0, 1.0, false))
    ///     .collect();
    /// let smooth = CurveChain::new(pieces, false).smoothed(1e-5);
    /// assert_eq!(smooth.pieces().len(), 1);
    /// // It runs by arc length: 5 along the circle of radius 10 lies at the angle 0.5.
    /// assert!(smooth.eval(5.0).dist(Vec3::new(cos(0.5), sin(0.5), 0.0) * 10.0) < 1e-4);
    /// ```
    fn smoothed(&self, tol: f64) -> CurveChain;
}

impl GeometricAlgorithmsCurve for Curve {
    fn proves_clearance(
        &self,
        interval: pm_numerics::Range,
        support: pm_geometry::Implicit<'_>,
        side: NormalSide,
        minimum: f64,
    ) -> bool {
        check::curve_clearance(self, interval, support, side, minimum)
    }

    fn extrude(&self, vector: Vec3, tol: f64) -> Extruded {
        create::extrude(self, vector, tol)
    }

    fn is_meridian(&self, t0: f64, t1: f64, axis: &Line, tol: f64) -> bool {
        create::is_meridian(self, t0, t1, axis, tol)
    }

    fn revolve(&self, t0: f64, t1: f64, axis: &Line, angle: f64, tol: f64) -> Option<Revolved> {
        create::revolve(self, t0, t1, axis, angle, tol)
    }

    fn sweep_along(&self, t0: f64, t1: f64, motion: &SweepMotion, to: f64, tol: f64) -> SweptAlong {
        create::sweep(self, t0, t1, motion, to, tol)
    }

    fn pcurve_on(&self, surface: &Surface, t0: f64, t1: f64, closed: bool) -> Result<(PCurve, f64), IntersectionError> {
        create::pcurve_on(self, surface, t0, t1, closed)
    }

    fn pcurve_on_from(
        &self,
        surface: &Surface,
        t0: f64,
        t1: f64,
        near: Vec2,
    ) -> Result<(PCurve, f64), IntersectionError> {
        create::pcurve_on_from(self, surface, (t0, t1), near)
    }

    fn fitted(&self, t0: f64, t1: f64, closed: bool) -> Result<(NurbsCurve, f64), IntersectionError> {
        let ends = if closed {
            create::FitEnds::Closed
        } else {
            create::FitEnds::Free
        };
        create::fitted_curve(self, t0, t1, ends)
    }

    fn spine(&self, t0: f64, t1: f64, closed: bool) -> Result<(Curve, f64), IntersectionError> {
        spine::spine(self, t0, t1, closed)
    }

    fn image_along(
        &self,
        t0: f64,
        t1: f64,
        direction: Vec3,
        plane: &Plane,
    ) -> Result<Option<CurveImage>, IntersectionError> {
        image::image_along(self, t0, t1, direction, plane)
    }

    fn continued_pcurve(
        &self,
        surface: &Surface,
        pcurve: &PCurve,
        range: (f64, f64),
        at: f64,
        tol: f64,
    ) -> Result<(PCurve, f64), IntersectionError> {
        create::continued_pcurve(self, surface, pcurve, range, at, tol)
    }

    fn poles_passed(&self, surface: &Surface, t0: f64, t1: f64, tol: f64) -> Vec<f64> {
        create::poles_passed(self, surface, (t0, t1), tol)
    }

    fn uv_box_on(&self, surface: &Surface, t0: f64, t1: f64, reach: f64) -> Result<Box2, IntersectionError> {
        create::uv_box_on(self, surface, t0, t1, reach)
    }

    fn on_plane(&self, plane: &Plane, t0: f64, t1: f64) -> (PCurve, f64) {
        create::on_plane(self, plane, t0, t1)
    }

    fn in_plane(&self, plane: &Plane, t0: f64, t1: f64) -> Option<(PCurve, f64)> {
        create::in_plane(self, plane, t0, t1)
    }

    fn area_vector_over(&self, t0: f64, t1: f64, target: f64) -> Result<Vec3, SolveError> {
        planar_loop::area_vector_over(self, t0, t1, target)
    }

    fn project(&self, point: Vec3, t0: f64, t1: f64) -> (f64, f64) {
        curve_distance::project(self, point, t0, t1)
    }

    fn foot_near(&self, point: Vec3, t0: f64, t1: f64, start: f64) -> CurveFoot {
        curve_distance::foot_near(self, point, t0, t1, start)
    }

    fn parameter_map(&self, t0: f64, t1: f64, other: &Curve, s0: f64, s1: f64, tol: f64) -> Option<(f64, f64)> {
        curve_distance::parameter_map(self, (t0, t1), other, (s0, s1), tol)
    }

    fn max_distance_to_curve(&self, other: &Curve, t0: f64, t1: f64, tol: f64) -> DistanceCheck {
        curve_distance::max_distance_to_curve(self, other, t0, t1, tol)
    }

    fn max_distance_to_piece(&self, other: &Curve, t0: f64, t1: f64, s0: f64, s1: f64, tol: f64) -> DistanceCheck {
        curve_distance::max_distance_to_piece(self, other, t0, t1, s0, s1, tol)
    }

    fn leading_on(
        &self,
        parameters: impl IntoIterator<Item = f64>,
        other: &Curve,
        s0: f64,
        s1: f64,
        tol: f64,
    ) -> usize {
        assert!(
            compare_exact(tol, 0.0, "a tolerance, whose sign is a precondition checked as given") == Ordering::Greater,
            "a tolerance is positive, got {tol}"
        );
        // A distance against the tolerance: within it the point lies on the other curve. A distance is not negative.
        parameters
            .into_iter()
            .take_while(
                |&t| match classify(curve_distance::project(other, self.eval(t), s0, s1).1, tol) {
                    Comparison::Less | Comparison::Within => true,
                    Comparison::Greater => false,
                },
            )
            .count()
    }

    fn intersect_curve(
        &self,
        other: &Curve,
        t0: f64,
        t1: f64,
        s0: f64,
        s1: f64,
        tol: f64,
    ) -> Result<CurveIntersection, IntersectionError> {
        curve_curve::intersect_curve(self, other, t0, t1, s0, s1, tol)
    }

    fn intersect_curve_in_plane(
        &self,
        other: &Curve,
        range: (f64, f64),
        other_range: (f64, f64),
        tol: f64,
        normal: Vec3,
    ) -> Result<CurveIntersection, IntersectionError> {
        curve_curve::intersect_curve_in_plane(self, other, range, other_range, tol, normal)
    }

    fn self_crossings(
        &self,
        range: (f64, f64),
        closed: bool,
        tol: f64,
        normal: Option<Vec3>,
    ) -> Result<CurveIntersection, IntersectionError> {
        curve_curve::self_crossings(self, range, closed, tol, normal)
    }

    fn intersect_curve_knowing(
        &self,
        other: &Curve,
        range: (f64, f64),
        other_range: (f64, f64),
        tol: f64,
        beyond: [&dyn Fn() -> Option<Arc<dyn Continuation>>; 2],
        zones: &[Zone],
    ) -> Result<CurveIntersection, IntersectionError> {
        curve_curve::intersect_curve_knowing(self, other, range, other_range, tol, beyond, zones)
    }

    fn closest_approach(
        &self,
        range: (f64, f64),
        other: &Curve,
        other_range: (f64, f64),
        within: f64,
    ) -> Result<Option<(f64, f64, f64)>, IntersectionError> {
        curve_curve::closest_approach(self, range, other, other_range, within)
    }

    fn meeting_near(
        &self,
        range: (f64, f64),
        other: &Curve,
        other_range: (f64, f64),
        within: f64,
        at: (f64, f64),
    ) -> Result<Option<(f64, f64, f64)>, IntersectionError> {
        curve_curve::meeting_near(self, range, other, other_range, within, at)
    }

    fn intersect_surface(
        &self,
        surface: &Surface,
        t0: f64,
        t1: f64,
        uv: Box2,
        tol: f64,
    ) -> Result<CurveSurfaceIntersection, IntersectionError> {
        curve_surface::intersect_surface(self, surface, t0, t1, uv, tol)
    }

    fn intersect_surface_knowing(
        &self,
        surface: &Surface,
        range: (f64, f64),
        uv: Box2,
        tol: f64,
        known: &[Carrier<'_>],
        beyond: &dyn Fn() -> Option<Arc<dyn Continuation>>,
    ) -> Result<CurveSurfaceIntersection, IntersectionError> {
        curve_surface::intersect_surface_knowing(self, surface, range, uv, tol, known, beyond)
    }

    fn continued_on(
        &self,
        carriers: [&Carrier<'_>; 2],
        from: f64,
        target: f64,
    ) -> Result<CurveContinuation, DomainLimit> {
        march::continued_on(self, carriers, (from, target))
    }

    fn intersection_from(
        &self,
        carriers: [&Carrier<'_>; 2],
        from: f64,
        target: f64,
    ) -> Result<CurveContinuation, DomainLimit> {
        march::intersection_from(self, carriers, from, target)
    }

    fn sample(&self, t0: f64, t1: f64, chord: f64, angle: Option<f64>) -> Vec<f64> {
        sample::sample_curve(self, t0, t1, chord, angle)
    }

    fn sample_runs(&self, t0: f64, t1: f64, chord: f64, angle: Option<f64>) -> Vec<f64> {
        sample::sample_curve_runs(self, t0, t1, chord, angle)
    }

    fn polyline(&self, t0: f64, t1: f64, chord: f64, angle: Option<f64>) -> Vec<Vec3> {
        GeometricAlgorithmsCurve::sample(self, t0, t1, chord, angle)
            .into_iter()
            .map(|t| self.eval(t))
            .collect()
    }

    fn is_longer_than(&self, t0: f64, t1: f64, tol: f64) -> bool {
        curve_distance::is_longer_than(self, t0, t1, tol)
    }

    fn deviation_on_surface(&self, surface: &Surface, pcurve: &PCurve, t0: f64, t1: f64) -> f64 {
        check::deviation_on_surface(self, surface, pcurve, t0, t1)
    }

    fn deviations_on_surfaces(&self, sides: [(&Surface, &PCurve); 2], t0: f64, t1: f64) -> [f64; 2] {
        check::deviations_on_surfaces(self, sides, t0, t1)
    }

    fn verified_on_surface(
        &self,
        surface: &Surface,
        pcurve: &PCurve,
        t0: f64,
        t1: f64,
        allowed: pm_numerics::Range,
    ) -> Result<f64, UnverifiedInterval> {
        check::verified_on_surface(self, surface, pcurve, t0, t1, allowed)
    }

    fn worst_on_surface(&self, surface: &Surface, pcurve: &PCurve, at: &[f64]) -> (f64, f64) {
        check::worst_on_surface(self, surface, pcurve, at)
    }

    fn flatten(&self, t0: f64, t1: f64, frame: &Frame, tol: f64) -> Option<Flattened> {
        flatten::flatten(self, t0, t1, frame, tol)
    }

    fn plane_crossings(&self, t0: f64, t1: f64, frame: &Frame, tol: f64) -> Result<Vec<f64>, IntersectionError> {
        plane_crossing::plane_crossings(self, t0, t1, frame, tol)
    }
}

impl GeometricAlgorithmsSurface for Surface {
    fn verified_clearance(
        &self,
        region: Box2,
        support: pm_geometry::Implicit<'_>,
        side: NormalSide,
        minimum: f64,
    ) -> Result<usize, UnverifiedClearance> {
        check::verified_clearance(self, region, support, side, minimum)
    }

    fn project(&self, point: Vec3, uv: Box2) -> (Vec2, f64) {
        surface_distance::project(self, point, uv)
    }

    fn project_within(&self, point: Vec3, uv: Box2, reach: f64) -> Option<(Vec2, f64)> {
        surface_distance::project_within(self, point, uv, reach)
    }

    fn intersect(
        &self,
        other: &Surface,
        region: &SearchRegion,
        hints: &Hints,
        tol: f64,
    ) -> Result<SurfaceIntersection, IntersectionError> {
        surface_surface::intersect(self, other, region, hints, tol)
    }

    fn intersect_through(
        &self,
        other: &Surface,
        region: &SearchRegion,
        hints: &Hints,
        tol: f64,
    ) -> Result<SurfaceIntersection, IntersectionError> {
        surface_surface::intersect_through(self, other, region, hints, tol)
    }

    fn branch_near(
        &self,
        other: &Surface,
        region: &SearchRegion,
        guess: &BranchGuess,
        through: &[Vec3],
        tol: f64,
    ) -> Result<Option<BranchNear>, IntersectionError> {
        surface_surface::branch_near(self, other, region, guess, through, tol)
    }

    fn sample_points(&self, uv: Box2) -> Vec<Vec2> {
        surface_distance::sample_points(self, uv)
    }

    fn lying_at(
        &self,
        other: (&Surface, Box2),
        points: impl IntoIterator<Item = Vec2>,
        predicates: (impl Fn(Vec2) -> bool, impl Fn(Vec2) -> bool),
        tol: f64,
        verify: Verify,
    ) -> Lying {
        surface_distance::lying_at(self, other, points, predicates, tol, verify)
    }

    fn crossing_along(&self, other: &Surface, curve: &Curve, pcurves: [&PCurve; 2], t0: f64, t1: f64) -> Option<f64> {
        surface_surface::crossing_along((self, other), curve, pcurves, t0, t1)
    }

    fn align_loop(&self, pieces: &[LoopPiece], anchor: Option<Vec2>, left: bool, tol: f64) -> Vec<PCurve> {
        align::align_loop(self, pieces, anchor, left, tol)
    }

    fn lies_on(
        &self,
        other: &Surface,
        space: Box3,
        ranges: impl FnOnce() -> [Box2; 2],
        tol: f64,
    ) -> Result<Option<Orientation>, IntersectionError> {
        surface_surface::lies_on(self, other, space, ranges, tol)
    }

    fn has_closed_form_with(&self, other: &Surface) -> bool {
        surface_surface::has_closed_form_with(self, other)
    }

    fn offset(&self, distance: f64, region: Box2) -> Result<SurfaceOffset, SurfaceOffsetError> {
        surface_offset::offset(self, distance, region)
    }

    fn screw_turns_meet(&self, region: Box2, tol: f64) -> Result<Option<bool>, IntersectionError> {
        screw_section::screw_turns_meet(self, region, tol)
    }

    fn offset_reach(&self, side: NormalSide, region: Box2) -> Option<f64> {
        surface_offset::offset_reach(self, side, region)
    }

    fn inverted_over(&self, distance: f64, region: Box2) -> bool {
        assert!(
            distance.is_finite(),
            "a surface is offset by a finite distance, got {distance}"
        );
        surface_offset::inverted_over(self, distance, region)
    }

    fn offset_with_room(
        &self,
        distance: f64,
        held: &[Box2],
        around: &[Box2],
    ) -> Result<(SurfaceOffset, Box2), SurfaceOffsetError> {
        surface_offset::offset_with_room(self, distance, held, around)
    }

    fn drafted(
        &self,
        region: Box2,
        draft: &Draft,
        outside: NormalSide,
        tol: f64,
    ) -> Result<(Surface, Frame2), DraftRefusal> {
        draft::drafted(self, region, draft, outside, tol)
    }

    fn geodesic_curve(&self, from: Vec2, direction: Vec3, length: f64) -> Result<(PCurve, f64), OffsetError> {
        offset::geodesic_curve(self, from, direction, length)
    }

    fn blend(
        left: &BlendSupport,
        right: &BlendSupport,
        section: &Arc<BlendSection>,
        edge: &Curve,
        t0: f64,
        t1: f64,
        on_supports: bool,
        start: BlendStart,
    ) -> Result<Blended, BlendSurfaceError> {
        Surface::blend_opening(left, right, section, edge, (t0, t1), on_supports, start, None, None)
    }

    fn blend_opening(
        left: &BlendSupport,
        right: &BlendSupport,
        section: &Arc<BlendSection>,
        edge: &Curve,
        (t0, t1): (f64, f64),
        on_supports: bool,
        start: BlendStart,
        opening: Option<Vec3>,
        continuation: Option<Arc<dyn Continuation>>,
    ) -> Result<Blended, BlendSurfaceError> {
        blend_build::blend_opening(
            left,
            right,
            section,
            edge,
            (t0, t1),
            on_supports,
            start,
            opening,
            continuation,
        )
    }

    fn fitted(&self, region: Box2, accuracy: f64) -> Result<(NurbsSurface, f64), IntersectionError> {
        create::fitted_surface(self, region, accuracy)
    }

    fn fitted_between(&self, map: &SidesMap, accuracy: f64) -> Result<(NurbsSurface, f64), IntersectionError> {
        create::fitted_between(self, map, accuracy)
    }

    fn with_data_over(&self, region: Box2) -> Option<Surface> {
        assert!(
            region.min.x.is_finite() && region.max.x.is_finite(),
            "a surface gets data over a region finite in u, got {region:?}"
        );
        let Surface::Blend(own) = self else {
            return None;
        };
        if own.is_closed() {
            return None;
        }
        let (lo, hi) = own.data_range();
        // Ends within the parameter resolution of each other are one end.
        let more = pm_numerics::compare_parameters(region.min.x, lo) == Comparison::Less
            || pm_numerics::compare_parameters(region.max.x, hi) == Comparison::Greater;
        more.then(|| {
            Surface::Blend(Arc::new(own.extended(
                pm_numerics::smaller_exact(
                    lo,
                    region.min.x,
                    "ends of a window and of a region of one parameter; a tie is that end",
                ),
                pm_numerics::larger_exact(
                    hi,
                    region.max.x,
                    "ends of a window and of a region of one parameter; a tie is that end",
                ),
            )))
        })
    }

    fn with_more_data(&self) -> Option<Surface> {
        let Surface::Blend(blend) = self else {
            return None;
        };
        let data = blend.data();
        let grows = |end: usize| data.ends()[end] == Some(DomainLimit::EndOfData);
        if blend.is_closed() || !(grows(0) || grows(1)) {
            return None;
        }
        // The window that reaches the outer end of the next chunk at each end where more follows: the chunks beyond
        // the core are counted from 1 outwards.
        let (lo, hi) = blend.data_range();
        let (chunks, core) = (data.chunks().len(), data.core());
        let w0 = if grows(0) {
            blend.definition().chunk_end(false, core + 1)
        } else {
            lo
        };
        let w1 = if grows(1) {
            blend.definition().chunk_end(true, chunks - core)
        } else {
            hi
        };
        let wider = blend.extended(w0, w1);
        (wider.data().chunks().len() > chunks).then(|| Surface::Blend(Arc::new(wider)))
    }
}

impl GeometricAlgorithmsPCurve for PCurve {
    fn on(&self, plane: &Plane) -> Curve {
        create::on(self, plane)
    }

    fn intersect_pcurve(
        &self,
        other: &PCurve,
        t0: f64,
        t1: f64,
        s0: f64,
        s1: f64,
        tol: f64,
    ) -> Result<CurveIntersection, IntersectionError> {
        curve_curve::intersect_pcurve(self, other, (t0, t1), (s0, s1), tol)
    }

    fn parameter_crossings(
        &self,
        (lo, hi): (f64, f64),
        shift: Vec2,
        lines: &[Singularity],
    ) -> Result<Vec<f64>, SolveError> {
        use pm_geometry::{Line2, PCurveEval};
        use pm_numerics::{
            Placement, Range, compare_parameters, parameter_resolution_at, same_parameter, total_order_key,
        };
        if lines.is_empty() {
            return Ok(Vec::new());
        }
        // A contact can start or end at a change of polynomial even
        // when all derivatives through second order agree there.
        let mut contacts = vec![Vec::new(); lines.len()];
        for span in self.spans(lo, hi).windows(2) {
            let (a, b) = (span[0], span[1]);
            let prepared = PreparedPCurve::new(self.clone(), a, b);
            let curve = self.bounding_box(a, b);
            for (joint, on_line) in lines.iter().zip(&mut contacts) {
                let k = joint.across();
                let at = joint.at - shift.component(k);
                let across = Range::new(curve.min.component(k), curve.max.component(k));
                if across.holds(at) != Placement::Within {
                    continue;
                }
                let tol = parameter_resolution_at(at);
                // Over a span on which the coordinate is monotone the line is met once or not at all.
                if let Some(met) = line_crossing::coordinate_meeting(self, (a, b), k, at, tol) {
                    on_line.extend(met.map(Range::point));
                    continue;
                }
                // A perpendicular crossing can have zero extent
                // along the line. Enclose its tolerance too.
                let (origin, along) = if k == 0 {
                    (Vec2::new(at, 0.0), Vec2::Y)
                } else {
                    (Vec2::new(0.0, at), Vec2::X)
                };
                let other = 1 - k;
                let line = PCurve::Line2(Line2::new(origin, along));
                let from = Range::around(curve.min.component(other), tol).lo();
                let to = Range::around(curve.max.component(other), tol).hi();
                let meets = line
                    .intersect_prepared(&prepared, from, to, tol)
                    .map_err(|_| SolveError::NotConverged)?;
                on_line.extend(meets.points.iter().map(|p| Range::point(p.s)));
                on_line.extend(meets.overlaps.iter().map(|o| Range::spanning(o.s0, o.s1)));
            }
        }
        let mut out = Vec::new();
        for mut on_line in contacts {
            Range::coalesce_parameters(&mut on_line);
            out.extend(on_line.into_iter().flat_map(|r| [r.lo(), r.hi()]).filter(|&t| {
                compare_parameters(t, lo) == Comparison::Greater && compare_parameters(t, hi) == Comparison::Less
            }));
        }
        out.sort_unstable_by_key(|&u| total_order_key(u));
        out.dedup_by(|a, b| same_parameter(*a, *b));
        Ok(out)
    }

    fn intersect_prepared(
        &self,
        other: &PreparedPCurve,
        t0: f64,
        t1: f64,
        tol: f64,
    ) -> Result<CurveIntersection, IntersectionError> {
        curve_curve::intersect_prepared(self, (t0, t1), other, tol)
    }

    fn touches(&self, other: &PreparedPCurve, t0: f64, t1: f64, tol: f64) -> bool {
        curve_curve::touches(self, (t0, t1), other, tol)
    }

    fn offsets_on<'a>(&'a self, surface: &'a Surface, t0: f64, t1: f64) -> Result<Offsets<'a>, OffsetError> {
        Offsets::new(self, surface, t0, t1)
    }

    fn offsets_along<'a>(
        &'a self,
        surface: &'a Surface,
        curve: &'a Curve,
        t0: f64,
        t1: f64,
    ) -> Result<Offsets<'a>, OffsetError> {
        Offsets::along(self, surface, curve, (t0, t1))
    }

    fn sample(&self, t0: f64, t1: f64, chord: f64, angle: Option<f64>) -> Vec<f64> {
        sample::sample_pcurve(self, t0, t1, chord, angle)
    }

    fn sample_on(&self, surface: &Surface, t0: f64, t1: f64, chord: f64, angle: Option<f64>) -> Vec<f64> {
        sample::sample_on_surface(self, surface, t0, t1, chord, angle)
    }

    fn sample_measured_on(&self, surface: &Surface, t0: f64, t1: f64, chord: f64, angle: Option<f64>) -> Vec<f64> {
        sample::sample_measured_on(self, surface, t0, t1, chord, angle)
    }
}

impl GeometricAlgorithmsChain for CurveChain {
    fn spines(&self) -> Result<CurveChain, usize> {
        spine::spines(self)
    }

    fn offset_in(&self, plane: &Plane, distance: f64, join: Join) -> Result<Vec<MovedPiece>, ChainOffsetError> {
        chain_offset::offset_in(self, plane, distance, join)
    }

    fn round_corner(&self, plane: &Plane, corner: usize, radius: f64) -> Result<CornerRound, CornerRoundError> {
        corner_round::round_corner(self, plane, corner, radius)
    }

    fn rebuilt(&self, kept: &[usize], rebuild: &Rebuild) -> Result<Rebuilt, RebuildError> {
        rebuild::rebuilt(self, kept, rebuild)
    }

    fn smoothed(&self, tol: f64) -> CurveChain {
        smooth::smoothed(self, tol)
    }
}

/// The extensions of this layer, to import with `use pm_geometric_algorithms::prelude::*`.
pub mod prelude {
    pub use crate::{
        GeometricAlgorithmsBlendBuild, GeometricAlgorithmsBlendSurface, GeometricAlgorithmsBlended,
        GeometricAlgorithmsChain, GeometricAlgorithmsCurvatureStrip, GeometricAlgorithmsCurve,
        GeometricAlgorithmsPCurve, GeometricAlgorithmsSurface, GeometricAlgorithmsSurfaceCurve,
        GeometricAlgorithmsSurfaceGraph,
    };
}

#[cfg(test)]
mod tests {
    use std::f64::consts::TAU;

    use pm_geometry::{Circle, CurveEval, Cylinder, Frame, Line, PCurveEval, SurfaceEval};
    use pm_numerics::LINEAR_RESOLUTION;

    use super::prelude::*;
    use super::*;

    /// The sketch plane z = 0.
    fn ground() -> Frame {
        Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel")
    }

    #[test]
    fn a_piece_is_longer_than_a_length_where_its_end_or_middle_is_farther_from_its_start() {
        let line = Curve::Line(Line::new(Vec3::ZERO, Vec3::X));
        assert!(line.is_longer_than(0.0, 2.0, 1.0));
        assert!(!line.is_longer_than(0.0, 2.0, 2.0), "the chord is no longer than 2");
        // A whole circle of radius 2 ends where it starts; its middle is a diameter away, 4.
        let circle = Curve::Circle(Circle::new(ground(), 2.0));
        assert!(circle.is_longer_than(0.0, TAU, 3.9));
        // Longer by its length of 4π, which neither chord shows.
        assert!(!circle.is_longer_than(0.0, TAU, 4.1));
        assert!(!line.is_longer_than(1.0, 1.0, 0.0), "a piece without a range");
    }

    #[test]
    fn the_polyline_evaluates_the_samples() {
        let circle = Curve::Circle(Circle::new(ground(), 2.0));
        let (chord, angle) = (0.01, Some(0.2));
        let ts = GeometricAlgorithmsCurve::sample(&circle, 0.5, 4.0, chord, angle);
        let points = circle.polyline(0.5, 4.0, chord, angle);
        assert_eq!(points.len(), ts.len());
        assert!(points.iter().zip(&ts).all(|(&p, &t)| p == circle.eval(t)));
    }

    #[test]
    fn a_rectangle_and_a_circle_in_the_ground_plane() {
        let bottom = Curve::Line(Line::new(Vec3::ZERO, Vec3::X));
        let right = Curve::Line(Line::new(Vec3::new(4.0, 0.0, 0.0), Vec3::Y));
        let circle = Curve::Circle(Circle::new(
            Frame::new(Vec3::new(4.0, 1.0, 0.0), Vec3::Z, Vec3::X).expect("not parallel"),
            1.0,
        ));
        let corner = bottom
            .intersect_curve(&right, 0.0, 4.0, 0.0, 2.0, LINEAR_RESOLUTION)
            .expect("converges");
        assert_eq!(corner.points.len(), 1);
        assert!(corner.points[0].position.dist(Vec3::new(4.0, 0.0, 0.0)) < 1e-12);
        let tangent = bottom
            .intersect_curve(&circle, 0.0, 4.0, 0.0, TAU, LINEAR_RESOLUTION)
            .expect("converges");
        assert_eq!(tangent.points.len(), 1);
        assert_eq!(tangent.points[0].contact, Contact::Tangential);
        let through = right
            .intersect_curve(&circle, 0.0, 2.0, 0.0, TAU, LINEAR_RESOLUTION)
            .expect("converges");
        assert_eq!(through.points.len(), 2);
        assert!(through.points.iter().all(|p| p.contact == Contact::Transversal));
        let (t, d) = circle.project(Vec3::new(4.0, 3.0, 0.0), 0.0, TAU);
        assert!((t - TAU / 4.0).abs() < 1e-12 && (d - 1.0).abs() < 1e-12);
        let DistanceCheck::Within(itself) = circle.max_distance_to_curve(&circle, 0.0, TAU, LINEAR_RESOLUTION) else {
            panic!("a curve lies on itself");
        };
        assert!(itself < 1e-14);
    }

    #[test]
    fn an_extruded_circle_aligns_to_a_ring_on_its_cylinder() {
        let circle = Curve::Circle(Circle::new(ground(), 2.0));
        let up = Vec3::new(0.0, 0.0, 5.0);
        let e = circle.extrude(up, LINEAR_RESOLUTION);
        let Surface::Cylinder(cylinder) = &e.surface else {
            panic!("a circle along its axis sweeps a cylinder");
        };
        assert_eq!(*cylinder, Cylinder::new(ground(), 2.0));
        let pieces = [
            LoopPiece {
                pcurve: e.start.clone(),
                t0: TAU,
                t1: 2.0 * TAU,
                reversed: false,
            },
            LoopPiece {
                pcurve: e.end.clone(),
                t0: TAU,
                t1: 2.0 * TAU,
                reversed: true,
            },
        ];
        let aligned = e.surface.align_loop(&pieces, None, true, LINEAR_RESOLUTION);
        let start = aligned[0].eval(TAU);
        assert!((0.0..TAU).contains(&start.x));
        let plane = Plane::new(ground());
        let (p, _) = circle.on_plane(&plane, 0.0, TAU);
        let back = p.on(&plane);
        assert!(back.eval(1.0).dist(circle.eval(1.0)) < 1e-12);
        let range = Box2::new(Vec2::new(0.0, 0.0), Vec2::new(TAU, 5.0));
        let (uv, d) = e.surface.project(Vec3::new(0.0, 3.0, 1.0), range);
        assert!((d - 1.0).abs() < 1e-12);
        assert!(e.surface.eval(uv.x, uv.y).dist(Vec3::new(0.0, 2.0, 1.0)) < 1e-12);
    }

    #[test]
    fn curves_in_the_parameter_plane_meet_as_in_space() {
        use pm_geometry::{Circle2, Frame2};
        let line = PCurve::Line2(pm_geometry::Line2::new(Vec2::new(-3.0, 0.5), Vec2::new(1.0, 0.0)));
        let circle = PCurve::Circle2(Circle2::new(
            Frame2::new(Vec2::ZERO, Vec2::new(1.0, 0.0), Vec2::new(0.0, 1.0)),
            1.0,
        ));
        let x = line
            .intersect_pcurve(&circle, 0.0, 6.0, 0.0, TAU, LINEAR_RESOLUTION)
            .expect("closed form");
        assert_eq!(x.points.len(), 2);
        for p in &x.points {
            let (a, b) = (line.eval(p.t), circle.eval(p.s));
            assert!((a - b).length() < 1e-12 && (p.position.xy() - a).length() < 1e-12);
        }
    }

    #[test]
    fn the_samples_of_a_curve_near_a_corner_on_a_touching_curve_are_counted() {
        // A circle of radius 2 touching the x axis at the origin, sampled from the touch point on.
        let frame = Frame::new(Vec3::new(0.0, 2.0, 0.0), Vec3::Z, Vec3::X).expect("not parallel");
        let circle = Curve::Circle(Circle::new(frame, 2.0));
        let axis = Curve::Line(Line::new(Vec3::ZERO, Vec3::X));
        let bottom = 3.0 * TAU / 4.0;
        let samples = [bottom + 1e-9, bottom + 1e-6, bottom + 0.1, bottom + 1e-9];
        assert_eq!(circle.leading_on(samples, &axis, -5.0, 5.0, LINEAR_RESOLUTION), 2);
        assert_eq!(
            circle.leading_on([bottom + 0.1], &axis, -5.0, 5.0, LINEAR_RESOLUTION),
            0
        );
        assert_eq!(
            circle.leading_on(std::iter::empty(), &axis, -5.0, 5.0, LINEAR_RESOLUTION),
            0
        );
    }
}
