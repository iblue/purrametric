//! Geometry: curves and surfaces and their evaluation in their own parametrization. Geometry knows nothing of
//! topology; which geometry belongs to which face, edge or lane the topology stores.
//!
//! | Class | Map | Belongs in the topology to |
//! |---|---|---|
//! | [`Surface`] | (u, v) → (x, y, z) | face |
//! | [`Curve`] | t → (x, y, z) | edge |
//! | [`PCurve`] | t → (u, v), a curve in the parameter plane of a surface | lane |
//!
//! # Representation
//!
//! `Surface`, `Curve` and `PCurve` are closed enums with data. Every variant is a type of its own implementing a common
//! trait ([`SurfaceEval`], [`CurveEval`], [`PCurveEval`]); the enums implement the trait too, forwarding to the
//! variant with a single `match`. What is stored, referenced by the topology and passed to higher layers is always
//! the enum. Higher layers add operations (projection, intersection, recognition of shapes) as extensions with a
//! `match` of their own and need the concrete type, which an enum gives them without a downcast; an operation on two
//! objects distinguishes the pair in one place, and a `match` without a wildcard makes the compiler report every place
//! a new type has to be handled.
//!
//! Every type computes its derivatives explicitly with its own formulas, in closed form for the analytic types and by
//! the chain rule from their parts for the composite types; there is no automatic differentiation, and every
//! derivative is tested against difference quotients.
//!
//! # Invariants of all geometry
//!
//! - **Every surface and every curve is unbounded**: defined wherever it is regular, not only where a face or an edge
//!   shows it. Bounds exist only where the surface itself ends (at a pole); periodic directions are closed. `domain`
//!   tells the range and why it ends. Faces and edges bound geometry, never the geometry itself.
//! - **Immutable and shared.** Changing means building a new object. Variants with data on the heap hold it in an
//!   [`Arc`](std::sync::Arc), the analytic variants are small and copied, so cloning an enum is always cheap.
//! - **No kinks and no jumps of curvature**: every surface and curve is G1 (a kink is an edge), and smooth within its
//!   parametrization. The analytic types are smooth anyway; a composite type inherits the continuity of its parts.
//! - **Analytic if possible**: a construction whose result is an analytic type yields that type. Where deciding that
//!   needs a tolerance, the decision lies in the geometric algorithms, not here.
//! - **Periodic parameters are unbounded**: in a periodic direction with period P, (u, v) and (u + P, v) are the same
//!   point, and a curve in the parameter plane runs on across the seam instead of jumping back.
//!
//! # Preconditions
//!
//! A violated precondition is a bug of the caller. Like the numerics below it, geometry aborts with `assert!` or
//! `panic!` and a message explaining the violation; the boundary at the feature reports it as an unspecified bug.
#![cfg_attr(dylint_lib = "float_comparison", deny(float_comparison))]

mod analytic_box;
mod approach;
mod approximation;
#[cfg(test)]
mod approximation_tests;
mod bernstein;
mod blend;
mod blend_ball;
#[cfg(test)]
mod blend_ball_tests;
mod blend_conic;
mod blend_curvature;
mod blend_folds;
mod blend_surface;
mod blend_trace;
mod carried;
mod chain_carriage;
mod chart;
mod circle;
mod circle2;
mod closed_form;
mod coincidence;
mod comb;
mod cone;
mod continued;
mod continuity;
mod curve;
mod curve_chain;
mod curve_support;
mod curves_plane;
mod cylinder;
mod derivatives;
mod development;
#[cfg(test)]
mod development_tests;
mod domain;
mod ellipse;
mod ellipse2;
mod eval;
mod extrusion;
mod fit;
mod frame;
mod geodesic;
mod grid_map;
mod guided_loft_surface;
mod interpolation;
mod interpolation_change;
mod knots;
mod line;
mod line2;
mod loft_surface;
mod measured_chain;
mod metric;
mod motion;
mod net_order;
mod normal_cone;
mod nurbs;
mod nurbs_axis;
mod nurbs_grid;
#[cfg(test)]
mod nurbs_grid_tests;
mod nurbs_inverse;
mod nurbs_piece;
mod nurbs_prolong;
mod nurbs_refine;
mod nurbs_surface;
#[cfg(test)]
mod nurbs_surface_tests;
mod offset_surface;
mod pcurve;
mod periodic;
mod piece_memo;
mod piece_on_surface;
#[cfg(test)]
mod piece_on_surface_tests;
mod pieces;
mod plane;
mod revolution;
mod ribbon;
mod rim;
mod row_fit;
mod run_course;
mod set_image;
mod singularity;
mod sinusoid2;
mod sphere;
mod spline_data;
mod spline_map;
mod square_map;
mod squared_distance;
pub mod subd;
mod surface;
mod surface_curve;
mod surface_graph;
mod sweep_surface;
mod torus;
mod wave;

#[cfg(test)]
mod rounding_tests;
#[cfg(test)]
mod singularity_tests;
#[cfg(any(test, feature = "test-support"))]
#[cfg_attr(
    dylint_lib = "float_comparison",
    allow(
        float_comparison,
        reason = "code of the tests, compiled outside cfg(test) as well with the feature for the tests of other crates"
    )
)]
pub mod test_support;

pub use approach::{APPROACH_MAX_PAIRS, Approach, ApproachBuffers};
pub use approximation::{
    Approximation, CurveApproximation, DeviationBounds, HigherDerivativeBounds, KeptApproximation,
};
pub use bernstein::{ControlsOnPart, PATCH_CAPACITY, Patch, SEGMENT_CAPACITY, Segment, UNIFORM_CUBIC_BEZIER_WEIGHTS};
pub use blend::{
    BallCurve, BallSize, BandApex, BlendSection, BlendSupport, Blended, ContactCurve, ContactPoint, EdgeChord, Law,
    MIN_CHORD_WIDTH, NormalSide, Sample, SectionThroughError, SupportFoot, SupportSide, Symmetry,
};
pub use blend_ball::{StandingBall, Touch, circle_across};
pub use blend_conic::{CONIC_REACH, CONIC_REACH_WEIGHT, ConicArc};
pub use blend_curvature::{
    CURVATURE_LAYOUT_NODES, CURVATURE_REACH, CurvatureArc, CurvatureArcRate, CurvatureBoundary, CurvatureBounds,
    CurvatureFit, CurvatureStation, CurvatureStrip, CurvatureTouch, KeptContacts, KeptProjections, LayoutError,
    LayoutMotion, ProvenRows, RowProofs, SectionResidual, SpringJet, SpringOrder, curvature_spring_ratio,
};
pub use blend_surface::{
    ArcPiece, BLEND_FIRST_CHUNK_DIVISOR, BLEND_FOOT_HALVINGS, BesideRunOut, BlendBuild, BlendCourse, BlendData,
    BlendDefinition, BlendGuide, BlendRunOuts, BlendStart, BlendSurface, BlendSurfaceError, CARRIED_CONTACT_ACCURACY,
    CHORD_PLACE_REACH, ContactError, CrossSection, ModelledBall, RunOutEnd, RunOutSection, RunOutStart, SectionCircle,
    SectionFit, SectionPoint, SectionProfile, SectionRejection, SectionSolution, SectionStop, TUBE_CONE_HALVINGS,
    TUBE_PROOF_HALVINGS,
};
pub use blend_trace::{DRAWN_CHORDS, DRAWN_STATIONS, drawn_curve};
pub use carried::CarriedParameters;
pub use chain_carriage::{CARRIAGE_CONE_HALF_ANGLE_MAX, CarriageError, ChainCarriage};
pub use chart::{CHART_PIECES, Chart, ChartAxis};
pub use circle::Circle;
pub use circle2::Circle2;
pub use coincidence::Coincidence;
pub use comb::{COMB_END_INSET, COMB_LENGTH_CHORDS, COMB_MIN_TEETH_PER_SPAN, CombTooth};
pub use cone::Cone;
pub use continuity::{
    CONTINUITY_CURVATURE_FLOOR, CONTINUITY_RATE_FLOOR, Continuity, ContinuityTolerances, JOINT_LIMITS, JointSide,
    relative_curvature,
};
pub use curve::{
    Carrier, Continuation, Curve, CurveContinuation, CurvePlane, CurveSeparation, SEPARATION_ORDER, SpanLengths,
};
pub use curve_chain::{
    ChainBranch, ChainLinks, ChainPiece, CurveChain, JointKind, WIDE_KINK, continued_chain, link_chains,
};
pub use curve_support::{CurveSupport, CurveSupportPoint};
pub use curves_plane::{CurvePart, CurvesPlane, NearestPlane, PlaneHeight};
pub use cylinder::Cylinder;
pub use derivatives::{
    CurveDerivatives, DERIVATIVE_SLOTS, FIFTH_DERIVATIVES, FOURTH_DERIVATIVES, FundamentalForms, MAX_DERIVATIVE_ORDER,
    NEXT_DERIVATIVE_ORDER, OrientedNormal, PCurveDerivatives, Principal, SurfaceDerivatives,
};
pub use development::{
    ComputedDevelopment, DEVELOPMENT_MARGIN, DEVELOPMENT_MAX_CELLS, DEVELOPMENT_START_CELLS, DEVELOPMENT_START_STEPS,
    DEVELOPMENT_STEP_HALVINGS, Development, DevelopmentError,
};
pub use domain::{CurveDomain, Domain, DomainLimit, ParameterAxis, SEARCH_WINDOW_SPANS, SurfaceSide};
pub use ellipse::Ellipse;
pub use ellipse2::Ellipse2;
pub use eval::{
    AnalyticSurface, CurveEval, DerivativeEnclosures, FirstOrderEnclosures, NoRegion, PCurveEval, ParameterScales,
    SCALE_SAMPLES, SurfaceEval,
};
pub use extrusion::ExtrusionSurface;
pub use fit::{
    ControlLaying, FIT_BETWEEN_PLACES, FIT_DEGREE, FIT_IRREGULAR_HALVINGS, FIT_MAX_PATCHES, FIT_MAX_SPANS,
    FIT_SAMPLES_PER_SPAN, FIT_STALLED_HALVINGS, FIT_TRUE_ACCURACY, FitPoint, GRADED_RATIO, Place, Progress,
    SplineProjection, fit_breaks,
};
pub use frame::{AxialSpread, Frame, Frame2};
pub use geodesic::PathEnd;
pub use grid_map::{GridMap, GridNode};
pub use guided_loft_surface::{GuidedLoftSurface, LoftAnchor, LoftGuidance, LoftGuide, StretchMap};
pub use interpolation::{CubicEnds, INTERPOLATION_DEGREE, centripetal_nodes, moved_nodes};
pub use interpolation_change::{InterpolationChange, NodeRule, PointChange};
pub use knots::{
    BASIS_SLOTS, Basis, KnotVector, MAX_NURBS_DEGREE, NurbsError, SPAN_REFERENCE_DEGREE, clamp_ends, grouped_knots,
    insert_knot, insert_periodic_knot, remove_knot,
};
pub use line::Line;
pub use line2::Line2;
pub use loft_surface::{LoftBlend, LoftSection, LoftSurface, SectionMap};
pub use measured_chain::MeasuredChain;
pub use metric::{
    ARC_UNKNOWNS, CurveJet, FlatMetric, MeasuredLength, MetricForm, MetricLength, PlaneMetric, SEGMENT_UNKNOWNS,
    SymmetricForm2,
};
pub use motion::{Motion, MotionMap};
pub use net_order::{NetOrder, ORDERED_EXCESS};
pub use normal_cone::NormalCone;
pub use nurbs::{EXTENSION_TRANSITION_SPANS, NotC2Quintics, Nurbs, NurbsCurve, NurbsCurve2, REGULARITY_MAX_DEPTH};
pub use nurbs_grid::SurfaceGrid;
pub use nurbs_refine::{net_value, refined_net, refined_points};
pub use nurbs_surface::{NurbsSurface, RegularRange};
pub use offset_surface::OffsetSurface;
pub use pcurve::PCurve;
pub use periodic::{
    clamp_periodic, contains_angle, covers_period, periods_between, periods_from, periods_meeting, periods_up_to,
    representative_from, representative_in, representative_up_to, rest_of_period, unroll,
};
pub use piece_on_surface::{
    MEASUREMENT_SIZE_FLOOR, NoProof, NotSpanData, PieceDeviation, PieceOnSurface, ProofWay, RemainderTerms,
};
pub use pieces::{
    Coefficients, Join, PIECE_DEGREE, PIECE_POINTS, Pieces, SplineEnds, hermite_points, polynomial, power_form,
};
pub use plane::Plane;
pub use revolution::CUBIC_SPLINE_ERROR;
pub use ribbon::{RIBBON_MAX_ORDER, RIBBON_POINTS, Ribbon};
pub use row_fit::{FitRun, RowFit};
pub use run_course::{RunCourse, Transition};
pub use set_image::SetImage;
pub use singularity::{C1_JOINT_ORDER, C2_JOINT_ORDER, Singularity, SingularityKind};
pub use sinusoid2::Sinusoid2;
pub use sphere::Sphere;
pub use spline_data::{
    HomogeneousNet, SplineCut, SplineData, SplinePiece, allowed_multiplicity, greville_abscissae, inner_kinks,
    over_range, same_knot, same_weight,
};
pub use spline_map::{SPLINE_MAP_DEGREE, SPLINE_MAP_SUPPORT, SplineMap, SplineWeights};
pub use square_map::{
    SIDE_KINK_SHARE, SQUARE_SIDES, SidePiece, SidesMap, SquareMapError, coons_derivatives, coons_point, is_corner,
    square_corners,
};
pub use squared_distance::{SquaredDistance, SquaredPatchDistance};
pub use subd::{SubdChart, SubdSurface};
pub use surface::{
    DISTANCE_LIPSCHITZ, Implicit, LEVEL_PATCH_POINTS, LEVEL_POINTS, POLE_NORMAL_PLACES, Regularity, Surface,
};
pub use surface_curve::{ContactBounds, SurfaceCurve, UnverifiedContact, UnverifiedInterval, Winding};
pub use surface_graph::{GraphHeights, SurfaceGraph};
pub use sweep_surface::{
    CarriedCurve, CarriedProfile, CarriedSections, FOLD_HALVINGS, PlaneCrossing, PlaneSide, SWEEP_SPAN_ANGLE,
    SectionPlane, SweepMotion, SweepSurface, Twist,
};
pub use torus::Torus;
pub use wave::{Wave, WaveZeros};
