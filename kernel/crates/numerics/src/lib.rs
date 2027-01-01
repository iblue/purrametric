//! Numerics: general numerical foundations without reference to CAD. Solvers, the analysis of the Jacobian of a solved
//! system of constraints (degrees of freedom, redundant rows), linear algebra, vectors, transforms, rotation vectors
//! and their exponential map, polynomials in Bernstein form, trigonometric polynomials, jets (derivatives at a point
//! and their enclosures), the isolation of zeros by a Lipschitz constant, the band of a function of one variable (where
//! it lies within a bound, by enclosures), boxes, disjoint sets, assignments of the least cost, the bridges of a graph,
//! the swings of a sequence, the turning of a run of directions, oriented boxes and their separating axes, the hasher,
//! the division of ranges into equal parts, the global accuracy, the comparisons of floating-point numbers and the
//! exact predicates of the plane (orientation and in-circle).
//! Numerics knows nothing of curves, surfaces, topology or sketches; what it computes it receives through callbacks.
//!
//! # Determinism
//!
//! The whole kernel computes the same way on every platform (natively and in WebAssembly): the same operations in the
//! same order, every function from one implementation. Every decision with a tolerance can flip when a distance comes
//! out different right at a threshold; then one platform creates a vertex and the other does not, the topology and
//! the names differ, and saved references break on another machine. The rules below keep such differences out. No
//! result has to repeat digit by digit: whatever compares two results compares them within a tolerance. The rules
//! live here because numerics implements them, but they hold for every layer:
//!
//! - **No fused multiply-add**, neither by the compiler nor explicitly (`mul_add` is forbidden by a lint). An FMA
//!   rounds a·b + c once instead of twice and yields another value; WebAssembly has none, so no platform may use it.
//!   Rust never contracts on its own.
//! - **Square root and the transcendental functions from one source**: [`sqrt`], [`sin`], [`atan2`] and the others
//!   of this crate, never the methods of `f64` (forbidden by a lint).
//! - **No intrinsics with target-dependent expansion**, e.g. `powi`; integer powers are multiplied out.
//! - **No order that is not fixed:** no threads inside a solver, no iteration over a hash map, fixed order of
//!   reductions. Every sum here runs in index order.
//!
//! The basic operations, comparisons, conversions and `sqrt` are correctly rounded by IEEE 754, so the rest of the
//! kernel is deterministic without further effort.
//!
//! # Preconditions
//!
//! A violated precondition is a bug of the caller. Numerics lies below the crate that reports bugs, so it aborts with
//! `assert!` or `panic!` and a message that explains the violation; the boundary at the feature catches the abort and
//! reports it as an unspecified bug.

#![allow(
    clippy::needless_range_loop,
    reason = "the kernels index several arrays with the same indices, as the algorithms are written; iterator chains \
              would hide the algorithms without changing the code that runs"
)]

mod accuracy;
mod antiderivative;
mod assignment;
mod band;
mod bernstein;
mod bound;
mod box_tree;
mod boxes;
mod compare;
mod conjugate;
mod constrained;
#[cfg(test)]
mod enclosure_tests;
mod exact;
mod extremum;
mod freedom;
mod graphs;
mod hasher;
mod integrals;
mod jet;
mod linalg;
mod lipschitz;
mod math;
mod matrix3;
mod motion2;
mod oriented_box;
mod parts;
mod places;
mod polynomial_places;
mod predicates;
mod quadrature;
mod quintic_nodes;
mod range;
mod roots;
mod rotation;
mod scatter;
mod sets;
mod solve;
mod swings;
mod traced;
mod transform;
mod trig;
mod turning;
mod twist2;
mod vector;

pub use accuracy::{
    ANGULAR_RESOLUTION, CONSTRAINT_RESOLUTION, CONSTRAINT_TARGET, CORRECTOR_TARGET, ContactBudget, DISPLACEMENT_FACTOR,
    EQUILIBRIUM_RESIDUAL, FIT_ACCURACY, LINEAR_RESOLUTION, MAX_IMPORT_TOL, MAX_LOCAL_TOL, MEASURE_ACCURACY,
    MIN_CUT_SINE, MIN_FEATURE_FACTOR, MODEL_EXTENT, MODEL_SPACING, NORMAL_ROUNDING, PARAMETER_RESOLUTION,
    RESIDUAL_ROUNDING, SKETCH_LENGTH_ACCURACY, SKETCH_METRIC_TARGET, TARGET_DIVISOR, TENTH, TRANSVERSE_FIT_ACCURACY,
    UMBILIC_RESOLUTION, agrees_to_order_within, ball_half_angle, capped_tolerance, compare_parameters, crossing_zone,
    exceeds_local_tolerance, exceeds_stored_tolerance, first_order_reach, floored_tolerance, gap_of_order,
    is_regular_within, is_same_curvature_within, is_same_normal_within, is_sliver, is_tangent_within, larger_tolerance,
    largest_tolerance, nth_order_reach, parameter_resolution_at, parameter_step, residual_rounding_at, same_parameter,
    second_order_angle, second_order_reach, second_order_step, single_precision_rounding, total_order_key, touch_zone,
    zone_side,
};
pub use antiderivative::Antiderivative;
pub use assignment::least_assignment;
pub use band::{BAND_MAX_PARTS, Band, BandBounds, BandError, BandPart, Verdict};
pub use bernstein::{
    BERNSTEIN_BOUND_CAPACITY, BERNSTEIN_BOUND_HALVINGS, BERNSTEIN_CAPACITY, BernsteinBound, InnerProductSpace,
    VectorSpace, bernstein_derivative_gram, bernstein_elevate, bernstein_elevation_matrix, bernstein_gram,
    bernstein_pair_weight, bernstein_product, bernstein_product_of, bernstein_product_over, bernstein_split_left,
    bernstein_split_right, bernstein_split_rows_left, bernstein_split_rows_right, bernstein_to_power,
    bernstein_value_and_slope, bernstein_within, bernstein_within_of, binomial, power_derivative, power_derivatives,
    power_to_bernstein,
};
pub use bound::{LowerBound, UpperBound};
pub use box_tree::{BOX_TREE_LEAF, BoxTree, NearestFirst};
pub use boxes::{Box2, Box3, is_finite_range};
pub use compare::{
    Comparison, clamp_exact, classify, compare_exact, compare_with_tolerance, count_at_most, equal_exact,
    first_of_least, larger_exact, largest_exact, least_ordered_assignment, nearest_approaches, proven_sign,
    sign_of_bound, smaller_exact, smallest_exact,
};
pub use conjugate::{CgSolution, ConjugateGradient};
pub use constrained::{ConstrainedAccuracy, ConstrainedLeastSquares, ConstrainedSolution, LinearInequality};
pub use extremum::{EXTREMUM_MAX_STEPS, Extremum};
pub use freedom::{ANALYSIS_RATIO, Freedom};
pub use graphs::{SimplePaths, bridges, directed_paths, first_chord, simple_paths, simple_rings};
pub use hasher::{SplitMix64, StableHasher};
pub use integrals::hypotenuse_integral;
pub use jet::{Bounded, Jet, Jet3, JetScalar, composed};
pub use linalg::{
    Cholesky, Matrix, MatrixBlock, QR, SINGULAR_PIVOT, SymmetricEigen2, SymmetricEnvelope, Vector, max_abs,
};
pub use lipschitz::{Enclosure, ISOLATION_MAX_PARTS, Isolated, Lipschitz};
pub use math::{
    ACOS_ERROR_ULPS, ASIN_ERROR_ULPS, ATAN2_ERROR_ULPS, SIN_COS_ERROR_ULPS, acos, asin, asinh, atan, atan2, cbrt, cos,
    cos_sin_derivative, cos_sin_derivative_of, exp, ln, log2, log10, pow, sin, sin_cos, sin_cos_degrees, sinc, sqrt,
    tan, tan_degrees,
};
pub use matrix3::Mat3;
pub use motion2::Motion2;
pub use oriented_box::OrientedBox;
pub use parts::{part_at, part_bound, part_bounds, part_middles, smoothstep};
pub use places::with_places;
pub use polynomial_places::PolynomialPlaces;
pub use predicates::{convex_hull, crossing_share, in_circle, left_turns, orient};
pub use quadrature::{
    BLOCK_NODES, COLUMN_EXACT_DEGREE, Integrand, KRONROD_EXACT_DEGREE, QUADRATURE_MAX_INTERVALS, Quadrature,
    QuadratureTarget, gauss_legendre,
};
pub use quintic_nodes::QuinticNodes;
pub use range::{Meeting, Placement, Range, consecutive_stops, cross_of_ranges, dot_of_ranges};
pub use roots::{Polynomial, ROOT_MAX_STEPS, Roots};
pub use rotation::ROTATION_SERIES_BELOW;
pub use scatter::Scatter;
pub use sets::DisjointSets;
pub use solve::{
    DRAG_WEIGHT, GN_CREEP_REACH, GN_CREEP_SHARE, GN_DAMPING, GN_LEAST_PART, GN_MAX_SHRINKS, GN_MAX_STEPS, GN_PART,
    GN_PART_STEPS, GN_SHRINK, GN_SLIDE_FALL, GN_SLIDE_RATIO, GN_SLIDE_SHRINKS, GaussNewton, GaussNewtonResult,
    LeastSquares, Minimum, NEWTON_MAX_STEPS, Newton, SMALL_SYSTEM, SolveError, solve_small, solve_small_over,
};
pub use swings::{swings, swings_above};
pub use traced::{TracedPoints, TracedPolyline, TracedSegments, TracedVector};
pub use transform::Transform;
pub use trig::TrigPolynomial;
pub use turning::{polyline_turning, turning};
pub use twist2::{TWIST_SERIES_BELOW, Twist2, Twisted};
pub use vector::{NearestPlace, Vec2, Vec3};
