//! Calls of the comparisons of pm-numerics: an exact one without a reason as a non-empty literal reported, one with a
//! tolerance chosen as a number at the call reported, the others not.

use pm_numerics::{
    Comparison, LINEAR_RESOLUTION, Vec3, clamp_exact, classify, compare_exact, compare_with_tolerance, larger_exact,
    largest_exact, smaller_exact, smallest_exact,
};

fn exact(a: f64, b: f64, reason: &'static str) -> f64 {
    let _ = compare_exact(a, b, "knots of the same curve");
    let _ = compare_exact(a, b, "");
    let _ = compare_exact(a, b, "   ");
    let _ = compare_exact(a, b, reason);
    let _ = smaller_exact(a, b, "the nearer of two candidates, a tie changes nothing");
    let _ = larger_exact(a, b, "values of the same origin, ordered by their construction");
    let _ = smallest_exact([a, b], 1.0, "the nearest of the candidates, a tie changes nothing");
    let _ = largest_exact([a, b], 0.0, "values of the same origin, ordered by their construction");
    let _ = smallest_exact([a, b], 1.0, "");
    let _ = largest_exact([a, b], 0.0, reason);
    clamp_exact(a, 0.0, 1.0, reason)
}

fn with_tolerance(a: f64, b: f64, d: Vec3, tol: f64) -> bool {
    let named = compare_with_tolerance(a, b, LINEAR_RESOLUTION) == Comparison::Within;
    let derived = classify(a, 2.0 * tol) == Comparison::Within;
    let chosen = compare_with_tolerance(a, b, 1e-6) == Comparison::Within;
    let negated = classify(a, -1e-6) == Comparison::Less;
    let method = d.is_parallel_within(Vec3::X, 10.0, 1e-4);
    let path = Vec3::coincides(d, Vec3::ZERO, 1e-4);
    named && derived && chosen && negated && method && path
}

fn main() {
    let _ = (
        exact(1.0, 2.0, "values of an example"),
        with_tolerance(1.0, 2.0, Vec3::X, 1e-5),
    );
}
