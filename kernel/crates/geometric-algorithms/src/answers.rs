//! The answers an operation keeps of the intersections of surfaces it asked ([`IntersectionAnswers`]): a question
//! asked twice while the operation runs, as the second boolean of a feature asks the pairs of faces the first one
//! asked, is answered by the answer of the first.
//!
//! The algorithms of this layer remember nothing; the operation that asks keeps the answers (a [`pm_cache::Scope`] of
//! its own) and asks through this module. An answer depends only on its question: the two surfaces, the region, the
//! hints and the tolerance, all of them equal. So a kept answer changes no result, only the speed.

use std::cmp::Ordering;
use std::hash::{Hash, Hasher};
use std::mem::discriminant;
use std::sync::Arc;

use pm_cache::Memo;
use pm_geometry::Surface;
use pm_numerics::{StableHasher, compare_exact};
use pm_trace::{Trace, TraceLevel};

use crate::{GeometricAlgorithmsSurface, Hints, IntersectionError, SearchRegion, SurfaceIntersection};

/// A question to [`GeometricAlgorithmsSurface::intersect`] or to [`GeometricAlgorithmsSurface::intersect_through`].
///
/// Invariant: none beyond its parts; two questions are equal if both surfaces, the region, the hints and the tolerance
/// are ([`Surface`] compares values, and shared definitions without a comparison of their data).
#[derive(Clone, Debug)]
struct SurfaceQuestion {
    surfaces: [Surface; 2],
    region: SearchRegion,
    hints: Hints,
    tol: f64,
}

impl SurfaceQuestion {
    /// True if this is the question of the arguments.
    fn is(&self, a: &Surface, b: &Surface, region: &SearchRegion, hints: &Hints, tol: f64) -> bool {
        self.surfaces[0] == *a
            && self.surfaces[1] == *b
            && self.region == *region
            && self.hints == *hints
            && compare_exact(self.tol, tol, "the tolerances of two questions: equal questions only") == Ordering::Equal
    }
}

/// The answers of the intersections of surfaces that an operation has got, by their questions; made empty by the
/// operation that begins its scope ([`pm_cache::Scope::slot`]).
///
/// A question is kept only where an answer is worth keeping: where a surface is a shared definition (a blend, a loft,
/// a NURBS surface...), which no closed form answers, and where nothing is recorded call by call
/// ([`TraceLevel::Calls`] and above show every call of the operation as it runs, so they get it).
///
/// Invariant: the answer of a kept question is the result of the call with its arguments. Established by
/// [`IntersectionAnswers::intersect`] and [`IntersectionAnswers::intersect_through`].
///
/// # Cost
/// The two memos ([`Memo`]); per kept answer the surfaces, the hints and the answer, whose curves are shared.
#[derive(Debug, Default)]
pub struct IntersectionAnswers {
    surfaces: Memo<SurfaceQuestion, Arc<Result<SurfaceIntersection, IntersectionError>>>,
    through: Memo<SurfaceQuestion, Arc<Result<SurfaceIntersection, IntersectionError>>>,
}

impl IntersectionAnswers {
    /// [`GeometricAlgorithmsSurface::intersect`] of `a` with `b`: the answer to the same question kept before, else
    /// the intersection, kept.
    ///
    /// # Preconditions
    /// As for [`GeometricAlgorithmsSurface::intersect`].
    ///
    /// # Errors
    /// Those of the intersection; a failure is kept as an answer as well.
    ///
    /// # Cost
    /// A lookup, and a clone of the answer where it was kept; otherwise the intersection, a lookup and the key.
    pub fn intersect(
        &self,
        a: &Surface,
        b: &Surface,
        region: &SearchRegion,
        hints: &Hints,
        tol: f64,
    ) -> Result<SurfaceIntersection, IntersectionError> {
        self.ask(&self.surfaces, (a, b, region, hints, tol), || {
            a.intersect(b, region, hints, tol)
        })
    }

    /// [`GeometricAlgorithmsSurface::intersect_through`] of `a` with `b`: the answer to the same question kept before,
    /// else the intersection, kept.
    ///
    /// # Preconditions
    /// As for [`GeometricAlgorithmsSurface::intersect_through`].
    ///
    /// # Errors
    /// Those of the intersection; a failure is kept as an answer as well.
    ///
    /// # Cost
    /// As [`IntersectionAnswers::intersect`].
    pub fn intersect_through(
        &self,
        a: &Surface,
        b: &Surface,
        region: &SearchRegion,
        hints: &Hints,
        tol: f64,
    ) -> Result<SurfaceIntersection, IntersectionError> {
        self.ask(&self.through, (a, b, region, hints, tol), || {
            a.intersect_through(b, region, hints, tol)
        })
    }

    /// The number of answers kept, of both ways.
    ///
    /// Only for the tests, never to decide a result: which answers are kept depends on who asked before.
    ///
    /// # Cost
    /// O(1).
    pub fn kept(&self) -> usize {
        self.surfaces.len() + self.through.len()
    }

    /// The answer of `memo` to the question `(a, b, region, hints, tol)`, computed by `compute` where it is not kept
    /// or not to be kept.
    fn ask(
        &self,
        memo: &Memo<SurfaceQuestion, Arc<Result<SurfaceIntersection, IntersectionError>>>,
        (a, b, region, hints, tol): (&Surface, &Surface, &SearchRegion, &Hints, f64),
        compute: impl FnOnce() -> Result<SurfaceIntersection, IntersectionError>,
    ) -> Result<SurfaceIntersection, IntersectionError> {
        let (Some(hash), true) = (identity(a, b), Trace::level() < TraceLevel::Calls) else {
            return compute();
        };
        let answer = memo.get_or_build(
            hash,
            |question| question.is(a, b, region, hints, tol),
            || SurfaceQuestion {
                surfaces: [a.clone(), b.clone()],
                region: *region,
                hints: hints.clone(),
                tol,
            },
            || Arc::new(compute()),
        );
        (*answer).clone()
    }
}

/// The hash that sorts the questions about `a` and `b` into buckets: of the kinds of both and the address of each
/// shared definition. None where neither is shared: a pair of analytic surfaces has a closed form or a short trace,
/// and no answer worth keeping.
///
/// Equal surfaces have the same hash only where they are the same definition; two equal definitions at other addresses
/// are other questions, which costs a second computation and never a wrong answer. An address is the hash of a
/// definition only while it lives: the question that is kept holds the surface, and with it the address.
fn identity(a: &Surface, b: &Surface) -> Option<u64> {
    let (address_a, address_b) = (address(a), address(b));
    if address_a.is_none() && address_b.is_none() {
        return None;
    }
    let mut hasher = StableHasher::new();
    for (surface, address) in [(a, address_a), (b, address_b)] {
        discriminant(surface).hash(&mut hasher);
        hasher.write_usize(address.unwrap_or(0));
    }
    Some(hasher.finish())
}

/// The address of the definition a surface shares, none for an analytic surface, which has none.
fn address(surface: &Surface) -> Option<usize> {
    match surface {
        Surface::Plane(_) | Surface::Cylinder(_) | Surface::Cone(_) | Surface::Sphere(_) | Surface::Torus(_) => None,
        Surface::Nurbs(s) => Some(Arc::as_ptr(s).addr()),
        Surface::Extrusion(s) => Some(Arc::as_ptr(s).addr()),
        Surface::Blend(s) => Some(Arc::as_ptr(s).addr()),
        Surface::Sweep(s) => Some(Arc::as_ptr(s).addr()),
        Surface::Loft(s) => Some(Arc::as_ptr(s).addr()),
        Surface::GuidedLoft(s) => Some(Arc::as_ptr(s).addr()),
        Surface::Offset(s) => Some(Arc::as_ptr(s).addr()),
        Surface::Straight(s) => Some(Arc::as_ptr(s).addr()),
    }
}

#[cfg(test)]
mod tests {
    use pm_geometry::{Cylinder, NurbsSurface, Plane};
    use pm_numerics::{Box2, LINEAR_RESOLUTION, Vec2, Vec3};
    use pm_trace::{Trace, monotonic_clock};

    use super::*;
    use crate::surface_test_support::{frame, region};

    /// A NURBS surface, the graph z = (x² + y²) / 20 over [−5, 5]², and the plane z = 1 that cuts it in a curve.
    fn pair() -> (Surface, Surface) {
        let breaks = vec![-5.0, -2.5, 0.0, 2.5, 5.0];
        let (graph, _) = NurbsSurface::fit(breaks.clone(), breaks, [false; 2], |x, y| {
            Ok(Vec3::new(x, y, (x * x + y * y) / 20.0))
        })
        .expect("smooth");
        let plane = Plane::new(frame(Vec3::new(0.0, 0.0, 1.0), Vec3::Z));
        (Surface::Nurbs(Arc::new(graph)), Surface::Plane(plane))
    }

    #[test]
    fn a_question_asked_again_is_answered_by_the_answer_kept() {
        let (a, b) = pair();
        let (region, hints) = (region(&a, &b), Hints::default());
        let answers = IntersectionAnswers::default();
        let first = answers.intersect(&a, &b, &region, &hints, LINEAR_RESOLUTION);
        let again = answers.intersect(&a, &b, &region, &hints, LINEAR_RESOLUTION);
        assert_eq!(answers.surfaces.len(), 1, "one question, one answer kept");
        assert_eq!(first, again);
        assert_eq!(
            first,
            a.intersect(&b, &region, &hints, LINEAR_RESOLUTION),
            "kept is as computed"
        );
        assert!(first.expect("a transversal cut").branches.len() == 1);
    }

    #[test]
    fn another_region_hints_tolerance_or_order_is_another_question() {
        let (a, b) = pair();
        let (region, hints) = (region(&a, &b), Hints::default());
        let answers = IntersectionAnswers::default();
        let _ = answers.intersect(&a, &b, &region, &hints, LINEAR_RESOLUTION);
        let smaller = SearchRegion {
            uv_a: Box2::new(Vec2::new(-4.0, -4.0), Vec2::new(4.0, 4.0)),
            ..region
        };
        let _ = answers.intersect(&a, &b, &smaller, &hints, LINEAR_RESOLUTION);
        let _ = answers.intersect(&a, &b, &region, &hints, 2.0 * LINEAR_RESOLUTION);
        let through = Hints {
            through: vec![Vec3::new(2.0, 2.0, 1.0)],
            ..Hints::default()
        };
        let _ = answers.intersect(&a, &b, &region, &through, LINEAR_RESOLUTION);
        let _ = answers.intersect(&b, &a, &region.swapped(), &hints, LINEAR_RESOLUTION);
        assert_eq!(answers.surfaces.len(), 5);
        assert!(answers.through.is_empty(), "the answers of the two ways are kept apart");
        let _ = answers.intersect_through(&a, &b, &region, &through, LINEAR_RESOLUTION);
        assert_eq!(answers.through.len(), 1);
    }

    #[test]
    fn a_handle_of_a_definition_asks_what_the_definition_asked() {
        let (a, b) = pair();
        let (region, hints) = (region(&a, &b), Hints::default());
        let answers = IntersectionAnswers::default();
        let _ = answers.intersect(&a.clone(), &b.clone(), &region, &hints, LINEAR_RESOLUTION);
        let _ = answers.intersect(&a, &b, &region, &hints, LINEAR_RESOLUTION);
        assert_eq!(
            answers.surfaces.len(),
            1,
            "a handle of the definition asks what the definition asked"
        );
    }

    #[test]
    fn a_pair_of_analytic_surfaces_is_not_kept() {
        let plane = Surface::Plane(Plane::new(frame(Vec3::ZERO, Vec3::Z)));
        let cylinder = Surface::Cylinder(Cylinder::new(frame(Vec3::ZERO, Vec3::X), 3.0));
        let region = region(&plane, &cylinder);
        let answers = IntersectionAnswers::default();
        let kept = answers.intersect(&plane, &cylinder, &region, &Hints::default(), LINEAR_RESOLUTION);
        assert_eq!(
            kept,
            plane.intersect(&cylinder, &region, &Hints::default(), LINEAR_RESOLUTION)
        );
        assert!(answers.surfaces.is_empty());
        assert!(identity(&plane, &cylinder).is_none());
    }

    #[test]
    fn nothing_is_kept_where_every_call_is_recorded() {
        let (a, b) = pair();
        let (region, hints) = (region(&a, &b), Hints::default());
        let answers = IntersectionAnswers::default();
        let (_, _) = Trace::record(TraceLevel::Calls, "calls".to_string(), monotonic_clock, || {
            answers.intersect(&a, &b, &region, &hints, LINEAR_RESOLUTION)
        });
        assert!(answers.surfaces.is_empty());
        let (_, _) = Trace::record(TraceLevel::Spans, "spans".to_string(), monotonic_clock, || {
            answers.intersect(&a, &b, &region, &hints, LINEAR_RESOLUTION)
        });
        assert_eq!(answers.surfaces.len(), 1);
    }
}
