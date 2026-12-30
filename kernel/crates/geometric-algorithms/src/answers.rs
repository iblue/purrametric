//! What an operation keeps of the geometry it asks for: the answers of the intersections ([`IntersectionAnswers`]) and
//! the definitions of the surfaces it makes ([`SharedSurfaces`]). A question asked twice while the operation runs, as
//! the second boolean of a feature asks the pairs of faces the first one asked, is answered by the answer of the first;
//! and so is one the operation before asked, as each feature checks the body the features before it left.
//!
//! The algorithms of this layer remember nothing; the operation that asks keeps the answers (a [`pm_cache::Scope`] of
//! its own) and asks through this module. An answer depends only on its question: the two surfaces or the curve and the
//! surface, the region, what else is known and the tolerance, all of them equal. So a kept answer changes no result,
//! only the speed.

use std::cmp::Ordering;
use std::hash::{Hash, Hasher};
use std::mem::discriminant;
use std::sync::Arc;

use pm_cache::{HandedOn, Slot};
use pm_geometry::{Carrier, Curve, PCurve, Surface, SurfaceEval};
use pm_numerics::{Box2, StableHasher, Vec2, compare_exact, equal_exact};
use pm_trace::{Trace, TraceLevel};

use crate::curve_curve::Beyond;
use crate::{
    CurveSurfaceIntersection, GeometricAlgorithmsCurve, GeometricAlgorithmsSurface, Hints, IntersectionError,
    SearchRegion, SurfaceIntersection,
};

/// A question to [`GeometricAlgorithmsSurface::intersect`].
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

/// A question about a curve and a surface ([`GeometricAlgorithmsCurve::intersect_surface_knowing`]), by the values it
/// depends on.
///
/// Invariant: none beyond its parts; two questions are equal if all parts are ([`Curve`] and [`Surface`] compare
/// values, and shared definitions without a comparison of their data).
#[derive(Clone, Copy, Debug)]
pub struct CurveQuestion<'a> {
    /// The curve.
    pub curve: &'a Curve,
    /// The surface.
    pub surface: &'a Surface,
    /// The range of the curve.
    pub range: (f64, f64),
    /// The parameter range on the surface.
    pub uv: Box2,
    /// The tolerance.
    pub tol: f64,
    /// The surfaces the curve lies on, with its curves there.
    pub known: &'a [Carrier<'a>],
    /// What the continuation of the curve beyond its data depends on besides the curve and `known`: the tolerance it is
    /// made with; none where the curve has no continuation.
    pub continued: Option<f64>,
}

/// A [`CurveQuestion`] as it is kept.
#[derive(Clone, Debug)]
struct KeptCurveQuestion {
    curve: Curve,
    surface: Surface,
    range: (f64, f64),
    uv: Box2,
    tol: f64,
    known: Vec<(Surface, PCurve)>,
    continued: Option<f64>,
}

impl CurveQuestion<'_> {
    /// True if an answer is worth keeping: where the curve or the surface is a shared definition, which no closed form
    /// answers.
    fn is_worth_keeping(&self) -> bool {
        matches!(self.curve, Curve::Nurbs(_) | Curve::Surface(_)) || address(self.surface).is_some()
    }

    /// The hash that sorts the questions into buckets: of the kinds of the curve and the surface and of the numbers of
    /// the question. The same for equal curves and surfaces of other definitions, whose data only the comparison reads.
    fn identity(&self) -> u64 {
        let mut hasher = StableHasher::new();
        discriminant(self.curve).hash(&mut hasher);
        discriminant(self.surface).hash(&mut hasher);
        let (a, b) = (self.uv.min, self.uv.max);
        for x in [self.range.0, self.range.1, a.x, a.y, b.x, b.y, self.tol] {
            hasher.write_u64(x.to_bits());
        }
        hasher.finish()
    }

    /// True if `kept` is this question.
    fn is(&self, kept: &KeptCurveQuestion) -> bool {
        let same = |a: f64, b: f64| {
            compare_exact(a, b, "the numbers of two questions: equal questions only") == Ordering::Equal
        };
        same(self.range.0, kept.range.0)
            && same(self.range.1, kept.range.1)
            && same(self.tol, kept.tol)
            && equal_exact(&self.uv, &kept.uv, "the regions of two questions: equal questions only")
            && match (self.continued, kept.continued) {
                (Some(a), Some(b)) => same(a, b),
                (None, None) => true,
                (Some(_), None) | (None, Some(_)) => false,
            }
            && self.known.len() == kept.known.len()
            && *self.curve == kept.curve
            && *self.surface == kept.surface
            && self
                .known
                .iter()
                .zip(&kept.known)
                .all(|(carrier, (surface, pcurve))| carrier.surface == surface && carrier.pcurve == *pcurve)
    }

    /// The question as it is kept.
    fn kept(&self) -> KeptCurveQuestion {
        KeptCurveQuestion {
            curve: self.curve.clone(),
            surface: self.surface.clone(),
            range: self.range,
            uv: self.uv,
            tol: self.tol,
            known: self
                .known
                .iter()
                .map(|carrier| (carrier.surface.clone(), carrier.pcurve.clone()))
                .collect(),
            continued: self.continued,
        }
    }
}

/// The answers of the intersections that an operation and the one before it have got, by their questions; made by the
/// scope of the operation ([`pm_cache::Scope::slot`]).
///
/// A question is kept only where an answer is worth keeping: where a surface is a shared definition (a blend, a loft,
/// a NURBS surface...), which no closed form answers, and where nothing is recorded call by call
/// ([`TraceLevel::Calls`] and above show every call of the operation as it runs, so they get it).
///
/// Invariant: the answer of a kept question is the result of the call with its arguments. Established by
/// [`IntersectionAnswers::intersect`] and [`IntersectionAnswers::intersect_curve`].
///
/// # Cost
/// Two memos ([`HandedOn`]); per kept answer the question and the answer, whose surfaces and curves are shared.
#[derive(Debug, Default)]
pub struct IntersectionAnswers {
    surfaces: HandedOn<SurfaceQuestion, Arc<Result<SurfaceIntersection, IntersectionError>>>,
    curves: HandedOn<KeptCurveQuestion, Arc<Result<CurveSurfaceIntersection, IntersectionError>>>,
}

impl Slot for IntersectionAnswers {
    fn after(before: &IntersectionAnswers) -> IntersectionAnswers {
        IntersectionAnswers {
            surfaces: HandedOn::after(&before.surfaces),
            curves: HandedOn::after(&before.curves),
        }
    }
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
        let (Some(hash), true) = (identity(a, b), Trace::level() < TraceLevel::Calls) else {
            return a.intersect(b, region, hints, tol);
        };
        let answer = self.surfaces.get_or_build(
            hash,
            |question| question.is(a, b, region, hints, tol),
            || SurfaceQuestion {
                surfaces: [a.clone(), b.clone()],
                region: *region,
                hints: hints.clone(),
                tol,
            },
            || Arc::new(a.intersect(b, region, hints, tol)),
        );
        (*answer).clone()
    }

    /// [`GeometricAlgorithmsCurve::intersect_surface_knowing`] with the parts of `question`: the answer to the same
    /// question kept before, else the intersection, kept.
    ///
    /// # Preconditions
    /// As for [`GeometricAlgorithmsCurve::intersect_surface_knowing`]; what `beyond` gives depends only on the curve,
    /// the surfaces it is known to lie on and the tolerance [`CurveQuestion::continued`], and it gives nothing without
    /// one.
    ///
    /// # Errors
    /// Those of the intersection; a failure is kept as an answer as well.
    ///
    /// # Cost
    /// A lookup, and a clone of the answer where it was kept; otherwise the intersection, a lookup and the key.
    pub fn intersect_curve(
        &self,
        question: &CurveQuestion<'_>,
        beyond: Beyond<'_>,
    ) -> Result<CurveSurfaceIntersection, IntersectionError> {
        let &CurveQuestion {
            curve,
            surface,
            range,
            uv,
            tol,
            known,
            ..
        } = question;
        let computed = || curve.intersect_surface_knowing(surface, range, uv, tol, known, beyond);
        if !question.is_worth_keeping() || Trace::level() >= TraceLevel::Calls {
            return computed();
        }
        let answer = self.curves.get_or_build(
            question.identity(),
            |kept| question.is(kept),
            || question.kept(),
            || Arc::new(computed()),
        );
        (*answer).clone()
    }

    /// The number of answers of intersections of surfaces kept.
    ///
    /// Only for the tests, never to decide a result: which answers are kept depends on who asked before.
    ///
    /// # Cost
    /// O(1).
    pub fn kept(&self) -> usize {
        self.surfaces.len()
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
        Surface::Subd(s) => Some(Arc::as_ptr(s.net()).addr()),
        Surface::Extrusion(s) => Some(Arc::as_ptr(s).addr()),
        Surface::Blend(s) => Some(Arc::as_ptr(s).addr()),
        Surface::Sweep(s) => Some(Arc::as_ptr(s).addr()),
        Surface::Loft(s) => Some(Arc::as_ptr(s).addr()),
        Surface::GuidedLoft(s) => Some(Arc::as_ptr(s).addr()),
        Surface::Offset(s) => Some(Arc::as_ptr(s).addr()),
    }
}

/// The definitions of the surfaces an operation and the one before it made, so that an equal surface made again is a
/// handle of the first one: the searches keep with a definition what they asked of it, and two handles of one
/// definition are equal without a comparison of their data. E.g. the offsets of the faces of a solid that an operation
/// tries with one set of its blends taken out and then with another.
///
/// Invariant: every surface kept is a shared definition, and no two are equal, as far as the memo has room. Established
/// by [`SharedSurfaces::shared`].
///
/// # Cost
/// A memo of handles ([`HandedOn`]); a definition lives, with what the searches keep with it, until the operation after
/// next begins.
#[derive(Debug, Default)]
pub struct SharedSurfaces {
    made: HandedOn<Surface, Surface>,
}

impl Slot for SharedSurfaces {
    fn after(before: &SharedSurfaces) -> SharedSurfaces {
        SharedSurfaces {
            made: HandedOn::after(&before.made),
        }
    }
}

impl SharedSurfaces {
    /// The equal surface made before, else `surface`, kept. An analytic surface shares no definition and is given back.
    ///
    /// # Cost
    /// An evaluation of the surface, a lookup and a comparison of the data with those of an equal surface.
    pub fn shared(&self, surface: Surface) -> Surface {
        if address(&surface).is_none() {
            return surface;
        }
        self.made.get_or_build(
            content_hash(&surface),
            |made| *made == surface,
            || surface.clone(),
            || surface.clone(),
        )
    }
}

/// A hash of the kind of a surface, its domain and its point in the middle of it: the same for equal surfaces, whatever
/// their definitions.
fn content_hash(surface: &Surface) -> u64 {
    let domain = surface.domain(Box2::unbounded()).bounds();
    // The middle of a range, its finite end where it has one, 0 where it has none: a parameter in the range.
    let within = |lo: f64, hi: f64| match (lo.is_finite(), hi.is_finite()) {
        (true, true) => lo + (hi - lo) / 2.0,
        (true, false) => lo,
        (false, true) => hi,
        (false, false) => 0.0,
    };
    let at = Vec2::new(within(domain.min.x, domain.max.x), within(domain.min.y, domain.max.y));
    let point = surface.eval(at.x, at.y);
    let mut hasher = StableHasher::new();
    discriminant(surface).hash(&mut hasher);
    for x in [at.x, at.y, point.x, point.y, point.z] {
        hasher.write_u64(x.to_bits());
    }
    hasher.finish()
}

#[cfg(test)]
mod tests {
    use pm_geometry::{Cylinder, Line, Line2, NurbsSurface, Plane};
    use pm_numerics::{LINEAR_RESOLUTION, Transform, Vec3};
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

    /// A question about a line that pierces the graph of [`pair`] twice, on the graph `surface`.
    fn piercing<'a>(curve: &'a Curve, surface: &'a Surface, known: &'a [Carrier<'a>]) -> CurveQuestion<'a> {
        CurveQuestion {
            curve,
            surface,
            range: (-4.0, 4.0),
            uv: Box2::new(Vec2::new(-5.0, -5.0), Vec2::new(5.0, 5.0)),
            tol: LINEAR_RESOLUTION,
            known,
            continued: None,
        }
    }

    #[test]
    fn a_question_about_a_curve_is_answered_by_the_answer_to_the_equal_one() {
        let (graph, plane) = pair();
        // The same graph as another definition, as an operation makes it that tries again.
        let (twin, _) = pair();
        let line = Curve::Line(Line::new(Vec3::new(0.0, 0.5, 0.4), Vec3::X));
        let answers = IntersectionAnswers::default();
        let question = piercing(&line, &graph, &[]);
        let first = answers.intersect_curve(&question, &|| None);
        assert_eq!(first.as_ref().expect("decided").points.len(), 2);
        assert_eq!(
            first,
            line.intersect_surface(&graph, -4.0, 4.0, question.uv, LINEAR_RESOLUTION)
        );
        let again = answers.intersect_curve(&piercing(&line, &twin, &[]), &|| None);
        assert_eq!((again, answers.curves.len()), (first.clone(), 1), "an equal surface");
        // Every part of the question counts.
        let on = PCurve::Line2(Line2::new(Vec2::new(0.0, 0.5), Vec2::new(1.0, 0.0)));
        let known = [Carrier {
            surface: &plane,
            pcurve: on,
        }];
        let smaller = Box2::new(Vec2::new(-5.0, -5.0), Vec2::new(0.0, 5.0));
        for (kept, other) in [
            piercing(&line, &graph, &known),
            CurveQuestion {
                range: (-4.0, 0.0),
                ..question
            },
            CurveQuestion {
                uv: smaller,
                ..question
            },
            CurveQuestion {
                tol: 2.0 * LINEAR_RESOLUTION,
                ..question
            },
            CurveQuestion {
                continued: Some(LINEAR_RESOLUTION),
                ..question
            },
        ]
        .into_iter()
        .enumerate()
        {
            let _ = answers.intersect_curve(&other, &|| None);
            assert_eq!(answers.curves.len(), kept + 2, "{other:?}");
        }
        // The operation after this one gets the answers it asks for.
        let next = IntersectionAnswers::after(&answers);
        assert_eq!(next.intersect_curve(&question, &|| None), first);
        assert_eq!((next.curves.len(), next.kept()), (1, 0));
    }

    #[test]
    fn a_line_against_a_plane_is_not_kept() {
        let plane = Surface::Plane(Plane::new(frame(Vec3::ZERO, Vec3::Z)));
        let line = Curve::Line(Line::new(Vec3::new(0.0, 0.0, -1.0), Vec3::Z));
        let answers = IntersectionAnswers::default();
        let met = answers.intersect_curve(&piercing(&line, &plane, &[]), &|| None);
        assert_eq!(met.expect("decided").points.len(), 1);
        assert!(answers.curves.is_empty());
    }

    #[test]
    fn an_equal_surface_made_again_is_a_handle_of_the_first() {
        let made = SharedSurfaces::default();
        let ((first, plane), (again, _)) = (pair(), pair());
        assert_ne!(address(&first), address(&again));
        assert_eq!(address(&made.shared(first.clone())), address(&first));
        assert_eq!(address(&made.shared(again.clone())), address(&first));
        // An analytic surface has no definition to share, and another surface is another one.
        assert_eq!(made.shared(plane.clone()), plane);
        let moved = first.transformed(&Transform::from_translation(Vec3::X));
        assert_eq!(address(&made.shared(moved.clone())), address(&moved));
        assert_eq!(made.made.len(), 2);
        // Handed on to the operation after.
        assert_eq!(address(&SharedSurfaces::after(&made).shared(again)), address(&first));
    }
}
