//! The tests of the course of the edge of a blend surface the build makes along an edge given as data and continued
//! beyond them: where the course asks the continuation for pieces, and where it ends.

use std::f64::consts::{FRAC_PI_2, TAU};
use std::sync::Arc;

use pm_geometry::test_support::StraightContinuation;
use pm_geometry::test_support::blend_fixtures::{box_edge_as_data, circular, rim_parts, seeds};
use pm_geometry::{
    BlendCourse, BlendStart, BlendSupport, BlendSurface, CurveEval, DomainLimit, Law, NormalSide, SurfaceEval,
};
use pm_numerics::{LINEAR_RESOLUTION, Vec3, is_sliver, parameter_resolution_at};

use crate::prelude::*;

use super::tests::closed_rim;

/// The round of radius 1 of the rim of radius 5 of a cylinder over [t0, t1] of the rim, whose circle has the end of
/// a span at every quarter turn.
fn rim_round_over(t0: f64, t1: f64) -> BlendSurface {
    let (mantle, top, rim) = rim_parts();
    BlendSurface::new(
        BlendSupport::Surface(mantle.clone(), NormalSide::Negative),
        BlendSupport::Surface(top.clone(), NormalSide::Negative),
        circular(Law::Constant(1.0)),
        rim.clone(),
        t0,
        t1,
        BlendStart::Edge(seeds(&mantle, &top, &rim, t0)),
    )
    .expect("a cross section everywhere")
}

#[test]
fn an_end_of_a_span_of_the_edge_beside_an_end_of_the_range_is_none() {
    // The rim starts 10⁻⁹ after a quarter turn of its circle, 5 · 10⁻⁹ mm along it: many parameter resolutions, and
    // nothing in space. A stretch that ends or starts at that start has no span between the quarter and it.
    let t0 = FRAC_PI_2 + 1e-9;
    assert!(!is_sliver(FRAC_PI_2, t0));
    let b = rim_round_over(t0, t0 + 1.0);
    let course = BlendCourse::of(b.definition(), b.data());
    assert_eq!(course.spans(t0 - 0.3, t0), vec![t0 - 0.3, t0]);
    let before = FRAC_PI_2 - 1e-9;
    assert_eq!(course.spans(before, before + 0.3), vec![before, before + 0.3]);
    // The general case: the quarter inside a stretch, and beside its end by more than the linear resolution, is the
    // end of a span.
    assert_eq!(course.spans(t0 - 0.3, t0 + 0.3), vec![t0 - 0.3, FRAC_PI_2, t0 + 0.3]);
    let apart = FRAC_PI_2 + 2.0 * LINEAR_RESOLUTION / 5.0;
    assert_eq!(course.spans(t0 - 0.3, apart), vec![t0 - 0.3, FRAC_PI_2, apart]);
    // A stretch shorter than the resolution keeps its two ends.
    assert_eq!(course.spans(before, t0), vec![before, t0]);
}

#[test]
fn the_fit_before_an_edge_that_starts_beside_a_quarter_of_its_circle_is_that_of_one_that_starts_on_it() {
    // The chunk before the start of the round ends at the start, 10⁻⁹ after the quarter turn. A knot at the quarter
    // would leave a span of that width at the join, across which a C2 interpolation has no second derivative, and
    // the fit would pile up its knots there. The round that starts on the quarter is the general case: no end of a
    // span lies before its start.
    let on = rim_round_over(FRAC_PI_2, FRAC_PI_2 + 1.0).extended(FRAC_PI_2 - 0.2, FRAC_PI_2 + 1.0);
    let t0 = FRAC_PI_2 + 1e-9;
    let beside = rim_round_over(t0, t0 + 1.0).extended(t0 - 0.2, t0 + 1.0);
    let (general, special) = (
        on.knots(FRAC_PI_2 - 0.2, FRAC_PI_2).len(),
        beside.knots(t0 - 0.2, t0).len(),
    );
    assert_eq!(special, general, "the knots before the start");
    for k in 0..=8 {
        let u = t0 - 0.2 * f64::from(k) / 8.0;
        let exact = beside.exact(u, 0.3).expect("a cross section before the start");
        assert!(
            beside.eval(u, 0.3).dist(exact) < 2.0 * pm_numerics::FIT_ACCURACY,
            "at {u}"
        );
    }
}

/// The round of radius 2 of that edge over [t0, t1], with the continuation.
fn round_over(t0: f64, t1: f64, continuation: &Arc<StraightContinuation>) -> BlendSurface {
    let (front, top, edge, _) = box_edge_as_data((-100.0, 100.0));
    BlendSurface::new_continued(
        BlendSupport::Surface(front.clone(), NormalSide::Negative),
        BlendSupport::Surface(top.clone(), NormalSide::Negative),
        circular(Law::Constant(2.0)),
        edge.clone(),
        (t0, t1),
        BlendStart::Edge(seeds(&front, &top, &edge, t0)),
        Some(continuation.clone()),
    )
    .expect("a cross section everywhere")
}

#[test]
fn a_course_asked_within_the_resolution_before_its_data_continues_nothing_and_has_no_sliver() {
    // The range of the blend starts half a parameter resolution before the data of its edge: that end is the end
    // of the data. No piece of the continuation is asked for it, and no span of the course is a sliver.
    let (.., continuation) = box_edge_as_data((-100.0, 100.0));
    let t0 = -0.5 * parameter_resolution_at(0.0);
    let b = round_over(t0, 10.0, &continuation);
    let course = BlendCourse::of(b.definition(), b.data());
    let spans = course.spans(t0, 10.0);
    assert_eq!(spans[0], t0);
    assert!(spans.windows(2).all(|w| !is_sliver(w[0], w[1])), "{spans:?}");
    assert_eq!(course.domain(t0, 10.0), b.edge().domain(t0, 10.0));
    assert_eq!(continuation.asked(0), 0, "a piece before the data");
    // Within the data the course is the edge.
    assert_eq!(course.eval(t0), b.edge().eval(t0));
}

#[test]
fn a_surface_hands_on_the_continuation_of_its_edge() {
    // The continuation its creator gave is the one another surface along the same edge is built with; a surface built
    // without one has none.
    let (front, top, edge, continuation) = box_edge_as_data((-30.0, 40.0));
    let held = round_over(0.0, 10.0, &continuation)
        .continuation()
        .expect("the surface was built with a continuation");
    assert!(std::ptr::addr_eq(Arc::as_ptr(&held), Arc::as_ptr(&continuation)));
    let without = BlendSurface::new(
        BlendSupport::Surface(front.clone(), NormalSide::Negative),
        BlendSupport::Surface(top.clone(), NormalSide::Negative),
        circular(Law::Constant(2.0)),
        edge.clone(),
        0.0,
        10.0,
        BlendStart::Edge(seeds(&front, &top, &edge, 0.0)),
    )
    .expect("a cross section everywhere");
    assert!(without.continuation().is_none());
}

#[test]
fn a_course_beyond_the_data_runs_along_the_pieces_and_ends_where_they_end() {
    // The general case: over [−5, 15] the course is the line, along the data and the pieces of the continuation,
    // which end at the chunk ends of the range [0, 10]; beyond the reach of the continuation it ends with its
    // reason.
    let (.., continuation) = box_edge_as_data((-30.0, 40.0));
    let b = round_over(0.0, 10.0, &continuation);
    let course = BlendCourse::of(b.definition(), b.data());
    let domain = course.domain(-5.0, 15.0);
    assert_eq!(
        (domain.range.map(|r| (r.lo(), r.hi())), domain.start, domain.end),
        (Some((-5.0, 15.0)), None, None)
    );
    for t in [-5.0, -0.5, 3.0, 10.5, 15.0] {
        let p = course.eval(t);
        assert!(p.dist(Vec3::new(t, 0.0, 10.0)) < 1e-12, "at {t}: {p:?}");
    }
    let spans = course.spans(-5.0, 15.0);
    assert!(
        spans.contains(&0.0) && spans.contains(&10.0),
        "the ends of the data are joints: {spans:?}"
    );
    assert!(
        spans.windows(2).all(|w| w[0] < w[1] && !is_sliver(w[0], w[1])),
        "{spans:?}"
    );
    assert!((course.length(-5.0, 15.0).expect("a line") - 20.0).abs() < 1e-12);
    let far = course.domain(0.0, 60.0);
    assert_eq!(far.end, Some(DomainLimit::Singular));
    assert!(far.range.is_some_and(|r| r.hi() <= 40.0 && r.hi() > 10.0), "{far:?}");
}

#[test]
#[should_panic(expected = "the course of an edge holds t = 60, ended with Singular")]
fn reading_a_course_beyond_where_it_ends_is_a_violated_precondition() {
    let (.., continuation) = box_edge_as_data((-30.0, 40.0));
    let b = round_over(0.0, 10.0, &continuation);
    BlendCourse::of(b.definition(), b.data()).eval(60.0);
}

#[test]
fn the_derivatives_of_a_course_are_those_of_the_curve_that_holds_the_parameter() {
    // Along the data the course is the edge, beyond them the pieces of the continuation; both run along the line
    // x = t at unit speed, so the first derivative is X and the second is zero on either side of the ends of the
    // data.
    let (.., continuation) = box_edge_as_data((-30.0, 40.0));
    let b = round_over(0.0, 10.0, &continuation);
    let course = BlendCourse::of(b.definition(), b.data());
    for t in [-5.0, 3.0, 15.0] {
        let d = course.derivatives(t, 2);
        assert!(d.at(0).dist(course.eval(t)) < 1e-12, "at {t}: {:?}", d.at(0));
        assert!(d.at(1).dist(Vec3::X) < 1e-12, "at {t}: {:?}", d.at(1));
        assert!(d.at(2).length() < 1e-12, "at {t}: {:?}", d.at(2));
        assert_eq!(course.derivative(t), d.at(1), "at {t}");
    }
    // Within the data the course answers what the edge answers.
    assert_eq!(course.derivatives(3.0, 2), b.edge().derivatives(3.0, 2));
}

#[test]
fn a_course_has_the_period_of_its_edge() {
    let (.., continuation) = box_edge_as_data((-30.0, 40.0));
    let open = round_over(0.0, 10.0, &continuation);
    assert_eq!(BlendCourse::of(open.definition(), open.data()).period(), None);
    let closed = closed_rim();
    let period = BlendCourse::of(closed.definition(), closed.data()).period();
    assert_eq!(period, closed.edge().period());
    assert!(period.is_some_and(|p| (p - TAU).abs() < 1e-12), "{period:?}");
}

#[test]
fn the_arc_length_of_a_course_runs_over_its_parts_and_is_that_of_the_edge_within_the_data() {
    // The special case, a stretch within the data, is the arc length of the edge; the general case sums the
    // lengths of the parts and takes the speed from the curve that holds t. On the line at unit speed both give
    // s = t − t0, the speed 1 and no rate of the speed, also before t0.
    let (.., continuation) = box_edge_as_data((-30.0, 40.0));
    let b = round_over(0.0, 10.0, &continuation);
    let course = BlendCourse::of(b.definition(), b.data());
    let within = course.arc_length_from(2.0, 7.0, 2).expect("a line");
    assert_eq!(within, b.edge().arc_length_from(2.0, 7.0, 2).expect("a line"));
    for (t0, t) in [(2.0, 7.0), (0.0, 15.0), (0.0, -5.0), (-5.0, 12.0), (12.0, -3.0)] {
        let [s, speed, rate, _] = course.arc_length_from(t0, t, 2).expect("a line");
        assert!((s - (t - t0)).abs() < 1e-12, "from {t0} to {t}: {s}");
        assert!((speed - 1.0).abs() < 1e-12, "from {t0} to {t}: {speed}");
        assert!(rate.abs() < 1e-12, "from {t0} to {t}: {rate}");
    }
}
