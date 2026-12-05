//! Sampling a curve into a polyline: the parameters of points so dense that every chord deviates from the curve by at
//! most a given distance, and optionally the tangents of neighbouring points by at most a given angle.
//!
//! One algorithm for curves in space, in the parameter plane, in the parameter plane mapped onto a surface, and in the
//! parameter plane with its deviations measured on its surface: tessellations sample the edges of faces, sketches the
//! polylines of their entities, the display the boundaries of regions, the trace the curves of lanes, a flattening the
//! regions of its patches.

use pm_geometry::{Curve, CurveEval, PCurve, PCurveEval, Surface, SurfaceEval, SymmetricForm2};
use std::cmp::Ordering;

use pm_numerics::{Vec3, compare_exact, is_finite_range, same_parameter};

/// Where inside a piece of the curve its deviation from the chord is measured, as fractions of the piece: the middle
/// and the quarters. The middle alone misses a piece that crosses its chord there (an S), the quarters catch it; more
/// places cost evaluations for deviations that the spans of the curve already exclude (a span has at most one
/// extremum of each kind).
const PROBES: [f64; 3] = [0.25, 0.5, 0.75];

/// What sampling needs of a curve: points, first derivatives and spans, in the space its chords are drawn in, and the
/// factor by which a deviation from a chord counts at a place.
trait Sampled {
    fn point(&self, t: f64) -> Vec3;
    fn derivative(&self, t: f64) -> Vec3;
    fn spans(&self, t0: f64, t1: f64) -> Vec<f64>;

    /// The factor by which a deviation from a chord at `t` counts: 1 where the curve is measured where its chords
    /// lie.
    fn stretch(&self, _t: f64) -> f64 {
        1.0
    }
}

impl Sampled for Curve {
    fn point(&self, t: f64) -> Vec3 {
        self.eval(t)
    }

    fn derivative(&self, t: f64) -> Vec3 {
        CurveEval::derivative(self, t)
    }

    fn spans(&self, t0: f64, t1: f64) -> Vec<f64> {
        CurveEval::spans(self, t0, t1)
    }
}

/// A curve in the parameter plane, measured in that plane (lifted to z = 0).
impl Sampled for PCurve {
    fn point(&self, t: f64) -> Vec3 {
        let p = self.eval(t);
        p.with_z(0.0)
    }

    fn derivative(&self, t: f64) -> Vec3 {
        let d = PCurveEval::derivative(self, t);
        d.with_z(0.0)
    }

    fn spans(&self, t0: f64, t1: f64) -> Vec<f64> {
        PCurveEval::spans(self, t0, t1)
    }
}

/// A curve in the parameter plane mapped onto its surface, measured in space: surface(pcurve(t)).
struct OnSurface<'a> {
    surface: &'a Surface,
    pcurve: &'a PCurve,
}

impl Sampled for OnSurface<'_> {
    fn point(&self, t: f64) -> Vec3 {
        self.pcurve.eval_on(self.surface, t)
    }

    /// By the chain rule: S_u · u′ + S_v · v′.
    fn derivative(&self, t: f64) -> Vec3 {
        let uv = self.pcurve.eval(t);
        let d = PCurveEval::derivative(self.pcurve, t);
        let s = self.surface.derivatives(uv.x, uv.y, 1);
        s.at(1, 0) * d.x + s.at(0, 1) * d.y
    }

    /// The spans of the curve in the plane. The surface bends within them too; the probes of every piece measure that
    /// bending, so the spans only need to split the curve where it has extrema.
    fn spans(&self, t0: f64, t1: f64) -> Vec<f64> {
        PCurveEval::spans(self.pcurve, t0, t1)
    }
}

/// A curve in the parameter plane, its chords drawn there and their deviations measured on its surface: a deviation δ
/// in the plane at a place moves the point of the surface by at most σ δ, σ the largest stretch of the surface there
/// (the larger singular value of (S_u, S_v)), to first order in δ.
struct InPlaneOnSurface<'a> {
    surface: &'a Surface,
    pcurve: &'a PCurve,
}

impl Sampled for InPlaneOnSurface<'_> {
    fn point(&self, t: f64) -> Vec3 {
        Sampled::point(self.pcurve, t)
    }

    fn derivative(&self, t: f64) -> Vec3 {
        Sampled::derivative(self.pcurve, t)
    }

    fn spans(&self, t0: f64, t1: f64) -> Vec<f64> {
        PCurveEval::spans(self.pcurve, t0, t1)
    }

    /// The larger singular value of (S_u, S_v) at the point: the larger stretch of the first fundamental form.
    fn stretch(&self, t: f64) -> f64 {
        let uv = self.pcurve.eval(t);
        let s = self.surface.derivatives(uv.x, uv.y, 1);
        SymmetricForm2::gram(s.at(1, 0), s.at(0, 1))
            .stretches(&SymmetricForm2::IDENTITY)
            .0
    }
}

/// True if the piece over [x, y] needs no further point: every probe lies within `chord` of the chord, its deviation
/// counted by the stretch there ([`Sampled::stretch`]), and the tangents at the ends lie within `angle`.
///
/// The deviations and the angle are compared with their targets exactly: the targets are the decision of the caller
/// (how fine a polyline it wants), not a tolerance of the model, so a value at the target has met it, and one beyond
/// it by a rounding is halved once more at no cost to the result.
fn is_fine<C: Sampled>(c: &C, x: f64, y: f64, chord: f64, angle: Option<f64>) -> bool {
    let (px, py) = (c.point(x), c.point(y));
    if PROBES.iter().any(|&s| {
        let t = x + (y - x) * s;
        compare_exact(
            c.point(t).dist_to_segment(px, py) * c.stretch(t),
            chord,
            "a deviation from the chord against the target of the sampling, which is the decision",
        ) == Ordering::Greater
    }) {
        return false;
    }
    angle.is_none_or(|limit| {
        compare_exact(
            c.derivative(x).angle(c.derivative(y)),
            limit,
            "an angle between tangents against the target of the sampling, which is the decision",
        ) != Ordering::Greater
    })
}

/// The points of a curve at the boundaries of its spans and at the probes of each span, with the tangents at the
/// boundaries, for telling whether a piece over several whole spans is fine.
///
/// Invariant: `points` and, if taken, `tangents` hold one entry per boundary, `probes` one per span, each point with
/// its stretch ([`Sampled::stretch`]). Established by [`SpanWalk::new`].
struct SpanWalk {
    points: Vec<(Vec3, f64)>,
    probes: Vec<[(Vec3, f64); PROBES.len()]>,
    tangents: Vec<Vec3>,
}

impl SpanWalk {
    /// The points of `c` at the boundaries `spans` and at the probes of each span, with their stretches; the tangents
    /// at the boundaries if `tangents`.
    ///
    /// # Cost
    /// One evaluation and one stretch per boundary and three per span, one derivative per boundary with `tangents`.
    fn new<C: Sampled>(c: &C, spans: &[f64], tangents: bool) -> SpanWalk {
        let at = |t: f64| (c.point(t), c.stretch(t));
        SpanWalk {
            points: spans.iter().map(|&t| at(t)).collect(),
            probes: spans
                .windows(2)
                .map(|w| PROBES.map(|s| at(w[0] + (w[1] - w[0]) * s)))
                .collect(),
            tangents: if tangents {
                spans.iter().map(|&t| c.derivative(t)).collect()
            } else {
                Vec::new()
            },
        }
    }

    /// The last boundary j ≤ `last` of the longest run of whole spans from boundary i that is fine as one piece
    /// ([`SpanWalk::is_fine`]), found by doubling its length while it is fine and then bisecting; empty if the span from
    /// i alone is not fine.
    ///
    /// # Preconditions
    /// i < `last`, the last boundary.
    ///
    /// # Cost
    /// O(m · log m) distances for a run of m spans, no evaluation.
    fn longest_run(&self, i: usize, last: usize, chord: f64, angle: Option<f64>) -> Option<usize> {
        let fine = |j: usize| self.is_fine(i, j, chord, angle);
        if !fine(i + 1) {
            return None;
        }
        let (mut good, mut step) = (i + 1, 1);
        while good + step <= last && fine(good + step) {
            good += step;
            step *= 2;
        }
        let mut bad = (good + step).min(last + 1);
        while bad - good > 1 {
            let middle = good + (bad - good) / 2;
            if fine(middle) {
                good = middle;
            } else {
                bad = middle;
            }
        }
        Some(good)
    }

    /// True if the spans from boundary i to boundary j are fine as one piece: the inner boundaries and every probe of
    /// every span lie within `chord` of the chord from boundary i to boundary j, counted by their stretches, and with
    /// `angle` the tangent at every later boundary lies within `angle` of the one at i. For one span (j = i + 1) the
    /// test of [`is_fine`] on it.
    ///
    /// # Preconditions
    /// i < j ≤ the last boundary; the tangents were taken if `angle` is given.
    ///
    /// # Cost
    /// O(j − i) distances and angles, no evaluation.
    fn is_fine(&self, i: usize, j: usize, chord: f64, angle: Option<f64>) -> bool {
        let (px, py) = (self.points[i].0, self.points[j].0);
        let near = |(p, stretch): (Vec3, f64)| {
            compare_exact(
                p.dist_to_segment(px, py) * stretch,
                chord,
                "a deviation from the chord against the target of the sampling, which is the decision",
            ) != Ordering::Greater
        };
        (i..j).all(|k| self.probes[k].iter().all(|&p| near(p)) && (k == i || near(self.points[k])))
            && angle.is_none_or(|limit| {
                (i + 1..=j).all(|k| {
                    compare_exact(
                        self.tangents[i].angle(self.tangents[k]),
                        limit,
                        "an angle between tangents against the target of the sampling, which is the decision",
                    ) != Ordering::Greater
                })
            })
    }
}

/// See [`crate::GeometricAlgorithmsCurve::sample`] and [`crate::GeometricAlgorithmsCurve::sample_runs`]: with `runs`,
/// from each boundary of the spans on the longest run of whole spans that is fine together ([`SpanWalk::is_fine`]) is
/// one piece, found by doubling and bisecting its length; without, a span that is fine is one piece. A span that is not
/// fine on its own is halved until every piece is fine or can no longer be halved within the parameter resolution.
/// The pieces are visited from left to right, so the parameters come out ascending without sorting.
///
/// # Cost
/// With `runs` the points at the boundaries and the probes of all spans, with `angle` the tangents at the boundaries,
/// and per run of m spans O(m · log m) distances; O(points · (probes + 2)) evaluations for the halving. Allocations for
/// the result, the stack of pieces and the points of the spans.
fn sample<C: Sampled>(c: &C, t0: f64, t1: f64, chord: f64, angle: Option<f64>, runs: bool) -> Vec<f64> {
    assert!(
        is_finite_range(t0, t1),
        "a curve is sampled over a finite range t0 <= t1, got [{t0}, {t1}]"
    );
    assert!(
        compare_exact(
            chord,
            0.0,
            "a target of the sampling, whose sign is a precondition checked as given"
        ) == Ordering::Greater,
        "the deviation of a chord is positive, got {chord}"
    );
    assert!(
        angle.is_none_or(|a| {
            compare_exact(
                a,
                0.0,
                "a target of the sampling, whose sign is a precondition checked as given",
            ) == Ordering::Greater
        }),
        "the angle between tangents is positive, got {angle:?}"
    );
    let spans = c.spans(t0, t1);
    let mut out = vec![t0];
    let mut stack: Vec<(f64, f64)> = Vec::new();
    let walk = runs.then(|| SpanWalk::new(c, &spans, angle.is_some()));
    let last = spans.len() - 1;
    let mut i = 0;
    while i < last {
        if let Some(j) = walk.as_ref().and_then(|w| w.longest_run(i, last, chord, angle)) {
            out.push(spans[j]);
            i = j;
            continue;
        }
        stack.push((spans[i], spans[i + 1]));
        while let Some((x, y)) = stack.pop() {
            let m = x + (y - x) * 0.5;
            if same_parameter(x, m) || same_parameter(m, y) || is_fine(c, x, y, chord, angle) {
                out.push(y);
            } else {
                stack.push((m, y));
                stack.push((x, m));
            }
        }
        i += 1;
    }
    out
}

/// See [`crate::GeometricAlgorithmsCurve::sample`].
pub(crate) fn sample_curve(c: &Curve, t0: f64, t1: f64, chord: f64, angle: Option<f64>) -> Vec<f64> {
    sample(c, t0, t1, chord, angle, false)
}

/// See [`crate::GeometricAlgorithmsCurve::sample_runs`].
pub(crate) fn sample_curve_runs(c: &Curve, t0: f64, t1: f64, chord: f64, angle: Option<f64>) -> Vec<f64> {
    sample(c, t0, t1, chord, angle, true)
}

/// See [`crate::GeometricAlgorithmsPCurve::sample`].
pub(crate) fn sample_pcurve(c: &PCurve, t0: f64, t1: f64, chord: f64, angle: Option<f64>) -> Vec<f64> {
    sample(c, t0, t1, chord, angle, false)
}

/// See [`crate::GeometricAlgorithmsPCurve::sample_measured_on`].
pub(crate) fn sample_measured_on(
    c: &PCurve,
    surface: &Surface,
    t0: f64,
    t1: f64,
    chord: f64,
    angle: Option<f64>,
) -> Vec<f64> {
    sample(&InPlaneOnSurface { surface, pcurve: c }, t0, t1, chord, angle, false)
}

/// See [`crate::GeometricAlgorithmsPCurve::sample_on`].
pub(crate) fn sample_on_surface(
    c: &PCurve,
    surface: &Surface,
    t0: f64,
    t1: f64,
    chord: f64,
    angle: Option<f64>,
) -> Vec<f64> {
    sample(&OnSurface { surface, pcurve: c }, t0, t1, chord, angle, false)
}

#[cfg(test)]
mod tests {
    use std::f64::consts::TAU;

    use pm_geometry::{Circle, Circle2, Ellipse, Frame, Frame2, Line};
    use pm_numerics::Vec2;

    use super::*;

    fn frame() -> Frame {
        Frame::new(Vec3::new(1.0, 2.0, 3.0), Vec3::new(0.3, -0.2, 1.0), Vec3::X).expect("not parallel")
    }

    /// The largest deviation of the polyline from the curve, measured densely between the points.
    fn worst(c: &Curve, ts: &[f64]) -> f64 {
        let mut d: f64 = 0.0;
        for w in ts.windows(2) {
            for k in 1..16 {
                let t = w[0] + (w[1] - w[0]) * k as f64 / 16.0;
                d = d.max(c.eval(t).dist_to_segment(c.eval(w[0]), c.eval(w[1])));
            }
        }
        d
    }

    #[test]
    fn a_line_is_one_segment() {
        let line = Curve::Line(Line::new(Vec3::ZERO, Vec3::X));
        assert_eq!(sample_curve(&line, 0.0, 5.0, 1e-3, Some(0.1)), vec![0.0, 5.0]);
        assert_eq!(sample_curve(&line, 2.0, 2.0, 1e-3, None), vec![2.0]);
    }

    /// A cubic NURBS through `points` on uniform clamped knots over [0, points − 3]: one span per control point beyond
    /// the fourth.
    fn cubic_through(points: Vec<Vec3>) -> Curve {
        let last = (points.len() - 3) as f64;
        let mut knots = vec![0.0; 4];
        knots.extend((1..points.len() - 3).map(|k| k as f64));
        knots.extend([last; 4]);
        let knots = pm_geometry::KnotVector::new(3, knots, false).expect("uniform clamped knots");
        Curve::Nurbs(std::sync::Arc::new(
            pm_geometry::Nurbs::new(std::sync::Arc::new(knots), points, Vec::new()).expect("a cubic"),
        ))
    }

    #[test]
    fn whole_spans_that_are_fine_together_are_one_piece() {
        // A straight cubic of 37 spans is one chord; an arc of radius 100 over a quarter turn in 37 spans keeps a
        // point only where the chord or the angle asks for one, fewer than one per span, and meets both targets as a
        // polyline with a point per span does.
        let line = cubic_through((0..40).map(|k| Vec3::new(f64::from(k), 0.0, 0.0)).collect());
        assert_eq!(sample_curve_runs(&line, 0.0, 37.0, 1e-3, Some(0.1)), vec![0.0, 37.0]);
        // The general way keeps a point at every boundary of a span.
        assert_eq!(
            sample_curve(&line, 0.0, 37.0, 1e-3, Some(0.1)),
            CurveEval::spans(&line, 0.0, 37.0)
        );
        let arc = cubic_through(
            (0..40)
                .map(|k| {
                    let (s, c) = pm_numerics::sin_cos(f64::from(k) / 39.0 * TAU / 4.0);
                    Vec3::new(100.0 * c, 100.0 * s, 0.0)
                })
                .collect(),
        );
        let spans = CurveEval::spans(&arc, 0.0, 37.0).len();
        for (chord, angle) in [(1.0, 0.3), (0.1, 0.3), (10.0, 0.1)] {
            let ts = sample_curve_runs(&arc, 0.0, 37.0, chord, Some(angle));
            assert!(ts.len() < spans, "{} points for {spans} spans", ts.len());
            assert!(worst(&arc, &ts) <= chord, "the chord {chord}");
            for w in ts.windows(2) {
                let turn = CurveEval::derivative(&arc, w[0]).angle(CurveEval::derivative(&arc, w[1]));
                assert!(turn <= angle, "{turn} over [{}, {}]", w[0], w[1]);
            }
        }
        // Where every span asks for points of its own, the run of a span is the span: a point at each boundary.
        let fine = sample_curve_runs(&arc, 0.0, 37.0, 1e-9, None);
        assert_eq!(fine, sample_curve(&arc, 0.0, 37.0, 1e-9, None));
    }

    #[test]
    fn a_circle_meets_the_chord_and_the_angle() {
        let r = 10.0;
        let circle = Curve::Circle(Circle::new(frame(), r));
        let chord = 1e-3;
        let ts = sample_curve(&circle, 0.0, TAU, chord, None);
        assert!(worst(&circle, &ts) <= chord);
        assert!(ts.windows(2).all(|w| w[0] < w[1]));
        // The exact number for a circle: the largest step whose sagitta r (1 − cos(h / 2)) stays within the chord,
        // halved from quarters. Not more than twice the minimum.
        let step = 2.0 * pm_numerics::acos(1.0 - chord / r);
        assert!((ts.len() as f64) < 2.0 * TAU / step + 2.0);
        let coarse = sample_curve(&circle, 0.0, TAU, 1.0, Some(0.1));
        assert!(coarse.windows(2).all(|w| w[1] - w[0] <= 0.1 + 1e-12));
    }

    #[test]
    fn an_ellipse_and_a_curve_in_the_plane() {
        let ellipse = Curve::Ellipse(Ellipse::new(frame(), 5.0, 1.0));
        let ts = sample_curve(&ellipse, 0.5, 4.0, 1e-4, None);
        assert_eq!(ts[0], 0.5);
        assert_eq!(*ts.last().expect("an end"), 4.0);
        assert!(worst(&ellipse, &ts) <= 1e-4);
        let p = PCurve::Circle2(Circle2::new(
            Frame2::new(Vec2::new(1.0, 1.0), Vec2::new(1.0, 0.0), Vec2::new(0.0, 1.0)),
            2.0,
        ));
        let ts = sample_pcurve(&p, 0.0, TAU, 1e-3, None);
        for w in ts.windows(2) {
            let mid = p.eval((w[0] + w[1]) / 2.0);
            let chord = (p.eval(w[0]) + p.eval(w[1])) * 0.5;
            assert!((mid - chord).length() <= 1e-3);
        }
    }

    #[test]
    fn a_curve_on_a_plane_samples_as_in_the_parameter_plane() {
        // The map of a plane is an isometry, so measuring in space gives the same points as measuring in the plane.
        let plane = Surface::Plane(pm_geometry::Plane::new(frame()));
        let p = PCurve::Ellipse2(pm_geometry::Ellipse2::new(
            Frame2::new(Vec2::new(1.0, -2.0), Vec2::new(0.6, 0.8), Vec2::new(-0.8, 0.6)),
            4.0,
            1.0,
        ));
        let in_space = sample_on_surface(&p, &plane, 0.0, TAU, 1e-3, Some(0.2));
        let in_plane = sample_pcurve(&p, 0.0, TAU, 1e-3, Some(0.2));
        assert_eq!(in_space, in_plane);
    }

    #[test]
    fn a_line_around_a_cylinder_meets_the_chord_in_space() {
        let r = 10.0;
        let cylinder = Surface::Cylinder(pm_geometry::Cylinder::new(frame(), r));
        let around = PCurve::Line2(pm_geometry::Line2::new(Vec2::new(0.0, 2.0), Vec2::new(1.0, 0.0)));
        let chord = 1e-3;
        let ts = sample_on_surface(&around, &cylinder, 0.0, TAU, chord, None);
        // The same circle in space as a curve: the same parameter, so the same bound must hold for its polyline.
        let circle = Curve::Circle(Circle::new(
            Frame::new(frame().global(Vec3::new(0.0, 0.0, 2.0)), frame().z(), frame().x()).expect("not parallel"),
            r,
        ));
        assert!(ts.iter().all(|&t| {
            let uv = around.eval(t);
            cylinder.eval(uv.x, uv.y).dist(circle.eval(t)) < 1e-12
        }));
        assert!(worst(&circle, &ts) <= chord);
        assert!(ts.len() > 2);
    }

    #[test]
    fn a_polyline_of_the_parameter_plane_measured_on_its_surface_lies_within_the_chord_there() {
        // A circle of the parameter plane on a sphere of radius 10: each chord in the plane, mapped onto the sphere,
        // lies within the chord of the curve's image, measured densely in space; the same chord in the plane alone
        // leaves it farther, by up to ten times, less what the halving of the pieces gives in addition.
        let sphere = Surface::Sphere(pm_geometry::Sphere::new(frame(), 10.0));
        let circle = PCurve::Circle2(Circle2::new(Frame2::new(Vec2::new(1.0, 0.2), Vec2::X, Vec2::Y), 0.5));
        let chord = 1e-4;
        let on_surface = |ts: &[f64]| -> f64 {
            let mut d: f64 = 0.0;
            for w in ts.windows(2) {
                let (a, b) = (circle.eval(w[0]), circle.eval(w[1]));
                for k in 1..16 {
                    let t = w[0] + (w[1] - w[0]) * k as f64 / 16.0;
                    let p = circle.eval(t);
                    // The foot of the point of the curve on the chord in the plane, and both on the sphere.
                    let s = ((p - a).dot(b - a) / (b - a).dot(b - a)).clamp(0.0, 1.0);
                    let q = a + (b - a) * s;
                    d = d.max(sphere.eval(p.x, p.y).dist(sphere.eval(q.x, q.y)));
                }
            }
            d
        };
        let measured = sample_measured_on(&circle, &sphere, 0.0, TAU, chord, None);
        assert!(on_surface(&measured) <= chord * 1.01, "{}", on_surface(&measured));
        let plain = sample_pcurve(&circle, 0.0, TAU, chord, None);
        assert!(on_surface(&plain) > chord, "{}", on_surface(&plain));
        // A line of the plane is one chord, however the sphere bends along it.
        let meridian = PCurve::Line2(pm_geometry::Line2::new(Vec2::new(1.0, -1.0), Vec2::Y));
        assert_eq!(
            sample_measured_on(&meridian, &sphere, 0.0, 2.0, chord, None),
            vec![0.0, 2.0]
        );
    }

    #[test]
    #[should_panic(expected = "deviation of a chord is positive")]
    fn a_zero_chord_is_a_bug() {
        let line = Curve::Line(Line::new(Vec3::ZERO, Vec3::X));
        sample_curve(&line, 0.0, 1.0, 0.0, None);
    }
}
