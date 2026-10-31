//! What the steps of a blend draw. Geometry has no tessellation, so a step shows a blend as lines: curves sampled at a
//! fixed number of points, which is enough to see them and depends on nothing but the curve.

use std::sync::Arc;

use pm_numerics::{TracedPoints, TracedPolyline, Vec3, cos, sin};
use pm_trace::{Tagged, TraceValue};

use crate::curve::Curve;
use crate::eval::CurveEval;

/// The chords of a drawn curve or circle: round to the eye at the size of a page, and cheap as it is computed only
/// for a recording.
pub(crate) const DRAWN_CHORDS: usize = 48;

/// The places along a blend at which a step draws its ball: enough to see it roll, few enough to see the supports
/// between them.
pub(crate) const DRAWN_STATIONS: usize = 8;

/// `count + 1` parameters from `a` to `b`, both ends included.
pub(crate) fn stations(a: f64, b: f64, count: usize) -> impl Iterator<Item = f64> {
    (0..=count).map(move |i| a + (b - a) * i as f64 / count as f64)
}

/// A value with its role, as a line through `points`.
pub(crate) fn line(role: &'static str, points: Vec<Vec3>) -> Arc<dyn TraceValue> {
    Tagged::value(role, TracedPolyline::new(points))
}

/// A value with its role, as single points.
pub(crate) fn points(role: &'static str, points: Vec<Vec3>) -> Arc<dyn TraceValue> {
    Tagged::value(role, TracedPoints::new(points))
}

/// `curve` over [t0, t1] as a line.
pub(crate) fn curve_line(role: &'static str, curve: &Curve, t0: f64, t1: f64) -> Arc<dyn TraceValue> {
    line(role, stations(t0, t1, DRAWN_CHORDS).map(|t| curve.eval(t)).collect())
}

/// The circle `centre` + cos v · x + sin v · y over [v0, v1] as a line.
pub(crate) fn arc_line(role: &'static str, centre: Vec3, x: Vec3, y: Vec3, v0: f64, v1: f64) -> Arc<dyn TraceValue> {
    let at = |v: f64| centre + x * cos(v) + y * sin(v);
    line(role, stations(v0, v1, DRAWN_CHORDS).map(at).collect())
}
