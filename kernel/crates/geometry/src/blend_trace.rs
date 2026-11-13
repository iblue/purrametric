//! What the steps of a blend draw. Geometry has no tessellation, so a step shows a blend as lines: curves sampled at a
//! fixed number of points, which is enough to see them and depends on nothing but the curve.

use std::sync::Arc;

use pm_numerics::{TracedPoints, TracedPolyline, Vec3, cos, sin};
use pm_trace::{Tagged, TraceValue};

use crate::curve::Curve;
use crate::eval::CurveEval;

/// The chords of a drawn curve or circle: round to the eye at the size of a page, and cheap as it is computed only
/// for a recording.
pub const DRAWN_CHORDS: usize = 48;

/// The places along a blend at which a step draws its ball: enough to see it roll, few enough to see the supports
/// between them.
pub const DRAWN_STATIONS: usize = 8;

/// `count + 1` parameters from `a` to `b` at equal steps, both ends included, for a drawing.
///
/// # Preconditions
/// `count` ≥ 1.
///
/// # Cost
/// O(1) per station; no allocation.
pub fn drawn_stations(a: f64, b: f64, count: usize) -> impl Iterator<Item = f64> {
    (0..=count).map(move |i| a + (b - a) * i as f64 / count as f64)
}

/// A value with its role, as a line through `points`.
///
/// # Cost
/// One allocation for the value.
pub fn drawn_line(role: &'static str, points: Vec<Vec3>) -> Arc<dyn TraceValue> {
    Tagged::value(role, TracedPolyline::new(points))
}

/// A value with its role, as single points.
///
/// # Cost
/// One allocation for the value.
pub fn drawn_points(role: &'static str, points: Vec<Vec3>) -> Arc<dyn TraceValue> {
    Tagged::value(role, TracedPoints::new(points))
}

/// `curve` over [t0, t1] as a line through [`DRAWN_CHORDS`] chords, as far as it is defined there; no point where it
/// is defined nowhere in the range.
///
/// # Cost
/// The domain of `curve` over the range and [`DRAWN_CHORDS`] + 1 evaluations.
pub fn drawn_curve(role: &'static str, curve: &Curve, t0: f64, t1: f64) -> Arc<dyn TraceValue> {
    // Only where the curve is defined: a range that reaches beyond the data of an intersection (the window of a blend
    // beyond its edge) draws the part on the data; a drawing never evaluates beyond them.
    let points = match curve.domain(t0, t1).range {
        Some(r) => drawn_stations(r.lo(), r.hi(), DRAWN_CHORDS)
            .map(|t| curve.eval(t))
            .collect(),
        None => Vec::new(),
    };
    drawn_line(role, points)
}

/// The circle `centre` + cos v · x + sin v · y over [v0, v1] as a line through [`DRAWN_CHORDS`] chords.
///
/// # Cost
/// [`DRAWN_CHORDS`] + 1 sines and cosines.
pub fn drawn_arc(role: &'static str, centre: Vec3, x: Vec3, y: Vec3, v0: f64, v1: f64) -> Arc<dyn TraceValue> {
    let at = |v: f64| centre + x * cos(v) + y * sin(v);
    drawn_line(role, drawn_stations(v0, v1, DRAWN_CHORDS).map(at).collect())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::domain::DomainLimit;
    use crate::nurbs::NurbsCurve;

    #[test]
    fn a_curve_is_drawn_only_where_it_is_defined() {
        // A straight quintic over [0, 5], bounded where its data end, drawn over [−2, 7] (the window of a blend beyond
        // its edge): the part over its data, never a point beyond them, which would abort the drawing and so make the
        // result depend on the level of the trace. Against the drawing over the data themselves.
        let points: [Vec3; 6] = std::array::from_fn(|k| Vec3::new(k as f64, 0.0, 1.0));
        let curve = Curve::Nurbs(Arc::new(
            NurbsCurve::from_c2_quintics(&[0.0, 5.0], &[points], None)
                .expect("regular")
                .bounded([DomainLimit::EndOfData; 2]),
        ));
        let wide = drawn_curve("edge", &curve, -2.0, 7.0).describe();
        let data = drawn_curve("edge", &curve, 0.0, 5.0).describe();
        assert_eq!(wide, data);
        let beyond = drawn_curve("edge", &curve, 6.0, 7.0).describe();
        assert_eq!(beyond, drawn_line("edge", Vec::new()).describe());
    }

    #[test]
    fn the_stations_of_a_drawing_reach_from_end_to_end_at_equal_steps() {
        let stations: Vec<f64> = drawn_stations(1.0, 3.0, 4).collect();
        assert_eq!(stations, vec![1.0, 1.5, 2.0, 2.5, 3.0]);
        // One step: the two ends.
        assert_eq!(drawn_stations(-1.0, 1.0, 1).collect::<Vec<_>>(), vec![-1.0, 1.0]);
    }

    #[test]
    fn a_line_and_points_carry_their_role_and_points() {
        let points = vec![Vec3::ZERO, Vec3::X, Vec3::Y];
        let line = drawn_line("path", points.clone());
        let dots = drawn_points("path", points.clone());
        assert_eq!(
            line.describe(),
            Tagged::value("path", TracedPolyline::new(points.clone())).describe()
        );
        assert_eq!(
            dots.describe(),
            Tagged::value("path", TracedPoints::new(points)).describe()
        );
        assert_ne!(line.describe(), dots.describe());
    }

    #[test]
    fn an_arc_is_the_line_through_its_circle_at_the_stations() {
        // A quarter of the unit circle about (1, 0, 0) in the xy plane, against the line through its points.
        let centre = Vec3::new(1.0, 0.0, 0.0);
        let arc = drawn_arc("ball", centre, Vec3::X, Vec3::Y, 0.0, std::f64::consts::FRAC_PI_2);
        let points = drawn_stations(0.0, std::f64::consts::FRAC_PI_2, DRAWN_CHORDS)
            .map(|v| centre + Vec3::X * cos(v) + Vec3::Y * sin(v))
            .collect();
        assert_eq!(arc.describe(), drawn_line("ball", points).describe());
    }
}
