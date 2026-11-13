//! What the steps of a blend draw. Geometry has no tessellation, so a step shows a blend as lines: curves sampled at a
//! fixed number of points, which is enough to see them and depends on nothing but the curve.

use std::sync::Arc;

use pm_numerics::{TracedPolyline, part_bounds};
use pm_trace::{Tagged, TraceValue};

use crate::curve::Curve;
use crate::eval::CurveEval;

/// The chords of a drawn curve or circle: round to the eye at the size of a page, and cheap as it is computed only
/// for a recording.
pub const DRAWN_CHORDS: usize = 48;

/// The places along a blend at which a step draws its ball: enough to see it roll, few enough to see the supports
/// between them.
pub const DRAWN_STATIONS: usize = 8;

/// `curve` over [t0, t1] as a line through [`DRAWN_CHORDS`] chords, as far as it is defined there; no point where it
/// is defined nowhere in the range.
///
/// # Cost
/// The domain of `curve` over the range and [`DRAWN_CHORDS`] + 1 evaluations.
pub fn drawn_curve(role: &'static str, curve: &Curve, t0: f64, t1: f64) -> Arc<dyn TraceValue> {
    // Only where the curve is defined: a range that reaches beyond the data of an intersection (the window of a blend
    // beyond its edge) draws the part on the data; a drawing never evaluates beyond them.
    let points = match curve.domain(t0, t1).range {
        Some(r) => part_bounds(r.lo(), r.hi(), DRAWN_CHORDS)
            .map(|t| curve.eval(t))
            .collect(),
        None => Vec::new(),
    };
    Tagged::value(role, TracedPolyline::new(points))
}

#[cfg(test)]
mod tests {
    use pm_numerics::Vec3;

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
        assert_eq!(
            beyond,
            Tagged::value("edge", TracedPolyline::new(Vec::new())).describe()
        );
    }
}
