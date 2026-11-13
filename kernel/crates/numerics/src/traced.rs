//! The values of trace events that numerics records: points, polylines and vectors.

use pm_trace::{TraceCanvas, TraceValue};

use crate::math::{cos, sin};
use crate::parts::part_bounds;
use crate::vector::Vec3;

/// Points as the value of a trace event, drawn as points, e.g. the iterates of a solver.
#[derive(Clone, Debug, Default)]
pub struct TracedPoints {
    /// The drawn points.
    pub points: Vec<Vec3>,
}

impl TracedPoints {
    /// The value for these points.
    pub fn new(points: Vec<Vec3>) -> TracedPoints {
        TracedPoints { points }
    }
}

impl TraceValue for TracedPoints {
    fn describe(&self) -> String {
        format!("{} points", self.points.len())
    }

    fn render(&self, canvas: &mut TraceCanvas) {
        let xyz = Vec3::flatten(self.points.iter().copied());
        canvas.points(&xyz);
    }
}

/// A polyline as the value of a trace event, drawn as its segments and its points, e.g. the samples of an edge, so
/// that both the chords and where they end are seen.
#[derive(Clone, Debug, Default)]
pub struct TracedPolyline {
    /// The points of the polyline, in order.
    pub points: Vec<Vec3>,
}

impl TracedPolyline {
    /// The value for the polyline through these points.
    pub fn new(points: Vec<Vec3>) -> TracedPolyline {
        TracedPolyline { points }
    }

    /// The value for the arc `centre` + cos v · x + sin v · y over [v0, v1] as the polyline through its points at the
    /// `chords` + 1 stations of the division of [v0, v1] into equal parts ([`part_bounds`]), both ends exact: a circle
    /// where x and y are perpendicular and of the same length, an ellipse otherwise.
    ///
    /// # Preconditions
    /// `chords` ≥ 1.
    ///
    /// # Cost
    /// `chords` + 1 sines and cosines; one allocation for the points.
    pub fn arc(centre: Vec3, x: Vec3, y: Vec3, (v0, v1): (f64, f64), chords: usize) -> TracedPolyline {
        TracedPolyline::new(
            part_bounds(v0, v1, chords)
                .map(|v| centre + x * cos(v) + y * sin(v))
                .collect(),
        )
    }
}

impl TraceValue for TracedPolyline {
    fn describe(&self) -> String {
        format!("a polyline of {} points", self.points.len())
    }

    fn render(&self, canvas: &mut TraceCanvas) {
        let xyz = Vec3::flatten(self.points.iter().copied());
        canvas.polyline(&xyz);
        canvas.points(&xyz);
    }
}

/// A vector as the value of a trace event, drawn as an arrow from the origin to it with its tip marked as a point.
///
/// The kernel uses [`Vec3`] for points and for vectors alike (a transform tells them apart by the method it is applied
/// with), so a [`Vec3`] alone does not say which it is; the arrow shows its direction and the marked tip where it
/// lies as a point.
#[derive(Clone, Copy, Debug)]
pub struct TracedVector {
    /// The drawn vector.
    pub vector: Vec3,
}

impl TracedVector {
    /// The value for this vector.
    pub fn new(vector: Vec3) -> TracedVector {
        TracedVector { vector }
    }
}

impl TraceValue for TracedVector {
    fn describe(&self) -> String {
        let Vec3 { x, y, z } = self.vector;
        format!("vector ({x}, {y}, {z})")
    }

    fn render(&self, canvas: &mut TraceCanvas) {
        let Vec3 { x, y, z } = self.vector;
        canvas.arrow(&[0.0, 0.0, 0.0, x, y, z]);
        canvas.points(&[x, y, z]);
    }
}

/// Separate segments, in space or in the coordinates of a plot.
/// Separate segments in space, each a pair of ends.
pub struct TracedSegments(pub Vec<[Vec3; 2]>);

impl TraceValue for TracedSegments {
    fn describe(&self) -> String {
        format!("{} segments", self.0.len())
    }

    fn render(&self, canvas: &mut TraceCanvas) {
        let mut xyz = Vec::with_capacity(self.0.len() * 6);
        for s in &self.0 {
            xyz.extend(<[f64; 3]>::from(s[0]));
            xyz.extend(<[f64; 3]>::from(s[1]));
        }
        canvas.segments(&xyz);
    }
}

#[cfg(test)]
mod tests {
    use std::f64::consts::FRAC_PI_2;

    use pm_trace::TraceShape;

    use super::*;

    #[test]
    fn an_arc_is_the_polyline_through_its_points_at_the_stations() {
        // A quarter of the circle of radius 2 about (1, 0, 0) in the xy plane in four chords, against its points.
        let centre = Vec3::new(1.0, 0.0, 0.0);
        let (x, y) = (Vec3::X * 2.0, Vec3::Y * 2.0);
        let arc = TracedPolyline::arc(centre, x, y, (0.0, FRAC_PI_2), 4);
        let points: Vec<Vec3> = part_bounds(0.0, FRAC_PI_2, 4)
            .map(|v| centre + x * cos(v) + y * sin(v))
            .collect();
        assert_eq!(arc.points, points);
        // The ends exact: the stations are the ends themselves.
        assert_eq!(arc.points[0], centre + x);
        assert_eq!(arc.points[4], centre + x * cos(FRAC_PI_2) + y * sin(FRAC_PI_2));
        // As geometry: every point at the radius from the centre, the first at the angle 0, the last at π/2.
        for p in &arc.points {
            assert!(((*p - centre).length() - 2.0).abs() < 1e-14, "{p:?}");
        }
        assert!((arc.points[0] - Vec3::new(3.0, 0.0, 0.0)).length() < 1e-14);
        assert!((arc.points[4] - Vec3::new(1.0, 2.0, 0.0)).length() < 1e-14);
        // One chord: the line between the ends.
        assert_eq!(TracedPolyline::arc(centre, x, y, (0.0, FRAC_PI_2), 1).points.len(), 2);
    }

    #[test]
    #[should_panic(expected = "a division into 0 parts")]
    fn an_arc_of_no_chords_is_a_violated_precondition() {
        let _ = TracedPolyline::arc(Vec3::ZERO, Vec3::X, Vec3::Y, (0.0, 1.0), 0);
    }

    #[test]
    fn a_polyline_draws_as_its_segments_and_its_points() {
        let value = TracedPolyline::new(vec![Vec3::new(1.0, 2.0, 3.0), Vec3::new(4.0, 5.0, 6.0)]);
        assert_eq!(value.describe(), "a polyline of 2 points");
        let mut canvas = TraceCanvas::new(0.01, 0.1);
        value.render(&mut canvas);
        let shapes = canvas.into_shapes();
        let xyz = vec![1.0, 2.0, 3.0, 4.0, 5.0, 6.0];
        assert_eq!(shapes.len(), 2);
        assert!(shapes[0].shape.same_as(&TraceShape::Polyline(xyz.clone())));
        assert!(shapes[1].shape.same_as(&TraceShape::Points(xyz)));
    }

    #[test]
    fn points_draw_as_points() {
        let value = TracedPoints::new(vec![Vec3::new(1.0, 2.0, 3.0), Vec3::new(4.0, 5.0, 6.0)]);
        assert_eq!(value.describe(), "2 points");
        let mut canvas = TraceCanvas::new(0.01, 0.1);
        value.render(&mut canvas);
        let shapes = canvas.into_shapes();
        assert!(
            shapes[0]
                .shape
                .same_as(&TraceShape::Points(vec![1.0, 2.0, 3.0, 4.0, 5.0, 6.0]))
        );
    }

    #[test]
    fn a_vector_draws_as_an_arrow_from_the_origin_with_its_tip_as_a_point() {
        let value = TracedVector::new(Vec3::new(0.0, 0.0, -1.0));
        assert_eq!(value.describe(), "vector (0, 0, -1)");
        let mut canvas = TraceCanvas::new(0.01, 0.1);
        value.render(&mut canvas);
        let shapes = canvas.into_shapes();
        assert_eq!(shapes.len(), 2);
        assert!(
            shapes[0]
                .shape
                .same_as(&TraceShape::Arrow([0.0, 0.0, 0.0, 0.0, 0.0, -1.0]))
        );
        assert!(shapes[1].shape.same_as(&TraceShape::Points(vec![0.0, 0.0, -1.0])));
    }
}
