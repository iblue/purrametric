//! The values of trace events that numerics records: points and vectors.

use pm_trace::{TraceCanvas, TraceValue};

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
        let xyz: Vec<f64> = self.points.iter().flat_map(|&p| <[f64; 3]>::from(p)).collect();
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

#[cfg(test)]
mod tests {
    use pm_trace::TraceShape;

    use super::*;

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
