//! The value of a trace event that numerics records: points.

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
        let xyz: Vec<f64> = self.points.iter().flat_map(|p| [p.x, p.y, p.z]).collect();
        canvas.points(&xyz);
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
}
