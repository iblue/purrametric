//! Values of the kernel drawn for the debug tools of the UI: the one place where a value of the trace
//! ([`TraceValue`]) becomes a [`DebugValue`] of the protocol. A debugger asks for it with what it holds, e.g. a curve
//! or the world of a feature; the trace's own values ([`pm_geometric_algorithms::TracedCurve`],
//! [`pm_analysis::TracedWorld`] and the others) draw it.

use pm_protocol::EnvelopeWriter;
use pm_protocol::debug::{DebugGeometry, DebugObject, DebugObjectKind, DebugShape, DebugValue, DebugView};
use pm_protocol::sketch::FrameView;
use pm_trace::{DrawnShape, RenderedValue, TopologyKind, TraceShape, TraceValue};

use crate::{DISPLAY_ANGLE, DISPLAY_CHORD};

/// The envelope of a [`DebugView`] of `values`, each drawn with the accuracy of the display.
///
/// # Cost
/// Drawing every value, and the copy of its shapes into the envelope with one conversion to `f32` per coordinate.
pub fn debug_envelope(values: &[&dyn TraceValue]) -> Vec<u8> {
    let mut writer = EnvelopeWriter::new();
    let values = values.iter().map(|v| debug_value(*v, &mut writer)).collect();
    writer.finish(&DebugView { values })
}

/// The wire form of one value, drawn with the accuracy of the display, its buffers pushed to `writer`.
fn debug_value(value: &dyn TraceValue, writer: &mut EnvelopeWriter) -> DebugValue {
    let rendered = RenderedValue::of(value, DISPLAY_CHORD, DISPLAY_ANGLE);
    DebugValue {
        description: rendered.description,
        shapes: rendered.shapes.iter().map(|s| debug_shape(s, writer)).collect(),
    }
}

fn debug_shape(shape: &DrawnShape, writer: &mut EnvelopeWriter) -> DebugShape {
    let geometry = match &shape.shape {
        TraceShape::Points(xyz) => DebugGeometry::Points {
            positions: writer.push_f32(&single(xyz)),
        },
        TraceShape::Polyline(xyz) => DebugGeometry::Polyline {
            positions: writer.push_f32(&single(xyz)),
        },
        TraceShape::Triangles { xyz, normals, indices } => DebugGeometry::Triangles {
            positions: writer.push_f32(&single(xyz)),
            normals: writer.push_f32(&single(normals)),
            triangles: writer.push_u32(indices),
        },
        TraceShape::Frame(axes) => DebugGeometry::Frame {
            frame: FrameView {
                origin: [axes[0], axes[1], axes[2]],
                x: [axes[3], axes[4], axes[5]],
                y: [axes[6], axes[7], axes[8]],
                z: [axes[9], axes[10], axes[11]],
            },
        },
    };
    DebugShape {
        object: shape.object.map(|o| DebugObject {
            kind: object_kind(o.kind),
            index: o.index,
        }),
        geometry,
    }
}

/// Coordinates in `f32`, as the buffers of the protocol carry them.
fn single(values: &[f64]) -> Vec<f32> {
    values.iter().map(|&v| v as f32).collect()
}

fn object_kind(kind: TopologyKind) -> DebugObjectKind {
    match kind {
        TopologyKind::Body => DebugObjectKind::Body,
        TopologyKind::Shell => DebugObjectKind::Shell,
        TopologyKind::Face => DebugObjectKind::Face,
        TopologyKind::Loop => DebugObjectKind::Loop,
        TopologyKind::Lane => DebugObjectKind::Lane,
        TopologyKind::Edge => DebugObjectKind::Edge,
        TopologyKind::Vertex => DebugObjectKind::Vertex,
    }
}

#[cfg(test)]
mod tests {
    use std::f64::consts::TAU;

    use pm_analysis::TracedWorld;
    use pm_geometric_algorithms::TracedCurve;
    use pm_geometry::{Circle, Curve, Frame};
    use pm_numerics::Vec3;
    use pm_topology::World;
    use pm_trace::{FRAME_LEN, TraceCanvas, TraceObject};

    use super::*;

    /// The header of an envelope.
    fn header(envelope: &[u8]) -> DebugView {
        let n = u32::from_le_bytes(envelope[..4].try_into().expect("a length")) as usize;
        serde_json::from_slice(&envelope[4..4 + n]).expect("a debug view")
    }

    /// A value that draws one shape of every kind, the frame for a vertex.
    struct Every;

    impl TraceValue for Every {
        fn describe(&self) -> String {
            "every shape".to_string()
        }

        fn render(&self, canvas: &mut TraceCanvas) {
            canvas.points(&[1.0, 2.0, 3.0]);
            canvas.polyline(&[0.0, 0.0, 0.0, 1.0, 0.0, 0.0]);
            canvas.triangles(&[0.0; 9], &[0.0, 0.0, 1.0, 0.0, 0.0, 1.0, 0.0, 0.0, 1.0], &[0, 1, 2]);
            canvas.set_object(Some(TraceObject::new(TopologyKind::Vertex, 4)));
            let mut axes = [0.0; FRAME_LEN];
            axes[3] = 1.0;
            axes[7] = 1.0;
            axes[11] = 1.0;
            canvas.frame(&axes);
        }
    }

    #[test]
    fn every_shape_maps_to_its_geometry() {
        let view = header(&debug_envelope(&[&Every]));
        assert_eq!(view.values.len(), 1);
        let value = &view.values[0];
        assert_eq!(value.description, "every shape");
        assert!(matches!(value.shapes[0].geometry, DebugGeometry::Points { .. }));
        assert!(matches!(value.shapes[1].geometry, DebugGeometry::Polyline { .. }));
        assert!(matches!(value.shapes[2].geometry, DebugGeometry::Triangles { .. }));
        let DebugGeometry::Frame { frame } = &value.shapes[3].geometry else {
            panic!("a frame");
        };
        assert_eq!(frame.y, [0.0, 1.0, 0.0]);
        assert_eq!(value.shapes[2].object, None);
        assert_eq!(
            value.shapes[3].object,
            Some(DebugObject {
                kind: DebugObjectKind::Vertex,
                index: 4
            })
        );
    }

    #[test]
    fn values_keep_their_order() {
        let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
        let curve = TracedCurve::new(Curve::Circle(Circle::new(frame, 1.0)), 0.0, TAU);
        let empty = TracedWorld::new(World::new());
        let view = header(&debug_envelope(&[&curve, &empty]));
        assert_eq!(view.values.len(), 2);
        assert!(view.values[0].description.starts_with("circle r=1"));
        assert_eq!(view.values[1].description, "a world: 0 faces, 0 edges, 0 vertices");
        assert!(view.values[1].shapes.is_empty());
    }
}
