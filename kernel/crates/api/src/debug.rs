//! Values of the kernel drawn for the debug tools of the UI: the one place where a value of the trace
//! ([`TraceValue`]) becomes a [`DebugValue`] of the protocol. A debugger asks for it with what it holds, e.g. a curve
//! or the world of a feature ([`DebugTarget`]); the trace's own values ([`pm_geometric_algorithms::TracedCurve`],
//! [`pm_analysis::TracedWorld`] and the others) draw it.
//!
//! The types a debugger can draw are re-exported here, so that the transport that offers them to the debugger (the
//! debug server) names them without depending on the layers that define them.

pub use pm_features::State;
pub use pm_geometry::{Curve, Surface};
pub use pm_numerics::Vec3;
pub use pm_topology::{BodyRef, EdgeRef, FaceRef, VertexRef, World};

use pm_analysis::{TracedSurface, TracedWorld};
use pm_geometric_algorithms::TracedCurve;
use pm_geometry::{CurveEval, SurfaceEval};
use pm_numerics::{Box2, TracedPoints, Vec2};
use pm_protocol::EnvelopeWriter;
use pm_protocol::debug::{DebugGeometry, DebugObject, DebugObjectKind, DebugShape, DebugValue, DebugView};
use pm_protocol::sketch::FrameView;
use pm_trace::{DrawnShape, RenderedValue, TopologyKind, TraceShape, TraceValue};

use crate::{DISPLAY_ANGLE, DISPLAY_CHORD};

/// How far a curve or surface is drawn in a direction in which it does not end and does not repeat (a line, a plane,
/// a cylinder along its axis): over the parameters [−`DEBUG_EXTENT`, `DEBUG_EXTENT`], in mm for the length parameters
/// of the kernel's types. Well beyond a part of hand size, the most common size, so that the drawing reaches past
/// the faces that bound the geometry; not so far that the rest of the view shrinks to a dot when the camera fits it.
pub const DEBUG_EXTENT: f64 = 100.0;

/// A value of the kernel a debugger draws.
#[derive(Clone, Copy, Debug)]
pub enum DebugTarget<'a> {
    /// A point.
    Point(Vec3),
    /// A curve, over its period or over [−[`DEBUG_EXTENT`], [`DEBUG_EXTENT`]] within its domain.
    Curve(&'a Curve),
    /// A surface, over its periods or over [−[`DEBUG_EXTENT`], [`DEBUG_EXTENT`]] within its domain.
    Surface(&'a Surface),
    /// A world: all its faces, edges and vertices.
    World(&'a World),
    /// The world of a state.
    State(&'a State),
    /// The faces of a body with their edges and vertices.
    Body(BodyRef<'a>),
    /// A face with its edges and vertices.
    Face(FaceRef<'a>),
    /// The curve of an edge over its range.
    Edge(EdgeRef<'a>),
    /// The point of a vertex.
    Vertex(VertexRef<'a>),
}

/// The envelope of a [`DebugView`] of one value a debugger holds.
///
/// # Preconditions
/// A world drawn (of a world, a state, a body or a face) satisfies what the tessellation needs (closed loops), as at
/// the end of every phase of an operation.
///
/// # Cost
/// That of [`debug_envelope`] with the value of the target.
pub fn debug_target_envelope(target: DebugTarget<'_>) -> Vec<u8> {
    match target {
        DebugTarget::Point(p) => debug_envelope(&[&TracedPoints::new(vec![p])]),
        DebugTarget::Curve(c) => {
            let (t0, t1) = curve_range(c);
            debug_envelope(&[&TracedCurve::new(c.clone(), t0, t1)])
        }
        DebugTarget::Surface(s) => debug_envelope(&[&TracedSurface::new(s.clone(), surface_range(s))]),
        DebugTarget::World(w) => debug_envelope(&[&TracedWorld::new(w.clone())]),
        DebugTarget::State(s) => debug_envelope(&[&TracedWorld::new(s.world().clone())]),
        DebugTarget::Body(b) => {
            let faces = b.faces().map(|f| f.id()).collect();
            debug_envelope(&[&TracedWorld::faces(b.world().clone(), faces)])
        }
        DebugTarget::Face(f) => debug_envelope(&[&TracedWorld::faces(f.world().clone(), vec![f.id()])]),
        DebugTarget::Edge(e) => debug_envelope(&[&TracedCurve::new(e.curve().clone(), e.t0(), e.t1())]),
        DebugTarget::Vertex(v) => debug_envelope(&[&TracedPoints::new(vec![v.point()])]),
    }
}

/// The envelope of a [`DebugView`] with one value that says why drawing failed, without shapes, e.g. when drawing a
/// world in the middle of an operation aborted.
pub fn debug_failure_envelope(detail: &str) -> Vec<u8> {
    let view = DebugView {
        values: vec![DebugValue {
            description: format!("not drawn: {detail}"),
            shapes: Vec::new(),
        }],
    };
    EnvelopeWriter::new().finish(&view)
}

/// The range a curve is drawn over: one period, or [−[`DEBUG_EXTENT`], [`DEBUG_EXTENT`]] within its domain.
fn curve_range(curve: &Curve) -> (f64, f64) {
    match curve.period() {
        Some(period) => (0.0, period),
        None => {
            let domain = curve.domain(-DEBUG_EXTENT, DEBUG_EXTENT);
            (domain.t0, domain.t1)
        }
    }
}

/// The rectangle a surface is drawn over: per direction one period, or [−[`DEBUG_EXTENT`], [`DEBUG_EXTENT`]], within
/// its domain (e.g. a cone ends at its apex, a sphere at its poles).
fn surface_range(surface: &Surface) -> Box2 {
    let (pu, pv) = surface.periods();
    let range = |period: Option<f64>| period.map_or((-DEBUG_EXTENT, DEBUG_EXTENT), |p| (0.0, p));
    let ((u0, u1), (v0, v1)) = (range(pu), range(pv));
    surface.domain(Box2::new(Vec2::new(u0, v0), Vec2::new(u1, v1))).range
}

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
    use std::f64::consts::{FRAC_PI_2, TAU};

    use pm_analysis::TracedWorld;
    use pm_geometric_algorithms::TracedCurve;
    use pm_geometry::{Circle, Cylinder, Frame, Line, Plane, Sphere};
    use pm_naming::{Name, Token};
    use pm_operations::{OperationsWorld, ProfileLoop, ProfileSegment};
    use pm_topology::Direction;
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

    /// The one value of the view of a target.
    fn drawn(target: DebugTarget<'_>) -> DebugValue {
        let mut view = header(&debug_target_envelope(target));
        assert_eq!(view.values.len(), 1);
        view.values.remove(0)
    }

    /// A world with a square sheet of side 2 in the plane z = 0, and its body.
    fn square() -> (World, pm_topology::BodyId) {
        let ground = Plane::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel"));
        let corners = vec![
            Vec3::ZERO,
            Vec3::new(2.0, 0.0, 0.0),
            Vec3::new(2.0, 2.0, 0.0),
            Vec3::new(0.0, 2.0, 0.0),
        ];
        let name = |token, n| Name::numbered(None, token, n);
        let segments = (0..4)
            .map(|i| {
                let (a, b) = (corners[i], corners[(i + 1) % 4]);
                ProfileSegment {
                    curve: Curve::Line(Line::new(a, (b - a) * 0.5)),
                    t0: 0.0,
                    t1: 2.0,
                    direction: Direction::Along,
                    name: name(Token::Line, i as u32 + 1),
                }
            })
            .collect();
        let mut world = World::new();
        let body = world
            .planar_sheet(
                ground,
                &[ProfileLoop { segments, corners }],
                name(Token::Region, 1),
                name(Token::Body, 1),
            )
            .expect("a square has no gaps");
        (world, body)
    }

    #[test]
    fn an_unbounded_curve_is_drawn_over_the_extent_and_a_periodic_one_over_its_period() {
        let line = Curve::Line(Line::new(Vec3::ZERO, Vec3::X));
        assert_eq!(drawn(DebugTarget::Curve(&line)).description, "line over [-100, 100]");
        let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
        let circle = Curve::Circle(Circle::new(frame, 1.0));
        assert_eq!(
            drawn(DebugTarget::Curve(&circle)).description,
            format!("circle r=1 over [0, {TAU}]")
        );
    }

    #[test]
    fn a_surface_is_drawn_within_its_domain() {
        let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
        let plane = Surface::Plane(Plane::new(frame));
        assert_eq!(
            drawn(DebugTarget::Surface(&plane)).description,
            "plane over [-100, 100] x [-100, 100]"
        );
        let cylinder = Surface::Cylinder(Cylinder::new(frame, 2.0));
        assert_eq!(
            drawn(DebugTarget::Surface(&cylinder)).description,
            format!("cylinder r=2 over [0, {TAU}] x [-100, 100]")
        );
        // A sphere ends at its poles, within the extent.
        let sphere = Surface::Sphere(Sphere::new(frame, 1.0));
        let value = drawn(DebugTarget::Surface(&sphere));
        assert!(
            value
                .description
                .contains(&format!("x [{}, {}]", -FRAC_PI_2, FRAC_PI_2))
        );
        assert!(matches!(value.shapes[0].geometry, DebugGeometry::Triangles { .. }));
    }

    #[test]
    fn topology_is_drawn_with_its_objects() {
        let (world, body) = square();
        let face = world.body(body).faces().next().expect("a face");
        let edge = face.lanes().next().expect("a lane").edge();
        let vertex = edge.start().expect("a vertex");
        let objects = |value: DebugValue| -> Vec<Option<DebugObjectKind>> {
            value.shapes.iter().map(|s| s.object.map(|o| o.kind)).collect()
        };
        let whole = objects(drawn(DebugTarget::World(&world)));
        assert_eq!(whole.len(), 1 + 4 + 4);
        assert_eq!(objects(drawn(DebugTarget::Body(world.body(body)))), whole);
        assert_eq!(objects(drawn(DebugTarget::Face(face))), whole);
        let edge_value = drawn(DebugTarget::Edge(edge));
        assert_eq!(edge_value.description, "line over [0, 2]");
        assert!(matches!(edge_value.shapes[0].geometry, DebugGeometry::Polyline { .. }));
        assert_eq!(drawn(DebugTarget::Vertex(vertex)).description, "1 points");
        assert_eq!(drawn(DebugTarget::Point(Vec3::X)).description, "1 points");
        assert_eq!(
            drawn(DebugTarget::State(&State::empty())).description,
            "a world: 0 faces, 0 edges, 0 vertices"
        );
    }

    #[test]
    fn a_failure_is_a_value_without_shapes() {
        let value = header(&debug_failure_envelope("the loops cross")).values.remove(0);
        assert_eq!(value.description, "not drawn: the loops cross");
        assert!(value.shapes.is_empty());
    }
}
