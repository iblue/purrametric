//! Events: what the kernel just computed, with the objects it concerns and the values to draw.
//!
//! The trace knows no geometry. A value of an event is the trait [`TraceValue`], implemented by the layer the value
//! belongs to (points in numerics, curves and surfaces in geometry, a world in analysis). A value holds only a
//! reference to immutable, shared data and copies nothing; it is drawn only when someone looks at the trace
//! ([`crate::TraceRecord::render`]), so that drawing does not distort the times of the feature.

use std::fmt;
use std::sync::Arc;

use crate::module::TopologyKind;

/// Coordinates per point in the flat arrays of a [`TraceCanvas`]: x, y and z.
const COORDINATES: usize = 3;

/// Numbers of a coordinate frame on a [`TraceCanvas`]: origin, x, y and z axis, each with [`COORDINATES`] numbers.
pub const FRAME_LEN: usize = 4 * COORDINATES;

/// Numbers of an arrow on a [`TraceCanvas`]: its start and its tip, each with [`COORDINATES`] numbers.
pub const ARROW_LEN: usize = 2 * COORDINATES;

/// What the kernel just computed.
pub struct TraceEvent {
    /// For developers, e.g. `"face 12 x face 88: 2 curves"`. Never shown to the user of the application.
    pub text: String,
    /// Objects of the world the event concerns, for selection in a visualizer.
    pub objects: Vec<TraceObject>,
    /// What is drawn.
    pub values: Vec<Arc<dyn TraceValue>>,
    /// The key of the step of an algorithm this event records, empty for a plain event.
    pub step: &'static str,
    /// The source file and line that recorded the event, from `#[track_caller]`.
    pub location: (&'static str, u32),
}

impl TraceEvent {
    /// An event with text, objects and values.
    ///
    /// # Cost
    /// O(1), moves its arguments.
    pub fn new(text: String, objects: Vec<TraceObject>, values: Vec<Arc<dyn TraceValue>>) -> TraceEvent {
        TraceEvent {
            text,
            objects,
            values,
            step: "",
            location: ("", 0),
        }
    }
}

/// A value with a role: `describe` gives `"{role}: {inner}"`, and a visualizer colours and places it by the role.
pub struct Tagged {
    role: &'static str,
    inner: Arc<dyn TraceValue>,
}

impl Tagged {
    /// The value with its role.
    pub fn value(role: &'static str, inner: impl TraceValue + 'static) -> Arc<dyn TraceValue> {
        Arc::new(Tagged {
            role,
            inner: Arc::new(inner),
        })
    }
}

impl TraceValue for Tagged {
    fn describe(&self) -> String {
        format!("{}: {}", self.role, self.inner.describe())
    }

    fn render(&self, canvas: &mut TraceCanvas) {
        self.inner.render(canvas);
    }
}

impl fmt::Debug for TraceEvent {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let values: Vec<String> = self.values.iter().map(|v| v.describe()).collect();
        f.debug_struct("TraceEvent")
            .field("text", &self.text)
            .field("objects", &self.objects)
            .field("values", &values)
            .finish()
    }
}

/// An object of the world an event concerns.
///
/// `index` is the index of the object's ID and is valid in the world of the feature that recorded the event.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct TraceObject {
    /// The kind of object, which says which arena `index` refers to.
    pub kind: TopologyKind,
    /// The index of the ID, e.g. of a face ID.
    pub index: u32,
}

impl TraceObject {
    /// The object of this kind with this index.
    pub fn new(kind: TopologyKind, index: u32) -> TraceObject {
        TraceObject { kind, index }
    }
}

/// A value of an event that can describe and draw itself.
///
/// Implemented by the layer the value belongs to. Values are shared between threads (a parallel phase records them,
/// the sink may write them elsewhere), hence `Send + Sync`.
pub trait TraceValue: Send + Sync {
    /// A short description for the log, e.g. `"torus R=20 r=2"`.
    fn describe(&self) -> String;

    /// Draws the value with the primitives of the canvas, with the accuracy `canvas.chord()` and `canvas.angle()`.
    fn render(&self, canvas: &mut TraceCanvas);
}

/// A drawn primitive, without references to objects of the kernel.
///
/// Coordinates are flat arrays in millimetres, three numbers per point.
#[derive(Clone, Debug)]
pub enum TraceShape {
    /// Single points.
    Points(Vec<f64>),
    /// A polyline through the points.
    Polyline(Vec<f64>),
    /// Separate line segments: two points per segment, e.g. the sides of the triangles of a mesh.
    Segments(Vec<f64>),
    /// A triangle mesh with a normal per point and three indices into the points per triangle.
    Triangles {
        /// The points.
        xyz: Vec<f64>,
        /// One unit normal per point.
        normals: Vec<f64>,
        /// Three indices per triangle.
        indices: Vec<u32>,
    },
    /// A coordinate frame, e.g. of a sketch: origin, x, y and z axis.
    Frame([f64; FRAME_LEN]),
    /// An arrow from its start to its tip, e.g. a vector: start, then tip.
    Arrow([f64; ARROW_LEN]),
}

impl TraceShape {
    /// True if both shapes are of the same kind with the same numbers, each compared by its representation, not
    /// with `==`: a trace is compared to find where two runs diverge, and a NaN must equal itself while `-0.0` and
    /// `0.0` differ.
    ///
    /// # Cost
    /// O(numbers), no allocation.
    pub fn same_as(&self, other: &TraceShape) -> bool {
        fn bits(a: &[f64], b: &[f64]) -> bool {
            a.len() == b.len() && a.iter().zip(b).all(|(x, y)| x.to_bits() == y.to_bits())
        }
        match (self, other) {
            (TraceShape::Points(a), TraceShape::Points(b)) => bits(a, b),
            (TraceShape::Polyline(a), TraceShape::Polyline(b)) => bits(a, b),
            (TraceShape::Segments(a), TraceShape::Segments(b)) => bits(a, b),
            (
                TraceShape::Triangles {
                    xyz: a,
                    normals: an,
                    indices: ai,
                },
                TraceShape::Triangles {
                    xyz: b,
                    normals: bn,
                    indices: bi,
                },
            ) => bits(a, b) && bits(an, bn) && ai == bi,
            (TraceShape::Frame(a), TraceShape::Frame(b)) => bits(a, b),
            (TraceShape::Arrow(a), TraceShape::Arrow(b)) => bits(a, b),
            _ => false,
        }
    }
}

/// The name of an object a value draws, as text for developers, so that a visualizer shows it at the object (e.g. on
/// hover). The trace knows no names, only their text.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ObjectName {
    /// The object.
    pub object: TraceObject,
    /// The text of its name.
    pub name: String,
}

/// A drawn shape with the object of the world it draws, if any.
///
/// The shapes of a value carry the object they draw, so that a visualizer can select an object by clicking
/// it, e.g. a face in the drawing of a whole world; [`TraceEvent::objects`] only lists the objects of an event.
#[derive(Clone, Debug)]
pub struct DrawnShape {
    /// The object the shape draws, none for geometry without topology (a curve, a surface, points).
    pub object: Option<TraceObject>,
    /// The shape.
    pub shape: TraceShape,
}

impl DrawnShape {
    /// True if both draw the same object and their shapes are the same (see [`TraceShape::same_as`]).
    ///
    /// # Cost
    /// O(numbers), no allocation.
    pub fn same_as(&self, other: &DrawnShape) -> bool {
        self.object == other.object && self.shape.same_as(&other.shape)
    }
}

/// The canvas a [`TraceValue`] draws on. Collects the drawn shapes in the order they are drawn, each with the object
/// set by [`TraceCanvas::set_object`] when it was drawn.
///
/// Invariant: every shape satisfies the preconditions of the method that drew it (whole points, valid indices),
/// established by those methods; every object has at most one name. Established by [`TraceCanvas::name_object`].
#[derive(Debug)]
pub struct TraceCanvas {
    chord: f64,
    angle: f64,
    object: Option<TraceObject>,
    shapes: Vec<DrawnShape>,
    names: Vec<ObjectName>,
}

impl TraceCanvas {
    /// An empty canvas with the accuracy values should draw with.
    ///
    /// # Preconditions
    /// `chord` > 0 (largest deviation of the drawing from the geometry, in mm) and `angle` > 0 (largest angle between
    /// neighbouring normals or tangents, in rad).
    #[cfg_attr(
        dylint_lib = "float_comparison",
        allow(
            float_comparison,
            reason = "pm-trace lies below pm-numerics and cannot call its comparisons; a precondition on given values, \
                      checked exactly"
        )
    )]
    pub fn new(chord: f64, angle: f64) -> TraceCanvas {
        assert!(
            chord > 0.0 && angle > 0.0,
            "the accuracy of a drawing must be positive: chord {chord}, angle {angle}"
        );
        TraceCanvas {
            chord,
            angle,
            object: None,
            shapes: Vec::new(),
            names: Vec::new(),
        }
    }

    /// Sets the object the following shapes draw, none for geometry without topology. A new canvas starts with none.
    pub fn set_object(&mut self, object: Option<TraceObject>) {
        self.object = object;
    }

    /// Gives an object the value draws its name, as text; a later name of the same object replaces the earlier one.
    ///
    /// # Cost
    /// O(names) to find an earlier name of the object.
    pub fn name_object(&mut self, object: TraceObject, name: String) {
        match self.names.iter_mut().find(|n| n.object == object) {
            Some(named) => named.name = name,
            None => self.names.push(ObjectName { object, name }),
        }
    }

    /// The names given so far, in the order they were first given.
    pub fn names(&self) -> &[ObjectName] {
        &self.names
    }

    /// Largest deviation of the drawing from the geometry, in mm.
    pub fn chord(&self) -> f64 {
        self.chord
    }

    /// Largest angle between neighbouring normals or tangents, in rad.
    pub fn angle(&self) -> f64 {
        self.angle
    }

    /// Draws single points.
    ///
    /// # Preconditions
    /// `xyz.len()` is a multiple of three.
    pub fn points(&mut self, xyz: &[f64]) {
        assert_points(xyz);
        self.push(TraceShape::Points(xyz.to_vec()));
    }

    /// Draws a polyline.
    ///
    /// # Preconditions
    /// `xyz.len()` is a multiple of three.
    pub fn polyline(&mut self, xyz: &[f64]) {
        assert_points(xyz);
        self.push(TraceShape::Polyline(xyz.to_vec()));
    }

    /// Draws separate line segments, two points each.
    ///
    /// # Preconditions
    /// `xyz.len()` is a multiple of six.
    pub fn segments(&mut self, xyz: &[f64]) {
        assert!(
            xyz.len().is_multiple_of(2 * COORDINATES),
            "two points of three coordinates per segment, got {} numbers",
            xyz.len()
        );
        self.push(TraceShape::Segments(xyz.to_vec()));
    }

    /// Draws a triangle mesh with a normal per point.
    ///
    /// # Preconditions
    /// `xyz.len()` is a multiple of three, `normals.len() == xyz.len()`, `indices.len()` is a multiple of three, and
    /// every index is smaller than the number of points.
    pub fn triangles(&mut self, xyz: &[f64], normals: &[f64], indices: &[u32]) {
        assert_points(xyz);
        assert_eq!(normals.len(), xyz.len(), "one normal per point");
        assert!(
            indices.len().is_multiple_of(COORDINATES),
            "three indices per triangle, got {}",
            indices.len()
        );
        let count = xyz.len() / COORDINATES;
        assert!(
            indices.iter().all(|&i| (i as usize) < count),
            "an index points past the {count} points"
        );
        self.push(TraceShape::Triangles {
            xyz: xyz.to_vec(),
            normals: normals.to_vec(),
            indices: indices.to_vec(),
        });
    }

    /// Draws a coordinate frame: origin, x, y and z axis, three numbers each.
    pub fn frame(&mut self, axes: &[f64; FRAME_LEN]) {
        self.push(TraceShape::Frame(*axes));
    }

    /// Draws an arrow: start, then tip, three numbers each.
    pub fn arrow(&mut self, ends: &[f64; ARROW_LEN]) {
        self.push(TraceShape::Arrow(*ends));
    }

    /// The drawn shapes, in the order they were drawn.
    pub fn into_shapes(self) -> Vec<DrawnShape> {
        self.shapes
    }

    fn push(&mut self, shape: TraceShape) {
        self.shapes.push(DrawnShape {
            object: self.object,
            shape,
        });
    }
}

fn assert_points(xyz: &[f64]) {
    assert!(
        xyz.len().is_multiple_of(COORDINATES),
        "three coordinates per point, got {} numbers",
        xyz.len()
    );
}

#[cfg(test)]
mod tests {
    use super::*;

    struct Dot;

    impl TraceValue for Dot {
        fn describe(&self) -> String {
            "dot".to_string()
        }

        fn render(&self, canvas: &mut TraceCanvas) {
            canvas.points(&[1.0, 2.0, 3.0]);
        }
    }

    #[test]
    fn canvas_collects_shapes_in_order() {
        let mut canvas = TraceCanvas::new(0.01, 0.1);
        Dot.render(&mut canvas);
        canvas.polyline(&[0.0, 0.0, 0.0, 1.0, 0.0, 0.0]);
        canvas.triangles(&[0.0; 9], &[0.0; 9], &[0, 1, 2]);
        canvas.frame(&[0.0; FRAME_LEN]);
        canvas.arrow(&[0.0, 0.0, 0.0, 1.0, 2.0, 3.0]);
        canvas.segments(&[0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 2.0, 0.0]);
        let shapes = canvas.into_shapes();
        assert_eq!(shapes.len(), 6);
        assert!(matches!(&shapes[5].shape, TraceShape::Segments(xyz) if xyz.len() == 12));
        assert!(matches!(shapes[0].shape, TraceShape::Points(_)));
        assert!(matches!(shapes[3].shape, TraceShape::Frame(_)));
        assert!(
            shapes[4]
                .shape
                .same_as(&TraceShape::Arrow([0.0, 0.0, 0.0, 1.0, 2.0, 3.0]))
        );
    }

    #[test]
    fn an_object_has_one_name_the_last_given() {
        let face = TraceObject::new(TopologyKind::Face, 7);
        let edge = TraceObject::new(TopologyKind::Edge, 2);
        let mut canvas = TraceCanvas::new(0.01, 0.1);
        canvas.name_object(face, "Extrude 1 · Start()".to_string());
        canvas.name_object(edge, "Edge(…)".to_string());
        canvas.name_object(face, "Extrude 1 · End()".to_string());
        assert_eq!(
            canvas.names(),
            [
                ObjectName {
                    object: face,
                    name: "Extrude 1 · End()".to_string()
                },
                ObjectName {
                    object: edge,
                    name: "Edge(…)".to_string()
                },
            ]
        );
    }

    #[test]
    fn shapes_carry_the_object_set_when_drawn() {
        let face = TraceObject::new(TopologyKind::Face, 7);
        let mut canvas = TraceCanvas::new(0.01, 0.1);
        canvas.points(&[0.0; 3]);
        canvas.set_object(Some(face));
        canvas.polyline(&[0.0; 6]);
        canvas.set_object(None);
        canvas.frame(&[0.0; FRAME_LEN]);
        let objects: Vec<Option<TraceObject>> = canvas.into_shapes().iter().map(|s| s.object).collect();
        assert_eq!(objects, vec![None, Some(face), None]);
    }

    #[test]
    fn drawn_shapes_compare_object_and_shape() {
        let shape = TraceShape::Points(vec![1.0, 2.0, 3.0]);
        let plain = DrawnShape {
            object: None,
            shape: shape.clone(),
        };
        let of_face = DrawnShape {
            object: Some(TraceObject::new(TopologyKind::Face, 1)),
            shape,
        };
        assert!(plain.same_as(&plain.clone()));
        assert!(!plain.same_as(&of_face));
    }

    #[test]
    #[should_panic(expected = "two points of three coordinates per segment")]
    fn segments_need_whole_pairs_of_points() {
        TraceCanvas::new(0.01, 0.1).segments(&[0.0; 9]);
    }

    #[test]
    #[should_panic(expected = "three coordinates per point")]
    fn partial_points_are_a_bug() {
        TraceCanvas::new(0.01, 0.1).points(&[1.0, 2.0]);
    }

    #[test]
    #[should_panic(expected = "points past")]
    fn indices_past_the_points_are_a_bug() {
        TraceCanvas::new(0.01, 0.1).triangles(&[0.0; 9], &[0.0; 9], &[0, 1, 3]);
    }

    #[test]
    fn shapes_compare_number_by_number() {
        let a = TraceShape::Points(vec![f64::NAN, 0.0, 1.0]);
        assert!(a.same_as(&a.clone()));
        assert!(!TraceShape::Points(vec![0.0, 0.0, 0.0]).same_as(&TraceShape::Points(vec![-0.0, 0.0, 0.0])));
        assert!(!TraceShape::Points(vec![0.0; 3]).same_as(&TraceShape::Polyline(vec![0.0; 3])));
    }

    #[test]
    fn debug_of_an_event_describes_its_values() {
        let event = TraceEvent::new(
            "x".to_string(),
            vec![TraceObject::new(TopologyKind::Face, 3)],
            vec![Arc::new(Dot)],
        );
        assert!(format!("{event:?}").contains("dot"));
    }
}
