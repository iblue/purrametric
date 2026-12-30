//! Values of the kernel drawn for the debug tools of the UI: the one place where a value of the trace
//! ([`TraceValue`]) becomes a [`DebugValue`] of the protocol. A debugger asks for it with what it holds, e.g. a curve
//! or the world of a feature ([`DebugTarget`]); the trace's own values ([`pm_geometric_algorithms::TracedCurve`],
//! [`pm_analysis::TracedWorld`] and the others) draw it.
//!
//! The types a debugger can draw or show as text are re-exported here (names with the tokens they are made of), so
//! that the transport that offers them to the debugger (the debug server) names them without depending on the layers
//! that define them.

pub use pm_features::State;
pub use pm_geometry::{Curve, PCurve, Surface};
pub use pm_naming::{Name, Token};
pub use pm_numerics::Vec3;
pub use pm_topology::{
    BodyId, BodyRef, EdgeId, EdgeRef, FaceId, FaceRef, LaneId, LoopId, ShellId, VertexId, VertexRef, World,
};
pub use pm_trace::{TopologyKind, TraceObject};

use std::borrow::Cow;
use std::collections::BTreeSet;

use pm_analysis::prelude::*;
use pm_analysis::{FaceMesh, MeshQuality, Tessellation, TracedSurface, TracedTessellation, TracedWorld};
use pm_arena::Id;
use pm_geometric_algorithms::{TracedCurve, TracedPCurve};
use pm_geometry::{CurveEval, Frame, PCurveEval, Plane, SurfaceEval};
use pm_numerics::{Box2, TracedPoints, TracedPolyline, TracedVector, Vec2};
use pm_protocol::EnvelopeWriter;
use pm_protocol::debug::{
    DebugField, DebugGeometry, DebugInspection, DebugObject, DebugObjectKind, DebugObjectName, DebugShape, DebugValue,
    DebugView,
};
use pm_protocol::sketch::FrameView;
use pm_trace::{DrawnShape, RenderedValue, TraceCanvas, TraceShape, TraceValue};

use crate::sketch::single;
use crate::views::default_quality;
use crate::{DISPLAY_ANGLE, DISPLAY_CHORD};

/// How far a curve or surface is drawn in a direction in which it does not end and does not repeat (a line, a plane,
/// a cylinder along its axis): over the parameters [−`DEBUG_EXTENT`, `DEBUG_EXTENT`], in mm for the length parameters
/// of the kernel's types. Well beyond a part of hand size, the most common size, so that the drawing reaches past
/// the faces that bound the geometry; not so far that the rest of the view shrinks to a dot when the camera fits it.
pub const DEBUG_EXTENT: f64 = 100.0;

/// A value of the kernel a debugger draws.
#[derive(Clone, Copy, Debug)]
pub enum DebugTarget<'a> {
    /// A [`Vec3`], which the kernel uses for points and vectors alike: drawn as an arrow from the origin to it, its tip
    /// marked as a point (see [`TracedVector`]).
    Vector(Vec3),
    /// A curve, over its period or over [−[`DEBUG_EXTENT`], [`DEBUG_EXTENT`]] within its domain.
    Curve(&'a Curve),
    /// A curve of the parameter plane without the surface it lies on: drawn in its parameter plane, laid into the
    /// plane z = 0 with u along x and v along y ([`parameter_plane`]), over its period or over [−[`DEBUG_EXTENT`],
    /// [`DEBUG_EXTENT`]] within its domain.
    PCurve(&'a PCurve),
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
    /// An object of a world by the kind and index of its ID, as a debugger holds an ID and the world it means: drawn
    /// as the object (a body, shell or face as its faces, a loop or lane as the curves of its lanes on the surface of
    /// its face, an edge as its curve, a vertex as its point) and described by its ID and its name. An ID without an
    /// object in the world is drawn as nothing, with the reason.
    Object(&'a World, TraceObject),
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
        DebugTarget::Vector(v) => debug_envelope(&[&TracedVector::new(v)]),
        DebugTarget::Curve(c) => match c.principal_range(-DEBUG_EXTENT, DEBUG_EXTENT) {
            Some(range) => {
                let (t0, t1) = range.ends();
                debug_envelope(&[&TracedCurve::new(c.clone(), t0, t1)])
            }
            None => beyond_the_extent(),
        },
        DebugTarget::Surface(s) => {
            let window = Box2::new(
                Vec2::new(-DEBUG_EXTENT, -DEBUG_EXTENT),
                Vec2::new(DEBUG_EXTENT, DEBUG_EXTENT),
            );
            debug_envelope(&[&TracedSurface::new(s.clone(), s.principal_region(window))])
        }
        DebugTarget::World(w) => debug_envelope(&[&TracedWorld::new(w.clone())]),
        DebugTarget::State(s) => debug_envelope(&[&TracedWorld::new(s.world().clone())]),
        DebugTarget::Body(b) => {
            let faces = b.faces().map(|f| f.id()).collect();
            debug_envelope(&[&TracedWorld::faces(b.world().clone(), faces)])
        }
        DebugTarget::Face(f) => debug_envelope(&[&TracedWorld::faces(f.world().clone(), vec![f.id()])]),
        DebugTarget::Edge(e) => debug_envelope(&[&TracedCurve::new(e.curve().clone(), e.t0(), e.t1())]),
        DebugTarget::Vertex(v) => debug_envelope(&[&TracedPoints::new(vec![v.point()])]),
        DebugTarget::PCurve(c) => match c.principal_range(-DEBUG_EXTENT, DEBUG_EXTENT) {
            Some(range) => {
                let (t0, t1) = range.ends();
                let drawn = TracedPCurve::new(parameter_plane(), c.clone(), t0, t1);
                debug_envelope(&[&Labelled::new(
                    "in its parameter plane, u along x and v along y".to_string(),
                    vec![Box::new(drawn)],
                )])
            }
            None => beyond_the_extent(),
        },
        DebugTarget::Object(world, object) => match object_value(world, object) {
            Some(value) => debug_envelope(&[&value]),
            None => debug_failure_envelope(&format!("{} is no object of this world", object_text(object))),
        },
    }
}

/// The envelope for a curve of which nothing lies over the parameters that are drawn.
fn beyond_the_extent() -> Vec<u8> {
    debug_failure_envelope(&format!("the curve has no part over [-{DEBUG_EXTENT}, {DEBUG_EXTENT}]"))
}

/// The plane a curve of the parameter plane is drawn in without its surface: z = 0, with u along x and v along y, so
/// that the drawing shows the curve's own coordinates.
pub fn parameter_plane() -> Surface {
    let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("the x axis is no multiple of the z axis");
    Surface::Plane(Plane::new(frame))
}

/// Values drawn together under one description, e.g. an object of a world with its ID and name.
struct Labelled {
    label: String,
    parts: Vec<Box<dyn TraceValue>>,
}

impl Labelled {
    fn new(label: String, parts: Vec<Box<dyn TraceValue>>) -> Labelled {
        Labelled { label, parts }
    }
}

impl TraceValue for Labelled {
    fn describe(&self) -> String {
        let parts: Vec<String> = self.parts.iter().map(|p| p.describe()).collect();
        if parts.is_empty() {
            self.label.clone()
        } else {
            format!("{}: {}", self.label, parts.join("; "))
        }
    }

    fn render(&self, canvas: &mut TraceCanvas) {
        for part in &self.parts {
            part.render(canvas);
        }
    }
}

/// An ID as the kernel writes it, e.g. `EdgeId(16)`.
fn object_text(object: TraceObject) -> String {
    let index = object.index;
    match object.kind {
        TopologyKind::Body => format!("{:?}", BodyId::from_index(index)),
        TopologyKind::Shell => format!("{:?}", ShellId::from_index(index)),
        TopologyKind::Face => format!("{:?}", FaceId::from_index(index)),
        TopologyKind::Loop => format!("{:?}", LoopId::from_index(index)),
        TopologyKind::Lane => format!("{:?}", LaneId::from_index(index)),
        TopologyKind::Edge => format!("{:?}", EdgeId::from_index(index)),
        TopologyKind::Vertex => format!("{:?}", VertexId::from_index(index)),
    }
}

/// The text of a name that may be missing, as an edge or vertex has none until the feature names it.
fn optional_name(name: Option<&Name>) -> String {
    name.map_or_else(|| "no name yet".to_string(), Name::to_text)
}

/// The curve of a lane on the surface of its face.
fn lane_curve(world: &World, lane: LaneId) -> Box<dyn TraceValue> {
    let lane = world.lane(lane);
    let (t0, t1) = lane.range();
    Box::new(TracedPCurve::new(
        lane.face().surface().clone(),
        lane.pcurve().clone(),
        t0,
        t1,
    ))
}

/// The value of an object of a world, described by its ID and name; none if the world has no object with the ID.
fn object_value(world: &World, object: TraceObject) -> Option<Labelled> {
    let index = object.index;
    let faces =
        |faces: Vec<FaceId>| -> Vec<Box<dyn TraceValue>> { vec![Box::new(TracedWorld::faces(world.clone(), faces))] };
    let (name, parts): (String, Vec<Box<dyn TraceValue>>) = match object.kind {
        TopologyKind::Body => {
            let id = BodyId::from_index(index);
            world.bodies().try_get(id)?;
            let body = world.body(id);
            (body.name().to_text(), faces(body.faces().map(|f| f.id()).collect()))
        }
        TopologyKind::Shell => {
            let id = ShellId::from_index(index);
            world.shells().try_get(id)?;
            let shell = world.shell(id);
            let name = format!("of {}", shell.body().name().to_text());
            (name, faces(shell.faces().map(|f| f.id()).collect()))
        }
        TopologyKind::Face => {
            let id = FaceId::from_index(index);
            world.faces().try_get(id)?;
            (world.face(id).name().to_text(), faces(vec![id]))
        }
        TopologyKind::Loop => {
            let id = LoopId::from_index(index);
            world.loops().try_get(id)?;
            let lp = world.r#loop(id);
            let lanes = lp.lanes().map(|l| lane_curve(world, l.id())).collect();
            (format!("of {}", lp.face().name().to_text()), lanes)
        }
        TopologyKind::Lane => {
            let id = LaneId::from_index(index);
            world.lanes().try_get(id)?;
            let lane = world.lane(id);
            let name = format!(
                "of {} on {}",
                optional_name(lane.edge().name()),
                lane.face().name().to_text()
            );
            (name, vec![lane_curve(world, id)])
        }
        TopologyKind::Edge => {
            let id = EdgeId::from_index(index);
            world.edges().try_get(id)?;
            let edge = world.edge(id);
            let curve: Box<dyn TraceValue> = Box::new(TracedCurve::new(edge.curve().clone(), edge.t0(), edge.t1()));
            (optional_name(edge.name()), vec![curve])
        }
        TopologyKind::Vertex => {
            let id = VertexId::from_index(index);
            world.vertices().try_get(id)?;
            let vertex = world.vertex(id);
            let point: Box<dyn TraceValue> = Box::new(TracedPoints::new(vec![vertex.point()]));
            (optional_name(vertex.name()), vec![point])
        }
    };
    Some(Labelled::new(format!("{} {name}", object_text(object)), parts))
}

/// What the kernel knows about a face, an edge or a vertex of `world`, for the inspector: its fields as the kernel
/// writes them (see [`inspection_fields`]) with the mesh the display shows of it, and the object drawn as the display
/// meshes it, the buffers pushed to `writer`: a face as its mesh (triangles, their sides and their points), an edge as
/// the polyline through the samples its faces mesh it with, a vertex as its point. None for another kind of object or
/// an ID without an object in the world.
///
/// `shown` is the tessellation of `world` whose meshes the display holds, if it holds one. A face takes its mesh from
/// it, an edge its samples, and the field `mesh quality` names its quality. An object `shown` has no mesh of (nothing
/// was sent yet, or an edge without faces) is tessellated anew at the default quality ([`default_quality`]), and the
/// field says so.
///
/// The trace debugger does not inspect through this function: it draws values of an operation in progress
/// ([`DebugTarget`]), worlds no display has meshes of, so a tessellation of their own is the only one it has and
/// stays right there.
///
/// # Preconditions
/// A face of `world` satisfies what the tessellation needs (closed loops), as in every finished state. `shown` was
/// made for `world`.
///
/// # Cost
/// The copy of the mesh of a face, or of the samples of an edge, from `shown`; without it their tessellation at the
/// default quality. O(lanes) of a face, O(edges) at a vertex for the fields.
pub fn inspection(
    world: &World,
    shown: Option<&Tessellation>,
    object: TraceObject,
    writer: &mut EnvelopeWriter,
) -> Option<DebugInspection> {
    let mut fields = Fields(inspection_fields(world, object)?);
    let mesh = ObjectMesh::of(world, shown, object)?;
    fields.add_quality(mesh.quality, mesh.held);
    match &mesh.shape {
        MeshShape::Face(mesh) => {
            fields.add("mesh points", mesh.points.len().to_string());
            fields.add(
                "mesh points on the boundary",
                boundary_points(mesh, |_| true).to_string(),
            );
            fields.add("mesh triangles", (mesh.triangles.len() / 3).to_string());
            fields.add("mesh complete", mesh.complete.to_string());
            let uv = Box2::from_points(mesh.uvs.iter().copied());
            fields.add(
                "mesh uv",
                format!("[{}, {}] x [{}, {}]", uv.min.x, uv.max.x, uv.min.y, uv.max.y),
            );
        }
        MeshShape::Edge { samples, .. } => fields.add("mesh samples", samples.len().to_string()),
        MeshShape::Vertex(_) => {}
    }
    Some(DebugInspection {
        object: debug_object(object),
        fields: fields.0,
        drawing: mesh.drawn(writer),
    })
}

/// The mesh the display shows of a face, an edge or a vertex, for the inspectors.
pub(crate) struct ObjectMesh<'a> {
    /// The quality the mesh was made at.
    pub(crate) quality: MeshQuality,
    /// Whether it is the mesh the display holds, or one made anew at the default quality because it holds none.
    pub(crate) held: bool,
    /// The mesh.
    pub(crate) shape: MeshShape<'a>,
}

/// The mesh of an object, by its kind.
pub(crate) enum MeshShape<'a> {
    /// The triangles of a face.
    Face(Cow<'a, FaceMesh>),
    /// The parameters an edge is sampled at by its faces.
    Edge {
        /// The curve of the edge.
        curve: &'a Curve,
        /// The parameters on it.
        samples: Cow<'a, [f64]>,
    },
    /// The point of a vertex.
    Vertex(Vec3),
}

impl<'a> ObjectMesh<'a> {
    /// The mesh of the face, edge or vertex `object` of `world`, from `shown` where it holds one of it, otherwise made
    /// at the default quality ([`default_quality`]). None for another kind of object.
    ///
    /// # Preconditions
    /// `object` is an object of `world`; a face satisfies what the tessellation needs. `shown` was made for `world`.
    ///
    /// # Cost
    /// O(1) for an object `shown` holds, otherwise its tessellation.
    pub(crate) fn of(world: &'a World, shown: Option<&'a Tessellation>, object: TraceObject) -> Option<ObjectMesh<'a>> {
        let (shape, held) = match object.kind {
            TopologyKind::Face => {
                let id = FaceId::from_index(object.index);
                match shown.and_then(|s| s.face(id)) {
                    Some(mesh) => (MeshShape::Face(Cow::Borrowed(&**mesh)), true),
                    None => (
                        MeshShape::Face(Cow::Owned(world.face(id).mesh(default_quality()))),
                        false,
                    ),
                }
            }
            TopologyKind::Edge => {
                let edge = world.edge(EdgeId::from_index(object.index));
                let (samples, held) = match shown.and_then(|s| s.samples(edge.id())) {
                    Some(samples) => (Cow::Borrowed(samples), true),
                    None => (Cow::Owned(edge.samples(default_quality())), false),
                };
                let curve = edge.curve();
                (MeshShape::Edge { curve, samples }, held)
            }
            TopologyKind::Vertex => {
                let point = world.vertex(VertexId::from_index(object.index)).point();
                (MeshShape::Vertex(point), shown.is_some())
            }
            TopologyKind::Body | TopologyKind::Shell | TopologyKind::Loop | TopologyKind::Lane => return None,
        };
        let quality = shown
            .filter(|_| held)
            .map_or_else(default_quality, Tessellation::quality);
        Some(ObjectMesh { quality, held, shape })
    }

    /// The mesh drawn, its buffers pushed to `writer`: a face as its triangles, their sides and their points, an edge as
    /// the polyline through its samples and those samples, a vertex as its point.
    ///
    /// # Cost
    /// The copy of the mesh.
    pub(crate) fn drawn(self, writer: &mut EnvelopeWriter) -> DebugValue {
        match self.shape {
            MeshShape::Face(mesh) => debug_value(&TracedTessellation::new(mesh.into_owned()), writer),
            MeshShape::Edge { curve, samples } => {
                let points = samples.iter().map(|&t| curve.eval(t)).collect();
                debug_value(&TracedPolyline::new(points), writer)
            }
            MeshShape::Vertex(point) => debug_value(&TracedPoints::new(vec![point]), writer),
        }
    }
}

/// The number of points of `mesh` on the boundary of its face.
///
/// # Cost
/// O(b log b) for b points on the boundary.
pub(crate) fn boundary_points(mesh: &FaceMesh, include: impl Fn(EdgeId) -> bool) -> usize {
    let boundary: BTreeSet<u32> = mesh
        .edges
        .iter()
        .filter(|e| include(e.edge))
        .flat_map(|e| e.indices.iter().copied())
        .collect();
    boundary.len()
}

/// The fields of what the kernel knows about a face, an edge or a vertex of `world`, as the kernel writes them (IDs as
/// `EdgeId(16)`, names as their text, geometry as its description and its data), without the tessellation: e.g. for a
/// bug report. None for another kind of object or an ID without an object in the world.
///
/// # Cost
/// O(lanes) of a face, O(edges and their faces) at a vertex; an edge computes its length.
pub fn inspection_fields(world: &World, object: TraceObject) -> Option<Vec<DebugField>> {
    let index = object.index;
    let mut fields = Fields::default();
    match object.kind {
        TopologyKind::Face => {
            let id = FaceId::from_index(index);
            world.faces().try_get(id)?;
            let face = world.face(id);
            fields.add("id", object_text(object));
            fields.add("name", face.name().to_text());
            fields.add("surface", face.surface().to_string());
            fields.add("surface data", format!("{:?}", face.surface()));
            fields.add("facing", format!("{:?}", face.facing()));
            fields.add("blend", format!("{:?}", face.blend()));
            let body = face.body();
            fields.add(
                "body",
                format!("{:?} {:?} {}", body.id(), body.kind(), body.name().to_text()),
            );
            fields.add("shell", format!("{:?}", face.shell().id()));
            for lp in face.loops() {
                let lanes: Vec<String> = lp
                    .lanes()
                    .map(|l| format!("{:?} {:?} {:?}", l.id(), l.edge().id(), l.direction()))
                    .collect();
                fields.add(&format!("{:?}", lp.id()), lanes.join(", "));
            }
        }
        TopologyKind::Edge => {
            let id = EdgeId::from_index(index);
            world.edges().try_get(id)?;
            let edge = world.edge(id);
            fields.add("id", object_text(object));
            fields.add("name", optional_name(edge.name()));
            fields.add("curve", edge.curve().to_string());
            fields.add("curve data", format!("{:?}", edge.curve()));
            fields.add("range", format!("[{}, {}]", edge.t0(), edge.t1()));
            fields.add("length", format!("{:?}", edge.curve().length(edge.t0(), edge.t1())));
            fields.add("tolerance", format!("{} (own: {:?})", edge.tolerance(), edge.tol()));
            fields.add("smooth", edge.is_smooth().to_string());
            fields.add("ring", edge.is_ring().to_string());
            fields.add("start", format!("{:?}", edge.start().map(|v| v.id())));
            fields.add("end", format!("{:?}", edge.end().map(|v| v.id())));
            for lane in edge.lanes() {
                let (t0, t1) = lane.range();
                fields.add(
                    &format!("{:?}", lane.id()),
                    format!(
                        "on {:?} {:?}, {} over [{t0}, {t1}]",
                        lane.face().id(),
                        lane.direction(),
                        lane.pcurve()
                    ),
                );
            }
        }
        TopologyKind::Vertex => {
            let id = VertexId::from_index(index);
            world.vertices().try_get(id)?;
            let vertex = world.vertex(id);
            let p = vertex.point();
            fields.add("id", object_text(object));
            fields.add("name", optional_name(vertex.name()));
            fields.add("point", format!("({}, {}, {})", p.x, p.y, p.z));
            fields.add("tolerance", format!("{} (own: {:?})", vertex.tolerance(), vertex.tol()));
            let edges: Vec<String> = vertex.edges().map(|e| format!("{:?}", e.id())).collect();
            fields.add("edges", edges.join(", "));
            let faces: Vec<String> = vertex.faces().map(|f| format!("{:?}", f.id())).collect();
            fields.add("faces", faces.join(", "));
        }
        TopologyKind::Body | TopologyKind::Shell | TopologyKind::Loop | TopologyKind::Lane => return None,
    }
    Some(fields.0)
}

/// The fields of an inspection, in the order they are added.
#[derive(Default)]
struct Fields(Vec<DebugField>);

impl Fields {
    fn add(&mut self, label: &str, value: String) {
        self.0.push(DebugField {
            label: label.to_string(),
            value,
        });
    }

    /// The field `mesh quality`: the chord and the angle of `quality`, and whether the display holds the mesh (`held`)
    /// or the object was tessellated at the default because it holds none.
    fn add_quality(&mut self, quality: MeshQuality, held: bool) {
        let value = format!("chord {} mm, angle {} rad", quality.chord(), quality.angle());
        let value = if held {
            value
        } else {
            format!("{value} (default: the display holds no mesh of it)")
        };
        self.add("mesh quality", value);
    }
}

/// The envelope of a [`DebugView`] with one value that says why drawing failed, without shapes, e.g. when drawing a
/// world in the middle of an operation aborted.
pub fn debug_failure_envelope(detail: &str) -> Vec<u8> {
    let view = DebugView {
        values: vec![DebugValue {
            description: format!("not drawn: {detail}"),
            shapes: Vec::new(),
            names: Vec::new(),
        }],
    };
    EnvelopeWriter::new().finish(&view)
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
        names: rendered
            .names
            .into_iter()
            .map(|n| DebugObjectName {
                object: debug_object(n.object),
                name: n.name,
            })
            .collect(),
    }
}

/// The wire form of an object of the trace.
fn debug_object(object: TraceObject) -> DebugObject {
    DebugObject {
        kind: object_kind(object.kind),
        index: object.index,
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
        TraceShape::Segments(xyz) => DebugGeometry::Segments {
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
        TraceShape::Arrow(ends) => DebugGeometry::Arrow {
            start: [ends[0], ends[1], ends[2]],
            tip: [ends[3], ends[4], ends[5]],
        },
    };
    DebugShape {
        object: shape.object.map(debug_object),
        geometry,
    }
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
    use std::sync::Arc;

    use pm_analysis::TracedWorld;
    use pm_geometric_algorithms::TracedCurve;
    use pm_geometry::{Circle, Cylinder, Frame, KnotVector, Line, NurbsCurve, NurbsCurve2, Plane, Sphere};
    use pm_naming::{Name, Token};
    use pm_operations::{OperationsWorld, ProfileLoop, ProfileSegment};
    use pm_topology::Direction;
    use pm_trace::{FRAME_LEN, TraceCanvas, TraceObject};

    use super::*;

    /// The header of an envelope.
    fn header(envelope: &[u8]) -> DebugView {
        let parts = pm_protocol::split_envelope(envelope).expect("an envelope");
        serde_json::from_slice(parts.header).expect("a debug view")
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
            canvas.set_object(None);
            canvas.arrow(&[0.0, 0.0, 0.0, 1.0, 2.0, 3.0]);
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
        let DebugGeometry::Arrow { start, tip } = &value.shapes[4].geometry else {
            panic!("an arrow");
        };
        assert_eq!((*start, *tip), ([0.0; 3], [1.0, 2.0, 3.0]));
        assert_eq!(value.shapes[4].object, None);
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
    fn a_curve_wholly_beyond_the_extent_is_not_drawn() {
        // A cubic far from the extent that brakes hard at both ends and folds before it reaches the extent.
        let (start, end) = (1000.0, 1001.0);
        let knots = KnotVector::new(3, vec![start, start, start, start, end, end, end, end], false).expect("one span");
        let points = vec![
            Vec3::new(0.0, 0.0, 0.0),
            Vec3::new(0.1, 0.0, 0.0),
            Vec3::new(2.0, 0.0, 0.0),
            Vec3::new(2.1, 0.0, 0.0),
        ];
        let curve = NurbsCurve::new(Arc::new(knots), points, Vec::new()).expect("regular in its range");
        let curve = Curve::Nurbs(Arc::new(curve));
        let view = header(&debug_target_envelope(DebugTarget::Curve(&curve)));
        assert_eq!(
            view.values[0].description,
            "not drawn: the curve has no part over [-100, 100]"
        );
        assert!(view.values[0].shapes.is_empty());
    }

    #[test]
    fn a_curve_of_the_parameter_plane_wholly_beyond_the_extent_is_not_drawn() {
        let (start, end) = (1000.0, 1001.0);
        let knots = KnotVector::new(3, vec![start, start, start, start, end, end, end, end], false).expect("one span");
        let points = vec![
            Vec2::new(0.0, 0.0),
            Vec2::new(0.1, 0.0),
            Vec2::new(2.0, 0.0),
            Vec2::new(2.1, 0.0),
        ];
        let curve = NurbsCurve2::new(Arc::new(knots), points, Vec::new()).expect("regular in its range");
        let curve = PCurve::Nurbs2(Arc::new(curve));
        let view = header(&debug_target_envelope(DebugTarget::PCurve(&curve)));
        assert_eq!(
            view.values[0].description,
            "not drawn: the curve has no part over [-100, 100]"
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
        let world_value = drawn(DebugTarget::World(&world));
        // Every object drawn that has a name carries it: the face and the edges of the profile and its corners.
        let face_object = DebugObject {
            kind: DebugObjectKind::Face,
            index: face.id().index(),
        };
        assert!(world_value.names.contains(&DebugObjectName {
            object: face_object,
            name: face.name().to_text()
        }));
        let edge_object = DebugObject {
            kind: DebugObjectKind::Edge,
            index: edge.id().index(),
        };
        let edge_name = edge.name().expect("the edges of a profile are named").to_text();
        assert!(world_value.names.contains(&DebugObjectName {
            object: edge_object,
            name: edge_name
        }));
        assert_eq!(
            world_value.names.len(),
            1 + 4 + usize::from(vertex.name().is_some()) * 4
        );
        let whole = objects(world_value);
        assert_eq!(whole.len(), 1 + 4 + 4);
        assert_eq!(objects(drawn(DebugTarget::Body(world.body(body)))), whole);
        assert_eq!(objects(drawn(DebugTarget::Face(face))), whole);
        let edge_value = drawn(DebugTarget::Edge(edge));
        assert_eq!(edge_value.description, "line over [0, 2]");
        assert!(matches!(edge_value.shapes[0].geometry, DebugGeometry::Polyline { .. }));
        assert_eq!(drawn(DebugTarget::Vertex(vertex)).description, "1 points");
        let vector = drawn(DebugTarget::Vector(Vec3::X));
        assert_eq!(vector.description, "vector (1, 0, 0)");
        assert!(matches!(vector.shapes[0].geometry, DebugGeometry::Arrow { .. }));
        assert!(matches!(vector.shapes[1].geometry, DebugGeometry::Points { .. }));
        assert_eq!(
            drawn(DebugTarget::State(&State::empty())).description,
            "a world: 0 faces, 0 edges, 0 vertices"
        );
    }

    #[test]
    fn an_object_is_drawn_by_its_id_as_the_object_with_its_id_and_name() {
        let (world, body) = square();
        let body_ref = world.body(body);
        let face = body_ref.faces().next().expect("a face");
        let lane = face.lanes().next().expect("a lane");
        let edge = lane.edge();
        let vertex = edge.start().expect("a vertex");
        let shell = body_ref.shells().next().expect("a shell");
        let lp = face.loops().next().expect("a loop");
        let object = |kind, index| drawn(DebugTarget::Object(&world, TraceObject::new(kind, index)));
        let shapes = |value: &DebugValue| -> Vec<(Option<DebugObject>, DebugGeometry)> {
            value.shapes.iter().map(|s| (s.object, s.geometry.clone())).collect()
        };
        // The special cases draw what the general drawing of the object draws.
        let by_id = object(TopologyKind::Face, face.id().index());
        assert_eq!(shapes(&by_id), shapes(&drawn(DebugTarget::Face(face))));
        let prefix = format!("{:?} {}: ", face.id(), face.name().to_text());
        assert!(by_id.description.starts_with(&prefix), "{}", by_id.description);
        let by_id = object(TopologyKind::Body, body.index());
        assert_eq!(shapes(&by_id), shapes(&drawn(DebugTarget::Body(body_ref))));
        assert!(
            by_id.description.starts_with("BodyId(0) Body 1: "),
            "{}",
            by_id.description
        );
        let by_id = object(TopologyKind::Edge, edge.id().index());
        assert_eq!(by_id.shapes.len(), drawn(DebugTarget::Edge(edge)).shapes.len());
        let name = edge.name().expect("the edges of a profile are named").to_text();
        assert_eq!(by_id.description, format!("{:?} {name}: line over [0, 2]", edge.id()));
        let by_id = object(TopologyKind::Vertex, vertex.id().index());
        assert!(matches!(by_id.shapes[0].geometry, DebugGeometry::Points { .. }));
        let shell_value = object(TopologyKind::Shell, shell.id().index());
        assert!(
            shell_value
                .description
                .starts_with(&format!("{:?} of Body 1: ", shell.id()))
        );
        assert_eq!(shapes(&shell_value), shapes(&drawn(DebugTarget::Body(body_ref))));
        // A loop and a lane as the curves of their lanes on the surface of the face.
        let loop_value = object(TopologyKind::Loop, lp.id().index());
        assert_eq!(loop_value.shapes.len(), lp.lanes().count());
        assert!(
            loop_value
                .description
                .starts_with(&format!("{:?} of {}: ", lp.id(), face.name().to_text()))
        );
        let lane_value = object(TopologyKind::Lane, lane.id().index());
        assert!(matches!(
            lane_value.shapes[..],
            [DebugShape {
                geometry: DebugGeometry::Polyline { .. },
                ..
            }]
        ));
        assert!(
            lane_value
                .description
                .starts_with(&format!("{:?} of {name} on ", lane.id()))
        );
    }

    #[test]
    fn an_id_without_an_object_in_the_world_draws_nothing_and_says_so() {
        let (world, _) = square();
        let value = drawn(DebugTarget::Object(&world, TraceObject::new(TopologyKind::Edge, 999)));
        assert_eq!(value.description, "not drawn: EdgeId(999) is no object of this world");
        assert!(value.shapes.is_empty());
    }

    #[test]
    fn a_pcurve_is_drawn_in_its_parameter_plane() {
        let frame = pm_geometry::Frame2::new(Vec2::new(1.0, 2.0), Vec2::new(1.0, 0.0), Vec2::new(0.0, 1.0));
        let circle = PCurve::Circle2(pm_geometry::Circle2::new(frame, 0.5));
        let value = drawn(DebugTarget::PCurve(&circle));
        assert_eq!(
            value.description,
            format!("in its parameter plane, u along x and v along y: circle2 r=0.5 on plane over [0, {TAU}]")
        );
        let header = header(&debug_target_envelope(DebugTarget::PCurve(&circle)));
        assert!(matches!(
            header.values[0].shapes[..],
            [DebugShape {
                geometry: DebugGeometry::Polyline { .. },
                ..
            }]
        ));
        // The plane of the drawing is the parameter plane itself: (u, v) at (u, v, 0).
        let plane = parameter_plane();
        let p = plane.eval(0.25, -3.0);
        assert_eq!((p.x, p.y, p.z), (0.25, -3.0, 0.0));
    }

    #[test]
    fn an_inspection_shows_the_meshes_shown_and_without_them_tessellates_at_the_default_and_says_so() {
        let (world, body) = square();
        let face = world.body(body).faces().next().expect("a face");
        let edge = face.lanes().next().expect("a lane").edge();
        let vertex = edge.start().expect("a vertex");
        let coarse = MeshQuality::new(1.0, DISPLAY_ANGLE);
        let shown = Tessellation::new(&world, coarse);
        let field = |shown: Option<&Tessellation>, object: TraceObject, label: &str| -> String {
            let inspected = inspection(&world, shown, object, &mut EnvelopeWriter::new()).expect("an object");
            let field = inspected.fields.iter().find(|f| f.label == label).expect("the field");
            field.value.clone()
        };
        let objects = [
            TraceObject::from(face.id()),
            TraceObject::from(edge.id()),
            TraceObject::from(vertex.id()),
        ];
        for object in objects {
            assert_eq!(
                field(Some(&shown), object, "mesh quality"),
                format!("chord 1 mm, angle {DISPLAY_ANGLE} rad")
            );
            assert_eq!(
                field(None, object, "mesh quality"),
                format!(
                    "chord {DISPLAY_CHORD} mm, angle {DISPLAY_ANGLE} rad (default: the display holds no mesh of it)"
                )
            );
        }
        let mesh = shown.face(face.id()).expect("the mesh of the face");
        let face = objects[0];
        assert_eq!(field(Some(&shown), face, "mesh points"), mesh.points.len().to_string());
        assert_eq!(
            field(None, face, "mesh points"),
            world.face(mesh.face).mesh(default_quality()).points.len().to_string()
        );
        let samples = shown.samples(edge.id()).expect("the samples of the edge");
        assert_eq!(
            field(Some(&shown), objects[1], "mesh samples"),
            samples.len().to_string()
        );
    }

    #[test]
    fn a_failure_is_a_value_without_shapes() {
        let value = header(&debug_failure_envelope("the loops cross")).values.remove(0);
        assert_eq!(value.description, "not drawn: the loops cross");
        assert!(value.shapes.is_empty());
    }
}
