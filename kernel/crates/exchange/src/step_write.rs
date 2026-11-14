//! The writing of STEP (ISO 10303-21 with the boundary representation of AP214): solids of a world as the text of an
//! exchange structure that the reader of this crate ([`crate::read_step`]) and other systems read back to the same
//! solids.
//!
//! What is written, entity by entity:
//!
//! - **Solids:** a `MANIFOLD_SOLID_BREP` per solid with one shell, a `BREP_WITH_VOIDS` per solid with cavities (each
//!   cavity a `CLOSED_SHELL` whose faces point into the material, turned by an `ORIENTED_CLOSED_SHELL`), named by the
//!   caller, all in one `ADVANCED_BREP_SHAPE_REPRESENTATION` of one product. Sheets are refused
//!   ([`StepWriteError::NotSolid`]): AP214 holds them in a representation of their own, and the reader has none.
//! - **Faces:** `ADVANCED_FACE` with a `FACE_BOUND` per loop and `same_sense` from the facing of the face and the
//!   orientation of the written surface against the kernel's; a face without loops (a whole sphere or torus) gets a
//!   `VERTEX_LOOP` at a point of its surface, which bounds nothing and makes no vertex when read.
//! - **Edges:** `EDGE_CURVE` from the start vertex to the end vertex along the curve (`same_sense` true: every curve
//!   is written with the parameter of the kernel's). A closed edge has its one vertex at both ends, as the standard
//!   writes it, also on a B-spline that closes without a period (the import takes such an edge over the whole range
//!   of the curve); a ring (an edge without vertices) gets a vertex at its start, so that it reads back as a closed
//!   edge with one vertex more than the body has. An edge the kernel runs through twice in one loop of a face (a seam,
//!   e.g. the side of a closed profile swept with a twist) is written twice in its `EDGE_LOOP`, as the standard has a
//!   seam; the import of the kernel refuses such a face yet ([`pm_operations::ImportError::Seam`]).
//!
//! Decision on closed edges: not split. Splitting a closed edge in two at its middle would give the body a vertex it
//! does not have and every system a seam the kernel never had; the form with one vertex is the standard's, and where
//! the import could not read it (an edge on a B-spline that closes without a period, whose ends its vertex projects
//! to alike), the import was extended to read it.
//! - **Exact:** planes, cylinders, cones, spheres, tori (an apple or a lemon as `DEGENERATE_TOROIDAL_SURFACE`), lines,
//!   circles and ellipses as their entities; the kernel's NURBS curves and surfaces as B-splines with their knots,
//!   control points and weights (periodic ones in the closed, unclamped form), where the edge or the face lies within
//!   the range of their knots; an extrusion of a NURBS profile as the B-spline surface it is
//!   ([`ExtrusionSurface::nurbs_between`]).
//! - **Approximated:** every other surface (blend, sweep, loft, guided loft, the extrusion of a conic or of a curve on
//!   a surface, a NURBS surface used beyond its knots) by the bicubic fit of the geometric algorithms over the region
//!   of its face ([`GeometricAlgorithmsSurface::fitted`]), and every other curve (a curve on a surface, a NURBS curve
//!   used beyond its knots) by the cubic fit ([`GeometricAlgorithmsCurve::fitted`]), each within
//!   [`pm_numerics::FIT_ACCURACY`] at its places of measurement and [`FIT_TRUE_ACCURACY`] between them, a tenth of the
//!   linear resolution and below.
//! - **Units and accuracy:** millimetres, radians and steradians; the uncertainty of the context is the largest gap the
//!   file can have between an edge and its faces ([`WrittenStep::uncertainty`]).
//! - **Header:** the file name and the time stamp of the caller (the kernel has no clock), the schema of AP214.
//!   Colours and other presentation are not written.
//!
//! Decision on the schema: AP214 (`AUTOMOTIVE_DESIGN`), not AP242. Everything written (the advanced boundary
//! representation, units, one product) is the same in both, AP214 is the one every importer reads, and the reader of
//! this crate does not look at the schema. AP242 adds what is not written: product manufacturing information and
//! tessellated geometry.
//!
//! Decision on surfaces of extrusion and of revolution: no `SURFACE_OF_LINEAR_EXTRUSION`. The reader of this crate
//! refuses it and the import has no curves in its parameter plane yet; the extrusion of a NURBS profile is the same
//! surface as a B-spline, exactly. A surface of revolution does not arise: the kernel revolves into the analytic types.
//!
//! Determinism: the instances are numbered in the order of the bodies as given, their shells, faces, loops and lanes,
//! each edge and vertex at its first use (maps by ID, ordered); reals are written with the shortest digits that read
//! back to the same bits ([`Part21::to_text`]).

use std::cmp::Ordering;
use std::collections::BTreeMap;

use pm_geometric_algorithms::prelude::*;
use pm_geometry::{
    Curve, CurveEval, FIT_TRUE_ACCURACY, Frame, KnotVector, NurbsCurve, NurbsSurface, Surface, SurfaceEval,
};
use pm_numerics::{
    Box2, Comparison, LINEAR_RESOLUTION, Vec2, Vec3, compare_exact, compare_parameters, compare_with_tolerance,
    equal_exact, larger_exact, largest_tolerance, parameter_resolution_at, same_parameter,
};
use pm_topology::{
    BodyId, BodyKind, Direction, EdgeId, EdgeRef, FaceId, FaceRef, Facing, ShellRef, VertexId, VertexRef, World,
};

use crate::part21::{Instance, Parameter, Part21};

/// The schema the file declares: AP214, the automotive design, in the form of its international standard (see the
/// module on the choice).
pub const STEP_SCHEMA: &str = "AUTOMOTIVE_DESIGN { 1 0 10303 214 1 1 1 1 }";

/// The system that writes the file, as the header names it.
const ORIGINATING_SYSTEM: &str = "purrametric";

/// The implementation level of the header: the second edition of part 21, conformance class 1 (one data section).
const IMPLEMENTATION_LEVEL: &str = "2;1";

/// Why the solids cannot be written.
#[derive(Clone, Debug, PartialEq)]
pub enum StepWriteError {
    /// No body was given.
    NoSolid,
    /// The body is not a solid but a sheet.
    NotSolid(BodyId),
    /// The surface of the face has no form in the file and its fit does not converge.
    Surface(FaceId),
    /// The curve of the edge has no form in the file and its fit does not converge.
    Curve(EdgeId),
}

/// A body to write, with the name the file gives it.
#[derive(Clone, Copy, Debug)]
pub struct StepBody<'n> {
    /// The body.
    pub body: BodyId,
    /// The name, e.g. as the user sees the body.
    pub name: &'n str,
}

/// What the header of the file says, and the name of the product that holds the solids.
#[derive(Clone, Copy, Debug)]
pub struct StepHeader<'h> {
    /// The name of the file, e.g. `bracket.step`.
    pub file_name: &'h str,
    /// When the file is written, as ISO 8601, e.g. `2026-11-14T17:59:45`; given by the caller, as the kernel has no
    /// clock.
    pub time_stamp: &'h str,
    /// The name of the product, e.g. the part.
    pub product: &'h str,
}

/// A written STEP file and what was approximated in it.
///
/// Invariant: `exact_faces + fitted_faces` is the number of faces written; `deviation` is 0 without a fit.
/// Established by [`write_step`].
#[derive(Clone, Debug, PartialEq)]
pub struct WrittenStep {
    /// The text of the file.
    pub text: String,
    /// The faces whose surface was written exactly.
    pub exact_faces: usize,
    /// The faces whose surface was fitted.
    pub fitted_faces: usize,
    /// The edges whose curve was fitted.
    pub fitted_edges: usize,
    /// The largest deviation of a fit measured at its places, in mm.
    pub deviation: f64,
    /// The uncertainty the file states, in mm: the largest tolerance of an edge or a vertex of the solids, plus
    /// [`FIT_TRUE_ACCURACY`] for the fitted surfaces and once more for the fitted curves, if any, as an edge fitted
    /// and its face fitted may each lie that far from where the kernel has them.
    pub uncertainty: f64,
}

/// Writes the solids `bodies` of `world` as the text of a STEP file (AP214) with `header`, in millimetres.
///
/// # Parameters
/// - `world`: the world of the solids.
/// - `bodies`: the solids with their names, in the order of the file.
/// - `header`: the file name, the time stamp and the product.
///
/// # Returns
/// The text and what was approximated, see [`WrittenStep`].
///
/// # Preconditions
/// The bodies are bodies of `world` and valid.
///
/// # Errors
/// [`StepWriteError::NoSolid`] for no body, [`StepWriteError::NotSolid`] for a sheet, [`StepWriteError::Surface`]
/// and [`StepWriteError::Curve`] where a fit does not converge.
///
/// # Cost
/// O(faces + edges + vertices) instances, and a fit per face on a surface without a form in the file and per edge on
/// such a curve: a few rounds of least squares over a few thousand points of the surface or the curve.
///
/// # Examples
/// ```
/// # use pm_naming::{Name, Token};
/// # use pm_numerics::Vec3;
/// # use pm_operations::{BoundaryEdge, BoundaryFace, BoundarySolid, BoundarySpec, OperationsWorld};
/// # use pm_topology::{Direction, Facing, World};
/// # use pm_geometry::{Curve, Frame, Line, Plane, Surface};
/// use pm_exchange::{StepBody, StepHeader, read_step, write_step};
///
/// # fn tetrahedron(world: &mut World) -> pm_topology::BodyId {
/// #     let p = [Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::Z];
/// #     let pairs = [(0, 1), (0, 2), (0, 3), (1, 2), (1, 3), (2, 3)];
/// #     let edges = pairs.iter().map(|&(a, b)| BoundaryEdge {
/// #         curve: Curve::Line(Line::new(p[a], (p[b] - p[a]).normalized().expect("apart"))), start: a, end: b,
/// #     }).collect();
/// #     let face = |lanes: Vec<(usize, Direction)>, origin: Vec3, normal: Vec3, x: Vec3| BoundaryFace {
/// #         surface: Surface::Plane(Plane::new(Frame::new(origin, normal, x).expect("frame"))),
/// #         facing: Facing::Outward, loops: vec![lanes], points: Vec::new(),
/// #     };
/// #     use Direction::{Along, Against};
/// #     let n = Vec3::new(1.0, 1.0, 1.0).normalized().expect("not zero");
/// #     let faces = vec![
/// #         face(vec![(1, Along), (3, Against), (0, Against)], Vec3::ZERO, -Vec3::Z, Vec3::X),
/// #         face(vec![(0, Along), (4, Along), (2, Against)], Vec3::ZERO, -Vec3::Y, Vec3::X),
/// #         face(vec![(2, Along), (5, Against), (1, Against)], Vec3::ZERO, -Vec3::X, Vec3::Y),
/// #         face(vec![(3, Along), (5, Along), (4, Against)], Vec3::X, n, Vec3::Y - Vec3::X),
/// #     ];
/// #     let spec = BoundarySpec { vertices: p.to_vec(), edges, solids: vec![BoundarySolid { shells: vec![faces] }] };
/// #     let name = |_| Some(Name::numbered(None, Token::Body, 1));
/// #     world.import_solids(&spec, name).expect("a tetrahedron")[0]
/// # }
/// let mut world = World::new();
/// let body = tetrahedron(&mut world);
/// let header = StepHeader { file_name: "corner.step", time_stamp: "2026-11-14T12:00:00", product: "corner" };
/// let written = write_step(&world, &[StepBody { body, name: "Corner" }], &header).expect("plane faces");
/// assert_eq!((written.exact_faces, written.fitted_faces), (4, 0));
/// // Read back: one solid with the four faces.
/// let mut again = World::new();
/// let name = |_| Some(Name::numbered(None, Token::Body, 1));
/// let bodies = read_step(written.text.as_bytes(), &mut again, name).expect("reads back");
/// assert_eq!(again.body(bodies[0]).faces().count(), 4);
/// ```
pub fn write_step(
    world: &World,
    bodies: &[StepBody<'_>],
    header: &StepHeader<'_>,
) -> Result<WrittenStep, StepWriteError> {
    if bodies.is_empty() {
        return Err(StepWriteError::NoSolid);
    }
    if let Some(sheet) = bodies.iter().find(|b| world.body(b.body).kind() != BodyKind::Solid) {
        return Err(StepWriteError::NotSolid(sheet.body));
    }
    let mut writer = Writer {
        file: Part21::default(),
        vertices: BTreeMap::new(),
        edges: BTreeMap::new(),
        exact_faces: 0,
        fitted_faces: 0,
        fitted_edges: 0,
        deviation: 0.0,
    };
    let mut items = Vec::with_capacity(bodies.len() + 1);
    for b in bodies {
        items.push(writer.solid(world.body(b.body), b.name)?);
    }
    let tolerance = largest_tolerance(bodies.iter().flat_map(|b| {
        let body = world.body(b.body);
        body.edges()
            .map(|e| e.tolerance())
            .chain(body.vertices().map(|v| v.tolerance()))
    }));
    let fitted = |count: usize| if count > 0 { FIT_TRUE_ACCURACY } else { 0.0 };
    let uncertainty = tolerance + fitted(writer.fitted_faces) + fitted(writer.fitted_edges);
    writer.product(items, header.product, uncertainty);
    Ok(WrittenStep {
        text: writer.file.to_text(&header_section(header)),
        exact_faces: writer.exact_faces,
        fitted_faces: writer.fitted_faces,
        fitted_edges: writer.fitted_edges,
        deviation: writer.deviation,
        uncertainty,
    })
}

/// The instances of the header section: description (none), file name with the time stamp, schema.
fn header_section(header: &StepHeader<'_>) -> Vec<Instance> {
    let empty = || Parameter::List(vec![text("")]);
    vec![
        Instance::simple("FILE_DESCRIPTION", vec![empty(), text(IMPLEMENTATION_LEVEL)]),
        Instance::simple(
            "FILE_NAME",
            vec![
                text(header.file_name),
                text(header.time_stamp),
                empty(),
                empty(),
                text(""),
                text(ORIGINATING_SYSTEM),
                text(""),
            ],
        ),
        Instance::simple("FILE_SCHEMA", vec![Parameter::List(vec![text(STEP_SCHEMA)])]),
    ]
}

/// A string parameter.
fn text(s: &str) -> Parameter {
    Parameter::String(s.to_string())
}

/// A real parameter.
fn real(x: f64) -> Parameter {
    Parameter::Real(x)
}

/// An enumeration parameter, e.g. `.UNSPECIFIED.`.
fn word(e: &str) -> Parameter {
    Parameter::Enumeration(e.to_string())
}

/// A boolean parameter: `.T.` or `.F.`.
pub(crate) fn flag(value: bool) -> Parameter {
    word(if value { "T" } else { "F" })
}

/// A list of references.
fn references(numbers: impl IntoIterator<Item = u64>) -> Parameter {
    Parameter::List(numbers.into_iter().map(Parameter::Reference).collect())
}

/// A list of reals.
fn reals(values: impl IntoIterator<Item = f64>) -> Parameter {
    Parameter::List(values.into_iter().map(Parameter::Real).collect())
}

/// The knots of a B-spline direction as STEP lists them, with their multiplicities: the clamped knots as the kernel
/// stores them; a periodic direction in the unclamped form, the period continued by the degree on both sides
/// (k(−p) … k(N + p)), which the reader takes back as periodic.
fn knot_lists(knots: &KnotVector) -> (Parameter, Parameter) {
    let expanded: Vec<f64> = if knots.is_periodic() {
        let (p, n) = (knots.degree() as isize, knots.count() as isize);
        (-p..=n + p).map(|i| knots.knot(i)).collect()
    } else {
        knots.knots().to_vec()
    };
    let mut values: Vec<f64> = Vec::new();
    let mut multiplicities: Vec<Parameter> = Vec::new();
    for k in expanded {
        let repeated = values.last().is_some_and(|&last| {
            compare_exact(
                last,
                k,
                "knots of one vector, exact: equal knots are one knot of higher multiplicity",
            ) == Ordering::Equal
        });
        if repeated {
            if let Some(Parameter::Integer(m)) = multiplicities.last_mut() {
                *m += 1;
            }
        } else {
            values.push(k);
            multiplicities.push(Parameter::Integer(1));
        }
    }
    (Parameter::List(multiplicities), reals(values))
}

/// The indices of the control points of a B-spline direction in the order STEP lists them: all of an open direction;
/// for a periodic one with N points the last p first, then all, so that the first p repeat at the end (the point of
/// index j is the kernel's (j − p) mod N), as the unclamped form of [`knot_lists`] needs them.
fn control_order(knots: &KnotVector) -> Vec<usize> {
    let n = knots.count();
    if knots.is_periodic() {
        let p = knots.degree();
        (0..n + p).map(|j| (j + n - p) % n).collect()
    } else {
        (0..n).collect()
    }
}

/// Whether the range [lo, hi] of an edge or a face lies within the range of the knots of a direction: a periodic
/// direction holds every range, an open one its own, up to the parameter that a step of the linear resolution in
/// space takes at `speed`, the largest speed of the spline at the ends of its knots in that direction (at least the
/// parameter resolution). Within that, the edge or the boundary of the face lies within the linear resolution of the
/// spline as written, which ends at its knots; the boxes of curves in parameter planes are conservative and reach
/// beyond a range they end on by a few parameter resolutions.
fn within_knots(knots: &KnotVector, lo: f64, hi: f64, speed: f64) -> bool {
    if knots.is_periodic() {
        return true;
    }
    let (k0, k1) = knots.range();
    let reach = |k: f64| {
        let resolution = parameter_resolution_at(k);
        // The larger of the two bounds; at the speed where they agree either one.
        let slow = compare_exact(
            speed * resolution,
            LINEAR_RESOLUTION,
            "a step of the parameter resolution in space against the linear resolution: the bounds agree at a tie",
        ) == Ordering::Less;
        let moves = compare_exact(speed, 0.0, "a speed as measured: a standstill bounds no step") == Ordering::Greater;
        if slow && moves {
            LINEAR_RESOLUTION / speed
        } else {
            resolution
        }
    };
    let after_start = match compare_with_tolerance(lo, k0, reach(k0)) {
        Comparison::Greater | Comparison::Within => true,
        Comparison::Less => false,
    };
    let before_end = match compare_with_tolerance(hi, k1, reach(k1)) {
        Comparison::Less | Comparison::Within => true,
        Comparison::Greater => false,
    };
    after_start && before_end
}

/// The largest speed of a NURBS curve at the ends of its knots, for [`within_knots`].
fn end_speed(nurbs: &NurbsCurve) -> f64 {
    let (k0, k1) = nurbs.knots().range();
    larger_exact(
        nurbs.derivative(k0).length(),
        nurbs.derivative(k1).length(),
        "speeds at both ends of a curve, the larger of which bounds both; a tie changes nothing",
    )
}

/// The writer of the instances of one file.
struct Writer {
    file: Part21,
    /// The `VERTEX_POINT` of every vertex written.
    vertices: BTreeMap<VertexId, u64>,
    /// The `EDGE_CURVE` of every edge written.
    edges: BTreeMap<EdgeId, u64>,
    exact_faces: usize,
    fitted_faces: usize,
    fitted_edges: usize,
    /// The largest deviation of a fit measured.
    deviation: f64,
}

impl Writer {
    /// Adds a simple instance.
    fn add(&mut self, name: &str, parameters: Vec<Parameter>) -> u64 {
        self.file.push(Instance::simple(name, parameters))
    }

    /// Records the deviation of a fit.
    fn fitted(&mut self, deviation: f64) {
        self.deviation = larger_exact(
            self.deviation,
            deviation,
            "deviations of the fits of one file, the largest of which it reports; a tie changes nothing",
        );
    }

    /// A `CARTESIAN_POINT`.
    fn point(&mut self, p: Vec3) -> u64 {
        self.add("CARTESIAN_POINT", vec![text(""), reals([p.x, p.y, p.z])])
    }

    /// A `DIRECTION`.
    fn direction(&mut self, d: Vec3) -> u64 {
        self.add("DIRECTION", vec![text(""), reals([d.x, d.y, d.z])])
    }

    /// An `AXIS2_PLACEMENT_3D` at the origin of `frame` with its z and x axes, right-handed as STEP has it: for a
    /// mirrored frame the y axis turns around (see [`Writer::surface`] on what that does to the normal).
    fn placement(&mut self, frame: &Frame) -> u64 {
        let origin = self.point(frame.origin());
        let z = self.direction(frame.z());
        let x = self.direction(frame.x());
        self.add(
            "AXIS2_PLACEMENT_3D",
            vec![
                text(""),
                Parameter::Reference(origin),
                Parameter::Reference(z),
                Parameter::Reference(x),
            ],
        )
    }

    /// A `MANIFOLD_SOLID_BREP`, or a `BREP_WITH_VOIDS` for a solid with cavities.
    fn solid(&mut self, body: pm_topology::BodyRef<'_>, name: &str) -> Result<u64, StepWriteError> {
        let mut shells = body.shells();
        let outer = shells.next().expect("a solid has an outer shell");
        let outer = self.shell(outer, false)?;
        let mut voids = Vec::new();
        for cavity in shells {
            let closed = self.shell(cavity, true)?;
            voids.push(self.add(
                "ORIENTED_CLOSED_SHELL",
                vec![text(""), Parameter::Derived, Parameter::Reference(closed), flag(false)],
            ));
        }
        Ok(if voids.is_empty() {
            self.add("MANIFOLD_SOLID_BREP", vec![text(name), Parameter::Reference(outer)])
        } else {
            self.add(
                "BREP_WITH_VOIDS",
                vec![text(name), Parameter::Reference(outer), references(voids)],
            )
        })
    }

    /// A `CLOSED_SHELL` of the faces of `shell`; for a cavity (`void`) with every face turned, so that the shell points
    /// out of the cavity as the standard has the shell of a void before its orientation turns it.
    fn shell(&mut self, shell: ShellRef<'_>, void: bool) -> Result<u64, StepWriteError> {
        let mut faces = Vec::new();
        for face in shell.faces() {
            faces.push(self.face(face, void)?);
        }
        Ok(self.add("CLOSED_SHELL", vec![text(""), references(faces)]))
    }

    /// An `ADVANCED_FACE`: its loops as bounds, its surface and the sense of its normal against it; turned for a void.
    fn face(&mut self, face: FaceRef<'_>, void: bool) -> Result<u64, StepWriteError> {
        let mut bounds = Vec::new();
        for lp in face.loops() {
            let mut oriented = Vec::new();
            for lane in lp.lanes() {
                let edge = self.edge(lane.edge())?;
                let along = lane.direction() == Direction::Along;
                oriented.push(self.add(
                    "ORIENTED_EDGE",
                    vec![
                        text(""),
                        Parameter::Derived,
                        Parameter::Derived,
                        Parameter::Reference(edge),
                        flag(along),
                    ],
                ));
            }
            let edge_loop = self.add("EDGE_LOOP", vec![text(""), references(oriented)]);
            bounds.push(self.add(
                "FACE_BOUND",
                vec![text(""), Parameter::Reference(edge_loop), flag(!void)],
            ));
        }
        let (surface, agrees) = self.surface(face)?;
        if bounds.is_empty() {
            // A face that is a whole closed surface: a vertex loop at a point of it, which bounds nothing.
            let s = face.surface();
            let middle = s.principal_region(Box2::unbounded()).center();
            let point = self.point(s.eval(middle.x, middle.y));
            let vertex = self.add("VERTEX_POINT", vec![text(""), Parameter::Reference(point)]);
            let vertex_loop = self.add("VERTEX_LOOP", vec![text(""), Parameter::Reference(vertex)]);
            bounds.push(self.add(
                "FACE_BOUND",
                vec![text(""), Parameter::Reference(vertex_loop), flag(true)],
            ));
        }
        let same_sense = ((face.facing() == Facing::Outward) == agrees) != void;
        Ok(self.add(
            "ADVANCED_FACE",
            vec![
                text(""),
                references(bounds),
                Parameter::Reference(surface),
                flag(same_sense),
            ],
        ))
    }

    /// The `VERTEX_POINT` of a vertex, written at its first use.
    fn vertex(&mut self, vertex: VertexRef<'_>) -> u64 {
        if let Some(&known) = self.vertices.get(&vertex.id()) {
            return known;
        }
        let point = self.point(vertex.point());
        let written = self.add("VERTEX_POINT", vec![text(""), Parameter::Reference(point)]);
        self.vertices.insert(vertex.id(), written);
        written
    }

    /// The `EDGE_CURVE` of an edge, written at its first use: from its start vertex to its end vertex along its curve.
    /// A ring gets a vertex at its start, at both ends.
    fn edge(&mut self, edge: EdgeRef<'_>) -> Result<u64, StepWriteError> {
        if let Some(&known) = self.edges.get(&edge.id()) {
            return Ok(known);
        }
        let (start, end) = match (edge.start(), edge.end()) {
            (Some(start), Some(end)) => (self.vertex(start), self.vertex(end)),
            _ => {
                let point = self.point(edge.curve().eval(edge.t0()));
                let vertex = self.add("VERTEX_POINT", vec![text(""), Parameter::Reference(point)]);
                (vertex, vertex)
            }
        };
        let curve = self.curve(edge)?;
        let written = self.add(
            "EDGE_CURVE",
            vec![
                text(""),
                Parameter::Reference(start),
                Parameter::Reference(end),
                Parameter::Reference(curve),
                flag(true),
            ],
        );
        self.edges.insert(edge.id(), written);
        Ok(written)
    }

    /// The curve of an edge, with the parameter of the kernel's curve: exact where it has a form, fitted over the range
    /// of the edge otherwise (periodic where the edge closes and the curve repeats after its range).
    fn curve(&mut self, edge: EdgeRef<'_>) -> Result<u64, StepWriteError> {
        let (t0, t1) = (edge.t0(), edge.t1());
        match edge.curve() {
            Curve::Line(line) => {
                let origin = self.point(line.origin());
                let direction = self.direction(line.direction());
                let vector = self.add("VECTOR", vec![text(""), Parameter::Reference(direction), real(1.0)]);
                Ok(self.add(
                    "LINE",
                    vec![text(""), Parameter::Reference(origin), Parameter::Reference(vector)],
                ))
            }
            Curve::Circle(circle) => {
                let placement = self.placement(circle.frame());
                Ok(self.add(
                    "CIRCLE",
                    vec![text(""), Parameter::Reference(placement), real(circle.radius())],
                ))
            }
            Curve::Ellipse(ellipse) => {
                let placement = self.placement(ellipse.frame());
                Ok(self.add(
                    "ELLIPSE",
                    vec![
                        text(""),
                        Parameter::Reference(placement),
                        real(ellipse.major()),
                        real(ellipse.minor()),
                    ],
                ))
            }
            Curve::Nurbs(nurbs) if winds_not(nurbs) && within_knots(nurbs.knots(), t0, t1, end_speed(nurbs)) => {
                Ok(self.nurbs_curve(nurbs))
            }
            curve => {
                let closed = edge.start().map(|v| v.id()) == edge.end().map(|v| v.id())
                    && curve.repeat().is_some_and(|p| same_parameter(p, t1 - t0));
                let (fitted, deviation) = curve
                    .fitted(t0, t1, closed)
                    .map_err(|_| StepWriteError::Curve(edge.id()))?;
                self.fitted_edges += 1;
                self.fitted(deviation);
                Ok(self.nurbs_curve(&fitted))
            }
        }
    }

    /// A NURBS curve as a `B_SPLINE_CURVE_WITH_KNOTS`, rational as the complex instance with
    /// `RATIONAL_B_SPLINE_CURVE`; a periodic one in the closed, unclamped form.
    ///
    /// # Preconditions
    /// The curve does not wind.
    fn nurbs_curve(&mut self, nurbs: &NurbsCurve) -> u64 {
        let knots = nurbs.knots();
        let order = control_order(knots);
        let points: Vec<u64> = order.iter().map(|&i| self.point(nurbs.points()[i])).collect();
        let first_and_last = (nurbs.points().first(), nurbs.points().last());
        let closed = knots.is_periodic()
            || equal_exact(
                &first_and_last.0,
                &first_and_last.1,
                "the end points of a clamped curve as stored: it is closed where they are one point",
            );
        let (multiplicities, values) = knot_lists(knots);
        let degree = Parameter::Integer(knots.degree() as i64);
        let general = vec![degree, references(points), word("UNSPECIFIED"), flag(closed), word("U")];
        let own = vec![multiplicities, values, word("UNSPECIFIED")];
        if !nurbs.is_rational() {
            let mut parameters = vec![text("")];
            parameters.extend(general);
            parameters.extend(own);
            return self.add("B_SPLINE_CURVE_WITH_KNOTS", parameters);
        }
        let weights = reals(order.iter().map(|&i| nurbs.weights()[i]));
        self.file.push(Instance::complex(vec![
            ("BOUNDED_CURVE".to_string(), Vec::new()),
            ("B_SPLINE_CURVE".to_string(), general),
            ("B_SPLINE_CURVE_WITH_KNOTS".to_string(), own),
            ("CURVE".to_string(), Vec::new()),
            ("GEOMETRIC_REPRESENTATION_ITEM".to_string(), Vec::new()),
            ("RATIONAL_B_SPLINE_CURVE".to_string(), vec![weights]),
            ("REPRESENTATION_ITEM".to_string(), vec![text("")]),
        ]))
    }

    /// The surface of a face and whether its normal as STEP defines it is the kernel's: exact where it has a form,
    /// fitted over the region of the face otherwise.
    ///
    /// The analytic surfaces are placed by the right-handed frame with the kernel's origin, z and x axes. On a cylinder,
    /// a cone, a sphere and a torus the kernel's normal is σ times the outward normal of the formula of a right-handed
    /// frame, σ = −1 for a mirrored one ([`Frame::sigma`]), and STEP's is that outward normal; the frame of a plane is
    /// right-handed with z the normal in both. The inner sheet of a degenerate torus (a lemon, the kernel's negative
    /// major radius) has STEP's normal turned against the kernel's, as the reader takes it. B-splines, exact or
    /// fitted, have the kernel's parameters and so its normal S_u × S_v.
    fn surface(&mut self, face: FaceRef<'_>) -> Result<(u64, bool), StepWriteError> {
        let outward = |frame: &Frame| compare_exact(frame.sigma(), 0.0, "σ is ±1") == Ordering::Greater;
        let exact = match face.surface() {
            Surface::Plane(plane) => {
                let placement = self.placement(plane.frame());
                Some((self.add("PLANE", vec![text(""), Parameter::Reference(placement)]), true))
            }
            Surface::Cylinder(cylinder) => {
                let placement = self.placement(cylinder.frame());
                let entity = vec![text(""), Parameter::Reference(placement), real(cylinder.radius())];
                Some((self.add("CYLINDRICAL_SURFACE", entity), outward(cylinder.frame())))
            }
            Surface::Cone(cone) => {
                let placement = self.placement(cone.frame());
                let entity = vec![
                    text(""),
                    Parameter::Reference(placement),
                    real(cone.radius()),
                    real(cone.half_angle()),
                ];
                Some((self.add("CONICAL_SURFACE", entity), outward(cone.frame())))
            }
            Surface::Sphere(sphere) => {
                let placement = self.placement(sphere.frame());
                let entity = vec![text(""), Parameter::Reference(placement), real(sphere.radius())];
                Some((self.add("SPHERICAL_SURFACE", entity), outward(sphere.frame())))
            }
            Surface::Torus(torus) => {
                let placement = self.placement(torus.frame());
                let (major, minor) = (torus.major(), torus.minor());
                let lemon = compare_exact(major, 0.0, "the sign of a major radius as stored: a lemon is negative")
                    == Ordering::Less;
                let entity = if !torus.is_spindle() {
                    let parameters = vec![text(""), Parameter::Reference(placement), real(major), real(minor)];
                    self.add("TOROIDAL_SURFACE", parameters)
                } else {
                    let parameters = vec![
                        text(""),
                        Parameter::Reference(placement),
                        real(major.abs()),
                        real(minor),
                        flag(!lemon),
                    ];
                    self.add("DEGENERATE_TOROIDAL_SURFACE", parameters)
                };
                Some((entity, outward(torus.frame()) != lemon))
            }
            Surface::Nurbs(nurbs) => {
                let region = face_region(face);
                let speeds = face.surface().defined_speeds();
                let inside = within_knots(nurbs.u_knots(), region.min.x, region.max.x, speeds.x)
                    && within_knots(nurbs.v_knots(), region.min.y, region.max.y, speeds.y);
                inside.then(|| (self.nurbs_surface(nurbs), true))
            }
            Surface::Extrusion(extrusion) => {
                // In v as far as a fit would reach, the extrusion has no end there; in u within the profile's knots.
                let (region, heights) = (face_region(face), fit_region(face));
                let speed = match extrusion.profile() {
                    Curve::Nurbs(profile) => end_speed(profile),
                    _ => 0.0,
                };
                extrusion
                    .nurbs_between(heights.min.y, heights.max.y)
                    .filter(|nurbs| within_knots(nurbs.u_knots(), region.min.x, region.max.x, speed))
                    .map(|nurbs| (self.nurbs_surface(&nurbs), true))
            }
            Surface::Blend(_) | Surface::Sweep(_) | Surface::Loft(_) | Surface::GuidedLoft(_) => None,
        };
        if let Some(written) = exact {
            self.exact_faces += 1;
            return Ok(written);
        }
        let (fitted, deviation) = face
            .surface()
            .fitted(fit_region(face))
            .map_err(|_| StepWriteError::Surface(face.id()))?;
        self.fitted_faces += 1;
        self.fitted(deviation);
        Ok((self.nurbs_surface(&fitted), true))
    }

    /// A NURBS surface as a `B_SPLINE_SURFACE_WITH_KNOTS`, rational as the complex instance with
    /// `RATIONAL_B_SPLINE_SURFACE`; a periodic direction in the closed, unclamped form.
    fn nurbs_surface(&mut self, nurbs: &NurbsSurface) -> u64 {
        let (u_knots, v_knots) = (nurbs.u_knots(), nurbs.v_knots());
        let (rows, columns) = (control_order(u_knots), control_order(v_knots));
        let count_v = v_knots.count();
        let at = |i: usize, j: usize| i * count_v + j;
        let mut net = Vec::with_capacity(rows.len());
        for &i in &rows {
            let row: Vec<u64> = columns.iter().map(|&j| self.point(nurbs.points()[at(i, j)])).collect();
            net.push(references(row));
        }
        let side = |a: usize, b: usize| -> bool {
            equal_exact(
                &nurbs.points()[a],
                &nurbs.points()[b],
                "control points of a clamped side as stored: the surface closes where they are one point",
            )
        };
        let (count_u, last_u, last_v) = (u_knots.count(), u_knots.count() - 1, count_v - 1);
        let u_closed = u_knots.is_periodic() || (0..count_v).all(|j| side(at(0, j), at(last_u, j)));
        let v_closed = v_knots.is_periodic() || (0..count_u).all(|i| side(at(i, 0), at(i, last_v)));
        let (u_multiplicities, u_values) = knot_lists(u_knots);
        let (v_multiplicities, v_values) = knot_lists(v_knots);
        let general = vec![
            Parameter::Integer(u_knots.degree() as i64),
            Parameter::Integer(v_knots.degree() as i64),
            Parameter::List(net),
            word("UNSPECIFIED"),
            flag(u_closed),
            flag(v_closed),
            word("U"),
        ];
        let own = vec![
            u_multiplicities,
            v_multiplicities,
            u_values,
            v_values,
            word("UNSPECIFIED"),
        ];
        if !nurbs.is_rational() {
            let mut parameters = vec![text("")];
            parameters.extend(general);
            parameters.extend(own);
            return self.add("B_SPLINE_SURFACE_WITH_KNOTS", parameters);
        }
        let weights = Parameter::List(
            rows.iter()
                .map(|&i| reals(columns.iter().map(|&j| nurbs.weights()[at(i, j)])))
                .collect(),
        );
        self.file.push(Instance::complex(vec![
            ("BOUNDED_SURFACE".to_string(), Vec::new()),
            ("B_SPLINE_SURFACE".to_string(), general),
            ("B_SPLINE_SURFACE_WITH_KNOTS".to_string(), own),
            ("GEOMETRIC_REPRESENTATION_ITEM".to_string(), Vec::new()),
            ("RATIONAL_B_SPLINE_SURFACE".to_string(), vec![weights]),
            ("REPRESENTATION_ITEM".to_string(), vec![text("")]),
            ("SURFACE".to_string(), Vec::new()),
        ]))
    }

    /// The product that holds the solids `items`: application context and protocol, product with its definition and
    /// shape, the units and the uncertainty, and the shape representation of the solids with a placement at the origin.
    fn product(&mut self, mut items: Vec<u64>, name: &str, uncertainty: f64) {
        let application = self.add("APPLICATION_CONTEXT", vec![text("automotive design")]);
        self.add(
            "APPLICATION_PROTOCOL_DEFINITION",
            vec![
                text("international standard"),
                text("automotive_design"),
                Parameter::Integer(STEP_PROTOCOL_YEAR),
                Parameter::Reference(application),
            ],
        );
        let product_context = self.add(
            "PRODUCT_CONTEXT",
            vec![text(""), Parameter::Reference(application), text("mechanical")],
        );
        let product = self.add(
            "PRODUCT",
            vec![text(name), text(name), text(""), references([product_context])],
        );
        self.add(
            "PRODUCT_RELATED_PRODUCT_CATEGORY",
            vec![text("part"), Parameter::Unset, references([product])],
        );
        let formation = self.add(
            "PRODUCT_DEFINITION_FORMATION",
            vec![text(""), text(""), Parameter::Reference(product)],
        );
        let definition_context = self.add(
            "PRODUCT_DEFINITION_CONTEXT",
            vec![
                text("part definition"),
                Parameter::Reference(application),
                text("design"),
            ],
        );
        let definition = self.add(
            "PRODUCT_DEFINITION",
            vec![
                text("design"),
                text(""),
                Parameter::Reference(formation),
                Parameter::Reference(definition_context),
            ],
        );
        let shape = self.add(
            "PRODUCT_DEFINITION_SHAPE",
            vec![text(""), text(""), Parameter::Reference(definition)],
        );
        let unit = |entity: &str, prefix: Parameter, base: &str| {
            Instance::complex(vec![
                (entity.to_string(), Vec::new()),
                ("NAMED_UNIT".to_string(), vec![Parameter::Derived]),
                ("SI_UNIT".to_string(), vec![prefix, word(base)]),
            ])
        };
        let millimetre = self.file.push(unit("LENGTH_UNIT", word("MILLI"), "METRE"));
        let radian = self.file.push(unit("PLANE_ANGLE_UNIT", Parameter::Unset, "RADIAN"));
        let steradian = self.file.push(unit("SOLID_ANGLE_UNIT", Parameter::Unset, "STERADIAN"));
        let accuracy = self.add(
            "UNCERTAINTY_MEASURE_WITH_UNIT",
            vec![
                Parameter::Typed("LENGTH_MEASURE".to_string(), Box::new(real(uncertainty))),
                Parameter::Reference(millimetre),
                text("distance_accuracy_value"),
                text(""),
            ],
        );
        let context = self.file.push(Instance::complex(vec![
            (
                "GEOMETRIC_REPRESENTATION_CONTEXT".to_string(),
                vec![Parameter::Integer(3)],
            ),
            (
                "GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT".to_string(),
                vec![references([accuracy])],
            ),
            (
                "GLOBAL_UNIT_ASSIGNED_CONTEXT".to_string(),
                vec![references([millimetre, radian, steradian])],
            ),
            ("REPRESENTATION_CONTEXT".to_string(), vec![text(""), text("")]),
        ]));
        let origin = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("the axes of the world are not parallel");
        items.push(self.placement(&origin));
        let representation = self.add(
            "ADVANCED_BREP_SHAPE_REPRESENTATION",
            vec![text(""), references(items), Parameter::Reference(context)],
        );
        self.add(
            "SHAPE_DEFINITION_REPRESENTATION",
            vec![Parameter::Reference(shape), Parameter::Reference(representation)],
        );
    }
}

/// The year of the application protocol definition AP214 as its schema names it.
const STEP_PROTOCOL_YEAR: i64 = 2000;

/// Whether a NURBS curve does not wind: a curve that moves by its winding per period has no form in STEP.
fn winds_not(nurbs: &NurbsCurve) -> bool {
    compare_exact(
        nurbs.winding().length(),
        0.0,
        "the winding of a curve as stored: zero where it does not wind",
    ) == Ordering::Equal
}

/// The region of the parameter plane the loops of a face cover: the union of the boxes of the curves of its lanes; for a
/// face without loops the principal region of its surface.
fn face_region(face: FaceRef<'_>) -> Box2 {
    let region = face.lanes().fold(Box2::empty(), |b, lane| b.union(&lane.uv_box()));
    if region.is_empty() {
        face.surface().principal_region(Box2::unbounded())
    } else {
        region
    }
}

/// The region over which the surface of a face is fitted: the region of the face ([`face_region`]) cut to the domain of
/// the surface; one whole period from its start in a periodic direction where the region reaches a period, within the
/// parameter resolution.
///
/// Decision: no margin around the region. The edges of the face then lie on the border of the fitted surface, as they
/// lie on the border of a trimmed surface in every file. Rejected: a margin of a 64th of the width, which kept the
/// border free of the edges, but reached into the fold of a blend surface beside its band, where no regular fit
/// exists (the round over a hole keeping its rim, singular a 40th of a radian beyond its contact curve).
pub(crate) fn fit_region(face: FaceRef<'_>) -> Box2 {
    let surface = face.surface();
    let region = face_region(face);
    let (pu, pv) = surface.periods();
    let widen = |lo: f64, hi: f64, period: Option<f64>| -> (f64, f64) {
        match period.map(|p| (p, compare_parameters(hi - lo, p))) {
            Some((p, Comparison::Within | Comparison::Greater)) => (lo, lo + p),
            Some((_, Comparison::Less)) | None => (lo, hi),
        }
    };
    let (u0, u1) = widen(region.min.x, region.max.x, pu);
    let (v0, v1) = widen(region.min.y, region.max.y, pv);
    surface.domain(Box2::new(Vec2::new(u0, v0), Vec2::new(u1, v1))).range
}
