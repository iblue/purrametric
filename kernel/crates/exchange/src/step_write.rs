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
//!   orientation of the written surface against the kernel's; a face without loops (a whole sphere, apple or torus)
//!   gets a `VERTEX_LOOP` at each pole of its surface, or at a point of a surface without one (a ring torus), which
//!   bound nothing and make no vertex when read ([`whole_face_points`]).
//! - **Edges:** `EDGE_CURVE` from the start vertex to the end vertex along the curve (`same_sense` true: every curve
//!   is written with the parameter of the kernel's). A closed edge has its one vertex at both ends, as the standard
//!   writes it, also on a B-spline that closes without a period (the import takes such an edge over the whole range
//!   of the curve); a ring (an edge without vertices) gets a vertex at its start, so that it reads back as a closed
//!   edge with one vertex more than the body has. An edge a face runs through twice (a seam) is written twice, as the
//!   standard has a seam, where it closes the written surface: at the same parameter, up to whole periods, or the
//!   whole width of the range of its knots apart ([`closes_across`]).
//! - **A face that meets itself:** a face that runs through one of its edges twice where its written surface does not
//!   close is no manifold face of the standard: a reader takes every edge used twice for a closure of the surface, and
//!   an edge in two bounds of one face that does not close is a face meeting itself, with a lane at a parameter at which
//!   the other lane is not. The face of a torus of a cage whose rings close with a shift, cut along a line of cell edges
//!   into a band periodic along the line with both rims one ring edge, and the sides of a closed profile swept around a
//!   ring with a twist that turns each side onto its neighbour, are such faces. They are written as the two pieces their
//!   parameter rectangle falls into when cut along a line of the direction in which the surface closes, through the
//!   middle of the stretch across it that no loop reaches into ([`SeamCut`]): each piece has the loops of its side, which
//!   hold one lane of the edge each, and the new edge, the line itself, a closed curve of the written surface, which the
//!   pieces run through in opposite directions. Each piece has its own half of the written surface, the surface
//!   restricted to the range of the face on its side of the line ([`SeamCut::halves`]), so that the edge the face ran
//!   through twice lies on one rim of each half, where a reader looks for it; the new edge is a ring
//!   edge with a vertex at the start of the range of the face, one `EDGE_CURVE` more than the solid has, and
//!   [`WrittenStep::cut_faces`] names the faces cut. A face whose written surface is periodic in neither direction or
//!   in both, whose loops reach into each other across every line, or whose pieces do not close along the line, is
//!   refused ([`StepWriteError::Seam`]).
//! - **Check:** every face as written is checked against the kernel's ([`Writer::check`]): its surface is fitted over
//!   the range of its layout, the copy of the parameter plane in which its loops bound it together; every lane lies
//!   inside the patch written; the gap between every written edge and the written surfaces of its faces is measured,
//!   and the uncertainty the file states covers it. A face that fails is refused, never written wrong.
//! - **Exact:** planes, cylinders, cones, spheres, tori (an apple or a lemon as `DEGENERATE_TOROIDAL_SURFACE`), lines,
//!   circles and ellipses as their entities; the kernel's NURBS curves and surfaces as B-splines with their knots,
//!   control points and weights (periodic ones in the closed, unclamped form), where the edge or the face lies within
//!   the range of their knots, a face up to the tolerance of its edges; an extrusion of a NURBS profile as the B-spline
//!   surface it is ([`ExtrusionSurface::nurbs_between`]). No `SURFACE_OF_LINEAR_EXTRUSION` and no surface of revolution
//!   is written.
//! - **Approximated:** every other surface (blend, sweep, loft, guided loft, the extrusion of a conic or of a curve on
//!   a surface, a NURBS surface used beyond its knots) by the bicubic fit of the geometric algorithms over the region
//!   of its face ([`GeometricAlgorithmsSurface::fitted`]), and every other curve (a curve on a surface, a NURBS curve
//!   used beyond its knots) by the cubic fit ([`GeometricAlgorithmsCurve::fitted`]). Where the surface is not regular
//!   over the whole rectangle around the face in its parameter plane (a round folds beyond a slanted end of its face),
//!   a face of four sides gets the fit between them ([`GeometricAlgorithmsSurface::fitted_between`]). A surface lies within the linear
//!   resolution of the kernel's everywhere ([`SURFACE_ACCURACY`] at its places of measurement), as a face and its edge
//!   do; a curve within [`FIT_TRUE_ACCURACY`](pm_geometry::FIT_TRUE_ACCURACY), about a tenth of it.
//! - **Units and accuracy:** millimetres, radians and steradians; the uncertainty of the context is the largest gap the
//!   file can have between an edge and its faces ([`WrittenStep::uncertainty`]).
//! - **Header:** the file name and the time stamp of the caller (the kernel has no clock), the schema of AP214
//!   (`AUTOMOTIVE_DESIGN`). Colours and other presentation, product manufacturing information and tessellated
//!   geometry are not written.
//!
//! Determinism: the instances are numbered in the order of the bodies as given, their shells, faces, loops and lanes,
//! each edge and vertex at its first use (maps by ID, ordered); reals are written with the shortest digits that read
//! back to the same number ([`Part21::to_text`]).

use std::cmp::Ordering;
use std::collections::{BTreeMap, BTreeSet};
use std::sync::Arc;

use pm_face_algorithms::prelude::*;
use pm_geometric_algorithms::prelude::*;
use pm_geometry::{
    Curve, CurveEval, FIT_BETWEEN_PLACES, FIT_SAMPLES_PER_SPAN, Frame, KnotVector, NurbsCurve, NurbsSurface, PCurve,
    PCurveEval, ParameterAxis, SQUARE_SIDES, SidePiece, SidesMap, Surface, SurfaceEval,
};
use pm_numerics::{
    Box2, Comparison, LINEAR_RESOLUTION, Range, Vec2, Vec3, clamp_exact, compare_exact, compare_parameters,
    compare_with_tolerance, equal_exact, exceeds_local_tolerance, larger_exact, larger_tolerance, largest_tolerance,
    parameter_resolution_at, parameter_step, part_bounds, same_parameter, smaller_exact,
};
use pm_oriented_geometry::UvLayout;
use pm_oriented_geometry::prelude::*;
use pm_topology::{
    BodyId, BodyKind, Direction, EdgeId, EdgeRef, FaceId, FaceRef, Facing, LaneId, LaneRef, LoopRef, ShellRef,
    VertexId, VertexRef, World,
};

use crate::part21::{Instance, Parameter, Part21};
use crate::{ExchangeBody, ORIGINATING_SYSTEM};

/// The schema the file declares: AP214, the automotive design, in the form of its international standard (see the
/// module on the choice).
pub const STEP_SCHEMA: &str = "AUTOMOTIVE_DESIGN { 1 0 10303 214 1 1 1 1 }";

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
    /// A lane of the face leaves the patch of the surface written for it: the file would not hold the face.
    Region(FaceId),
    /// The edge as written lies farther from the surface written for one of its faces than the largest local
    /// tolerance allows a file to state.
    Gap(EdgeId),
    /// The face runs through one of its edges twice at places that do not close its written surface and cannot be
    /// written as the two pieces it is cut into along a line of the direction in which the surface closes (see the
    /// module): its surface is periodic in neither direction or in both, its loops reach into each other across every
    /// such line, its pieces do not close along it, or the surface has no line there. The writer refuses it rather than
    /// writing a seam a reader takes for a closure of the surface.
    Seam(FaceId),
}

/// Places per span of a written curve at which [`Writer::check`] measures the gap of an edge to the surface of its
/// face: twice as many as a fit measures itself at ([`pm_geometry::FIT_SAMPLES_PER_SPAN`]), so that the check falls
/// between the places of the fits as well.
const CHECK_PLACES_PER_SPAN: usize = 2 * FIT_SAMPLES_PER_SPAN;

/// The largest deviation of a written surface from the kernel's at the places at which its fit measures, in mm: with
/// what a fit may deviate more between them ([`FIT_BETWEEN_PLACES`]), the written surface lies within the linear
/// resolution of the kernel's.
///
/// No finer: the kernel tells nothing apart below the linear resolution, the file states the gap between its edges and
/// its surfaces, and the points of a fit whose surface has jumps of its curvature grow with the accuracy in both
/// directions ([`NurbsSurface::fit_within`]).
const SURFACE_ACCURACY: f64 = LINEAR_RESOLUTION / FIT_BETWEEN_PLACES;

/// The factor between what the check measures at places along an edge and what holds between them: the ratio of the true
/// deviation of a fit to the one measured at its places ([`FIT_BETWEEN_PLACES`]), as the gap between the places of the
/// check may exceed the one at them by as much. The distance of the end of an edge from its vertex is measured at one
/// place and has no between: it takes no margin. Nor does the gap the edge has in the kernel, which its tolerance
/// bounds all along it ([`Writer::check`]).
const GAP_MARGIN: f64 = FIT_BETWEEN_PLACES;

/// The largest of a kind of gaps in one file, and the edge it lies at.
///
/// Invariant: `edge` is none exactly where nothing was measured, and then `value` is 0.
#[derive(Clone, Copy, Debug)]
struct LargestGap {
    value: f64,
    edge: Option<EdgeId>,
}

impl LargestGap {
    /// Nothing measured.
    const NONE: LargestGap = LargestGap { value: 0.0, edge: None };

    /// The largest of this gap and `gap` at `edge`; a tie keeps this one.
    fn with(self, edge: EdgeId, gap: f64) -> LargestGap {
        let wider = compare_exact(
            gap,
            self.value,
            "gaps in one file, the largest of which it states; a tie keeps the first",
        ) == Ordering::Greater;
        if wider {
            LargestGap {
                value: gap,
                edge: Some(edge),
            }
        } else {
            self
        }
    }

    /// The larger of two gaps; a tie keeps the first.
    fn larger(self, other: LargestGap) -> LargestGap {
        match other.edge {
            Some(edge) => self.with(edge, other.value),
            None => self,
        }
    }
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
    /// The uncertainty the file states, in mm: the largest of the tolerance of an edge or a vertex of the solids, the
    /// gap that no place along a written edge exceeds against the written surface of one of its faces, and the distance
    /// of the end of a written edge from its vertex.
    pub uncertainty: f64,
    /// The faces written as two pieces ([`SeamCut`]), in the order they were written: each is two faces of the file
    /// and one edge more than the solid has, with a vertex.
    pub cut_faces: Vec<FaceId>,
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
/// and [`StepWriteError::Curve`] where a fit does not converge, [`StepWriteError::Seam`] for a face that runs through
/// an edge twice without its surface closing there and cannot be cut ([`SeamCut`]),
/// [`StepWriteError::Region`] where a face leaves its written patch and [`StepWriteError::Gap`] where an
/// edge lies farther from its written surface than a tolerance may be.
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
/// use pm_exchange::{ExchangeBody, StepHeader, read_step, write_step};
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
/// #     let spec = BoundarySpec { vertices: p.to_vec(), edges, solids: vec![BoundarySolid { shells: vec![faces] }], sheets: Vec::new() };
/// #     let name = |_| Some(Name::numbered(None, Token::Body, 1));
/// #     world.import_bodies(&spec, name).expect("a tetrahedron")[0]
/// # }
/// let mut world = World::new();
/// let body = tetrahedron(&mut world);
/// let header = StepHeader { file_name: "corner.step", time_stamp: "2026-11-14T12:00:00", product: "corner" };
/// let written = write_step(&world, &[ExchangeBody { body, name: "Corner" }], &header).expect("plane faces");
/// assert_eq!((written.exact_faces, written.fitted_faces), (4, 0));
/// // Read back: one solid with the four faces.
/// let mut again = World::new();
/// let name = |_| Some(Name::numbered(None, Token::Body, 1));
/// let bodies = read_step(written.text.as_bytes(), &mut again, name).expect("reads back");
/// assert_eq!(again.body(bodies[0]).faces().count(), 4);
/// ```
pub fn write_step(
    world: &World,
    bodies: &[ExchangeBody<'_>],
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
        curves: BTreeMap::new(),
        exact_faces: 0,
        fitted_faces: 0,
        fitted_edges: 0,
        deviation: 0.0,
        gap: LargestGap::NONE,
        vertex_gap: LargestGap::NONE,
        cut_faces: Vec::new(),
    };
    let mut items = Vec::with_capacity(bodies.len() + 1);
    for b in bodies {
        items.push(writer.solid(world.body(b.body), b.name)?);
    }
    let tolerance = largest_tolerance(bodies.iter().map(|b| world.body(b.body).largest_tolerance()));
    let gap = writer.gap.larger(writer.vertex_gap);
    if let Some(edge) = gap.edge
        && exceeds_local_tolerance(gap.value)
    {
        return Err(StepWriteError::Gap(edge));
    }
    let uncertainty = larger_tolerance(tolerance, gap.value);
    writer.product(items, header.product, uncertainty);
    Ok(WrittenStep {
        text: writer.file.to_text(&header_section(header)),
        exact_faces: writer.exact_faces,
        fitted_faces: writer.fitted_faces,
        fitted_edges: writer.fitted_edges,
        deviation: writer.deviation,
        cut_faces: writer.cut_faces,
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

/// Whether the two places `a` and `b` of one point of the written surface `surface`, the parameters of the two lanes of
/// a seam at one place of its edge, lie across a closure of the surface, as a reader takes a seam: in each direction
/// either at the same parameter (up to whole periods of a periodic direction) or the whole width of the range of the
/// knots apart (the two ends of a patch that closes there, e.g. a closed spline that is not periodic, extruded), within
/// the change of the parameter that covers `reach` at the speed of the surface at `a`.
///
/// # Cost
/// One evaluation of the first derivatives.
fn closes_across(surface: &Surface, a: Vec2, b: Vec2, reach: f64) -> bool {
    let d = surface.derivatives(a.x, a.y, 1);
    let offset = surface.unrolled(b, a) - a;
    let widths = surface.defined_widths();
    let closes = |offset: f64, width: f64, speed: f64| {
        let Some(tolerance) = parameter_step(reach, speed) else {
            // At a standstill, a pole, every change stays at the point.
            return true;
        };
        let at = |target: f64| compare_with_tolerance(offset.abs(), target, tolerance) == Comparison::Within;
        at(0.0) || (width.is_finite() && at(width))
    };
    closes(offset.x, widths.x, d.at(1, 0).length()) && closes(offset.y, widths.y, d.at(0, 1).length())
}

/// Whether every edge a face runs through twice closes the surface written for it, as the standard has a seam
/// ([`closes_across`]), among the loops of one piece (`piece_of` per loop of the face, in their order): the places of
/// the middles of the lanes of the edge in the layout of the face, one lane of the piece against the next.
///
/// # Cost
/// One evaluation of the curve in the parameter plane per lane, and one of the first derivatives of the surface per
/// lane that follows another of its edge.
fn seams_close(face: FaceRef<'_>, layout: &UvLayout, written: &Surface, piece_of: &[usize]) -> bool {
    let mut first: BTreeMap<(usize, EdgeId), Vec2> = BTreeMap::new();
    for ((lp, &shift), &piece) in face.loops().zip(&layout.shifts).zip(piece_of) {
        for lane in lp.lanes() {
            let edge = lane.edge();
            let middle = lane.pcurve().eval((edge.t0() + edge.t1()) / 2.0) + shift;
            match first.get(&(piece, edge.id())) {
                Some(&before) if !closes_across(written, before, middle, 2.0 * edge.tolerance()) => return false,
                Some(_) => {}
                None => {
                    first.insert((piece, edge.id()), middle);
                }
            }
        }
    }
    true
}

/// How a face that runs through an edge twice without its surface closing there is cut into two pieces (see the
/// module): along a line of the direction in which the written surface is periodic, in the middle of the widest stretch
/// across it that no loop of the face reaches into. The two lanes of the edge lie in different pieces, each of which
/// has the loops of its side and the one new edge, the line itself, a closed curve of the written surface.
///
/// Invariant: `piece_of` has an entry, 0 or 1, for every loop of the face, in the order of its loops, and both pieces
/// have a loop; no loop reaches across the line; the surface is periodic along `along` and not across it. Established
/// by [`seam_cut`].
#[derive(Clone, Debug, PartialEq)]
struct SeamCut {
    /// The direction of the line: the one in which the written surface is periodic.
    along: ParameterAxis,
    /// The parameter of the line across that direction.
    at: f64,
    /// Where the new edge starts along the line: the start of the range of the face there.
    start: f64,
    /// The piece of every loop: 0 on the side of the smaller parameter across the line, 1 on the other.
    piece_of: Vec<usize>,
    /// Whether the loop of the new edge runs along the rising parameter of the line, per piece: against the sum of the
    /// windings of its other loops along the line, so that the pieces close.
    runs_along: [bool; 2],
}

impl SeamCut {
    /// The two halves of the written surface, one per piece: the surface restricted across the line to the range of the
    /// face on each side of it ([`NurbsSurface::restricted`]), the same points at the same parameters, periodic along
    /// the line as it was. Each piece has its own half, so that the edge the face runs through twice, which lies on
    /// both rims of the range of the face, lies on one rim of each half, where a reader finds it.
    ///
    /// # Errors
    /// [`StepWriteError::Seam`] where the written surface is no B-spline (a surface written as its entity has no
    /// halves) or a half cannot be proven regular.
    ///
    /// # Cost
    /// The restriction of the control points along the line, twice.
    fn halves(
        &self,
        face: FaceRef<'_>,
        layout: &UvLayout,
        written: &Surface,
    ) -> Result<[NurbsSurface; 2], StepWriteError> {
        let fail = || StepWriteError::Seam(face.id());
        let Surface::Nurbs(nurbs) = written else {
            return Err(fail());
        };
        let across = self.along.other();
        let ((lo, hi), (k0, k1)) = match across {
            ParameterAxis::U => ((layout.range.min.x, layout.range.max.x), nurbs.u_knots().range()),
            ParameterAxis::V => ((layout.range.min.y, layout.range.max.y), nurbs.v_knots().range()),
        };
        // The range of the face lies within the knots up to its reach ([`within_knots`], [`boundary_reach`]).
        let lo = larger_exact(
            lo,
            k0,
            "the start of the face against the start of the knots, both parameters",
        );
        let hi = smaller_exact(
            hi,
            k1,
            "the end of the face against the end of the knots, both parameters",
        );
        let half = |from: f64, to: f64| nurbs.restricted(across, from, to).map_err(|_| fail());
        Ok([half(lo, self.at)?, half(self.at, hi)?])
    }
}

/// The cut of `face` where it runs through an edge twice without the surface `written` closing there ([`SeamCut`]);
/// none where every seam closes.
///
/// # Parameters
/// - `face`: the face.
/// - `layout`: its layout in the parameter plane.
/// - `written`: the surface written for it, with the kernel's parameters.
///
/// # Errors
/// [`StepWriteError::Seam`] where the written surface is periodic in neither direction or in both (the direction of
/// the line is open), where no stretch across the line is free of loops (every loop reaches into every other's), where
/// the pieces do not close along the line (the windings of a piece along it add up to nothing) and where the surface
/// has no line there.
///
/// # Cost
/// A box of every lane of the face and the check of its seams.
fn seam_cut(face: FaceRef<'_>, layout: &UvLayout, written: &Surface) -> Result<Option<SeamCut>, StepWriteError> {
    let loops: Vec<LoopRef<'_>> = face.loops().collect();
    if seams_close(face, layout, written, &vec![0; loops.len()]) {
        return Ok(None);
    }
    let fail = || StepWriteError::Seam(face.id());
    let along = match written.periods() {
        (None, Some(_)) => ParameterAxis::V,
        (Some(_), None) => ParameterAxis::U,
        (None, None) | (Some(_), Some(_)) => return Err(fail()),
    };
    let across = along.other();
    let coordinate = |p: Vec2, axis: ParameterAxis| match axis {
        ParameterAxis::U => p.x,
        ParameterAxis::V => p.y,
    };
    // Where each loop reaches across the line, and the loops by it, the lowest first.
    let reach: Vec<Range> = loops
        .iter()
        .zip(&layout.shifts)
        .map(|(lp, &shift)| {
            let ends = lp.lanes().flat_map(|lane| {
                let b = lane.pcurve().bounding_box(lane.edge().t0(), lane.edge().t1());
                [coordinate(b.min + shift, across), coordinate(b.max + shift, across)]
            });
            Range::hull(ends).expect("a loop has a lane")
        })
        .collect();
    let mut order: Vec<usize> = (0..loops.len()).collect();
    order.sort_by(|&a, &b| {
        compare_exact(
            reach[a].lo(),
            reach[b].lo(),
            "where loops begin across the line, sorted exactly: a tolerance would not be transitive",
        )
    });
    // The widest stretch between the loops before it and those after it.
    let mut widest: Option<(f64, f64)> = None;
    let mut covered = f64::NEG_INFINITY;
    for (k, &i) in order.iter().enumerate() {
        if k > 0 && compare_parameters(reach[i].lo(), covered) == Comparison::Greater {
            let width = reach[i].lo() - covered;
            let better = widest.is_none_or(|(w, _)| {
                compare_exact(
                    width,
                    w,
                    "widths of the stretches between loops, the widest of which holds the cut",
                ) == Ordering::Greater
            });
            if better {
                widest = Some((width, (covered + reach[i].lo()) / 2.0));
            }
        }
        covered = larger_exact(
            covered,
            reach[i].hi(),
            "where the loops so far end across the line; a tie changes nothing",
        );
    }
    let (_, at) = widest.ok_or_else(fail)?;
    let piece_of: Vec<usize> = reach
        .iter()
        .map(
            |r| match compare_exact(r.hi(), at, "the end of a loop against the line: none reaches across it") {
                Ordering::Less => 0,
                Ordering::Equal | Ordering::Greater => 1,
            },
        )
        .collect();
    // The new edge closes each piece along the line: against what its loops wind.
    let mut runs_along = [false; 2];
    for (side, runs) in runs_along.iter_mut().enumerate() {
        let winding: i32 = loops
            .iter()
            .zip(&piece_of)
            .filter(|&(_, &piece)| piece == side)
            .map(|(lp, _)| {
                let (u, v) = lp.winding();
                match along {
                    ParameterAxis::U => u,
                    ParameterAxis::V => v,
                }
            })
            .sum();
        if winding == 0 {
            return Err(fail());
        }
        *runs = winding < 0;
    }
    Ok(Some(SeamCut {
        along,
        at,
        start: coordinate(layout.range.min, along),
        piece_of,
        runs_along,
    }))
}

/// Whether the range [lo, hi] of an edge or a face lies within the range of the knots of a direction: a periodic
/// direction holds every range, an open one its own, up to the parameter that a step of `reach` in space takes at
/// `speed`, the largest speed of the spline at the ends of its knots in that direction (at least the parameter
/// resolution). Within that, the edge or the boundary of the face lies within `reach` of the spline as written, which
/// ends at its knots; the boxes of curves in parameter planes are conservative and reach beyond a range they end on by
/// a few parameter resolutions.
///
/// # Parameters
/// - `reach`: how far beyond the end of the spline the range may lie, in mm: the linear resolution for a curve,
///   [`boundary_reach`] for a surface.
fn within_knots(knots: &KnotVector, lo: f64, hi: f64, speed: f64, reach: f64) -> bool {
    if knots.is_periodic() {
        return true;
    }
    let (k0, k1) = knots.range();
    let step = |k: f64| {
        let resolution = parameter_resolution_at(k);
        // The larger of the two bounds; at the speed where they agree either one.
        let slow = compare_exact(
            speed * resolution,
            reach,
            "a step of the parameter resolution in space against the reach: the bounds agree at a tie",
        ) == Ordering::Less;
        let moves = compare_exact(speed, 0.0, "a speed as measured: a standstill bounds no step") == Ordering::Greater;
        if slow && moves { reach / speed } else { resolution }
    };
    let after_start = match compare_with_tolerance(lo, k0, step(k0)) {
        Comparison::Greater | Comparison::Within => true,
        Comparison::Less => false,
    };
    let before_end = match compare_with_tolerance(hi, k1, step(k1)) {
        Comparison::Less | Comparison::Within => true,
        Comparison::Greater => false,
    };
    after_start && before_end
}

/// How far beyond the end of its surface a face may reach and still be written with it, in mm: the largest tolerance of
/// its edges, at least the linear resolution. An edge lies on the faces beside it within its tolerance, so a surface
/// that ends that close before it still holds the edge, and the gap is measured to where the written surface ends
/// ([`Writer::check`]). A fit would replace the surface by another one for less than the edge may miss.
///
/// # Cost
/// The tolerances of the edges of the face.
fn boundary_reach(face: FaceRef<'_>) -> f64 {
    larger_tolerance(
        largest_tolerance(face.lanes().map(|lane| lane.edge().tolerance())),
        LINEAR_RESOLUTION,
    )
}

/// `t` as a parameter of a spline that ends at its knots: the nearest end for one beyond them, `t` itself in a periodic
/// direction.
fn on_knots(knots: &KnotVector, t: f64) -> f64 {
    if knots.is_periodic() {
        return t;
    }
    let (k0, k1) = knots.range();
    clamp_exact(
        t,
        k0,
        k1,
        "a parameter against the ends of the spline as written, beyond which it has no point",
    )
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

/// The surface planned for a face ([`Writer::planned_surface`]).
///
/// Invariant: `surface` is a plane, a cylinder, a cone, a sphere, a torus or a B-spline; `lanes`, where given, has a
/// curve for every lane of the face, and no edge has two of them. Established by [`Writer::planned_surface`].
struct PlannedSurface {
    /// The surface as written.
    surface: Surface,
    /// Whether its normal is that of the surface of the face.
    agrees: bool,
    /// Where it has other parameters than the surface of the face, the curve of every lane in them, at the parameters
    /// of its edge; none where a lane runs along its own curve, moved as the layout of the face moves its loop.
    lanes: Option<BTreeMap<LaneId, PCurve>>,
}

impl PlannedSurface {
    /// A surface with the parameters of the surface of the face.
    fn of_face(surface: Surface, agrees: bool) -> PlannedSurface {
        PlannedSurface {
            surface,
            agrees,
            lanes: None,
        }
    }

    /// The surface of a face fitted between its four sides over the unit square
    /// ([`GeometricAlgorithmsSurface::fitted_between`]), with the largest deviation measured. None for a face without
    /// four sides of lanes, one that runs through an edge twice, and where that fit does not converge either.
    ///
    /// # Cost
    /// That of the fit.
    fn between_sides(face: FaceRef<'_>) -> Option<(PlannedSurface, f64)> {
        let lanes = face.side_lanes();
        let edges: BTreeSet<EdgeId> = face.lanes().map(|lane| lane.edge().id()).collect();
        if edges.len() != lanes.iter().map(Vec::len).sum::<usize>() {
            return None;
        }
        let sides: [Vec<SidePiece>; SQUARE_SIDES] = face.sides().ok()?.try_into().ok()?;
        let map = SidesMap::new(face.surface(), sides).ok()?;
        let (fitted, deviation) = face.surface().fitted_between(&map, SURFACE_ACCURACY).ok()?;
        let carried = lanes.iter().enumerate().flat_map(|(side, lanes)| {
            let map = &map;
            let along = lanes.iter().enumerate();
            along.map(move |(piece, &lane)| (lane, map.carried(side, piece)))
        });
        let planned = PlannedSurface {
            surface: Surface::Nurbs(Arc::new(fitted)),
            agrees: map.keeps_orientation(),
            lanes: Some(carried.collect()),
        };
        Some((planned, deviation))
    }

    /// The point in the parameters of the written surface of `lane`, whose loop the layout of its face moves by
    /// `shift`, at the parameter `t` of its edge.
    fn place(&self, lane: LaneRef<'_>, shift: Vec2, t: f64) -> Vec2 {
        match &self.lanes {
            Some(lanes) => lanes[&lane.id()].eval(t),
            None => lane.pcurve().eval(t) + shift,
        }
    }
}

/// The writer of the instances of one file.
struct Writer {
    file: Part21,
    /// The `VERTEX_POINT` of every vertex written.
    vertices: BTreeMap<VertexId, u64>,
    /// The `EDGE_CURVE` of every edge written.
    edges: BTreeMap<EdgeId, u64>,
    /// The curve written for every edge written, with the parameter of the kernel's.
    curves: BTreeMap<EdgeId, Curve>,
    exact_faces: usize,
    fitted_faces: usize,
    fitted_edges: usize,
    /// The largest deviation of a fit measured.
    deviation: f64,
    /// The largest gap of a written edge against the written surface of one of its faces, which no place along the edge
    /// exceeds ([`Writer::check`]).
    gap: LargestGap,
    /// The largest distance of the end of a written edge from its vertex ([`Writer::check`]).
    vertex_gap: LargestGap,
    /// The faces written as two pieces.
    cut_faces: Vec<FaceId>,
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
    /// mirrored frame the y axis turns around (see [`Writer::planned_surface`] on what that does to the normal).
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
            faces.extend(self.faces(face, void)?);
        }
        Ok(self.add("CLOSED_SHELL", vec![text(""), references(faces)]))
    }

    /// The `ADVANCED_FACE` of a face: its loops as bounds, its surface and the sense of its normal against it; turned
    /// for a void. One face, or the two pieces it is cut into where it runs through an edge twice without its written
    /// surface closing there (see the module and [`SeamCut`]): each piece has its half of the surface, the loops of its
    /// side of the cut and the one new edge, which the two pieces run through in opposite directions.
    ///
    /// # Errors
    /// Those of [`Writer::edge`], [`Writer::planned_surface`], [`seam_cut`], [`SeamCut::halves`], [`Writer::check`] and
    /// [`Writer::ring_edge`].
    fn faces(&mut self, face: FaceRef<'_>, void: bool) -> Result<Vec<u64>, StepWriteError> {
        let mut bounds = Vec::new();
        for lp in face.loops() {
            let mut oriented = Vec::new();
            for lane in lp.lanes() {
                let edge = self.edge(lane.edge())?;
                let along = lane.direction() == Direction::Along;
                oriented.push(self.oriented_edge(edge, along));
            }
            bounds.push(self.bound(oriented, void));
        }
        let layout = face.uv_layout();
        let planned = self.planned_surface(face, layout.range)?;
        let written = &planned.surface;
        let cut = seam_cut(face, &layout, written)?;
        let piece_of: Vec<usize> = match &cut {
            None => vec![0; bounds.len()],
            Some(cut) => cut.piece_of.clone(),
        };
        self.check(face, &layout, &planned, &piece_of)?;
        // The bounds and the surface of every piece: the face itself, or its two halves.
        let pieces: Vec<(Vec<u64>, u64)> = match cut {
            None => {
                let surface = self.surface_instance(written);
                if bounds.is_empty() {
                    // A face that is a whole closed surface: a vertex loop at each of its singular points, which bound
                    // nothing and close it there; without one, at a point of it.
                    for point in whole_face_points(face.surface()) {
                        let point = self.point(point);
                        let vertex = self.add("VERTEX_POINT", vec![text(""), Parameter::Reference(point)]);
                        let vertex_loop = self.add("VERTEX_LOOP", vec![text(""), Parameter::Reference(vertex)]);
                        bounds.push(self.add(
                            "FACE_BOUND",
                            vec![text(""), Parameter::Reference(vertex_loop), flag(true)],
                        ));
                    }
                }
                vec![(bounds, surface)]
            }
            Some(cut) => {
                self.cut_faces.push(face.id());
                let halves = cut.halves(face, &layout, written)?;
                let edge = self.ring_edge(face, written, &cut)?;
                let mut pieces = Vec::with_capacity(2);
                for (side, half) in halves.iter().enumerate() {
                    let mut piece: Vec<u64> = bounds
                        .iter()
                        .zip(&cut.piece_of)
                        .filter(|&(_, &s)| s == side)
                        .map(|(&bound, _)| bound)
                        .collect();
                    let oriented = self.oriented_edge(edge, cut.runs_along[side]);
                    piece.push(self.bound(vec![oriented], void));
                    pieces.push((piece, self.nurbs_surface(half)));
                }
                pieces
            }
        };
        let same_sense = ((face.facing() == Facing::Outward) == planned.agrees) != void;
        Ok(pieces
            .into_iter()
            .map(|(bounds, surface)| {
                self.add(
                    "ADVANCED_FACE",
                    vec![
                        text(""),
                        references(bounds),
                        Parameter::Reference(surface),
                        flag(same_sense),
                    ],
                )
            })
            .collect())
    }

    /// An `ORIENTED_EDGE` of the `EDGE_CURVE` `edge`, along it or against it.
    fn oriented_edge(&mut self, edge: u64, along: bool) -> u64 {
        self.add(
            "ORIENTED_EDGE",
            vec![
                text(""),
                Parameter::Derived,
                Parameter::Derived,
                Parameter::Reference(edge),
                flag(along),
            ],
        )
    }

    /// A `FACE_BOUND` of the `EDGE_LOOP` of `oriented` edges, a bound of the face itself (of a void turned).
    fn bound(&mut self, oriented: Vec<u64>, void: bool) -> u64 {
        let edge_loop = self.add("EDGE_LOOP", vec![text(""), references(oriented)]);
        self.add(
            "FACE_BOUND",
            vec![text(""), Parameter::Reference(edge_loop), flag(!void)],
        )
    }

    /// The `EDGE_CURVE` of the new edge of a face cut by `cut` ([`SeamCut`]): the line of the cut on the written surface
    /// `written` as the closed curve it is, from a vertex at its start to the same vertex, one period of the surface
    /// along the line from the start of the range of the face.
    ///
    /// # Errors
    /// [`StepWriteError::Seam`] where the surface has no such line or it is no curve with a form in the file (a
    /// B-spline that does not wind).
    fn ring_edge(&mut self, face: FaceRef<'_>, written: &Surface, cut: &SeamCut) -> Result<u64, StepWriteError> {
        let fail = StepWriteError::Seam(face.id());
        let line = written.parameter_line(cut.along, cut.at).ok_or_else(|| fail.clone())?;
        let (start, period) = (cut.start, line.period().ok_or_else(|| fail.clone())?);
        let Curve::Nurbs(nurbs) = &line else {
            return Err(fail);
        };
        if !(winds_not(nurbs)
            && within_knots(
                nurbs.knots(),
                start,
                start + period,
                end_speed(nurbs),
                LINEAR_RESOLUTION,
            ))
        {
            return Err(fail);
        }
        let point = self.point(line.eval(start));
        let vertex = self.add("VERTEX_POINT", vec![text(""), Parameter::Reference(point)]);
        let curve = self.nurbs_curve(nurbs);
        Ok(self.add(
            "EDGE_CURVE",
            vec![
                text(""),
                Parameter::Reference(vertex),
                Parameter::Reference(vertex),
                Parameter::Reference(curve),
                flag(true),
            ],
        ))
    }

    /// Checks the face as written against the kernel's and measures how far its written edges lie from its written
    /// surface: at [`CHECK_PLACES_PER_SPAN`] places per span of the written curve of every lane, the point of the
    /// written curve against the point of the written surface at the parameters of the lane in the layout of the face,
    /// which must lie inside the written patch, and the vertices at the ends against the curve. The largest gap of
    /// each kind is one of the file ([`Writer::gap`], [`Writer::vertex_gap`]), from which its uncertainty follows.
    ///
    /// Between the places a gap along an edge is bounded twice, and the smaller bound holds: by the largest distance
    /// measured times [`GAP_MARGIN`]; and by the tolerance of the edge, within which its curve lies on the surface of
    /// the face in the kernel at every place, plus the largest part that writing adds, times [`GAP_MARGIN`]. That part
    /// is the difference of the way from the surface to the curve as written and as the kernel has it, none where both
    /// are written exactly. The first is the smaller for an edge that lies well on its surface, the second for one
    /// whose tolerance is wide because it lies that far off it.
    ///
    /// An edge the face runs through twice (a seam) must close the written surface within its piece: see
    /// [`seams_close`].
    ///
    /// # Parameters
    /// - `face`: the face.
    /// - `layout`: its layout in the parameter plane.
    /// - `planned`: the surface written for it.
    /// - `piece_of`: the piece of every loop of the face, in its order (0 for all of them where the face is written
    ///   whole): the seams of one piece only are checked.
    ///
    /// # Errors
    /// [`StepWriteError::Region`] if a lane leaves the patch written for its face, [`StepWriteError::Seam`] if a seam
    /// does not close the written surface.
    ///
    /// # Cost
    /// Per lane [`CHECK_PLACES_PER_SPAN`] evaluations per span of the curve, of the curve in the parameter plane and of
    /// the surface, of the curve and the surface both as written and of the kernel.
    fn check(
        &mut self,
        face: FaceRef<'_>,
        layout: &UvLayout,
        planned: &PlannedSurface,
        piece_of: &[usize],
    ) -> Result<(), StepWriteError> {
        let written = &planned.surface;
        if !seams_close(face, layout, written, piece_of) {
            return Err(StepWriteError::Seam(face.id()));
        }
        let patch = match written {
            Surface::Nurbs(nurbs) => Some((Arc::clone(nurbs), written.defined_speeds())),
            _ => None,
        };
        let reach = boundary_reach(face);
        // The point of the patch a reader finds at the parameters of a lane: at the end of the patch for a lane that
        // reaches beyond it within `reach`, none beyond that.
        let on_patch = |uv: Vec2| match &patch {
            None => Some(uv),
            Some((nurbs, speeds)) => {
                let (u, v) = (nurbs.u_knots(), nurbs.v_knots());
                let inside =
                    within_knots(u, uv.x, uv.x, speeds.x, reach) && within_knots(v, uv.y, uv.y, speeds.y, reach);
                inside.then(|| Vec2::new(on_knots(u, uv.x), on_knots(v, uv.y)))
            }
        };
        for (lp, &shift) in face.loops().zip(&layout.shifts) {
            for lane in lp.lanes() {
                let edge = lane.edge();
                let curve = self
                    .curves
                    .get(&edge.id())
                    .expect("every edge of a face is written before its check")
                    .clone();
                let (t0, t1) = (edge.t0(), edge.t1());
                let spans = curve.spans(t0, t1);
                let (mut measured, mut added) = (0.0, 0.0);
                for span in spans.windows(2) {
                    for t in part_bounds(span[0], span[1], CHECK_PLACES_PER_SPAN) {
                        let own = lane.pcurve().eval(t);
                        let Some(uv) = on_patch(planned.place(lane, shift, t)) else {
                            return Err(StepWriteError::Region(face.id()));
                        };
                        let off = curve.eval(t) - written.eval(uv.x, uv.y);
                        let off_in_kernel = edge.curve().eval(t) - face.surface().eval(own.x, own.y);
                        for (largest, length) in [
                            (&mut measured, off.length()),
                            (&mut added, (off - off_in_kernel).length()),
                        ] {
                            *largest = larger_exact(
                                *largest,
                                length,
                                "distances measured along one edge, the largest of which counts; a tie changes nothing",
                            );
                        }
                    }
                }
                let gap = smaller_exact(
                    measured * GAP_MARGIN,
                    edge.tolerance() + added * GAP_MARGIN,
                    "two bounds of one gap, both of which hold: the smaller says more",
                );
                self.gap = self.gap.with(edge.id(), gap);
                for (vertex, t) in [(edge.start(), t0), (edge.end(), t1)] {
                    if let Some(vertex) = vertex {
                        self.vertex_gap = self.vertex_gap.with(edge.id(), curve.eval(t).dist(vertex.point()));
                    }
                }
            }
        }
        Ok(())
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
    /// of the edge otherwise (periodic where the edge closes and the curve repeats after its range). Kept as written
    /// for the check of the faces ([`Writer::check`]).
    fn curve(&mut self, edge: EdgeRef<'_>) -> Result<u64, StepWriteError> {
        let (t0, t1) = (edge.t0(), edge.t1());
        let (written, curve) = match edge.curve() {
            Curve::Line(line) => {
                let origin = self.point(line.origin());
                let direction = self.direction(line.direction());
                let vector = self.add("VECTOR", vec![text(""), Parameter::Reference(direction), real(1.0)]);
                let entity = vec![text(""), Parameter::Reference(origin), Parameter::Reference(vector)];
                (self.add("LINE", entity), edge.curve().clone())
            }
            Curve::Circle(circle) => {
                let placement = self.placement(circle.frame());
                let entity = vec![text(""), Parameter::Reference(placement), real(circle.radius())];
                (self.add("CIRCLE", entity), edge.curve().clone())
            }
            Curve::Ellipse(ellipse) => {
                let placement = self.placement(ellipse.frame());
                let entity = vec![
                    text(""),
                    Parameter::Reference(placement),
                    real(ellipse.major()),
                    real(ellipse.minor()),
                ];
                (self.add("ELLIPSE", entity), edge.curve().clone())
            }
            Curve::Nurbs(nurbs)
                if winds_not(nurbs) && within_knots(nurbs.knots(), t0, t1, end_speed(nurbs), LINEAR_RESOLUTION) =>
            {
                (self.nurbs_curve(nurbs), edge.curve().clone())
            }
            curve => {
                let closed = edge.start().map(|v| v.id()) == edge.end().map(|v| v.id())
                    && curve.repeat().is_some_and(|p| same_parameter(p, t1 - t0));
                let (fitted, deviation) = curve
                    .fitted(t0, t1, closed)
                    .map_err(|_| StepWriteError::Curve(edge.id()))?;
                self.fitted_edges += 1;
                self.fitted(deviation);
                (self.nurbs_curve(&fitted), Curve::Nurbs(Arc::new(fitted)))
            }
        };
        self.curves.insert(edge.id(), curve);
        Ok(written)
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

    /// The surface to write for a face and whether its normal as STEP defines it is the kernel's: exact where it has a
    /// form, fitted over the region of the face otherwise. Nothing is written yet ([`Writer::surface_instance`]).
    ///
    /// The analytic surfaces are placed by the right-handed frame with the kernel's origin, z and x axes. On a
    /// cylinder, a cone, a sphere and a torus the kernel's normal is σ times the outward normal of the formula of a
    /// right-handed frame, σ = −1 for a mirrored one ([`Frame::sigma`]), and STEP's is that outward normal; the frame
    /// of a plane is right-handed with z the normal in both. The inner sheet of a degenerate torus (a lemon, the
    /// kernel's negative major radius) has STEP's normal turned against the kernel's, as the reader takes it. B-splines,
    /// exact or fitted, have the kernel's parameters and so its normal S_u × S_v.
    ///
    /// # Returns
    /// The surface as written: the kernel's own where it is written exactly, a B-spline otherwise. It has the kernel's
    /// parameters, except where only the fit between the four sides of the face converges
    /// ([`PlannedSurface::between_sides`]).
    ///
    /// # Errors
    /// [`StepWriteError::Surface`] where no fit of the surface converges.
    fn planned_surface(&mut self, face: FaceRef<'_>, region: Box2) -> Result<PlannedSurface, StepWriteError> {
        let outward = |frame: &Frame| compare_exact(frame.sigma(), 0.0, "σ is ±1") == Ordering::Greater;
        let same = face.surface().clone();
        let exact = match face.surface() {
            Surface::Plane(_) => Some((same, true)),
            Surface::Cylinder(cylinder) => Some((same, outward(cylinder.frame()))),
            Surface::Cone(cone) => Some((same, outward(cone.frame()))),
            Surface::Sphere(sphere) => Some((same, outward(sphere.frame()))),
            Surface::Torus(torus) => {
                let lemon = compare_exact(
                    torus.major(),
                    0.0,
                    "the sign of a major radius as stored: a lemon is negative",
                ) == Ordering::Less;
                Some((same, outward(torus.frame()) != lemon))
            }
            Surface::Nurbs(nurbs) => {
                let speeds = face.surface().defined_speeds();
                let reach = boundary_reach(face);
                let inside = within_knots(nurbs.u_knots(), region.min.x, region.max.x, speeds.x, reach)
                    && within_knots(nurbs.v_knots(), region.min.y, region.max.y, speeds.y, reach);
                inside.then_some((same, true))
            }
            Surface::Extrusion(extrusion) => {
                // In v as far as the face reaches, the extrusion has no end there; in u within the profile's knots.
                let speed = match extrusion.profile() {
                    Curve::Nurbs(profile) => end_speed(profile),
                    _ => 0.0,
                };
                extrusion
                    .nurbs_between(region.min.y, region.max.y)
                    .filter(|nurbs| {
                        let reach = boundary_reach(face);
                        within_knots(nurbs.u_knots(), region.min.x, region.max.x, speed, reach)
                    })
                    .map(|nurbs| (Surface::Nurbs(Arc::new(nurbs)), true))
            }
            Surface::Blend(_) | Surface::Sweep(_) | Surface::Loft(_) | Surface::GuidedLoft(_) | Surface::Offset(_) => {
                None
            }
        };
        if let Some((surface, agrees)) = exact {
            self.exact_faces += 1;
            return Ok(PlannedSurface::of_face(surface, agrees));
        }
        let over_region = face
            .surface()
            .fitted(fit_region(face.surface(), region), SURFACE_ACCURACY);
        let (planned, deviation) = match over_region {
            Ok((fitted, deviation)) => {
                let fitted = Surface::Nurbs(Arc::new(fitted));
                (PlannedSurface::of_face(fitted, true), deviation)
            }
            Err(_) => PlannedSurface::between_sides(face).ok_or(StepWriteError::Surface(face.id()))?,
        };
        self.fitted_faces += 1;
        self.fitted(deviation);
        Ok(planned)
    }

    /// The instance of a surface to write ([`Writer::planned_surface`]).
    ///
    /// # Preconditions
    /// `surface` is a plane, a cylinder, a cone, a sphere, a torus or a B-spline: what a plan gives.
    fn surface_instance(&mut self, surface: &Surface) -> u64 {
        match surface {
            Surface::Plane(plane) => {
                let placement = self.placement(plane.frame());
                self.add("PLANE", vec![text(""), Parameter::Reference(placement)])
            }
            Surface::Cylinder(cylinder) => {
                let placement = self.placement(cylinder.frame());
                let entity = vec![text(""), Parameter::Reference(placement), real(cylinder.radius())];
                self.add("CYLINDRICAL_SURFACE", entity)
            }
            Surface::Cone(cone) => {
                let placement = self.placement(cone.frame());
                let entity = vec![
                    text(""),
                    Parameter::Reference(placement),
                    real(cone.radius()),
                    real(cone.half_angle()),
                ];
                self.add("CONICAL_SURFACE", entity)
            }
            Surface::Sphere(sphere) => {
                let placement = self.placement(sphere.frame());
                let entity = vec![text(""), Parameter::Reference(placement), real(sphere.radius())];
                self.add("SPHERICAL_SURFACE", entity)
            }
            Surface::Torus(torus) => {
                let placement = self.placement(torus.frame());
                let (major, minor) = (torus.major(), torus.minor());
                let lemon = compare_exact(major, 0.0, "the sign of a major radius as stored: a lemon is negative")
                    == Ordering::Less;
                if !torus.is_spindle() {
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
                }
            }
            Surface::Nurbs(nurbs) => self.nurbs_surface(nurbs),
            Surface::Extrusion(_)
            | Surface::Blend(_)
            | Surface::Sweep(_)
            | Surface::Loft(_)
            | Surface::GuidedLoft(_)
            | Surface::Offset(_) => unreachable!("a planned surface is analytic or a B-spline"),
        }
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

/// The points of the vertex loops of a face that is a whole closed surface: its poles, the singular points where the
/// surface closes (the two of a sphere and of an apple or a lemon on the axis); for a surface without one, closed by
/// its periods alone (a ring torus), the middle of its principal region.
fn whole_face_points(surface: &Surface) -> Vec<Vec3> {
    let poles: Vec<Vec3> = surface
        .poles()
        .iter()
        .map(|pole| match pole.axis {
            ParameterAxis::U => surface.eval(0.0, pole.at),
            ParameterAxis::V => surface.eval(pole.at, 0.0),
        })
        .collect();
    if !poles.is_empty() {
        return poles;
    }
    let middle = surface.principal_region(Box2::unbounded()).center();
    vec![surface.eval(middle.x, middle.y)]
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

/// The region over which the surface of a face is fitted: `region`, the range of the face in its layout
/// ([`OrientedFaceRef::uv_layout`]), cut to the domain of the surface; one whole period from its start in a periodic
/// direction where the region reaches a period, within the parameter resolution. There is no margin around the
/// region: the edges of the face lie on the border of the fitted surface.
pub(crate) fn fit_region(surface: &Surface, region: Box2) -> Box2 {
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
