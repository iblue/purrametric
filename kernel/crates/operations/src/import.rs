//! The import of solids from a boundary description: the geometry and the topology as a file gives them (vertices,
//! edges on curves, faces on surfaces with loops of oriented edges), built into bodies of a world. Independent of the
//! format: a reader (e.g. of STEP) produces the description, this operation adds what the kernel needs and a file does
//! not carry: the range of every edge on its curve, the curve of every lane in the parameter plane of its face, and
//! the tolerances the geometry of the file actually needs.
//!
//! The surfaces of a file are its shape; its edges and vertices say where the faces meet, and the curve and the point a
//! file states there are what its system computed for that meeting. The import makes of them what the kernel holds at
//! such a meeting, by the rules it has for the bodies it builds itself:
//!
//! - **A slit bounds nothing.** An edge a face runs through twice at one place (the seam another system writes along
//!   a periodic face) is removed ([`remove_slits`]).
//! - **The meeting of two faces is their intersection.** Where the curve of an edge lies beside its faces by more than
//!   the largest local tolerance, or ends before its vertex, the edge gets the intersection of their surfaces through
//!   its vertices, where they have one near the curve ([`edge_geometry`]).
//! - **What a file joins within the minimum size of the model is joined.** An edge and a vertex carry what they
//!   deviate as their tolerance, up to [`MAX_IMPORT_TOL`]; the world admits it
//!   ([`World::raise_tolerance_bound`]).
//! - **What is smaller than its tolerance allows is joined.** An edge below the minimum size of its tolerance becomes
//!   one vertex, and a face whose two sides are then one edge goes ([`join_below_minimum_size`]).

use std::cmp::Ordering;
use std::collections::{BTreeMap, BTreeSet};

use pm_analysis::prelude::*;
use pm_face_algorithms::prelude::*;
use pm_face_algorithms::settle_uncertain;
use pm_geometric_algorithms::prelude::*;
use pm_geometric_algorithms::{BranchEnds, DistanceCheck, Hints, IntersectionError, SearchRegion};
use pm_geometry::{Curve, CurveEval, PCurve, Surface, SurfaceEval, representative_from};
use pm_naming::Name;
use pm_numerics::{
    Box2, Box3, Comparison, LINEAR_RESOLUTION, MAX_IMPORT_TOL, MAX_LOCAL_TOL, Range, Vec3, classify, compare_exact,
    compare_parameters, compare_with_tolerance, larger_exact, larger_tolerance, largest_exact, part_bounds,
    same_parameter, smaller_exact,
};
use pm_topology::{BodyId, BodyKind, Direction, EdgeId, Facing, LaneRef, LaneSpec, LoopSpec, VertexId, World};
use pm_trace::{Module, Span, Trace};

use crate::align::align_loops;
use crate::align::aligned;
use crate::blend::flag_smooth_edges;
use crate::merge::close_empty_faces;
use crate::recognize::recognize_blends;
use crate::unnamed;

/// Solids and sheets as a file describes them, before they exist in a world. Edges and vertices are shared by index,
/// so that two faces that meet at an edge refer to the same one.
///
/// Invariant: every index refers to an element of its list. Established by the reader.
#[derive(Clone, Debug, Default)]
pub struct BoundarySpec {
    /// The points of the vertices.
    pub vertices: Vec<Vec3>,
    /// The edges.
    pub edges: Vec<BoundaryEdge>,
    /// The solids.
    pub solids: Vec<BoundarySolid>,
    /// The sheets, each the faces of its one shell, open or closed, oriented as the file gives them.
    pub sheets: Vec<Vec<BoundaryFace>>,
}

/// An edge as a file describes it: a curve, and the vertices at its ends in the direction of rising parameter.
#[derive(Clone, Debug)]
pub struct BoundaryEdge {
    /// The curve; the edge runs along it with rising parameter from `start` to `end`.
    pub curve: Curve,
    /// The index of the vertex at the start.
    pub start: usize,
    /// The index of the vertex at the end; the same as `start` for an edge closed on a periodic curve.
    pub end: usize,
}

impl BoundarySpec {
    /// The range of edge `i` on its curve, from the projections of its vertices, and the larger of their distances
    /// from the curve: ((t0, t1), distance). A reader that has to divide an edge needs the same range as the import.
    ///
    /// # Parameters
    /// - `i`: the index of the edge.
    ///
    /// # Returns
    /// The range with t0 < t1, on a periodic curve one period at most, and the distance.
    ///
    /// # Preconditions
    /// `i` is an index of `edges`; the indices of its vertices refer to `vertices`.
    ///
    /// # Errors
    /// [`ImportError::UnsupportedCurve`] for a curve without a natural range, [`ImportError::EmptyEdge`] for vertices
    /// that leave the edge no length.
    ///
    /// # Cost
    /// Two projections onto the curve.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Curve, Line};
    /// use pm_numerics::Vec3;
    /// use pm_operations::{BoundaryEdge, BoundarySpec};
    ///
    /// let spec = BoundarySpec {
    ///     vertices: vec![Vec3::new(1.0, 0.0, 0.0), Vec3::new(3.0, 0.0, 0.0)],
    ///     edges: vec![BoundaryEdge { curve: Curve::Line(Line::new(Vec3::ZERO, Vec3::X)), start: 0, end: 1 }],
    ///     solids: Vec::new(),
    ///     sheets: Vec::new(),
    /// };
    /// assert_eq!(spec.edge_range(0).expect("an edge with a length").0, (1.0, 3.0));
    /// ```
    pub fn edge_range(&self, i: usize) -> Result<((f64, f64), f64), ImportError> {
        edge_range(self, i)
    }

    /// The faces of the description in the order [`ImportCell::Face`] counts them: those of the solids, shell by
    /// shell, then those of the sheets.
    pub fn faces(&self) -> impl Iterator<Item = &BoundaryFace> {
        self.solids
            .iter()
            .flat_map(|s| &s.shells)
            .flatten()
            .chain(self.sheets.iter().flatten())
    }
}

/// A solid: its outer shell, then its cavities.
#[derive(Clone, Debug)]
pub struct BoundarySolid {
    /// The shells, each a list of faces; the first is the outer one.
    pub shells: Vec<Vec<BoundaryFace>>,
}

/// A face as a file describes it.
#[derive(Clone, Debug)]
pub struct BoundaryFace {
    /// The surface.
    pub surface: Surface,
    /// Whether the normal of the surface points out of the material.
    pub facing: Facing,
    /// The loops, each a list of edges (indices) with the direction the loop runs through them, so that the face lies
    /// to the left of each loop seen from its normal. Empty for a face that is the whole of a closed surface.
    pub loops: Vec<Vec<(usize, Direction)>>,
    /// Single points a file states as bounds of the face, e.g. the apex of a cone, the poles of a sphere or a point
    /// where a tip touches a plane. A point bounds no area, so the import only checks that it lies on the surface and
    /// makes no vertex of it.
    pub points: Vec<Vec3>,
}

/// What an object of the import arises from, for its name: the index in the description.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub enum ImportCell {
    /// The body with this index: the solids of [`BoundarySpec::solids`], then the sheets of [`BoundarySpec::sheets`].
    Body(usize),
    /// The face with this index, counted over all solids and shells in their order, then the sheets
    /// ([`BoundarySpec::faces`]).
    Face(usize),
    /// The edge with this index in [`BoundarySpec::edges`].
    Edge(usize),
    /// The vertex with this index in [`BoundarySpec::vertices`].
    Vertex(usize),
}

/// Why an import fails. Every case is a property of the file, not a bug of the kernel.
#[derive(Clone, Debug, PartialEq)]
pub enum ImportError {
    /// A vertex lies farther from the curve of an edge at it than the tolerance of a file ([`MAX_IMPORT_TOL`]), and
    /// the faces of the edge have no intersection through its vertices that replaces the curve; the measured distance.
    VertexOffCurve {
        /// The index of the edge.
        edge: usize,
        /// The distance of the vertex from the curve.
        distance: f64,
    },
    /// An edge has no length on its curve: its two distinct vertices project to the same parameter of a curve
    /// without period, or its start lies beyond its end.
    EmptyEdge(usize),
    /// The curve of an edge has a type a file does not give (an intersection curve or a curve on a surface).
    UnsupportedCurve(usize),
    /// The surface of a face is a surface of extrusion: the curves of its lanes in the parameter plane cannot be
    /// fitted yet.
    UnsupportedSurface(usize),
    /// A face runs through the same edge twice in a way the import does not build: in the same direction or more than
    /// twice, at two places of a surface that closes without a period (the one curve the import fits per edge and face
    /// lies at one of them), or as a closed edge with the face on both sides (a seam of a whole torus). The seam of a
    /// periodic face, an edge with two vertices at one place, is no failure: it is removed ([`remove_slits`]). The
    /// index of the face.
    Seam(usize),
    /// More than two lanes run through an edge: three or more faces meet at it, or a face that runs through it twice
    /// shares it with another. No boundary of a solid or a sheet, and the topology has no such edge. The index of the
    /// edge.
    NonManifold(usize),
    /// The curve of a lane in the parameter plane of its face cannot be fitted.
    Fit {
        /// The index of the face.
        face: usize,
        /// The failure of the fit.
        error: IntersectionError,
    },
    /// A face has no loop on a surface that does not close by itself, e.g. only a vertex loop on a plane: the whole
    /// surface, which is not the boundary of a solid. The index of the face.
    Unbounded(usize),
    /// An edge deviates from its faces or a vertex from its edges by more than the tolerance of a file
    /// ([`MAX_IMPORT_TOL`]), or a point of a face from its surface by more than the largest local tolerance.
    OutOfTolerance {
        /// The edge, the vertex or the face.
        cell: ImportCell,
        /// The measured deviation.
        deviation: f64,
    },
    /// The description reaches out of the model space ([`pm_numerics::MODEL_EXTENT`]), e.g. since its file states its lengths in
    /// the wrong unit.
    OutsideModel {
        /// The largest coordinate found, by its absolute value.
        coordinate: f64,
    },
}

/// The largest distance of the curve of an edge in a file from the intersection of the surfaces of its two faces at
/// which the import still reads the curve as an approximation of that intersection and replaces it by the
/// intersection (see [`intersected`]): the tolerance of a file, [`MAX_IMPORT_TOL`] = 10⁻² mm, as far as a file may
/// state the meeting of two faces from where they meet. A curve farther from it would describe a shape of its own at
/// the largest tolerance, not a rounding of the exporter; the exporter of CADFS approximates
/// intersection curves by B-splines to a few 10⁻³ mm (up to 7.1 · 10⁻³ mm in the 28 parts of a run of 10,000 of the
/// library whose files failed for it). Depends on [`MAX_IMPORT_TOL`].
const MAX_CURVE_APPROXIMATION: f64 = MAX_IMPORT_TOL;

/// The lanes an edge has at most: one per side of it, on a boundary that is a manifold. The topology holds no more.
const LANES_PER_EDGE: usize = 2;

/// The parts per edge of a face on a sphere whose ends stand for the edge where the poles of the sphere are moved off
/// the face: four, the points of a half circle every 45°, which a mean over the loop needs no more of.
const POLE_SAMPLES_PER_EDGE: usize = 4;

/// The geometry of an edge as the import builds it: its curve and range, and the curve of each of its lanes in the
/// parameter plane of its face.
///
/// Invariant: t0 < t1; one curve per face that runs through the edge, on the surface of that face with the parameter
/// of `curve`. Established by [`edge_geometry`].
struct EdgeGeometry {
    curve: Curve,
    t0: f64,
    t1: f64,
    /// The curve runs from the vertex at the end of the edge in the description to the one at its start: the edge
    /// swaps them, and every lane runs through it against the direction the description gives.
    reversed: bool,
    /// Per face that runs through the edge (its index, counted as [`ImportCell::Face`]): the curve of its lane.
    pcurves: Vec<(usize, PCurve)>,
}

impl EdgeGeometry {
    /// The curve of the lane of the face with this index.
    fn pcurve(&self, face: usize) -> &PCurve {
        &self
            .pcurves
            .iter()
            .find(|(f, _)| *f == face)
            .expect("the geometry of an edge has a curve for every face that runs through it")
            .1
    }
}

/// See [`crate::OperationsWorld::import_bodies`].
pub(crate) fn import_bodies(
    world: &mut World,
    spec: &BoundarySpec,
    mut name: impl FnMut(ImportCell) -> Option<Name>,
) -> Result<Vec<BodyId>, ImportError> {
    Trace::span(Span::Import, Module::Operations, || {
        check_faces(spec)?;
        check_extent(spec)?;
        let bound = larger_exact(
            world.tolerance_bound(),
            MAX_IMPORT_TOL,
            "the bound of the world against that of a file, of which the larger is taken; a tie changes nothing",
        );
        let faces: Vec<&BoundaryFace> = spec.faces().collect();
        let surfaces: Vec<Surface> = faces.iter().map(|face| surface_for_lanes(spec, face)).collect();
        // Per edge the faces that run through it, each once: a face that runs through an edge twice has one curve of
        // it in its parameter plane, which its two lanes take at their places (`twice`: the edge and the face).
        let mut lanes: Vec<Vec<(usize, &Surface)>> = vec![Vec::new(); spec.edges.len()];
        let mut twice: Vec<(usize, usize)> = Vec::new();
        for (f, face) in faces.iter().enumerate() {
            for &(e, _) in face.loops.iter().flatten() {
                if lanes[e].iter().any(|&(other, _)| other == f) {
                    twice.push((e, f));
                } else {
                    lanes[e].push((f, &surfaces[f]));
                }
            }
        }
        let geometry: Vec<EdgeGeometry> = lanes
            .iter()
            .enumerate()
            .map(|(i, lanes)| edge_geometry(spec, i, lanes, bound))
            .collect::<Result<_, _>>()?;
        let vertices: Vec<VertexId> = spec
            .vertices
            .iter()
            .enumerate()
            .map(|(i, &p)| world.add_vertex(p, None, name(ImportCell::Vertex(i))))
            .collect();
        let edges: Vec<EdgeId> = spec
            .edges
            .iter()
            .zip(&geometry)
            .enumerate()
            .map(|(i, (e, g))| {
                let (start, end) = if g.reversed { (e.end, e.start) } else { (e.start, e.end) };
                world.add_edge(
                    g.curve.clone(),
                    g.t0,
                    g.t1,
                    Some(vertices[start]),
                    Some(vertices[end]),
                    None,
                    name(ImportCell::Edge(i)),
                )
            })
            .collect();
        let mut bodies = Vec::with_capacity(spec.solids.len() + spec.sheets.len());
        let mut face_index = 0;
        let mut add_faces =
            |world: &mut World, shell, faces: &[BoundaryFace], name: &mut dyn FnMut(ImportCell) -> Option<Name>| {
                for face in faces {
                    let loops = face
                        .loops
                        .iter()
                        .map(|lanes| {
                            let pieces = lanes
                                .iter()
                                .map(|&(e, direction)| {
                                    let g = &geometry[e];
                                    let lane = LaneSpec {
                                        edge: edges[e],
                                        direction: if g.reversed { direction.reversed() } else { direction },
                                        pcurve: g.pcurve(face_index).clone(),
                                    };
                                    (lane, g.t0, g.t1)
                                })
                                .collect();
                            LoopSpec {
                                lanes: aligned(world, &surfaces[face_index], pieces, None, face.facing),
                            }
                        })
                        .collect();
                    let cell = ImportCell::Face(face_index);
                    let face_name = name(cell).unwrap_or_else(|| unnamed(cell));
                    world.add_face(shell, surfaces[face_index].clone(), face.facing, face_name, None, loops);
                    face_index += 1;
                }
            };
        for (b, solid) in spec.solids.iter().enumerate() {
            let body_name = name(ImportCell::Body(b)).unwrap_or_else(|| unnamed(ImportCell::Body(b)));
            let body = world.add_body(BodyKind::Solid, body_name);
            for (s, faces) in solid.shells.iter().enumerate() {
                let shell = world.add_shell(body);
                add_faces(world, shell, faces, &mut name);
                remove_slits(world, &twice, &edges, bound)?;
                let outward = world.shell(shell).points_outward(None);
                if outward != (s == 0) {
                    world.reverse_shell(shell);
                }
            }
            bodies.push(body);
        }
        // A sheet has no inside that tells its orientation: its faces face as the file gives them.
        for (k, faces) in spec.sheets.iter().enumerate() {
            let cell = ImportCell::Body(spec.solids.len() + k);
            let body = world.add_body(BodyKind::Sheet, name(cell).unwrap_or_else(|| unnamed(cell)));
            let shell = world.add_shell(body);
            add_faces(world, shell, faces, &mut name);
            remove_slits(world, &twice, &edges, bound)?;
            bodies.push(body);
        }
        for (i, &e) in edges.iter().enumerate() {
            if world.edges().try_get(e).is_none() {
                continue;
            }
            let tol = checked_tolerance(world.edge(e).deviation(), ImportCell::Edge(i), bound)?;
            world.raise_tolerance_bound(tol);
            world.edge_mut(e).set_tol(tol);
        }
        for (i, &v) in vertices.iter().enumerate() {
            if world.vertices().try_get(v).is_none() {
                continue;
            }
            let tol = checked_tolerance(world.vertex(v).deviation(), ImportCell::Vertex(i), bound)?;
            world.raise_tolerance_bound(tol);
            world.vertex_mut(v).set_tol(tol);
        }
        join_below_minimum_size(world, &bodies, bound);
        for &body in &bodies {
            flag_smooth_edges(world, body);
            recognize_blends(world, body);
        }
        Ok(bodies)
    })
}

/// Removes every slit among the edges a face runs through twice (`twice`: the index of the edge and of the face in
/// the description; `edges`: the edges in the world), once both lanes of the edge stand: an edge whose two lanes lie
/// in one loop at one place of its face ([`pm_topology::EdgeRef::is_slit`]), as a file writes the seam of a face on a
/// periodic surface. A slit bounds nothing, and no body of the kernel keeps one ([`World::remove_slit`]); the loops of
/// its face are aligned anew. An edge whose lanes lie in two loops of its face (a ring that winds around a surface
/// periodic in both directions) bounds the face twice and stays.
///
/// Both lanes have the one curve the import fitted for the edge on the face, moved by the alignment of their loop by
/// whole periods. On a surface that closes without a period (a clamped spline whose ends meet) the second lane lies
/// the width of the range away instead, where no period moves it: its loop is no chain in the parameter plane, and the
/// face is refused.
///
/// # Errors
/// [`ImportError::Seam`] with the face for a lane of such an edge that does not begin where the lane before it ends
/// or end where the next begins, at one place of the surface within `bound`
/// ([`SurfaceEval::is_same_place`]), and for a slit that is a closed edge (a seam of a whole torus), which
/// [`World::remove_slit`] does not take.
///
/// # Cost
/// Per edge four evaluations of curves in the parameter plane and of the surface; per slit a walk of its loop and the
/// alignment of the loops of its face.
fn remove_slits(world: &mut World, twice: &[(usize, usize)], edges: &[EdgeId], bound: f64) -> Result<(), ImportError> {
    for &(i, face) in twice {
        let e = edges[i];
        if world.edges().try_get(e).is_none() {
            continue;
        }
        let edge = world.edge(e);
        let lanes: Vec<LaneRef<'_>> = edge.lanes().collect();
        // The faces of a later shell are not built yet: its edges have no lanes.
        let [first, second] = lanes[..] else {
            continue;
        };
        let surface = first.face().surface();
        let chained = [first, second].iter().all(|lane| {
            surface.is_same_place(lane.previous().end_uv(), lane.start_uv(), bound)
                && surface.is_same_place(lane.end_uv(), lane.next().start_uv(), bound)
        });
        if !chained {
            return Err(ImportError::Seam(face));
        }
        if !edge.is_slit() {
            continue;
        }
        if edge.is_closed() {
            return Err(ImportError::Seam(face));
        }
        let at = first.face().id();
        world.remove_slit(e);
        align_loops(world, at);
    }
    Ok(())
}

/// Joins what the bodies `bodies` of a file hold below the minimum size of its own tolerances, in passes over their
/// edges until a pass joins nothing:
///
/// 1. **An edge below its minimum size** ([`AnalysisEdgeRef::below_minimum_size`], as the full check judges it) is no
///    edge at the tolerance its ends need: its two vertices are one, in the middle between them, and the edge goes
///    ([`contract`]).
/// 2. **A face whose two sides are one edge** within their tolerances bounds no area: the face goes, and its two edges
///    become one ([`close_empty_faces`], as after an operation, with the edge that stays measured anew as an import
///    measures every edge).
///
/// The vertex and the edge that stay carry what they deviate after the joining, within `bound`. What cannot be joined
/// within `bound` (or is a closed edge, whose loop would go with it) stays as the file gives it, for the full check to
/// report. A joining can bring an edge beside it below its minimum size (its vertex grew) or leave a face with two
/// sides, which the next pass finds; every joining removes an edge, so the passes end.
///
/// # Cost
/// Per pass O(edges · log) and the lengths of the edges that a chord does not prove long enough, O(faces) for their
/// loops; per joined edge the loops of its lanes; per face of two sides two measurements of the distance of two
/// curves, and per joined one a closed form or a fit of a curve in a parameter plane. Two passes where one joins and
/// nothing follows from it.
fn join_below_minimum_size(world: &mut World, bodies: &[BodyId], bound: f64) {
    let edges_of = |world: &World| -> Vec<EdgeId> {
        bodies
            .iter()
            .flat_map(|&b| world.body(b).edges().map(|e| e.id()))
            .collect()
    };
    // The edges below their minimum size that cannot be contracted: they stay, and are not asked again.
    let mut left: BTreeSet<EdgeId> = BTreeSet::new();
    loop {
        let mut joined = false;
        for edge in edges_of(world) {
            if world.edges().try_get(edge).is_none() || left.contains(&edge) {
                continue;
            }
            if world.edge(edge).below_minimum_size().is_none() {
                continue;
            }
            if contract(world, edge, bound) {
                joined = true;
            } else {
                left.insert(edge);
            }
        }
        joined |= !close_empty_faces(world, &edges_of(world), Some(bound)).is_empty();
        if !joined {
            break;
        }
    }
}

/// Contracts `edge` to one vertex in the middle between its two, with the tolerance that the ends of the curves at
/// both then need; false, and nothing changed, for a ring or a closed edge, for an edge that is a loop alone, and where
/// that tolerance would exceed `bound`.
fn contract(world: &mut World, edge: EdgeId, bound: f64) -> bool {
    let e = world.edge(edge);
    let (Some(start), Some(end)) = (e.start(), e.end()) else {
        return false;
    };
    let alone = e
        .lanes()
        .any(|lane| lane.r#loop().lanes().all(|other| other.edge().id() == edge));
    if start.id() == end.id() || alone {
        return false;
    }
    let point = (start.point() + end.point()) * 0.5;
    // What every curve that ended within the tolerance of one of the two vertices lies from the middle at most.
    let reach = larger_tolerance(
        start.point().dist(point) + start.tolerance(),
        end.point().dist(point) + end.tolerance(),
    );
    if compare_exact(
        reach,
        bound,
        "a tolerance against the bound of the model: the bound is the contract, a tolerance at it is kept",
    ) == Ordering::Greater
    {
        return false;
    }
    let keep = start.id();
    world.raise_tolerance_bound(reach);
    world.contract_edge(edge, reach);
    world.vertex_mut(keep).set_point(point);
    let measured = world.vertex(keep).deviation();
    world.vertex_mut(keep).set_tol(smaller_exact(
        measured,
        reach,
        "the measured deviation of a vertex against its bound from the triangle inequality, which holds it",
    ));
    true
}

/// The surface of `face` as the face carries it: the one of the file, except for a sphere with a pole on an edge of the
/// face inside its range (an exporter may give a lune of a full round an axis through a point of its rim). No curve in
/// the parameter plane follows such an edge, as u jumps at the pole, so the sphere gets
/// parameters with its poles off the face ([`Sphere::with_poles_off`]): the same set of points with the same normal.
///
/// # Cost
/// O(edges of the face) projections onto curves on a sphere; none on other surfaces.
fn surface_for_lanes(spec: &BoundarySpec, face: &BoundaryFace) -> Surface {
    let Surface::Sphere(sphere) = &face.surface else {
        return face.surface.clone();
    };
    let frame = sphere.frame();
    let poles = [1.0, -1.0].map(|side| frame.origin() + frame.z() * (side * sphere.radius()));
    let mut through_pole = false;
    let mut samples = Vec::new();
    for &(e, _) in face.loops.iter().flatten() {
        let Ok(((t0, t1), _)) = edge_range(spec, e) else {
            continue;
        };
        let curve = &spec.edges[e].curve;
        let on_edge: Vec<Vec3> = part_bounds(t0, t1, POLE_SAMPLES_PER_EDGE)
            .map(|t| curve.eval(t))
            .collect();
        // Only an edge on the sphere: new parameters do not bring any other onto it, and its failure is its own.
        let on_sphere = on_edge.iter().all(|p| {
            compare_with_tolerance(p.dist(frame.origin()), sphere.radius(), MAX_LOCAL_TOL) == Comparison::Within
        });
        through_pole |= on_sphere
            && poles.iter().any(|&pole| {
                let (t, distance) = curve.project(pole, t0, t1);
                let inside = !same_parameter(t, t0) && !same_parameter(t, t1);
                inside && classify(distance, MAX_LOCAL_TOL) == Comparison::Within
            });
        samples.extend(on_edge);
    }
    if !through_pole {
        return face.surface.clone();
    }
    let towards = samples.iter().fold(Vec3::ZERO, |sum, &p| sum + (p - frame.origin()));
    sphere
        .with_poles_off(towards, &samples)
        .map_or_else(|| face.surface.clone(), Surface::Sphere)
}

/// The local tolerance an edge or a vertex gets for a measured deviation: the deviation itself, which the setter stores
/// empty where it does not exceed the linear resolution.
///
/// # Errors
/// [`ImportError::OutOfTolerance`] if the deviation exceeds `bound`: the tolerance of a file ([`MAX_IMPORT_TOL`], or
/// the bound of the world where that is coarser) for an edge or a vertex, the largest local tolerance for a point of
/// a face.
fn checked_tolerance(deviation: f64, cell: ImportCell, bound: f64) -> Result<f64, ImportError> {
    if compare_exact(
        deviation,
        bound,
        "a tolerance against the bound of the model: the bound is the contract, a tolerance at it is kept",
    ) == Ordering::Greater
    {
        return Err(ImportError::OutOfTolerance { cell, deviation });
    }
    Ok(deviation)
}

/// The geometry of edge `i`, through which the faces `lanes` run (their index and surface, each face once): as the
/// file gives it ([`given`]) where its curve lies on every face within the largest local tolerance; otherwise, where
/// the edge joins two faces, the intersection of their surfaces that the curve approximates ([`intersected`]), also
/// where the curve ends before a vertex.
///
/// Where the intersection does not replace it, the curve of the file stays up to `bound`, the tolerance of a file
/// ([`MAX_IMPORT_TOL`], or the bound of the world where that is coarser): faces that touch along the edge have no
/// intersection to follow (2 · 10⁻³ mm apart at 2 · 10⁻³ of a radian in library parts 00018485, 00175349, 00560167),
/// and the gap between their surfaces is the tolerance of the edge.
///
/// # Errors
/// As for [`given`] where neither replaces the curve: [`ImportError::OutOfTolerance`] with the deviation of the curve
/// from its faces beyond `bound`.
fn edge_geometry(
    spec: &BoundarySpec,
    i: usize,
    lanes: &[(usize, &Surface)],
    bound: f64,
) -> Result<EdgeGeometry, ImportError> {
    let (range, offset) = edge_range(spec, i)?;
    let beyond = |deviation: f64, bound: f64| {
        compare_exact(
            deviation,
            bound,
            "a tolerance against the bound of the model: the bound is the contract, a tolerance at it is kept",
        ) == Ordering::Greater
    };
    let (coarse, failure) = match given(spec, i, lanes, range, offset, bound) {
        Ok((geometry, deviation)) if !beyond(deviation, MAX_LOCAL_TOL) => return Ok(geometry),
        Ok((geometry, deviation)) => (
            (!beyond(deviation, bound)).then_some(geometry),
            ImportError::OutOfTolerance {
                cell: ImportCell::Edge(i),
                deviation,
            },
        ),
        Err(error) => (None, error),
    };
    intersected(spec, i, lanes, range).or(coarse).ok_or(failure)
}

/// The geometry of edge `i` as the file gives it: its curve over the range of its vertices, the curve of every lane
/// exact where the curve lies in the plane of the face, otherwise fitted, with the largest deviation of the curve from
/// the lanes ([`GeometricAlgorithmsCurve::deviation_on_surface`], as the full check measures it). `offset` is the
/// largest distance of the vertices from the curve.
///
/// # Errors
/// [`ImportError::VertexOffCurve`] if `offset` exceeds `bound`; [`ImportError::Fit`] if the curve of a lane cannot be
/// fitted.
fn given(
    spec: &BoundarySpec,
    i: usize,
    lanes: &[(usize, &Surface)],
    (t0, t1): (f64, f64),
    offset: f64,
    bound: f64,
) -> Result<(EdgeGeometry, f64), ImportError> {
    if compare_exact(
        offset,
        bound,
        "a tolerance against the bound of the model: the bound is the contract, a tolerance at it is kept",
    ) == Ordering::Greater
    {
        return Err(ImportError::VertexOffCurve {
            edge: i,
            distance: offset,
        });
    }
    let curve = &spec.edges[i].curve;
    let mut pcurves = Vec::with_capacity(lanes.len());
    let mut deviation: f64 = 0.0;
    for &(face, surface) in lanes {
        let pcurve = lane_curve(spec, i, t0, t1, surface).map_err(|error| ImportError::Fit { face, error })?;
        deviation = larger_exact(
            deviation,
            curve.deviation_on_surface(surface, &pcurve, t0, t1),
            "measured deviations, of which the largest bounds all; a tie changes nothing",
        );
        pcurves.push((face, pcurve));
    }
    let geometry = EdgeGeometry {
        curve: curve.clone(),
        t0,
        t1,
        reversed: false,
        pcurves,
    };
    Ok((geometry, deviation))
}

/// Where the intersection of the surfaces `a` and `b` is sought that `curve` over `range` approximates, running
/// through the points `through`: in space the box of the curve and the points, grown by
/// [`MAX_CURVE_APPROXIMATION`]; on each surface the box of its points within that distance of the curve
/// ([`GeometricAlgorithmsCurve::uv_box_on`]) and of the feet of the points, as a region of that surface
/// ([`SurfaceEval::region_about`]), also in a periodic direction: a branch is followed up to a rim of these ranges.
/// The feet belong to it because the branch runs through the points, and a curve of a file may end before its vertex.
/// Empty where the curve cannot be followed on a surface.
///
/// # Cost
/// The table of the curve on both surfaces and a projection of every point onto each.
fn region_about(curve: &Curve, (t0, t1): (f64, f64), [a, b]: [&Surface; 2], through: &[Vec3]) -> Option<SearchRegion> {
    let space = curve
        .bounding_box(t0, t1)
        .union(&Box3::from_points(through.iter().copied()))
        .expanded(MAX_CURVE_APPROXIMATION);
    let range = |s: &Surface| -> Option<Box2> {
        let uv = curve.uv_box_on(s, t0, t1, MAX_CURVE_APPROXIMATION).ok()?;
        let whole = s
            .defined_region()
            .unwrap_or_else(|| s.principal_region(Box2::unbounded()));
        let feet = through.iter().map(|&p| s.unrolled(s.project(p, whole).0, uv.center()));
        Some(s.region_about(uv.union(&Box2::from_points(feet))))
    };
    Some(SearchRegion {
        uv_a: range(a)?,
        uv_b: range(b)?,
        space,
    })
}

/// The geometry of edge `i` as the intersection of the surfaces of the two faces that run through it, which its curve
/// over `range` approximates: the branch between its vertices, the intersection split at them, that lies nearest to
/// the curve, with its curves on both surfaces. Traced from the vertices
/// ([`GeometricAlgorithmsSurface::intersect_through`]) near the curve (its box grown by
/// [`MAX_CURVE_APPROXIMATION`]) with the vertices' distance from the surfaces as the tolerance. Empty where it cannot
/// replace the curve: an edge not between two faces, vertices farther than the largest local tolerance from a
/// surface, no branch between them, or one farther than [`MAX_CURVE_APPROXIMATION`] from the curve.
///
/// # Cost
/// The tables of the curve on both surfaces, the intersection through the vertices (traced from them where it has no
/// closed form) and the largest distance of the curve from the branch.
fn intersected(
    spec: &BoundarySpec,
    i: usize,
    lanes: &[(usize, &Surface)],
    (t0, t1): (f64, f64),
) -> Option<EdgeGeometry> {
    let &[(face_a, a), (face_b, b)] = lanes else {
        return None;
    };
    let edge = &spec.edges[i];
    let closed = edge.start == edge.end;
    let through: Vec<Vec3> = if closed {
        vec![spec.vertices[edge.start]]
    } else {
        vec![spec.vertices[edge.start], spec.vertices[edge.end]]
    };
    let region = region_about(&edge.curve, (t0, t1), [a, b], &through)?;
    let reach = largest_exact(
        through
            .iter()
            .flat_map(|&p| [a.project(p, region.uv_a).1, b.project(p, region.uv_b).1]),
        0.0,
        "measured distances, of which the largest bounds all; a tie changes nothing",
    );
    if compare_exact(
        reach,
        MAX_LOCAL_TOL,
        "a tolerance against the bound of the model: the bound is the contract, a tolerance at it is kept",
    ) == Ordering::Greater
    {
        return None;
    }
    let hints = Hints {
        through,
        known: Vec::new(),
        touching: Vec::new(),
        ..Hints::default()
    };
    // Only what runs through the vertices is asked: the branch between them is all the edge can be, and a search of
    // the region for other branches is most of the cost where the faces nearly touch along the edge.
    let x = a
        .intersect_through(b, &region, &hints, reach + LINEAR_RESOLUTION)
        .ok()?;
    // Two surfaces without faces yet: every undecided region fails the rebuilt curve.
    settle_uncertain(&x, [None, None], reach + LINEAR_RESOLUTION, |_| true).ok()?;
    let hint = |p: usize| x.points[p].hint;
    // Per branch between the vertices: whether it runs from the end to the start, and the distance of its middle
    // from the curve.
    let candidates = x.branches.iter().filter_map(|branch| {
        let BranchEnds::Open(s, e) = branch.ends else {
            return None;
        };
        let reversed = match (hint(s), hint(e)) {
            (Some(0), Some(0)) if closed => {
                compare_exact(
                    branch.curve.derivative(branch.t0).dot(edge.curve.derivative(t0)),
                    0.0,
                    "tangents of a branch and of the curve it replaces at their common vertex, both along the edge or \
                     against each other: their dot product is far from zero",
                ) == Ordering::Less
            }
            (Some(0), Some(1)) if !closed => false,
            (Some(1), Some(0)) if !closed => true,
            _ => return None,
        };
        let middle = branch.curve.eval((branch.t0 + branch.t1) / 2.0);
        Some((branch, reversed, edge.curve.project(middle, t0, t1).1))
    });
    let (branch, reversed, _) = candidates.min_by(|x, y| {
        compare_exact(
            x.2,
            y.2,
            "distances of the candidates from the curve, the nearest of which wins; a tie keeps the first",
        )
    })?;
    // From the branch over its own range: its curve may run on beyond it (a touch along a parameter line of a
    // surface, whose line has no ends).
    if !matches!(
        edge.curve
            .max_distance_to_piece(&branch.curve, t0, t1, branch.t0, branch.t1, MAX_CURVE_APPROXIMATION),
        DistanceCheck::Within(_)
    ) {
        return None;
    }
    Some(EdgeGeometry {
        curve: branch.curve.clone(),
        t0: branch.t0,
        t1: branch.t1,
        reversed,
        pcurves: vec![(face_a, branch.pcurve_a.clone()), (face_b, branch.pcurve_b.clone())],
    })
}

/// The range [t0, t1] of edge `i` on its curve: the parameters of its vertices, projected onto the curve, and the
/// larger distance of the two from it. On a periodic curve the end is the first parameter of the end vertex after
/// the start, one whole period for a closed edge. A closed edge on a curve without a period whose natural range is
/// bounded (a B-spline that ends where it starts, as a file writes a closed curve without a periodic form) runs over
/// that whole range, from its start round to its end, both at the vertex; an edge on such a curve that ends at the
/// point where it closes ends at the end of the range, one that starts there starts at its start. An edge whose two
/// vertices project to the
/// same parameter within the parameter resolution (on a periodic curve modulo the period), or whose end lies before
/// its start, has no length: [`ImportError::EmptyEdge`].
fn edge_range(spec: &BoundarySpec, i: usize) -> Result<((f64, f64), f64), ImportError> {
    let e = &spec.edges[i];
    let (lo, hi) = natural_range(&e.curve).ok_or(ImportError::UnsupportedCurve(i))?;
    let (t0, start) = e.curve.project(spec.vertices[e.start], lo, hi);
    let (t1, end) = match e.curve.period() {
        Some(period) if e.start == e.end => (t0 + period, start),
        None if e.start == e.end && lo.is_finite() && hi.is_finite() => {
            let vertex = spec.vertices[e.start];
            let (start, end) = (e.curve.eval(lo).dist(vertex), e.curve.eval(hi).dist(vertex));
            return Ok((
                (lo, hi),
                larger_exact(
                    start,
                    end,
                    "distances of the vertex from both ends of the curve, the larger of which bounds both; a tie \
                     changes nothing",
                ),
            ));
        }
        Some(period) => {
            let (t, distance) = e.curve.project(spec.vertices[e.end], lo, hi);
            let t1 = representative_from(t, t0, period);
            if same_parameter(t1, t0 + period) {
                return Err(ImportError::EmptyEdge(i));
            }
            (t1, distance)
        }
        None => e.curve.project(spec.vertices[e.end], lo, hi),
    };
    // On a curve that closes without a period (a B-spline that ends where it starts), the point where it closes is
    // both ends of its range, and a projection gives either. An edge that runs up to that point from inside the range
    // ends at its end; one that starts there and runs into the range starts at its start.
    let at_closing = |t: f64, other: f64, vertex: usize| -> Option<f64> {
        let closes = e.curve.period().is_none()
            && lo.is_finite()
            && hi.is_finite()
            && e.curve.eval(lo).coincides(e.curve.eval(hi), MAX_LOCAL_TOL);
        let (within, end) = (compare_parameters(other, lo), compare_parameters(other, hi));
        let inside = within == Comparison::Greater && end == Comparison::Less;
        (closes && inside).then(|| e.curve.eval(t).dist(spec.vertices[vertex]))
    };
    let ends_at_closing = compare_parameters(t1, lo) == Comparison::Within;
    let starts_at_closing = compare_parameters(t0, hi) == Comparison::Within;
    let (t0, start, t1, end) = match (
        ends_at_closing.then(|| at_closing(hi, t0, e.end)).flatten(),
        starts_at_closing.then(|| at_closing(lo, t1, e.start)).flatten(),
    ) {
        (Some(end), _) => (t0, start, hi, end),
        (None, Some(start)) => (lo, start, t1, end),
        (None, None) => (t0, start, t1, end),
    };
    match compare_parameters(t1, t0) {
        // Before the start, or at it within the parameter resolution: no length.
        Comparison::Less | Comparison::Within => return Err(ImportError::EmptyEdge(i)),
        Comparison::Greater => {}
    }
    let offset = larger_exact(
        start,
        end,
        "distances of the two vertices from the curve, the larger of which bounds both; a tie changes nothing",
    );
    Ok(((t0, t1), offset))
}

/// The range in which the parameters of the vertices of an edge on `curve` are sought: one period of a periodic
/// curve, the whole line, the knot range of a NURBS curve. Empty for curves a file does not give.
///
/// A NURBS curve gets its knot range, not [`CurveEval::principal_range`]: a file gives only that range, while the
/// continuation beyond it belongs to the definition of the curve in the kernel, and a vertex just beyond the end
/// would be projected onto the continuation instead of being reported as the distance from the curve.
fn natural_range(curve: &Curve) -> Option<(f64, f64)> {
    match curve {
        Curve::Line(_) | Curve::Circle(_) | Curve::Ellipse(_) => {
            curve.principal_range(f64::NEG_INFINITY, f64::INFINITY).map(Range::ends)
        }
        Curve::Nurbs(n) => Some(n.knots().range()),
        Curve::Surface(_) => None,
    }
}

/// Fails for a description with a vertex outside the model space, or with a face that is the whole of a closed surface
/// that reaches out of it. An edge or a face can reach a little farther than its vertices, up to about the size of the
/// model, which the margin of [`pm_numerics::MODEL_EXTENT`] takes.
///
/// # Preconditions
/// The description passed [`check_faces`]: a face without loops lies on a surface that closes by itself.
///
/// # Errors
/// [`ImportError::OutsideModel`] with the coordinate that lies farthest out.
///
/// # Cost
/// O(vertices + faces).
fn check_extent(spec: &BoundarySpec) -> Result<(), ImportError> {
    let whole = |face: &&BoundaryFace| face.loops.is_empty();
    let bounds = spec
        .faces()
        .filter(whole)
        .map(|face| {
            let surface = &face.surface;
            surface.bounding_box(surface.principal_region(Box2::unbounded()))
        })
        .fold(Box3::from_points(spec.vertices.iter().copied()), |all, one| {
            all.union(&one)
        });
    if Box3::model_space().contains_box(&bounds) {
        return Ok(());
    }
    let coordinate = larger_exact(
        bounds.min.max_norm(),
        bounds.max.max_norm(),
        "the farthest coordinates of the two corners of one box, of which the larger is told",
    );
    Err(ImportError::OutsideModel { coordinate })
}

/// Fails for a face on a surface without the fitting of curves in its parameter plane, for a face that runs through an
/// edge twice in the same direction (or more than twice: no boundary of a face runs so), for a face without loops on a
/// surface that does not close by itself ([`Surface::closes_by_itself`]) and for a point of a face off its surface;
/// then for the first edge through which more than [`LANES_PER_EDGE`] lanes run over all faces.
///
/// # Cost
/// O(lanes · log) for the uses of the edges per face, and one count per edge.
fn check_faces(spec: &BoundarySpec) -> Result<(), ImportError> {
    let mut lanes = vec![0_usize; spec.edges.len()];
    for (i, face) in spec.faces().enumerate() {
        if matches!(
            face.surface,
            Surface::Extrusion(_) | Surface::Sweep(_) | Surface::Loft(_) | Surface::GuidedLoft(_)
        ) {
            return Err(ImportError::UnsupportedSurface(i));
        }
        let mut uses: BTreeMap<usize, (usize, usize)> = BTreeMap::new();
        for &(e, direction) in face.loops.iter().flatten() {
            lanes[e] += 1;
            let (along, against) = uses.entry(e).or_default();
            match direction {
                Direction::Along => *along += 1,
                Direction::Against => *against += 1,
            }
        }
        if uses.values().any(|&(along, against)| along > 1 || against > 1) {
            return Err(ImportError::Seam(i));
        }
        if face.loops.is_empty() && !face.surface.closes_by_itself() {
            return Err(ImportError::Unbounded(i));
        }
        if !face.points.is_empty() {
            // A surface without an inverse in closed form over the region its definition gives, not its continuation.
            let whole = face
                .surface
                .defined_region()
                .unwrap_or_else(|| face.surface.principal_region(Box2::unbounded()));
            for &point in &face.points {
                let (_, deviation) = face.surface.project(point, whole);
                checked_tolerance(deviation, ImportCell::Face(i), MAX_LOCAL_TOL)?;
            }
        }
    }
    match lanes.iter().position(|&count| count > LANES_PER_EDGE) {
        Some(edge) => Err(ImportError::NonManifold(edge)),
        None => Ok(()),
    }
}

/// The curve of the lane of edge `e` in the parameter plane of `surface`: exact where the curve lies in a plane,
/// otherwise fitted, closed over a whole period for a closed edge.
fn lane_curve(spec: &BoundarySpec, e: usize, t0: f64, t1: f64, surface: &Surface) -> Result<PCurve, IntersectionError> {
    let edge = &spec.edges[e];
    // Periodic over one period of the curve; a closed edge on a curve without a period (a closed B-spline) runs over
    // its whole range and gets a curve in the parameter plane that ends where it starts, up to the winding.
    let closed = edge.start == edge.end && edge.curve.period().is_some();
    curve_on(&edge.curve, t0, t1, closed, surface)
}

/// The curve of `curve` over [t0, t1] in the parameter plane of `surface`, with the parameter of the curve: exact where
/// the curve lies in a plane, otherwise fitted ([`GeometricAlgorithmsCurve::pcurve_on`]), periodic over the range for
/// a `closed` one.
fn curve_on(curve: &Curve, t0: f64, t1: f64, closed: bool, surface: &Surface) -> Result<PCurve, IntersectionError> {
    if let Surface::Plane(plane) = surface
        && let Some((pcurve, _shift)) = curve.in_plane(plane, t0, t1)
    {
        // Within the linear resolution, the least tolerance of an edge, which the imported edge therefore holds.
        return Ok(pcurve);
    }
    curve.pcurve_on(surface, t0, t1, closed).map(|(pcurve, _)| pcurve)
}

#[cfg(test)]
mod tests {
    use std::f64::consts::TAU;

    use pm_geometry::{Circle, Cylinder, Frame, Line, Plane, Sphere};
    use pm_naming::Token;
    use pm_numerics::{MIN_FEATURE_FACTOR, MODEL_EXTENT};
    use pm_oriented_geometry::prelude::*;

    use super::*;
    use crate::OperationsWorld;

    /// The name of an imported object: the cell as a number, so that every object has its own.
    fn named(cell: ImportCell) -> Option<Name> {
        let (kind, n) = match cell {
            ImportCell::Body(i) => (Token::Body, i),
            ImportCell::Face(i) => (Token::Face, i),
            ImportCell::Edge(i) => (Token::Line, i),
            ImportCell::Vertex(i) => (Token::Point, i),
        };
        Some(Name::numbered(None, kind, n as u32 + 1))
    }

    /// A box from the origin to `size`, its faces oriented as a file gives them (outward), the edges along +x, +y, +z.
    fn block(size: Vec3) -> BoundarySpec {
        let corner = |i: usize| {
            Vec3::new(
                size.x * (i & 1) as f64,
                size.y * ((i >> 1) & 1) as f64,
                size.z * (i >> 2) as f64,
            )
        };
        let vertices: Vec<Vec3> = (0..8).map(corner).collect();
        let mut edges = Vec::new();
        let mut edge_of = std::collections::BTreeMap::new();
        for a in 0..8usize {
            for bit in [1usize, 2, 4] {
                if a & bit == 0 {
                    let b = a | bit;
                    let direction = vertices[b] - vertices[a];
                    let curve = Curve::Line(Line::new(vertices[a], direction * (1.0 / direction.length())));
                    edge_of.insert((a, b), edges.len());
                    edges.push(BoundaryEdge {
                        curve,
                        start: a,
                        end: b,
                    });
                }
            }
        }
        // Per face: the corners counterclockwise seen from outside, and the frame of its plane with the normal out.
        let faces = [
            ([0usize, 2, 3, 1], -Vec3::Z, Vec3::ZERO),
            ([4, 5, 7, 6], Vec3::Z, Vec3::new(0.0, 0.0, size.z)),
            ([0, 1, 5, 4], -Vec3::Y, Vec3::ZERO),
            ([2, 6, 7, 3], Vec3::Y, Vec3::new(0.0, size.y, 0.0)),
            ([0, 4, 6, 2], -Vec3::X, Vec3::ZERO),
            ([1, 3, 7, 5], Vec3::X, Vec3::new(size.x, 0.0, 0.0)),
        ];
        let faces = faces
            .iter()
            .map(|(corners, normal, origin)| {
                let lanes = (0..4)
                    .map(|k| {
                        let (a, b) = (corners[k], corners[(k + 1) % 4]);
                        match edge_of.get(&(a, b)) {
                            Some(&e) => (e, Direction::Along),
                            None => (edge_of[&(b, a)], Direction::Against),
                        }
                    })
                    .collect();
                let x = if normal.x == 0.0 { Vec3::X } else { Vec3::Y };
                let frame = Frame::new(*origin, *normal, x).expect("not parallel");
                BoundaryFace {
                    surface: Surface::Plane(Plane::new(frame)),
                    facing: Facing::Outward,
                    loops: vec![lanes],
                    points: Vec::new(),
                }
            })
            .collect();
        BoundarySpec {
            sheets: Vec::new(),
            vertices,
            edges,
            solids: vec![BoundarySolid { shells: vec![faces] }],
        }
    }

    /// A cylinder of radius `r` about z from 0 to `h`: two closed circle edges with one vertex each, the mantle with
    /// two loops, the bottom and the top plane.
    fn cylinder(r: f64, h: f64) -> BoundarySpec {
        let frame = |z: f64| Frame::new(Vec3::new(0.0, 0.0, z), Vec3::Z, Vec3::X).expect("not parallel");
        let circle = |z: f64| Curve::Circle(Circle::new(frame(z), r));
        let vertices = vec![Vec3::new(r, 0.0, 0.0), Vec3::new(r, 0.0, h)];
        let edges = vec![
            BoundaryEdge {
                curve: circle(0.0),
                start: 0,
                end: 0,
            },
            BoundaryEdge {
                curve: circle(h),
                start: 1,
                end: 1,
            },
        ];
        let faces = vec![
            BoundaryFace {
                surface: Surface::Cylinder(Cylinder::new(frame(0.0), r)),
                facing: Facing::Outward,
                loops: vec![vec![(0, Direction::Along)], vec![(1, Direction::Against)]],
                points: Vec::new(),
            },
            BoundaryFace {
                surface: Surface::Plane(Plane::new(frame(0.0))),
                facing: Facing::Inward,
                loops: vec![vec![(0, Direction::Against)]],
                points: Vec::new(),
            },
            BoundaryFace {
                surface: Surface::Plane(Plane::new(frame(h))),
                facing: Facing::Outward,
                loops: vec![vec![(1, Direction::Along)]],
                points: Vec::new(),
            },
        ];
        BoundarySpec {
            sheets: Vec::new(),
            vertices,
            edges,
            solids: vec![BoundarySolid { shells: vec![faces] }],
        }
    }

    fn volume(world: &World, body: BodyId) -> f64 {
        world.body(body).mass_properties(1e-9).expect("converges").volume
    }

    #[test]
    fn a_box_imports_as_a_valid_solid_with_its_volume() {
        let mut world = World::new();
        let bodies = world
            .import_bodies(&block(Vec3::new(2.0, 3.0, 4.0)), named)
            .expect("imports");
        assert_eq!(bodies.len(), 1);
        assert_eq!(world.deep_check(None), vec![]);
        assert!((volume(&world, bodies[0]) - 24.0).abs() < 1e-8);
    }

    #[test]
    fn a_cylinder_with_closed_edges_imports_with_fitted_curves_on_the_mantle() {
        let mut world = World::new();
        let bodies = world.import_bodies(&cylinder(2.0, 3.0), named).expect("imports");
        assert_eq!(world.deep_check(None), vec![]);
        let edge = world.body(bodies[0]).edges().next().expect("an edge");
        assert_eq!((edge.t0(), edge.t1() - edge.t0()), (0.0, TAU));
        let expected = std::f64::consts::PI * 4.0 * 3.0;
        assert!((volume(&world, bodies[0]) - expected).abs() < 1e-7);
    }

    #[test]
    fn an_inward_shell_is_turned_outward() {
        let mut spec = block(Vec3::new(1.0, 1.0, 1.0));
        for face in &mut spec.solids[0].shells[0] {
            face.facing = face.facing.reversed();
            for lanes in &mut face.loops {
                lanes.reverse();
                for lane in lanes.iter_mut() {
                    lane.1 = lane.1.reversed();
                }
            }
        }
        let mut world = World::new();
        let bodies = world.import_bodies(&spec, named).expect("imports");
        assert_eq!(world.deep_check(None), vec![]);
        assert!((volume(&world, bodies[0]) - 1.0).abs() < 1e-9);
    }

    #[test]
    fn a_cavity_is_turned_inward() {
        let mut spec = block(Vec3::new(4.0, 4.0, 4.0));
        let inner = block(Vec3::new(1.0, 1.0, 1.0));
        let offset = spec.vertices.len();
        let first_edge = spec.edges.len();
        spec.vertices
            .extend(inner.vertices.iter().map(|&p| p + Vec3::new(1.0, 1.0, 1.0)));
        for e in &inner.edges {
            let Curve::Line(line) = &e.curve else {
                unreachable!("a box has lines")
            };
            spec.edges.push(BoundaryEdge {
                curve: Curve::Line(Line::new(line.origin() + Vec3::new(1.0, 1.0, 1.0), line.direction())),
                start: e.start + offset,
                end: e.end + offset,
            });
        }
        let mut cavity = inner.solids[0].shells[0].clone();
        for face in &mut cavity {
            let Surface::Plane(plane) = &face.surface else {
                unreachable!("a box has planes")
            };
            let f = plane.frame();
            let moved = Frame::new(f.origin() + Vec3::new(1.0, 1.0, 1.0), f.z(), f.x()).expect("not parallel");
            face.surface = Surface::Plane(Plane::new(moved));
            for lanes in &mut face.loops {
                for lane in lanes.iter_mut() {
                    lane.0 += first_edge;
                }
            }
        }
        spec.solids[0].shells.push(cavity);
        let mut world = World::new();
        let bodies = world.import_bodies(&spec, named).expect("imports");
        assert_eq!(world.deep_check(None), vec![]);
        assert!((volume(&world, bodies[0]) - 63.0).abs() < 1e-8);
    }

    #[test]
    fn a_vertex_off_its_curve_is_measured_into_the_tolerance() {
        let mut spec = block(Vec3::new(1.0, 1.0, 1.0));
        spec.vertices[7] = spec.vertices[7] + Vec3::new(1e-4, 0.0, 0.0);
        let mut world = World::new();
        let bodies = world.import_bodies(&spec, named).expect("imports");
        assert_eq!(world.deep_check(None), vec![]);
        let tol = world
            .body(bodies[0])
            .faces()
            .flat_map(|f| f.lanes().filter_map(|l| l.start_vertex()).collect::<Vec<_>>())
            .map(|v| v.tolerance())
            .fold(0.0, f64::max);
        assert!(tol > LINEAR_RESOLUTION && tol <= 2e-4, "{tol}");
    }

    #[test]
    fn a_vertex_far_off_its_curve_fails() {
        let mut spec = block(Vec3::new(1.0, 1.0, 1.0));
        spec.vertices[7] = spec.vertices[7] + Vec3::new(0.1, 0.0, 0.0);
        let error = World::new().import_bodies(&spec, named).expect_err("fails");
        assert!(matches!(error, ImportError::VertexOffCurve { .. }), "{error:?}");
    }

    /// A lune on a sphere of radius `r` about the origin: two half circles from the top to the bottom, through −x and
    /// through +y, the axis of the sphere given by `frame`.
    fn lune_face(frame: Frame, r: f64) -> BoundarySpec {
        let half_circle = |through: Vec3| {
            let frame = Frame::from_axes(Vec3::ZERO, Vec3::Z, through, Vec3::Z.cross(through));
            Curve::Circle(Circle::new(frame, r))
        };
        let edge = |through: Vec3| BoundaryEdge {
            curve: half_circle(through),
            start: 0,
            end: 1,
        };
        BoundarySpec {
            sheets: Vec::new(),
            vertices: vec![Vec3::Z * r, -Vec3::Z * r],
            edges: vec![edge(-Vec3::X), edge(Vec3::Y)],
            solids: vec![BoundarySolid {
                shells: vec![vec![BoundaryFace {
                    surface: Surface::Sphere(Sphere::new(frame, r)),
                    facing: Facing::Outward,
                    loops: vec![vec![(0, Direction::Along), (1, Direction::Against)]],
                    points: Vec::new(),
                }]],
            }],
        }
    }

    #[test]
    fn a_sphere_with_a_pole_on_an_edge_of_its_face_gets_its_poles_off_the_face() {
        let r = 5.0;
        let frame = Frame::new(Vec3::ZERO, -Vec3::X, Vec3::Z).expect("not parallel");
        let spec = lune_face(frame, r);
        let face = &spec.solids[0].shells[0][0];
        let Surface::Sphere(sphere) = surface_for_lanes(&spec, face) else {
            panic!("a sphere stays a sphere");
        };
        assert_eq!(sphere.radius(), r);
        assert_eq!(sphere.frame().origin(), Vec3::ZERO);
        // The poles lie at least 45° from every point of both half circles, so also from their tips and middles.
        let axis = sphere.frame().z();
        for p in [Vec3::Z, -Vec3::Z, -Vec3::X, Vec3::Y] {
            assert!(axis.dot(p).abs() < 0.71, "{axis:?} against {p:?}");
        }
        for e in 0..spec.edges.len() {
            let ((t0, t1), _) = edge_range(&spec, e).expect("a half circle has a range");
            let surface = Surface::Sphere(sphere);
            assert!(
                lane_curve(&spec, e, t0, t1, &surface).is_ok(),
                "no pole lies on the edge {e}"
            );
        }
    }

    #[test]
    fn a_sphere_with_its_poles_off_the_edges_of_its_face_stays_as_the_file_gives_it() {
        // The tips of the lune on the poles end its edges, they do not lie inside them.
        let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
        let spec = lune_face(frame, 5.0);
        let face = &spec.solids[0].shells[0][0];
        assert_eq!(surface_for_lanes(&spec, face), face.surface);
    }

    /// The cylinder of [`cylinder`] as another system writes it: its mantle with one loop that runs around the bottom
    /// rim, up a seam line between the vertices of the rims, back around the top rim and down the seam again. The
    /// vertices and the seam lie at `angle` about the axis, from the x axis of the cylinder.
    fn seamed_cylinder(r: f64, h: f64, angle: f64) -> BoundarySpec {
        let mut spec = cylinder(r, h);
        let (sin, cos) = pm_numerics::sin_cos(angle);
        spec.vertices = vec![Vec3::new(r * cos, r * sin, 0.0), Vec3::new(r * cos, r * sin, h)];
        let bottom = spec.vertices[0];
        spec.edges.push(BoundaryEdge {
            curve: Curve::Line(Line::new(bottom, Vec3::Z)),
            start: 0,
            end: 1,
        });
        spec.solids[0].shells[0][0].loops = vec![vec![
            (0, Direction::Along),
            (2, Direction::Along),
            (1, Direction::Against),
            (2, Direction::Against),
        ]];
        spec
    }

    /// The numbers of faces, edges and vertices of `body`.
    fn counts(world: &World, body: BodyId) -> (usize, usize, usize) {
        let b = world.body(body);
        (b.faces().count(), b.edges().count(), b.vertices().count())
    }

    #[test]
    fn the_seam_of_a_cylinder_is_a_slit_that_goes_and_leaves_both_rims() {
        // The special case against the general one: the cylinder written with a seam is the cylinder written without.
        // The seam where the cylinder has its own, at the angle 0, and elsewhere.
        let mut plain = World::new();
        let general = plain.import_bodies(&cylinder(2.0, 3.0), named).expect("imports")[0];
        for angle in [0.0, 1.0, 4.0] {
            let mut world = World::new();
            let body = world
                .import_bodies(&seamed_cylinder(2.0, 3.0, angle), named)
                .expect("imports")[0];
            assert_eq!(world.deep_check(None), vec![], "seam at {angle}");
            assert_eq!(counts(&world, body), counts(&plain, general));
            assert_eq!(counts(&world, body), (3, 2, 2));
            let mantle = world
                .body(body)
                .faces()
                .find(|f| matches!(f.surface(), Surface::Cylinder(_)))
                .expect("the mantle");
            assert_eq!(mantle.loops().count(), 2);
            assert!(
                (volume(&world, body) - volume(&plain, general)).abs() < 1e-9,
                "seam at {angle}"
            );
        }
    }

    #[test]
    fn a_slit_that_ends_inside_its_face_goes_with_its_tip() {
        // A line from the corner (0, 0, 1) into the top of the unit box, there and back in the loop of the top.
        let mut spec = block(Vec3::new(1.0, 1.0, 1.0));
        let tip = Vec3::new(0.5, 0.5, 1.0);
        let direction = (tip - spec.vertices[4]).normalized().expect("distinct points");
        spec.vertices.push(tip);
        spec.edges.push(BoundaryEdge {
            curve: Curve::Line(Line::new(spec.vertices[4], direction)),
            start: 4,
            end: 8,
        });
        let slit = spec.edges.len() - 1;
        let top = &mut spec.solids[0].shells[0][1].loops[0];
        top.insert(0, (slit, Direction::Against));
        top.insert(0, (slit, Direction::Along));
        let mut world = World::new();
        let body = world.import_bodies(&spec, named).expect("imports")[0];
        assert_eq!(world.deep_check(None), vec![]);
        assert_eq!(counts(&world, body), (6, 12, 8));
        assert!((volume(&world, body) - 1.0).abs() < 1e-9);
    }

    #[test]
    fn a_whole_sphere_written_with_a_seam_between_its_poles_has_no_loop() {
        // One face with the half circle from the south pole to the north pole there and back: the slit is its loop
        // alone, and goes with both its vertices.
        let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
        let meridian = Frame::new(Vec3::ZERO, Vec3::Y, -Vec3::Z).expect("not parallel");
        let spec = BoundarySpec {
            sheets: Vec::new(),
            vertices: vec![Vec3::new(0.0, 0.0, -2.0), Vec3::new(0.0, 0.0, 2.0)],
            edges: vec![BoundaryEdge {
                curve: Curve::Circle(Circle::new(meridian, 2.0)),
                start: 0,
                end: 1,
            }],
            solids: vec![BoundarySolid {
                shells: vec![vec![BoundaryFace {
                    surface: Surface::Sphere(Sphere::new(frame, 2.0)),
                    facing: Facing::Outward,
                    loops: vec![vec![(0, Direction::Along), (0, Direction::Against)]],
                    points: Vec::new(),
                }]],
            }],
        };
        let mut world = World::new();
        let body = world.import_bodies(&spec, named).expect("imports")[0];
        assert_eq!(world.deep_check(None), vec![]);
        assert_eq!(counts(&world, body), (1, 0, 0));
        let face = world.body(body).faces().next().expect("the sphere");
        assert_eq!(face.loops().count(), 0);
        let expected = 4.0 / 3.0 * std::f64::consts::PI * 8.0;
        assert!((volume(&world, body) - expected).abs() < 1e-6);
    }

    #[test]
    fn a_face_through_an_edge_twice_the_same_way_fails_as_a_seam() {
        let mut spec = cylinder(1.0, 1.0);
        spec.solids[0].shells[0][1].loops[0].push((0, Direction::Against));
        let error = World::new().import_bodies(&spec, named).expect_err("fails");
        assert_eq!(error, ImportError::Seam(1));
    }

    #[test]
    fn an_edge_with_a_third_lane_fails_as_no_manifold() {
        // The bottom of the cylinder runs through its rim there and back, and the mantle once more.
        let mut spec = cylinder(1.0, 1.0);
        spec.solids[0].shells[0][1].loops[0].push((0, Direction::Along));
        let error = World::new().import_bodies(&spec, named).expect_err("fails");
        assert_eq!(error, ImportError::NonManifold(0));
        // Three faces at one edge of a box: its top once more, as a face of its own.
        let mut spec = block(Vec3::new(1.0, 1.0, 1.0));
        let again = spec.solids[0].shells[0][1].clone();
        let first = again.loops[0][0].0;
        spec.solids[0].shells[0].push(again);
        let error = World::new().import_bodies(&spec, named).expect_err("fails");
        let ImportError::NonManifold(edge) = error else {
            panic!("no manifold, got {error:?}");
        };
        assert!(spec.solids[0].shells[0][1].loops[0].iter().any(|&(e, _)| e == edge));
        assert!(edge <= first || spec.solids[0].shells[0][1].loops[0].len() == 4);
    }

    #[test]
    fn an_edge_without_length_fails() {
        let mut spec = block(Vec3::new(1.0, 1.0, 1.0));
        spec.vertices[1] = spec.vertices[0];
        let error = World::new().import_bodies(&spec, named).expect_err("fails");
        assert!(matches!(error, ImportError::EmptyEdge(_)), "{error:?}");
    }

    #[test]
    fn a_closed_edge_on_a_closed_b_spline_runs_over_its_whole_range() {
        // A loop of a cubic in z = 0 from the origin round to it: one vertex at both ends, as a file writes a closed
        // curve without a periodic form. Projected, the vertex would give both ends the same parameter.
        let knots = pm_geometry::KnotVector::new(3, vec![0.0, 0.0, 0.0, 0.0, 1.0, 2.0, 2.0, 2.0, 2.0], false)
            .expect("valid knots");
        let points = vec![
            Vec3::ZERO,
            Vec3::new(2.0, -1.0, 0.0),
            Vec3::new(3.0, 0.0, 0.0),
            Vec3::new(2.0, 1.0, 0.0),
            Vec3::ZERO,
        ];
        let curve = pm_geometry::NurbsCurve::new(std::sync::Arc::new(knots), points, Vec::new()).expect("regular");
        let curve = Curve::Nurbs(std::sync::Arc::new(curve));
        let mut spec = BoundarySpec {
            sheets: Vec::new(),
            vertices: vec![Vec3::new(0.0, 0.0, 1e-7)],
            edges: vec![BoundaryEdge {
                curve,
                start: 0,
                end: 0,
            }],
            solids: Vec::new(),
        };
        assert_eq!(spec.edge_range(0), Ok(((0.0, 2.0), 1e-7)));
        // Between two vertices on the same curve, the edge is still where they project.
        spec.vertices.push(Vec3::new(3.0, 0.0, 0.0));
        spec.edges[0].end = 1;
        let ((t0, t1), _) = spec.edge_range(0).expect("an edge with a length");
        assert_eq!(t0, 0.0);
        assert!((t1 - 1.0).abs() < 1e-9, "{t1}");
        // From the middle up to the point where the curve closes: the end of its range, where a projection would give
        // its start.
        (spec.edges[0].start, spec.edges[0].end) = (1, 0);
        let ((t0, t1), _) = spec.edge_range(0).expect("an edge with a length");
        assert!((t0 - 1.0).abs() < 1e-9 && t1 == 2.0, "{t0}, {t1}");
    }

    #[test]
    fn a_vertex_a_rounding_error_off_the_other_end_gives_no_near_empty_edge() {
        // The end of an edge a hair beside its start: within the parameter resolution, no length.
        let mut spec = block(Vec3::new(1.0, 1.0, 1.0));
        spec.vertices[1] = spec.vertices[0] + Vec3::new(1e-12, 0.0, 0.0);
        let error = World::new().import_bodies(&spec, named).expect_err("fails");
        assert!(matches!(error, ImportError::EmptyEdge(_)), "{error:?}");
        // On a circle two distinct vertices at the same place, the end a rounding error before the start.
        let mut spec = cylinder(1.0, 1.0);
        spec.vertices.push(spec.vertices[0] - Vec3::new(0.0, 1e-13, 0.0));
        spec.edges[0].end = 2;
        let error = World::new().import_bodies(&spec, named).expect_err("fails");
        assert_eq!(error, ImportError::EmptyEdge(0));
    }

    #[test]
    fn a_curve_or_a_surface_a_file_does_not_give_fails() {
        let mut spec = cylinder(1.0, 1.0);
        let on_plane = pm_geometry::SurfaceCurve::new(
            Surface::Plane(Plane::new(
                Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel"),
            )),
            pm_geometry::PCurve::Line2(pm_geometry::Line2::new(
                pm_numerics::Vec2::ZERO,
                pm_numerics::Vec2::new(1.0, 0.0),
            )),
        );
        spec.edges[1].curve = Curve::Surface(std::sync::Arc::new(on_plane));
        let error = World::new().import_bodies(&spec, named).expect_err("fails");
        assert_eq!(error, ImportError::UnsupportedCurve(1));
        let mut spec = block(Vec3::new(1.0, 1.0, 1.0));
        // A circle swept obliquely to its axis: a surface of extrusion.
        let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
        let circle = Curve::Circle(Circle::new(frame, 1.0));
        let swept = circle.extrude(Vec3::new(1.0, 0.0, 1.0), LINEAR_RESOLUTION).surface;
        assert!(matches!(swept, Surface::Extrusion(_)));
        spec.solids[0].shells[0][2].surface = swept;
        let error = World::new().import_bodies(&spec, named).expect_err("fails");
        assert_eq!(error, ImportError::UnsupportedSurface(2));
    }

    #[test]
    fn a_lane_that_cannot_be_fitted_fails() {
        // The top of the box on a sphere whose pole lies inside an edge of it: there the inverse of the curve jumps
        // by half a period in u, which no curve in the parameter plane follows.
        let mut spec = block(Vec3::new(2.0, 1.0, 1.0));
        let frame = Frame::new(Vec3::new(1.0, 0.0, 0.0), Vec3::Z, Vec3::X).expect("not parallel");
        spec.solids[0].shells[0][1].surface = Surface::Sphere(pm_geometry::Sphere::new(frame, 1.0));
        let error = World::new().import_bodies(&spec, named).expect_err("fails");
        assert!(matches!(error, ImportError::Fit { face: 1, .. }), "{error:?}");
    }

    /// The unit box with the curve of its edge from corner 4 (0, 0, 1) to corner 5 (1, 0, 1) bent out of both its
    /// faces: a parabola through the corners whose middle lies `bulge` beside the edge along (0, −1, 1) / √2.
    fn bent(bulge: f64) -> (BoundarySpec, usize) {
        let mut spec = block(Vec3::new(1.0, 1.0, 1.0));
        let e = spec
            .edges
            .iter()
            .position(|e| (e.start, e.end) == (4, 5))
            .expect("the box has the edge");
        let knots = pm_geometry::KnotVector::new(2, vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0], false).expect("valid knots");
        let out = Vec3::new(0.0, -1.0, 1.0).normalized().expect("not zero");
        // The middle of a quadratic Bézier curve is half way from the chord to its middle control point.
        let middle = Vec3::new(0.5, 0.0, 1.0) + out * (2.0 * bulge);
        let points = vec![spec.vertices[4], middle, spec.vertices[5]];
        let curve = pm_geometry::NurbsCurve::new(std::sync::Arc::new(knots), points, Vec::new()).expect("regular");
        spec.edges[e].curve = Curve::Nurbs(std::sync::Arc::new(curve));
        (spec, e)
    }

    /// The search for the curve of an edge stays about the edge, also around a surface: a quarter of the circle in
    /// which a cylinder of radius 2 meets the plane z = 1, across the seam of the cylinder, is sought over a little
    /// more than a quarter of its turn, beginning in its first period, and found there as one branch between its two
    /// ends. A whole circle is sought over one period.
    #[test]
    fn the_curve_of_an_edge_is_sought_about_the_edge_also_around_a_periodic_surface() {
        use std::f64::consts::{FRAC_PI_2, FRAC_PI_4, TAU};
        let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
        let cylinder = Surface::Cylinder(pm_geometry::Cylinder::new(frame, 2.0));
        let plane = Surface::Plane(Plane::new(
            Frame::new(Vec3::new(0.0, 0.0, 1.0), Vec3::Z, Vec3::X).expect("not parallel"),
        ));
        let at = Frame::new(Vec3::new(0.0, 0.0, 1.0), Vec3::Z, Vec3::X).expect("not parallel");
        let circle = Curve::Circle(pm_geometry::Circle::new(at, 2.0));
        let ends = [circle.eval(-FRAC_PI_4), circle.eval(FRAC_PI_4)];
        let region =
            region_about(&circle, (-FRAC_PI_4, FRAC_PI_4), [&cylinder, &plane], &ends).expect("on both surfaces");
        let (u0, u1) = (region.uv_a.min.x, region.uv_a.max.x);
        assert!((0.0..TAU).contains(&u0), "begins in the first period: {u0}");
        assert!(
            u1 - u0 > FRAC_PI_2 && u1 - u0 < FRAC_PI_2 + 0.1,
            "about the quarter: {u0} to {u1}"
        );
        assert!(
            u0 < TAU - FRAC_PI_4 && u1 > TAU + FRAC_PI_4,
            "the quarter across the seam: {u0} to {u1}"
        );
        let hints = Hints {
            through: ends.to_vec(),
            known: Vec::new(),
            touching: Vec::new(),
            ..Hints::default()
        };
        let x = cylinder
            .intersect(&plane, &region, &hints, LINEAR_RESOLUTION)
            .expect("a circle");
        let between: Vec<_> = x
            .branches
            .iter()
            .filter(|b| matches!(b.ends, BranchEnds::Open(s, e) if x.points[s].hint.is_some() && x.points[e].hint.is_some()))
            .collect();
        assert_eq!(between.len(), 1, "one branch between the ends: {:?}", x.branches.len());
        let middle = between[0].curve.eval((between[0].t0 + between[0].t1) / 2.0);
        assert!(middle.dist(Vec3::new(2.0, 0.0, 1.0)) < 1e-9, "{middle:?}");
        // The whole circle: one period of the cylinder.
        let whole = region_about(&circle, (0.0, TAU), [&cylinder, &plane], &[circle.eval(0.0)]).expect("on both");
        assert_eq!((whole.uv_a.min.x, whole.uv_a.max.x), (0.0, TAU));
    }

    #[test]
    fn an_edge_beside_both_its_faces_is_replaced_by_their_intersection() {
        // Twice the largest tolerance out of both faces: the curve stands for the line where the faces meet.
        let (spec, e) = bent(2.0 * MAX_LOCAL_TOL);
        let mut world = World::new();
        let bodies = world.import_bodies(&spec, named).expect("imports");
        assert_eq!(world.deep_check(None), vec![]);
        assert!((volume(&world, bodies[0]) - 1.0).abs() < 1e-9);
        let edge = world
            .body(bodies[0])
            .edges()
            .find(|x| x.name() == named(ImportCell::Edge(e)).as_ref())
            .expect("the edge");
        assert!(edge.tolerance() <= LINEAR_RESOLUTION, "{}", edge.tolerance());
        assert!(
            edge.curve()
                .eval((edge.t0() + edge.t1()) / 2.0)
                .dist(Vec3::new(0.5, 0.0, 1.0))
                < 1e-9
        );
        // A line beside both faces misses its vertices as well: replaced the same way.
        let mut spec = block(Vec3::new(1.0, 1.0, 1.0));
        let shifted = Line::new(Vec3::new(0.0, -2e-3, 1.0 + 2e-3), Vec3::X);
        spec.edges[e].curve = Curve::Line(shifted);
        let mut world = World::new();
        let bodies = world.import_bodies(&spec, named).expect("imports");
        assert_eq!(world.deep_check(None), vec![]);
        assert!((volume(&world, bodies[0]) - 1.0).abs() < 1e-9);
    }

    /// The unit box with its edge between the side y = 0 and the top z = 1 rounded by a patch, quadratic both ways,
    /// that ends touching both planes: (u, v² R(u), 1 − (1 − v)² R(u)) with the width R(u) = 0.5 + 0.4 u (1 − u) of
    /// the round, so that its rim v = 1 is a parabola in the top and its rim v = 0 one in the side. The curve of the
    /// edge along the rim in the top is bent out of both faces: its middle lies `bulge` above them. Returns the
    /// description and the index of that edge.
    fn rounded(bulge: f64) -> (BoundarySpec, usize) {
        use std::sync::Arc;

        use Direction::{Against, Along};
        use pm_geometry::{KnotVector, NurbsCurve, NurbsSurface};

        // The widths of the round at the control points along the edge: R(u) in the Bernstein basis.
        let widths = [0.5, 0.7, 0.5];
        let ends = [0.0, 1.0];
        let quadratic = Arc::new(KnotVector::new(2, vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0], false).expect("valid knots"));
        // Per end x of the box: the corners of its profile A, B, C, then D in the top and E in the side, where the
        // round begins.
        let vertices: Vec<Vec3> = ends
            .iter()
            .flat_map(|&x| {
                [
                    Vec3::new(x, 0.0, 0.0),
                    Vec3::new(x, 1.0, 0.0),
                    Vec3::new(x, 1.0, 1.0),
                    Vec3::new(x, widths[0], 1.0),
                    Vec3::new(x, 0.0, 1.0 - widths[0]),
                ]
            })
            .collect();
        let line = |start: usize, end: usize| {
            let direction = vertices[end] - vertices[start];
            BoundaryEdge {
                curve: Curve::Line(Line::new(vertices[start], direction * (1.0 / direction.length()))),
                start,
                end,
            }
        };
        let parabola = |start: usize, end: usize, middle: Vec3| {
            let points = vec![vertices[start], middle, vertices[end]];
            let curve = NurbsCurve::new(quadratic.clone(), points, Vec::new()).expect("regular");
            BoundaryEdge {
                curve: Curve::Nurbs(Arc::new(curve)),
                start,
                end,
            }
        };
        // Per end: A → B, B → C, C → D, the profile of the round E → D, A → E; then the five edges along x, of which
        // those through D and E are the rims of the round.
        let mut edges = Vec::new();
        for (end, &x) in ends.iter().enumerate() {
            let at = |corner: usize| 5 * end + corner;
            edges.extend([
                line(at(0), at(1)),
                line(at(1), at(2)),
                line(at(2), at(3)),
                parabola(at(4), at(3), Vec3::new(x, 0.0, 1.0)),
                line(at(0), at(4)),
            ]);
        }
        edges.extend([line(0, 5), line(1, 6), line(2, 7)]);
        // The middle of a quadratic Bézier curve is half way from the chord to its middle control point.
        let bent = edges.len();
        edges.push(parabola(3, 8, Vec3::new(0.5, widths[1], 1.0 + 2.0 * bulge)));
        edges.push(parabola(4, 9, Vec3::new(0.5, 0.0, 1.0 - widths[1])));
        let points = widths
            .iter()
            .enumerate()
            .flat_map(|(i, &r)| {
                let x = i as f64 / 2.0;
                [Vec3::new(x, 0.0, 1.0 - r), Vec3::new(x, 0.0, 1.0), Vec3::new(x, r, 1.0)]
            })
            .collect();
        let patch = NurbsSurface::new(quadratic.clone(), quadratic.clone(), points, Vec::new()).expect("regular");
        let plane = |origin: Vec3, normal: Vec3, x: Vec3| {
            Surface::Plane(Plane::new(Frame::new(origin, normal, x).expect("not parallel")))
        };
        let face = |surface: Surface, lanes: Vec<(usize, Direction)>| BoundaryFace {
            surface,
            facing: Facing::Outward,
            loops: vec![lanes],
            points: Vec::new(),
        };
        // Every loop counterclockwise seen from outside.
        let faces = vec![
            face(
                plane(Vec3::ZERO, -Vec3::Z, Vec3::X),
                vec![(0, Along), (11, Along), (5, Against), (10, Against)],
            ),
            face(
                plane(Vec3::new(0.0, 1.0, 0.0), Vec3::Y, Vec3::X),
                vec![(1, Along), (12, Along), (6, Against), (11, Against)],
            ),
            face(
                plane(Vec3::new(0.0, 0.0, 1.0), Vec3::Z, Vec3::X),
                vec![(bent, Along), (7, Against), (12, Against), (2, Along)],
            ),
            face(
                plane(Vec3::ZERO, -Vec3::Y, Vec3::X),
                vec![(10, Along), (9, Along), (14, Against), (4, Against)],
            ),
            face(
                plane(Vec3::ZERO, -Vec3::X, Vec3::Y),
                vec![(4, Along), (3, Along), (2, Against), (1, Against), (0, Against)],
            ),
            face(
                plane(Vec3::new(1.0, 0.0, 0.0), Vec3::X, Vec3::Y),
                vec![(5, Along), (6, Along), (7, Along), (8, Against), (9, Against)],
            ),
            face(
                Surface::Nurbs(Arc::new(patch)),
                vec![(14, Along), (8, Along), (bent, Against), (3, Against)],
            ),
        ];
        let spec = BoundarySpec {
            sheets: Vec::new(),
            vertices,
            edges,
            solids: vec![BoundarySolid { shells: vec![faces] }],
        };
        (spec, bent)
    }

    #[test]
    fn an_edge_beside_its_faces_along_the_rim_at_which_one_touches_the_other_takes_the_rim() {
        // The patch ends touching the top along its rim v = 1, so the intersection of the two faces is a branch along
        // that rim: a parameter line of the patch, a curve that runs on beyond the edge without an end. The curve of
        // the file is measured against the branch between the vertices.
        let (spec, e) = rounded(2.0 * MAX_LOCAL_TOL);
        let mut world = World::new();
        let bodies = world.import_bodies(&spec, named).expect("imports");
        assert_eq!(world.deep_check(None), vec![]);
        // The round takes R² / 6 off the profile, R the width of the round there: the corner between the tangents of
        // a parabola and the parabola. Over the edge, the integral of (0.5 + 0.4 u (1 − u))² is 0.322.
        let expected = 1.0 - 0.322 / 6.0;
        assert!((volume(&world, bodies[0]) - expected).abs() < 1e-8);
        let edge = world
            .body(bodies[0])
            .edges()
            .find(|x| x.name() == named(ImportCell::Edge(e)).as_ref())
            .expect("the edge");
        assert!(edge.tolerance() <= LINEAR_RESOLUTION, "{}", edge.tolerance());
        // The rim at its middle: the width of the round there is 0.6.
        let middle = edge.curve().eval((edge.t0() + edge.t1()) / 2.0);
        assert!(middle.dist(Vec3::new(0.5, 0.6, 1.0)) < 1e-9, "{middle:?}");
        // The same solid with the edge as the file should give it: the general case of the rebuilt one.
        let (spec, _) = rounded(0.0);
        let mut exact = World::new();
        let bodies = exact.import_bodies(&spec, named).expect("imports");
        assert_eq!(exact.deep_check(None), vec![]);
        assert!((volume(&exact, bodies[0]) - expected).abs() < 1e-8);
    }

    /// The tetrahedron over (0, 0, 0), (1, −1, 0), (1, 1, 0) up to (0, 0, 1), with its bottom a bilinear NURBS patch
    /// whose side u = 0 is a pole at the origin. The continuation of the patch across the pole is regular without end,
    /// so its domain is unbounded in v, in which it has no period.
    fn wedge() -> BoundarySpec {
        use std::sync::Arc;

        use Direction::{Against, Along};
        use pm_geometry::{KnotVector, NurbsSurface};

        let (a, b) = (Vec3::new(1.0, -1.0, 0.0), Vec3::new(1.0, 1.0, 0.0));
        let vertices = vec![Vec3::ZERO, a, b, Vec3::Z];
        let edges = [(0, 1), (0, 2), (0, 3), (1, 2), (1, 3), (2, 3)]
            .into_iter()
            .map(|(start, end): (usize, usize)| {
                let direction = vertices[end] - vertices[start];
                let curve = Curve::Line(Line::new(vertices[start], direction * (1.0 / direction.length())));
                BoundaryEdge { curve, start, end }
            })
            .collect();
        let linear = Arc::new(KnotVector::new(1, vec![0.0, 0.0, 1.0, 1.0], false).expect("valid knots"));
        let points = vec![Vec3::ZERO, Vec3::ZERO, a, b];
        let patch = NurbsSurface::new(linear.clone(), linear, points, Vec::new()).expect("regular");
        let plane = |origin: Vec3, x: Vec3, y: Vec3| {
            let normal = x.cross(y).normalized().expect("not parallel");
            Surface::Plane(Plane::new(Frame::new(origin, normal, x).expect("not parallel")))
        };
        let face = |surface: Surface, facing: Facing, lanes: Vec<(usize, Direction)>| BoundaryFace {
            surface,
            facing,
            loops: vec![lanes],
            points: Vec::new(),
        };
        let faces = vec![
            face(
                Surface::Nurbs(Arc::new(patch)),
                Facing::Inward,
                vec![(1, Along), (3, Against), (0, Against)],
            ),
            face(
                plane(Vec3::ZERO, a, Vec3::Z),
                Facing::Outward,
                vec![(0, Along), (4, Along), (2, Against)],
            ),
            face(
                plane(Vec3::ZERO, Vec3::Z, b),
                Facing::Outward,
                vec![(2, Along), (5, Against), (1, Against)],
            ),
            face(
                plane(a, b - a, Vec3::Z - a),
                Facing::Outward,
                vec![(3, Along), (5, Along), (4, Against)],
            ),
        ];
        let solids = vec![BoundarySolid { shells: vec![faces] }];
        BoundarySpec {
            sheets: Vec::new(),
            vertices,
            edges,
            solids,
        }
    }

    #[test]
    fn a_wedge_of_a_patch_with_a_pole_without_a_period_is_imported() {
        // The edges from the pole leave it along a parameter line of the patch, whose other parameter no foot at the
        // pole determines: the curve in the parameter plane takes its limit along the edge. A tetrahedron of base 1 and
        // height 1.
        let mut world = World::new();
        let ids = world.import_bodies(&wedge(), named).expect("imported");
        assert_eq!(ids.len(), 1);
        assert!(world.deep_check(Some(ids[0])).is_empty());
        let body = world.body(ids[0]);
        let volume = body.mass_properties(1e-9).expect("converges").volume;
        assert!((volume - 1.0 / 3.0).abs() < 1e-6, "{volume}");
    }

    #[test]
    fn an_edge_beside_its_faces_from_a_pole_without_a_period_takes_the_intersection_of_the_faces() {
        use std::sync::Arc;

        use pm_geometry::{KnotVector, NurbsCurve};

        let mut spec = wedge();
        let end = spec.vertices[1];
        let knots = KnotVector::new(2, vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0], false).expect("valid knots");
        let beside = end.cross(Vec3::Z).normalized().expect("not parallel");
        let out = (beside - Vec3::Z).normalized().expect("not zero");
        let middle = end * 0.5 + out * (4.0 * MAX_LOCAL_TOL);
        let bent = NurbsCurve::new(Arc::new(knots), vec![Vec3::ZERO, middle, end], Vec::new());
        spec.edges[0].curve = Curve::Nurbs(Arc::new(bent.expect("regular")));
        // Its inverse leaves the pole beside the patch, with no limit a fit can follow; the intersection of its two
        // faces runs from the pole, and the edge within the approximation of a file takes that curve.
        let mut world = World::new();
        let ids = world.import_bodies(&spec, named).expect("imported");
        assert!(world.deep_check(Some(ids[0])).is_empty());
    }

    #[test]
    fn an_edge_rebuilt_from_an_intersection_takes_its_data_and_measures_only_within_them() {
        use std::sync::Arc;

        use pm_geometry::{KnotVector, NurbsCurve};

        // The bent edge from the pole of the wedge, rebuilt from the intersection of its faces (a patch and a plane,
        // traced): its curve is the data of the branch, bounded at both ends, the edge over their range. The distance
        // of the curve of the file from it is measured over the data alone, and the solid is that of the straight
        // edge.
        let mut spec = wedge();
        let end = spec.vertices[1];
        let knots = KnotVector::new(2, vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0], false).expect("valid knots");
        let beside = end.cross(Vec3::Z).normalized().expect("not parallel");
        let out = (beside - Vec3::Z).normalized().expect("not zero");
        let middle = end * 0.5 + out * (4.0 * MAX_LOCAL_TOL);
        let bent = NurbsCurve::new(Arc::new(knots), vec![Vec3::ZERO, middle, end], Vec::new()).expect("regular");
        let bent = Curve::Nurbs(Arc::new(bent));
        spec.edges[0].curve = bent.clone();
        let mut world = World::new();
        let ids = world.import_bodies(&spec, named).expect("imported");
        assert!(world.deep_check(Some(ids[0])).is_empty());
        let edge = world
            .body(ids[0])
            .edges()
            .find(|x| x.name() == named(ImportCell::Edge(0)).as_ref())
            .expect("the edge");
        let Curve::Nurbs(data) = edge.curve() else {
            panic!("the data of the intersection, got {:?}", edge.curve());
        };
        let domain = CurveEval::domain(data.as_ref(), f64::NEG_INFINITY, f64::INFINITY);
        assert!(domain.start.is_some() && domain.end.is_some(), "bounded: {domain:?}");
        let (lo, hi) = domain.range.expect("a range").ends();
        assert!(lo <= edge.t0() && edge.t1() <= hi);
        assert!(matches!(
            bent.max_distance_to_curve(edge.curve(), 0.0, 1.0, MAX_CURVE_APPROXIMATION),
            DistanceCheck::Within(_)
        ));
        let volume = world.body(ids[0]).mass_properties(1e-9).expect("converges").volume;
        assert!((volume - 1.0 / 3.0).abs() < 1e-6, "{volume}");
    }

    #[test]
    fn a_curve_farther_from_the_meeting_of_its_faces_than_an_approximation_stays_out_of_tolerance() {
        let (spec, e) = bent(2.0 * MAX_CURVE_APPROXIMATION);
        let error = World::new().import_bodies(&spec, named).expect_err("fails");
        let ImportError::OutOfTolerance { cell, deviation } = error else {
            panic!("out of tolerance, got {error:?}");
        };
        assert_eq!(cell, ImportCell::Edge(e));
        assert!(deviation > MAX_CURVE_APPROXIMATION, "{deviation}");
    }

    /// The unit box with its top lifted by `height`: the lanes of the top lie that far from their edges.
    fn lifted_by(height: f64) -> BoundarySpec {
        let mut spec = block(Vec3::new(1.0, 1.0, 1.0));
        let Surface::Plane(top) = &spec.solids[0].shells[0][1].surface else {
            unreachable!("a box has planes")
        };
        let f = top.frame();
        let lifted = Frame::new(f.origin() + Vec3::new(0.0, 0.0, height), f.z(), f.x());
        spec.solids[0].shells[0][1].surface = Surface::Plane(Plane::new(lifted.expect("not parallel")));
        spec
    }

    #[test]
    fn an_edge_farther_from_its_face_than_the_tolerance_of_a_file_fails() {
        let height = 2.0 * MAX_IMPORT_TOL;
        let error = World::new()
            .import_bodies(&lifted_by(height), named)
            .expect_err("fails");
        let ImportError::OutOfTolerance { cell, deviation } = error else {
            panic!("out of tolerance, got {error:?}");
        };
        assert!(matches!(cell, ImportCell::Edge(_)), "{cell:?}");
        assert!((deviation - height).abs() < 1e-9, "{deviation}");
    }

    #[test]
    fn an_edge_off_its_face_within_the_tolerance_of_a_file_carries_it_and_the_world_admits_it() {
        // Half the tolerance of a file, five times the largest local tolerance: no intersection replaces the edges of
        // the top, whose vertices lie as far from it.
        let height = 0.5 * MAX_IMPORT_TOL;
        let mut world = World::new();
        let bodies = world.import_bodies(&lifted_by(height), named).expect("imports");
        assert_eq!(world.deep_check(None), vec![]);
        let largest = world.body(bodies[0]).largest_tolerance();
        assert!((largest - height).abs() < 1e-9, "{largest}");
        // The bound of the world rose to what its body carries, not to all a file may carry.
        assert_eq!(world.tolerance_bound(), largest);
        // A file within the largest local tolerance leaves the bound of the world as it was.
        let mut exact = World::new();
        exact
            .import_bodies(&block(Vec3::new(1.0, 1.0, 1.0)), named)
            .expect("imports");
        assert_eq!(exact.tolerance_bound(), MAX_LOCAL_TOL);
    }

    #[test]
    fn a_world_with_a_coarser_bound_takes_an_edge_off_its_face_up_to_that_bound() {
        let bound = 3.0 * MAX_IMPORT_TOL;
        let mut world = World::with_tolerance_bound(bound);
        let bodies = world
            .import_bodies(&lifted_by(2.0 * MAX_IMPORT_TOL), named)
            .expect("imports");
        assert_eq!(world.deep_check(None), vec![]);
        let largest = world.body(bodies[0]).edges().map(|e| e.tolerance()).fold(0.0, f64::max);
        assert!((largest - 2.0 * MAX_IMPORT_TOL).abs() < 1e-9, "{largest}");
        assert_eq!(world.tolerance_bound(), bound);
        let beyond = World::with_tolerance_bound(bound).import_bodies(&lifted_by(2.0 * bound), named);
        assert!(matches!(beyond, Err(ImportError::OutOfTolerance { .. })), "{beyond:?}");
    }

    /// The unit box with the curve of its edge from corner 4 (0, 0, 1) to corner 5 (1, 0, 1) a straight cubic that
    /// ends `short` before corner 5.
    fn ending_before(short: f64) -> (BoundarySpec, usize) {
        let mut spec = block(Vec3::new(1.0, 1.0, 1.0));
        let e = spec
            .edges
            .iter()
            .position(|e| (e.start, e.end) == (4, 5))
            .expect("the box has the edge");
        let (from, to) = (spec.vertices[4], spec.vertices[5] - Vec3::new(short, 0.0, 0.0));
        let points = (0..4).map(|i| from + (to - from) * (f64::from(i) / 3.0)).collect();
        let curve = pm_geometry::NurbsCurve::bezier(points).expect("regular");
        spec.edges[e].curve = Curve::Nurbs(std::sync::Arc::new(curve));
        (spec, e)
    }

    #[test]
    fn a_curve_that_ends_before_its_vertex_is_continued_by_the_intersection_of_its_faces() {
        // Five times the tolerance of a file short of its vertex, which lies on both faces: the edge is their
        // intersection through both vertices, sought where the curve and the vertices lie.
        let (spec, _) = ending_before(5.0 * MAX_IMPORT_TOL);
        let mut world = World::new();
        let body = world.import_bodies(&spec, named).expect("imports")[0];
        assert_eq!(world.deep_check(None), vec![]);
        assert_eq!(counts(&world, body), (6, 12, 8));
        assert_eq!(world.tolerance_bound(), MAX_LOCAL_TOL);
        let edge = world
            .body(body)
            .edges()
            .find(|e| {
                let ends: Vec<Vec3> = e.vertices().map(|v| v.point()).collect();
                ends.contains(&Vec3::new(0.0, 0.0, 1.0)) && ends.contains(&Vec3::new(1.0, 0.0, 1.0))
            })
            .expect("the edge between the corners");
        assert!(matches!(edge.curve(), Curve::Line(_)), "{:?}", edge.curve());
        assert!((edge.length() - 1.0).abs() < 1e-9);
        assert!((volume(&world, body) - 1.0).abs() < 1e-9);
        // A curve that ends within the tolerance of a file of its vertex is the general case: the same edge.
        let (near, _) = ending_before(0.5 * MAX_IMPORT_TOL);
        let mut world = World::new();
        let body = world.import_bodies(&near, named).expect("imports")[0];
        assert_eq!(world.deep_check(None), vec![]);
        assert!((volume(&world, body) - 1.0).abs() < 1e-9);
    }

    /// The unit box with its edge `e` from corner 4 to corner 5 ended at a new vertex `short` before corner 5 and a
    /// new edge on the same line from there to the corner, in both faces of the edge.
    fn with_short_edge(spec: &mut BoundarySpec, short: f64) -> usize {
        let e = spec
            .edges
            .iter()
            .position(|e| (e.start, e.end) == (4, 5))
            .expect("the box has the edge");
        let at = spec.vertices[5] - Vec3::new(short, 0.0, 0.0);
        spec.vertices.push(at);
        let between = spec.vertices.len() - 1;
        spec.edges[e].end = between;
        spec.edges.push(BoundaryEdge {
            curve: spec.edges[e].curve.clone(),
            start: between,
            end: 5,
        });
        let added = spec.edges.len() - 1;
        for face in &mut spec.solids[0].shells[0] {
            for lanes in &mut face.loops {
                if let Some(i) = lanes.iter().position(|&(edge, _)| edge == e) {
                    match lanes[i].1 {
                        Direction::Along => lanes.insert(i + 1, (added, Direction::Along)),
                        Direction::Against => lanes.insert(i, (added, Direction::Against)),
                    }
                }
            }
        }
        added
    }

    #[test]
    fn an_edge_below_its_minimum_size_becomes_one_vertex() {
        // Half the minimum size of an edge at the linear resolution: the two vertices are one, between them, with the
        // tolerance that covers both ends; the box has its eight vertices and twelve edges again.
        let short = 0.5 * MIN_FEATURE_FACTOR * LINEAR_RESOLUTION;
        let mut spec = block(Vec3::new(1.0, 1.0, 1.0));
        with_short_edge(&mut spec, short);
        let mut world = World::new();
        let body = world.import_bodies(&spec, named).expect("imports")[0];
        assert_eq!(world.deep_check(None), vec![]);
        assert_eq!(counts(&world, body), (6, 12, 8));
        let joined = world
            .body(body)
            .vertices()
            .find(|v| v.point().dist(Vec3::new(1.0 - short / 2.0, 0.0, 1.0)) < 1e-12)
            .expect("a vertex in the middle of the edge that went");
        assert!(
            joined.tolerance() >= short / 2.0 && joined.tolerance() <= short,
            "{}",
            joined.tolerance()
        );
        assert!((volume(&world, body) - 1.0).abs() < 1e-6);
        // An edge of twice its minimum size stays: the general case.
        let mut spec = block(Vec3::new(1.0, 1.0, 1.0));
        with_short_edge(&mut spec, 2.0 * MIN_FEATURE_FACTOR * LINEAR_RESOLUTION);
        let mut world = World::new();
        let body = world.import_bodies(&spec, named).expect("imports")[0];
        assert_eq!(world.deep_check(None), vec![]);
        assert_eq!(counts(&world, body), (6, 13, 9));
    }

    #[test]
    fn an_edge_below_its_minimum_size_whose_vertex_would_exceed_the_tolerance_of_a_file_stays_for_the_check() {
        // Corner 5 lies a fifth of the tolerance of a file off its edges, so an edge of 1.9 times that tolerance at it
        // is below its minimum size; one vertex for both would need more than a file may carry.
        let mut spec = block(Vec3::new(1.0, 1.0, 1.0));
        let short = 1.9 * MAX_IMPORT_TOL;
        let added = with_short_edge(&mut spec, short);
        spec.vertices[5] = spec.vertices[5] + Vec3::new(0.0, -0.2 * MAX_IMPORT_TOL, 0.0);
        let mut world = World::new();
        let body = world.import_bodies(&spec, named).expect("imports")[0];
        assert_eq!(counts(&world, body), (6, 13, 9));
        let findings = world.deep_check(None);
        assert!(
            findings
                .iter()
                .any(|f| matches!(f, pm_analysis::DeepCheckError::EdgeTooShort { .. })),
            "{findings:?}"
        );
        assert!(added < spec.edges.len());
    }

    /// The unit box with a second edge between the corners 4 (0, 0, 1) and 5 (1, 0, 1), and a face of two sides
    /// between the two in the plane of the top: one edge is the line of the box, the other a parabola in the top that
    /// leaves the line by `bulge` in its middle, toward the inside of the top. `curved_first` gives the parabola the
    /// index of the edge of the box and the line the new one; otherwise the other way round. The top ends at the
    /// parabola, the side of the box at the line. Returns the indices of the parabola and of the line.
    fn with_face_of_two_sides(bulge: f64, curved_first: bool) -> (BoundarySpec, usize, usize) {
        let mut spec = block(Vec3::new(1.0, 1.0, 1.0));
        let e = spec
            .edges
            .iter()
            .position(|e| (e.start, e.end) == (4, 5))
            .expect("the box has the edge");
        let knots = pm_geometry::KnotVector::new(2, vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0], false).expect("valid knots");
        // The middle of a quadratic Bézier curve is half way from the chord to its middle control point.
        let middle = Vec3::new(0.5, 2.0 * bulge, 1.0);
        let points = vec![spec.vertices[4], middle, spec.vertices[5]];
        let parabola = pm_geometry::NurbsCurve::new(std::sync::Arc::new(knots), points, Vec::new()).expect("regular");
        let parabola = Curve::Nurbs(std::sync::Arc::new(parabola));
        let line = spec.edges[e].curve.clone();
        spec.edges.push(BoundaryEdge {
            curve: line.clone(),
            start: 4,
            end: 5,
        });
        let added = spec.edges.len() - 1;
        let (curved, straight) = if curved_first { (e, added) } else { (added, e) };
        spec.edges[curved].curve = parabola;
        spec.edges[straight].curve = line;
        let faces = &mut spec.solids[0].shells[0];
        // The top runs along the edge, the side against it.
        for (f, edge) in [(1, curved), (2, straight)] {
            let lane = faces[f].loops[0]
                .iter_mut()
                .find(|(used, _)| *used == e)
                .expect("the face runs through the edge");
            lane.0 = edge;
        }
        let between = BoundaryFace {
            surface: faces[1].surface.clone(),
            facing: Facing::Outward,
            loops: vec![vec![(straight, Direction::Along), (curved, Direction::Against)]],
            points: Vec::new(),
        };
        faces.push(between);
        (spec, curved, straight)
    }

    #[test]
    fn a_face_whose_two_sides_are_one_edge_goes_and_its_edges_become_one() {
        // Two edges on the same line: the special case against the general one, the box without the face.
        let (spec, _, _) = with_face_of_two_sides(0.0, false);
        let mut world = World::new();
        let body = world.import_bodies(&spec, named).expect("imports")[0];
        assert_eq!(world.deep_check(None), vec![]);
        assert_eq!(counts(&world, body), (6, 12, 8));
        assert!((volume(&world, body) - 1.0).abs() < 1e-9);
        assert_eq!(world.tolerance_bound(), MAX_LOCAL_TOL);
        // Within the sum of their tolerances, the edge that stays the parabola: it takes the lane of the line in the
        // side of the box, from which it lies by its bulge, and carries that as its tolerance.
        let bulge = 1.5 * LINEAR_RESOLUTION;
        let (spec, _, _) = with_face_of_two_sides(bulge, true);
        let mut world = World::new();
        let body = world.import_bodies(&spec, named).expect("imports")[0];
        assert_eq!(world.deep_check(None), vec![]);
        assert_eq!(counts(&world, body), (6, 12, 8));
        let largest = world.body(body).edges().map(|e| e.tolerance()).fold(0.0, f64::max);
        assert!((largest - bulge).abs() < 1e-9, "{largest}");
        // The edge that stays the line: it lies in the top, and nothing grows.
        let (spec, _, _) = with_face_of_two_sides(bulge, false);
        let mut world = World::new();
        let body = world.import_bodies(&spec, named).expect("imports")[0];
        assert_eq!(world.deep_check(None), vec![]);
        assert_eq!(counts(&world, body), (6, 12, 8));
        let largest = world.body(body).edges().map(|e| e.tolerance()).fold(0.0, f64::max);
        assert_eq!(largest, LINEAR_RESOLUTION);
    }

    #[test]
    fn a_face_of_two_sides_that_lie_apart_stays_and_closes_only_as_far_as_its_edges_may_grow() {
        // A lens 30 times the linear resolution wide: its sides lie farther apart than their tolerances, and it stays.
        let bulge = 30.0 * LINEAR_RESOLUTION;
        let (spec, _, _) = with_face_of_two_sides(bulge, true);
        let mut world = World::new();
        let body = world.import_bodies(&spec, named).expect("imports")[0];
        assert_eq!(world.deep_check(None), vec![]);
        assert_eq!(counts(&world, body), (7, 13, 8));
        // With a vertex that may lie as far from its place as the lens is wide, the two sides are one edge. The one
        // that stays, the parabola, lies by its bulge from the side of the box: an operation does not grow an edge
        // that far, an import does.
        let corner = world
            .body(body)
            .vertices()
            .find(|v| v.point().dist(Vec3::new(0.0, 0.0, 1.0)) < 1e-12)
            .expect("the corner")
            .id();
        world.vertex_mut(corner).set_tol(bulge);
        let edges: Vec<EdgeId> = world.body(body).edges().map(|e| e.id()).collect();
        assert!(world.close_empty_faces(&edges).is_empty());
        assert_eq!(counts(&world, body), (7, 13, 8));
        let kept = close_empty_faces(&mut world, &edges, Some(MAX_IMPORT_TOL));
        assert_eq!(kept.len(), 1);
        assert_eq!(counts(&world, body), (6, 12, 8));
        assert!((world.edge(kept[0]).tolerance() - bulge).abs() < 1e-9);
        assert_eq!(world.deep_check(None), vec![]);
    }

    #[test]
    fn a_whole_sphere_has_no_loops_and_its_points_lie_on_it() {
        let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
        let spec = |surface: Surface, points: Vec<Vec3>| BoundarySpec {
            sheets: Vec::new(),
            vertices: Vec::new(),
            edges: Vec::new(),
            solids: vec![BoundarySolid {
                shells: vec![vec![BoundaryFace {
                    surface,
                    facing: Facing::Outward,
                    loops: Vec::new(),
                    points,
                }]],
            }],
        };
        let sphere = Surface::Sphere(Sphere::new(frame, 2.0));
        let mut world = World::new();
        let bodies = world
            .import_bodies(&spec(sphere.clone(), vec![Vec3::Z * 2.0]), named)
            .expect("a whole sphere with a point on it imports");
        assert_eq!(world.body(bodies[0]).faces().count(), 1);
        assert_eq!(world.body(bodies[0]).vertices().count(), 0);
        let off = world.import_bodies(&spec(sphere, vec![Vec3::Z * 3.0]), named);
        assert!(
            matches!(
                off,
                Err(ImportError::OutOfTolerance {
                    cell: ImportCell::Face(0),
                    ..
                })
            ),
            "{off:?}"
        );
        let plane = world.import_bodies(&spec(Surface::Plane(Plane::new(frame)), Vec::new()), named);
        assert_eq!(plane, Err(ImportError::Unbounded(0)));
        // A sphere that reaches out of the model space, which no vertex tells.
        let huge = Surface::Sphere(Sphere::new(frame, 2.0 * MODEL_EXTENT));
        let outside = world.import_bodies(&spec(huge, Vec::new()), named);
        assert!(
            matches!(outside, Err(ImportError::OutsideModel { coordinate }) if (coordinate - 1e6).abs() < 1.0),
            "{outside:?}"
        );
    }

    #[test]
    fn a_description_whose_vertices_lie_outside_the_model_space_is_refused_with_its_largest_coordinate() {
        let mut world = World::new();
        let mut spec = block(Vec3::new(2.0, 3.0, MODEL_EXTENT));
        assert!(world.import_bodies(&spec, named).is_ok(), "up to the bound itself");
        spec = block(Vec3::new(2.0, 3.0, 4.0 * MODEL_EXTENT));
        let refused = world.import_bodies(&spec, named).err();
        assert_eq!(
            refused,
            Some(ImportError::OutsideModel {
                coordinate: 4.0 * MODEL_EXTENT
            })
        );
    }

    #[test]
    fn a_body_or_a_face_the_callback_leaves_unnamed_is_a_bug() {
        for left in [ImportCell::Body(0), ImportCell::Face(3)] {
            let payload = pm_errors::Bug::guard(|| {
                let _ = World::new().import_bodies(&block(Vec3::new(1.0, 1.0, 1.0)), |cell| {
                    if cell == left { None } else { named(cell) }
                });
            })
            .expect_err("a bug");
            assert_eq!(payload.kind, pm_errors::BugKind::Unnamed);
            assert!(payload.detail.contains(&format!("{left:?}")), "{}", payload.detail);
        }
    }
}
