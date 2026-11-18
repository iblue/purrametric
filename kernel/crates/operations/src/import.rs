//! The import of solids from a boundary description: the geometry and the topology as a file gives them (vertices,
//! edges on curves, faces on surfaces with loops of oriented edges), built into bodies of a world. Independent of the
//! format: a reader (e.g. of STEP) produces the description, this operation adds what the kernel needs and a file does
//! not carry: the range of every edge on its curve, the curve of every lane in the parameter plane of its face, and
//! the tolerances the geometry of the file actually needs. Where the curve of an edge between two faces lies beside
//! them by more than the largest local tolerance (an exporter's approximation of their intersection), the edge gets
//! the intersection of their surfaces instead (see [`edge_geometry`]).

use std::cmp::Ordering;

use pm_analysis::prelude::*;
use pm_face_algorithms::prelude::*;
use pm_face_algorithms::settle_uncertain;
use pm_geometric_algorithms::prelude::*;
use pm_geometric_algorithms::{BranchEnds, DistanceCheck, Hints, IntersectionError, SearchRegion};
use pm_geometry::{Curve, CurveEval, PCurve, Surface, SurfaceEval, representative_from};
use pm_naming::Name;
use pm_numerics::{
    Box2, Box3, Comparison, LINEAR_RESOLUTION, MAX_LOCAL_TOL, MIN_FEATURE_FACTOR, Range, Vec3, classify, compare_exact,
    compare_parameters, compare_with_tolerance, larger_exact, largest_exact, part_bounds, same_parameter,
};
use pm_topology::{BodyId, BodyKind, Direction, EdgeId, Facing, LaneSpec, LoopSpec, VertexId, World};
use pm_trace::{Module, Span, Trace};

use crate::align::aligned;
use crate::unnamed;

/// Solids as a file describes them, before they exist in a world. Edges and vertices are shared by index, so that two
/// faces that meet at an edge refer to the same one.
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
    /// };
    /// assert_eq!(spec.edge_range(0).expect("an edge with a length").0, (1.0, 3.0));
    /// ```
    pub fn edge_range(&self, i: usize) -> Result<((f64, f64), f64), ImportError> {
        edge_range(self, i)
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
    ///
    /// Decision: the kernel has no vertex without an edge. Where a file's vertex loop stands for the apex of a cone or
    /// a pole, the surface already contracts there and the region in the parameter plane reaches its end; where it
    /// stands on a plane, the set of points of the face is the same with or without it. Rejected: an edge of no length
    /// at the point, against the minimum size of an edge, and a loop kind of its own, which every algorithm over
    /// loops would have to skip.
    pub points: Vec<Vec3>,
}

/// What an object of the import arises from, for its name: the index in the description.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub enum ImportCell {
    /// The solid with this index in [`BoundarySpec::solids`].
    Body(usize),
    /// The face with this index, counted over all solids and shells in their order.
    Face(usize),
    /// The edge with this index in [`BoundarySpec::edges`].
    Edge(usize),
    /// The vertex with this index in [`BoundarySpec::vertices`].
    Vertex(usize),
}

/// Why an import fails. Every case is a property of the file, not a bug of the kernel.
#[derive(Clone, Debug, PartialEq)]
pub enum ImportError {
    /// A vertex lies farther from the curve of an edge at it than the largest local tolerance; the measured distance.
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
    /// A face runs through the same edge twice (a seam), which the topology does not have.
    Seam(usize),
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
    /// An edge or a vertex deviates from its faces, or a point of a face from its surface, by more than the largest
    /// local tolerance.
    OutOfTolerance {
        /// The edge, the vertex or the face.
        cell: ImportCell,
        /// The measured deviation.
        deviation: f64,
    },
}

/// The largest distance of the curve of an edge in a file from the intersection of the surfaces of its two faces at
/// which the import still reads the curve as an approximation of that intersection and replaces it by the
/// intersection (see [`intersected`]): the minimum size of features at the largest local tolerance,
/// `MIN_FEATURE_FACTOR` · `MAX_LOCAL_TOL` = 10⁻² mm. A curve farther from where its faces meet would describe a shape
/// of its own at the largest tolerance, not a rounding of the exporter; the exporter of CADFS
/// approximates intersection curves by B-splines to a few 10⁻³ mm (up to 7.1 · 10⁻³ mm in the 28 parts of a run of
/// 10,000 of the library whose files failed for it). Depends on `MAX_LOCAL_TOL` and `MIN_FEATURE_FACTOR`.
const MAX_CURVE_APPROXIMATION: f64 = MIN_FEATURE_FACTOR * MAX_LOCAL_TOL;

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

/// See [`crate::OperationsWorld::import_solids`].
pub(crate) fn import_solids(
    world: &mut World,
    spec: &BoundarySpec,
    mut name: impl FnMut(ImportCell) -> Option<Name>,
) -> Result<Vec<BodyId>, ImportError> {
    Trace::span(Span::Import, Module::Operations, || {
        check_faces(spec)?;
        let bound = world.tolerance_bound();
        let faces: Vec<&BoundaryFace> = spec.solids.iter().flat_map(|s| &s.shells).flatten().collect();
        let surfaces: Vec<Surface> = faces.iter().map(|face| surface_for_lanes(spec, face)).collect();
        let mut lanes: Vec<Vec<(usize, &Surface)>> = vec![Vec::new(); spec.edges.len()];
        for (f, face) in faces.iter().enumerate() {
            for &(e, _) in face.loops.iter().flatten() {
                lanes[e].push((f, &surfaces[f]));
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
        let mut bodies = Vec::with_capacity(spec.solids.len());
        let mut face_index = 0;
        for (b, solid) in spec.solids.iter().enumerate() {
            let body_name = name(ImportCell::Body(b)).unwrap_or_else(|| unnamed(ImportCell::Body(b)));
            let body = world.add_body(BodyKind::Solid, body_name);
            for (s, faces) in solid.shells.iter().enumerate() {
                let shell = world.add_shell(body);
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
                let outward = world.shell(shell).points_outward(None);
                if outward != (s == 0) {
                    world.reverse_shell(shell);
                }
            }
            bodies.push(body);
        }
        for (i, &e) in edges.iter().enumerate() {
            let tol = checked_tolerance(world.edge(e).deviation(), ImportCell::Edge(i), bound)?;
            world.edge_mut(e).set_tol(tol);
        }
        for (i, &v) in vertices.iter().enumerate() {
            let tol = checked_tolerance(world.vertex(v).deviation(), ImportCell::Vertex(i), bound)?;
            world.vertex_mut(v).set_tol(tol);
        }
        Ok(bodies)
    })
}

/// The surface of `face` as the face carries it: the one of the file, except for a sphere with a pole on an edge of the
/// face inside its range (an exporter may give a lune of a full round an axis through a point of its rim). No curve in
/// the parameter plane follows such an edge, as u jumps at the pole, so the sphere gets
/// parameters with its poles off the face ([`Sphere::with_poles_off`]): the same set of points with the same normal.
///
/// Rejected: splitting the edge at the pole, which would need a lane along the line of the pole in the parameter plane
/// and give the imported body a vertex the file does not have.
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
/// [`ImportError::OutOfTolerance`] if the deviation exceeds `bound`, the bound of the world, which an edge or a vertex
/// may then not get.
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

/// The geometry of edge `i`, through which the faces `lanes` run (their index and surface): as the file gives it
/// ([`given`]) where its curve lies on every face within the largest local tolerance; otherwise, where the edge joins
/// two faces, the intersection of their surfaces that the curve approximates ([`intersected`]).
///
/// Decision: a curve beside its faces is replaced by their intersection, not kept with a larger tolerance and not
/// defined anew as a curve on one of the two surfaces. Exporters write an intersection curve (e.g. of two cylinders,
/// or of a plane and a B-spline surface that approximates an elliptic cylinder) as a B-spline or a conic that lies up
/// to a few 10⁻³ mm beside the surfaces, above the largest local tolerance, while their vertices lie on all their
/// surfaces: the solid the file describes is the one its surfaces bound, and its edges are where they meet. The
/// intersection lies on both surfaces within its fit, so the edge needs no tolerance beyond it. Rejected: a tolerance
/// above `MAX_LOCAL_TOL` for imported edges, against the upper bound of the tolerance model; the curve on one of the
/// two surfaces (the foot of the curve of the file on it), which the geometry foresees for a curve that lies on one
/// side only: it removes the distance from one surface, but the curves of two cylinders in the library lie beside
/// both, and their feet on either still lay 1.2 · 10⁻³ to 5.9 · 10⁻³ mm from the other.
///
/// A world with a coarser bound of its tolerances ([`pm_topology::World::with_tolerance_bound`], `bound`) takes the
/// curve of the file up to that bound where the intersection does not replace it: faces that meet tangentially (2 ·
/// 10⁻³ mm apart at 2 · 10⁻³ of a radian in library parts 00018485, 00175349, 00560167) have no intersection to follow.
///
/// # Errors
/// As for [`given`] where neither replaces the curve: [`ImportError::OutOfTolerance`] with the deviation of the curve
/// from its faces.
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
/// [`ImportError::VertexOffCurve`] if `offset` exceeds the largest local tolerance; [`ImportError::Fit`] if the
/// curve of a lane cannot be fitted.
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
/// ([`GeometricAlgorithmsCurve::uv_box_on`]), as a region of that surface ([`SurfaceEval::region_about`]). Empty where
/// the curve cannot be followed on a surface.
///
/// Decision: the part of each surface about the curve, also in a periodic direction. The range in space bounds only
/// where the search starts, and a branch is followed to a rim of the ranges on the surfaces; over a whole period
/// that is every curve the two surfaces have in common through the start, around both of them. Two pipe bends of one
/// radius whose centre lines cross (two tori) have five crossings of branches, of which an edge from an equator to
/// the nearest one sees one, and every tangential edge of a round against a cylinder was followed around the
/// cylinder. Rejected: one period per periodic direction, which did that.
///
/// # Cost
/// The table of the curve on both surfaces.
fn region_about(curve: &Curve, (t0, t1): (f64, f64), [a, b]: [&Surface; 2], through: &[Vec3]) -> Option<SearchRegion> {
    let space = curve
        .bounding_box(t0, t1)
        .union(&Box3::from_points(through.iter().copied()))
        .expanded(MAX_CURVE_APPROXIMATION);
    let range = |s: &Surface| -> Option<Box2> {
        let uv = curve.uv_box_on(s, t0, t1, MAX_CURVE_APPROXIMATION).ok()?;
        Some(s.region_about(uv))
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
/// Decision: the intersection is traced from the vertices, the region is not searched. Over the 5000 parts of the
/// library 1420 edges asked; the 1204 that were replaced took 4 s together, the 216 that were not took 133 s, 66 of
/// them nearly all of it: sides of fitted rounds against the faces they run out on, which weave about each other
/// by more than the tolerance and have no branch between the vertices. Their search ended at its limits, undecided,
/// and the edge kept the curve of the file as it does now. From the vertices the same edges are replaced, but for
/// three (two more, one less), the parts compare as before, and those not replaced take 0.6 s together.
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
    // Two surfaces without faces yet: every undecided region fails the rebuilt curve, as before the regions existed.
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
///
/// Decision: a closed edge on a closed B-spline is the curve's whole range. Projected, its one vertex gives the same
/// parameter at both ends and the edge no length, although the standard form of a closed edge in a file is exactly
/// that: one vertex at both ends of a curve that closes. Rejected: requiring a writer to split such an edge in two,
/// which gives the body a vertex it does not have.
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

/// Fails for a face on a surface without the fitting of curves in its parameter plane, for a face that runs through
/// an edge twice, for a face without loops on a surface that does not close by itself (see [`closes_by_itself`]) and
/// for a point of a face off its surface.
fn check_faces(spec: &BoundarySpec) -> Result<(), ImportError> {
    let faces = spec.solids.iter().flat_map(|s| &s.shells).flatten();
    for (i, face) in faces.enumerate() {
        if matches!(
            face.surface,
            Surface::Extrusion(_) | Surface::Sweep(_) | Surface::Loft(_) | Surface::GuidedLoft(_)
        ) {
            return Err(ImportError::UnsupportedSurface(i));
        }
        let mut edges: Vec<usize> = face.loops.iter().flatten().map(|&(e, _)| e).collect();
        edges.sort_unstable();
        if edges.windows(2).any(|w| w[0] == w[1]) {
            return Err(ImportError::Seam(i));
        }
        if face.loops.is_empty() && !closes_by_itself(&face.surface) {
            return Err(ImportError::Unbounded(i));
        }
        if !face.points.is_empty() {
            let whole = face.surface.principal_region(Box2::unbounded());
            for &point in &face.points {
                let (_, deviation) = face.surface.project(point, whole);
                checked_tolerance(deviation, ImportCell::Face(i), MAX_LOCAL_TOL)?;
            }
        }
    }
    Ok(())
}

/// True if the whole `surface` bounds a region of space without any edge: a sphere, a torus of any kind (a spindle
/// closes at its poles), a surface periodic in both directions.
///
/// # Cost
/// O(1).
fn closes_by_itself(surface: &Surface) -> bool {
    matches!(surface, Surface::Sphere(_) | Surface::Torus(_)) || surface.is_doubly_periodic()
}

/// The curve of the lane of edge `e` in the parameter plane of `surface`: exact where the curve lies in a plane,
/// otherwise fitted, closed over a whole period for a closed edge.
fn lane_curve(spec: &BoundarySpec, e: usize, t0: f64, t1: f64, surface: &Surface) -> Result<PCurve, IntersectionError> {
    let edge = &spec.edges[e];
    if let Surface::Plane(plane) = surface
        && let Some((pcurve, _shift)) = edge.curve.in_plane(plane, t0, t1)
    {
        // Within the linear resolution, the least tolerance of an edge, which the imported edge therefore holds.
        return Ok(pcurve);
    }
    // Periodic over one period of the curve; a closed edge on a curve without a period (a closed B-spline) runs over
    // its whole range and gets a curve in the parameter plane that ends where it starts, up to the winding.
    let closed = edge.start == edge.end && edge.curve.period().is_some();
    edge.curve.pcurve_on(surface, t0, t1, closed).map(|(pcurve, _)| pcurve)
}

#[cfg(test)]
mod tests {
    use std::f64::consts::TAU;

    use pm_geometry::{Circle, Cylinder, Frame, Line, Plane, Sphere};
    use pm_naming::Token;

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
            .import_solids(&block(Vec3::new(2.0, 3.0, 4.0)), named)
            .expect("imports");
        assert_eq!(bodies.len(), 1);
        assert_eq!(world.deep_check(None), vec![]);
        assert!((volume(&world, bodies[0]) - 24.0).abs() < 1e-8);
    }

    #[test]
    fn a_cylinder_with_closed_edges_imports_with_fitted_curves_on_the_mantle() {
        let mut world = World::new();
        let bodies = world.import_solids(&cylinder(2.0, 3.0), named).expect("imports");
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
        let bodies = world.import_solids(&spec, named).expect("imports");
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
        let bodies = world.import_solids(&spec, named).expect("imports");
        assert_eq!(world.deep_check(None), vec![]);
        assert!((volume(&world, bodies[0]) - 63.0).abs() < 1e-8);
    }

    #[test]
    fn a_vertex_off_its_curve_is_measured_into_the_tolerance() {
        let mut spec = block(Vec3::new(1.0, 1.0, 1.0));
        spec.vertices[7] = spec.vertices[7] + Vec3::new(1e-4, 0.0, 0.0);
        let mut world = World::new();
        let bodies = world.import_solids(&spec, named).expect("imports");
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
        let error = World::new().import_solids(&spec, named).expect_err("fails");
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

    #[test]
    fn a_seam_fails() {
        let mut spec = cylinder(1.0, 1.0);
        spec.solids[0].shells[0][1].loops[0].push((0, Direction::Along));
        let error = World::new().import_solids(&spec, named).expect_err("fails");
        assert_eq!(error, ImportError::Seam(1));
    }

    #[test]
    fn an_edge_without_length_fails() {
        let mut spec = block(Vec3::new(1.0, 1.0, 1.0));
        spec.vertices[1] = spec.vertices[0];
        let error = World::new().import_solids(&spec, named).expect_err("fails");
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
        let error = World::new().import_solids(&spec, named).expect_err("fails");
        assert!(matches!(error, ImportError::EmptyEdge(_)), "{error:?}");
        // On a circle two distinct vertices at the same place, the end a rounding error before the start.
        let mut spec = cylinder(1.0, 1.0);
        spec.vertices.push(spec.vertices[0] - Vec3::new(0.0, 1e-13, 0.0));
        spec.edges[0].end = 2;
        let error = World::new().import_solids(&spec, named).expect_err("fails");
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
        let error = World::new().import_solids(&spec, named).expect_err("fails");
        assert_eq!(error, ImportError::UnsupportedCurve(1));
        let mut spec = block(Vec3::new(1.0, 1.0, 1.0));
        // A circle swept obliquely to its axis: a surface of extrusion.
        let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
        let circle = Curve::Circle(Circle::new(frame, 1.0));
        let swept = circle.extrude(Vec3::new(1.0, 0.0, 1.0), LINEAR_RESOLUTION).surface;
        assert!(matches!(swept, Surface::Extrusion(_)));
        spec.solids[0].shells[0][2].surface = swept;
        let error = World::new().import_solids(&spec, named).expect_err("fails");
        assert_eq!(error, ImportError::UnsupportedSurface(2));
    }

    #[test]
    fn a_lane_that_cannot_be_fitted_fails() {
        // The top of the box on a sphere whose pole lies inside an edge of it: there the inverse of the curve jumps
        // by half a period in u, which no curve in the parameter plane follows.
        let mut spec = block(Vec3::new(2.0, 1.0, 1.0));
        let frame = Frame::new(Vec3::new(1.0, 0.0, 0.0), Vec3::Z, Vec3::X).expect("not parallel");
        spec.solids[0].shells[0][1].surface = Surface::Sphere(pm_geometry::Sphere::new(frame, 1.0));
        let error = World::new().import_solids(&spec, named).expect_err("fails");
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
        let bodies = world.import_solids(&spec, named).expect("imports");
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
        let bodies = world.import_solids(&spec, named).expect("imports");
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
        let bodies = world.import_solids(&spec, named).expect("imports");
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
        let bodies = exact.import_solids(&spec, named).expect("imports");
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
        let ids = world.import_solids(&wedge(), named).expect("imported");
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
        let ids = world.import_solids(&spec, named).expect("imported");
        assert!(world.deep_check(Some(ids[0])).is_empty());
    }

    #[test]
    fn an_edge_rebuilt_from_an_intersection_takes_its_data_and_measures_only_within_them() {
        use std::sync::Arc;

        use pm_geometry::{KnotVector, NurbsCurve};

        // The bent edge from the pole of the wedge, rebuilt from the intersection of its faces (a patch and a plane,
        // traced): its curve is the data of the branch, bounded at both ends, the edge over their range. The distance
        // of the curve of the file from it is measured over the data alone, and the solid is that of the straight
        // edge, as before the intersection gave data.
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
        let ids = world.import_solids(&spec, named).expect("imported");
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
        let error = World::new().import_solids(&spec, named).expect_err("fails");
        let ImportError::OutOfTolerance { cell, deviation } = error else {
            panic!("out of tolerance, got {error:?}");
        };
        assert_eq!(cell, ImportCell::Edge(e));
        assert!(deviation > MAX_CURVE_APPROXIMATION, "{deviation}");
    }

    #[test]
    fn an_edge_farther_from_its_face_than_the_largest_tolerance_fails() {
        // The top of the box lifted by ten times the largest local tolerance: its lanes lie that far from their edges.
        let mut spec = block(Vec3::new(1.0, 1.0, 1.0));
        let Surface::Plane(top) = &spec.solids[0].shells[0][1].surface else {
            unreachable!("a box has planes")
        };
        let f = top.frame();
        let lifted = Frame::new(f.origin() + Vec3::new(0.0, 0.0, 10.0 * MAX_LOCAL_TOL), f.z(), f.x());
        spec.solids[0].shells[0][1].surface = Surface::Plane(Plane::new(lifted.expect("not parallel")));
        let error = World::new().import_solids(&spec, named).expect_err("fails");
        let ImportError::OutOfTolerance { cell, deviation } = error else {
            panic!("out of tolerance, got {error:?}");
        };
        assert!(matches!(cell, ImportCell::Edge(_)), "{cell:?}");
        assert!((deviation - 10.0 * MAX_LOCAL_TOL).abs() < 1e-9, "{deviation}");
    }

    #[test]
    fn a_world_with_a_coarser_bound_takes_an_edge_off_its_face_up_to_that_bound() {
        let lifted_by = |height: f64| {
            let mut spec = block(Vec3::new(1.0, 1.0, 1.0));
            let Surface::Plane(top) = &spec.solids[0].shells[0][1].surface else {
                unreachable!("a box has planes")
            };
            let f = top.frame();
            let lifted = Frame::new(f.origin() + Vec3::new(0.0, 0.0, height), f.z(), f.x());
            spec.solids[0].shells[0][1].surface = Surface::Plane(Plane::new(lifted.expect("not parallel")));
            spec
        };
        let bound = 10.0 * MAX_LOCAL_TOL;
        let mut world = World::with_tolerance_bound(bound);
        let bodies = world
            .import_solids(&lifted_by(5.0 * MAX_LOCAL_TOL), named)
            .expect("imports");
        assert_eq!(world.deep_check(None), vec![]);
        let largest = world.body(bodies[0]).edges().map(|e| e.tolerance()).fold(0.0, f64::max);
        assert!((largest - 5.0 * MAX_LOCAL_TOL).abs() < 1e-9, "{largest}");
        let beyond = World::with_tolerance_bound(bound).import_solids(&lifted_by(2.0 * bound), named);
        assert!(matches!(beyond, Err(ImportError::OutOfTolerance { .. })), "{beyond:?}");
    }

    #[test]
    fn a_whole_sphere_has_no_loops_and_its_points_lie_on_it() {
        let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
        let spec = |surface: Surface, points: Vec<Vec3>| BoundarySpec {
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
            .import_solids(&spec(sphere.clone(), vec![Vec3::Z * 2.0]), named)
            .expect("a whole sphere with a point on it imports");
        assert_eq!(world.body(bodies[0]).faces().count(), 1);
        assert_eq!(world.body(bodies[0]).vertices().count(), 0);
        let off = world.import_solids(&spec(sphere, vec![Vec3::Z * 3.0]), named);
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
        let plane = world.import_solids(&spec(Surface::Plane(Plane::new(frame)), Vec::new()), named);
        assert_eq!(plane, Err(ImportError::Unbounded(0)));
    }

    #[test]
    fn a_body_or_a_face_the_callback_leaves_unnamed_is_a_bug() {
        for left in [ImportCell::Body(0), ImportCell::Face(3)] {
            let payload = pm_errors::Bug::guard(|| {
                let _ = World::new().import_solids(&block(Vec3::new(1.0, 1.0, 1.0)), |cell| {
                    if cell == left { None } else { named(cell) }
                });
            })
            .expect_err("a bug");
            assert_eq!(payload.kind, pm_errors::BugKind::Unnamed);
            assert!(payload.detail.contains(&format!("{left:?}")), "{}", payload.detail);
        }
    }
}
