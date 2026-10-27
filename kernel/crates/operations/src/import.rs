//! The import of solids from a boundary description: the geometry and the topology as a file gives them (vertices,
//! edges on curves, faces on surfaces with loops of oriented edges), built into bodies of a world. Independent of the
//! format: a reader (e.g. of STEP) produces the description, this operation adds what the kernel needs and a file does
//! not carry: the range of every edge on its curve, the curve of every lane in the parameter plane of its face, and
//! the tolerances the geometry of the file actually needs.

use pm_analysis::prelude::*;
use pm_face_algorithms::prelude::*;
use pm_geometric_algorithms::IntersectionError;
use pm_geometric_algorithms::prelude::*;
use pm_geometry::{Curve, CurveEval, PCurve, Surface, representative_from};
use pm_naming::Name;
use pm_numerics::{LINEAR_RESOLUTION, MAX_LOCAL_TOL, Vec3, same_parameter};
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
    /// to the left of each loop seen from its normal.
    pub loops: Vec<Vec<(usize, Direction)>>,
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
    /// The surface of a face is not analytic: the curves of its lanes in the parameter plane cannot be fitted yet.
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
    /// An edge or a vertex deviates from its faces by more than the largest local tolerance.
    OutOfTolerance {
        /// The edge or vertex.
        cell: ImportCell,
        /// The measured deviation.
        deviation: f64,
    },
}

/// See [`crate::OperationsWorld::import_solids`].
pub(crate) fn import_solids(
    world: &mut World,
    spec: &BoundarySpec,
    mut name: impl FnMut(ImportCell) -> Option<Name>,
) -> Result<Vec<BodyId>, ImportError> {
    Trace::span(Span::Import, Module::Operations, || {
        let ranges = edge_ranges(spec)?;
        check_faces(spec)?;
        let vertices: Vec<VertexId> = spec
            .vertices
            .iter()
            .enumerate()
            .map(|(i, &p)| world.add_vertex(p, None, name(ImportCell::Vertex(i))))
            .collect();
        let edges: Vec<EdgeId> = spec
            .edges
            .iter()
            .zip(&ranges)
            .enumerate()
            .map(|(i, (e, &(t0, t1)))| {
                world.add_edge(
                    e.curve.clone(),
                    t0,
                    t1,
                    Some(vertices[e.start]),
                    Some(vertices[e.end]),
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
                    let mut loops = Vec::with_capacity(face.loops.len());
                    for lanes in &face.loops {
                        let mut pieces = Vec::with_capacity(lanes.len());
                        for &(e, direction) in lanes {
                            let (t0, t1) = ranges[e];
                            let pcurve =
                                lane_curve(spec, e, t0, t1, &face.surface).map_err(|error| ImportError::Fit {
                                    face: face_index,
                                    error,
                                })?;
                            let lane = LaneSpec {
                                edge: edges[e],
                                direction,
                                pcurve,
                            };
                            pieces.push((lane, t0, t1));
                        }
                        loops.push(LoopSpec {
                            lanes: aligned(&face.surface, pieces, None),
                        });
                    }
                    let cell = ImportCell::Face(face_index);
                    let face_name = name(cell).unwrap_or_else(|| unnamed(cell));
                    world.add_face(shell, face.surface.clone(), face.facing, face_name, None, loops);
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
            let deviation = world.edge(e).deviation();
            check_tolerance(deviation, ImportCell::Edge(i))?;
            if deviation > LINEAR_RESOLUTION {
                world.edge_mut(e).set_tol(deviation);
            }
        }
        for (i, &v) in vertices.iter().enumerate() {
            let deviation = world.vertex(v).deviation();
            check_tolerance(deviation, ImportCell::Vertex(i))?;
            if deviation > LINEAR_RESOLUTION {
                world.vertex_mut(v).set_tol(deviation);
            }
        }
        Ok(bodies)
    })
}

/// Fails if a measured deviation exceeds the largest local tolerance, which an edge or a vertex may then not get.
fn check_tolerance(deviation: f64, cell: ImportCell) -> Result<(), ImportError> {
    if deviation > MAX_LOCAL_TOL {
        return Err(ImportError::OutOfTolerance { cell, deviation });
    }
    Ok(())
}

/// The range [t0, t1] of every edge on its curve: the parameters of its vertices, projected onto the curve. On a
/// periodic curve the end is the first parameter of the end vertex after the start, one whole period for a closed
/// edge. An edge whose two vertices project to the same parameter within the parameter resolution (on a periodic
/// curve modulo the period), or whose end lies before its start, has no length: [`ImportError::EmptyEdge`].
fn edge_ranges(spec: &BoundarySpec) -> Result<Vec<(f64, f64)>, ImportError> {
    spec.edges
        .iter()
        .enumerate()
        .map(|(i, e)| {
            let (lo, hi) = natural_range(&e.curve).ok_or(ImportError::UnsupportedCurve(i))?;
            let parameter = |v: usize| -> Result<f64, ImportError> {
                let (t, distance) = e.curve.project(spec.vertices[v], lo, hi);
                if distance > MAX_LOCAL_TOL {
                    return Err(ImportError::VertexOffCurve { edge: i, distance });
                }
                Ok(t)
            };
            let t0 = parameter(e.start)?;
            let t1 = match e.curve.period() {
                Some(period) if e.start == e.end => t0 + period,
                Some(period) => {
                    let t1 = representative_from(parameter(e.end)?, t0, period);
                    if same_parameter(t1, t0 + period) {
                        return Err(ImportError::EmptyEdge(i));
                    }
                    t1
                }
                None => parameter(e.end)?,
            };
            if t1 <= t0 || same_parameter(t1, t0) {
                return Err(ImportError::EmptyEdge(i));
            }
            Ok((t0, t1))
        })
        .collect()
}

/// The range in which the parameters of the vertices of an edge on `curve` are sought: one period of a periodic
/// curve, the whole line, the knot range of a NURBS curve. Empty for curves a file does not give.
fn natural_range(curve: &Curve) -> Option<(f64, f64)> {
    match curve {
        Curve::Line(_) => Some((f64::NEG_INFINITY, f64::INFINITY)),
        Curve::Circle(_) | Curve::Ellipse(_) => curve.period().map(|p| (0.0, p)),
        Curve::Nurbs(n) => Some(n.knots().range()),
        Curve::Intersection(_) | Curve::Surface(_) => None,
    }
}

/// Fails for a face on a surface without the fitting of curves in its parameter plane, and for a face that runs
/// through an edge twice.
fn check_faces(spec: &BoundarySpec) -> Result<(), ImportError> {
    let faces = spec.solids.iter().flat_map(|s| &s.shells).flatten();
    for (i, face) in faces.enumerate() {
        if matches!(face.surface, Surface::Nurbs(_) | Surface::Extrusion(_)) {
            return Err(ImportError::UnsupportedSurface(i));
        }
        let mut edges: Vec<usize> = face.loops.iter().flatten().map(|&(e, _)| e).collect();
        edges.sort_unstable();
        if edges.windows(2).any(|w| w[0] == w[1]) {
            return Err(ImportError::Seam(i));
        }
    }
    Ok(())
}

/// The curve of the lane of edge `e` in the parameter plane of `surface`: exact where the curve lies in a plane,
/// otherwise fitted, closed over a whole period for a closed edge.
fn lane_curve(spec: &BoundarySpec, e: usize, t0: f64, t1: f64, surface: &Surface) -> Result<PCurve, IntersectionError> {
    let edge = &spec.edges[e];
    if let Surface::Plane(plane) = surface
        && let Some(pcurve) = edge.curve.in_plane(plane)
    {
        return Ok(pcurve);
    }
    let closed = edge.start == edge.end;
    edge.curve.pcurve_on(surface, t0, t1, closed).map(|(pcurve, _)| pcurve)
}

#[cfg(test)]
mod tests {
    use std::f64::consts::TAU;

    use pm_geometry::{Circle, Cylinder, Frame, Line, Plane};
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
            },
            BoundaryFace {
                surface: Surface::Plane(Plane::new(frame(0.0))),
                facing: Facing::Inward,
                loops: vec![vec![(0, Direction::Against)]],
            },
            BoundaryFace {
                surface: Surface::Plane(Plane::new(frame(h))),
                facing: Facing::Outward,
                loops: vec![vec![(1, Direction::Along)]],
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
