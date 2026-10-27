//! The full check: the topology, the full Euler–Poincaré formula, the minimum size of edges and the geometry within
//! the tolerances.

use std::collections::BTreeSet;

use pm_geometric_algorithms::prelude::*;
use pm_geometry::{CurveEval, SurfaceEval};
use pm_numerics::{LINEAR_RESOLUTION, MIN_FEATURE_FACTOR};
use pm_oriented_geometry::prelude::*;
use pm_topology::{BodyId, CheckError, CheckScope, EdgeId, EdgeRef, FaceId, LoopId, VertexId, VertexRef, World};

/// A violation the full check finds.
///
/// Deviation: the errors of the topology are wrapped instead of joined into one enum with those of the geometry,
/// because the topology lies below and does not produce the geometric ones. Like the topology the variants carry IDs;
/// the feature layer translates them into names.
#[derive(Clone, Debug, PartialEq)]
pub enum DeepCheckError {
    /// A violation of the topology; from the full check also an `EulerPoincare` whose characteristic is the left side
    /// of the formula with the genus of every face.
    Topology(CheckError),
    /// An edge is shorter than its minimum size.
    EdgeTooShort {
        /// The edge.
        edge: EdgeId,
        /// Its length.
        length: f64,
    },
    /// The curve of a lane on its surface deviates from the curve of the edge at the same parameter by more than the
    /// tolerance of the edge.
    EdgeOffTolerance {
        /// The edge.
        edge: EdgeId,
        /// The largest deviation found over its lanes.
        deviation: f64,
        /// The tolerance of the edge.
        tol: f64,
    },
    /// The point of a vertex lies farther than its tolerance from an end of a curve of its edges or lanes.
    VertexOffTolerance {
        /// The vertex.
        vertex: VertexId,
        /// The largest distance found.
        deviation: f64,
        /// The tolerance of the vertex.
        tol: f64,
    },
    /// The curves of two consecutive lanes of a loop are not chained in the parameter plane: they jump by at least
    /// half a period.
    LoopNotChained {
        /// The loop.
        r#loop: LoopId,
    },
}

/// See [`crate::AnalysisWorld::deep_check`].
pub(crate) fn deep_check(world: &World, body: Option<BodyId>) -> Vec<DeepCheckError> {
    let topology = world.check_topology(CheckScope::Feature);
    if !topology.is_empty() {
        return topology.into_iter().map(DeepCheckError::Topology).collect();
    }
    let bodies: Vec<BodyId> = match body {
        Some(b) => vec![b],
        None => world.bodies().iter().map(|(b, _)| b).collect(),
    };
    let mut errors = Vec::new();
    let mut faces: Vec<FaceId> = Vec::new();
    for &b in &bodies {
        for shell in world.body(b).shells() {
            if let Err(characteristic) = shell.genus() {
                let doubly_periodic = shell.faces().filter(|f| f.surface().is_doubly_periodic()).count();
                errors.push(DeepCheckError::Topology(CheckError::EulerPoincare {
                    shell: shell.id(),
                    characteristic,
                    doubly_periodic,
                }));
            }
        }
        faces.extend(world.body(b).faces().map(|f| f.id()));
    }
    // In the order of the IDs, so that the errors are.
    let (mut edges, mut vertices) = world.edges_and_vertices(&faces);
    edges.sort_unstable();
    vertices.sort_unstable();
    let loops: BTreeSet<LoopId> = faces
        .iter()
        .flat_map(|&f| world.face(f).loops().map(|l| l.id()))
        .collect();
    for &e in &edges {
        check_edge(world, e, &mut errors);
    }
    for &v in &vertices {
        check_vertex(world, v, &mut errors);
    }
    for &l in &loops {
        if !is_chained(world, l) {
            errors.push(DeepCheckError::LoopNotChained { r#loop: l });
        }
    }
    errors
}

/// The minimum size and the deviation of the lanes of an edge.
fn check_edge(world: &World, e: EdgeId, errors: &mut Vec<DeepCheckError>) {
    let edge = world.edge(e);
    let ends = edge.vertices().map(|v| v.tolerance());
    let largest = ends.fold(edge.tolerance().max(LINEAR_RESOLUTION), f64::max);
    let length = edge.length();
    if length < MIN_FEATURE_FACTOR * largest {
        errors.push(DeepCheckError::EdgeTooShort { edge: e, length });
    }
    let deviation = edge_deviation(edge);
    if deviation > edge.tolerance() {
        errors.push(DeepCheckError::EdgeOffTolerance {
            edge: e,
            deviation,
            tol: edge.tolerance(),
        });
    }
}

/// The distance of a vertex from the ends of the curves of its edges and lanes.
fn check_vertex(world: &World, v: VertexId, errors: &mut Vec<DeepCheckError>) {
    let vertex = world.vertex(v);
    let deviation = vertex_deviation(vertex);
    if deviation > vertex.tolerance() {
        errors.push(DeepCheckError::VertexOffTolerance {
            vertex: v,
            deviation,
            tol: vertex.tolerance(),
        });
    }
}

/// See [`crate::AnalysisEdgeRef::deviation`].
pub(crate) fn edge_deviation(edge: EdgeRef<'_>) -> f64 {
    edge.lanes()
        .map(|l| {
            edge.curve()
                .deviation_on_surface(l.face().surface(), l.pcurve(), edge.t0(), edge.t1())
        })
        .fold(0.0, f64::max)
}

/// See [`crate::AnalysisVertexRef::deviation`].
pub(crate) fn vertex_deviation(vertex: VertexRef<'_>) -> f64 {
    let p = vertex.point();
    let v = vertex.id();
    let mut deviation: f64 = 0.0;
    for edge in vertex.edges() {
        for (end, t) in [(edge.start(), edge.t0()), (edge.end(), edge.t1())] {
            if end.map(|x| x.id()) != Some(v) {
                continue;
            }
            deviation = deviation.max(edge.curve().eval(t).dist(p));
            for lane in edge.lanes() {
                deviation = deviation.max(lane.pcurve().eval_on(lane.face().surface(), t).dist(p));
            }
        }
    }
    deviation
}

/// True if no lane of the loop jumps by half a period or more in a periodic direction from the one before it. The
/// last lane is not compared with the first: a loop around the surface closes there by its winding, a whole period.
/// A jump at a pole ([`Surface::is_pole`](pm_geometry::Surface::is_pole) within the tolerance of the vertex) is no
/// break: there every value of the coordinate is the same point, and a loop through the pole of a sphere or the apex
/// of a cone goes on at the longitude of the next lane.
fn is_chained(world: &World, l: LoopId) -> bool {
    let lp = world.r#loop(l);
    let surface = lp.face().surface();
    let (pu, pv) = surface.periods();
    let lanes: Vec<_> = lp.lanes().collect();
    lanes.windows(2).all(|w| {
        let (a, b) = (w[0], w[1]);
        let gap = b.start_uv() - a.end_uv();
        let jumps = |d: f64, p: Option<f64>| p.is_some_and(|p| 2.0 * d.abs() >= p);
        let tol = a.end_vertex().map_or(LINEAR_RESOLUTION, |v| v.tolerance());
        !(jumps(gap.x, pu) || jumps(gap.y, pv)) || surface.is_pole(a.end_uv(), tol)
    })
}
