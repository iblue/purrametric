//! The full check: the topology, the full Euler–Poincaré formula, the minimum size of edges and the geometry within
//! the tolerances; and apart from it, for the tests, faces that fold their surface.

use std::collections::BTreeSet;
use std::f64::consts::FRAC_PI_2;

use pm_face_algorithms::Containment;
use pm_face_algorithms::prelude::*;
use pm_geometric_algorithms::prelude::*;
use pm_geometry::{CurveEval, Surface, SurfaceEval};
use pm_numerics::{Box2, LINEAR_RESOLUTION, MIN_FEATURE_FACTOR, Vec2, Vec3};
use pm_oriented_geometry::prelude::*;
use pm_topology::{
    BodyId, CheckError, CheckScope, EdgeId, EdgeRef, FaceId, FaceRef, LoopId, VertexId, VertexRef, World,
};
use pm_trace::Module;

use crate::parallel::map_slots;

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
    /// The surface of a face folds over itself inside the face: S_u × S_v vanishes along a curve and turns over, so that
    /// the face covers a part of space twice with opposite normals, e.g. a blend whose ball runs along a path more
    /// tightly bent than its radius. Found by [`crate::AnalysisWorld::fold_check`], not by the full check.
    FaceFolds {
        /// The face.
        face: FaceId,
        /// A point of the face near the fold: the centre of the smallest cell of the search where the normals point
        /// apart.
        at: Vec3,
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

/// See [`crate::AnalysisWorld::fold_check`].
pub(crate) fn fold_check(world: &World, body: Option<BodyId>) -> Vec<DeepCheckError> {
    let mut faces: Vec<FaceId> = match body {
        Some(b) => world.body(b).faces().map(|f| f.id()).collect(),
        None => world.faces().iter().map(|(f, _)| f).collect(),
    };
    faces.sort_unstable();
    let folds = map_slots(Module::Analysis, &faces, |&f| fold_of(world.face(f)));
    faces
        .iter()
        .zip(folds)
        .filter_map(|(&face, at)| at.map(|at| DeepCheckError::FaceFolds { face, at }))
        .collect()
}

/// A point near a fold of the surface inside `face`, none if it has none there. Only on a surface whose type can fold
/// ([`Surface::can_fold`]); an analytic one turns its normal over only at a pole, where it has none.
///
/// The (u, v) range of the face is subdivided into cells, depth first, in a fixed order. A cell whose normal cone
/// ([`SurfaceEval::normal_cone`], a bound of every S_u × S_v over the cell) is narrower than a quarter turn has every
/// normal on one side of a plane: S_u × S_v vanishes nowhere in it, and it holds no fold. A wider cell is split into
/// four, until it is no larger in space than the minimum size of the face; there a fold shows as two of its corners
/// and its centre whose normals point apart (a negative product): across a fold S_u × S_v turns over, so that the
/// normals of its two sides point apart by nearly a half turn at any distance, while on a regular surface a cell of
/// that size turns its normal by far less. The cell is a fold of the face if its centre lies inside it. Cells that touch
/// a pole are left out: around a pole the normals of a regular surface fan over every direction.
///
/// Decision: the cones, because they bound every normal of a cell and so see a fold however narrow, also between the
/// points of a mesh; on a regular face a few levels of cells suffice, and along a fold the search goes down one chain
/// of cells and stops at the first fold. Rejected: the normals at the points of the mesh of the face at a quality
/// fine enough that its refinement brings the normals of neighbours together, which misses a fold narrower than the
/// points before the refinement and tripled the evaluations of a blend checked after it (the Newton solves of the
/// round of the rim of a revolved lens 3,401 → 11,172); the zero of |S_u × S_v| at sampled points, which a fold
/// crosses between them.
///
/// The limit: a fold that collapses to one point in space (a rotation whose cross section crosses its axis) lies on
/// the edges of the face that pass through that point as well, so that the classification of the cell finds it on the
/// boundary, not inside, and the fold is not reported.
///
/// # Cost
/// Nothing on a surface that cannot fold; otherwise the layout of the face for its range, a normal cone and five
/// normals per cell, a few cells on a regular face and about four per level of halving down to the minimum size along
/// a fold, one classification per cell whose normals point apart there.
fn fold_of(face: FaceRef<'_>) -> Option<Vec3> {
    let surface = face.surface();
    if !surface.can_fold() {
        return None;
    }
    let minimum = MIN_FEATURE_FACTOR * face.largest_edge_tolerance();
    let pole_tol = face.largest_edge_tolerance();
    let mut cells = vec![face.uv_box()];
    while let Some(cell) = cells.pop() {
        if surface.normal_cone(cell).half_angle() < FRAC_PI_2 {
            continue;
        }
        let corners = [
            cell.min,
            Vec2::new(cell.max.x, cell.min.y),
            cell.max,
            Vec2::new(cell.min.x, cell.max.y),
        ];
        if corners.iter().any(|&c| surface.is_pole(c, pole_tol)) {
            continue;
        }
        if surface.bounding_box(cell).diagonal() > minimum {
            let mid = cell.center();
            // Pushed in reverse, so that the cells are taken in the order of their quadrants.
            for (lo, hi) in [
                (Vec2::new(mid.x, mid.y), cell.max),
                (Vec2::new(cell.min.x, mid.y), Vec2::new(mid.x, cell.max.y)),
                (Vec2::new(mid.x, cell.min.y), Vec2::new(cell.max.x, mid.y)),
                (cell.min, mid),
            ] {
                cells.push(Box2::new(lo, hi));
            }
            continue;
        }
        if let Some(at) = fold_in(face, surface, cell, corners) {
            return Some(at);
        }
    }
    None
}

/// The point of `face` at the centre of `cell` if the normals S_u × S_v at the `corners` of the cell and at its centre
/// point apart (a negative product of two of them) and the centre lies inside the face: a fold of the surface there.
fn fold_in(face: FaceRef<'_>, surface: &Surface, cell: Box2, corners: [Vec2; 4]) -> Option<Vec3> {
    let mid = cell.center();
    let normal = |uv: Vec2| {
        let d = surface.derivatives(uv.x, uv.y, 1);
        d.at(1, 0).cross(d.at(0, 1))
    };
    let normals = [corners[0], corners[1], corners[2], corners[3], mid].map(normal);
    let apart = normals
        .iter()
        .enumerate()
        .any(|(i, a)| normals[i + 1..].iter().any(|b| a.dot(*b) < 0.0));
    (apart && face.classify(mid) == Containment::Inside).then(|| surface.eval(mid.x, mid.y))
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
