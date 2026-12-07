//! Match: a boundary chain placed so that the boundary curve of the surface follows a target chain of Curves, and with G1
//! the surface leaving it tangent to the surface beside the target.

use pm_geometric_algorithms::PreparedCurve;
use pm_geometry::CurveChain;
use pm_numerics::{
    Comparison, LINEAR_RESOLUTION, Matrix, Vec3, Vector, compare_with_tolerance, larger_exact, smaller_exact,
};

use crate::builder::CageBuilder;
use crate::cage::{Cage, Elements};
use crate::error::{CageError, Parameter};
use crate::fit::{fit_chain, is_cyclic, nearest_place, restarted_at};
use crate::ids::{CageVertexId, EdgeIndex, VertexIndex};
use crate::layout::Layout;
use crate::ops::Outcome;
use crate::ops::limit::{layout_of, no_surface};
use crate::ops::round::FACES_AROUND_MIN;
use crate::ops::support::{distinct, moved, require_vertices};
use crate::source::GeometrySource;
use crate::topology::CageTopology;
use crate::walk::QUAD_SIDES;

/// The fewest vertices of a chain to match: two, one edge between them.
const CHAIN_VERTICES_MIN: usize = 2;

/// How many points of each half of a cage edge the distance between the boundary curve and the target is measured at,
/// besides its two ends: the boundary curve of a cage edge is a cubic piece of a spline, whose distance from a smooth
/// target varies slowly over the span, so a sixteenth of the span between samples overlooks a fraction of a percent of
/// the largest distance.
const DEVIATION_SAMPLES: usize = 8;

/// How the surface continues from a matched chain.
///
/// # Examples
/// ```
/// use pm_subd::MatchContinuity;
///
/// // G1 asks for more than G0: the surface also leaves the chain tangent to the surface beside the target.
/// assert_ne!(MatchContinuity::G0, MatchContinuity::G1);
/// ```
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum MatchContinuity {
    /// The boundary curve of the surface follows the target (positional continuity).
    G0,
    /// In addition the surface leaves the chain tangent to the surface beside the target: its derivative across the
    /// boundary lies in the tangent plane of that surface at every vertex of the chain.
    G1,
}

/// The parameters of the tool Match: the vertices of a boundary chain are placed so that the boundary curve of the
/// surface follows a target chain of Curves.
///
/// **Which part of the target.** The part between the point of the target nearest to the limit point of the first vertex of
/// the chain and the one nearest to the limit point of its last vertex. If the target is open it is the part between them,
/// run in the direction from the first to the last, which may be against the direction of the target. If it is closed, it
/// is the shorter way round (the way of the target on a tie). A chain that is a whole boundary loop is matched to a closed
/// target without kinks, run once round from the point nearest to its first vertex in the direction that reaches the
/// point nearest to its second vertex first.
///
/// **G0.** The part is fitted ([`fit_chain`](crate::fit_chain)) with as many faces as the chain has edges, its samples are
/// the places of the limit points of the vertices, and the chain is placed by the least-squares solve of the limit
/// points ([`Layout::solve_limit_points`](crate::Layout::solve_limit_points)), all other vertices staying. The ends of the
/// chain need not be corners: a chain that is part of a longer boundary has its end limit points depend on the vertices
/// beyond it, which stay. The boundary curve of the surface is then the cubic spline through the samples; the largest
/// distance between it and the part of the target is measured and returned as the deviation of the outcome
/// ([`Applied::deviation`](crate::Applied::deviation)): at the places beside the samples the spline departs from the target by
/// the sag of its fit, and where the target has a kink the surface rounds it unless the edges across the chain are creased
/// (Match does not change the tags).
///
/// **G1.** The vertices of the next row inward, the neighbours of the chain across the boundary, are moved along the
/// normals of the surface beside the target by amounts a_j so that the derivative of the surface across the boundary lies in
/// the tangent plane there. The derivative across the boundary at the vertex k is (D₍ₖ₋₁₎ + 4 Dₖ + D₍ₖ₊₁₎) / 6 for the
/// differences Dⱼ between the row and the chain (at a corner of the sheet Dₖ), and it is perpendicular to the normal nₖ at
/// the sample of the vertex: the tridiagonal system Σⱼ Aₖⱼ (nₖ · nⱼ) aⱼ = −nₖ · Σⱼ Aₖⱼ Dⱼ in the amounts, solved for the
/// whole chain at once. The normals come from the geometry source of the operation, which stands for the surface beside
/// the target: [`GeometrySource::nearest`] at the sample of each vertex, its normal oriented as the surface is. The row
/// must be a plain row of quads. A frozen vertex of the chain or of the row stays where it is.
///
/// # Examples
/// ```
/// use pm_geometry::{ChainPiece, Curve, CurveChain, Frame, Line};
/// use pm_numerics::Vec3;
/// use pm_subd::{Anchor, Cage, CageOp, MatchContinuity, MatchParameters, NoGeometry, Placement, PlaneParameters};
///
/// // A plane of 4 × 2 faces; its lower edge is matched to a line 0.5 above the plane.
/// let plane = CageOp::Plane(PlaneParameters {
///     placement: Placement { frame: Frame::WORLD, anchor: Anchor::Corner },
///     length: 4.0,
///     width: 2.0,
///     faces: [4, 2],
/// });
/// let sheet = Cage::new().apply(&plane, &NoGeometry).expect("a plane").cage;
/// let chain: Vec<_> = (1..=5).map(|n| sheet.vertex_by_number(n).expect("a vertex")).collect();
/// let line = Curve::Line(Line::new(Vec3::new(0.0, 0.0, 0.5), Vec3::X));
/// let op = CageOp::Match(MatchParameters {
///     chain,
///     target: CurveChain::new(vec![ChainPiece::new(line, 0.0, 4.0, false)], false),
///     continuity: MatchContinuity::G0,
/// });
/// let applied = sheet.apply(&op, &NoGeometry).expect("the chain is a boundary chain");
/// // The line is straight and the chain's vertices are at equal steps: the surface follows it to rounding.
/// assert!(applied.deviation.expect("measured") < 1e-9);
/// ```
#[derive(Clone, Debug, PartialEq)]
pub struct MatchParameters {
    /// The vertices of the chain in order, each joined to the next by a boundary edge; at least 2, each once; the last is
    /// joined to the first by a boundary edge too if the chain is a whole boundary loop.
    pub chain: Vec<CageVertexId>,
    /// The target: a chain of curves, open or closed.
    pub target: CurveChain,
    /// Whether the surface only follows the target or leaves it tangent to the surface beside it.
    pub continuity: MatchContinuity,
}

/// A chain of boundary vertices checked against the topology.
struct BoundaryChain {
    vertices: Vec<VertexIndex>,
    edges: Vec<EdgeIndex>,
    closed: bool,
}

/// The chain of vertices as a boundary chain of the cage.
///
/// # Errors
/// [`CageError::TooFewElements`] for fewer than 2 vertices; [`CageError::RepeatedVertex`]; [`CageError::NotBoundary`] for
/// two consecutive vertices joined by an inner edge, [`CageError::NotAChain`] for two that no edge joins.
fn boundary_chain_of(cage: &Cage, chain: &[CageVertexId]) -> Result<BoundaryChain, CageError> {
    require_vertices(cage, chain);
    if distinct(chain).len() != chain.len() {
        let repeated = chain
            .iter()
            .enumerate()
            .find(|&(k, v)| chain[..k].contains(v))
            .map(|(_, &v)| v)
            .expect("a repeat was counted");
        return Err(CageError::RepeatedVertex(repeated));
    }
    if chain.len() < CHAIN_VERTICES_MIN {
        return Err(CageError::TooFewElements {
            needed: CHAIN_VERTICES_MIN,
        });
    }
    let topology = cage.topology();
    let vertices: Vec<VertexIndex> = chain
        .iter()
        .map(|&v| topology.vertex_index(v).expect("the cage holds the vertex"))
        .collect();
    let mut edges = topology.boundary_path(&vertices).map_err(|at| {
        let (from, to) = (vertices[at], vertices[at + 1]);
        match topology.edge_joining(from, to) {
            Some(edge) => CageError::NotBoundary(topology.edge_id(edge)),
            None => CageError::NotAChain {
                from: chain[at],
                to: chain[at + 1],
            },
        }
    })?;
    let first_last = [vertices[vertices.len() - 1], vertices[0]];
    let closing = topology
        .edge_joining(first_last[0], first_last[1])
        .filter(|&edge| topology.is_boundary_edge(edge));
    let closed = vertices.len() >= FACES_AROUND_MIN as usize
        && closing.is_some_and(|edge| {
            topology
                .boundary_chain(edge)
                .is_some_and(|boundary| boundary.vertices.len() == vertices.len())
        });
    if closed {
        edges.push(closing.expect("a closed chain has its closing edge"));
    }
    Ok(BoundaryChain {
        vertices,
        edges,
        closed,
    })
}

/// The part of the target a chain from `a` to `b` follows ([`MatchParameters`]).
///
/// # Parameters
/// - `target`: the target.
/// - `a`: the limit point of the first vertex of the chain.
/// - `b`: the limit point of its last vertex (the second vertex, for a whole loop).
/// - `closed`: whether the chain is a whole loop.
///
/// # Errors
/// [`CageError::TargetMismatch`] for a whole loop and a target that is open or has kinks; [`CageError::TargetEmpty`] where
/// the two nearest points coincide on an open target.
fn target_part(target: &CurveChain, a: Vec3, b: Vec3, closed: bool) -> Result<CurveChain, CageError> {
    let (piece, parameter, _) = nearest_place(target, a);
    if closed {
        if !target.is_closed() {
            return Err(CageError::TargetMismatch);
        }
        let forward = restarted_at(target, (piece, parameter));
        if !is_cyclic(&forward) {
            return Err(CageError::TargetMismatch);
        }
        // The way round that reaches the nearest point of the second vertex first.
        let (reached, t, _) = nearest_place(&forward, b);
        let first = (0, forward.pieces()[0].start_parameter());
        let there = forward
            .portion(first, (reached, t))
            .map_or(0.0, |part| part.length().unwrap_or(f64::INFINITY));
        let total = forward.length().unwrap_or(f64::INFINITY);
        return Ok(
            if compare_with_tolerance(there, total - there, LINEAR_RESOLUTION) == Comparison::Greater {
                forward.reversed()
            } else {
                forward
            },
        );
    }
    let (end_piece, end_parameter, _) = nearest_place(target, b);
    let length = |part: &Option<CurveChain>| {
        part.as_ref()
            .map_or(f64::INFINITY, |p| p.length().unwrap_or(f64::INFINITY))
    };
    let (forward, backward) = if target.is_closed() {
        // Run once round from the first place, both ways: the shorter part to the second.
        let round = restarted_at(target, (piece, parameter));
        let start = (0, round.pieces()[0].start_parameter());
        let turned = round.reversed();
        let (f_piece, f_t, _) = nearest_place(&round, b);
        let (r_piece, r_t, _) = nearest_place(&turned, b);
        let r_start = (0, turned.pieces()[0].start_parameter());
        (
            round.portion(start, (f_piece, f_t)),
            turned.portion(r_start, (r_piece, r_t)),
        )
    } else {
        let n = target.pieces().len();
        let flipped = target.reversed();
        (
            target.portion((piece, parameter), (end_piece, end_parameter)),
            flipped.portion((n - 1 - piece, parameter), (n - 1 - end_piece, end_parameter)),
        )
    };
    let part = match (&forward, &backward) {
        (Some(_), None) => forward,
        (None, Some(_)) => backward,
        (None, None) => None,
        (Some(_), Some(_)) => {
            // Both ways exist on a closed target: the shorter, the way of the target on a tie.
            if compare_with_tolerance(length(&forward), length(&backward), LINEAR_RESOLUTION) == Comparison::Greater {
                backward
            } else {
                forward
            }
        }
    };
    part.ok_or(CageError::TargetEmpty)
}

/// The vertices of the row inward of a chain, and the continuation of the boundary beyond each end.
struct Row {
    /// The vertex across the boundary from every vertex of the chain.
    across: Vec<VertexIndex>,
    /// For the first and the last vertex of an open chain whose boundary goes on beyond it: the next boundary vertex and
    /// the vertex across the boundary from it.
    beyond: [Option<(VertexIndex, VertexIndex)>; 2],
}

/// The edges at a vertex that are none of the given.
fn other_edges(topology: &CageTopology, vertex: VertexIndex, taken: &[EdgeIndex]) -> Vec<EdgeIndex> {
    topology
        .vertex_edges(vertex)
        .into_iter()
        .filter(|edge| !taken.contains(edge))
        .collect()
}

/// The row of quads inward of a boundary chain.
///
/// A vertex inside the chain has one edge besides the chain's, into the surface: its neighbour across. An end of an open
/// chain is a corner of the sheet (one other edge, a boundary edge: the neighbour across is the vertex it leads to) or the
/// end of a longer boundary (a boundary edge going on and an inner edge into the surface). The faces beside the chain's
/// edges must be quads of the two chain vertices and their neighbours across.
///
/// # Errors
/// [`CageError::NotARow`] with the first vertex where the row is no plain row of quads.
fn row_inward(topology: &CageTopology, chain: &BoundaryChain) -> Result<Row, CageError> {
    let n = chain.vertices.len();
    let not_a_row = |v: VertexIndex| CageError::NotARow(topology.vertex_id(v));
    let mut across = Vec::with_capacity(n);
    let mut beyond = [None, None];
    for (k, &v) in chain.vertices.iter().enumerate() {
        let own: Vec<EdgeIndex> = if chain.closed {
            vec![chain.edges[(k + n - 1) % n], chain.edges[k]]
        } else {
            [k.checked_sub(1), (k + 1 < n).then_some(k)]
                .into_iter()
                .flatten()
                .map(|e| chain.edges[e])
                .collect()
        };
        let others = other_edges(topology, v, &own);
        let end = !chain.closed && (k == 0 || k == n - 1);
        let (inner, boundary): (Vec<EdgeIndex>, Vec<EdgeIndex>) =
            others.iter().partition(|&&e| !topology.is_boundary_edge(e));
        let (via, onward) = match (end, inner.len(), boundary.len()) {
            (false, 1, 0) => (inner[0], None),
            (true, 0, 1) => (boundary[0], None),
            (true, 1, 1) => (inner[0], Some(boundary[0])),
            _ => return Err(not_a_row(v)),
        };
        across.push(topology.other_end(via, v));
        if let Some(edge) = onward {
            let next = topology.other_end(edge, v);
            // The next boundary vertex has the neighbour across the boundary as the chain's vertices have, or is a corner of
            // the sheet, whose other edge leads to it.
            let others = other_edges(topology, next, &[edge]);
            let (inner, boundary): (Vec<EdgeIndex>, Vec<EdgeIndex>) =
                others.iter().partition(|&&e| !topology.is_boundary_edge(e));
            let via = match (inner.len(), boundary.len()) {
                (0, 1) => boundary[0],
                (1, 1) => inner[0],
                _ => return Err(not_a_row(v)),
            };
            let inward = [via];
            beyond[usize::from(k != 0)] = Some((next, topology.other_end(inward[0], next)));
        }
    }
    // The row must be distinct from the chain and from itself, and the faces beside the chain plain quads.
    let mut seen = chain.vertices.clone();
    for (k, &a) in across.iter().enumerate() {
        if seen.contains(&a) {
            return Err(not_a_row(chain.vertices[k]));
        }
        seen.push(a);
    }
    for (k, &edge) in chain.edges.iter().enumerate() {
        let next = (k + 1) % n;
        let (face, _) = topology.edge_faces(edge);
        let corners: Vec<VertexIndex> = topology.face_vertices(face).collect();
        let wanted = [chain.vertices[k], chain.vertices[next], across[k], across[next]];
        if corners.len() != QUAD_SIDES || !wanted.iter().all(|w| corners.contains(w)) {
            return Err(not_a_row(chain.vertices[k]));
        }
    }
    Ok(Row { across, beyond })
}

/// The weights (1, 4, 1) / 6 of the derivative across the boundary at a vertex over the differences of its row.
const ACROSS_WEIGHTS: [f64; 3] = [1.0 / 6.0, 4.0 / 6.0, 1.0 / 6.0];

/// The row moved so that the derivative of the surface across the boundary lies in the tangent plane at every vertex of
/// the chain.
///
/// # Parameters
/// - `positions`: the positions of all vertices, the chain already placed.
/// - `chain`, `row`: the chain and its row inward.
/// - `normals`: the unit normal at the sample of every vertex of the chain.
///
/// # Returns
/// The amount to move each vertex of the row along the normal of its vertex of the chain.
fn amounts_across(positions: &[Vec3], chain: &BoundaryChain, row: &Row, normals: &[Vec3]) -> Vec<f64> {
    let n = chain.vertices.len();
    let difference = |k: usize| positions[row.across[k].at()] - positions[chain.vertices[k].at()];
    let external = |end: usize| row.beyond[end].map(|(next, over)| positions[over.at()] - positions[next.at()]);
    let mut matrix = Matrix::zeros(n, n);
    let mut rhs = Vector::zeros(n);
    for k in 0..n {
        // The terms of the derivative across at the vertex k: (index, weight), and what lies beyond the end.
        let mut terms: Vec<(usize, f64)> = Vec::new();
        let mut fixed = Vec3::ZERO;
        if chain.closed {
            terms.extend([
                ((k + n - 1) % n, ACROSS_WEIGHTS[0]),
                (k, ACROSS_WEIGHTS[1]),
                ((k + 1) % n, ACROSS_WEIGHTS[2]),
            ]);
        } else if k == 0 || k == n - 1 {
            let end = usize::from(k != 0);
            match external(end) {
                Some(outside) => {
                    let inside = if k == 0 { 1 } else { n - 2 };
                    terms.extend([(k, ACROSS_WEIGHTS[1]), (inside, ACROSS_WEIGHTS[2])]);
                    fixed = outside * ACROSS_WEIGHTS[0];
                }
                None => terms.push((k, 1.0)),
            }
        } else {
            terms.extend([
                (k - 1, ACROSS_WEIGHTS[0]),
                (k, ACROSS_WEIGHTS[1]),
                (k + 1, ACROSS_WEIGHTS[2]),
            ]);
        }
        let mut offset = fixed;
        for &(j, weight) in &terms {
            matrix[(k, j)] += weight * normals[k].dot(normals[j]);
            offset = offset + difference(j) * weight;
        }
        rhs[k] = -normals[k].dot(offset);
    }
    matrix.qr().solve(&rhs).values().to_vec()
}

/// The largest distance between the boundary curve of the surface along the chain and the part of the target.
///
/// # Errors
/// [`CageError::NoSurface`] where the surface of the placed cage cannot be made.
fn deviation_of(
    topology: &CageTopology,
    layout: &Layout,
    positions: &[Vec3],
    chain: &BoundaryChain,
    part: &CurveChain,
) -> Result<f64, CageError> {
    let complex = layout.surface(positions).map_err(|error| no_surface(&error))?;
    let curves: Vec<PreparedCurve> = part
        .pieces()
        .iter()
        .map(|p| PreparedCurve::new(&p.curve, p.t0, p.t1))
        .collect();
    let distance = |point: Vec3| {
        curves
            .iter()
            .map(|curve| curve.project(point).1)
            .fold(f64::INFINITY, |best, d| {
                smaller_exact(
                    d,
                    best,
                    "distances to the pieces of the target: the least names the nearest piece",
                )
            })
    };
    let n = chain.vertices.len();
    let mut worst = 0.0;
    for (k, &edge) in chain.edges.iter().enumerate() {
        let (a, b) = (chain.vertices[k], chain.vertices[(k + 1) % n]);
        // The face beside the boundary edge runs through it from one end to the other: from `from` at the corner `c`.
        let (face, _) = topology.edge_faces(edge);
        let corners: Vec<VertexIndex> = topology.face_vertices(face).collect();
        let c = corners.iter().position(|&v| v == a).expect("the face has the vertex");
        let forward = corners[(c + 1) % corners.len()] == b;
        let (start, next) = if forward {
            (c, (c + 1) % corners.len())
        } else {
            (
                corners.iter().position(|&v| v == b).expect("the face has the vertex"),
                c,
            )
        };
        for half in 0..=DEVIATION_SAMPLES {
            let s = half as f64 / DEVIATION_SAMPLES as f64;
            for (corner, place) in [(start, (s, 0.0)), (next, (0.0, s))] {
                let at = layout.evaluate(&complex, face, corner, place.0, place.1).point;
                worst = larger_exact(
                    distance(at),
                    worst,
                    "distances of the samples of the boundary curve: the largest names the deviation",
                );
            }
        }
    }
    Ok(worst)
}

/// Runs the tool Match. The chain is left selected, and with G1 its row inward.
///
/// # Parameters
/// - `cage`: the cage.
/// - `parameters`: the chain, the target and the continuity.
/// - `context`: the surface beside the target, asked for its normal at the sample of every vertex of the chain with G1.
///
/// # Preconditions
/// The cage holds the vertices; `context` answers with finite points and unit normals.
///
/// # Errors
/// [`CageError::TooFewElements`], [`CageError::RepeatedVertex`], [`CageError::NotAChain`] and [`CageError::NotBoundary`]
/// for a list that is no boundary chain; [`CageError::NoSurface`] where the cage has no surface;
/// [`CageError::TargetMismatch`] and [`CageError::TargetEmpty`] for a target that gives no part to follow; the errors of
/// [`fit_chain`](crate::fit_chain) with [`Parameter::Target`] (a count below the number of runs of the part, a part too
/// short); [`CageError::Unreachable`] where the limit points cannot be brought to the samples; with G1
/// [`CageError::NotARow`] and [`CageError::NoTarget`] with the vertex the source gives no normal for;
/// [`CageError::PositionOutsideModel`] if a place leaves the model space.
///
/// # Cost
/// The layout of the cage (kept with its version), the fit of the part of the target, one least-squares solve over the
/// vertices of the chain and, with G1, a dense solve of the order of the chain; for the deviation the surface of the placed
/// cage and [`DEVIATION_SAMPLES`] projections onto the target per half edge.
pub(crate) fn run(
    cage: &Cage,
    parameters: &MatchParameters,
    context: &dyn GeometrySource,
) -> Result<Outcome, CageError> {
    let chain = boundary_chain_of(cage, &parameters.chain)?;
    let topology = cage.topology();
    let layout = layout_of(cage)?;
    let mut positions = cage.positions();
    let limit = |v: VertexIndex, positions: &[Vec3]| layout.limit_position(v, positions);
    let n = chain.vertices.len();
    let ends = if chain.closed { 1 } else { n - 1 };
    let part = target_part(
        &parameters.target,
        limit(chain.vertices[0], &positions),
        limit(chain.vertices[ends], &positions),
        chain.closed,
    )?;
    let faces = u32::try_from(chain.edges.len()).expect("a chain has fewer edges than u32::MAX");
    let fitted = fit_chain(&part, faces, Parameter::Target)?;
    // The row inward is found before anything is placed: a cage without one fails at once.
    let row = (parameters.continuity == MatchContinuity::G1)
        .then(|| row_inward(topology, &chain))
        .transpose()?;
    let mut placed: Vec<VertexIndex> = Vec::new();
    let free: Vec<usize> = (0..n)
        .filter(|&k| !cage.vertex(topology.vertex_id(chain.vertices[k])).is_frozen())
        .collect();
    if !free.is_empty() {
        let unknowns: Vec<VertexIndex> = free.iter().map(|&k| chain.vertices[k]).collect();
        let targets: Vec<Vec3> = free.iter().map(|&k| fitted.samples[k].point).collect();
        positions = layout.solve_limit_points(&positions, &unknowns, &targets)?.positions;
        placed.extend(unknowns);
    }
    let mut selected = Elements {
        vertices: chain.vertices.iter().map(|&v| topology.vertex_id(v)).collect(),
        ..Elements::default()
    };
    if let Some(row) = row {
        let normals = (0..n)
            .map(|k| {
                context
                    .nearest(fitted.samples[k].point)
                    .map(|(_, normal)| normal)
                    .ok_or(CageError::NoTarget(topology.vertex_id(chain.vertices[k])))
            })
            .collect::<Result<Vec<Vec3>, _>>()?;
        let amounts = amounts_across(&positions, &chain, &row, &normals);
        for (k, &vertex) in row.across.iter().enumerate() {
            if !cage.vertex(topology.vertex_id(vertex)).is_frozen() {
                positions[vertex.at()] = positions[vertex.at()] + normals[k] * amounts[k];
                placed.push(vertex);
            }
        }
        selected
            .vertices
            .extend(row.across.iter().map(|&v| topology.vertex_id(v)));
    }
    let deviation = deviation_of(topology, &layout, &positions, &chain, &part)?;
    let mut builder = CageBuilder::new(cage);
    for &vertex in &placed {
        builder.set_position(topology.vertex_id(vertex), positions[vertex.at()]);
    }
    let mut outcome = moved(builder.finish().cage, Elements::default(), selected)?;
    outcome.deviation = Some(deviation);
    Ok(outcome)
}

#[cfg(test)]
#[path = "match_chain_tests.rs"]
mod tests;
