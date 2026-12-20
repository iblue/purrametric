//! The samples of an edge by its curve: the parameters at which every face at the edge has a point of its mesh, before
//! the halvings its faces ask for.

use pm_geometric_algorithms::prelude::*;
use pm_topology::{EdgeRef, VertexRef};

/// What the samples of an edge make of the spans of its curve.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum SpanSamples {
    /// A point at every boundary of a span ([`GeometricAlgorithmsCurve::sample`]): for a mesh, whose triangles rely on
    /// boundaries no coarser than the spans.
    Every,
    /// Only the points the chord and the angle ask for ([`GeometricAlgorithmsCurve::sample_runs`]): for the region of
    /// the mass properties, which needs nothing but a polygon that does not cross itself.
    AsNeeded,
}

/// The parameters at which the curve of `edge` asks for a sample: chords deviating at most `chord`, tangents at most
/// `angle` apart, at the boundaries of the spans as `spans` says, ascending from t0 to t1, without the samples next
/// to a vertex that lie on another edge there ([`without_corner_samples`]). What a face needs along the edge beyond
/// that, it asks for as halvings.
///
/// # Cost
/// O(samples) evaluations, plus the projections of [`without_corner_samples`].
pub(crate) fn edge_samples(edge: EdgeRef<'_>, chord: f64, angle: f64, spans: SpanSamples) -> Vec<f64> {
    let mut ts = match spans {
        SpanSamples::Every => edge.curve().sample(edge.t0(), edge.t1(), chord, Some(angle)),
        SpanSamples::AsNeeded => edge.curve().sample_runs(edge.t0(), edge.t1(), chord, Some(angle)),
    };
    without_corner_samples(edge, &mut ts);
    ts
}

/// Leaves out the inner samples of the edge next to a vertex that are no points of their own there:
///
/// - **At the vertex:** a sample at a place of the edge that is its vertex ([`EdgeRef::vertex_at`]: within the
///   tolerances of the edge and the vertex together) is the vertex, which the polygon has as one point. The curves of
///   the lanes at a vertex end anywhere in its ball, so a sample inside it (e.g. at a knot a hair from the end of an
///   edge read from a file) can lie across the next lane, and the polygon of the face would cross itself.
/// - **On another edge:** a sample that lies on another edge at that vertex with which the edge bounds a face, within
///   the sum of the tolerances of both edges ([`GeometricAlgorithmsCurve::leading_on`]): where two edges of a face
///   touch at a vertex, the face between them has no width there, and a sample a hair from the vertex (e.g. where the
///   sampling breaks a circle at a quadrant point) can lie across the other edge.
///
/// Decided per edge against its vertices and all edges there that bound a face with it, not per face against the
/// neighbouring lane, so that every face of the edge keeps the same samples and the meshes meet at it. `ts` ascends
/// along the curve.
///
/// # Cost
/// Per vertex an evaluation of the curve per sample up to the first one off it, and per other edge of a common face a
/// projection per sample up to the first one off it, usually one each.
fn without_corner_samples(edge: EdgeRef<'_>, ts: &mut Vec<f64>) {
    let n = ts.len();
    if n <= 2 {
        return;
    }
    let run = |vertex: Option<VertexRef<'_>>, inner: &[f64], backwards: bool| -> usize {
        let Some(vertex) = vertex else {
            return 0;
        };
        let at_vertex = |t: &&f64| edge.vertex_at(**t) == Some(vertex.id());
        let own = if backwards {
            inner.iter().rev().take_while(at_vertex).count()
        } else {
            inner.iter().take_while(at_vertex).count()
        };
        vertex
            .edges()
            .filter(|other| other.id() != edge.id() && other.faces().any(|f| edge.lane_in(f.id()).is_some()))
            .map(|other| {
                let tol = edge.tolerance() + other.tolerance();
                let (curve, s0, s1) = (other.curve(), other.t0(), other.t1());
                if backwards {
                    edge.curve().leading_on(inner.iter().rev().copied(), curve, s0, s1, tol)
                } else {
                    edge.curve().leading_on(inner.iter().copied(), curve, s0, s1, tol)
                }
            })
            .max()
            .map_or(own, |touching| own.max(touching))
    };
    let after = run(edge.start(), &ts[1..n - 1], false);
    let before = run(edge.end(), &ts[1 + after..n - 1], true);
    ts.drain(n - 1 - before..n - 1);
    ts.drain(1..1 + after);
}
