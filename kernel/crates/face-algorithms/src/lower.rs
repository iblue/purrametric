//! The questions of low dimension before two faces are intersected: a vertex on an edge or a face, an edge against an
//! edge or a face. Each answers with the sum of the tolerances of both objects (a face counts with the linear
//! resolution) and only with what lies in the interior of both: a hit at the end of an edge or on the boundary of a
//! face belongs to the question of lower dimension.

use pm_geometric_algorithms::prelude::*;
use pm_geometric_algorithms::{CurveIntersection, IntersectionError};
use pm_geometry::PCurveEval;
use pm_numerics::{
    Comparison, LINEAR_RESOLUTION, Vec2, Vec3, classify as classify_value, compare_exact, compare_parameters,
};
use pm_oriented_geometry::prelude::*;
use pm_topology::{EdgeRef, FaceRef, VertexRef};

use crate::classify::classify;
use crate::crossings::crossings;
use crate::{Containment, EdgeFaceIntersection, EdgeFacePoint, EdgeFaceSection, FaceAlgorithmsEdgeRef};

/// True if `p`, with the tolerance `tol`, lies at an end vertex of the edge: within the sum of `tol` and the tolerance
/// of that vertex. A ring edge has no ends.
fn at_end(edge: EdgeRef<'_>, p: Vec3, tol: f64) -> bool {
    edge.vertices().any(|v| v.point().coincides(p, tol + v.tolerance()))
}

/// See [`crate::FaceAlgorithmsVertexRef::on_edge`].
pub(crate) fn on_edge(vertex: VertexRef<'_>, edge: EdgeRef<'_>) -> Option<f64> {
    let p = vertex.point();
    let tol = vertex.tolerance();
    let (t, distance) = edge.project(p);
    (classify_value(distance, tol + edge.tolerance()) == Comparison::Within && !at_end(edge, p, tol)).then_some(t)
}

/// See [`crate::FaceAlgorithmsVertexRef::on_face`].
pub(crate) fn on_face(vertex: VertexRef<'_>, face: FaceRef<'_>) -> Option<Vec2> {
    let (uv, distance) = face.surface().project(vertex.point(), face.uv_box());
    let near = classify_value(distance, vertex.tolerance() + LINEAR_RESOLUTION) == Comparison::Within;
    (near && classify(face, uv) == Containment::Inside).then_some(uv)
}

/// See [`crate::FaceAlgorithmsEdgeRef::intersect_edge`].
pub(crate) fn intersect_edge(edge: EdgeRef<'_>, other: EdgeRef<'_>) -> Result<CurveIntersection, IntersectionError> {
    let tol = edge.tolerance() + other.tolerance();
    let mut x = edge
        .curve()
        .intersect_curve(other.curve(), edge.t0(), edge.t1(), other.t0(), other.t1(), tol)?;
    x.points
        .retain(|p| !at_end(edge, p.position, other.tolerance()) && !at_end(other, p.position, edge.tolerance()));
    Ok(x)
}

/// See [`crate::FaceAlgorithmsEdgeRef::intersect_face`].
pub(crate) fn intersect_face(edge: EdgeRef<'_>, face: FaceRef<'_>) -> Result<EdgeFaceIntersection, IntersectionError> {
    let curve = edge.curve();
    let tol = edge.tolerance() + LINEAR_RESOLUTION;
    let x = curve.intersect_surface(face.surface(), edge.t0(), edge.t1(), face.uv_box(), tol)?;
    let points = x
        .points
        .iter()
        .filter(|p| !at_end(edge, p.position, LINEAR_RESOLUTION) && classify(face, p.uv) == Containment::Inside)
        .map(|p| EdgeFacePoint {
            t: p.t,
            uv: p.uv,
            position: p.position,
            contact: p.contact,
        })
        .collect();
    let mut sections = Vec::new();
    for s in &x.sections {
        let places = crossings(face, curve, &s.pcurve, s.t0, s.t1, s.tolerance())?;
        let mut at = s.t0;
        // A stretch between places on the edge: a piece of its own only where it is longer than the parameter
        // resolution, a sliver otherwise; where places overlap, it is empty.
        let interior = |from: f64, to: f64, sections: &mut Vec<EdgeFaceSection>| {
            let long = match compare_parameters(to, from) {
                Comparison::Greater => true,
                Comparison::Within | Comparison::Less => false,
            };
            if long && classify(face, s.pcurve.eval((from + to) / 2.0)) == Containment::Inside {
                sections.push(EdgeFaceSection {
                    t0: from,
                    t1: to,
                    pcurve: s.pcurve.clone(),
                    deviation: s.tolerance(),
                    along: None,
                });
            }
        };
        for place in &places {
            interior(at, place.t0, &mut sections);
            // A span along a lane: a hit in a point has equal ends, a sliver ends within the parameter resolution.
            let along = |span: &crate::LaneSpan| match compare_parameters(span.t1, span.t0) {
                Comparison::Greater => true,
                Comparison::Within | Comparison::Less => false,
            };
            for span in place.lanes.iter().filter(|span| along(span)) {
                sections.push(EdgeFaceSection {
                    t0: span.t0,
                    t1: span.t1,
                    pcurve: s.pcurve.clone(),
                    deviation: s.tolerance(),
                    along: Some(span.lane),
                });
            }
            at = place.t1;
        }
        interior(at, s.t1, &mut sections);
    }
    sections.sort_by(|a, b| {
        compare_exact(
            a.t0,
            b.t0,
            "parameters of sections on one edge, sorted exactly: a tolerance would not be transitive",
        )
    });
    Ok(EdgeFaceIntersection { points, sections })
}
