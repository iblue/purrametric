//! The opening of an edge between its two faces: convex, concave or smooth. Decided here and not in the oriented
//! geometry, because it needs a tolerance.

use pm_geometry::PCurveEval;
use pm_numerics::{ANGULAR_RESOLUTION, Comparison, classify};
use pm_oriented_geometry::prelude::*;
use pm_topology::EdgeRef;

use crate::Convexity;

/// See [`crate::FaceAlgorithmsEdgeRef::joins_smoothly_at`].
pub(crate) fn joins_smoothly_at(edge: EdgeRef<'_>, t: f64) -> bool {
    edge.is_smooth() || (edge.lanes().count() == 2 && !edge.is_slit() && convexity(edge, t) == Convexity::Smooth)
}

/// See [`crate::FaceAlgorithmsEdgeRef::convexity`]. Smoothness along the whole edge is stored, not measured: a smooth
/// edge answers without evaluating geometry.
pub(crate) fn convexity(edge: EdgeRef<'_>, t: f64) -> Convexity {
    if edge.is_smooth() {
        return Convexity::Smooth;
    }
    let mut lanes = edge.lanes();
    let (Some(a), Some(b)) = (lanes.next(), lanes.next()) else {
        panic!(
            "the opening of an edge needs two lanes, got {}",
            edge.data().lane_count()
        );
    };
    // Two lanes in two loops of one face (a side edge on both rims of the side face of a twisted sweep) open like
    // two faces: each lane has its place (u, v) on the face.
    assert!(!edge.is_slit(), "the opening of an edge needs two loops, not a slit");
    let na = a.face().normal(a.pcurve().eval(t));
    let nb = b.face().normal(b.pcurve().eval(t));
    let angle = na.angle(nb);
    // An angle is not negative: within the angular resolution the normals agree.
    if classify(angle, ANGULAR_RESOLUTION) == Comparison::Within {
        return Convexity::Smooth;
    }
    // The normal of b lies in the plane of the normal of a and its inward direction (both are perpendicular to the
    // edge), so the dot product is the sine of the angle between the normals times the length of the inward
    // direction, compared with the angular resolution times that length. That sine is within the resolution where
    // the normals agree or where they are opposite. Where they agree, the edge is smooth, decided just before by the
    // angle against the same resolution, so `Within` cannot meet that case here.
    let inward = a.inward(t);
    match classify(inward.dot(nb), ANGULAR_RESOLUTION * inward.length()) {
        Comparison::Less => Convexity::Convex(angle),
        // The normals are opposite within the angular resolution: the faces fold onto each other, and the edge is the
        // blade of a wedge of material without angle, the limit of the convex wedge as its angle goes to 0, whose
        // opening π is the bound of `Convex`. It is no failure of the classification: a wedge of no thickness is
        // found by the check of the body, not by the convexity of its edge.
        Comparison::Within => Convexity::Convex(angle),
        Comparison::Greater => Convexity::Concave(angle),
    }
}
