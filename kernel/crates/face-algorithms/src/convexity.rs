//! The opening of an edge between its two faces: convex, concave or smooth. Decided here and not in the oriented
//! geometry, because it needs a tolerance.

use pm_geometry::PCurveEval;
use pm_numerics::ANGULAR_RESOLUTION;
use pm_oriented_geometry::prelude::*;
use pm_topology::EdgeRef;

use crate::Convexity;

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
    assert!(
        a.face().id() != b.face().id(),
        "the opening of an edge needs two different faces, not a slit"
    );
    let na = a.face().normal(a.pcurve().eval(t));
    let nb = b.face().normal(b.pcurve().eval(t));
    let angle = na.angle(nb);
    if angle <= ANGULAR_RESOLUTION {
        return Convexity::Smooth;
    }
    if a.inward(t).dot(nb) < 0.0 {
        Convexity::Convex(angle)
    } else {
        Convexity::Concave(angle)
    }
}
