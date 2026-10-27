//! The intersection of two faces: the pieces of the intersection curves of their surfaces that lie in both faces, and
//! whether two faces lie on each other.
//!
//! The pieces end at the points the caller passes (in the boolean the events of edges against faces), not at crossings
//! with the loops searched here: two faces that share an edge then cut a third face in curves that end at the same
//! point.

use std::cell::Cell;

use pm_geometric_algorithms::prelude::*;
use pm_geometric_algorithms::{DistanceCheck, Hints, IntersectionBranch, IntersectionError, Orientation, SearchRegion};
use pm_geometry::{CurveEval, PCurveEval, SurfaceEval};
use pm_numerics::{Box3, LINEAR_RESOLUTION, Vec2, Vec3};
use pm_oriented_geometry::prelude::*;
use pm_topology::FaceRef;

use crate::classify::classify;
use crate::{Containment, FaceIntersection, FacePiece};

/// The largest tolerance of the edges of the face, at least the linear resolution.
fn tolerance(face: FaceRef<'_>) -> f64 {
    face.lanes()
        .map(|l| l.edge().tolerance())
        .fold(LINEAR_RESOLUTION, f64::max)
}

/// The box of the face in space: the box of its surface over its range in the parameter plane.
fn space_box(face: FaceRef<'_>) -> Box3 {
    face.surface().bounding_box(face.uv_box())
}

/// See [`crate::FaceAlgorithmsFaceRef::intersect`].
pub(crate) fn intersect(
    a: FaceRef<'_>,
    b: FaceRef<'_>,
    through: &[Vec3],
    known: &[IntersectionBranch],
) -> Result<FaceIntersection, IntersectionError> {
    let tol = tolerance(a).max(tolerance(b));
    let space = space_box(a).intersection(&space_box(b));
    if space.is_empty() && known.is_empty() && through.is_empty() {
        return Ok(FaceIntersection::default());
    }
    let space = if space.is_empty() {
        Box3::from_points(through.iter().copied())
    } else {
        space
    };
    let region = SearchRegion {
        uv_a: a.uv_box(),
        uv_b: b.uv_box(),
        space: space.expanded(tol),
    };
    let hints = Hints {
        through: through.to_vec(),
        known: known.to_vec(),
    };
    let x = a.surface().intersect(b.surface(), &region, &hints, tol)?;
    let mut pieces = Vec::new();
    for (i, branch) in x.branches.iter().enumerate() {
        let piece = |known: Option<usize>| FacePiece {
            curve: branch.curve.clone(),
            pcurve_a: branch.pcurve_a.clone(),
            pcurve_b: branch.pcurve_b.clone(),
            t0: branch.t0,
            t1: branch.t1,
            ends: branch.ends,
            contact: branch.contact,
            deviation: branch.deviation,
            known,
        };
        // The intersection lists the known branches first, in their order.
        if i < known.len() {
            pieces.push(piece(Some(i)));
            continue;
        }
        let middle = (branch.t0 + branch.t1) / 2.0;
        let in_a = classify(a, branch.pcurve_a.eval(middle));
        let in_b = classify(b, branch.pcurve_b.eval(middle));
        match (in_a, in_b) {
            (Containment::Inside, Containment::Inside) => pieces.push(piece(None)),
            (Containment::Outside, _) | (_, Containment::Outside) => {}
            (Containment::Boundary(..), _) | (_, Containment::Boundary(..)) => {
                return Err(IntersectionError::NotConverged(branch.curve.eval(middle)));
            }
        }
    }
    Ok(FaceIntersection {
        pieces,
        points: x.points,
    })
}

/// See [`crate::FaceAlgorithmsFaceRef::coincidence`].
pub(crate) fn coincidence(a: FaceRef<'_>, b: FaceRef<'_>) -> Result<Option<Orientation>, IntersectionError> {
    let tol = tolerance(a).max(tolerance(b));
    let (uv_a, uv_b) = (a.uv_box(), b.uv_box());
    let first: Cell<Option<(Vec2, Vec2)>> = Cell::new(None);
    let common = |uv: Vec2| {
        if classify(a, uv) != Containment::Inside {
            return false;
        }
        let (on_b, _) = b.surface().project(a.surface().eval(uv.x, uv.y), uv_b);
        let inside = classify(b, on_b) == Containment::Inside;
        if inside && first.get().is_none() {
            first.set(Some((uv, on_b)));
        }
        inside
    };
    if let DistanceCheck::Exceeds(..) = a.surface().max_distance(b.surface(), uv_a, uv_b, common, tol) {
        return Ok(None);
    }
    let Some((on_a, on_b)) = first.get() else {
        return Ok(None);
    };
    Ok(Some(if a.normal(on_a).dot(b.normal(on_b)) > 0.0 {
        Orientation::Same
    } else {
        Orientation::Opposite
    }))
}
