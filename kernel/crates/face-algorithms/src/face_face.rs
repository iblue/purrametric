//! The intersection of two faces: the pieces of the intersection curves of their surfaces that lie in both faces,
//! whether two faces lie on each other, and whether two faces lie on one surface.
//!
//! The pieces end at the points the caller passes (in the boolean the events of edges against faces), not at crossings
//! with the loops searched here: two faces that share an edge then cut a third face in curves that end at the same
//! point.

use std::cell::Cell;

use pm_geometric_algorithms::prelude::*;
use pm_geometric_algorithms::{DistanceCheck, Hints, IntersectionBranch, IntersectionError, Orientation, SearchRegion};
use pm_geometry::{CurveEval, PCurveEval, SurfaceEval};
use pm_numerics::{Box2, Box3, LINEAR_RESOLUTION, Vec2, Vec3};
use pm_oriented_geometry::prelude::*;
use pm_topology::FaceRef;

use crate::classify::{classify, classify_in};
use crate::lanes::LaneIndex;
use crate::{Containment, FaceIntersection, FacePiece};

/// The largest tolerance of the edges of the face, at least the linear resolution.
fn edge_tolerance(face: FaceRef<'_>) -> f64 {
    face.lanes()
        .map(|l| l.edge().tolerance())
        .fold(LINEAR_RESOLUTION, f64::max)
}

/// The tolerance with which two faces are intersected and measured lying on each other: the largest tolerance of the
/// edges of both plus the linear resolution, the sum with which an edge of either is cut against the other face (a
/// face counts with the linear resolution).
///
/// Decision (the largest tolerance of the edges alone was the rule before): the closed forms decide by depth, a
/// surface that cuts another less deeply than the tolerance touches it along one curve, deeper it crosses it in two.
/// The edges of a face answer the same question at its boundary first, and only equal tolerances give equal answers
/// there: a plane cutting a cylinder 1.00001 resolutions deep crossed it in two lines while the circle of an end of
/// the cylinder touched the plane once, and the lines ended on the boundary of the end where no event was. Rejected:
/// cutting edges against faces with the largest tolerance only, against the rule of the sum of the tolerances; and
/// keeping both while joining the ends of pieces to near events, which moves the decision to a second place.
fn tolerance(a: FaceRef<'_>, b: FaceRef<'_>) -> f64 {
    edge_tolerance(a).max(edge_tolerance(b)) + LINEAR_RESOLUTION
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
    let tol = tolerance(a, b);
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

/// See [`crate::FaceAlgorithmsFaceRef::coincidence`]. Measured from the smaller face (by the diagonal of the box of its
/// surface over its range) over the points inside it whose projection lies inside the other; if its samples find no
/// such point, from the other the same way. The distance of two surfaces lying on each other is the same both ways, and the samples of the
/// smaller face land in the larger: those of a large face miss a small one lying on it, and classifying them in a
/// face with many loops (a plate with thousands of holes) costs as many lanes each.
pub(crate) fn coincidence(
    a: FaceRef<'_>,
    b: FaceRef<'_>,
    indices: [Option<&LaneIndex>; 2],
) -> Result<Option<Orientation>, IntersectionError> {
    let tol = tolerance(a, b);
    let size = |f: FaceRef<'_>, index: Option<&LaneIndex>| f.surface().bounding_box(uv_box(f, index)).diagonal();
    let (small, large) = if size(b, indices[1]) < size(a, indices[0]) {
        ((b, indices[1]), (a, indices[0]))
    } else {
        ((a, indices[0]), (b, indices[1]))
    };
    for (from, onto) in [(small, large), (large, small)] {
        match lying_on(from, onto, tol) {
            Lying::Apart => return Ok(None),
            Lying::On(p, q) => {
                return Ok(Some(if from.0.normal(p).dot(onto.0.normal(q)) > 0.0 {
                    Orientation::Same
                } else {
                    Orientation::Opposite
                }));
            }
            Lying::NoCommonPoint => {}
        }
    }
    Ok(None)
}

/// See [`crate::FaceAlgorithmsFaceRef::shares_surface`]. The search region spans both faces: the box of both in
/// space, which is the extent over which the rule for directions decides whether the surfaces are parallel, and per
/// surface the range of its face grown by the diagonal of that box, one period in a periodic direction and cut to its
/// domain. Grown, because the faces lie side by side: within their own ranges the profiles of two coaxial cylinders
/// would only touch where the faces meet. The diagonal suffices, because the parameters of the surfaces that decide
/// in closed form are lengths where they are not angles (the plane, the height of a cylinder, the slant of a cone),
/// and the angles are taken whole.
pub(crate) fn shares_surface(a: FaceRef<'_>, b: FaceRef<'_>) -> Result<bool, IntersectionError> {
    let same_facing = a.facing() == b.facing();
    if a.surface() == b.surface() {
        return Ok(same_facing);
    }
    let tol = tolerance(a, b);
    let space = space_box(a).union(&space_box(b)).expanded(tol);
    let range = |f: FaceRef<'_>| f.surface().principal_region(f.uv_box().expanded(space.diagonal()));
    let region = SearchRegion {
        uv_a: range(a),
        uv_b: range(b),
        space,
    };
    Ok(a.surface()
        .lies_on(b.surface(), &region, tol)?
        .is_some_and(|orientation| (orientation == Orientation::Same) == same_facing))
}

/// The range of `face` in the parameter plane, from its index if it has one (the same union of the boxes of its lanes,
/// without computing them again).
fn uv_box(face: FaceRef<'_>, index: Option<&LaneIndex>) -> Box2 {
    match index {
        Some(ix) if face.loops().next().is_some() => ix.range(),
        _ => face.uv_box(),
    }
}

/// How a face lies on another, measured from its samples: farther apart than the tolerance, within it with the first
/// common point found (on both faces), or no sample inside both.
enum Lying {
    Apart,
    On(Vec2, Vec2),
    NoCommonPoint,
}

/// See [`coincidence`]: the largest distance of the surface of `from` from that of `onto` over the samples inside
/// `from` whose projection lies inside `onto`; each face with its index, if any.
fn lying_on(
    (from, from_index): (FaceRef<'_>, Option<&LaneIndex>),
    (onto, onto_index): (FaceRef<'_>, Option<&LaneIndex>),
    tol: f64,
) -> Lying {
    let (uv_from, uv_onto) = (uv_box(from, from_index), uv_box(onto, onto_index));
    let first: Cell<Option<(Vec2, Vec2)>> = Cell::new(None);
    let common = |uv: Vec2| {
        if classify_in(from, uv, from_index) != Containment::Inside {
            return false;
        }
        let (on, _) = onto.surface().project(from.surface().eval(uv.x, uv.y), uv_onto);
        let inside = classify_in(onto, on, onto_index) == Containment::Inside;
        if inside && first.get().is_none() {
            first.set(Some((uv, on)));
        }
        inside
    };
    if let DistanceCheck::Exceeds(..) = from
        .surface()
        .max_distance(onto.surface(), uv_from, uv_onto, common, tol)
    {
        return Lying::Apart;
    }
    match first.get() {
        Some((p, q)) => Lying::On(p, q),
        None => Lying::NoCommonPoint,
    }
}
