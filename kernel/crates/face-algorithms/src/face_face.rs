//! The intersection of two faces: the pieces of the intersection curves of their surfaces that lie in both faces,
//! whether two faces lie on each other, and whether two faces lie on one surface.
//!
//! The pieces end at the points the caller passes (in the boolean the events of edges against faces), not at crossings
//! with the loops searched here: two faces that share an edge then cut a third face in curves that end at the same
//! point.

use std::cell::Cell;

use pm_geometric_algorithms::prelude::*;
use pm_geometric_algorithms::{DistanceCheck, Hints, IntersectionBranch, IntersectionError, Orientation, SearchRegion};
use pm_geometry::{CurveEval, PCurve, PCurveEval, SurfaceEval};
use pm_numerics::{Box2, Box3, LINEAR_RESOLUTION, Vec2, Vec3, same_parameter};
use pm_oriented_geometry::prelude::*;
use pm_topology::FaceRef;

use crate::classify::{classify, classify_in};
use crate::lanes::LaneIndex;
use crate::{Containment, FaceIntersection, FacePiece};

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
pub(crate) fn tolerance(a: FaceRef<'_>, b: FaceRef<'_>) -> f64 {
    a.largest_edge_tolerance().max(b.largest_edge_tolerance()) + LINEAR_RESOLUTION
}

/// See [`crate::FaceAlgorithmsFaceRef::intersect`].
///
/// The range in space of the search is the common part of the boxes of both faces, each grown by the tolerance; if
/// that is empty, the box of the points `through` grown by the tolerance. Decision (the boxes were intersected first
/// and the common part grown after): where the boxes overlap, both give the same range, but two faces that touch
/// within the tolerance have boxes that miss each other by a rounding where the touch lies in a plane of a box: a
/// plane at x = −11.5 and a cylinder whose box ends at x = −11.499999999999996 along the circle they share, whose
/// common part was empty, so that with a known branch and no point the search had no range at all; or the side of a
/// plate whose box ends at y = −3.174999999999999 and the face of a boss lying in the plane y = −3.175 on it, where the
/// box of the points through which the intersection runs cut the line of the two planes to a piece shorter than twice
/// the tolerance, lying on the boundary of both faces. Rejected: growing only the empty case, which still lets the
/// boxes decide by an ulp whether the faces are searched; dropping pieces that short, which hides a contradiction
/// where a piece lies along an edge; and growing the boxes of the faces themselves, which every other search reads as
/// well.
pub(crate) fn intersect(
    a: FaceRef<'_>,
    b: FaceRef<'_>,
    through: &[Vec3],
    known: &[IntersectionBranch],
) -> Result<FaceIntersection, IntersectionError> {
    let tol = tolerance(a, b);
    let space = a.space_box().expanded(tol).intersection(&b.space_box().expanded(tol));
    if space.is_empty() && known.is_empty() && through.is_empty() {
        return Ok(FaceIntersection::default());
    }
    let space = if space.is_empty() {
        Box3::from_points(through.iter().copied()).expanded(tol)
    } else {
        space
    };
    let region = SearchRegion {
        uv_a: a.uv_box(),
        uv_b: b.uv_box(),
        space,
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
/// such point, from the other the same way. The distance of two surfaces lying on each other is the same both ways,
/// and classifying the samples in a face with many loops (a plate with thousands of holes) costs as many lanes each.
///
/// The samples cover the box of the ring on the face they are taken on, not the range of the face: the common region
/// lies inside its boundary, the ring, so no sample outside that box can be a common point. Decision (the samples
/// covered the range of the face before): two discs on one plane overlapping in a lens 4.4 mm wide, on faces 38 and
/// 61 mm across, lay between the samples of either face, so that they were taken as not lying on each other and the
/// lens had no class; over the box of the lens the samples are as dense as over a face of that size. The samples of
/// a large face missed a small one lying on it for the same reason, which measuring from the smaller face as well
/// answered for that case only. Rejected: refining the samples of the range of a face until a common point turns up,
/// which costs the square of the refinement and still needs a bound; and a point inside the common region from the
/// loops of both faces, a second algorithm for the inner point of a face.
pub(crate) fn coincidence(
    a: FaceRef<'_>,
    b: FaceRef<'_>,
    ring: &[IntersectionBranch],
    indices: [Option<&LaneIndex>; 2],
) -> Option<Orientation> {
    assert!(
        !ring.is_empty(),
        "the common region of two faces is bounded by a ring of edges lying on the other face"
    );
    let tol = tolerance(a, b);
    let ring_box = |curve: fn(&IntersectionBranch) -> &PCurve| {
        ring.iter().fold(Box2::empty(), |all, branch| {
            all.union(&curve(branch).bounding_box(branch.t0, branch.t1))
        })
    };
    let (ring_a, ring_b) = (ring_box(|branch| &branch.pcurve_a), ring_box(|branch| &branch.pcurve_b));
    if encloses_nothing(ring_a) || encloses_nothing(ring_b) {
        return None;
    }
    let size = |f: FaceRef<'_>, index: Option<&LaneIndex>| f.surface().bounding_box(uv_box(f, index)).diagonal();
    let (small, large) = if size(b, indices[1]) < size(a, indices[0]) {
        ((b, indices[1], ring_b), (a, indices[0], ring_a))
    } else {
        ((a, indices[0], ring_a), (b, indices[1], ring_b))
    };
    for (from, onto) in [(small, large), (large, small)] {
        match lying_on(from, (onto.0, onto.1), tol) {
            Lying::Apart => return None,
            Lying::On(p, q) => {
                return Some(if from.0.normal(p).dot(onto.0.normal(q)) > 0.0 {
                    Orientation::Same
                } else {
                    Orientation::Opposite
                });
            }
            Lying::NoCommonPoint => {}
        }
    }
    None
}

/// True if the box of a ring on a face is a line of constant parameter, within the parameter resolution: the ring
/// then encloses nothing on that face, nor on the other, where the region inside it would have to lie. A special case
/// of [`coincidence`] (the faces meet only along the ring, e.g. the end of a mantle on a plane): every sample over
/// such a box lies on the ring, on the boundary of one face or the other, so that none is a common point from that
/// face, and none from the other either, where the region has no inside. Without it the samples over the box of the
/// ring on the other face were classified in vain, and the samples over the line once per sample across it.
pub(crate) fn encloses_nothing(ring: Box2) -> bool {
    same_parameter(ring.min.x, ring.max.x) || same_parameter(ring.min.y, ring.max.y)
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
    let space = a.space_box().union(&b.space_box()).expanded(tol);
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

/// The range of `face` in the parameter plane, from its index if it has one, without computing it again.
fn uv_box(face: FaceRef<'_>, index: Option<&LaneIndex>) -> Box2 {
    match index {
        Some(ix) => ix.face_range(),
        None => face.uv_box(),
    }
}

/// How a face lies on another, measured from its samples: farther apart than the tolerance, within it with the first
/// common point found (on both faces), or no sample inside both.
pub(crate) enum Lying {
    Apart,
    On(Vec2, Vec2),
    NoCommonPoint,
}

/// See [`coincidence`]: the largest distance of the surface of `from` from that of `onto` over the samples of
/// `samples` (a box in the parameter plane of `from`) inside `from` whose projection lies inside `onto`; each face
/// with its index, if any.
pub(crate) fn lying_on(
    (from, from_index, samples): (FaceRef<'_>, Option<&LaneIndex>, Box2),
    (onto, onto_index): (FaceRef<'_>, Option<&LaneIndex>),
    tol: f64,
) -> Lying {
    let uv_onto = uv_box(onto, onto_index);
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
        .max_distance(onto.surface(), samples, uv_onto, common, tol)
    {
        return Lying::Apart;
    }
    match first.get() {
        Some((p, q)) => Lying::On(p, q),
        None => Lying::NoCommonPoint,
    }
}
