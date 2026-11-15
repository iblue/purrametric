//! The intersection of two faces: the pieces of the intersection curves of their surfaces that lie in both faces,
//! whether two faces lie on each other, and whether two faces lie on one surface.
//!
//! The pieces end at the points the caller passes (in the boolean the events of edges against faces), not at crossings
//! with the loops searched here: two faces that share an edge then cut a third face in curves that end at the same
//! point.

use std::cell::Cell;
use std::cmp::Ordering;

use pm_geometric_algorithms::prelude::*;
use pm_geometric_algorithms::{
    BranchEnds, DistanceCheck, Hints, IntersectionBranch, IntersectionError, IntersectionPoint, Orientation, PointKind,
    SearchRegion, SurfaceIntersection,
};
use pm_geometry::{CurveEval, PCurve, PCurveEval, Plane, Surface, SurfaceEval};
use pm_numerics::{
    Box2, Box3, Comparison, LINEAR_RESOLUTION, Vec2, classify as classify_value, compare_exact, compare_parameters,
    larger_tolerance, same_parameter,
};
use pm_oriented_geometry::prelude::*;
use pm_topology::{FaceRef, Facing};
use pm_trace::{Counter, Trace};

use crate::classify::{classify, classify_in, first_crossing};
use crate::lanes::LaneIndex;
use crate::{Containment, FaceAlgorithmsFaceRef, FaceExtent, FaceIntersection, FacePiece};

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
    pair_tolerance(a.largest_edge_tolerance(), b.largest_edge_tolerance())
}

/// The tolerance of [`tolerance`] from the largest tolerances of the edges of both faces.
fn pair_tolerance(a: f64, b: f64) -> f64 {
    larger_tolerance(a, b) + LINEAR_RESOLUTION
}

/// See [`crate::FaceAlgorithmsFaceRef::search_region`], with the tolerance `tol` of the pair ([`tolerance`]).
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
pub(crate) fn search_region(a: FaceRef<'_>, b: FaceRef<'_>, hints: &Hints, tol: f64) -> Option<SearchRegion> {
    search_region_over([a, b], [None, None], hints, tol)
}

/// [`search_region`] where a face of `faces` may be asked over a range of its own (`ranges`, see
/// [`crate::FaceAlgorithmsFaceRef::intersect_over`]): in its parameter plane that range, in space the box of its surface
/// over it.
fn search_region_over(
    [a, b]: [FaceRef<'_>; 2],
    ranges: [Option<Box2>; 2],
    hints: &Hints,
    tol: f64,
) -> Option<SearchRegion> {
    let space_of = |face: FaceRef<'_>, range: Option<Box2>| match range {
        Some(uv) => face.surface().bounding_box(uv),
        None => face.space_box(),
    };
    let space = space_of(a, ranges[0])
        .expanded(tol)
        .intersection(&space_of(b, ranges[1]).expanded(tol));
    if space.is_empty() && hints.known.is_empty() && hints.through.is_empty() {
        return None;
    }
    let space = if space.is_empty() {
        Box3::from_points(hints.through.iter().copied()).expanded(tol)
    } else {
        space
    };
    Some(SearchRegion {
        uv_a: ranges[0].unwrap_or_else(|| a.uv_box()),
        uv_b: ranges[1].unwrap_or_else(|| b.uv_box()),
        space,
    })
}

/// See [`crate::FaceAlgorithmsFaceRef::intersect`]: the intersection of the surfaces over the region of
/// [`search_region`], its pieces kept by the faces.
pub(crate) fn intersect(a: FaceRef<'_>, b: FaceRef<'_>, hints: &Hints) -> Result<FaceIntersection, IntersectionError> {
    intersect_over([a, b], [None, None], hints)
}

/// See [`crate::FaceAlgorithmsFaceRef::intersect_over`]; [`intersect`] is the case without ranges of their own.
pub(crate) fn intersect_over(
    [a, b]: [FaceRef<'_>; 2],
    ranges: [Option<Box2>; 2],
    hints: &Hints,
) -> Result<FaceIntersection, IntersectionError> {
    Trace::count(Counter::FaceIntersections, 1);
    let known = &hints.known;
    let tol = tolerance(a, b);
    let Some(region) = search_region_over([a, b], ranges, hints, tol) else {
        return Ok(FaceIntersection::default());
    };
    let x = a.surface().intersect(b.surface(), &region, hints, tol)?;
    let mut pieces = Vec::new();
    // Per branch of the intersection of the surfaces, whether it is a piece of the faces.
    let mut kept = vec![false; x.branches.len()];
    for (i, branch) in x.branches.iter().enumerate() {
        let piece = |known: Option<usize>, beyond: [bool; 2]| FacePiece {
            curve: branch.curve.clone(),
            pcurve_a: branch.pcurve_a.clone(),
            pcurve_b: branch.pcurve_b.clone(),
            t0: branch.t0,
            t1: branch.t1,
            ends: branch.ends,
            contact: branch.contact,
            deviation: branch.deviation,
            known,
            beyond,
        };
        // The intersection lists the known branches first, in their order.
        if i < known.len() {
            pieces.push(piece(Some(i), [false; 2]));
            kept[i] = true;
            continue;
        }
        match piece_class(a, b, branch, [ranges[0].is_some(), ranges[1].is_some()]) {
            Some(Some(beyond)) => {
                pieces.push(piece(None, beyond));
                kept[i] = true;
            }
            Some(None) => {}
            None if ends_at_hint(branch, &x.points) => {}
            None => {
                let middle = (branch.t0 + branch.t1) / 2.0;
                return Err(IntersectionError::NotConverged(branch.curve.eval(middle)));
            }
        }
    }
    // A face asked over a range of its own decides nothing beside itself: a region there is a region of the search.
    let faces = [ranges[0].is_none().then_some(a), ranges[1].is_none().then_some(b)];
    settle_uncertain(&x, faces, tol, |i| kept[i])?;
    Ok(FaceIntersection {
        uncertain: x.uncertain,
        ..in_both((a, b), pieces, x.points, tol)
    })
}

/// The rule for the undecided regions ([`pm_geometric_algorithms::UncertainRegion`]) of the intersection `x` of the
/// surfaces of two faces, or of the surface of a face with another surface (`faces` with the face of each side that
/// has one, a and b of `x`), over a search region that reaches beyond the faces: the search region of two faces is the
/// box of each face in its parameter plane, not the face, and an operation that grows a face searches farther still.
/// A region falls away where its rectangle on the surface of one of the faces lies beside that face
/// ([`crate::FaceAlgorithmsFaceRef::lies_beside`], grown by the reach of `tol`) and no branch the caller uses (`used`,
/// by its index in `x`) ends at it: what the region leaves undecided lies outside the face, and the branches that end at
/// it end outside the face, where the caller cuts them as any other branch. Otherwise the intersection fails as before
/// the regions existed. Without a face (two surfaces that bound no face, e.g. two pieces of blends) every region fails.
/// The one place of this rule: the intersection of two faces ([`crate::FaceAlgorithmsFaceRef::intersect`]) and every
/// operation that intersects the surfaces of faces directly apply it.
///
/// Decision: one rule for every caller, the intersection of two faces and the operations that intersect a face's
/// surface with another directly. Rejected: dropping a failure of the intersection beside the face at the caller (one
/// place each, each with its own idea of beside), and passing the regions on to the topology, which has no answer for
/// them.
///
/// # Errors
/// [`IntersectionError::NotConverged`] at the middle of the space of the first region (in their order) that lies
/// beside none of the faces or at which a used branch ends.
///
/// # Cost
/// Per region and face [`crate::FaceAlgorithmsFaceRef::lies_beside`], per region a pass over the branches.
pub fn settle_uncertain(
    x: &SurfaceIntersection,
    faces: [Option<FaceRef<'_>>; 2],
    tol: f64,
    used: impl Fn(usize) -> bool,
) -> Result<(), IntersectionError> {
    for (k, region) in x.uncertain.iter().enumerate() {
        let beside = |face: Option<FaceRef<'_>>, uv: Box2| face.is_some_and(|f| f.lies_beside(uv, tol));
        if !(beside(faces[0], region.uv_a) || beside(faces[1], region.uv_b)) || x.ending_at(k).any(&used) {
            return Err(IntersectionError::NotConverged(region.space.center()));
        }
    }
    Ok(())
}

/// True if the piece `branch` ends at a point of the hints among `points`, the points of the intersection its ends
/// index: an event of the caller, where an edge of one face meets the other face.
///
/// Decision: a piece along the boundary of a face ([`piece_class`] empty) that ends at a point of the hints is no piece
/// of the faces; it lies in the zone of the touch the edges found there. Along the boundary of a face the edges answer
/// (the face algorithms deliver only what lies in the interior of both faces), and an edge lies on the other face
/// over its whole range, which makes it a known branch, or touches it where it comes closest, an event and a point
/// of the hints; a piece that is neither runs along the edge within the tolerance next to that event. The case: a
/// round whose contact curve on its support ends at a vertex V, and a face of another body through V whose edge runs
/// along the contact curve there, which leaves it with the second order (a cut whose sketch takes V as a corner):
/// the surfaces meet in a curve within the tolerance of both boundaries for a few hundredths of a millimetre from V,
/// while each edge touches the other face at V only. Rejected: taking every piece along a boundary as outside,
/// which also drops a piece of a curve along an edge the edges did not find at all (two answers that contradict each
/// other, a failure); and measuring the piece against the zone of the touch at V, which needs the curvatures of the
/// edge and of the other face there, a second answer to the question the edges answered already.
fn ends_at_hint(branch: &IntersectionBranch, points: &[IntersectionPoint]) -> bool {
    match branch.ends {
        BranchEnds::Open(s, e) => points[s].hint.is_some() || points[e].hint.is_some(),
        BranchEnds::Closed => false,
    }
}

/// The intersection of the faces `a` and `b` from the pieces `pieces` that lie in both and the points `points` of the
/// intersection of their surfaces (with `tol`, see [`tolerance`]): of the points those at an end of a piece, those of
/// the hints, and the points `Touching` that lie in both faces, in their order; the ends of the pieces renumbered. A
/// point lies in a face where it lies within the tolerance of the surface at its parameters there, which the
/// intersection projected into the range of the face, and those parameters lie inside the face or on its boundary.
///
/// Decision: the points are kept by the faces as the pieces are. A point of the surfaces outside a face is no point of
/// the faces: two cylinders of equal radius whose axes cross gave the crossing of their ellipses below both faces as
/// well, and a boolean takes a point `Touching` without a hint for a touch of its two faces. The ends of the pieces
/// lie in both faces with the pieces, and the points of the hints are the events of the caller, which it finds by
/// their index. A point `Junction` or `Boundary` is an end of branches: where it lies inside both faces, so do the
/// branches beside it, and pieces of them end there; one that ends no piece lies outside a face or on its boundary,
/// where the questions of the edges find what the faces have there. Only a point `Touching` ends no branch and is
/// classified. The distance first, because the parameters of a point beyond the range of a face are those of the
/// nearest point of the range, on its boundary. Rejected: classifying every point that ends no piece, which classified
/// the crossings of equal cylinders outside the faces of a boolean of three at 21 % more evaluations of curves; and
/// keeping the points and leaving the test to each caller, which the boolean and the blend would repeat.
///
/// # Cost
/// Per point `Touching` that is no point of the hints, an evaluation and a classification in each face; one allocation
/// per list.
fn in_both(
    (a, b): (FaceRef<'_>, FaceRef<'_>),
    mut pieces: Vec<FacePiece>,
    points: Vec<IntersectionPoint>,
    tol: f64,
) -> FaceIntersection {
    let mut ended = vec![false; points.len()];
    for piece in &pieces {
        if let BranchEnds::Open(s, e) = piece.ends {
            ended[s] = true;
            ended[e] = true;
        }
    }
    let mut index = vec![None; points.len()];
    let mut kept = Vec::with_capacity(points.len());
    for (i, p) in points.into_iter().enumerate() {
        let on = |face: FaceRef<'_>, uv: Vec2| {
            face.surface().eval(uv.x, uv.y).coincides(p.position, tol) && classify(face, uv) != Containment::Outside
        };
        let in_faces = || match p.kind {
            PointKind::Touching => on(a, p.uv_a) && on(b, p.uv_b),
            PointKind::Junction | PointKind::Boundary(_) | PointKind::Uncertain(_) => false,
        };
        if ended[i] || p.hint.is_some() || in_faces() {
            index[i] = Some(kept.len());
            kept.push(p);
        }
    }
    for piece in &mut pieces {
        if let BranchEnds::Open(s, e) = piece.ends {
            let kept_at = |k: usize| index[k].expect("the end of a piece is kept");
            piece.ends = BranchEnds::Open(kept_at(s), kept_at(e));
        }
    }
    FaceIntersection {
        pieces,
        points: kept,
        uncertain: Vec::new(),
    }
}

/// The fractions of the range of a piece at which [`piece_class`] tries it, in order: the middle, then the quarters,
/// then the eighths. Five points tell a piece that grazes a boundary within the tolerance from one along it: at a
/// touch of second order a piece leaves the band of the tolerance a factor √2 beyond where it enters it, between
/// two of these points. Depends on nothing else.
const PIECE_PROBES: [f64; 5] = [0.5, 0.25, 0.75, 0.125, 0.875];

/// Whether the piece `branch` of the intersection of the surfaces of `a` and `b` lies in both faces: at the first of
/// [`PIECE_PROBES`] that lies on the boundary of neither face (or outside one), kept if inside both, with per face
/// whether it lies beyond it; dropped (`Some(None)`) if outside one. A face that is `continued` keeps a piece outside
/// it too, beyond it. Empty if every probe lies on the boundary of a face: the piece runs along it.
///
/// Decision: the other probes too, not the middle alone. A piece ends at the points of the hints, so it lies
/// inside, outside or along the boundary of a face, but it may graze the boundary within the tolerance where it
/// touches an edge: a horn torus revolved about an edge of a rounded profile meets the plane of the profile in a
/// second circle, which touches the arc of the round at the end of the edge and lies within 10⁻⁵ of it for 0.02 mm;
/// cut off by the search region 0.03 mm on, its middle lay on the boundary, and the boolean failed. Rejected: taking
/// a middle on the boundary as outside, which drops a piece of a curve along an edge the edges did not find on the
/// other face (two answers that contradict each other, a failure).
///
/// # Cost
/// Per probe tried a classification in each face; one for a piece clearly inside or outside.
fn piece_class(
    a: FaceRef<'_>,
    b: FaceRef<'_>,
    branch: &IntersectionBranch,
    continued: [bool; 2],
) -> Option<Option<[bool; 2]>> {
    PIECE_PROBES.iter().find_map(|&f| {
        let t = branch.t0 + (branch.t1 - branch.t0) * f;
        let classes = [
            classify(a, branch.pcurve_a.eval(t)),
            classify(b, branch.pcurve_b.eval(t)),
        ];
        let outside = classes.map(|c| c == Containment::Outside);
        // Outside a face that is not continued drops the piece, whatever the other probe says.
        if (outside[0] && !continued[0]) || (outside[1] && !continued[1]) {
            return Some(None);
        }
        if classes.iter().any(|c| matches!(c, Containment::Boundary(..))) {
            return None;
        }
        Some(Some(outside))
    })
}

/// See [`crate::FaceAlgorithmsFaceRef::coincidence`]. Measured from the smaller face (by the diagonal of the box of its
/// surface over its range) over the points inside it whose projection lies inside the other; if its samples find no
/// such point, from the other the same way. The distance of two surfaces lying on each other is the same both ways,
/// and classifying the samples in a face with many loops (a plate with thousands of holes) costs as many lanes each.
/// If the samples of neither face find a common point, the points next to the ring decide ([`beside_ring`]), first
/// on the smaller face, then on the other.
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
///
/// Decision (the samples alone were the rule before): a common region thinner than the spacing of the samples across
/// the box of its ring (a ring of 0.08 mm under a disc of 66 mm, the strips 5 mm wide where a rectangular tube 50 mm
/// across meets a block on its rim) has no sample in it, however the box is chosen, and its pieces had no class. Its
/// boundary is the ring, so the points next to the ring find it at any width; they come after the samples, which
/// cost a classification each, while a point next to the ring costs the crossings of a line with every branch.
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
    let ring_box = |curve: RingCurve| {
        ring.iter().fold(Box2::empty(), |all, branch| {
            all.union(&curve(branch).bounding_box(branch.t0, branch.t1))
        })
    };
    let (on_a, on_b): (RingCurve, RingCurve) = (|branch| &branch.pcurve_a, |branch| &branch.pcurve_b);
    let (ring_a, ring_b) = (
        region_box(a, indices[0], ring_box(on_a), tol),
        region_box(b, indices[1], ring_box(on_b), tol),
    );
    if encloses_nothing(ring_a) || encloses_nothing(ring_b) {
        return None;
    }
    let size = |f: FaceRef<'_>, index: Option<&LaneIndex>| f.surface().bounding_box(uv_box(f, index)).diagonal();
    let smaller_b = compare_exact(
        size(b, indices[1]),
        size(a, indices[0]),
        "diagonals of boxes, the smaller of which is tried first; both are tried, so a tie changes nothing",
    ) == Ordering::Less;
    let (small, large) = if smaller_b {
        ((b, indices[1], ring_b, on_b), (a, indices[0], ring_a, on_a))
    } else {
        ((a, indices[0], ring_a, on_a), (b, indices[1], ring_b, on_b))
    };
    let orientation = |from: FaceRef<'_>, onto: FaceRef<'_>, p: Vec2, q: Vec2| match compare_exact(
        from.normal(p).dot(onto.normal(q)),
        0.0,
        "the dot product of the normals of faces lying on each other, which are parallel: ±1, far from zero",
    ) {
        Ordering::Greater => Orientation::Same,
        Ordering::Less | Ordering::Equal => Orientation::Opposite,
    };
    for (from, onto) in [(small, large), (large, small)] {
        match lying_on((from.0, from.1, from.2), (onto.0, onto.1), tol) {
            Lying::Apart => return None,
            Lying::On(p, q) => return Some(orientation(from.0, onto.0, p, q)),
            Lying::NoCommonPoint => {}
        }
    }
    for (from, onto) in [(small, large), (large, small)] {
        let points = beside_ring(from.0, ring, from.3, from.2.diagonal());
        match lying_on_at((from.0, from.1, &points), (onto.0, onto.1), tol) {
            Lying::Apart => return None,
            Lying::On(p, q) => return Some(orientation(from.0, onto.0, p, q)),
            Lying::NoCommonPoint => {}
        }
    }
    None
}

/// The curve of a branch of a ring on one of the two faces (`pcurve_a` or `pcurve_b`).
type RingCurve = fn(&IntersectionBranch) -> &PCurve;

/// The box in the parameter plane of `face` that holds the common region of two faces whose ring has the box `ring`
/// there: the box of the ring, and where the ring goes around a whole period of the surface, also across the ring to
/// every side of the range of the face that is a pole.
///
/// A ring that goes around a period bounds no region on its own in the parameter plane but separates the surface: on
/// a sphere or a cone the region on either side reaches a pole, which is a side of the face without an edge. Two
/// hemispheres of one sphere that meet the equator share only the ring edge there, whose box is the line of the
/// equator; the region they have in common is the cap up to the pole. Without the cap the ring enclosed nothing, the
/// faces did not lie on each other, and their pieces had no class. A ring around a cylinder or a torus, which have
/// no pole, keeps its box: the face beyond it is bounded by further edges, which belong to the ring if the faces lie
/// on each other there.
///
/// # Parameters
/// - `face`: the face whose parameter plane the boxes are in.
/// - `index`: the index over the lanes of `face`, for its range without computing it again; empty, then from the
///   face.
/// - `ring`: the box of the curves of the branches of the ring on `face`.
/// - `tol`: the distance within which a side of the range of the face is a pole (its parameter line contracts to a
///   point), in model units.
///
/// # Returns
/// `ring`, grown in the direction across a period it spans to the sides of the range of `face` that are poles.
///
/// # Cost
/// O(1) for a ring that spans no period; otherwise the range of the face (from `index` without cost) and two
/// evaluations of the surface per side.
fn region_box(face: FaceRef<'_>, index: Option<&LaneIndex>, ring: Box2, tol: f64) -> Box2 {
    let surface = face.surface();
    let (pu, pv) = surface.periods();
    let spans = |width: f64, period: Option<f64>| {
        period.is_some_and(|p| match compare_parameters(width, p) {
            Comparison::Within | Comparison::Greater => true,
            Comparison::Less => false,
        })
    };
    let (around_u, around_v) = (spans(ring.max.x - ring.min.x, pu), spans(ring.max.y - ring.min.y, pv));
    if !around_u && !around_v {
        return ring;
    }
    let range = uv_box(face, index);
    let mut region = ring;
    if around_u {
        for v in [range.min.y, range.max.y] {
            if surface.is_pole(Vec2::new(ring.min.x, v), tol) {
                region = region.union(&Box2::new(Vec2::new(ring.min.x, v), Vec2::new(ring.max.x, v)));
            }
        }
    }
    if around_v {
        for u in [range.min.x, range.max.x] {
            if surface.is_pole(Vec2::new(u, ring.min.y), tol) {
                region = region.union(&Box2::new(Vec2::new(u, ring.min.y), Vec2::new(u, ring.max.y)));
            }
        }
    }
    region
}

/// Points next to the ring of two faces in the parameter plane of `face`, whose curves of the branches are `curve`:
/// from the middle of every branch, to either side along the normal of its curve in the parameter plane, the middle
/// of the way to the next crossing with a branch within `reach` (the diagonal of the box of the ring there, which
/// every crossing lies in). Ascending by branch, the left side first; a branch without a tangent at its middle, a
/// way without a crossing and a way along a branch give none.
///
/// The common region lies inside the ring, its boundary: a way from the ring into it runs inside it up to the next
/// crossing with the ring, so its middle lies inside, as far from the boundary as the region allows along that way,
/// however thin the region is; a way out of it does not, and the caller tests every point. No distance from the ring
/// as a constant.
///
/// # Cost
/// Per branch two lines against every branch whose box meets them (see [`first_crossing`]).
fn beside_ring(face: FaceRef<'_>, ring: &[IntersectionBranch], curve: RingCurve, reach: f64) -> Vec<Vec2> {
    let mut points = Vec::with_capacity(2 * ring.len());
    for branch in ring {
        let middle = (branch.t0 + branch.t1) / 2.0;
        let start = curve(branch).eval(middle);
        let Some(tangent) = curve(branch).derivative(middle).normalized() else {
            continue;
        };
        for side in [tangent.perpendicular(), -tangent.perpendicular()] {
            let curves = ring.iter().map(|b| (curve(b), b.t0, b.t1));
            if let Some(next) = first_crossing(face.surface(), start, side, reach, curves) {
                points.push(start + side * (next / 2.0));
            }
        }
    }
    points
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
/// and the angles are taken whole. The ranges are built only when the closed form asks for them (a common axis), see
/// [`pm_geometric_algorithms::GeometricAlgorithmsSurface::lies_on`]: the domain of a blend surface costs fits.
pub(crate) fn shares_surface(a: FaceRef<'_>, b: FaceRef<'_>) -> Result<bool, IntersectionError> {
    if a.surface() == b.surface() {
        return Ok(a.facing() == b.facing());
    }
    shares_surface_with(a, b, [&a.extent(), &b.extent()])
}

/// See [`crate::FaceAlgorithmsFaceRef::shares_surface_with`]; the tolerance is that of [`tolerance`], from the
/// extents.
pub(crate) fn shares_surface_with(
    a: FaceRef<'_>,
    b: FaceRef<'_>,
    [ea, eb]: [&FaceExtent; 2],
) -> Result<bool, IntersectionError> {
    let same_facing = a.facing() == b.facing();
    if a.surface() == b.surface() {
        return Ok(same_facing);
    }
    let tol = pair_tolerance(ea.tolerance, eb.tolerance);
    let space = ea.space.union(&eb.space).expanded(tol);
    let range = |f: FaceRef<'_>, uv: Box2| f.surface().principal_region(uv.expanded(space.diagonal()));
    let ranges = || [range(a, ea.uv), range(b, eb.uv)];
    Ok(a.surface()
        .lies_on(b.surface(), space, ranges, tol)?
        .is_some_and(|orientation| (orientation == Orientation::Same) == same_facing))
}

/// See [`crate::FaceAlgorithmsFaceRef::lies_in_plane`]. The search region is the box of the face grown by the
/// tolerance, the extent over which the rule for directions decides whether the planes are parallel; the plane counts
/// with the linear resolution, as a face does in [`tolerance`].
pub(crate) fn lies_in_plane(face: FaceRef<'_>, plane: &Plane) -> Option<Orientation> {
    // Only a plane lies in a plane; every other surface is answered without measuring.
    let Surface::Plane(_) = face.surface() else {
        return None;
    };
    let extent = face.extent();
    let tol = pair_tolerance(extent.tolerance, LINEAR_RESOLUTION);
    let space = extent.space.expanded(tol);
    let other = Surface::Plane(*plane);
    let local = Box2::from_points(space.corners().map(|p| plane.frame().local(p).xy()));
    let ranges = || {
        [
            face.surface().principal_region(extent.uv),
            other.principal_region(local),
        ]
    };
    // Two planes are decided in closed form, which does not fail.
    let lying = face
        .surface()
        .lies_on(&other, space, ranges, tol)
        .expect("two planes lie on each other or not in closed form")?;
    Some(match (lying, face.facing()) {
        (Orientation::Same, Facing::Outward) | (Orientation::Opposite, Facing::Inward) => Orientation::Same,
        (Orientation::Opposite, Facing::Outward) | (Orientation::Same, Facing::Inward) => Orientation::Opposite,
    })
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
        let on = common_point((from, from_index), (onto, onto_index), uv);
        if let Some(on) = on
            && first.get().is_none()
        {
            first.set(Some((uv, on)));
        }
        on.is_some()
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

/// As [`lying_on`] over the points `points` in the parameter plane of `from` instead of samples over a box: the
/// largest distance of the surface of `from` at those inside `from` whose projection lies inside `onto`, by
/// projection.
///
/// # Cost
/// Per point a classification in `from`, and for one inside a projection and a classification in `onto`.
pub(crate) fn lying_on_at(
    (from, from_index, points): (FaceRef<'_>, Option<&LaneIndex>, &[Vec2]),
    (onto, onto_index): (FaceRef<'_>, Option<&LaneIndex>),
    tol: f64,
) -> Lying {
    let uv_onto = uv_box(onto, onto_index);
    let mut first = None;
    for &uv in points {
        let Some(on) = common_point((from, from_index), (onto, onto_index), uv) else {
            continue;
        };
        let (_, distance) = onto.surface().project(from.surface().eval(uv.x, uv.y), uv_onto);
        match classify_value(distance, tol) {
            Comparison::Greater => return Lying::Apart,
            // Within the tolerance of the other face; a distance is not negative.
            Comparison::Less | Comparison::Within => {}
        }
        first.get_or_insert((uv, on));
    }
    match first {
        Some((p, q)) => Lying::On(p, q),
        None => Lying::NoCommonPoint,
    }
}

/// The projection onto `onto` of the point `uv` of `from`, if `uv` lies inside `from` and its projection inside
/// `onto`: a point of the region the two faces have in common in the parameter plane of each; each face with its
/// index, if any.
fn common_point(
    (from, from_index): (FaceRef<'_>, Option<&LaneIndex>),
    (onto, onto_index): (FaceRef<'_>, Option<&LaneIndex>),
    uv: Vec2,
) -> Option<Vec2> {
    if classify_in(from, uv, from_index) != Containment::Inside {
        return None;
    }
    let (on, _) = onto
        .surface()
        .project(from.surface().eval(uv.x, uv.y), uv_box(onto, onto_index));
    (classify_in(onto, on, onto_index) == Containment::Inside).then_some(on)
}
