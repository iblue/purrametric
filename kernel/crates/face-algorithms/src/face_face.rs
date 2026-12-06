//! The intersection of two faces: the pieces of the intersection curves of their surfaces that lie in both faces,
//! whether two faces lie on each other, and whether two faces lie on one surface.
//!
//! The pieces end at the points the caller passes (in the boolean the events of edges against faces), not at
//! crossings with the loops searched here: two faces that share an edge then cut a third face in curves that end at
//! the same point.

use std::cmp::Ordering;

use pm_geometric_algorithms::prelude::*;
use pm_geometric_algorithms::{
    BranchEnds, Hints, IntersectionBranch, IntersectionError, IntersectionPoint, Lying, Orientation, PointKind,
    SearchRegion, SurfaceIntersection, Verify,
};
use pm_geometry::{Coincidence, CurveEval, PCurve, PCurveEval, Plane, Surface, SurfaceEval};
use pm_numerics::{
    Box2, Box3, Comparison, LINEAR_RESOLUTION, Vec2, classify as classify_value, compare_exact, compare_parameters,
    larger_exact, larger_tolerance,
};
use pm_oriented_geometry::prelude::*;
use pm_topology::{FaceRef, Facing};
use pm_trace::{Counter, Module, Span, Trace};

use crate::FaceAlgorithmsWorld;
use crate::classify::{Way, classify, classify_in, first_crossing};
use crate::lanes::LaneIndex;
use crate::{Containment, FaceAlgorithmsFaceRef, FaceExtent, FaceIntersection, FacePiece};

/// The tolerance with which two faces are intersected and measured lying on each other: the largest tolerance of the
/// edges of both plus the linear resolution, the sum with which an edge of either is cut against the other face (a
/// face counts with the linear resolution).
pub(crate) fn tolerance(a: FaceRef<'_>, b: FaceRef<'_>) -> f64 {
    pair_tolerance(a.largest_edge_tolerance(), b.largest_edge_tolerance())
}

/// The tolerance of [`tolerance`] from the largest tolerances of the edges of both faces
/// ([`pm_topology::FaceRef::largest_edge_tolerance`]), for a caller that asks it of many pairs and takes the largest
/// tolerance of each face once.
///
/// # Preconditions
/// `a` and `b` are not NaN.
///
/// # Cost
/// O(1).
pub fn pair_tolerance(a: f64, b: f64) -> f64 {
    larger_tolerance(a, b) + LINEAR_RESOLUTION
}

/// See [`crate::FaceAlgorithmsFaceRef::search_region`], with the tolerance `tol` of the pair ([`tolerance`]).
///
/// The range in space of the search is the common part of the boxes of both faces, each grown by the tolerance; if
/// that is empty, the box of the points `through` grown by the tolerance.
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
    // The range of each face once: it costs the layout of its loops, and its box in space is that of the surface over
    // it ([`OrientedFaceRef::space_box`]).
    let uv_a = ranges[0].unwrap_or_else(|| a.uv_box());
    let uv_b = ranges[1].unwrap_or_else(|| b.uv_box());
    let space = a
        .surface()
        .bounding_box(uv_a)
        .expanded(tol)
        .intersection(&b.surface().bounding_box(uv_b).expanded(tol));
    if space.is_empty() && hints.known.is_empty() && hints.through.is_empty() {
        return None;
    }
    let space = if space.is_empty() {
        Box3::from_points(hints.through.iter().copied()).expanded(tol)
    } else {
        space
    };
    Some(SearchRegion { uv_a, uv_b, space })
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
    Trace::span(Span::FaceIntersection, Module::FaceAlgorithms, || {
        Trace::count(Counter::FaceIntersections, 1);
        let known = &hints.known;
        let tol = tolerance(a, b);
        let Some(region) = search_region_over([a, b], ranges, hints, tol) else {
            return Ok(FaceIntersection::default());
        };
        let x = a
            .world()
            .intersect_surfaces(a.surface(), b.surface(), &region, hints, tol)?;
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
            let sides = [
                (a, &branch.pcurve_a, ranges[0].is_some()),
                (b, &branch.pcurve_b, ranges[1].is_some()),
            ];
            match piece_class(sides, (branch.t0, branch.t1)) {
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
    })
}

/// The rule for the undecided regions ([`pm_geometric_algorithms::UncertainRegion`]) of the intersection `x` of the
/// surfaces of two faces, or of the surface of a face with another surface (`faces` with the face of each side that
/// has one, a and b of `x`), over a search region that reaches beyond the faces: the search region of two faces is the
/// box of each face in its parameter plane, not the face, and an operation that grows a face searches farther still.
/// A region falls away where its rectangle on the surface of one of the faces lies beside that face
/// ([`crate::FaceAlgorithmsFaceRef::lies_beside`], grown by the reach of `tol`) and no branch the caller uses (`used`,
/// by its index in `x`) ends at it: what the region leaves undecided lies outside the face, and the branches that end at
/// it end outside the face, where the caller cuts them as any other branch. Otherwise the intersection fails. Without
/// a face (two surfaces that bound no face, e.g. two pieces of blends) every region fails.
/// The one place of this rule: the intersection of two faces ([`crate::FaceAlgorithmsFaceRef::intersect`]) and every
/// operation that intersects the surfaces of faces directly apply it.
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
/// A piece along the boundary of a face ([`piece_class`] empty) that ends at a point of the hints is no piece of the
/// faces: it lies in the zone of the touch the edges found there, and along the boundary of a face the edges answer.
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
/// The points are kept by the faces as the pieces are. A point `Junction` or `Boundary` that ends no piece lies outside
/// a face or on its boundary, where the questions of the edges find what the faces have there; only a point `Touching`
/// ends no branch and is classified, its distance first, because the parameters of a point beyond the range of a face
/// are those of the nearest point of the range.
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

/// Whether a piece of the intersection curve of the surfaces of faces, which `sides` give by their curves on the
/// faces and whether the face is continued, over the range `(t0, t1)`, lies in all of them: at the first of
/// [`PIECE_PROBES`] that lies on the boundary of none of the faces (or outside one), kept if inside all, with per face
/// whether it lies beyond it; dropped (`Some(None)`) if outside one. A face that is continued keeps a piece outside
/// it too, beyond it. Empty if every probe lies on the boundary of a face: the piece runs along it.
///
/// # Parameters
/// - `sides`: per face the face, the curve of the piece on its surface, and whether it is continued.
/// - `(t0, t1)`: the range of the piece, in the parameter of the curves.
///
/// # Cost
/// Per probe tried a classification in each face; one for a piece clearly inside or outside.
pub(crate) fn piece_class<const N: usize>(
    sides: [(FaceRef<'_>, &PCurve, bool); N],
    (t0, t1): (f64, f64),
) -> Option<Option<[bool; N]>> {
    PIECE_PROBES.iter().find_map(|&f| {
        let t = t0 + (t1 - t0) * f;
        let classes = sides.map(|(face, pcurve, _)| classify(face, pcurve.eval(t)));
        let outside = classes.map(|c| c == Containment::Outside);
        // Outside a face that is not continued drops the piece, whatever the other probe says.
        if sides
            .iter()
            .zip(outside)
            .any(|((_, _, continued), outside)| outside && !continued)
        {
            return Some(None);
        }
        if classes.iter().any(|c| matches!(c, Containment::Boundary(..))) {
            return None;
        }
        Some(Some(outside))
    })
}

/// See [`crate::FaceAlgorithmsFaceRef::coincidence`]. Two stages, each from the smaller face (by the diagonal of the
/// box of its surface over its range), then from the other: the samples, and the ring.
///
/// The samples: the points of a grid over the box of the ring that lie inside the face and whose projection lies
/// inside the other ([`lying_on`]). The distance of two surfaces lying on each other is the same both ways, and
/// classifying the samples in a face with many loops (a plate with thousands of holes) costs as many lanes each. The
/// samples cover the box of the ring on the face they are taken on, not the range of the face: the common region lies
/// inside its boundary, the ring, so no sample outside that box can be a common point.
///
/// The ring: the points next to it ([`beside_branch`]) each projected onto the other face ([`lying_on_at`]). A common
/// region thinner than the spacing of the samples has no sample in it, but a point next to the ring at any width. And
/// a point of the common region lies next to a branch that bounds it, so where the ways from every branch meet the
/// ring again or leave its box ([`Beside::decisive`]) and none of the points next to the ring is a common point, the
/// faces have no common region, whatever the samples would find.
///
/// A sample costs a projection onto the other surface. Between two analytic surfaces it is in closed form and the
/// samples come first ([`First::Samples`]): the first of them that lies in both faces ends the search. For any other
/// surface a projection is a search and the grid has a sample per span area of the surfaces over the box of the ring,
/// so the ring comes first ([`First::Ring`]) and the samples follow only where a common point next to it asks them to
/// verify that all of the region lies on the other face within the tolerance. A point farther than the tolerance from
/// the other surface, in either stage, is a point where the faces lie apart.
pub(crate) fn coincidence(
    a: FaceRef<'_>,
    b: FaceRef<'_>,
    ring: &[IntersectionBranch],
    indices: [Option<&LaneIndex>; 2],
) -> Option<Orientation> {
    let first = if a.surface().is_analytic() && b.surface().is_analytic() {
        First::Samples
    } else {
        First::Ring
    };
    coincidence_by(a, b, ring, indices, first)
}

/// The stage of [`coincidence`] that comes first. Both orders give the same answer; they differ in what they cost.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum First {
    /// The samples, then the ring where they find no common point.
    Samples,
    /// The ring, then the samples where it finds a common point or cannot decide.
    Ring,
}

/// [`coincidence`] with the stage that comes `first`.
pub(crate) fn coincidence_by(
    a: FaceRef<'_>,
    b: FaceRef<'_>,
    ring: &[IntersectionBranch],
    indices: [Option<&LaneIndex>; 2],
    first: First,
) -> Option<Orientation> {
    Trace::span(Span::FaceCoincidence, Module::FaceAlgorithms, || {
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
        let (side_a, side_b) = (
            Side::new(a, indices[0], (on_a, ring_box(on_a)), tol),
            Side::new(b, indices[1], (on_b, ring_box(on_b)), tol),
        );
        if encloses_nothing(a.surface(), side_a.region, tol) || encloses_nothing(b.surface(), side_b.region, tol) {
            return None;
        }
        let size = |s: &Side<'_>| s.face.surface().bounding_box(uv_box(s.face, s.index)).diagonal();
        let smaller_b = compare_exact(
            size(&side_b),
            size(&side_a),
            "diagonals of boxes, the smaller of which is tried first; both are tried, so a tie changes nothing",
        ) == Ordering::Less;
        let (small, large) = if smaller_b { (side_b, side_a) } else { (side_a, side_b) };
        let orientation = |from: &Side<'_>, onto: &Side<'_>, p: Vec2, q: Vec2| match compare_exact(
            from.face.normal(p).dot(onto.face.normal(q)),
            0.0,
            "the dot product of the normals of faces lying on each other, which are parallel: ±1, far from zero",
        ) {
            Ordering::Greater => Orientation::Same,
            Ordering::Less | Ordering::Equal => Orientation::Opposite,
        };
        // Equal definitions are one set of points: every common point lies on the other surface, so the first one
        // found is the answer and no other need be measured.
        let verify = if a.surface() == b.surface() {
            Verify::FirstCounted
        } else {
            Verify::EveryPoint
        };
        // At the ring: branch by branch, the points next to it, from the smaller face, then from the other.
        let by_ring = || {
            for (from, onto) in [(&small, &large), (&large, &small)] {
                let mut decisive = !from.to_pole;
                for branch in ring {
                    let beside = beside_branch(from, ring, branch);
                    decisive &= beside.decisive;
                    match lying_on_at(
                        (from.face, from.index, &beside.points),
                        (onto.face, onto.index),
                        tol,
                        verify,
                    ) {
                        Lying::Apart => return Stage::Apart,
                        Lying::On(p, q) => return Stage::On(orientation(from, onto, p, q)),
                        Lying::NoCommonPoint => {}
                    }
                }
                if decisive {
                    return Stage::Nothing { decisive };
                }
            }
            Stage::Nothing { decisive: false }
        };
        // Over the samples: from the smaller face, then from the other.
        let by_samples = || {
            for (from, onto) in [(&small, &large), (&large, &small)] {
                match lying_on(
                    (from.face, from.index, from.region),
                    (onto.face, onto.index),
                    tol,
                    verify,
                ) {
                    Lying::Apart => return Stage::Apart,
                    Lying::On(p, q) => return Stage::On(orientation(from, onto, p, q)),
                    Lying::NoCommonPoint => {}
                }
            }
            Stage::Nothing { decisive: false }
        };
        if first == First::Samples {
            match by_samples() {
                Stage::Apart => None,
                Stage::On(orientation) => Some(orientation),
                Stage::Nothing { .. } => match by_ring() {
                    Stage::On(orientation) => Some(orientation),
                    Stage::Apart | Stage::Nothing { .. } => None,
                },
            }
        } else {
            match by_ring() {
                Stage::Apart | Stage::Nothing { decisive: true } => None,
                Stage::On(at_ring) if verify == Verify::FirstCounted => Some(at_ring),
                Stage::On(at_ring) => match by_samples() {
                    Stage::Apart => None,
                    Stage::On(orientation) => Some(orientation),
                    Stage::Nothing { .. } => Some(at_ring),
                },
                Stage::Nothing { decisive: false } => match by_samples() {
                    Stage::On(orientation) => Some(orientation),
                    Stage::Apart | Stage::Nothing { .. } => None,
                },
            }
        }
    })
}

/// How far a stage of [`coincidence`] got.
enum Stage {
    /// A common point of the faces farther than the tolerance from the other surface: the faces lie apart.
    Apart,
    /// A common point within the tolerance, with the orientation of the faces there.
    On(Orientation),
    /// No common point. `decisive`: the stage looked at every place a common region can begin ([`Beside::decisive`]),
    /// so there is none.
    Nothing { decisive: bool },
}

/// One of the two faces of a [`coincidence`], with what the questions on its parameter plane need.
///
/// Invariant: `region` is the box of [`region_box`] over the box of the curves of the ring along `curve`, `to_pole`
/// whether it reaches beyond that box. Established by [`coincidence`].
#[derive(Clone, Copy)]
pub(crate) struct Side<'a> {
    face: FaceRef<'a>,
    /// The index over the lanes of `face`, if one was built.
    index: Option<&'a LaneIndex>,
    /// The box in the parameter plane of `face` that holds the common region.
    pub(crate) region: Box2,
    /// Whether `region` reaches a pole of the surface beyond the ring ([`region_box`]).
    to_pole: bool,
    /// The curves of the branches of the ring on `face`.
    curve: RingCurve,
}

impl<'a> Side<'a> {
    /// The side of `face` for a ring whose branches have the curves `curve` on it, with the box `ring` over their
    /// ranges, and the tolerance `tol` of the pair ([`region_box`]).
    pub(crate) fn new(
        face: FaceRef<'a>,
        index: Option<&'a LaneIndex>,
        (curve, ring): (RingCurve, Box2),
        tol: f64,
    ) -> Side<'a> {
        let (region, to_pole) = region_box(face, index, ring, tol);
        Side {
            face,
            index,
            region,
            to_pole,
            curve,
        }
    }
}

/// The curve of a branch of a ring on one of the two faces (`pcurve_a` or `pcurve_b`).
pub(crate) type RingCurve = fn(&IntersectionBranch) -> &PCurve;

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
/// `ring`, grown in the direction across a period it spans to the sides of the range of `face` that are poles, and
/// whether it was grown.
///
/// # Cost
/// O(1) for a ring that spans no period; otherwise the range of the face (from `index` without cost) and two
/// evaluations of the surface per side.
fn region_box(face: FaceRef<'_>, index: Option<&LaneIndex>, ring: Box2, tol: f64) -> (Box2, bool) {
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
        return (ring, false);
    }
    let range = uv_box(face, index);
    let mut region = ring;
    let mut to_pole = false;
    if around_u {
        for v in [range.min.y, range.max.y] {
            if surface.is_pole(Vec2::new(ring.min.x, v), tol) {
                region = region.union(&Box2::new(Vec2::new(ring.min.x, v), Vec2::new(ring.max.x, v)));
                to_pole = true;
            }
        }
    }
    if around_v {
        for u in [range.min.x, range.max.x] {
            if surface.is_pole(Vec2::new(u, ring.min.y), tol) {
                region = region.union(&Box2::new(Vec2::new(u, ring.min.y), Vec2::new(u, ring.max.y)));
                to_pole = true;
            }
        }
    }
    (region, to_pole)
}

/// The points next to one branch of the ring of two faces in the parameter plane of a [`Side`]
/// ([`beside_branch`]).
///
/// Invariant: `points` are the middles of the ways of [`beside_branch`] that meet the ring; `decisive` as there.
/// Established by [`beside_branch`].
pub(crate) struct Beside {
    pub(crate) points: Vec<Vec2>,
    /// True if the branch leaves no way to a common region unasked: both its ways either meet the ring or leave the
    /// box of the region without meeting it (never run along it, never fail), and the box of the region reaches no
    /// pole beyond the ring. A common region is bounded by the ring on every side but a pole, so a way into it meets
    /// the ring before it leaves the box; a way that leaves the box leads into no region, and the way into a region
    /// has its middle inside it. So where every branch of the ring is decisive and none of the points next to it is a
    /// common point, the faces have no common region.
    pub(crate) decisive: bool,
}

/// The points next to the branch `branch` of the ring of two faces in the parameter plane of `side`, whose curves of
/// the branches of `ring` are `side.curve`: from the middle of the branch, to either side along the normal of its
/// curve in the parameter plane, the middle of the way to the next crossing with a branch of the ring within `reach`
/// (the diagonal of the box of the region there, which every crossing lies in). The left side first; a branch without
/// a tangent at its middle, a way without a crossing and a way along a branch give none.
///
/// The common region lies inside the ring, its boundary: a way from the ring into it runs inside it up to the next
/// crossing with the ring, so its middle lies inside, as far from the boundary as the region allows along that way,
/// however thin the region is; a way out of it does not, and the caller tests every point. No distance from the ring
/// as a constant.
///
/// # Cost
/// Two lines against every branch whose box meets them (see [`first_crossing`]).
pub(crate) fn beside_branch(side: &Side<'_>, ring: &[IntersectionBranch], branch: &IntersectionBranch) -> Beside {
    let curve = side.curve;
    let middle = (branch.t0 + branch.t1) / 2.0;
    let start = curve(branch).eval(middle);
    let mut beside = Beside {
        points: Vec::with_capacity(2),
        decisive: !side.to_pole,
    };
    let Some(tangent) = curve(branch).derivative(middle).normalized() else {
        beside.decisive = false;
        return beside;
    };
    let reach = side.region.diagonal();
    for direction in [tangent.perpendicular(), -tangent.perpendicular()] {
        let curves = ring.iter().map(|b| (curve(b), b.t0, b.t1));
        match first_crossing(side.face.surface(), start, direction, reach, curves) {
            Way::Crossing(next) => beside.points.push(start + direction * (next / 2.0)),
            Way::Free => {}
            Way::Undecided => beside.decisive = false,
        }
    }
    beside
}

/// True if the box of a ring on a face whose surface is `surface` is a line of constant parameter within `tol`: its
/// width across that line, at the fastest speed of the surface across it at the corners and the middle of the box, is
/// at most `tol` in space. The ring then encloses nothing wider than the tolerance on that face, nor on the other,
/// where the region inside it would have to lie. A special case of [`coincidence`] (the faces meet only along the
/// ring, e.g. the end of a mantle on a plane, or the rim of a fitted surface along a parameter line, which its curve
/// in the parameter plane follows within the accuracy of the fit): every sample over such a box lies on the ring
/// within the tolerance, on the boundary of one face or the other, so that none is a common point from that face, and
/// none from the other either, where the region has no inside. Without it the samples over the box of the ring on
/// the other face were classified in vain, and the samples over the line once per sample across it.
///
/// # Cost
/// Five evaluations of the first derivatives of the surface.
pub(crate) fn encloses_nothing(surface: &Surface, ring: Box2, tol: f64) -> bool {
    let c = ring.center();
    let points = [
        ring.min,
        ring.max,
        Vec2::new(ring.min.x, ring.max.y),
        Vec2::new(ring.max.x, ring.min.y),
        c,
    ];
    let fastest = points.iter().fold(Vec2::ZERO, |fastest, p| {
        let d = surface.derivatives(p.x, p.y, 1);
        let faster = |a: f64, b: f64| larger_exact(a, b, "speeds of a surface, the fastest of which is taken");
        Vec2::new(
            faster(fastest.x, d.at(1, 0).length()),
            faster(fastest.y, d.at(0, 1).length()),
        )
    });
    let thin = |width: f64, speed: f64| match classify_value(width * speed, tol) {
        Comparison::Less | Comparison::Within => true,
        Comparison::Greater => false,
    };
    thin(ring.max.x - ring.min.x, fastest.x) || thin(ring.max.y - ring.min.y, fastest.y)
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
    shares_surface_with(a, b, [&FaceExtent::new(a), &FaceExtent::new(b)])
}

/// See [`crate::FaceAlgorithmsFaceRef::shares_surface_with`]; the tolerance is that of [`tolerance`], from the
/// extents.
///
/// Only a pair with a closed form of lying on each other can share a surface
/// ([`pm_geometric_algorithms::GeometricAlgorithmsSurface::has_closed_form_with`]). The definitions of the surfaces
/// are compared first ([`pm_geometry::Surface::coincidence`], the special case of the closed form that needs no
/// region): they ask for the extent of the faces only where a direction decides, and a pair they tell apart needs no
/// closed form.
pub(crate) fn shares_surface_with(
    a: FaceRef<'_>,
    b: FaceRef<'_>,
    [ea, eb]: [&FaceExtent<'_>; 2],
) -> Result<bool, IntersectionError> {
    let same_facing = a.facing() == b.facing();
    if a.surface() == b.surface() {
        return Ok(same_facing);
    }
    if !a.surface().has_closed_form_with(b.surface()) {
        return Ok(false);
    }
    let tol = pair_tolerance(ea.tolerance(), eb.tolerance());
    // The region in space of the pair: both faces.
    let search = || ea.space().union(&eb.space()).expanded(tol);
    if a.surface().coincidence(b.surface(), tol, || search().diagonal()) == Coincidence::Apart {
        return Ok(false);
    }
    let space = search();
    let range = |f: FaceRef<'_>, uv: Box2| f.surface().principal_region(uv.expanded(space.diagonal()));
    let ranges = || [range(a, ea.uv()), range(b, eb.uv())];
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
    let extent = FaceExtent::new(face);
    let tol = pair_tolerance(extent.tolerance(), LINEAR_RESOLUTION);
    let space = extent.space().expanded(tol);
    let other = Surface::Plane(*plane);
    let local = Box2::from_points(space.corners().map(|p| plane.frame().local(p).xy()));
    let ranges = || {
        [
            face.surface().principal_region(extent.uv()),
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

/// See [`coincidence`]: how the surface of `from` lies on that of `onto` at the samples of `samples` (a box in the
/// parameter plane of `from`), see [`lying_on_at`]; each face with its index, if any.
pub(crate) fn lying_on(
    (from, from_index, samples): (FaceRef<'_>, Option<&LaneIndex>, Box2),
    onto: (FaceRef<'_>, Option<&LaneIndex>),
    tol: f64,
    verify: Verify,
) -> Lying {
    let points = from.surface().sample_points(samples);
    lying_on_at((from, from_index, &points), onto, tol, verify)
}

/// How the surface of `from` lies on that of `onto` at the points `points` of the parameter plane of `from`, by
/// projection, over the points the two faces have in common: those inside `from` whose projection onto `onto` lies
/// inside it. [`Lying::Apart`] where such a point lies farther than `tol`; otherwise the first of them
/// ([`Lying::On`], with the point on both faces), or [`Lying::NoCommonPoint`]. Each face with its index, if any.
///
/// A point is classified in the faces only where it can change the answer
/// ([`pm_geometric_algorithms::GeometricAlgorithmsSurface::lying_at`]): until the first common one is found, then
/// only where it lies farther than the tolerance from the surface of `onto`. With [`Verify::FirstCounted`], for
/// surfaces known to be one set of points, the first common one ends the search.
///
/// # Cost
/// Per point a projection onto `onto` (before the first common one only for a point inside `from`). A classification
/// in `from` and, inside it, in `onto` per point until the first common one, and after it for a point farther than the
/// tolerance only; nothing after it with [`Verify::FirstCounted`].
pub(crate) fn lying_on_at(
    (from, from_index, points): (FaceRef<'_>, Option<&LaneIndex>, &[Vec2]),
    (onto, onto_index): (FaceRef<'_>, Option<&LaneIndex>),
    tol: f64,
    verify: Verify,
) -> Lying {
    let inside = |uv: Vec2| classify_in(from, uv, from_index) == Containment::Inside;
    let inside_other = |on: Vec2| classify_in(onto, on, onto_index) == Containment::Inside;
    from.surface().lying_at(
        (onto.surface(), uv_box(onto, onto_index)),
        points.iter().copied(),
        (inside, inside_other),
        tol,
        verify,
    )
}
