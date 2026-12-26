//! The boundary chains of a Face: see [`crate::FaceAlgorithmsFaceRef::sides`].
//!
//! The chains follow a quadrilateral, a tube cut open in the parameter plane, or two closed trims.
//!
//! | The Loops of the Face | Its sides |
//! |---|---|
//! | one, cut at four corners: a vertex where the Lane that arrives and the one that leaves do not join tangentially ([`crate::FaceAlgorithmsVertexRef::joint`]) | the chains of Lanes between the corners; the first side begins at the first corner after the start of the Loop |
//! | two with zero winding | the two complete chains in Loop order |
//! | two with winding, each of one Lane (the rings of a tube, whose surface closes on itself in one direction) | the Lane of the first Loop, the straight segment of the parameter plane from its end to the start of the Lane of the second, that Lane, and the segment back: the Face cut open along a line between the rings |
//! | any other | none |

use pm_geometry::{JointKind, Line2, PCurve, SQUARE_SIDES, SidePiece, SurfaceEval};
use pm_numerics::{LINEAR_RESOLUTION, Vec2};
use pm_oriented_geometry::OrientedLaneRef;
use pm_topology::{FaceRef, LaneId, LaneRef, VertexId};

use crate::FaceAlgorithmsVertexRef;

/// See [`crate::FaceAlgorithmsFaceRef::sides`].
pub(crate) fn face_sides(face: FaceRef<'_>) -> Vec<Vec<SidePiece>> {
    let loops: Vec<_> = face.loops().collect();
    match loops[..] {
        [outer] => {
            let lanes: Vec<LaneRef<'_>> = outer.lanes().collect();
            per_side(&lanes, OrientedLaneRef::side_piece)
        }
        [first, second] if first.winding() == (0, 0) && second.winding() == (0, 0) => loops
            .iter()
            .map(|rim| rim.lanes().map(OrientedLaneRef::side_piece).collect())
            .collect(),
        [first, second] => ring_sides(face, first.lanes().collect(), second.lanes().collect()),
        _ => Vec::new(),
    }
}

/// See [`crate::FaceAlgorithmsFaceRef::side_lanes`].
pub(crate) fn side_lanes(face: FaceRef<'_>) -> Vec<Vec<LaneId>> {
    let loops: Vec<_> = face.loops().collect();
    match loops[..] {
        [outer] => {
            let lanes: Vec<LaneRef<'_>> = outer.lanes().collect();
            per_side(&lanes, |lane| lane.id())
        }
        _ => Vec::new(),
    }
}

/// See [`crate::FaceAlgorithmsFaceRef::side_lanes_at`].
pub(crate) fn side_lanes_at(face: FaceRef<'_>, corners: [VertexId; SQUARE_SIDES]) -> Vec<Vec<LaneId>> {
    let loops: Vec<_> = face.loops().collect();
    let [outer] = loops[..] else {
        return Vec::new();
    };
    let lanes: Vec<LaneRef<'_>> = outer.lanes().collect();
    let ends: Vec<usize> = (0..lanes.len())
        .filter(|&k| {
            lanes[k]
                .end_vertex()
                .is_some_and(|vertex| corners.contains(&vertex.id()))
        })
        .collect();
    cut_at(&lanes, &ends, |lane| lane.id())
}

/// The Lanes of a Loop cut at its four corners, each side as `of` makes it of its Lanes in the order they run: empty for
/// a Loop with another number of corners.
fn per_side<'a, T>(lanes: &[LaneRef<'a>], of: impl Fn(LaneRef<'a>) -> T) -> Vec<Vec<T>> {
    let count = lanes.len();
    // The lane k ends a side where the next lane does not continue it tangentially.
    let corners: Vec<usize> = (0..count)
        .filter(|&k| {
            let (arriving, leaving) = (lanes[k], lanes[(k + 1) % count]);
            arriving.end_vertex().is_some_and(|vertex| {
                vertex.joint(
                    (arriving.edge(), arriving.direction()),
                    (leaving.edge(), leaving.direction()),
                ) != JointKind::Tangent
            })
        })
        .collect();
    cut_at(lanes, &corners, of)
}

/// The Lanes of a Loop cut behind the Lanes `corners`, each side as `of` makes it of its Lanes in the order they run:
/// empty unless there are four.
fn cut_at<'a, T>(lanes: &[LaneRef<'a>], corners: &[usize], of: impl Fn(LaneRef<'a>) -> T) -> Vec<Vec<T>> {
    let count = lanes.len();
    if corners.len() != SQUARE_SIDES {
        return Vec::new();
    }
    (0..SQUARE_SIDES)
        .map(|side| {
            let from = corners[side] + 1;
            let length = (corners[(side + 1) % SQUARE_SIDES] + count - corners[side]) % count;
            (from..from + length).map(|k| of(lanes[k % count])).collect()
        })
        .collect()
}

/// The sides of a Face bounded by two rings: empty unless each Loop is one Lane and the segments between the ends of the
/// two Lanes in the parameter plane have an extent in space.
fn ring_sides(face: FaceRef<'_>, first: Vec<LaneRef<'_>>, second: Vec<LaneRef<'_>>) -> Vec<Vec<SidePiece>> {
    let (&[a], &[b]) = (&first[..], &second[..]) else {
        return Vec::new();
    };
    let surface = face.surface();
    let seam = |from: Vec2, to: Vec2| -> Option<Vec<SidePiece>> {
        let length = (to - from).length();
        if surface
            .eval(from.x, from.y)
            .coincides(surface.eval(to.x, to.y), LINEAR_RESOLUTION)
        {
            return None;
        }
        Some(vec![SidePiece {
            curve: PCurve::Line2(Line2::new(from, (to - from) * (1.0 / length))),
            t0: 0.0,
            t1: length,
            reversed: false,
        }])
    };
    match (seam(a.end_uv(), b.start_uv()), seam(b.end_uv(), a.start_uv())) {
        (Some(up), Some(down)) => vec![vec![a.side_piece()], up, vec![b.side_piece()], down],
        _ => Vec::new(),
    }
}
