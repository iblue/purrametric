//! The boundary chains of a Face: see [`crate::FaceAlgorithmsFaceRef::sides`].
//!
//! The chains follow a quadrilateral, a tube cut open in the parameter plane, or two closed trims.
//!
//! | The Loops of the Face | Its sides |
//! |---|---|
//! | one with four corners ([`square_corners`], by how far the Edges turn at each Vertex where they do not join tangentially) | the chains of Lanes between the corners; the first side begins at the first corner after the start of the Loop |
//! | one with another number of corners | none: [`NoSides::Corners`] |
//! | two with zero winding, neither with a corner ([`is_corner`]) | the two complete chains in Loop order |
//! | two with zero winding, a corner on one of them | none: [`NoSides::RimCorners`] |
//! | two with winding, each of one Lane (the rings of a tube, whose surface closes on itself in one direction) | the Lane of the first Loop, the straight segment of the parameter plane from its end to the start of the Lane of the second, that Lane, and the segment back: the Face cut open along a line between the rings |
//! | two of which one winds and one does not, or with a ring of several Lanes, or with a segment between the rings without an extent | none: [`NoSides::Rings`] |
//! | any other number | none: [`NoSides::Loops`] |

use pm_geometry::{JointKind, Line2, PCurve, SQUARE_SIDES, SidePiece, SurfaceEval, is_corner, square_corners};
use pm_numerics::{LINEAR_RESOLUTION, Vec2};
use pm_oriented_geometry::OrientedLaneRef;
use pm_topology::{FaceRef, LaneId, LaneRef, LoopRef, VertexId};

use crate::chains;

/// Why a Face has no sides ([`crate::FaceAlgorithmsFaceRef::sides`]).
///
/// # Examples
/// ```
/// use pm_face_algorithms::NoSides;
///
/// // The end of a cylinder: one Loop that turns nowhere.
/// assert_ne!(NoSides::Corners(0), NoSides::Corners(3));
/// ```
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum NoSides {
    /// The one Loop of the Face has this number of corners and not four.
    Corners(usize),
    /// The two trims of the Face have this number of corners together, and only closed chains without a corner bound a
    /// band.
    RimCorners(usize),
    /// The Face has this number of Loops: neither one nor two.
    Loops(usize),
    /// The Face runs round its Surface, and its two Loops are not two rings of one Lane each with a distance between
    /// their ends.
    Rings,
}

/// See [`crate::FaceAlgorithmsFaceRef::sides`].
pub(crate) fn face_sides(face: FaceRef<'_>) -> Result<Vec<Vec<SidePiece>>, NoSides> {
    let loops: Vec<_> = face.loops().collect();
    match loops[..] {
        [outer] => per_side(outer, OrientedLaneRef::side_piece),
        [first, second] if first.winding() == (0, 0) && second.winding() == (0, 0) => {
            match loops.iter().map(|&rim| corner_count(rim)).sum() {
                0 => Ok(loops
                    .iter()
                    .map(|rim| rim.lanes().map(OrientedLaneRef::side_piece).collect())
                    .collect()),
                corners => Err(NoSides::RimCorners(corners)),
            }
        }
        [first, second] => ring_sides(face, first.lanes().collect(), second.lanes().collect()),
        _ => Err(NoSides::Loops(loops.len())),
    }
}

/// See [`crate::FaceAlgorithmsFaceRef::side_lanes`].
pub(crate) fn side_lanes(face: FaceRef<'_>) -> Vec<Vec<LaneId>> {
    let loops: Vec<_> = face.loops().collect();
    match loops[..] {
        [outer] => per_side(outer, |lane| lane.id()).unwrap_or_default(),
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
    <[usize; SQUARE_SIDES]>::try_from(ends).map_or_else(|_| Vec::new(), |ends| cut_at(&lanes, ends, |lane| lane.id()))
}

/// The Lanes of a Loop cut behind the four Lanes `corners`, each side as `of` makes it of its Lanes in the order they
/// run; the first side begins behind the first corner.
fn cut_at<'a, T>(lanes: &[LaneRef<'a>], corners: [usize; SQUARE_SIDES], of: impl Fn(LaneRef<'a>) -> T) -> Vec<Vec<T>> {
    let count = lanes.len();
    (0..SQUARE_SIDES)
        .map(|side| {
            let from = corners[side] + 1;
            let length = (corners[(side + 1) % SQUARE_SIDES] + count - corners[side]) % count;
            (from..from + length).map(|k| of(lanes[k % count])).collect()
        })
        .collect()
}

/// How far a Loop turns at the end of the Lane `k` of its `lanes`; none where the next Lane continues it tangentially
/// within the tolerance of the Vertex, where the turn is not `counted`, and where a closed Edge without a Vertex ends.
///
/// # Cost
/// Two derivatives, and the lengths of both Edges for a turn that is counted.
fn turn_after(lanes: &[LaneRef<'_>], k: usize, counted: impl Fn(f64) -> bool) -> Option<f64> {
    let [arriving, leaving] = [lanes[k], lanes[(k + 1) % lanes.len()]].map(|lane| (lane.edge(), lane.direction()));
    let vertex = lanes[k].end_vertex()?;
    let turn = chains::turn(arriving, leaving);
    if !counted(turn) {
        return None;
    }
    match chains::joint(vertex, arriving, leaving) {
        JointKind::Tangent => None,
        JointKind::Corner | JointKind::Reversal => Some(turn),
    }
}

/// The number of joints at which the Loop has a corner: it turns by more than the bound ([`is_corner`]) and beyond the
/// tolerance of the Vertex. A turn up to the bound is no corner whether it is tangent or not, so that the lengths of the
/// Edges are measured at the others only, with the same answer.
fn corner_count(outline: LoopRef<'_>) -> usize {
    let lanes: Vec<LaneRef<'_>> = outline.lanes().collect();
    (0..lanes.len())
        .filter_map(|k| turn_after(&lanes, k, is_corner))
        .count()
}

/// The Lanes of a Loop cut at its four corners, each side as `of` makes it of its Lanes in the order they run.
///
/// # Errors
/// [`NoSides::Corners`] for a Loop with another number of corners.
fn per_side<'a, T>(outline: LoopRef<'a>, of: impl Fn(LaneRef<'a>) -> T) -> Result<Vec<Vec<T>>, NoSides> {
    let lanes: Vec<LaneRef<'a>> = outline.lanes().collect();
    let count = lanes.len();
    // The lane k ends a side where the outline has a corner at its end.
    let turns: Vec<Option<f64>> = (0..count).map(|k| turn_after(&lanes, k, |_| true)).collect();
    let corners = square_corners(&turns).map_err(NoSides::Corners)?;
    Ok(cut_at(&lanes, corners, of))
}

/// The sides of a Face bounded by two rings.
///
/// # Errors
/// [`NoSides::Rings`] unless each Loop is one Lane and the segments between the ends of the two Lanes in the parameter
/// plane have an extent in space.
fn ring_sides(
    face: FaceRef<'_>,
    first: Vec<LaneRef<'_>>,
    second: Vec<LaneRef<'_>>,
) -> Result<Vec<Vec<SidePiece>>, NoSides> {
    let (&[a], &[b]) = (&first[..], &second[..]) else {
        return Err(NoSides::Rings);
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
        (Some(up), Some(down)) => Ok(vec![vec![a.side_piece()], up, vec![b.side_piece()], down]),
        _ => Err(NoSides::Rings),
    }
}
