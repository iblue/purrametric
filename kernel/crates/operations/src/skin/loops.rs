//! How the loops of a face lie to each other, on the face and on its image ([`loop_sides`]). A loop that passes another
//! bounds no region of the image.

use pm_geometric_algorithms::Contact;
use pm_geometric_algorithms::prelude::*;
use pm_geometry::{Curve, CurveEval, PCurve, PCurveEval, ParameterAxis, Surface, SurfaceEval};
use pm_numerics::{
    ANGULAR_RESOLUTION, Box2, Comparison, Range, Vec2, Vec3, classify, compare_exact, compare_parameters,
};
use pm_oriented_geometry::prelude::*;
use pm_topology::{Direction, EdgeId, FaceId, FaceRef, LaneRef};
use std::cmp::Ordering;
use std::collections::{BTreeMap, BTreeSet};

use super::edge::new_direction;
use super::plan::{FacePlan, Plan};
use super::{EDGE_PLACES, SkinError};

/// The places along a lane at which a loop is tested against the other loops of its face: its start and its middle.
const LOOP_PLACES: [f64; 2] = [0.0, 0.5];

/// A lane as the side test of loops reads it ([`side_of`]): the curve of its edge, its curve on the surface, its range,
/// whether it runs along the curve, and the tolerance of its edge.
#[derive(Clone, Copy)]
pub(super) struct SideLane<'a> {
    pub(super) curve: &'a Curve,
    pub(super) pcurve: &'a PCurve,
    pub(super) range: (f64, f64),
    pub(super) along: bool,
    pub(super) tol: f64,
}

impl<'w> SideLane<'w> {
    /// The lane `lane` on its edge as the world holds it.
    fn of(lane: LaneRef<'w>) -> SideLane<'w> {
        SideLane {
            curve: lane.edge().curve(),
            pcurve: lane.pcurve(),
            range: (lane.edge().t0(), lane.edge().t1()),
            along: lane.direction() == Direction::Along,
            tol: lane.edge().tolerance(),
        }
    }
}

impl SideLane<'_> {
    /// Translation by whole periods that places the start nearest to the end of the preceding Lane.
    fn shift_after(&self, surface: &Surface, at: Vec2) -> Vec2 {
        let start = self.pcurve.eval(self.at(0.0));
        surface.unrolled(start, at) - start
    }

    /// The points at which the lane crosses `other` on `surface`, which holds both, over their ranges and within the
    /// sum of the tolerances of their edges. A touch is no crossing, nor is a stretch along which the two lie on each
    /// other. None where the intersection of their curves fails. The curves are intersected in space: on a surface that
    /// passes through a point twice, a meeting of two lanes at two places of the surface counts as a crossing. On a
    /// plane they are intersected as curves of that plane, which tells two crossings close to each other from a touch.
    ///
    /// # Preconditions
    /// The range of each ascends.
    ///
    /// # Cost
    /// An intersection of two curves.
    pub(super) fn crossings(&self, other: &SideLane<'_>, surface: &Surface) -> Option<Vec<Vec3>> {
        let tol = self.tol + other.tol;
        let found = match surface {
            Surface::Plane(plane) => {
                let normal = plane.frame().z();
                self.curve
                    .intersect_curve_in_plane(other.curve, self.range, other.range, tol, normal)
            }
            _ => {
                let ((t0, t1), (s0, s1)) = (self.range, other.range);
                self.curve.intersect_curve(other.curve, t0, t1, s0, s1, tol)
            }
        };
        let points = found.ok()?.points.into_iter();
        Some(
            points
                .filter(|point| point.contact == Contact::Transversal)
                .map(|point| point.position)
                .collect(),
        )
    }

    /// The parameter at the part `part` of the lane in its direction (0 its start, 1 its end).
    fn at(&self, part: f64) -> f64 {
        let (t0, t1) = self.range;
        if self.along {
            t0 + (t1 - t0) * part
        } else {
            t1 - (t1 - t0) * part
        }
    }
}

/// The winding of a complete Loop and the box of all its PCurves on the same unrolling.
/// No bound for an empty Loop or one whose box is not finite.
///
/// # Cost
/// One PCurve box and two endpoint evaluations per Lane.
fn winding_box(lanes: &[SideLane<'_>], surface: &Surface) -> Option<((i32, i32), Box2)> {
    let first = lanes.first()?;
    let origin = first.pcurve.eval(first.at(0.0));
    let mut at = origin;
    let mut bounds = Box2::empty();
    for lane in lanes {
        let shift = lane.shift_after(surface, at);
        let b = lane.pcurve.bounding_box(lane.range.0, lane.range.1);
        if !b.is_finite() {
            return None;
        }
        bounds = bounds.union(&b.translated(shift));
        at = lane.pcurve.eval(lane.at(1.0)) + shift;
    }
    Some((surface.turns_between(origin, at), bounds))
}

impl FacePlan {
    /// Whether two Loops wind once in opposite directions and keep separate strips on the
    /// offset. Each strip covers the Loop before and after the move. An inconclusive answer
    /// leaves the comparison to the individual places on the two Loops.
    ///
    /// # Preconditions
    /// Each Loop is complete and the old and new Loops are in corresponding order.
    ///
    /// # Cost
    /// At most one box of each PCurve, with no allocation.
    fn separate_strips(&self, old: [&[SideLane<'_>]; 2], new: [&[SideLane<'_>]; 2]) -> bool {
        if !self.on_own || !self.surface.is_periodic() {
            return false;
        }
        let strip = |i: usize| {
            let (turn, original) = winding_box(old[i], &self.surface)?;
            let (now, after) = winding_box(new[i], &self.surface)?;
            if now != turn {
                return None;
            }
            let before = original.translated(self.shift);
            let by = self.surface.unrolled(after.center(), before.center()) - after.center();
            Some((turn, before.union(&after.translated(by))))
        };
        let (Some((first, a)), Some((second, b))) = (strip(0), strip(1)) else {
            return false;
        };
        if second != (-first.0, -first.1) {
            return false;
        }
        let periods = self.surface.periods();
        let (axis, period) = match first {
            (1 | -1, 0) => (1, periods.1),
            (0, 1 | -1) => (0, periods.0),
            _ => return false,
        };
        let along = |b: Box2| Range::new(b.min.component(axis), b.max.component(axis));
        pm_geometry::periods_meeting(along(a), along(b), period).is_empty()
    }
}

/// The parts into which a lane is cut where the turn of its loop is read ([`turn_of`]): its ends and three places
/// between, at which a lane that is an arc of a whole circle in the parameter plane still shows which way it turns.
const TURN_PARTS: usize = 4;

/// The way the loop `lanes` (all its lanes, in its order) turns in the parameter plane of `surface`: Greater where
/// it runs counterclockwise around what it encloses, Less where clockwise, by the sign of the area the chords
/// between [`TURN_PARTS`] places of each lane enclose. The curves of the lanes need not form a chain: each is moved
/// by whole periods to begin nearest to where the one before it ends ([`SurfaceEval::unrolled`]); what is left
/// between them is the side of the parameter plane the loop runs along at a pole, a chord like any other. None for
/// a loop that winds around the surface (it ends half a period or more from where it began, and encloses nothing),
/// and for one whose chords enclose no area at the resolution of its parameters.
///
/// # Cost
/// [`TURN_PARTS`] evaluations of the curve of each lane in the parameter plane.
pub(super) fn turn_of(lanes: &[SideLane<'_>], surface: &Surface) -> Option<Ordering> {
    let first = lanes.first()?;
    let origin = first.pcurve.eval(first.at(0.0));
    // The place reached, twice the area the chords so far enclose with the origin, and their length.
    let (mut at, mut area, mut length) = (origin, 0.0, 0.0);
    for lane in lanes {
        let shift = lane.shift_after(surface, at);
        for k in 0..=TURN_PARTS {
            let to = lane.pcurve.eval(lane.at(k as f64 / TURN_PARTS as f64)) + shift;
            area += (at - origin).cross(to - at);
            length += (to - at).length();
            at = to;
        }
    }
    let at = at - origin;
    let (period_u, period_v) = surface.periods();
    let winds = |closure: f64, period: Option<f64>| {
        period.is_some_and(|period| {
            compare_exact(
                closure.abs(),
                period / 2.0,
                "where a loop ends from where it began along a period of its surface: no period or a whole number \
                 of them up to the resolution, which half a period tells apart",
            ) != Ordering::Less
        })
    };
    if winds(at.x, period_u) || winds(at.y, period_v) {
        return None;
    }
    match classify(area, pm_numerics::parameter_resolution_at(length) * length) {
        Comparison::Greater => Some(Ordering::Greater),
        Comparison::Less => Some(Ordering::Less),
        Comparison::Within => None,
    }
}

/// On which side of the loop `lanes` (in the order of the loop) on the surface `surface` (with the normal of the
/// face, `sign` against that of the surface) the point `p`, of the tolerance `tol`, lies, seen at the point q of the
/// loop nearest to it. The face lies left of every lane, in the direction normal × tangent; the part of p − q in the
/// tangent plane at q, measured along that direction against the sum of `tol` and the tolerance of the lane of q,
/// tells the side:
///
/// | q lies | p is on the side of the face where it lies |
/// |---|---|
/// | inside a lane | left of the lane |
/// | at the corner of two lanes that turns left (towards the face) | left of both |
/// | at the corner of two lanes that turns right | left of either |
/// | at a corner without a turn (the lanes run on into each other) | left of the lane before it |
/// | at a corner, p on the line of one of its lanes within the tolerances (on its extension beyond the corner) | left of the other: the lane on whose line p lies tells no side |
///
/// Greater on the side of the face, Less on the other; Equal for a point on the loop within the tolerances (within
/// them of its lane, or at a corner of the lines of both lanes), which lies on neither side, and for a loop without
/// lanes.
///
/// # Cost
/// A projection onto the curve of every lane of the loop.
pub(super) fn side_of(lanes: &[SideLane<'_>], surface: &Surface, sign: f64, p: Vec3, tol: f64) -> Ordering {
    let mut nearest: Option<(usize, f64, f64)> = None;
    for (k, lane) in lanes.iter().enumerate() {
        let (t, d) = lane.curve.project(p, lane.range.0, lane.range.1);
        let nearer = nearest.is_none_or(|(_, _, least)| {
            compare_exact(
                d,
                least,
                "distances of a point from the lanes of a loop, the least of which is taken",
            ) == Ordering::Less
        });
        if nearer {
            nearest = Some((k, t, d));
        }
    }
    let Some((k, t, _)) = nearest else {
        return Ordering::Equal;
    };
    let lane = &lanes[k];
    let q = lane.curve.eval(t);
    let uv = lane.pcurve.eval(t);
    let normal = surface.normal(uv.x, uv.y) * sign;
    let off = p - q;
    let across = off - normal * off.dot(normal);
    // The unit tangent of a lane at the parameter `at` in the direction of the loop; none where it has no direction.
    let tangent = |lane: &SideLane<'_>, at: f64| {
        let direction = lane.curve.derivatives(at, 1).at(1).normalized()?;
        Some(if lane.along { direction } else { -direction })
    };
    // The side of p across a lane of that tangent: its distance from the lane along the direction into the face.
    let left_of = |tangent: Option<Vec3>| match tangent {
        Some(tangent) => match classify(across.dot(normal.cross(tangent)), tol + lane.tol) {
            Comparison::Greater => Ordering::Greater,
            Comparison::Less => Ordering::Less,
            Comparison::Within => Ordering::Equal,
        },
        None => Ordering::Equal,
    };
    let n = lanes.len();
    let at_end = |part: f64| match compare_parameters(t, lane.at(part)) {
        Comparison::Within => true,
        Comparison::Less | Comparison::Greater => false,
    };
    let corner = if at_end(1.0) {
        Some((k, (k + 1) % n))
    } else if at_end(0.0) {
        Some(((k + n - 1) % n, k))
    } else {
        None
    };
    let Some((before, after)) = corner.filter(|(before, after)| before != after) else {
        return left_of(tangent(lane, t));
    };
    let (incoming, outgoing) = (
        tangent(&lanes[before], lanes[before].at(1.0)),
        tangent(&lanes[after], lanes[after].at(0.0)),
    );
    let (a, b) = (left_of(incoming), left_of(outgoing));
    // A lane on whose line p lies tells no side: p lies on its extension beyond the corner, and the other lane
    // decides. On the lines of both, p lies on the loop at the corner.
    if let (Ordering::Equal, side) | (side, Ordering::Equal) = (a, b) {
        return side;
    }
    let inside = |side: Ordering| side == Ordering::Greater;
    // The sine of the turn of the loop at the corner, against the angular resolution.
    let turn = match (incoming, outgoing) {
        (Some(incoming), Some(outgoing)) => classify(incoming.cross(outgoing).dot(normal), ANGULAR_RESOLUTION),
        _ => Comparison::Within,
    };
    let on_the_face = match turn {
        Comparison::Greater => inside(a) && inside(b),
        Comparison::Less => inside(a) || inside(b),
        Comparison::Within => inside(a),
    };
    if on_the_face { Ordering::Greater } else { Ordering::Less }
}

/// How the loops of a face lie to each other on its image ([`loop_sides`]).
#[derive(Clone, Debug, PartialEq, Eq)]
pub(super) enum LoopSides {
    /// Every point of a loop lies on the side of every other loop it lay on before: the loops bound the region of the
    /// face on its image.
    Kept,
    /// No point does: each lies on the other side of the other loop, or on it within the tolerances, and no lane of a
    /// loop crosses a lane of another ([`lanes_cross`]). The loops have passed each other everywhere, and the face
    /// keeps no region ([`super::gap`]). So does a lens whose two rings of a met pair both bound nothing of it.
    Passed,
    /// Some points do and some do not: the loops cross, and the face keeps a region they do not bound.
    Cross,
    /// The face keeps a region, and these rings of met pairs bound nothing of it: they drop out of it.
    Drops(Vec<EdgeId>),
    /// Both rings of a met pair around a lens-shaped hole bound the face: it would be in two parts, and the gap is not
    /// closed. The failure that showed the pair.
    Unclosed(SkinError),
}

/// The part of a lane at which the side of an old arc of a met pair is read: its middle, away from the two vertices
/// that met, which lie on the other arc.
const ARC_MIDDLE: f64 = 0.5;

/// How the loops of `face` lie to each other in `plan` ([`LoopSides`]), around its gaps
/// ([`Gaps::loops_of`](super::gap::Gaps::loops_of)); the edges of a gap are no lanes, a lane of a ring drawn into
/// another ([`Gaps::kept_of`](super::gap::Gaps::kept_of)) lies on the new curve of that one, and the rings of met pairs
/// in `empty` have no new curve.
///
/// The two rings of each loop of the face between a met pair are read by the rule of a met pair ([`ring_pair`]):
///
/// | Before, the sides lay | ring a | ring b | The face |
/// |---|---|---|---|
/// | on the face's side of each other (lens) | bounds | bounds | keeps both: [`LoopSides::Kept`] |
/// | lens | bounds | does not | keeps a: [`LoopSides::Drops`] b |
/// | lens | does not | does not | keeps no region: [`LoopSides::Passed`] |
/// | away from the face (around a hole) | does not | bounds | keeps b: [`LoopSides::Drops`] a |
/// | around a hole | does not | does not | covers the hole: [`LoopSides::Drops`] both |
/// | around a hole | bounds | bounds | [`LoopSides::Unclosed`] |
/// | a ring read neither way, or a loop that winds around the surface along a direction no pole closes (no lens, no hole) | | | [`LoopSides::Cross`] |
///
/// Its other loops and the rings it keeps then have to keep their sides of each other, else [`LoopSides::Cross`].
///
/// Opposite windings that keep separate strips on the same Surface keep their sides ([`FacePlan::separate_strips`]).
/// Otherwise every point at [`LOOP_PLACES`] of each lane of one loop against every other loop ([`side_of`]),
/// on the offset and on the face, each against the tolerance of its own edge and that of the nearest lane of the other
/// loop. Where no point has kept its side, the loops have passed each other only if they do not cross between those
/// points either: the new curves of the lanes of different loops are intersected ([`lanes_cross`]), and a crossing is
/// [`LoopSides::Cross`]. Where every point has kept its side, a crossing between the points is not seen here. Before
/// that every loop that keeps all its lanes against itself: it turns around what it encloses in the parameter plane as
/// it did ([`turn_of`]); one that turns the other way bounds what was not the face (an edge on the other arc of a
/// closed branch between its ends), and the loops cross. A ring of a met pair has no turn of its own before.
///
/// # Preconditions
/// The face is one of `plan`; every lane of it that is no edge of the gaps lies on a new edge of the plan or on a
/// ring of `empty`.
///
/// # Cost
/// For a face of k loops of n lanes, O(k · n²) projections onto curves, and per lane a search of the edges of the plan
/// for its new curve and [`TURN_PARTS`] evaluations of its old and of its new curve in the parameter plane; for a
/// face of one loop only the latter. For a face none of whose points has kept its side, an intersection of two curves
/// per pair of lanes of different loops; per met pair [`EDGE_PLACES`] projections per ring and, where a ring bounds
/// nothing, one intersection of the two rings.
pub(super) fn loop_sides<'w>(
    face: FaceRef<'w>,
    plan: &Plan,
    index: &BTreeMap<FaceId, usize>,
    empty: &BTreeSet<EdgeId>,
) -> LoopSides {
    let gaps = &plan.gaps;
    let face_plan = &plan.faces[index[&face.id()]].1;
    let along = |direction: Direction| direction == Direction::Along;
    // A lane on its new edge, the one whose plan holds the lane; none for an empty ring.
    let new_lane = |lane: LaneRef<'_>| {
        let at = plan
            .edges
            .iter()
            .position(|(_, edge)| edge.lanes.iter().any(|(id, _)| *id == lane.id()))?;
        let (image, edge) = &plan.edges[at];
        let pcurve = &edge
            .lanes
            .iter()
            .find(|(id, _)| *id == lane.id())
            .expect("every lane of the faces of the plan has its curve")
            .1;
        Some(SideLane {
            curve: &edge.curve,
            pcurve,
            range: plan.ranges[at],
            along: along(new_direction(lane, *image, edge)),
            tol: edge.tol,
        })
    };
    // The loops around the gaps, without the edges of the gaps: they are no lanes of the loops, old or new.
    let all_loops = gaps.loops_of(face);
    let loops: Vec<Vec<LaneRef<'_>>> = all_loops
        .iter()
        .map(|lanes| {
            lanes
                .iter()
                .copied()
                .filter(|lane| !gaps.holds_edge(lane.edge().id()))
                .collect()
        })
        .filter(|lanes: &Vec<LaneRef<'_>>| !lanes.is_empty())
        .collect();
    // The rings of met pairs first: what they bound decides which of them the face keeps.
    let pairs = gaps.met_loops(face);
    let mut dropped: Vec<EdgeId> = Vec::new();
    for pair in &pairs {
        let cause = || {
            gaps.met_cause(pair[0].edge())
                .expect("a ring of a met pair has the cause of the pair")
        };
        let old = (*pair).map(SideLane::of);
        let new = (*pair).map(|lane| {
            if empty.contains(&lane.edge().id()) {
                None
            } else {
                Some(new_lane(lane).expect("a ring of a met pair that is not empty has a new edge"))
            }
        });
        // A loop that winds around the surface along a direction no pole closes bounds neither a lens nor a hole: its
        // corners are of no kind. Around a pole it bounds a disc, as one that does not wind.
        let (du, dv) = pair[0].r#loop().winding();
        let surface = face.surface();
        let winds = (du != 0 && !surface.is_closed_by_pole(ParameterAxis::U))
            || (dv != 0 && !surface.is_closed_by_pole(ParameterAxis::V));
        let Some((lens, bounds)) = ring_pair(face, face_plan, &old, &new).filter(|_| !winds) else {
            return LoopSides::Cross;
        };
        match (lens, bounds) {
            (true, [false, false]) => return LoopSides::Passed,
            (false, [true, true]) => return LoopSides::Unclosed(cause()),
            (_, bounds) => dropped.extend(
                bounds
                    .iter()
                    .zip(pair)
                    .filter(|(bounds, _)| !**bounds)
                    .map(|(_, lane)| lane.edge().id()),
            ),
        }
    }
    // What the face keeps: its other loops and the rings it keeps.
    let loops: Vec<Vec<LaneRef<'_>>> = loops
        .into_iter()
        .filter(|lanes| !lanes.iter().any(|lane| dropped.contains(&lane.edge().id())))
        .collect();
    if loops.iter().flatten().any(|lane| empty.contains(&lane.edge().id())) {
        return LoopSides::Cross;
    }
    let old: Vec<Vec<SideLane<'_>>> = loops
        .iter()
        .map(|lanes| lanes.iter().map(|&lane| SideLane::of(lane)).collect())
        .collect();
    let new: Vec<Vec<SideLane<'_>>> = loops
        .iter()
        .map(|lanes| {
            lanes
                .iter()
                .map(|&lane| new_lane(lane).expect("every lane of the faces of the plan lies on a new edge"))
                .collect()
        })
        .collect();
    let kept = |reading: LoopSides| {
        if dropped.is_empty() {
            reading
        } else {
            LoopSides::Drops(dropped.clone())
        }
    };
    // A loop that keeps all its lanes turns around what it encloses as it did, the other way where the image faces
    // the other side of its surface: one that turns against that bounds what was not the face.
    let whole = |k: usize| {
        loops.len() == all_loops.len()
            && loops[k].len() == all_loops[k].len()
            && !loops[k].iter().any(|lane| gaps.is_met_ring(lane.edge()))
    };
    if loops.len() == all_loops.len() {
        for k in 0..loops.len() {
            if !whole(k) {
                continue;
            }
            let (was, is) = (turn_of(&old[k], face.surface()), turn_of(&new[k], &face_plan.surface));
            let expected = if face.facing() == face_plan.facing {
                was
            } else {
                was.map(Ordering::reverse)
            };
            if was.is_some() && is.is_some() && is != expected {
                return LoopSides::Cross;
            }
        }
    }
    if loops.len() < 2 {
        return kept(LoopSides::Kept);
    }
    // The two rings of one met pair have been read against each other by their own rule.
    let pair_of = |lanes: &Vec<LaneRef<'_>>| match lanes[..] {
        [lane] => pairs
            .iter()
            .position(|pair| pair.iter().any(|ring| ring.id() == lane.id())),
        _ => None,
    };
    let of_pair: Vec<Option<usize>> = loops.iter().map(pair_of).collect();
    let read = |i: usize, j: usize| of_pair[i].is_none() || of_pair[i] != of_pair[j];
    let (some_kept, some_left) = sides_kept(face, face_plan, &old, &new, read, whole);
    match (some_kept, some_left, pairs.is_empty()) {
        (_, false, _) => kept(LoopSides::Kept),
        // Beside the rings of a met pair the face keeps, every loop keeps its side.
        (_, true, false) | (true, true, true) => LoopSides::Cross,
        (false, true, true) if lanes_cross(&new, &face_plan.surface) => LoopSides::Cross,
        (false, true, true) => LoopSides::Passed,
    }
}

/// Whether some places of the loops `old` of `face`, at [`LOOP_PLACES`] of each lane, lie on the side of another loop
/// on the face as they lie on the image `face_plan` of the face (`new`, lane by lane in the same order), and whether
/// some do not: the side of a place before against the other loop as it was, after against it as it is
/// ([`side_of`]). The places of a loop i are read against a loop j where `read`(i, j).
///
/// # Preconditions
/// `old` and `new` hold the same number of loops, each of the same number of lanes.
///
/// # Cost
/// For k loops of n lanes O(k · n²) projections onto curves.
fn sides_kept(
    face: FaceRef<'_>,
    face_plan: &FacePlan,
    old: &[Vec<SideLane<'_>>],
    new: &[Vec<SideLane<'_>>],
    read: impl Fn(usize, usize) -> bool,
    whole: impl Fn(usize) -> bool,
) -> (bool, bool) {
    let (sign, new_sign) = (face.facing().normal_sign(), face_plan.facing.normal_sign());
    let (mut kept, mut left) = (false, false);
    for i in 0..old.len() {
        for j in (0..old.len()).filter(|&j| j != i && read(i, j)) {
            if face.facing() == face_plan.facing
                && whole(i)
                && whole(j)
                && face_plan.separate_strips([&old[i], &old[j]], [&new[i], &new[j]])
            {
                kept = true;
                continue;
            }
            for (was, is) in old[j].iter().zip(&new[j]) {
                for &part in &LOOP_PLACES {
                    let before = side_of(&old[i], face.surface(), sign, was.curve.eval(was.at(part)), was.tol);
                    let after = side_of(
                        &new[i],
                        &face_plan.surface,
                        new_sign,
                        is.curve.eval(is.at(part)),
                        is.tol,
                    );
                    if before == after {
                        kept = true;
                    } else {
                        left = true;
                    }
                }
            }
        }
    }
    (kept, left)
}

/// Whether `face` lies between the two arcs `arcs` of a loop of it between two vertices, a lens, or around them, the
/// surface about a lens-shaped hole: whether the middle of each arc ([`ARC_MIDDLE`]) lies on the face's side of the
/// other, or each away from it ([`side_of`]). None where one lies so and the other not, which is no corner of one
/// kind, or a middle lies on the other arc within the tolerances.
///
/// # Cost
/// Two projections onto curves.
fn is_lens(face: FaceRef<'_>, arcs: &[SideLane<'_>; 2]) -> Option<bool> {
    let side = |own: usize| {
        let arc = &arcs[own];
        side_of(
            std::slice::from_ref(&arcs[1 - own]),
            face.surface(),
            face.facing().normal_sign(),
            arc.curve.eval(arc.at(ARC_MIDDLE)),
            arc.tol,
        )
    };
    match [side(0), side(1)] {
        [Ordering::Greater, Ordering::Greater] => Some(true),
        [Ordering::Less, Ordering::Less] => Some(false),
        _ => None,
    }
}

/// Whether one loop of `face` is a lens between the edges `edges` ([`is_lens`]): it has two lanes, one on each. None
/// where no loop has these two lanes, or it is told neither a lens nor a hole.
///
/// # Cost
/// O(lanes of the face) and that of [`is_lens`].
pub(super) fn is_lens_between(face: FaceRef<'_>, edges: [EdgeId; 2]) -> Option<bool> {
    let lanes = face.loops().find_map(|lane_loop| {
        let mut lanes = lane_loop.lanes();
        let (Some(a), Some(b), None) = (lanes.next(), lanes.next(), lanes.next()) else {
            return None;
        };
        let on = [a.edge().id(), b.edge().id()];
        (on == edges || on == [edges[1], edges[0]]).then_some([a, b])
    })?;
    is_lens(face, &lanes.map(SideLane::of))
}

/// The two rings of a loop of `face` between a met pair, read by the rule of a met pair: whether the face was the lens
/// between their old arcs `old` (each side lay on the face's side of the other) or the surface around a lens-shaped
/// hole (each lay away from it), and per ring whether it bounds the face on its image `face_plan`: where it lies on the
/// side of the other ring on which its arc lay before. The side before is that of the middle of the arc
/// ([`ARC_MIDDLE`]) against the other arc on the face; after, that of each place of the ring at [`EDGE_PLACES`] parts
/// of it against the other ring (`new`) on the image ([`side_of`]). An empty ring (none in `new`) bounds nothing, and
/// against it no place has changed side. A ring that bounds nothing is confirmed by the curves: where the two rings
/// cross ([`lanes_cross`]), they are read neither way.
///
/// None where a ring is read neither way: a place within the tolerances of the other ring, before or after; the two
/// arcs lay one on the face's side of the other and the other away from it; some places of a ring kept their side and
/// some changed it; or the rings cross.
///
/// # Cost
/// Two projections before, [`EDGE_PLACES`] projections per ring after; one intersection of two curves where a ring
/// bounds nothing.
fn ring_pair(
    face: FaceRef<'_>,
    face_plan: &FacePlan,
    old: &[SideLane<'_>; 2],
    new: &[Option<SideLane<'_>>; 2],
) -> Option<(bool, [bool; 2])> {
    let new_sign = face_plan.facing.normal_sign();
    let lens = is_lens(face, old)?;
    // Each arc lay on the face's side of the other around a lens, and away from it around a hole.
    let was = if lens { Ordering::Greater } else { Ordering::Less };
    let bounds = |own: usize| {
        let Some(ring) = &new[own] else {
            return Some(false);
        };
        let Some(other) = &new[1 - own] else {
            return Some(true);
        };
        let (mut kept, mut changed) = (false, false);
        for k in 0..EDGE_PLACES {
            let part = k as f64 / EDGE_PLACES as f64;
            let place = ring.curve.eval(ring.at(part));
            match side_of(
                std::slice::from_ref(other),
                &face_plan.surface,
                new_sign,
                place,
                ring.tol,
            ) {
                Ordering::Equal => return None,
                side if side == was => kept = true,
                Ordering::Less | Ordering::Greater => changed = true,
            }
        }
        match (kept, changed) {
            (true, false) => Some(true),
            (false, true) => Some(false),
            (true, true) | (false, false) => None,
        }
    };
    let read = [bounds(0)?, bounds(1)?];
    if let ([Some(a), Some(b)], false) = (new, read[0] && read[1])
        && lanes_cross(&[vec![*a], vec![*b]], &face_plan.surface)
    {
        return None;
    }
    Some((lens, read))
}

/// Whether a lane of one of the loops `loops` on `surface` crosses a lane of another ([`SideLane::crossings`]). Where
/// the lanes lie on each other, the loops do so within the tolerances. An intersection that fails counts as a
/// crossing: the loops are not known to have passed each other.
///
/// # Preconditions
/// The range of every lane ascends.
///
/// # Cost
/// An intersection of two curves per pair of lanes of different loops, up to the first that cross.
fn lanes_cross(loops: &[Vec<SideLane<'_>>], surface: &Surface) -> bool {
    loops.iter().enumerate().any(|(i, lanes)| {
        lanes.iter().any(|a| {
            loops[i + 1..]
                .iter()
                .flatten()
                .any(|b| a.crossings(b, surface).is_none_or(|points| !points.is_empty()))
        })
    })
}

#[cfg(test)]
mod tests {
    use pm_geometry::Frame;
    use pm_geometry::{Circle, Line, Plane};
    use pm_numerics::LINEAR_RESOLUTION;
    use std::f64::consts::TAU;
    use std::sync::LazyLock;

    use super::*;

    /// A lane along `curve` over `range`. Its curve in the parameter plane, which an intersection in space does not
    /// read, is none of it.
    fn lane_on(curve: &Curve, range: (f64, f64)) -> SideLane<'_> {
        static ANY: LazyLock<PCurve> = LazyLock::new(|| PCurve::Line2(pm_geometry::Line2::new(Vec2::ZERO, Vec2::X)));
        SideLane {
            curve,
            pcurve: &ANY,
            range,
            along: true,
            tol: LINEAR_RESOLUTION,
        }
    }

    /// The circle of the radius `radius` around (x, y, z) in a plane z = const.
    fn circle_at(centre: Vec3, radius: f64) -> Curve {
        Curve::Circle(Circle::new(
            Frame::new(centre, Vec3::Z, Vec3::X).expect("not parallel"),
            radius,
        ))
    }

    /// The plane z = 0.
    fn ground() -> Surface {
        Surface::Plane(Plane::new(
            Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel"),
        ))
    }

    #[test]
    fn two_lanes_cross_at_every_point_where_one_passes_to_the_other_side() {
        let plane = ground();
        let whole = (0.0, TAU);
        let ring = circle_at(Vec3::ZERO, 5.0);
        let chord = |y: f64| Curve::Line(Line::new(Vec3::new(-10.0, y, 0.0), Vec3::X));
        let sorted = |mut points: Vec<Vec3>| {
            points.sort_by(|a, b| a.x.total_cmp(&b.x));
            points
        };
        // A chord of a circle, at the height 3 of a radius 5.
        let at_three = chord(3.0);
        let found = lane_on(&ring, whole).crossings(&lane_on(&at_three, (0.0, 20.0)), &plane);
        let found = sorted(found.expect("closed forms"));
        assert_eq!(found.len(), 2);
        assert!(found[0].coincides(Vec3::new(-4.0, 3.0, 0.0), 1e-9), "{found:?}");
        assert!(found[1].coincides(Vec3::new(4.0, 3.0, 0.0), 1e-9), "{found:?}");
        // Over the half of the chord only the crossing on it, and the same the other way round.
        let half = lane_on(&at_three, (10.0, 20.0));
        for found in [
            lane_on(&ring, whole).crossings(&half, &plane),
            half.crossings(&lane_on(&ring, whole), &plane),
        ] {
            let found = found.expect("closed forms");
            assert_eq!(found.len(), 1);
            assert!(found[0].coincides(Vec3::new(4.0, 3.0, 0.0), 1e-9), "{found:?}");
        }
        // A chord as far from the circle as a hundred tolerances: two crossings 0.2 apart. A tangent crosses nothing.
        let low = chord(5.0 - 1e-3);
        let found = lane_on(&ring, whole).crossings(&lane_on(&low, (0.0, 20.0)), &plane);
        let found = sorted(found.expect("closed forms"));
        let half = pm_numerics::sqrt(25.0 - (5.0 - 1e-3) * (5.0 - 1e-3));
        assert_eq!(found.len(), 2);
        assert!(
            (found[1].x - half).abs() < 1e-9 && (found[0].x + half).abs() < 1e-9,
            "{found:?}"
        );
        let tangent = chord(5.0);
        let found = lane_on(&ring, whole).crossings(&lane_on(&tangent, (0.0, 20.0)), &plane);
        assert_eq!(found, Some(Vec::new()));
        // Lanes that lie on each other cross nowhere.
        let found = lane_on(&ring, whole).crossings(&lane_on(&ring, whole), &plane);
        assert_eq!(found, Some(Vec::new()));
    }

    #[test]
    fn two_lanes_of_a_curved_surface_cross_where_their_curves_do_in_space() {
        // A ring of a cylinder of radius 5 and a line along it, on the side of the ring and away from it.
        let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
        let cylinder = Surface::Cylinder(pm_geometry::Cylinder::new(frame, 5.0));
        let ring = circle_at(Vec3::new(0.0, 0.0, 2.0), 5.0);
        let along = Curve::Line(Line::new(Vec3::new(0.0, 5.0, 0.0), Vec3::Z));
        let ring = lane_on(&ring, (0.0, TAU));
        let found = ring
            .crossings(&lane_on(&along, (0.0, 4.0)), &cylinder)
            .expect("closed forms");
        assert_eq!(found.len(), 1);
        assert!(found[0].coincides(Vec3::new(0.0, 5.0, 2.0), 1e-9), "{found:?}");
        let found = ring.crossings(&lane_on(&along, (2.5, 4.0)), &cylinder);
        assert_eq!(found, Some(Vec::new()));
    }

    #[test]
    fn lanes_of_two_loops_cross_where_their_curves_cross_and_not_where_they_touch() {
        let plane = ground();
        let at = |x: f64| circle_at(Vec3::new(x, 0.0, 0.0), 1.0);
        let (ring, crossing, touching, away) = (&at(0.0), &at(1.5), &at(2.0), &at(3.0));
        let whole = (0.0, TAU);
        let lane = lane_on;
        let lanes_cross = |loops: &[Vec<SideLane<'_>>]| lanes_cross(loops, &plane);
        // Two rings that cross, twice; rings apart; rings that touch in one point; a ring on itself.
        assert!(lanes_cross(&[vec![lane(ring, whole)], vec![lane(crossing, whole)]]));
        assert!(!lanes_cross(&[vec![lane(ring, whole)], vec![lane(away, whole)]]));
        assert!(!lanes_cross(&[vec![lane(ring, whole)], vec![lane(touching, whole)]]));
        assert!(!lanes_cross(&[vec![lane(ring, whole)], vec![lane(ring, whole)]]));
        // The other loop in two lanes: the crossings lie on the second, at the angles ±acos(−0.75) of its circle; an
        // arc that ends before them crosses nothing.
        assert!(lanes_cross(&[
            vec![lane(ring, whole)],
            vec![lane(crossing, (0.0, 2.0)), lane(crossing, (2.0, TAU))]
        ]));
        assert!(!lanes_cross(&[
            vec![lane(ring, whole)],
            vec![lane(crossing, (0.0, 2.0))]
        ]));
        // Lanes of one loop are not asked against each other, and one loop alone crosses nothing.
        assert!(!lanes_cross(&[vec![lane(ring, whole), lane(crossing, whole)]]));
        assert!(!lanes_cross(&[]));
    }

    /// The way the loop along the straight chords between `corners`, each run from its corner to the next and the
    /// last one back to the first, turns on `surface`. A corner given as a pair lets the chord that ends there end at
    /// its first place and the next begin at its second: a curve moved by a period, or the two places of a pole.
    fn turn_along(surface: &Surface, corners: &[(Vec2, Vec2)]) -> Option<Ordering> {
        let curve = Curve::Line(Line::new(Vec3::ZERO, Vec3::X));
        let chords: Vec<PCurve> = (0..corners.len())
            .map(|k| {
                let (from, to) = (corners[k].1, corners[(k + 1) % corners.len()].0);
                PCurve::Line2(pm_geometry::Line2::new(from, to - from))
            })
            .collect();
        let lanes: Vec<SideLane<'_>> = chords
            .iter()
            .map(|pcurve| SideLane {
                curve: &curve,
                pcurve,
                range: (0.0, 1.0),
                along: true,
                tol: LINEAR_RESOLUTION,
            })
            .collect();
        turn_of(&lanes, surface)
    }

    #[test]
    fn a_loop_turns_the_way_it_runs_around_what_it_encloses() {
        let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
        let plane = Surface::Plane(Plane::new(frame));
        let at = |u: f64, v: f64| (Vec2::new(u, v), Vec2::new(u, v));
        let square = [at(0.0, 0.0), at(1.0, 0.0), at(1.0, 1.0), at(0.0, 1.0)];
        assert_eq!(turn_along(&plane, &square), Some(Ordering::Greater));
        let backward: Vec<_> = square.iter().rev().copied().collect();
        assert_eq!(turn_along(&plane, &backward), Some(Ordering::Less));
        // A loop that encloses no area has no turn.
        assert_eq!(turn_along(&plane, &[at(0.0, 0.0), at(1.0, 0.0)]), None);
    }

    #[test]
    fn the_turn_of_a_loop_does_not_depend_on_the_period_its_curves_lie_in() {
        // The same square on a cylinder, its second chord one period on: the special case against the general one.
        let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
        let cylinder = Surface::Cylinder(pm_geometry::Cylinder::new(frame, 10.0));
        let at = |u: f64, v: f64| (Vec2::new(u, v), Vec2::new(u, v));
        let on = |turns: f64| (Vec2::new(1.0, 0.0), Vec2::new(1.0 + turns * TAU, 0.0));
        let back = |turns: f64| (Vec2::new(1.0 + turns * TAU, 1.0), Vec2::new(1.0, 1.0));
        let general = turn_along(&cylinder, &[at(0.0, 0.0), on(0.0), back(0.0), at(0.0, 1.0)]);
        assert_eq!(general, Some(Ordering::Greater));
        assert_eq!(
            turn_along(&cylinder, &[at(0.0, 0.0), on(1.0), back(1.0), at(0.0, 1.0)]),
            general
        );
        // A loop once around the cylinder encloses nothing.
        let around = [(Vec2::new(TAU, 0.0), Vec2::new(0.0, 0.0)), at(TAU / 2.0, 0.0)];
        assert_eq!(turn_along(&cylinder, &around), None);
    }

    #[test]
    fn a_loop_through_a_pole_runs_along_the_side_of_the_parameter_plane_there() {
        // A triangle on a sphere: along the equator, up a meridian to the north pole, down another. At the pole the
        // loop goes from one meridian to the other without an edge, along the side v = π/2.
        let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
        let sphere = Surface::Sphere(pm_geometry::Sphere::new(frame, 10.0));
        let at = |u: f64, v: f64| (Vec2::new(u, v), Vec2::new(u, v));
        let pole = (Vec2::new(1.0, TAU / 4.0), Vec2::new(0.0, TAU / 4.0));
        assert_eq!(
            turn_along(&sphere, &[at(0.0, 0.0), at(1.0, 0.0), pole]),
            Some(Ordering::Greater)
        );
    }

    #[test]
    fn a_point_on_the_line_of_a_lane_beyond_a_corner_lies_on_the_side_the_other_lane_tells() {
        // A lane of 10 along the line `curve`, with its curve `pcurve` in the plane, in its direction.
        fn side_lane((curve, pcurve): &(Curve, PCurve)) -> SideLane<'_> {
            SideLane {
                curve,
                pcurve,
                range: (0.0, 10.0),
                along: true,
                tol: LINEAR_RESOLUTION,
            }
        }
        // A face on the plane z = 0, facing +z, with a corner of its loop at the origin: the lane before it arrives
        // along +x, the face to its left (+y). The lane after it leaves along −y (a turn away from the face: the
        // face covers three quarters around the corner) or along +y (a turn towards it: one quarter).
        let plane = Surface::Plane(Plane::new(
            Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel"),
        ));
        let flat = |v: Vec3| Vec2::new(v.x, v.y);
        let lane = |start: Vec3, direction: Vec3| {
            (
                Curve::Line(Line::new(start, direction)),
                PCurve::Line2(pm_geometry::Line2::new(flat(start), flat(direction))),
            )
        };
        let before = lane(Vec3::new(-10.0, 0.0, 0.0), Vec3::X);
        let side = |after: Vec3, p: Vec3| {
            let after = lane(Vec3::ZERO, after);
            side_of(
                &[side_lane(&before), side_lane(&after)],
                &plane,
                1.0,
                p,
                LINEAR_RESOLUTION,
            )
        };
        // The points beside a line, off it by far more than the tolerances, by the corner as both lanes tell it or
        // inside the lane before it.
        let beside = 0.1;
        for (after, inside) in [(-Vec3::Y, Ordering::Greater), (Vec3::Y, Ordering::Less)] {
            // On the line of the lane after the corner, behind it, and on the line of the lane before it, ahead of
            // it: each reads as the points beside it on both sides.
            for (on, across) in [(-after * 5.0, Vec3::X), (Vec3::X * 5.0, Vec3::Y)] {
                assert_eq!(side(after, on), inside, "on a line, the corner turning to {after:?}");
                for off in [beside, -beside] {
                    assert_eq!(
                        side(after, on + across * off),
                        inside,
                        "beside the line, the corner turning to {after:?}"
                    );
                }
            }
            // At the corner itself the point lies on the loop.
            let at = Vec3::new(LINEAR_RESOLUTION, LINEAR_RESOLUTION, 0.0) * 0.5;
            assert_eq!(side(after, at), Ordering::Equal, "at the corner turning to {after:?}");
        }
    }
}
