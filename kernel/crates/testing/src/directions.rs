//! The check that a feature keeps the direction of the Edges it keeps.
//!
//! An Edge has a direction, that of its Curve, and what a later feature builds on the Edge may depend on it: the two
//! lengths of a chamfer lie to the left and to the right of the first Edge of its set. So a feature keeps the direction
//! of every Edge it keeps, whatever it does to the Curve. One that turned an Edge around would swap what is built on it
//! without a failure.
//!
//! Which Edge of the state before is an Edge of the state after is told by their name, and which way it runs by the
//! Faces beside it: a Lane has its Face on the left, so an Edge that keeps its direction keeps that of its Lane on
//! every Face that stays. A Face can also be turned over with all its Lanes while its Edges stay (the outside of the
//! tool of a cut becomes the wall of the pocket); so an Edge counts as turned only where its Curve runs the other way
//! too.
//!
//! A rim, an Edge with one Face, has the name of that Face alone: a trim that cuts it away leaves another rim, along
//! the tool, under the same name. So a rim counts as the Edge before only where it passes through its place.

use pm_face_algorithms::prelude::*;
use pm_geometry::CurveEval;
use pm_naming::Name;
use pm_numerics::Comparison;
use pm_topology::{Direction, EdgeRef};

/// The Edges `after` that run the other way than the Edge of their name in `before`: the names of those with a Lane of
/// the other direction on a Face that has one name in both, and with a tangent against that of the old Edge beside its
/// middle; in the order of `after`. An Edge whose name is not that of exactly one Edge before is none of them, nor one
/// without a Face that stays, nor an Edge with one Face that lies elsewhere than before; of a Face an Edge lies on
/// twice (the seam of a closed wall), nothing is told.
///
/// # Preconditions
/// The Edges have names, as those of every finished state do.
///
/// # Cost
/// O(E log E) comparisons of names for the E Edges of both; per Edge with a turned Lane a projection.
pub(crate) fn turned_edges<'w>(
    before: impl Iterator<Item = EdgeRef<'w>>,
    after: impl Iterator<Item = EdgeRef<'w>>,
) -> Vec<&'w Name> {
    let named = |edge: EdgeRef<'w>| (edge.name().expect("an Edge of a finished state has a name"), edge);
    let mut known: Vec<(&Name, EdgeRef<'w>)> = before.map(named).collect();
    known.sort_by_key(|&(name, _)| name);
    after
        .map(named)
        .filter_map(|(name, edge)| {
            let first = known.partition_point(|&(other, _)| other < name);
            let mut same = known[first..].iter().take_while(|&&(other, _)| other == name);
            let (Some(&(_, was)), None) = (same.next(), same.next()) else {
                return None;
            };
            (has_turned_lane(was, edge) && runs_against(was, edge)).then_some(name)
        })
        .collect()
}

/// Whether a Lane of `edge` runs against the Lane of `was` on the Face of the same name, for a Face each of them lies
/// on once.
fn has_turned_lane(was: EdgeRef<'_>, edge: EdgeRef<'_>) -> bool {
    was.lanes().any(|lane| {
        let on = lane.face().name();
        direction_on(was, on)
            .zip(direction_on(edge, on))
            .is_some_and(|(old, new)| old != new)
    })
}

/// The direction of the one Lane of `edge` on a Face of the name `face`; none where it has no such Lane or several.
fn direction_on(edge: EdgeRef<'_>, face: &Name) -> Option<Direction> {
    let mut lanes = edge.lanes().filter(|lane| lane.face().name() == face);
    match (lanes.next(), lanes.next()) {
        (Some(lane), None) => Some(lane.direction()),
        _ => None,
    }
}

/// Whether the Curve of `edge` runs against that of `was`: its tangent where it passes nearest to the middle of the old
/// Edge, against the tangent there, by more than the tolerances of both over their size. An Edge that crosses the old
/// one at a right angle there runs neither way, nor one with one Face that does not pass through that middle: another
/// rim of its Face.
fn runs_against(was: EdgeRef<'_>, edge: EdgeRef<'_>) -> bool {
    let middle = was.curve().derivatives((was.t0() + was.t1()) / 2.0, 1);
    let (beside, _) = edge.project(middle.at(0));
    let tol = was.tolerance() + edge.tolerance();
    let is_rim = edge.lanes().count() == 1;
    if is_rim && !edge.curve().eval(beside).coincides(middle.at(0), tol) {
        return false;
    }
    let tangents = [middle.at(1), edge.curve().derivatives(beside, 1).at(1)].map(|t| t.normalized());
    let [Some(old), Some(new)] = tangents else {
        return false;
    };
    let size = was.space_box().union(&edge.space_box()).diagonal();
    match old.side_within(new, size, tol) {
        Comparison::Less => true,
        Comparison::Within | Comparison::Greater => false,
    }
}

#[cfg(test)]
mod tests {
    use pm_geometric_algorithms::prelude::*;
    use pm_geometry::{Curve, Frame, Line, Plane, Surface};
    use pm_naming::{FIRST_NUMBER, Token};
    use pm_numerics::Vec3;
    use pm_topology::{BodyKind, Facing, LaneSpec, LoopSpec, World};

    use super::*;

    /// The side of the square of [`square`].
    const SIDE: f64 = 10.0;

    /// The name of the Edge `k` of the square, or of its Faces and its Body for the numbers after them.
    fn name(k: usize) -> Name {
        Name::numbered(
            None,
            Token::Side,
            FIRST_NUMBER + u32::try_from(k).expect("a small number"),
        )
    }

    /// A square in the plane z = 0 moved by `by`, its Edges running around it but for those in `against`, its normal up
    /// or, `turned_over`, down: a sheet, whose Edges are rims, or, `closed`, with a second Face on it that has all its
    /// Edges too and the normal down.
    fn square(by: Vec3, against: &[usize], turned_over: bool, closed: bool) -> World {
        let mut world = World::new();
        let body = world.add_body(BodyKind::Sheet, name(6));
        let shell = world.add_shell(body);
        let corners = [Vec3::ZERO, Vec3::X * SIDE, (Vec3::X + Vec3::Y) * SIDE, Vec3::Y * SIDE].map(|p| p + by);
        let vertices = corners.map(|p| world.add_vertex(p, None, None));
        let plane = Plane::new(Frame::new(by, Vec3::Z, Vec3::X).expect("a frame"));
        let mut lanes: Vec<LaneSpec> = (0..4)
            .map(|k| {
                let next = (k + 1) % 4;
                let along = !against.contains(&k);
                let (from, to) = if along { (k, next) } else { (next, k) };
                let direction = (corners[to] - corners[from])
                    .normalized()
                    .expect("a side has a direction");
                let curve = Curve::Line(Line::new(corners[from], direction));
                let pcurve = curve.on_plane(&plane, 0.0, SIDE).0;
                let edge = world.add_edge(curve, 0.0, SIDE, Some(vertices[from]), Some(vertices[to]), None, None);
                world.edge_mut(edge).set_name(name(k));
                LaneSpec {
                    edge,
                    direction: if along { Direction::Along } else { Direction::Against },
                    pcurve,
                }
            })
            .collect();
        let mut facing = Facing::Outward;
        if turned_over {
            lanes = LoopSpec { lanes }.reversed().lanes;
            facing = facing.reversed();
        }
        let around = LoopSpec { lanes };
        let sides = [(facing, around.clone()), (facing.reversed(), around.reversed())];
        for (k, (facing, around)) in sides.into_iter().take(if closed { 2 } else { 1 }).enumerate() {
            world.add_face(shell, Surface::Plane(plane), facing, name(4 + k), None, vec![around]);
        }
        world
    }

    /// The numbers of the Edges that are turned from one square to the other.
    fn turned(before: &World, after: &World) -> Vec<usize> {
        let [old, new] = [before, after].map(|world| world.edges().iter().map(|(id, _)| world.edge(id)));
        let found = turned_edges(old, new);
        (0..4).filter(|&k| found.contains(&&name(k))).collect()
    }

    #[test]
    fn an_edge_that_runs_the_other_way_is_found_also_where_it_moved() {
        let up = Vec3::new(0.0, 0.0, 3.0);
        let before = square(Vec3::ZERO, &[], false, true);
        for (by, against) in [
            (Vec3::ZERO, vec![]),
            (Vec3::ZERO, vec![2]),
            (up, vec![]),
            (up, vec![0, 3]),
        ] {
            assert_eq!(
                turned(&before, &square(by, &against, false, true)),
                against,
                "moved by {by:?}"
            );
        }
        assert_eq!(
            turned(&square(Vec3::ZERO, &[1], false, true), &square(up, &[1], false, true)),
            Vec::<usize>::new()
        );
    }

    #[test]
    fn a_rim_elsewhere_is_another_edge_under_the_name_of_the_old_one() {
        let before = square(Vec3::ZERO, &[], false, false);
        assert_eq!(turned(&before, &square(Vec3::ZERO, &[2], false, false)), vec![2]);
        // Moved along x by half its side: the sides along x still pass through their old middles, the others do not.
        let beside = Vec3::X * (SIDE / 2.0);
        assert_eq!(
            turned(&before, &square(beside, &[0, 1, 2, 3], false, false)),
            vec![0, 2]
        );
    }

    #[test]
    fn a_face_turned_over_turns_none_of_its_edges() {
        for closed in [false, true] {
            let before = square(Vec3::ZERO, &[], false, closed);
            let after = square(Vec3::ZERO, &[], true, closed);
            assert_eq!(turned(&before, &after), Vec::<usize>::new());
        }
    }
}
