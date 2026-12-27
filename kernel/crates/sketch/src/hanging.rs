//! What hangs together in a sketch: the points that the entities on them connect.
//!
//! An entity holds its points together, with three exceptions. One that a derivation yields connects none: the model
//! puts each of its points in its place, whatever the others do, so what hangs on two corners of a face does not hang
//! together by the edge between them. The step of a pattern connects none: it keeps its direction where the seed it
//! starts at turns. And a spline bends: where its one end stays, only the half next to the other one goes along with
//! that ([`EntityGeometry::halves`]). The legs of a spline connect nothing the spline does not.
//!
//! The sharp corner a chamfer or a fillet left behind is a point of its segments still: it lies on their curves beyond
//! the ends they were cut back to ([`Sketch::cut_corners`]) and connects as those do.

use std::collections::{BTreeMap, BTreeSet, VecDeque};

use crate::cut_corner::CutCorner;
use crate::entity::{Entity, EntityGeometry};
use crate::id::{EntityId, SketchPointId};
use crate::sketch::Sketch;

/// Which points of a sketch hang together.
#[derive(Clone)]
pub(crate) struct Hanging<'a> {
    sketch: &'a Sketch,
    /// The entities that connect a point, for every point that has some.
    on: BTreeMap<SketchPointId, Vec<EntityId>>,
    /// The sharp corners of the segments that were cut back.
    corners: BTreeMap<EntityId, Vec<SketchPointId>>,
}

/// Points that hang together ([`Hanging::groups`]).
#[derive(Debug, PartialEq)]
pub(crate) struct HangingGroup {
    /// The points, at least one.
    pub points: BTreeSet<SketchPointId>,
    /// The points at which the group ends: an entity connects each with one of `points`. Another group may end there as
    /// well.
    pub held_at: BTreeSet<SketchPointId>,
}

impl<'a> Hanging<'a> {
    /// The connections of `sketch`.
    ///
    /// # Cost
    /// O(points of the entities · log points + entities · patterns), and that of [`Sketch::cut_corners`].
    pub fn of(sketch: &'a Sketch) -> Hanging<'a> {
        let pair = |a: SketchPointId, b: SketchPointId| (a.min(b), a.max(b));
        let pairs = sketch.entities().flat_map(|(_, entity)| entity.geometry.leg_pairs());
        let legs: BTreeSet<(SketchPointId, SketchPointId)> = pairs.map(|[a, b]| pair(a, b)).collect();
        let is_leg = |entity: &Entity| match &entity.geometry {
            EntityGeometry::Line(line) => entity.construction && legs.contains(&pair(line.start, line.end)),
            _ => false,
        };
        let mut on: BTreeMap<SketchPointId, Vec<EntityId>> = BTreeMap::new();
        for (id, entity) in sketch.entities() {
            if !entity.is_derived() && !sketch.is_step(id) && !is_leg(entity) {
                for point in entity.geometry.points() {
                    on.entry(point).or_default().push(id);
                }
            }
        }
        let mut corners: BTreeMap<EntityId, Vec<SketchPointId>> = BTreeMap::new();
        for (corner, segment) in sketch.cut_corners().iter().flat_map(CutCorner::on_segments) {
            let connecting = on.entry(corner).or_default();
            if let Err(at) = connecting.binary_search(&segment) {
                connecting.insert(at, segment);
                corners.entry(segment).or_default().push(corner);
            }
        }
        Hanging { sketch, on, corners }
    }

    /// The entities that connect `point` with others, ascending.
    pub fn on(&self, point: SketchPointId) -> &[EntityId] {
        self.on.get(&point).map_or(&[], Vec::as_slice)
    }

    /// The points of `entity` that go along with `point`: all, with the sharp corners it was cut back from, but of a
    /// spline whose other end `stays` the half next to `point`.
    ///
    /// # Cost
    /// O(points of the entity).
    pub fn along_with(
        &self,
        entity: EntityId,
        point: SketchPointId,
        stays: impl Fn(SketchPointId) -> bool,
    ) -> Vec<SketchPointId> {
        let geometry = &self.sketch.entity(entity).geometry;
        match geometry.halves() {
            Some([a, b]) if a.contains(&point) != b.contains(&point) => {
                let (near, far) = if a.contains(&point) { (a, b) } else { (b, a) };
                if stays(far[0]) { near } else { geometry.points() }
            }
            _ => {
                let corners = self.corners.get(&entity).into_iter().flatten();
                geometry.points().into_iter().chain(corners.copied()).collect()
            }
        }
    }

    /// The points that hang together with those of `from`, these included, through points that take part alone.
    ///
    /// # Parameters
    /// - `takes_part`: whether a point does, with the points reached before it. The points are reached in the order of
    ///   the number of entities from `from` to them.
    /// - `stays`: whether the end of a spline stays that is reached through none but this spline.
    ///
    /// # Cost
    /// O(log points) per point of every entity reached.
    pub fn with(
        &self,
        from: impl IntoIterator<Item = SketchPointId>,
        takes_part: impl Fn(SketchPointId, &BTreeSet<SketchPointId>) -> bool,
        stays: impl Fn(SketchPointId) -> bool,
    ) -> BTreeSet<SketchPointId> {
        let mut reached = BTreeSet::new();
        let mut crossed: BTreeSet<EntityId> = BTreeSet::new();
        let mut next: VecDeque<SketchPointId> = from.into_iter().collect();
        while let Some(point) = next.pop_front() {
            if reached.contains(&point) || !takes_part(point, &reached) {
                continue;
            }
            reached.insert(point);
            for &entity in self.on(point) {
                if crossed.insert(entity) {
                    let stays = |end| !reached.contains(&end) && stays(end);
                    next.extend(self.along_with(entity, point, stays));
                }
            }
        }
        reached
    }

    /// The points of the sketch in groups that hang together, a point alone included, in the order of their first
    /// points. Every point but those at which the groups end is in one group.
    ///
    /// # Parameters
    /// - `ends`: whether the groups end at a point: what hangs together through such points alone is in groups of its
    ///   own.
    ///
    /// # Cost
    /// O(log points) per point of every entity.
    pub fn groups(&self, ends: impl Fn(SketchPointId) -> bool) -> Vec<HangingGroup> {
        let mut seen: BTreeSet<SketchPointId> = BTreeSet::new();
        let mut groups = Vec::new();
        for (point, _) in self.sketch.points() {
            if ends(point) || seen.contains(&point) {
                continue;
            }
            let points = self.with([point], |p, _| !ends(p), |_| false);
            let reached = points.iter().flat_map(|&p| {
                let entities = self.on(p).iter();
                entities.flat_map(move |&entity| self.along_with(entity, p, |_| false))
            });
            let held_at = reached.filter(|&p| ends(p)).collect();
            seen.extend(&points);
            groups.push(HangingGroup { points, held_at });
        }
        groups
    }
}

#[cfg(test)]
mod tests {
    use pm_numerics::Vec3;

    use super::*;
    use crate::chamfer::ChamferSize;
    use crate::constraint::GeometricConstraint;
    use crate::edit::SketchEdit;
    use crate::entity::ControlPointSplineEntity;
    use crate::test_support::{condition, empty, entity, line, named, point, with_model};

    /// Points at 0 to `count` − 1 along x.
    fn points(s: &mut Sketch, count: u32) -> Vec<SketchPointId> {
        (0..count).map(|i| point(s, f64::from(i), 0.0)).collect()
    }

    /// Seven points with the lines 4–1, 2–5, 5–4 and 0–6.
    fn chained() -> (Sketch, Vec<SketchPointId>) {
        let mut s = empty();
        let points = points(&mut s, 7);
        for (a, b) in [(4, 1), (2, 5), (5, 4), (0, 6)] {
            line(&mut s, points[a], points[b]);
        }
        (s, points)
    }

    #[test]
    fn points_hang_together_by_their_entities() {
        let (s, points) = chained();
        let hanging = Hanging::of(&s);
        let group = |points: &[SketchPointId], held_at: &[SketchPointId]| HangingGroup {
            points: points.iter().copied().collect(),
            held_at: held_at.iter().copied().collect(),
        };
        let expected = [
            group(&[s.origin()], &[]),
            group(&[points[0], points[6]], &[]),
            group(&[points[1], points[2], points[4], points[5]], &[]),
            group(&[points[3]], &[]),
        ];
        assert_eq!(hanging.groups(|_| false), expected);
        // The chain is 1–4–5–2: ended at 5 it falls into two groups that are held there, and 3 alone is in none.
        let ended = hanging.groups(|p| p == points[5] || p == points[3]);
        let expected = [
            group(&[s.origin()], &[]),
            group(&[points[0], points[6]], &[]),
            group(&[points[1], points[4]], &[points[5]]),
            group(&[points[2]], &[points[5]]),
        ];
        assert_eq!(ended, expected);
        assert_eq!(hanging.on(points[4]).len(), 2);
        assert!(hanging.on(points[3]).is_empty());
    }

    #[test]
    fn an_edge_of_the_model_connects_nothing() {
        // A line on either end of the edge.
        let (mut s, taken) = with_model(&[(1, Vec3::ZERO, Vec3::X * 10.0)]);
        let edge = s.entity(taken[0]).geometry.line().clone();
        let far = points(&mut s, 2);
        let lines = [(edge.start, far[0]), (edge.end, far[1])].map(|(a, b)| line(&mut s, a, b));
        let hanging = Hanging::of(&s);
        assert_eq!(hanging.on(edge.start), &lines[..1]);
        let all = |p| hanging.with([p], |_, _| true, |_| false);
        assert_eq!(all(edge.start), BTreeSet::from([edge.start, far[0]]));
        assert_eq!(all(edge.end), BTreeSet::from([edge.end, far[1]]));
    }

    #[test]
    fn what_hangs_with_a_point_ends_at_the_points_that_take_no_part() {
        let (s, points) = chained();
        let hanging = Hanging::of(&s);
        // The chain is 1–4–5–2: without 5 it ends at 4, and nothing hangs with a point that takes no part.
        let without = |p: SketchPointId, _: &BTreeSet<SketchPointId>| p != points[5];
        let from_the_end = hanging.with([points[1]], without, |_| false);
        assert_eq!(from_the_end, BTreeSet::from([points[1], points[4]]));
        assert!(hanging.with([points[5]], without, |_| false).is_empty());
        // From the end 1 on the points are reached one after the other: at most two of them.
        let first_two = hanging.with([points[1]], |_, reached| reached.len() < 2, |_| false);
        assert_eq!(first_two, BTreeSet::from([points[1], points[4]]));
    }

    #[test]
    fn the_sharp_corner_a_chamfer_left_hangs_together_with_its_segments() {
        let mut s = empty();
        let [corner, right, up, beside] =
            [(0.0, 0.0), (20.0, 0.0), (0.0, 20.0), (-5.0, 0.0)].map(|(x, y)| point(&mut s, x, y));
        let segments = [right, up].map(|far| line(&mut s, corner, far));
        let cut = SketchEdit::Chamfer {
            corner: named(&s.point(corner).name),
            first: named(&s.entity(segments[0]).name),
            size: ChamferSize::Equal { distance: 2.0 },
        };
        // A point the user puts on the extension of a line is none of the line.
        let on_the_extension = condition(GeometricConstraint::PointOnCurve {
            point: named(&s.point(beside).name),
            curve: named(&s.entity(segments[0]).name),
        });
        let (s, _) = s.edit(&[cut, on_the_extension]).expect("the corner is cut");
        let hanging = Hanging::of(&s);
        assert_eq!(hanging.on(corner), segments);
        let ends = segments.map(|segment| s.entity(segment).geometry.line().start);
        let all = BTreeSet::from([corner, right, up, ends[0], ends[1]]);
        assert_eq!(hanging.with([corner], |_, _| true, |_| false), all);
        assert_eq!(hanging.with([up], |_, _| true, |_| false), all);
        assert!(hanging.on(beside).is_empty());
    }

    #[test]
    fn a_spline_whose_other_end_stays_goes_along_by_half_and_its_legs_connect_nothing_more() {
        let mut s = empty();
        let points = points(&mut s, 7);
        let spline = entity(
            &mut s,
            EntityGeometry::ControlPointSpline(ControlPointSplineEntity {
                points: points[..6].to_vec(),
                degree: 3,
                closed: false,
                knots: None,
            }),
        );
        for pair in points[..6].windows(2) {
            s.insert_leg([pair[0], pair[1]]);
        }
        line(&mut s, points[1], points[6]);
        let hanging = Hanging::of(&s);
        let set = |indices: &[usize]| indices.iter().map(|&i| points[i]).collect::<BTreeSet<_>>();
        let stays = |p: SketchPointId| p == points[5];
        assert_eq!(hanging.along_with(spline, points[1], stays), points[..3]);
        assert_eq!(hanging.along_with(spline, points[4], stays), points[..6]);
        assert_eq!(hanging.with([points[0]], |_, _| true, stays), set(&[0, 1, 2, 6]));
        assert_eq!(
            hanging.with([points[0]], |_, _| true, |_| false),
            set(&[0, 1, 2, 3, 4, 5, 6])
        );
        // An end that stays where the spline is all there is to it goes along where it is reached otherwise.
        assert_eq!(
            hanging.with([points[5], points[0]], |_, _| true, stays),
            set(&[0, 1, 2, 3, 4, 5, 6])
        );
        assert_eq!(hanging.groups(|_| false).len(), 2, "the origin and the rest");
    }
}
