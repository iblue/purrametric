//! What hangs together in a sketch: the points that the entities on them connect.
//!
//! An entity holds its points together, with two exceptions. The step of a pattern connects none: it keeps its
//! direction where the seed it starts at turns. And a spline bends: where its one end stays, only the half next to the
//! other one goes along with that ([`EntityGeometry::halves`]). The legs of a spline connect nothing the spline does
//! not.

use std::collections::{BTreeMap, BTreeSet, VecDeque};

use crate::entity::{Entity, EntityGeometry};
use crate::id::{EntityId, SketchPointId};
use crate::sketch::Sketch;

/// Which points of a sketch hang together.
pub(crate) struct Hanging<'a> {
    sketch: &'a Sketch,
    /// The entities that connect a point, for every point that has some.
    on: BTreeMap<SketchPointId, Vec<EntityId>>,
}

impl<'a> Hanging<'a> {
    /// The connections of `sketch`.
    ///
    /// # Cost
    /// O(points of the entities · log points + entities · patterns).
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
            if !sketch.is_step(id) && !is_leg(entity) {
                for point in entity.geometry.points() {
                    on.entry(point).or_default().push(id);
                }
            }
        }
        Hanging { sketch, on }
    }

    /// The entities that connect `point` with others, ascending.
    pub fn on(&self, point: SketchPointId) -> &[EntityId] {
        self.on.get(&point).map_or(&[], Vec::as_slice)
    }

    /// The points of `entity` that go along with `point`: all, but of a spline whose other end `stays` the half next to
    /// `point`.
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
            _ => geometry.points(),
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
    /// points.
    ///
    /// # Cost
    /// O(log points) per point of every entity.
    pub fn groups(&self) -> Vec<BTreeSet<SketchPointId>> {
        let mut seen: BTreeSet<SketchPointId> = BTreeSet::new();
        let mut groups = Vec::new();
        for (point, _) in self.sketch.points() {
            if !seen.contains(&point) {
                let group = self.with([point], |_, _| true, |_| false);
                seen.extend(&group);
                groups.push(group);
            }
        }
        groups
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::entity::ControlPointSplineEntity;
    use crate::test_support::{empty, entity, line, point};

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
        let expected = [
            vec![s.origin()],
            vec![points[0], points[6]],
            vec![points[1], points[2], points[4], points[5]],
            vec![points[3]],
        ];
        assert_eq!(hanging.groups(), expected.map(BTreeSet::from_iter));
        assert_eq!(hanging.on(points[4]).len(), 2);
        assert!(hanging.on(points[3]).is_empty());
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
        assert_eq!(hanging.groups().len(), 2, "the origin and the rest");
    }
}
