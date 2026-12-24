//! The corners that were cut: that a solve leaves each segment on its side of the sharp corner.
//!
//! A fillet and a chamfer leave the sharp corner behind as a point on the curves of both segments, beyond their ends
//! ([`crate::corner`]). What they hold (the point on the curves, the distances of a chamfer from it, the tangencies of
//! a fillet) holds as well with a segment on the other side of the corner: then the chamfer or the Arc lies outside the
//! corner, and the segment runs through it. A solve takes the closest solution, and where the corner or the far end of
//! a segment goes past the other, the closest one may be such.
//!
//! So a solution is compared with the sketch before the change. Where a segment left its side, the sketch is solved
//! once more from a start in which the corner is cut anew where the solution has it, by as much as the solution cuts
//! off: towards the far ends where the change found them or, if that does not help, where the solution has them.

use std::collections::BTreeMap;
use std::f64::consts::TAU;

use pm_geometric_algorithms::GeometricAlgorithmsCurve;
use pm_geometry::{Circle, Curve, CurveEval, Frame, Line};
use pm_numerics::{Comparison, LINEAR_RESOLUTION, Vec3, classify, compare_with_tolerance};

use crate::constraint::{Constraint, GeometricConstraint};
use crate::curve::beyond_resolution;
use crate::entity::EntityGeometry;
use crate::id::{EntityId, SketchPointId};
use crate::sketch::Sketch;

/// A segment of a corner that was cut: a Line or an Arc.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Side {
    segment: EntityId,
    /// The end it was cut back to.
    cut: SketchPointId,
    /// Its other end.
    far: SketchPointId,
}

/// A corner that was cut: a point on the curves of two segments, one end of each of which a Line or an Arc joins.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct CutCorner {
    corner: SketchPointId,
    sides: [Side; 2],
    /// The Line of a chamfer or the Arc of a fillet.
    by: EntityId,
}

impl CutCorner {
    /// The sharp corner with each of the two segments it lies on the curves of.
    pub(crate) fn on_segments(&self) -> [(SketchPointId, EntityId); 2] {
        self.sides.map(|side| (self.corner, side.segment))
    }
}

/// The way along the curve of a side from its corner towards its far end.
struct Way {
    curve: Curve,
    /// How much the parameter grows per length.
    rate: f64,
    /// The length to the far end.
    whole: f64,
}

impl Way {
    /// The place at a length from the corner.
    fn at(&self, length: f64) -> Vec3 {
        self.curve.eval(length * self.rate)
    }

    /// The direction it leaves the corner in, a unit vector. None if the curve has none there.
    fn direction(&self) -> Option<Vec3> {
        self.curve.derivative(0.0).normalized()
    }
}

impl Sketch {
    /// The points that constraints hold on the curves of two segments or more, with these in the order of the
    /// constraints: what a corner that was cut leaves, whatever joins the ends of its segments since.
    ///
    /// # Cost
    /// O(constraints).
    pub(crate) fn sharp_corners(&self) -> BTreeMap<SketchPointId, Vec<EntityId>> {
        let mut on: BTreeMap<SketchPointId, Vec<EntityId>> = BTreeMap::new();
        for (_, c) in self.constraints() {
            if let Constraint::Geometric(GeometricConstraint::PointOnCurve { point, curve }) = c.constraint
                && self.joins(curve).is_some()
            {
                on.entry(point).or_default().push(curve);
            }
        }
        on.retain(|_, curves| curves.len() > 1);
        on
    }

    /// The corners of the sketch that were cut, in the order of their points and the segments on them.
    ///
    /// # Cost
    /// O(constraints), and where a point lies on two curves or more O(entities · log entities).
    pub(crate) fn cut_corners(&self) -> Vec<CutCorner> {
        let on = self.sharp_corners();
        if on.is_empty() {
            return Vec::new();
        }
        let ascending = |a: SketchPointId, b: SketchPointId| if a < b { (a, b) } else { (b, a) };
        let joining: BTreeMap<(SketchPointId, SketchPointId), EntityId> = self
            .entities()
            .filter_map(|(id, _)| self.joins(id).map(|(a, b)| (ascending(a, b), id)))
            .collect();
        let sides = |segment: EntityId| {
            let (start, end) = self.joins(segment).expect("only such segments were taken");
            [(start, end), (end, start)].map(|(cut, far)| Side { segment, cut, far })
        };
        let mut corners = Vec::new();
        for (corner, curves) in on {
            for (k, &first) in curves.iter().enumerate() {
                for &second in &curves[k + 1..] {
                    for (a, b) in sides(first).into_iter().flat_map(|a| sides(second).map(|b| (a, b))) {
                        if let Some(&by) = joining.get(&ascending(a.cut, b.cut))
                            && by != first
                            && by != second
                        {
                            let sides = [a, b];
                            corners.push(CutCorner { corner, sides, by });
                        }
                    }
                }
            }
        }
        corners
    }

    /// The ends of a Line or an Arc; none for another entity.
    fn joins(&self, entity: EntityId) -> Option<(SketchPointId, SketchPointId)> {
        match &self.entity(entity).geometry {
            geometry @ (EntityGeometry::Line(_) | EntityGeometry::Arc(_)) => geometry.ends(),
            _ => None,
        }
    }

    /// The corners that were cut of which a segment lay on its side in `before` and does not here: the corner lies
    /// between its ends, or beyond the far one. Also those whose cut is gone: its ends lie on each other, and did not.
    ///
    /// # Cost
    /// O(constraints), and where a point lies on two curves or more O(entities · log entities).
    pub(crate) fn overturned_corners(&self, before: &Sketch) -> Vec<CutCorner> {
        let mut corners = self.cut_corners();
        corners.retain(|cut| {
            let had = |side: &Side| {
                before.try_entity(side.segment).is_some() && before.joins(side.segment) == self.joins(side.segment)
            };
            if before.try_point(cut.corner).is_none() || !cut.sides.iter().all(had) {
                return false;
            }
            let is_gone = |sketch: &Sketch| {
                let [a, b] = cut.sides.map(|side| sketch.point(side.cut).position);
                a.coincides(b, LINEAR_RESOLUTION)
            };
            let turned = |side: &Side| {
                before.is_on_its_side(cut.corner, side) == Some(true)
                    && self.is_on_its_side(cut.corner, side) == Some(false)
            };
            cut.sides.iter().any(turned) || (is_gone(self) && !is_gone(before))
        });
        corners
    }

    /// Whether the end a side was cut back to lies between the corner and the far end on its curve, or on the corner.
    /// None for a side without a curve.
    fn is_on_its_side(&self, corner: SketchPointId, side: &Side) -> Option<bool> {
        let at = |p: SketchPointId| self.point(p).position;
        let (c, cut, far) = (at(corner), at(side.cut), at(side.far));
        if c.coincides(cut, LINEAR_RESOLUTION) {
            return Some(true);
        }
        match &self.entity(side.segment).geometry {
            EntityGeometry::Line(_) => {
                let along = (far - cut).normalized()?;
                Some(classify((cut - c).dot(along), LINEAR_RESOLUTION) == Comparison::Greater)
            }
            EntityGeometry::Arc(arc) => {
                // The points of the circle on the side of the chord on which the middle lies are those of the Arc.
                let chord = (far - cut).normalized()?;
                let height = |q: Vec3| (q - cut) - chord * (q - cut).dot(chord);
                let inside = height(c).dot(height(at(arc.mid)).normalized()?);
                let is_nearer = compare_with_tolerance(c.dist(cut), c.dist(far), LINEAR_RESOLUTION);
                Some(classify(inside, LINEAR_RESOLUTION) == Comparison::Less && is_nearer != Comparison::Greater)
            }
            _ => None,
        }
    }

    /// The way from the corner to the far end of a side in the sense in which `before` has it. None for a side without
    /// a curve there.
    fn way_from(&self, corner: SketchPointId, side: &Side, before: &Sketch) -> Option<Way> {
        let at = |p: SketchPointId| self.point(p).position;
        let was = |p: SketchPointId| before.point(p).position;
        let (c, far) = (at(corner), at(side.far));
        match (
            &self.entity(side.segment).geometry,
            &before.entity(side.segment).geometry,
        ) {
            (EntityGeometry::Line(_), _) => {
                let (line, whole) = Line::from_to(c, far)
                    .or_else(|| Some((Line::from_to(c, c + was(side.far) - was(side.cut))?.0, 0.0)))?;
                Some(Way {
                    curve: Curve::Line(line),
                    rate: 1.0,
                    whole,
                })
            }
            (EntityGeometry::Arc(now), EntityGeometry::Arc(then)) => {
                let out = |p: SketchPointId| was(p) - was(then.center);
                let sense = out(side.cut).cross(out(then.mid));
                let center = at(now.center);
                let radius = c.dist(center);
                if !beyond_resolution(radius) {
                    return None;
                }
                let curve = Curve::Circle(Circle::new(Frame::new(center, sense, c - center)?, radius));
                let (to_far, _) = curve.project(far, 0.0, TAU);
                Some(Way {
                    curve,
                    rate: 1.0 / radius,
                    whole: to_far * radius,
                })
            }
            _ => None,
        }
    }

    /// This sketch, the start of a solve, with the corners `overturned` of its solution `solved` cut anew: from each
    /// corner as `solved` has it towards the far ends of its segments as they are here, by as much as there. A far end
    /// that lies nearer than that goes on until the segment is as long as in `before`. What is held stays, and what is
    /// no part of the cut.
    ///
    /// # Cost
    /// O(1) per corner.
    pub(crate) fn cut_anew(&self, before: &Sketch, solved: &Sketch, overturned: &[CutCorner]) -> Sketch {
        let mut anew = self.clone();
        for cut in overturned {
            // One whose segments have no curve, or go straight on, has no place to be cut at: it stays.
            let _ = anew.cut_one_anew(before, solved, cut);
        }
        anew
    }

    /// Cuts one corner anew ([`Sketch::cut_anew`]). None if its segments have no curve or go straight on or back.
    fn cut_one_anew(&mut self, before: &Sketch, solved: &Sketch, cut: &CutCorner) -> Option<()> {
        let at = |s: &Sketch, p: SketchPointId| s.point(p).position;
        let corner = at(solved, cut.corner);
        if !self.is_held(cut.corner) {
            self.set_position(cut.corner, corner);
        }
        let [a, b] = cut.sides.each_ref().map(|side| self.way_from(cut.corner, side, before));
        let ways = [a?, b?];
        let directions = [ways[0].direction()?, ways[1].direction()?];
        let middle = directions[0] + directions[1];
        let across = (directions[0] - directions[1]).length();
        let (off, arc) = match &self.entity(cut.by).geometry {
            EntityGeometry::Arc(arc) => {
                let radius = at(solved, arc.center).dist(at(solved, arc.start));
                if !beyond_resolution(across * radius) || !beyond_resolution(middle.length() * radius) {
                    return None;
                }
                // With 2w between the segments, |middle| = 2 cos w and across = 2 sin w: the Arc touches them at
                // radius / tan w from the corner, and its center lies at radius / sin w.
                let off = radius * middle.length() / across;
                let out = middle * (1.0 / middle.length());
                let center = corner + out * (2.0 * radius / across);
                ([off; 2], Some((arc.center, center, arc.mid, center - out * radius)))
            }
            _ => (cut.sides.map(|side| at(solved, side.cut).dist(corner)), None),
        };
        let mut places = Vec::new();
        if let Some((center, to, mid, halfway)) = arc {
            places.extend([(center, to), (mid, halfway)]);
        }
        for ((side, way), off) in cut.sides.iter().zip(&ways).zip(off) {
            let far = match compare_with_tolerance(way.whole, off, LINEAR_RESOLUTION) {
                Comparison::Greater => way.whole,
                Comparison::Less | Comparison::Within => {
                    let far = off + at(before, side.far).dist(at(before, side.cut));
                    places.push((side.far, way.at(far)));
                    far
                }
            };
            places.push((side.cut, way.at(off)));
            if let EntityGeometry::Arc(arc) = &self.entity(side.segment).geometry {
                places.push((arc.mid, way.at((off + far) / 2.0)));
            }
        }
        for (point, place) in places {
            if !self.is_held(point) {
                self.set_position(point, place);
            }
        }
        Some(())
    }
}

#[cfg(test)]
mod tests {
    use pm_naming::{EntityKind, Reference, Token};
    use pm_numerics::{cos, sin};

    use super::*;
    use crate::chamfer::ChamferSize;
    use crate::derivation::{DerivationKind, Derived, DerivedKey};
    use crate::edit::SketchEdit;
    use crate::test_support::{Nowhere, arc, empty, line, model, named, point};

    /// Where the corner lies at first.
    const CORNER: Vec3 = Vec3 {
        x: 40.0,
        y: 20.0,
        z: 0.0,
    };

    /// What a tool cuts off a corner, as a radius or a distance.
    const CUT: f64 = 2.0;

    /// The projection of a vertex of the model that lies at `at`.
    fn vertex(at: Vec3) -> Derived {
        let mut derived = Derived::default();
        derived.point(DerivedKey::new(Token::Projected, vec![model(1)]), at);
        derived
    }

    /// A sketch with a corner at a vertex of the model.
    fn at_a_vertex() -> (Sketch, SketchPointId) {
        let take = SketchEdit::AddDerivation {
            kind: DerivationKind::Convert,
            sources: vec![Reference::restore(EntityKind::Vertex, model(1))],
            construction: false,
            derived: vertex(CORNER),
        };
        let (s, names) = empty().edit(&[take]).expect("the vertex is taken in");
        let corner = names[0].iter().find_map(|n| s.point_id(n).ok()).expect("a point");
        (s, corner)
    }

    /// Two lines from the corner, to the right and up: their far ends and the lines.
    fn two_lines(s: &mut Sketch, corner: SketchPointId) -> ([SketchPointId; 2], [EntityId; 2]) {
        let far = [(52.0, 21.0), (42.0, 31.0)].map(|(x, y)| point(s, x, y));
        (far, far.map(|far| line(s, corner, far)))
    }

    fn rounded(s: &Sketch, corner: SketchPointId, _: EntityId) -> SketchEdit {
        SketchEdit::Fillet {
            corner: named(&s.point(corner).name),
            radius: CUT,
        }
    }

    fn chamfered(s: &Sketch, corner: SketchPointId, first: EntityId) -> SketchEdit {
        SketchEdit::Chamfer {
            corner: named(&s.point(corner).name),
            first: named(&s.entity(first).name),
            size: ChamferSize::Equal { distance: CUT },
        }
    }

    /// The ways of a corner that is moved, to every side, near and far.
    fn ways() -> impl Iterator<Item = Vec3> {
        let directions = (0..12).map(|k| f64::from(k) * TAU / 12.0);
        directions.flat_map(|angle| {
            let along = Vec3::new(cos(angle), sin(angle), 0.0);
            [1.0, 5.0, 15.0, 60.0, 400.0].map(|length| along * length)
        })
    }

    /// Panics unless the corner lies on none of the segments, and on the curve of each beyond the end it was cut back
    /// to: that end is the nearest place of the segment.
    fn assert_cut(s: &Sketch, corner: SketchPointId, segments: [EntityId; 2], case: &str) {
        let c = s.point(corner).position;
        for segment in segments {
            let e = s.entity_curve(segment).expect("no degenerate").expect("a curve");
            let (_, gap) = e.curve.project(c, e.t0, e.t1);
            let cut = c.dist(s.point(e.start.expect("an open curve")).position);
            assert!(gap > 1e-3, "{case}: the segment runs through its sharp corner");
            assert!(
                (gap - cut).abs() < LINEAR_RESOLUTION,
                "{case}: {gap} from the corner, its cut end {cut}"
            );
        }
    }

    #[test]
    fn a_cut_corner_goes_along_with_the_model_however_far_and_never_turns_over() {
        for cut in [rounded, chamfered] {
            let (mut s, corner) = at_a_vertex();
            let (_, lines) = two_lines(&mut s, corner);
            let (s, _) = s.edit(&[cut(&s, corner, lines[0])]).expect("the corner is cut");
            for way in ways() {
                let moved = s
                    .with_derived(&[vertex(CORNER + way)], &Nowhere)
                    .expect("the sketch goes along");
                assert_cut(&moved, corner, lines, &format!("{way:?}"));
            }
        }
    }

    #[test]
    fn the_rounded_corner_of_a_line_and_an_arc_goes_along_with_the_model() {
        let (mut s, corner) = at_a_vertex();
        let far = point(&mut s, 60.0, 22.0);
        let first = line(&mut s, corner, far);
        // A quarter about (25, 20) that leaves the corner upwards.
        let half = 15.0 * cos(TAU / 8.0);
        let [center, mid, end] =
            [(25.0, 20.0), (25.0 + half, 20.0 + half), (25.0, 35.0)].map(|(x, y)| point(&mut s, x, y));
        let second = arc(&mut s, center, corner, mid, end);
        let (s, _) = s.edit(&[rounded(&s, corner, first)]).expect("the corner is rounded");
        assert_cut(&s, corner, [first, second], "at first");
        for way in ways().filter(|way| way.length() < 20.0) {
            let moved = s
                .with_derived(&[vertex(CORNER + way)], &Nowhere)
                .expect("the sketch goes along");
            assert_cut(&moved, corner, [first, second], &format!("{way:?}"));
        }
    }

    #[test]
    fn a_corner_dragged_past_the_far_end_of_a_segment_keeps_its_cut_inside() {
        for cut in [rounded, chamfered] {
            let mut s = empty();
            let corner = point(&mut s, CORNER.x, CORNER.y);
            let (far, lines) = two_lines(&mut s, corner);
            let (s, _) = s.edit(&[cut(&s, corner, lines[0])]).expect("the corner is cut");
            for dragged in [corner, far[0], far[1]] {
                let dragged = s.point(dragged);
                for way in ways() {
                    let moved = s.drag(&dragged.name, dragged.position + way).expect("it is free");
                    assert_cut(&moved, corner, lines, &format!("{:?} by {way:?}", dragged.name));
                }
            }
        }
    }

    #[test]
    fn a_corner_is_cut_where_an_entity_joins_the_ends_of_two_segments_whose_curves_run_through_it() {
        let mut s = empty();
        let corner = point(&mut s, CORNER.x, CORNER.y);
        let (far, lines) = two_lines(&mut s, corner);
        assert!(s.cut_corners().is_empty(), "a sharp corner");
        let (cut, created) = s.edit(&[chamfered(&s, corner, lines[0])]).expect("the corner is cut");
        let by = cut.entity_id(&created[0][0]).expect("the line of the chamfer");
        let side = |k: usize| Side {
            segment: lines[k],
            cut: cut.entity(lines[k]).geometry.line().start,
            far: far[k],
        };
        let sides = [side(0), side(1)];
        assert_eq!(cut.cut_corners(), [CutCorner { corner, sides, by }]);
        // Without the line of the chamfer two lines run towards a point, and nothing says on which side of it.
        let gone = SketchEdit::RemoveEntity {
            entity: named(&cut.entity(by).name),
        };
        let (open, _) = cut.edit(&[gone]).expect("the line goes");
        assert!(open.cut_corners().is_empty());
    }

    #[test]
    fn a_side_is_left_where_the_corner_lies_between_the_ends_or_beyond_the_far_one() {
        let mut s = empty();
        let corner = point(&mut s, CORNER.x, CORNER.y);
        let (far, lines) = two_lines(&mut s, corner);
        let (s, _) = s.edit(&[chamfered(&s, corner, lines[0])]).expect("the corner is cut");
        let start = s.entity(lines[0]).geometry.line().start;
        let (from, to) = (s.point(start).position, s.point(far[0]).position);
        // The corner on the line of the first segment, at this share of the way from its cut end to its far one.
        let overturned = |share: f64| {
            let mut now = s.clone();
            now.set_position(corner, from + (to - from) * share);
            now.overturned_corners(&s).len()
        };
        assert_eq!([-3.0, -0.1, 0.0].map(overturned), [0, 0, 0]);
        assert_eq!([0.1, 0.9, 1.0, 1.5].map(overturned), [1, 1, 1, 1]);
        // A side that was left before is none to keep, and a corner that is new has none.
        let mut inside = s.clone();
        inside.set_position(corner, from + (to - from) * 0.5);
        assert!(inside.overturned_corners(&inside).is_empty());
        assert!(inside.overturned_corners(&empty()).is_empty());
    }
}
