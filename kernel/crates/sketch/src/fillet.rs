//! Round the corner between two planar Line or Arc segments of a planar or spatial Sketch.
//!
//! The offset into the turn gives the centre of the round. Both contacts must lie strictly inside
//! their segments. The sharp corner stays on both supporting curves. A shortened Arc keeps its
//! centre. An unreferenced middle Point moves to the new halfway angle. A referenced one stays
//! on the supporting circle with its constraints, and the shortened Arc gets a new middle Point.
//!
//! Only two editable segments can end at the corner. A derived segment, a branch, a tangent or
//! reversing join, a non-planar pair or a vanishing segment cannot be rounded.

use std::collections::BTreeMap;

use pm_geometric_algorithms::{ChainOffsetError, GeometricAlgorithmsChain, GeometricAlgorithmsCurve, Join};
use pm_geometry::{ChainPiece, CurveChain, CurveEval, Frame, JointKind, Plane};
use pm_naming::Name;
use pm_numerics::{Comparison, LINEAR_RESOLUTION, Vec3, compare_with_tolerance};

use crate::constraint::{Constraint, GeometricConstraint, ValueConstraint, ValueRange};
use crate::curve::beyond_resolution;
use crate::entity::{ArcEntity, EntityGeometry};
use crate::error::SketchError;
use crate::id::{EntityId, SketchPointId};
use crate::sketch::Sketch;

/// The number of objects every fillet creates: the arc, its four points (centre, start, middle, end) and its five
/// constraints (two tangencies, the corner on both curves, the radius).
pub const FILLET_CREATES: usize = 10;

impl Sketch {
    /// Pairs of distinct editable end Points that form one unbranched corner of Lines or Arcs.
    /// Each Point maps to its partner. A Point already shared by two curves needs no partner.
    /// The positions are grouped by the same rule as the nodes of the Sketch arrangement.
    ///
    /// # Cost
    /// O(n log n) time and O(n) space for n Point references in the Sketch.
    pub fn fillet_partners(&self) -> BTreeMap<SketchPointId, SketchPointId> {
        let mut uses = BTreeMap::new();
        for (id, entity) in self.entities() {
            let geometry = &entity.geometry;
            let editable = entity.derivation.is_none() && entity.copy.is_none();
            for point in geometry.points() {
                let single = editable && Self::fillet_end(geometry, point) && !self.is_held(point);
                uses.entry(point)
                    .and_modify(|entry| *entry = None)
                    .or_insert(single.then_some(id));
            }
        }
        let points: Vec<_> = uses.keys().copied().collect();
        let positions: Vec<_> = points.iter().map(|&id| self.point(id).position).collect();
        let joined = crate::graph::joined_points(&positions);
        let mut groups = vec![Vec::new(); joined.nodes.len()];
        for (id, k) in points.into_iter().zip(joined.node_of) {
            groups[k].push(id);
        }
        let mut pairs = BTreeMap::new();
        for group in groups {
            if let [a, b] = group[..]
                && let (Some(first), Some(second)) = (uses[&a], uses[&b])
                && first != second
            {
                pairs.insert(a, b);
                pairs.insert(b, a);
            }
        }
        pairs
    }

    /// Only endpoints of Lines and Arcs are eligible. An Arc centre or midpoint does not define a corner.
    fn fillet_end(geometry: &EntityGeometry<SketchPointId>, point: SketchPointId) -> bool {
        matches!(geometry, EntityGeometry::Line(_) | EntityGeometry::Arc(_))
            && geometry.ends().is_some_and(|(a, b)| a == point || b == point)
    }

    /// Rounds the corner `corner` by an arc of `radius` (see the module) in this working copy and returns the names it
    /// created: the arc, its centre, its start (on the first curve, the one with the smaller ID), its middle, its end,
    /// then the two `Tangent`, the two `PointOnCurve` of the corner and the `Radius`.
    /// For each Arc with a referenced middle Point, its new midpoint and the constraint of the old
    /// Point on the supporting circle follow in curve order.
    ///
    /// # Errors
    /// A nonpositive or nonfinite radius is out of range. A branch or unsupported segment has the
    /// wrong entity kind. A derived segment is read-only. A missing or inadmissible contact is degenerate.
    ///
    /// # Cost
    /// Linear in the Point references for a shared corner, O(n log n) to resolve separate ends,
    /// constant time to place the Arc.
    pub(crate) fn fillet_corner(&mut self, corner: SketchPointId, radius: f64) -> Result<Vec<Name>, SketchError> {
        if !ValueRange::Positive.contains(radius) {
            return Err(SketchError::OutOfRange(ValueRange::Positive));
        }
        if self.entities_on_point(corner).len() == 1
            && let Some(&other) = self.fillet_partners().get(&corner)
        {
            self.merge(corner, other)?;
        }
        let curves = self.corner_curves(corner)?;
        for &curve in &curves {
            self.refuse_derived(curve)?;
        }
        let invalid = || SketchError::Degenerate(self.point(corner).name.clone());
        if !beyond_resolution(radius) {
            return Err(invalid());
        }
        let segment = |i: usize| {
            let path = self.entity_curve(curves[i])?.expect("a Line or Arc has a curve");
            let reversed = (path.start == Some(corner)) == (i == 0);
            Ok::<_, SketchError>(ChainPiece::new(path.curve, path.t0, path.t1, reversed))
        };
        let (first, second) = (segment(0)?, segment(1)?);
        if first.joint_with(&second, LINEAR_RESOLUTION) != JointKind::Corner {
            return Err(invalid());
        }
        let arriving = first.tangent_at(first.end_parameter());
        let leaving = second.tangent_at(second.start_parameter());
        let plane =
            Plane::new(Frame::new(self.point(corner).position, arriving.cross(leaving), arriving).ok_or_else(invalid)?);
        let chain = CurveChain::new(vec![first, second], false);
        if chain
            .pieces()
            .iter()
            .any(|p| p.curve.in_plane(&plane, p.t0, p.t1).is_none())
        {
            return Err(invalid());
        }
        let short = |i: usize| SketchError::Degenerate(self.entity(curves[i]).name.clone());
        let offset = chain
            .offset_in(&plane, radius, Join::Mitre)
            .map_err(|error| match error {
                ChainOffsetError::Vanishes { piece } | ChainOffsetError::NotRegular { piece } => short(piece),
                _ => invalid(),
            })?;
        let center = offset[0].end;
        let mut touches = [Vec3::ZERO; 2];
        let mut middles = [None; 2];
        for (i, piece) in chain.pieces().iter().enumerate() {
            let (at, gap) = piece.curve.project(center, piece.t0, piece.t1);
            let contact = piece.curve.eval(at);
            if compare_with_tolerance(gap, radius, LINEAR_RESOLUTION) != Comparison::Within
                || contact.coincides(piece.start(), LINEAR_RESOLUTION)
                || contact.coincides(piece.end(), LINEAR_RESOLUTION)
            {
                return Err(short(i));
            }
            touches[i] = contact;
            if let EntityGeometry::Arc(arc) = &self.entity(curves[i]).geometry {
                let far = if i == 0 {
                    piece.start_parameter()
                } else {
                    piece.end_parameter()
                };
                middles[i] = Some((arc.mid, piece.curve.eval((far + at) / 2.0)));
            }
        }
        let bisector = ((touches[0] - center) + (touches[1] - center))
            .normalized()
            .ok_or_else(invalid)?;
        let mid = center + bisector * radius;
        let construction = curves.iter().all(|&l| self.entity(l).construction);
        let (center_id, center_name) = self.insert_point(center);
        let (t1, t1_name) = self.insert_point(touches[0]);
        let (mid_id, mid_name) = self.insert_point(mid);
        let (t2, t2_name) = self.insert_point(touches[1]);
        for (id, touch) in curves.into_iter().zip([t1, t2]) {
            let shortened = self
                .entity(id)
                .geometry
                .map(|&point| if point == corner { touch } else { point });
            self.set_geometry(id, shortened);
        }
        let mut extra = Vec::new();
        for (curve, middle) in curves.into_iter().zip(middles) {
            let Some((point, position)) = middle else { continue };
            if !self.is_held(point)
                && self.entities_on_point(point).len() == 1
                && self.constraints_on_point(point).is_empty()
            {
                self.set_position(point, position);
                continue;
            }
            let (new, name) = self.insert_point(position);
            extra.push(name);
            let shortened = self.entity(curve).geometry.map(|&p| if p == point { new } else { p });
            self.set_geometry(curve, shortened);
            let on_support = Constraint::Geometric(GeometricConstraint::PointOnCurve { point, curve });
            self.check_constraint(&on_support)?;
            extra.push(self.insert_constraint(on_support).1);
        }
        let geometry = EntityGeometry::Arc(ArcEntity {
            center: center_id,
            start: t1,
            mid: mid_id,
            end: t2,
        });
        let arc_name = self.new_entity_name(geometry.token());
        let arc = self.insert_checked_entity(arc_name.clone(), geometry, construction)?;
        let mut created = vec![arc_name, center_name, t1_name, mid_name, t2_name];
        let constraints = [
            Constraint::Geometric(GeometricConstraint::Tangent {
                curve_a: curves[0],
                curve_b: arc,
            }),
            Constraint::Geometric(GeometricConstraint::Tangent {
                curve_a: curves[1],
                curve_b: arc,
            }),
            Constraint::Geometric(GeometricConstraint::PointOnCurve {
                point: corner,
                curve: curves[0],
            }),
            Constraint::Geometric(GeometricConstraint::PointOnCurve {
                point: corner,
                curve: curves[1],
            }),
            Constraint::Value(ValueConstraint::Radius {
                circle: arc,
                value: radius,
            }),
        ];
        for constraint in constraints {
            self.check_constraint(&constraint)?;
            created.push(self.insert_constraint(constraint).1);
        }
        assert_eq!(
            created.len(),
            FILLET_CREATES,
            "a fillet creates its arc, four points and five constraints"
        );
        created.extend(extra);
        Ok(created)
    }

    /// Two Lines or Arcs ending at the corner in ID order. Any further use excludes a corner.
    fn corner_curves(&self, corner: SketchPointId) -> Result<[EntityId; 2], SketchError> {
        let entities = self.entities_on_point(corner);
        let ends_there = |id| Self::fillet_end(&self.entity(id).geometry, corner);
        if let Some(&other) = entities.iter().find(|&&e| !ends_there(e)) {
            return Err(SketchError::WrongEntityKind(self.entity(other).name.clone()));
        }
        match entities[..] {
            [a, b] => Ok([a, b]),
            [_, _, third, ..] => Err(SketchError::WrongEntityKind(self.entity(third).name.clone())),
            _ => Err(SketchError::WrongEntityKind(self.point(corner).name.clone())),
        }
    }
}

#[cfg(test)]
mod tests {
    use crate::entity::LineEntity;
    use pm_numerics::sqrt;

    use super::*;
    use crate::edit::{SketchEdit, SketchRef};
    use crate::test_support::{SOLVED, created, empty, entity_id, ground, position, sketch_name};

    /// The edits of two lines from `a` and from `b` to the corner `c`: points a (edit 0), c (1), b (2), the lines a–c
    /// (3) and c–b (4).
    fn corner(a: Vec3, c: Vec3, b: Vec3, construction: bool) -> Vec<SketchEdit> {
        let line = |start, end| SketchEdit::AddEntity {
            geometry: EntityGeometry::Line(LineEntity {
                start: created(start, 0),
                end: created(end, 0),
            }),
            construction,
        };
        vec![
            SketchEdit::AddPoint { position: a },
            SketchEdit::AddPoint { position: c },
            SketchEdit::AddPoint { position: b },
            line(0, 1),
            line(1, 2),
        ]
    }

    fn fillet(radius: f64) -> SketchEdit {
        SketchEdit::Fillet {
            corner: created(1, 0),
            radius,
        }
    }

    /// A Line or an Arc arriving along X and a quarter circle leaving along Y, at the origin.
    fn curved_corner(first_arc: bool, split: bool) -> Vec<SketchEdit> {
        let mut edits = Vec::new();
        let mut point = |position| {
            let at = edits.len();
            edits.push(SketchEdit::AddPoint { position });
            created(at, 0)
        };
        let far = point(if first_arc {
            Vec3::new(-6.0, 6.0, 0.0)
        } else {
            Vec3::new(-6.0, 0.0, 0.0)
        });
        let joint = point(Vec3::ZERO);
        let other = if split { point(Vec3::ZERO) } else { joint.clone() };
        let first = if first_arc {
            let center = Vec3::Y * 6.0;
            EntityGeometry::Arc(ArcEntity {
                center: point(center),
                start: far,
                mid: point(center - (Vec3::X + Vec3::Y) * (6.0 / sqrt(2.0))),
                end: joint,
            })
        } else {
            EntityGeometry::Line(LineEntity { start: far, end: joint })
        };
        let center = Vec3::X * (-5.0);
        let second = EntityGeometry::Arc(ArcEntity {
            center: point(center),
            start: other,
            mid: point(center + (Vec3::X + Vec3::Y) * (5.0 / sqrt(2.0))),
            end: point(center + Vec3::Y * 5.0),
        });
        for geometry in [first, second] {
            edits.push(SketchEdit::AddEntity {
                geometry,
                construction: false,
            });
        }
        edits
    }

    #[test]
    fn a_round_between_a_line_and_an_arc_touches_their_interiors_and_keeps_the_sharp_corner() {
        let mut edits = curved_corner(false, false);
        let first = edits.len() - 2;
        edits.push(fillet(1.0));
        let (s, c) = empty().edit(&edits).expect("a Line and a quarter circle");
        let delta = Vec3::new(sqrt(15.0), 1.0, 0.0);
        let center = Vec3::X * (-5.0);
        let made = c.last().expect("the fillet");
        assert!(position(&s, &made[1]).coincides(center + delta, SOLVED));
        assert!(position(&s, &made[2]).coincides(center + delta - Vec3::Y, SOLVED));
        assert!(position(&s, &made[4]).coincides(center + delta * (5.0 / 4.0), SOLVED));
        assert!(position(&s, &c[1][0]).coincides(Vec3::ZERO, SOLVED));
        assert!(ends(&s, &c[first][0]).1.coincides(position(&s, &made[2]), SOLVED));
        let original = s.entity(entity_id(&s, &c[first + 1][0])).geometry.arc();
        assert_eq!(s.point(original.end).position, Vec3::new(-5.0, 5.0, 0.0));
        let mut too_big = curved_corner(false, false);
        too_big.push(fillet(5.0));
        assert!(matches!(empty().edit(&too_big), Err(SketchError::Degenerate(_))));
    }

    #[test]
    fn two_arcs_can_be_rounded_at_a_shared_or_a_pair_of_coincident_ends() {
        for split in [false, true] {
            let mut edits = curved_corner(true, split);
            let (before, _) = empty().edit(&edits).expect("two quarter circles");
            assert_eq!(before.fillet_partners().len(), if split { 2 } else { 0 });
            edits.push(fillet(1.0));
            let (s, c) = empty().edit(&edits).expect("an Arc tangent to the two circles");
            assert!(s.fillet_partners().is_empty());
            let made = c.last().expect("the fillet");
            let center = position(&s, &made[1]);
            assert!((center.dist(Vec3::Y * 6.0) - 5.0).abs() < SOLVED);
            assert!((center.dist(-Vec3::X * 5.0) - 4.0).abs() < SOLVED);
            assert_eq!(s.entities().count(), 3);
        }
    }

    #[test]
    fn separate_ends_do_not_merge_across_a_gap_or_through_a_branch() {
        let mut gap = curved_corner(false, true);
        gap[1] = SketchEdit::AddPoint {
            position: Vec3::X * LINEAR_RESOLUTION * 2.0,
        };
        assert!(empty().edit(&gap).expect("a gap").0.fillet_partners().is_empty());
        let mut branch = curved_corner(false, true);
        let extra = branch.len();
        branch.push(SketchEdit::AddPoint { position: -Vec3::Y });
        branch.push(SketchEdit::AddEntity {
            geometry: EntityGeometry::Line(LineEntity {
                start: created(1, 0),
                end: created(extra, 0),
            }),
            construction: false,
        });
        assert!(empty().edit(&branch).expect("a branch").0.fillet_partners().is_empty());
    }

    /// The ends of a line.
    fn ends(s: &Sketch, line: &Name) -> (Vec3, Vec3) {
        let l = s.entity(entity_id(s, line)).geometry.line();
        (s.point(l.start).position, s.point(l.end).position)
    }

    #[test]
    fn a_right_corner_in_the_plane_gets_an_arc_and_keeps_its_freedom() {
        let edits = corner(
            Vec3::new(15.0, 5.0, 0.0),
            Vec3::new(5.0, 5.0, 0.0),
            Vec3::new(5.0, 15.0, 0.0),
            false,
        );
        let (before, _) = empty().edit(&edits).expect("two lines");
        let mut with = edits.clone();
        with.push(fillet(2.0));
        let (s, c) = empty().edit(&with).expect("the corner is rounded");
        assert_eq!(c[5].len(), FILLET_CREATES);
        assert_eq!(before.analysis().degrees_of_freedom, 6);
        assert_eq!(s.analysis().degrees_of_freedom, 6);
        let [arc, center, start, mid, end] = [0, 1, 2, 3, 4].map(|k| c[5][k].clone());
        assert!(position(&s, &center).coincides(Vec3::new(7.0, 7.0, 0.0), SOLVED));
        assert!(position(&s, &start).coincides(Vec3::new(7.0, 5.0, 0.0), SOLVED));
        assert!(position(&s, &end).coincides(Vec3::new(5.0, 7.0, 0.0), SOLVED));
        let half = 2.0 / sqrt(2.0);
        assert!(position(&s, &mid).coincides(Vec3::new(7.0 - half, 7.0 - half, 0.0), SOLVED));
        // The lines end at the arc, and the corner stays where it was, on both.
        assert!(ends(&s, &c[3][0]).1.coincides(Vec3::new(7.0, 5.0, 0.0), SOLVED));
        assert!(ends(&s, &c[4][0]).0.coincides(Vec3::new(5.0, 7.0, 0.0), SOLVED));
        assert!(position(&s, &c[1][0]).coincides(Vec3::new(5.0, 5.0, 0.0), SOLVED));
        let curve = s.entity_curve(entity_id(&s, &arc)).expect("a curve").expect("an arc");
        assert!((curve.t1 - curve.t0 - std::f64::consts::FRAC_PI_2).abs() < 1e-9);
        assert!(!s.entity(entity_id(&s, &arc)).construction);
    }

    #[test]
    fn a_corner_in_space_gets_an_arc_in_the_plane_of_its_lines() {
        let (a, c, b) = (
            Vec3::new(6.0, 2.0, 3.0),
            Vec3::new(1.0, 2.0, 3.0),
            Vec3::new(1.0, 5.0, 7.0),
        );
        let edits = corner(a, c, b, false);
        let spatial = Sketch::new_spatial(sketch_name(), ground());
        let (before, _) = spatial.edit(&edits).expect("two lines");
        let mut with = edits.clone();
        with.push(fillet(1.5));
        let (s, names) = spatial.edit(&with).expect("the corner is rounded");
        assert_eq!(before.analysis().degrees_of_freedom, 9);
        assert_eq!(s.analysis().degrees_of_freedom, 9);
        let arc = entity_id(&s, &names[5][0]);
        let curve = s.entity_curve(arc).expect("a curve").expect("an arc");
        // The arc leaves each line along it: its tangents at its ends are those of the lines.
        let (s1, e1) = ends(&s, &names[3][0]);
        let (s2, e2) = ends(&s, &names[4][0]);
        let along = |d: Vec3| d * (1.0 / d.length());
        let t0 = along(curve.curve.derivative(curve.t0));
        let t1 = along(curve.curve.derivative(curve.t1));
        assert!(t0.cross(along(e1 - s1)).length() < 1e-9);
        assert!(t1.cross(along(e2 - s2)).length() < 1e-9);
        assert!(curve.curve.eval(curve.t0).coincides(e1, SOLVED));
        assert!(curve.curve.eval(curve.t1).coincides(s2, SOLVED));
        let normal = (a - c).cross(b - c);
        assert!((curve.curve.eval((curve.t0 + curve.t1) / 2.0) - c).dot(normal).abs() < SOLVED * normal.length());
    }

    #[test]
    fn the_arc_of_two_construction_lines_is_construction() {
        let mut edits = corner(
            Vec3::new(15.0, 5.0, 0.0),
            Vec3::new(5.0, 5.0, 0.0),
            Vec3::new(5.0, 15.0, 0.0),
            true,
        );
        edits.push(fillet(2.0));
        let (s, c) = empty().edit(&edits).expect("the corner is rounded");
        assert!(s.entity(entity_id(&s, &c[5][0])).construction);
    }

    #[test]
    fn a_corner_that_takes_no_arc_is_refused() {
        let right = corner(
            Vec3::new(15.0, 5.0, 0.0),
            Vec3::new(5.0, 5.0, 0.0),
            Vec3::new(5.0, 15.0, 0.0),
            false,
        );
        let (s, c) = empty().edit(&right).expect("two lines");
        let refused = |edit: SketchEdit| s.edit(&[edit]).err();
        let at = |radius| SketchEdit::Fillet {
            corner: SketchRef::Name(c[1][0].clone()),
            radius,
        };
        assert_eq!(refused(at(-1.0)), Some(SketchError::OutOfRange(ValueRange::Positive)));
        assert_eq!(refused(at(10.0)), Some(SketchError::Degenerate(c[3][0].clone())));
        assert_eq!(
            refused(at(LINEAR_RESOLUTION / 2.0)),
            Some(SketchError::Degenerate(c[1][0].clone()))
        );
        // A far end is no corner of two lines.
        let far = SketchEdit::Fillet {
            corner: SketchRef::Name(c[0][0].clone()),
            radius: 1.0,
        };
        assert_eq!(refused(far), Some(SketchError::WrongEntityKind(c[0][0].clone())));
        // Two lines straight on have no corner to round.
        let mut straight = corner(
            Vec3::new(15.0, 5.0, 0.0),
            Vec3::new(5.0, 5.0, 0.0),
            Vec3::new(-5.0, 5.0, 0.0),
            false,
        );
        straight.push(fillet(1.0));
        assert!(matches!(empty().edit(&straight), Err(SketchError::Degenerate(_))));
        // A third line at the corner.
        let mut three = right.clone();
        three.push(SketchEdit::AddPoint {
            position: Vec3::new(-5.0, -5.0, 0.0),
        });
        three.push(SketchEdit::AddEntity {
            geometry: EntityGeometry::Line(LineEntity {
                start: created(1, 0),
                end: created(5, 0),
            }),
            construction: false,
        });
        three.push(fillet(1.0));
        assert!(matches!(empty().edit(&three), Err(SketchError::WrongEntityKind(_))));
    }
}
