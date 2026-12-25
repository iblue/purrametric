//! Round the corner between two planar Line or Arc segments of a planar or spatial Sketch ([`crate::corner`]).
//!
//! The offset into the turn gives the centre of the round. Both contacts must lie strictly inside
//! their segments, which end there; the Arc between them is tangent to both.

use pm_geometric_algorithms::{ChainOffsetError, GeometricAlgorithmsChain, GeometricAlgorithmsCurve, Join};
use pm_naming::Name;
use pm_numerics::{Comparison, LINEAR_RESOLUTION, Vec3, compare_with_tolerance};

use crate::constraint::{Constraint, GeometricConstraint, ValueConstraint, ValueRange};
use crate::curve::{arc_normal, beyond_resolution};
use crate::entity::{ArcEntity, EntityGeometry};
use crate::error::SketchError;
use crate::id::SketchPointId;
use crate::sketch::Sketch;

/// The number of objects every fillet creates first: the arc, its four points (centre, start, middle, end) and its five
/// constraints (two tangencies, the corner on both curves, the radius).
pub const FILLET_CREATES: usize = 10;

impl Sketch {
    /// Rounds the corner `corner` by an arc of `radius` (see the module) in this working copy and returns the names it
    /// created: the arc, its centre, its start (on the first curve, the one with the smaller ID), its middle, its end,
    /// then the two `Tangent`, the two `PointOnCurve` of the corner and the `Radius`.
    /// What keeps the middles of the segments on them follows, then for each Arc with a referenced middle Point its new
    /// midpoint and the constraint of the old Point on the supporting circle, in curve order ([`Sketch::cut_back`]).
    ///
    /// # Errors
    /// A nonpositive or nonfinite radius is out of range. Those of [`Sketch::corner_at`]. A radius below the linear
    /// resolution, or an arc too flat to be one, is degenerate with the corner, a missing or inadmissible contact with
    /// its segment.
    ///
    /// # Cost
    /// That of [`Sketch::corner_at`], and constant time to place the Arc.
    pub(crate) fn fillet_corner(&mut self, corner: SketchPointId, radius: f64) -> Result<Vec<Name>, SketchError> {
        if !ValueRange::Positive.contains(radius) {
            return Err(SketchError::OutOfRange(ValueRange::Positive));
        }
        let corner = self.corner_at(corner)?;
        let invalid = || SketchError::Degenerate(self.point(corner.point).name.clone());
        if !beyond_resolution(radius) {
            return Err(invalid());
        }
        let short = |side: usize| SketchError::Degenerate(self.entity(corner.curves[side]).name.clone());
        let offset = corner
            .chain
            .offset_in(&corner.plane, radius, Join::Mitre)
            .map_err(|error| match error {
                ChainOffsetError::Vanishes { piece } | ChainOffsetError::NotRegular { piece } => short(piece),
                _ => invalid(),
            })?;
        let center = offset[0].end;
        let (mut at, mut touches) = ([0.0; 2], [Vec3::ZERO; 2]);
        for (side, piece) in corner.chain.pieces().iter().enumerate() {
            let (foot, gap) = piece.curve.project(center, piece.t0, piece.t1);
            if compare_with_tolerance(gap, radius, LINEAR_RESOLUTION) != Comparison::Within {
                return Err(short(side));
            }
            at[side] = foot;
            touches[side] = self.place_inside(&corner, side, foot)?;
        }
        let bisector = ((touches[0] - center) + (touches[1] - center))
            .normalized()
            .ok_or_else(invalid)?;
        let mid = center + bisector * radius;
        // Between segments that go straight on but for a trace, the arc is as good as straight and gives no curve.
        if arc_normal(touches[0], mid, touches[1]).is_none() {
            return Err(invalid());
        }
        let construction = corner.curves.iter().all(|&l| self.entity(l).construction);
        let (center_id, center_name) = self.insert_point(center);
        let (t1, t1_name) = self.insert_point(touches[0]);
        let (mid_id, mid_name) = self.insert_point(mid);
        let (t2, t2_name) = self.insert_point(touches[1]);
        let extra = self.cut_back(&corner, [t1, t2], at)?;
        let geometry = EntityGeometry::Arc(ArcEntity {
            center: center_id,
            start: t1,
            mid: mid_id,
            end: t2,
        });
        let arc_name = self.new_entity_name(geometry.token());
        let arc = self.insert_checked_entity(arc_name.clone(), geometry, construction)?;
        self.join_seeds(corner.curves, arc)?;
        let mut created = vec![arc_name, center_name, t1_name, mid_name, t2_name];
        let tangent = corner.curves.map(|curve| {
            Constraint::Geometric(GeometricConstraint::Tangent {
                curve_a: curve,
                curve_b: arc,
            })
        });
        let rounded = Constraint::Value(ValueConstraint::Radius {
            circle: arc,
            value: radius,
        });
        for constraint in tangent.into_iter().chain(corner.on_supports()).chain([rounded]) {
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
}

#[cfg(test)]
mod tests {
    use crate::entity::LineEntity;
    use pm_geometry::CurveEval;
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
            assert_eq!(before.corner_partners().len(), if split { 2 } else { 0 });
            edits.push(fillet(1.0));
            let (s, c) = empty().edit(&edits).expect("an Arc tangent to the two circles");
            assert!(s.corner_partners().is_empty());
            let made = c.last().expect("the fillet");
            let center = position(&s, &made[1]);
            assert!((center.dist(Vec3::Y * 6.0) - 5.0).abs() < SOLVED);
            assert!((center.dist(-Vec3::X * 5.0) - 4.0).abs() < SOLVED);
            assert_eq!(s.entities().count(), 3);
        }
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
