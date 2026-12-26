//! The start of a solve from a solution in which conics turned over, with these put back on their side.
//!
//! What holds a conic holds as well where its apex lies on the other side of its chord. Where a change takes a corner
//! of its triangle past the line through the other two, these stay about where they were in the closest solution, and
//! the conic comes out turned over. To begin again from the stored state does not help: the corner goes the same way.
//! In the solution what the change asks for holds already, so there one corner of the triangle is put back over the
//! side the other two make ([`PutBack`]), and the shoulder goes along, as full as the conic was.

use pm_numerics::{Transform, Vec3};

use crate::before::Before;
use crate::entity::ConicEntity;
use crate::id::{EntityId, SketchPointId};
use crate::sketch::Sketch;

/// How the triangle of a conic that turned over is put back on its side. Which way leads to a solution depends on what
/// holds the other corners. "Where it lay" is the place in the triangle as it was before the change, turned and scaled
/// onto the side that stays ([`Transform::from_segment_onto`]).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum PutBack {
    /// The apex goes to where it lay over the chord; the ends stay.
    Apex,
    /// The end goes to where it lay over the leg of the start; the start and the apex stay.
    End,
    /// The start goes to where it lay over the leg of the end; the end and the apex stay.
    Start,
    /// The apex goes to its mirror image at the chord: the ends stay, and the legs keep the lengths of the solution.
    Mirrored,
}

impl PutBack {
    /// Every way, in the order in which they are tried.
    pub(crate) const ALL: [PutBack; 4] = [PutBack::Apex, PutBack::End, PutBack::Start, PutBack::Mirrored];

    /// The corner of the triangle that is moved.
    fn corner<P: Copy>(self, conic: &ConicEntity<P>) -> P {
        match self {
            PutBack::Apex | PutBack::Mirrored => conic.apex,
            PutBack::End => conic.end,
            PutBack::Start => conic.start,
        }
    }

    /// The place of the corner in the conic `now`, which turned over, on the side on which `was` has it.
    ///
    /// # Returns
    /// None where the side that stays is as short as a point, before the change or now.
    fn place(self, was: &ConicEntity<Vec3>, now: &ConicEntity<Vec3>) -> Option<Vec3> {
        let side = |conic: &ConicEntity<Vec3>| match self {
            PutBack::Apex | PutBack::Mirrored => [conic.start, conic.end],
            PutBack::End => [conic.start, conic.apex],
            PutBack::Start => [conic.end, conic.apex],
        };
        let onto = Transform::from_segment_onto(side(was), side(now), Some(Vec3::Z))?;
        Some(match self {
            PutBack::Apex | PutBack::End | PutBack::Start => onto.apply_point(self.corner(was)),
            PutBack::Mirrored => {
                let across = Vec3::Z.cross(now.end - now.start);
                Transform::from_reflection(now.start, across).apply_point(now.apex)
            }
        })
    }
}

impl Sketch {
    /// This solution with the conics `conics`, which turned over against `before`, put back on their side, all in the
    /// same way: conics that are images of each other come to lie as such. A corner that is held or that a constraint
    /// fixes stays, and with it its conic. What follows from the points that are moved goes along
    /// ([`Sketch::place_images`]), and every conic is as full in its triangle as it was before
    /// ([`Sketch::put_shoulders_in_their_triangles`]), also one that shares the corner, and one whose shoulder alone
    /// left its way.
    ///
    /// # Parameters
    /// - `before`: the sketch before the change.
    /// - `conics`: conics of this sketch.
    /// - `how`: the corner that is moved, and where to.
    ///
    /// # Returns
    /// None if none of them can be put back so.
    ///
    /// # Cost
    /// O(entities + constraints + points), and a copy of the sketch, which shares what does not change.
    pub(crate) fn conics_put_back(&self, before: Before<'_>, conics: &[EntityId], how: PutBack) -> Option<Sketch> {
        let fixed = self.points_fixed_by_constraints();
        let mut back = self.clone();
        let mut is_moved = false;
        for &id in conics {
            let Some(was) = before.solved.conic_as_it_was(id) else {
                continue;
            };
            let points = self.entity(id).geometry.conic();
            let now = points.map(|&p| self.point(p).position);
            if now.is_on_the_side_of(&was) {
                is_moved = true;
                continue;
            }
            let corner = how.corner(points);
            if self.is_held(corner) || fixed.contains(&corner) {
                continue;
            }
            if let Some(place) = how.place(&was, &now) {
                back.set_position(corner, place);
                is_moved = true;
            }
        }
        if !is_moved {
            return None;
        }
        let signs = self.signs_since(before.solved);
        let images = self
            .points()
            .filter(|(_, point)| point.copy.is_some() || point.instance.is_some());
        let images: Vec<SketchPointId> = images.map(|(id, _)| id).collect();
        back.place_images(images, &signs);
        back.put_shoulders_in_their_triangles(before.solved, &signs);
        Some(back)
    }
}

#[cfg(test)]
mod tests {
    use pm_numerics::{LINEAR_RESOLUTION, Vec2};

    use super::*;
    use crate::conic_tests::{conic, fullness, placed, points};
    use crate::test_support::{empty, fix};

    /// The conic of the ends (0, 0) and (10, 0) with the apex at (4, 6), 0.3 full, and the sketch in which its apex
    /// went to (5, −8) and its shoulder with it, no longer at its fullness.
    fn turned_over() -> (Sketch, Sketch, EntityId) {
        let mut before = empty();
        let id = conic(&mut before, Vec2::ZERO, Vec2::new(10.0, 0.0), Vec2::new(4.0, 6.0), 0.3);
        let mut after = before.clone();
        let c = points(&after, id);
        after.set_position(c.apex, Vec3::new(5.0, -8.0, 0.0));
        after.set_position(c.shoulder, Vec3::new(5.0, -7.0, 0.0));
        assert_eq!(after.overturned_conics(&before), [id]);
        (before, after, id)
    }

    fn put(after: &Sketch, before: &Sketch, id: EntityId, how: PutBack) -> Option<Sketch> {
        after.conics_put_back(before.into(), &[id], how)
    }

    #[test]
    fn one_corner_goes_back_and_the_shoulder_with_it() {
        let (before, after, id) = turned_over();
        let now = placed(&after, id);
        // The triangle before, its sides √52, √72 and 10, with the side that stays between the corners as they are.
        let was = placed(&before, id);
        for how in PutBack::ALL {
            let back = put(&after, &before, id, how).expect("a corner is free");
            let is = placed(&back, id);
            assert!(back.overturned_conics(&before).is_empty(), "{how:?}: {is:?}");
            assert!(
                (fullness(&back, id) - 0.3).abs() < 1e-12,
                "{how:?}: {}",
                fullness(&back, id)
            );
            let stays = [(is.start, now.start), (is.end, now.end), (is.apex, now.apex)];
            let moved = stays
                .iter()
                .filter(|(is, was)| is.dist(*was) > LINEAR_RESOLUTION)
                .count();
            assert_eq!(moved, 1, "{how:?}");
            assert!(
                how.corner(&is).dist(how.corner(&now)) > LINEAR_RESOLUTION,
                "{how:?}: its corner"
            );
            let lengths = |c: &ConicEntity<Vec3>| [c.start.dist(c.apex), c.end.dist(c.apex), c.start.dist(c.end)];
            let (of, to) = match how {
                PutBack::Mirrored => (lengths(&now), lengths(&is)),
                _ => (lengths(&was), lengths(&is)),
            };
            for k in 0..3 {
                assert!(
                    (to[k] * of[0] - of[k] * to[0]).abs() < 1e-9,
                    "{how:?}: {to:?} is not like {of:?}"
                );
            }
        }
    }

    #[test]
    fn a_corner_that_is_fixed_or_held_stays_and_so_does_its_conic() {
        let (before, mut after, id) = turned_over();
        let c = points(&after, id);
        fix(&mut after, c.apex);
        assert!(put(&after, &before, id, PutBack::Apex).is_none());
        assert!(put(&after, &before, id, PutBack::Mirrored).is_none());
        assert!(put(&after, &before, id, PutBack::End).is_some());
    }

    #[test]
    fn a_shoulder_that_left_its_way_alone_goes_back_alone() {
        let (before, _, id) = turned_over();
        let mut after = before.clone();
        after.set_position(points(&after, id).shoulder, Vec3::new(5.0, -1.0, 0.0));
        assert_eq!(after.overturned_conics(&before), [id]);
        for how in PutBack::ALL {
            let back = put(&after, &before, id, how).expect("the shoulder is free");
            let [is, was] = [&back, &before].map(|s| placed(s, id).to_array());
            assert!(
                is.iter().zip(was).all(|(is, was)| is.dist(was) < 1e-12),
                "{how:?}: {is:?}"
            );
        }
    }

    #[test]
    fn a_conic_of_one_place_is_not_put_back() {
        let (before, mut after, id) = turned_over();
        let c = points(&after, id);
        for p in c.to_array() {
            after.set_position(p, Vec3::X);
        }
        assert!(
            put(&after, &before, id, PutBack::Apex).is_none(),
            "its chord has no direction"
        );
    }
}
