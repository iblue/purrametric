//! A drag that comes out as if the pointer had gone slowly.
//!
//! A step of the pointer is short as a rule, and the solution closest to the sketch before it is the one the user sees
//! move ([`solve`]). A long step, e.g. of a fast pointer, may lose something in that solution: the middle of an arc
//! pulled half around its centre draws the ends together, a rounded corner pulled past a far end is turned over. The
//! pointer came along a way, though, and in short steps along it nothing of this happens. So such a drag is taken as
//! that way: what it pulls goes to its target in parts, each solved from the solution of the part before.
//!
//! What the pointer itself takes to nothing goes there in short steps as well, and through it: the end of a line pulled
//! past the other one turns the line around, and a segment of a cut corner that has no room beside the cut any more, or
//! an arc between two lines that come to go straight on, comes out on its other side. That is where the short steps
//! end, and it is taken.
//!
//! In a sketch in space the pointer is a line of sight, and its place on it a choice of the application
//! ([`crate::Pointer`]). Where the constraints keep what is pulled off that place, it goes to the line of sight. If
//! something would be lost there, it goes as far as nothing is, rather than away from the pointer as the user sees it.
//!
//! **Where a drag stops.** Where the target has no solution, the drag goes as far along the way as there is one. So it
//! does before a curve is lost ([`Sketch::lost_curve`]): a line without a length is parallel and tangent to every other
//! curve, an arc in space whose points lie on a straight line has its centre in every plane, and a spline that turns
//! back in a point is not drawn. A pointer that goes on past such a place takes the spline past it.

use pm_naming::Name;
use pm_numerics::{Comparison, LINEAR_RESOLUTION, compare_with_tolerance, sqrt};

use crate::entity::EntityGeometry;
use crate::error::SketchError;
use crate::followed::vanished;
use crate::id::{EntityId, SketchPointId};
use crate::runs_on::Among;
use crate::sketch::{Sketch, SketchSpace};
use crate::solve::{Diagnosis, DragPull, solve};

/// The number of the smallest parts of the way of a pointer: a part in which something is lost is halved down to a
/// 64th of the way, and what is lost in a part of that size is accepted. A choice, which bounds the solves of a drag: a
/// way in 64 equal parts loses something about as often as one in 16, so finer ones than these are not worth theirs.
const FINEST_PARTS: u32 = 64;

/// The part of the way of a pointer that is tried first, in the smallest ones: a sixteenth, the first part of the
/// solution of a changed sketch that is followed ([`pm_numerics::GN_PART`]). A drag that passes close by a centre turns
/// by much in one such part; it is halved where that loses something.
const FIRST_PART: u32 = 4;

/// How far off its target a pulled point may lie, as a share of its way there, to have reached it: a hundredth. What
/// follows a pulled point holds it back by [`pm_numerics::DRAG_WEIGHT`]⁻¹, 10⁻⁴, of the way of each unknown that does,
/// so the share leaves room for a hundred of them; a point that the constraints keep off by less is seen where the
/// pointer is.
const REACHED_SHARE: f64 = 0.01;

impl DragPull {
    /// The pull of a point to its line of sight instead of its target; any other pull as it is.
    fn by_sight(&self) -> DragPull {
        match *self {
            DragPull::Point {
                point,
                target,
                sight: Some(along),
            } => DragPull::Line {
                point,
                through: target,
                along,
            },
            DragPull::Point { .. } | DragPull::Line { .. } | DragPull::Radius { .. } => *self,
        }
    }
}

impl Sketch {
    /// The sketch with what `pulls` pull at its target, or as near to it as the constraints let it
    /// ([`Sketch::dragged_to_places`]). Where that leaves a point off a target that has a line of sight, each such
    /// point is pulled to its line instead; that is taken if it brings them nearer to their lines and loses no more.
    /// Where it is not, and the targets take the points farther from their lines than they are here, they go towards
    /// the lines as far as nothing is lost.
    ///
    /// # Errors
    /// Those of [`Sketch::dragged_to_places`] for the targets.
    ///
    /// # Cost
    /// That of [`Sketch::dragged_to_places`], twice where a target is not reached, and that of [`Sketch::along`] more
    /// where the points would go away from their lines.
    pub(crate) fn dragged(&self, pulls: &[DragPull]) -> Result<Sketch, SketchError> {
        let placed = self.dragged_to_places(pulls)?;
        if pulls.iter().all(|pull| self.has_reached(&placed, pull)) {
            return Ok(placed);
        }
        let lines: Vec<DragPull> = pulls.iter().map(DragPull::by_sight).collect();
        let of_points = || lines.iter().filter(|pull| matches!(pull, DragPull::Line { .. }));
        let off_the_lines = |sketch: &Sketch| -> f64 { of_points().map(|pull| sketch.off_the_target(pull)).sum() };
        let is_nearer = |a: &Sketch, b: &Sketch| match compare_with_tolerance(
            off_the_lines(a),
            off_the_lines(b),
            LINEAR_RESOLUTION,
        ) {
            Comparison::Less => true,
            Comparison::Within | Comparison::Greater => false,
        };
        if let Ok(seen) = self.dragged_to_places(&lines)
            && is_nearer(&seen, &placed)
            && seen.losses(self) <= placed.losses(self)
        {
            return Ok(seen);
        }
        Ok(match is_nearer(self, &placed) {
            true => self.along(&lines, |_| false).0,
            false => placed,
        })
    }

    /// Whether `dragged`, the solution of a drag of this sketch, has what `pull` pulls where it is wanted
    /// ([`REACHED_SHARE`]), or `pull` knows no line of sight to follow instead.
    fn has_reached(&self, dragged: &Sketch, pull: &DragPull) -> bool {
        let DragPull::Point {
            point,
            target,
            sight: Some(_),
        } = *pull
        else {
            return true;
        };
        let off = dragged.point(point).position.dist(target);
        let way = self.point(point).position.dist(target);
        match compare_with_tolerance(off, REACHED_SHARE * way, LINEAR_RESOLUTION) {
            Comparison::Less | Comparison::Within => true,
            Comparison::Greater => false,
        }
    }

    /// How far what a pull pulls is off its target: a point off a place or a line, a radius off a length.
    fn off_the_target(&self, pull: &DragPull) -> f64 {
        match *pull {
            DragPull::Point { point, target, .. } => {
                let target = match self.space() {
                    SketchSpace::Planar => target.xy().with_z(0.0),
                    SketchSpace::Spatial => target,
                };
                self.point(point).position.dist(target)
            }
            DragPull::Line { point, through, along } => {
                let at = self.point(point).position;
                at.dist(at.nearest_on_line(through, along))
            }
            DragPull::Radius { circle, target } => (self.radius_of(circle) - target).abs(),
        }
    }

    /// The radius of a circle that is pulled.
    fn radius_of(&self, circle: EntityId) -> f64 {
        match &self.entity(circle).geometry {
            EntityGeometry::Circle(circle) => circle.radius,
            _ => unreachable!("a pull on a radius pulls a circle"),
        }
    }

    /// The sketch with what `pulls` pull at its target, or as near to it as the constraints let it: the solution
    /// closest to this sketch; where that loses something ([`Sketch::losses`]), the one at the end of the way of the
    /// pointer ([`Sketch::along`]), if it loses less; where there is none, the one as far along that way as there is.
    ///
    /// # Errors
    /// Those of [`Sketch::step`] to the targets, where not even the first 64th of the way has a solution.
    ///
    /// # Cost
    /// That of [`Sketch::step`] and of [`Sketch::losses`]; where something is lost, that of [`Sketch::along`] more.
    fn dragged_to_places(&self, pulls: &[DragPull]) -> Result<Sketch, SketchError> {
        let direct = match self.step(pulls) {
            Ok(direct) => direct,
            Err(error) => {
                return match self.along(pulls, |_| true) {
                    (_, 0) => Err(error),
                    (end, _) => Ok(end),
                };
            }
        };
        let lost = direct.losses(self);
        if lost == 0 {
            return Ok(direct);
        }
        let loses_less = |sketch: &Sketch| sketch.losses(self) < lost;
        let (end, done) = self.along(pulls, loses_less);
        Ok(match done == FINEST_PARTS && loses_less(&end) {
            true => end,
            false => direct,
        })
    }

    /// The solution closest to this sketch with what `pulls` pull at its target.
    ///
    /// # Errors
    /// Those of [`solve`]; [`SketchError::Degenerate`] with a curve that is lost ([`Sketch::lost_curve`]);
    /// [`SketchError::NotConverged`] where the solution has what is pulled farther from its target than this sketch
    /// does. It is not the closest one then, as this sketch solves the constraints as well.
    ///
    /// # Cost
    /// That of [`solve`].
    fn step(&self, pulls: &[DragPull]) -> Result<Sketch, SketchError> {
        let solved = solve(self, self.into(), pulls, Diagnosis::Worst)?.sketch;
        if let Some(curve) = solved.lost_curve(|id| self.entity_curve(id).is_ok()) {
            return Err(SketchError::Degenerate(curve.clone()));
        }
        // The root of the sum of squares, which the closest solution makes the least, as a length.
        let off = |sketch: &Sketch| {
            let squares = pulls.iter().map(|pull| sketch.off_the_target(pull));
            sqrt(squares.fold(0.0, |sum, off| sum + off * off))
        };
        match compare_with_tolerance(off(&solved), off(self), LINEAR_RESOLUTION) {
            Comparison::Less | Comparison::Within => Ok(solved),
            Comparison::Greater => Err(SketchError::NotConverged(None)),
        }
    }

    /// The first curve that gives none ([`Sketch::entity_curve`]) though it had one, and is not to be left so:
    ///
    /// - A line whose ends lie on each other while a constraint relates it to another curve, e.g. a tangency: it has no
    ///   direction, so the condition holds whatever it does, and nothing brings it back. Any other line goes through
    ///   nothing.
    /// - In space an arc whose points lie on one straight line: they tell no plane, in which its centre would have to
    ///   lie. An arc in the plane comes out on its other side.
    /// - A spline that turns back in a point, or whose points lie on each other: it is not drawn, bounds nothing, and
    ///   has no direction there that a relation could hold.
    ///
    /// # Parameters
    /// - `had_curve`: whether an entity of this sketch gave a curve before; asked only of one that gives none.
    ///
    /// # Cost
    /// O(entities + constraints), and per spline its curve.
    pub(crate) fn lost_curve(&self, had_curve: impl Fn(EntityId) -> bool) -> Option<&Name> {
        let is_lost = |id| self.entity_curve(id).is_err() && had_curve(id);
        let directs_another = |id| {
            let mut on = self.constraints_on_entity(id).into_iter();
            on.any(|c| self.constraint(c).constraint.entities().len() > 1)
        };
        let is_dead = |id, geometry: &EntityGeometry<SketchPointId>| match geometry {
            EntityGeometry::Arc(_) => self.space() == SketchSpace::Spatial && is_lost(id),
            EntityGeometry::Line(_) => is_lost(id) && directs_another(id),
            EntityGeometry::InterpolatingSpline(_) | EntityGeometry::ControlPointSpline(_) => is_lost(id),
            _ => false,
        };
        let dead = self.entities().find(|(id, entity)| is_dead(*id, &entity.geometry));
        dead.map(|(_, entity)| &entity.name)
    }

    /// The way on which `pulls` pull straight from where they are to their targets, in parts of a sixteenth of it, each
    /// solved from the solution of the part before. A part in which something is lost, or which has no solution, is
    /// halved down to a 64th. The way ends before such a part that has no solution, or whose solution `goes_on`
    /// refuses.
    ///
    /// # Returns
    /// The sketch where the way ends, and how many 64ths of it are done.
    ///
    /// # Cost
    /// That of [`Sketch::step`] and of [`Sketch::losses`] per part, at most three times [`FINEST_PARTS`], and `goes_on`
    /// per part of a 64th in which something is lost.
    fn along(&self, pulls: &[DragPull], goes_on: impl Fn(&Sketch) -> bool) -> (Sketch, u32) {
        let mut now = self.clone();
        let (mut done, mut part) = (0, FIRST_PART);
        while done < FINEST_PARTS {
            part = part.min(FINEST_PARTS - done);
            let share = f64::from(done + part) / f64::from(FINEST_PARTS);
            let next = now.step(&self.part_way(pulls, share));
            let loses = next.as_ref().map_or(true, |next| next.losses(&now) > 0);
            if loses && part > 1 {
                part /= 2;
                continue;
            }
            match next {
                Ok(next) if !loses || goes_on(&next) => now = next,
                Ok(_) | Err(_) => break,
            }
            done += part;
            part = FIRST_PART;
        }
        (now, done)
    }

    /// `pulls` with their targets at the share `share` of the way to them from where this sketch has what they pull.
    fn part_way(&self, pulls: &[DragPull], share: f64) -> Vec<DragPull> {
        let part = |pull: &DragPull| match *pull {
            DragPull::Point { point, target, sight } => {
                let from = self.point(point).position;
                DragPull::Point {
                    point,
                    target: from + (target - from) * share,
                    sight,
                }
            }
            DragPull::Line { point, through, along } => {
                let from = self.point(point).position;
                let there = from.nearest_on_line(through, along);
                DragPull::Line {
                    point,
                    through: from + (there - from) * share,
                    along,
                }
            }
            DragPull::Radius { circle, target } => {
                let radius = self.radius_of(circle);
                DragPull::Radius {
                    circle,
                    target: radius + (target - radius) * share,
                }
            }
        };
        pulls.iter().map(part).collect()
    }

    /// How much of `before` is lost in this sketch, a solution from there: the sizes of which little or nothing is left
    /// ([`vanished`]), the curves that leave another one to another side ([`Sketch::hinges`]) and the corners that were
    /// cut and are not on their side any more ([`Sketch::overturned_corners`]).
    ///
    /// # Preconditions
    /// Both have the same points, entities and constraints.
    ///
    /// # Cost
    /// The sum of those three.
    fn losses(&self, before: &Sketch) -> usize {
        let flips = self.hinges(before.into(), Among::Moved);
        flips.iter().filter(|hinge| hinge.has_flipped).count()
            + self.overturned_corners(before).len()
            + vanished(before, self).len()
    }
}

#[cfg(test)]
mod tests {
    use pm_numerics::{Vec3, cos, sin};

    use super::*;
    use crate::edit::{SketchEdit, SketchRef};
    use crate::test_support::{arc, circle, empty, fix, line, point};

    fn on_a_circle(radius: f64, degrees: f64) -> Vec3 {
        let angle = degrees.to_radians();
        Vec3::new(radius * cos(angle), radius * sin(angle), 0.0)
    }

    fn at(s: &Sketch, p: SketchPointId) -> Vec3 {
        s.point(p).position
    }

    #[test]
    fn an_arc_whose_middle_is_pulled_around_its_centre_in_one_step_keeps_its_ends_apart() {
        for opening in [30.0, 120.0] {
            let mut s = empty();
            let place = |s: &mut Sketch, p: Vec3| point(s, p.x, p.y);
            let centre = place(&mut s, Vec3::ZERO);
            let [start, mid, end] = [0.0, opening / 2.0, opening].map(|d| place(&mut s, on_a_circle(30.0, d)));
            arc(&mut s, centre, start, mid, end);
            let was = at(&s, start).dist(at(&s, end));
            for target in (0..36).map(|k| on_a_circle(30.0, 10.0 * f64::from(k))) {
                let pulls = [DragPull::Point {
                    point: mid,
                    target,
                    sight: None,
                }];
                let dragged = s.dragged(&pulls).expect("the arc is free");
                assert!(at(&dragged, mid).dist(target) < 0.1, "the middle follows the pointer");
                let is = at(&dragged, start).dist(at(&dragged, end));
                assert!(is > 0.1 * was, "{opening}° to {target:?}: {is} left of {was}");
            }
        }
    }

    /// Two lines from a corner, 50 long along x and 40 long at 40° to it, rounded there, with the arc.
    fn rounded(radius: f64) -> (Sketch, EntityId) {
        let mut s = empty();
        let corner = point(&mut s, 0.0, 0.0);
        for far in [on_a_circle(50.0, 0.0), on_a_circle(40.0, 40.0)] {
            let far = point(&mut s, far.x, far.y);
            line(&mut s, corner, far);
        }
        let corner = SketchRef::Name(s.point(corner).name.clone());
        let (s, _) = s.edit(&[SketchEdit::Fillet { corner, radius }]).expect("it fits");
        let round = s.entities().find(|(_, e)| matches!(e.geometry, EntityGeometry::Arc(_)));
        let round = round.expect("the round").0;
        (s, round)
    }

    #[test]
    fn a_rounded_corner_pulled_far_at_a_point_of_its_arc_in_one_step_is_not_turned_over() {
        for radius in [3.0, 8.0] {
            let (s, round) = rounded(radius);
            let arc = s.entity(round).geometry.arc().clone();
            for pulled in [arc.start, arc.mid, arc.end, arc.center] {
                for (way, k) in [15.0, 30.0, 60.0]
                    .into_iter()
                    .flat_map(|way| (0..12).map(move |k| (way, k)))
                {
                    let target = at(&s, pulled) + on_a_circle(way, 7.0 + 30.0 * f64::from(k));
                    let dragged = s
                        .dragged(&[DragPull::Point {
                            point: pulled,
                            target,
                            sight: None,
                        }])
                        .expect("it is free");
                    let case = format!("radius {radius}, {pulled:?} by {way} mm, direction {k}");
                    assert!(dragged.overturned_corners(&s).is_empty(), "{case}: the corner");
                    let hinges = dragged.hinges((&s).into(), Among::Moved);
                    assert!(hinges.iter().all(|hinge| !hinge.has_flipped), "{case}: a tangency");
                }
            }
        }
    }

    #[test]
    fn a_segment_beside_a_cut_that_the_pointer_takes_through_nothing_is_turned_over_without_a_jump_and_comes_back() {
        // The far ends are held, and the sharp corner goes along the first line towards its far end: the arc needs
        // 8 / tan(w / 2) on both lines for the angle w between them, and there is ever less of the first one.
        const STEPS: u32 = 1000;
        let mut s = empty();
        let [corner, right, up] = [(0.0, 0.0), (50.0, 0.0), (0.0, 40.0)].map(|(x, y)| point(&mut s, x, y));
        let first = line(&mut s, corner, right);
        line(&mut s, corner, up);
        for far in [right, up] {
            fix(&mut s, far);
        }
        let name = SketchRef::Name(s.point(corner).name.clone());
        let (s, _) = s
            .edit(&[SketchEdit::Fillet {
                corner: name,
                radius: 8.0,
            }])
            .expect("it fits");
        let to_x = |s: &Sketch, x: f64| {
            let target = Vec3::new(x, 0.0, 0.0);
            s.dragged(&[DragPull::Point {
                point: corner,
                target,
                sight: None,
            }])
            .expect("the corner is free")
        };
        let positions = |s: &Sketch| -> Vec<Vec3> { s.points().map(|(_, p)| p.position).collect() };
        let length = |s: &Sketch| {
            let (start, end) = s.entity(first).geometry.ends().expect("a line");
            at(s, start).dist(at(s, end))
        };
        let step = 50.0 / f64::from(STEPS);
        let mut steps = vec![s.clone()];
        for k in 1..=STEPS {
            let now = &steps[steps.len() - 1];
            let next = to_x(now, step * f64::from(k));
            let moves = positions(now).into_iter().zip(positions(&next));
            let furthest = moves.fold(0.0, |most: f64, (a, b)| most.max(a.dist(b)));
            assert!(furthest < 5.0 * step, "step {k}: {furthest}");
            if next.losses(now) > 0 {
                assert!(length(now) < 5.0 * step && length(&next) < 5.0 * step, "step {k}");
            }
            steps.push(next);
        }
        let end = &steps[steps.len() - 1];
        assert_eq!(end.overturned_corners(&s).len(), 1);
        assert_eq!(to_x(&s, 50.0).overturned_corners(&s).len(), 1, "in one step as well");
        let back = (0..STEPS)
            .rev()
            .fold(end.clone(), |now, k| to_x(&now, step * f64::from(k)));
        assert!(back.overturned_corners(&s).is_empty());
        for (was, is) in positions(&s).into_iter().zip(positions(&back)) {
            assert!(was.dist(is) < 1e-3, "{was:?} came back to {is:?}");
        }
    }

    #[test]
    fn a_way_goes_straight_from_where_a_point_and_a_radius_are_to_their_targets() {
        let mut s = empty();
        let centre = point(&mut s, 1.0, 2.0);
        let round = circle(&mut s, centre, 4.0);
        let pulls = [
            DragPull::Point {
                point: centre,
                target: Vec3::new(9.0, 2.0, 0.0),
                sight: None,
            },
            DragPull::Radius {
                circle: round,
                target: 8.0,
            },
        ];
        assert_eq!(s.part_way(&pulls, 1.0), pulls);
        let half = s.part_way(&pulls, 0.5);
        assert_eq!(
            half[0],
            DragPull::Point {
                point: centre,
                target: Vec3::new(5.0, 2.0, 0.0),
                sight: None,
            }
        );
        assert_eq!(
            half[1],
            DragPull::Radius {
                circle: round,
                target: 6.0
            }
        );
        let (along, _) = s.along(&pulls, |_| true);
        assert!(at(&along, centre).dist(Vec3::new(9.0, 2.0, 0.0)) < 1e-3);
        assert_eq!(along.losses(&s), 0);
    }

    #[test]
    fn what_the_pointer_takes_to_nothing_itself_goes_there() {
        // An end of a line pulled onto the other one: in short steps as well nothing is left of the line.
        let mut s = empty();
        let (a, b) = (point(&mut s, 0.0, 0.0), point(&mut s, 10.0, 0.0));
        line(&mut s, a, b);
        let pulls = [DragPull::Point {
            point: b,
            target: Vec3::ZERO,
            sight: None,
        }];
        let dragged = s.dragged(&pulls).expect("it is free");
        assert!(at(&dragged, a).dist(at(&dragged, b)) <= LINEAR_RESOLUTION);
        assert_eq!(dragged.losses(&s), 1);
    }
}
