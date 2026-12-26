//! An arc that a drag draws anew from the curve it runs on from.
//!
//! An arc that runs on smoothly from another curve at one end is told by that end, the direction in which it leaves
//! there and its other end. Where the pointer drags the other end, the closest solution mostly follows it. In two
//! places it does not, and the arc is drawn anew from these three ([`Sketch::with_arcs_anew`]):
//!
//! - **Over the line along which the arc leaves.** The arc comes out bent to the other side. Between the two lies the
//!   straight line, an arc whose centre is infinitely far away, and no way of its points leads there: the closest
//!   solutions draw the two ends together instead, until nothing is left of the arc. There its conditions hold wherever
//!   its centre lies, so that nothing leads out again.
//! - **Beside that line, with the first end held.** The arc is nearly straight and its centre far away. A small step of
//!   the pointer asks for a long way of the centre, which the closest solution does not go: the arc stays behind.
//!
//! There are many arcs on the other side where the first end can slide along the line. As the pointer comes near the
//! line the closest solution keeps the radius and lets that end slide, so the arc on the other side has the same
//! radius: a small arc becomes its mirror image. Where none of this radius reaches the pointer, or the end cannot
//! slide, the end stays ([`Keeping`]).
//!
//! With the pointer beside the line behind the first end, the arc that keeps this end is nearly a whole circle, as
//! large as one likes. None is drawn there ([`WIDEST`]): the arc stays as it was until the pointer is farther away.
//!
//! An arc that runs on at both ends has a way through nothing, as at a rounded corner whose lines come to go straight
//! on and bend to the other side, and is none of these.
use std::collections::{BTreeMap, BTreeSet};

use pm_numerics::{ANGULAR_RESOLUTION, Comparison, LINEAR_RESOLUTION, Vec3, classify, compare_with_tolerance, sqrt};

use crate::entity::{ArcEntity, EntityGeometry};
use crate::id::{EntityId, SketchPointId};
use crate::sketch::Sketch;

/// The largest radius over the distance between its ends of an arc of more than a half circle that is drawn anew from
/// the place of its first end: such an arc leaves open at least 2·asin(1/6), about 19°, and is at most 6 times as wide
/// as its ends are apart. With the pointer nearer to the line behind the start, a small step of it would change the
/// size of the arc many times over.
const WIDEST: f64 = 3.0;

/// An arc of the user that runs on smoothly from another curve at one of its ends and at that alone.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct ArcFrom {
    /// The arc.
    pub(crate) arc: EntityId,
    /// The curve it runs on from.
    other: EntityId,
    /// The end of the arc that lies on that curve.
    kept: SketchPointId,
    /// Its other end.
    free: SketchPointId,
}

/// What an arc keeps that is drawn anew (see the module).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Keeping {
    /// Its radius, where it comes to the other side of the line; the end that runs on slides along the line. Where no
    /// arc of that radius reaches the place of the other end, there is none.
    Radius,
    /// The place of the end that runs on, on either side of the line.
    End,
}

impl Keeping {
    /// Both, in the order they are tried.
    pub(crate) const ALL: [Keeping; 2] = [Keeping::Radius, Keeping::End];
}

impl Sketch {
    /// The arcs of the user that run on smoothly from another curve at one end alone, ascending by ID. Where one does
    /// so from several curves at the same end, the first constraint tells the curve.
    ///
    /// # Cost
    /// O(constraints · points of their curves + arcs · log arcs).
    pub(crate) fn arcs_from_one_end(&self) -> Vec<ArcFrom> {
        // Per arc how it runs on, none where it does so at both ends.
        let mut found: BTreeMap<EntityId, Option<ArcFrom>> = BTreeMap::new();
        for (_, constraint) in self.constraints() {
            let Some(([a, b], _)) = constraint.constraint.smooth_joint() else {
                continue;
            };
            let Some(point) = self.common_point(a, b) else {
                continue;
            };
            for (arc, other) in [(a, b), (b, a)] {
                let entity = self.entity(arc);
                let EntityGeometry::Arc(ArcEntity { start, end, .. }) = entity.geometry else {
                    continue;
                };
                let free = match point {
                    _ if point == start => end,
                    _ if point == end => start,
                    _ => continue,
                };
                if entity.is_derived() || entity.copy.is_some() || entity.instance.is_some() {
                    continue;
                }
                let from = ArcFrom {
                    arc,
                    other,
                    kept: point,
                    free,
                };
                let known = found.entry(arc).or_insert(Some(from));
                if known.is_some_and(|known| known.kept != point) {
                    *known = None;
                }
            }
        }
        found.into_values().flatten().collect()
    }

    /// This sketch with the points of `places` at their places and every arc whose end these move drawn anew to it (see
    /// the module), not solved, with those arcs; none if there is no such arc. A point that no solve moves
    /// ([`Sketch::is_fixed`]) stays where it is, and an arc that would have to move one is not drawn anew.
    ///
    /// # Preconditions
    /// The points of `places` exist in this sketch.
    ///
    /// # Cost
    /// That of [`Sketch::arcs_from_one_end`] and O(log places) per arc.
    pub(crate) fn with_arcs_anew(
        &self,
        places: &[(SketchPointId, Vec3)],
        keeping: Keeping,
    ) -> Option<(Sketch, Vec<EntityId>)> {
        let mut moved = self.clone();
        let mut is_moved = BTreeSet::new();
        for &(point, place) in places.iter().filter(|(point, _)| !self.is_fixed(*point)) {
            moved.set_position(point, place);
            is_moved.insert(point);
        }
        let mut anew = Vec::new();
        let follows = |from: &ArcFrom| {
            let arc = self.entity(from.arc).geometry.arc();
            is_moved.contains(&from.free) && !self.is_fixed(arc.center) && !self.is_fixed(arc.mid)
        };
        for from in self.arcs_from_one_end().into_iter().filter(follows) {
            if let Some([kept, center, mid]) = self.drawn_anew(&moved, from, keeping) {
                let arc = self.entity(from.arc).geometry.arc().clone();
                moved.set_position(from.kept, kept);
                moved.set_position(arc.center, center);
                moved.set_position(arc.mid, mid);
                anew.push(from.arc);
            }
        }
        (!anew.is_empty()).then_some((moved, anew))
    }

    /// The end that runs on, the centre and the middle of the arc `from` drawn anew in `moved`, this sketch with some
    /// of its points moved; none where there is no arc that keeps what `keeping` says, where it would be too wide
    /// ([`WIDEST`]), where its end lies on the line along which it leaves, or where a curve has no direction there.
    fn drawn_anew(&self, moved: &Sketch, from: ArcFrom, keeping: Keeping) -> Option<[Vec3; 3]> {
        let leaving = |sketch: &Sketch, curve| sketch.leaving(curve, from.kept).map(|leaving| leaving.along);
        let chord = |sketch: &Sketch| sketch.point(from.free).position - sketch.point(from.kept).position;
        let along = leaving(self, from.arc)?;
        // On from the other curve or folded back over it, as the arc leaves it here.
        let on = leaving(moved, from.other)?;
        let now = match classify(along.dot(leaving(self, from.other)?), ANGULAR_RESOLUTION) {
            Comparison::Greater => on,
            Comparison::Less => -on,
            Comparison::Within => return None,
        };
        let place = |sketch: &Sketch, point| sketch.point(point).position;
        let (start, end) = (place(moved, from.kept), place(moved, from.free));
        let beside = chord(moved).perpendicular_to(now);
        let height = beside.length();
        match classify(height, LINEAR_RESOLUTION) {
            Comparison::Greater => {}
            Comparison::Less | Comparison::Within => return None,
        }
        match keeping {
            Keeping::Radius if self.is_fixed(from.kept) => None,
            Keeping::Radius => {
                // The centre tells the side to which the arc is bent, however short it has become.
                let center = place(self, self.entity(from.arc).geometry.arc().center);
                let to_the_center = center - place(self, from.kept);
                match classify(to_the_center.dot(beside), LINEAR_RESOLUTION * height) {
                    Comparison::Less => {}
                    Comparison::Within | Comparison::Greater => return None,
                }
                let (was_ahead, ahead) = (chord(self).dot(along), chord(moved).dot(now));
                let kept = start + now * slide_of_radius(to_the_center.length(), was_ahead, ahead, height)?;
                let (center, mid) = Vec3::arc_leaving(kept, now, end)?;
                Some([kept, center, mid])
            }
            Keeping::End => {
                let (center, mid) = Vec3::arc_leaving(start, now, end)?;
                let is_wide = match classify(chord(moved).dot(now), LINEAR_RESOLUTION) {
                    Comparison::Less => {
                        let widest = WIDEST * start.dist(end);
                        match compare_with_tolerance(start.dist(center), widest, LINEAR_RESOLUTION) {
                            Comparison::Greater => true,
                            Comparison::Less | Comparison::Within => false,
                        }
                    }
                    Comparison::Within | Comparison::Greater => false,
                };
                (!is_wide).then_some([start, center, mid])
            }
        }
    }
}

/// How far the start of an arc slides along the line it leaves along, for the arc to have `radius` and to end `ahead`
/// of where it starts now and `height` beside the line; none where no arc of that radius does.
///
/// The centre lies `radius` beside the line at the slide s, so (ahead − s)² + (height − radius)² = radius². Of the two
/// solutions the one is taken with the end on the same side of the start, before it or behind, as it was with the end
/// `was_ahead` of the start.
fn slide_of_radius(radius: f64, was_ahead: f64, ahead: f64, height: f64) -> Option<f64> {
    let half_chord = match compare_with_tolerance(height, 2.0 * radius, LINEAR_RESOLUTION) {
        Comparison::Less => sqrt(height * (2.0 * radius - height)),
        Comparison::Within | Comparison::Greater => return None,
    };
    match classify(was_ahead, LINEAR_RESOLUTION) {
        Comparison::Greater => Some(ahead - half_chord),
        Comparison::Less => Some(ahead + half_chord),
        Comparison::Within => None,
    }
}

#[cfg(test)]
mod tests {
    use pm_numerics::{cos, sin};

    use super::*;
    use crate::constraint::{Constraint, GeometricConstraint as G};
    use crate::sketch::SketchSpace;
    use crate::solve::DragPull;
    use crate::test_support::{arc, constrain, empty, fix, ground, line, point, sketch_name, with_model};

    /// What holds the line that an arc runs on from.
    #[derive(Clone, Copy, Debug, PartialEq)]
    enum Held {
        /// Its far end and its direction: the arc's start slides along it.
        Direction,
        /// Both its ends.
        Ends,
    }

    /// A line along y from (0, −60) up to the origin and an arc that runs on from there to the left.
    struct Continued {
        sketch: Sketch,
        line: EntityId,
        arc: EntityId,
        center: SketchPointId,
        start: SketchPointId,
        end: SketchPointId,
    }

    impl Continued {
        /// With an arc of the radius `radius` over `sweep` degrees, whose geometry begins at its free end if
        /// `is_reversed`.
        fn new(space: SketchSpace, held: Held, radius: f64, sweep: f64, is_reversed: bool) -> Continued {
            let mut s = match space {
                SketchSpace::Planar => empty(),
                SketchSpace::Spatial => Sketch::new_spatial(sketch_name(), ground()),
            };
            let on = |degrees: f64| {
                let angle = degrees.to_radians();
                (radius * (cos(angle) - 1.0), radius * sin(angle))
            };
            let places = [(0.0, -60.0), (0.0, 0.0), on(sweep / 2.0), on(sweep), (-radius, 0.0)];
            let [far, start, mid, end, center] = places.map(|(x, y)| point(&mut s, x, y));
            let line = line(&mut s, far, start);
            let (first, last) = if is_reversed { (end, start) } else { (start, end) };
            let arc = arc(&mut s, center, first, mid, last);
            let tangent = G::Tangent {
                curve_a: line,
                curve_b: arc,
            };
            constrain(&mut s, Constraint::Geometric(tangent));
            fix(&mut s, far);
            match held {
                Held::Direction => {
                    constrain(&mut s, Constraint::Geometric(G::VerticalLine { line }));
                }
                Held::Ends => fix(&mut s, start),
            }
            Continued {
                sketch: s,
                line,
                arc,
                center,
                start,
                end,
            }
        }

        fn at(&self, point: SketchPointId) -> Vec3 {
            self.sketch.point(point).position
        }

        fn radius(&self) -> f64 {
            self.at(self.center).dist(self.at(self.start))
        }

        /// The distance between the ends of the arc.
        fn size(&self) -> f64 {
            self.at(self.start).dist(self.at(self.end))
        }

        /// Drags the free end straight to (x, y) in `steps`, in space with the pointer seen from the side.
        fn drag(&mut self, (x, y): (f64, f64), steps: u32) {
            let (begun, target) = (self.at(self.end), Vec3::new(x, y, 0.0));
            let aside = Vec3::new(0.3, 0.5, -0.8).normalized();
            for step in 1..=steps {
                let pull = DragPull::Point {
                    point: self.end,
                    target: begun + (target - begun) * (f64::from(step) / f64::from(steps)),
                    sight: aside.filter(|_| self.sketch.space() == SketchSpace::Spatial),
                };
                self.sketch = self.sketch.dragged(&[pull]).expect("the end is free");
            }
        }

        /// Asserts that the arc ends at (x, y), up to a hundredth of the longest step of these tests, 50 long, bent to
        /// that side of the line, and runs on from it.
        fn assert_runs_on_to(&self, (x, y): (f64, f64), what: &str) {
            let end = self.at(self.end);
            assert!(
                end.dist(Vec3::new(x, y, 0.0)) < 0.5,
                "{what}: the end follows, it is at {end:?}"
            );
            let bent = self.at(self.center).x - self.at(self.start).x;
            assert!(bent * x > 0.0, "{what}: bent by {bent} to reach {x}");
            let leaving = |curve| {
                self.sketch
                    .leaving(curve, self.start)
                    .expect("it has a direction")
                    .along
            };
            let (of_line, of_arc) = (leaving(self.line), leaving(self.arc));
            assert!(
                of_line.dot(of_arc) < -0.999,
                "{what}: {of_arc:?} goes on from {of_line:?}"
            );
            assert!(self.size() > 1.0, "{what}: something is left of the arc");
        }
    }

    #[test]
    fn an_arc_dragged_over_the_line_it_continues_comes_out_on_the_other_side_and_back() {
        for space in [SketchSpace::Planar, SketchSpace::Spatial] {
            for held in [Held::Direction, Held::Ends] {
                for (sweep, is_reversed) in [(60.0, false), (150.0, true), (217.0, false), (250.0, true)] {
                    for steps in [1, 6, 40] {
                        let what = format!("{space:?}, {held:?}, {sweep}°, {steps} steps");
                        let mut c = Continued::new(space, held, 16.0, sweep, is_reversed);
                        let begun = c.at(c.end);
                        for to in [(24.0, 9.0), (begun.x, begun.y), (19.0, -20.0), (begun.x, begun.y)] {
                            c.drag(to, steps);
                            c.assert_runs_on_to(to, &what);
                        }
                    }
                }
            }
        }
    }

    #[test]
    fn a_small_arc_comes_out_as_its_mirror_image_where_its_start_can_slide() {
        for space in [SketchSpace::Planar, SketchSpace::Spatial] {
            let mut c = Continued::new(space, Held::Direction, 16.0, 60.0, false);
            c.drag((-1.0, 14.0), 20);
            let (radius, start) = (c.radius(), c.at(c.start));
            c.drag((1.0, 14.0), 1);
            c.assert_runs_on_to((1.0, 14.0), "over the line");
            assert!(
                (c.radius() - radius).abs() < 0.01 * radius,
                "{} after {radius}",
                c.radius()
            );
            assert!(c.at(c.start).dist(start) < 0.1, "{:?} after {start:?}", c.at(c.start));
        }
    }

    #[test]
    fn something_is_left_of_an_arc_dragged_onto_the_line_and_it_goes_on_from_there() {
        for held in [Held::Direction, Held::Ends] {
            for beyond in [20.0, -20.0] {
                let mut c = Continued::new(SketchSpace::Planar, held, 16.0, 60.0, false);
                c.drag((0.0, 14.0), 10);
                assert!(c.size() > 0.01, "{held:?}: {} is left", c.size());
                c.drag((beyond, 14.0), 10);
                c.assert_runs_on_to((beyond, 14.0), "on from the line");
            }
        }
    }

    #[test]
    fn a_nearly_straight_arc_follows_the_pointer() {
        let mut c = Continued::new(SketchSpace::Planar, Held::Ends, 16.0, 60.0, false);
        c.drag((0.05, 22.0), 8);
        assert!(c.radius() > 1000.0, "nearly straight, with the radius {}", c.radius());
        c.drag((6.0, 22.0), 1);
        c.assert_runs_on_to((6.0, 22.0), "away from the line");
    }

    #[test]
    fn beside_the_line_behind_its_start_the_arc_waits_until_the_pointer_is_farther_away() {
        for steps in [1, 25] {
            let mut c = Continued::new(SketchSpace::Planar, Held::Ends, 16.0, 217.0, false);
            // The arc from the start to there is all but 4° of a circle of the radius 450.
            let near = [(c.end, Vec3::new(1.0, -30.0, 0.0))];
            assert!(c.sketch.with_arcs_anew(&near, Keeping::End).is_none());
            c.drag((1.0, -30.0), steps);
            let bent = c.at(c.center).x - c.at(c.start).x;
            assert!(bent < 0.0, "{steps} steps: it waits on its own side");
            c.drag((25.0, -30.0), steps);
            c.assert_runs_on_to((25.0, -30.0), "farther away");
        }
    }

    #[test]
    fn an_arc_that_no_arc_of_its_radius_can_follow_keeps_its_start() {
        let c = Continued::new(SketchSpace::Planar, Held::Direction, 5.0, 60.0, false);
        let places = [(c.end, Vec3::new(30.0, 8.0, 0.0))];
        assert!(c.sketch.with_arcs_anew(&places, Keeping::Radius).is_none());
        let (drawn, arcs) = c
            .sketch
            .with_arcs_anew(&places, Keeping::End)
            .expect("one from its start");
        assert_eq!(arcs, [c.arc]);
        let at = |p| drawn.point(p).position;
        assert_eq!(at(c.start), c.at(c.start));
        assert!((at(c.center).dist(at(c.start)) - at(c.center).dist(at(c.end))).abs() < 1e-9);
        // On its own side it keeps nothing but its start, and on the line there is none.
        let beside = [(c.end, Vec3::new(-4.0, 8.0, 0.0))];
        assert!(c.sketch.with_arcs_anew(&beside, Keeping::Radius).is_none());
        assert!(c.sketch.with_arcs_anew(&beside, Keeping::End).is_some());
        let straight = [(c.end, Vec3::new(0.0, 8.0, 0.0))];
        for keeping in Keeping::ALL {
            assert!(c.sketch.with_arcs_anew(&straight, keeping).is_none());
        }
        // An arc whose start is moved is none that a drag draws anew.
        assert!(c.sketch.with_arcs_anew(&[(c.start, Vec3::Y)], Keeping::End).is_none());
    }

    #[test]
    fn what_no_solve_moves_stays_where_it_is() {
        // A line of the model up to the origin of the sketch, and an arc on from its end.
        let (mut s, lines) = with_model(&[(1, Vec3::new(5.0, -60.0, 0.0), Vec3::new(5.0, 3.0, 0.0))]);
        let EntityGeometry::Line(of_model) = s.entity(lines[0]).geometry.clone() else {
            panic!("the projection of a line");
        };
        let start = of_model.end;
        assert!(s.is_fixed(start));
        let [center, mid, end] = [
            (-5.0, 3.0),
            (-5.0 + 10.0 * sqrt(0.5), 3.0 + 10.0 * sqrt(0.5)),
            (-5.0, 13.0),
        ]
        .map(|(x, y)| point(&mut s, x, y));
        let arc = arc(&mut s, center, start, mid, end);
        let tangent = G::Tangent {
            curve_a: lines[0],
            curve_b: arc,
        };
        constrain(&mut s, Constraint::Geometric(tangent));
        let target = Vec3::new(9.0, 9.0, 0.0);
        let across = [(end, target)];
        assert!(
            s.with_arcs_anew(&across, Keeping::Radius).is_none(),
            "its start cannot slide"
        );
        let (drawn, _) = s.with_arcs_anew(&across, Keeping::End).expect("one from its start");
        assert_eq!(drawn.point(start).position, s.point(start).position);
        let pull = DragPull::Point {
            point: end,
            target,
            sight: None,
        };
        let dragged = s.dragged(&[pull]).expect("the end is free");
        assert!(dragged.point(end).position.dist(target) < 0.1);
        assert_eq!(dragged.point(start).position, s.point(start).position);
        // A point of the model is not put at the place of a pull.
        assert!(s.with_arcs_anew(&[(start, target)], Keeping::End).is_none());
    }

    #[test]
    fn an_arc_between_two_curves_runs_on_at_both_ends_and_is_not_drawn_anew() {
        let mut c = Continued::new(SketchSpace::Planar, Held::Direction, 16.0, 90.0, false);
        let from = c.sketch.arcs_from_one_end();
        let told: Vec<_> = from
            .iter()
            .map(|from| (from.arc, from.other, from.kept, from.free))
            .collect();
        assert_eq!(told, [(c.arc, c.line, c.start, c.end)]);
        // A line on from its other end as well.
        let far = point(&mut c.sketch, -60.0, 16.0);
        let next = line(&mut c.sketch, c.end, far);
        let tangent = G::Tangent {
            curve_a: c.arc,
            curve_b: next,
        };
        constrain(&mut c.sketch, Constraint::Geometric(tangent));
        assert_eq!(c.sketch.arcs_from_one_end(), []);
        assert!(
            c.sketch
                .with_arcs_anew(&[(c.end, Vec3::X * 20.0)], Keeping::End)
                .is_none()
        );
    }

    #[test]
    fn the_start_slides_until_an_arc_of_the_radius_reaches_the_height() {
        // A quarter circle of the radius 5 ends 5 ahead and 5 beside.
        assert_eq!(slide_of_radius(5.0, 3.0, 12.0, 5.0), Some(7.0));
        // Behind its start as well.
        assert_eq!(slide_of_radius(5.0, -3.0, -12.0, 5.0), Some(-7.0));
        // Beside the line by the whole diameter or more there is none, nor for an end that was level with its start.
        assert_eq!(slide_of_radius(5.0, 3.0, 12.0, 10.0), None);
        assert_eq!(slide_of_radius(5.0, 3.0, 12.0, 11.0), None);
        assert_eq!(slide_of_radius(5.0, 0.0, 12.0, 5.0), None);
    }
}
