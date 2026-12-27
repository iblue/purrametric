//! Where an instance of a pattern lies: the rigid motion that takes a seed to it, from the points of the step, and how
//! the place of a point changes with them.
//!
//! The motion is computed in one place for its two uses: at the solved positions, to place a point that has no unknown
//! (the points named by their IDs), and inside the system of equations, where the point has unknowns and is held at the
//! motion of its original (the points named by their columns).
//!
//! What an instance along a curve goes by is in `pattern/along.rs`.
//!
//! A shift goes any way. A turn goes about an axis ([`TurnAxis`]): that of the plane, along z through its centre, or a
//! line in space. Both are the same turn; they differ in the points the axis follows from.

use pm_numerics::{Mat3, Transform, Vec3, sin_cos};

use crate::id::PatternId;
use crate::quantity::{guarded_inverse, opening, runs_right_handed};

use super::Steps;
use super::along::{Along, PlacedPaths};

/// The motion from the seed of a pattern to one of its instances, by the points it follows from; `K` names a point.
#[derive(Clone, Debug, PartialEq)]
pub(crate) enum InstanceMotion<K> {
    /// p ↦ p + Σ timesₖ · (toₖ − fromₖ): so many times along the step of each direction.
    Shift {
        first: StepShift<K>,
        /// The step of the second direction, if the pattern has one.
        second: Option<StepShift<K>>,
    },
    /// p turned about the axis by `times` times the opening of the arc from `start` to `end`, which runs right-handed
    /// about the axis for `sense` 1 and the other way for −1.
    Turn {
        axis: TurnAxis<K>,
        start: K,
        end: K,
        times: f64,
        sense: f64,
    },
    /// p turned about the axis by a fixed `angle`, right-handed, in rad: a share of the full turn.
    Share { axis: TurnAxis<K>, angle: f64 },
    /// p carried along a curve.
    Along(Along<K>),
}

/// A multiple of the step of one direction of a linear pattern.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct StepShift<K> {
    /// Where the step starts.
    pub from: K,
    /// Where it ends.
    pub to: K,
    /// How many times the way from the one to the other.
    pub times: f64,
}

/// What a turn goes about.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) enum TurnAxis<K> {
    /// The straight line along z through the point: a turn of the plane, counterclockwise.
    Center(K),
    /// The straight line through two points, in the direction from the one to the other.
    Line { from: K, to: K },
}

impl<K: Copy> TurnAxis<K> {
    /// The points the axis follows from.
    pub fn points(self) -> impl Iterator<Item = K> {
        let (first, second) = match self {
            TurnAxis::Center(center) => (center, None),
            TurnAxis::Line { from, to } => (from, Some(to)),
        };
        [Some(first), second].into_iter().flatten()
    }

    /// The same axis with every point named by `f`.
    fn map<Q>(self, f: impl Fn(K) -> Q) -> TurnAxis<Q> {
        match self {
            TurnAxis::Center(center) => TurnAxis::Center(f(center)),
            TurnAxis::Line { from, to } => TurnAxis::Line {
                from: f(from),
                to: f(to),
            },
        }
    }

    /// Where the axis lies when its points lie `at`.
    pub fn placed(self, at: impl Fn(K) -> Vec3) -> Axis {
        match self {
            TurnAxis::Center(center) => Axis::through(at(center), Vec3::Z),
            TurnAxis::Line { from, to } => {
                let way = at(to) - at(from);
                match way.normalized() {
                    Some(direction) => Axis {
                        origin: at(from),
                        direction,
                        inverse: guarded_inverse(way.length()),
                    },
                    // A line without a length is no axis, and the entity it is of is refused. Within a solve that
                    // comes through one, any direction is as good.
                    None => Axis::through(at(from), Vec3::Z),
                }
            }
        }
    }
}

/// An axis as it lies.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Axis {
    /// A point of it.
    pub origin: Vec3,
    /// Its direction, a unit vector.
    pub direction: Vec3,
    /// One over the distance of the two points of a line; 0 for an axis whose direction follows from no point.
    inverse: f64,
}

impl Axis {
    /// The axis through `origin` along `direction`, which follow from no unknowns.
    ///
    /// # Preconditions
    /// `direction` is a unit vector.
    pub fn through(origin: Vec3, direction: Vec3) -> Axis {
        Axis {
            origin,
            direction,
            inverse: 0.0,
        }
    }

    /// The part across the axis of the way to `point` from it: the lever by which a turn moves the point.
    pub fn lever(&self, point: Vec3) -> Vec3 {
        (point - self.origin).perpendicular_to(self.direction)
    }

    /// The point of the axis nearest to `point`, across from it.
    pub fn foot(&self, point: Vec3) -> Vec3 {
        point.nearest_on_line(self.origin, self.direction)
    }

    /// The angle by which the turn that takes the direction of `start` from the axis to that of `end` turns,
    /// right-handed, in (−π, π].
    pub fn angle(&self, start: Vec3, end: Vec3) -> f64 {
        self.lever(start).angle_about(self.lever(end), self.direction)
    }

    /// The opening of an arc about the axis from `start` to `end` that runs right-handed for `sense` 1 and the other
    /// way for −1, in [0, 2π).
    pub fn opening(&self, start: Vec3, end: Vec3, sense: f64) -> f64 {
        opening(sense * self.angle(start, end))
    }

    /// The angle by which an arc about the axis turns from its start through its middle to its end, from each to the
    /// next the shorter way, in [−2π, 2π] and right-handed above 0: its opening with the sense it runs in.
    pub fn turn_through(&self, start: Vec3, mid: Vec3, end: Vec3) -> f64 {
        self.angle(start, mid) + self.angle(mid, end)
    }

    /// The sense in which the arc from `start` through `mid` to `end` runs about the axis, as a branch
    /// ([`runs_right_handed`]): 1 right-handed, −1 the other way.
    pub fn sense(&self, start: Vec3, mid: Vec3, end: Vec3) -> f64 {
        match runs_right_handed(start, mid, end, self.direction) {
            true => 1.0,
            false => -1.0,
        }
    }

    /// The turn about the axis by `angle`, right-handed.
    pub fn turn(&self, angle: f64) -> Transform {
        Transform::from_rotation_about(self.origin, self.direction, angle)
    }

    /// How the angle of a point about the axis changes with the point: axis × lever / |lever|².
    fn angle_gradient(&self, point: Vec3) -> Vec3 {
        let lever = self.lever(point);
        let inverse = guarded_inverse(lever.length());
        self.direction.cross(lever) * (inverse * inverse)
    }
}

/// The derivative of a point by another one: its rows are the derivatives of x, y and z.
pub(crate) type Derivative = Mat3;

/// A point under a motion, with its derivative by its original.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Moved {
    pub place: Vec3,
    /// By the original: the rotation of the motion.
    pub by_original: Derivative,
}

/// How the angle of a turn follows from the ends of an arc about its axis.
pub(super) struct Lead {
    /// The derivatives of the angle from the start to the end by the places of the two.
    pub by_start: Vec3,
    pub by_end: Vec3,
    /// Its derivative by the direction of the axis.
    pub by_direction: Vec3,
}

impl Lead {
    /// The angle is a fixed one.
    const NONE: Lead = Lead {
        by_start: Vec3::ZERO,
        by_end: Vec3::ZERO,
        by_direction: Vec3::ZERO,
    };

    /// The angle about `axis` is the one from `start` to `end`.
    ///
    /// The lever of a point p from the origin a of the axis is p − a without its part along the direction d. Tilting d
    /// by δ moves the lever by −((p − a) · d) δ across the axis, and the angle by the gradient of the angle times that.
    pub fn of(axis: &Axis, start: Vec3, end: Vec3) -> Lead {
        let (by_start, by_end) = (-axis.angle_gradient(start), axis.angle_gradient(end));
        let along = |p: Vec3| (p - axis.origin).dot(axis.direction);
        Lead {
            by_start,
            by_end,
            by_direction: -(by_start * along(start) + by_end * along(end)),
        }
    }
}

/// A turn by `angle` about the axis `about`, which lies at `axis`, with how its angle changes: by `times` the angle of
/// `lead`.
struct Turned<K> {
    about: TurnAxis<K>,
    axis: Axis,
    angle: f64,
    times: f64,
    lead: Lead,
}

impl<K: Copy> Turned<K> {
    /// The point `original` under the turn, with its derivatives; by the ends of the arc if it has some. Those by the
    /// points go to `each`.
    ///
    /// With d the direction of the axis and q the way to the original from its origin a, the place is a + q cos φ +
    /// (d × q) sin φ + d (d · q) (1 − cos φ). It moves along d × (place − a) with the angle φ. A shift of the axis
    /// takes a along, and with it the ends of the arc the other way. Each point of a line tilts d by its part across it
    /// over the length of the line: that moves the last two terms, and the angle.
    fn moved(&self, original: Vec3, ends: Option<(K, K)>, each: &mut impl FnMut(K, Derivative)) -> Moved {
        let Axis {
            origin,
            direction,
            inverse,
        } = self.axis;
        let motion = self.axis.turn(self.angle);
        let place = motion.apply_point(original);
        let rotation = motion.linear();
        let rate = direction.cross(place - origin) * self.times;
        let Lead {
            by_start,
            by_end,
            by_direction,
        } = self.lead;
        let by_origin = Mat3::IDENTITY - rotation + Mat3::outer_product(rate, -(by_start + by_end));
        match self.about {
            TurnAxis::Center(center) => each(center, by_origin),
            TurnAxis::Line { from, to } => {
                let way = original - origin;
                let (sin, cos) = sin_cos(self.angle);
                let tilted = Mat3::cross_product(way) * -sin
                    + (Mat3::IDENTITY * direction.dot(way) + Mat3::outer_product(direction, way)) * (1.0 - cos)
                    + Mat3::outer_product(rate, by_direction);
                let across = (Mat3::IDENTITY - Mat3::outer_product(direction, direction)) * inverse;
                let by_tilt = tilted * across;
                each(from, by_origin - by_tilt);
                each(to, by_tilt);
            }
        }
        if let Some((start, end)) = ends {
            each(start, Mat3::outer_product(rate, by_start));
            each(end, Mat3::outer_product(rate, by_end));
        }
        Moved {
            place,
            by_original: rotation,
        }
    }
}

impl<K: Copy> InstanceMotion<K> {
    /// The points the motion follows from, the ends of a step after those of the axis; one may come twice.
    ///
    /// # Cost
    /// One allocation.
    pub fn points(&self) -> Vec<K> {
        match self {
            InstanceMotion::Shift { first, second } => {
                let steps = std::iter::once(first).chain(second);
                steps.flat_map(|step| [step.from, step.to]).collect()
            }
            InstanceMotion::Turn { axis, start, end, .. } => axis.points().chain([*start, *end]).collect(),
            InstanceMotion::Share { axis, .. } => axis.points().collect(),
            InstanceMotion::Along(along) => along.points(),
        }
    }

    /// The same motion with every point named by `f`.
    pub fn map<Q>(&self, f: impl Fn(K) -> Q) -> InstanceMotion<Q> {
        let shift = |s: &StepShift<K>| StepShift {
            from: f(s.from),
            to: f(s.to),
            times: s.times,
        };
        match self {
            InstanceMotion::Shift { first, second } => InstanceMotion::Shift {
                first: shift(first),
                second: second.as_ref().map(shift),
            },
            InstanceMotion::Turn {
                axis,
                start,
                end,
                times,
                sense,
            } => InstanceMotion::Turn {
                axis: axis.map(&f),
                start: f(*start),
                end: f(*end),
                times: *times,
                sense: *sense,
            },
            InstanceMotion::Share { axis, angle } => InstanceMotion::Share {
                axis: axis.map(&f),
                angle: *angle,
            },
            InstanceMotion::Along(along) => InstanceMotion::Along(along.map(f)),
        }
    }

    /// The motion where its points lie `at`. Where these give a path no curve, or one without a length, nothing says
    /// where the instance lies: the entity is refused, and until then the instance is where the seed is.
    ///
    /// # Cost
    /// O(1); along a curve that of [`Along::motion`].
    pub fn motion(&self, at: impl Fn(K) -> Vec3) -> Transform {
        let shift = |s: &StepShift<K>| (at(s.to) - at(s.from)) * s.times;
        match self {
            InstanceMotion::Shift { first, second } => {
                Transform::from_translation(shift(first) + second.as_ref().map_or(Vec3::ZERO, shift))
            }
            &InstanceMotion::Turn {
                axis,
                start,
                end,
                times,
                sense,
            } => {
                let axis = axis.placed(&at);
                axis.turn(times * sense * axis.opening(at(start), at(end), sense))
            }
            InstanceMotion::Share { axis, angle } => axis.placed(&at).turn(*angle),
            InstanceMotion::Along(along) => along.motion(at).unwrap_or(Transform::IDENTITY),
        }
    }

    /// The point `original` under the motion where its points lie `at`, with its derivative by the original. Those by
    /// the points of the motion go to `each`, one after the other; a point that comes twice has their sum.
    ///
    /// # Parameters
    /// - `instance`: the pattern and the steps to the instance the motion leads to, by which a curve is kept.
    /// - `placed`: the curves the patterns go along, kept from one call to the next.
    ///
    /// # Cost
    /// O(1), without allocation; along a curve that of [`Along::moved`].
    pub fn moved(
        &self,
        instance: (PatternId, Steps),
        original: Vec3,
        at: impl Fn(K) -> Vec3 + Copy,
        placed: &mut PlacedPaths,
        mut each: impl FnMut(K, Derivative),
    ) -> Moved {
        match self {
            InstanceMotion::Shift { first, second } => {
                for step in std::iter::once(first).chain(second) {
                    each(step.from, Mat3::IDENTITY * -step.times);
                    each(step.to, Mat3::IDENTITY * step.times);
                }
                Moved {
                    place: self.motion(at).apply_point(original),
                    by_original: Mat3::IDENTITY,
                }
            }
            &InstanceMotion::Turn {
                axis: about,
                start,
                end,
                times,
                sense,
            } => {
                let axis = about.placed(at);
                let turned = Turned {
                    about,
                    axis,
                    angle: times * sense * axis.opening(at(start), at(end), sense),
                    times,
                    lead: Lead::of(&axis, at(start), at(end)),
                };
                turned.moved(original, Some((start, end)), &mut each)
            }
            &InstanceMotion::Share { axis: about, angle } => {
                let turned = Turned {
                    about,
                    axis: about.placed(at),
                    angle,
                    times: 0.0,
                    lead: Lead::NONE,
                };
                turned.moved(original, None, &mut each)
            }
            InstanceMotion::Along(along) => {
                let moved = along.moved(instance, original, at, placed, &mut each);
                moved.unwrap_or(Moved {
                    place: original,
                    by_original: Mat3::IDENTITY,
                })
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use std::f64::consts::TAU;

    use super::*;

    /// Points at places in space apart from each other, named by their index. A turn of the plane takes them as they
    /// are seen along z.
    const PLACES: [Vec3; 4] = [
        Vec3::new(1.0, -2.0, 0.5),
        Vec3::new(6.0, 1.0, 3.0),
        Vec3::new(2.0, 5.0, -2.0),
        Vec3::new(-3.0, 4.0, 1.0),
    ];

    /// The point `p` under the motion with its derivatives by the points of it.
    fn moved_with(
        motion: &InstanceMotion<usize>,
        p: Vec3,
        at: impl Fn(usize) -> Vec3 + Copy,
    ) -> (Moved, Vec<(usize, Derivative)>) {
        let mut by_points = Vec::new();
        let instance = (pm_arena::Arena::<PatternId, ()>::new().insert(()), Steps::to((2, 1)));
        let mut placed = PlacedPaths::default();
        let moved = motion.moved(instance, p, at, &mut placed, |k, derivative| {
            by_points.push((k, derivative))
        });
        (moved, by_points)
    }

    fn motions() -> Vec<InstanceMotion<usize>> {
        let step = |from, to, times| StepShift { from, to, times };
        let turn = |times, sense| InstanceMotion::Turn {
            axis: TurnAxis::Center(0),
            start: 1,
            end: 2,
            times,
            sense,
        };
        let about_line = |times, sense| InstanceMotion::Turn {
            axis: TurnAxis::Line { from: 0, to: 3 },
            start: 1,
            end: 2,
            times,
            sense,
        };
        vec![
            InstanceMotion::Shift {
                first: step(0, 1, 3.0),
                second: None,
            },
            InstanceMotion::Shift {
                first: step(0, 1, 0.25),
                second: Some(step(0, 3, 2.0)),
            },
            turn(1.0, 1.0),
            turn(3.0, 1.0),
            turn(0.5, -1.0),
            InstanceMotion::Share {
                axis: TurnAxis::Center(2),
                angle: TAU / 7.0,
            },
            about_line(1.0, 1.0),
            about_line(3.0, -1.0),
            about_line(0.4, 1.0),
            InstanceMotion::Share {
                axis: TurnAxis::Line { from: 2, to: 0 },
                angle: TAU / 7.0,
            },
        ]
    }

    #[test]
    fn a_motion_goes_so_many_times_along_its_steps_or_about_its_centre() {
        let at = |k: usize| PLACES[k];
        let p = Vec3::new(4.0, 4.0, 7.0);
        let placed: Vec<Vec3> = motions().iter().map(|m| m.motion(at).apply_point(p)).collect();
        assert!(placed[0].coincides(p + (PLACES[1] - PLACES[0]) * 3.0, 1e-12));
        let both = (PLACES[1] - PLACES[0]) * 0.25 + (PLACES[3] - PLACES[0]) * 2.0;
        assert!(placed[1].coincides(p + both, 1e-12));
        // One step of a turn takes the direction of the start of the arc to that of its end, the other way round about
        // by the rest of the turn; half of that twice is the same place. What is above the plane stays as high.
        let (from, to) = ((PLACES[1] - PLACES[0]).xy(), (PLACES[2] - PLACES[0]).xy());
        let once = motions()[2].motion(at).apply_point(PLACES[1]);
        let expected = (PLACES[0].xy() + to * (from.length() / to.length())).with_z(PLACES[1].z);
        assert!(once.coincides(expected, 1e-12), "{once:?} against {expected:?}");
        let half = motions()[4].motion(at);
        let twice = half.then(&half).apply_point(PLACES[1]);
        assert!(twice.coincides(once, 1e-12), "{twice:?} against {once:?}");
        let halfway = half.apply_point(PLACES[1]).xy();
        assert!(
            halfway.dist_to_segment(PLACES[1].xy(), PLACES[2].xy()) > 1.0,
            "the long way about"
        );
        // Seven shares are a full turn.
        let share = motions()[5].motion(at);
        assert!(share.power(7).apply_point(p).coincides(p, 1e-12) && !share.apply_point(p).coincides(p, 1.0));
        assert!(
            share.apply_point(PLACES[2]).coincides(PLACES[2], 1e-12),
            "the centre stays"
        );
    }

    #[test]
    fn an_arc_turns_about_an_axis_through_its_middle() {
        // About z through a point, and about a line the other way along z beside places at any height.
        let origin = Vec3::new(3.0, -1.0, 2.0);
        let upwards = TurnAxis::Center(0).placed(|_: usize| origin);
        let downwards = TurnAxis::Line { from: 0, to: 1 }.placed(|k| origin - Vec3::Z * (k as f64));
        let at = |degrees: f64, radius: f64| {
            let (sin, cos) = sin_cos(degrees.to_radians());
            origin + Vec3::new(cos, sin, degrees * 0.01) * radius
        };
        for (start, middle, end, turned) in [
            (0.0, 45.0, 90.0, 90.0),
            // The rest of the circle, which runs the other way, and both the other way round.
            (0.0, 225.0, 90.0, -270.0),
            (90.0, 45.0, 0.0, -90.0),
            (90.0, 225.0, 0.0, 270.0),
            // The middle anywhere on the arc, less than half a turn from each end.
            (10.0, 170.0, 300.0, 290.0),
            // Back to where it began.
            (20.0, 80.0, 20.0, 0.0),
        ] {
            let [start, middle, end] = [at(start, 1.0), at(middle, 3.0), at(end, 0.5)];
            for (axis, sign) in [(upwards, 1.0), (downwards, -1.0)] {
                let turn = axis.turn_through(start, middle, end).to_degrees();
                assert!(
                    (turn - sign * turned).abs() < 1e-12,
                    "{turn} against {turned} times {sign}"
                );
            }
        }
    }

    #[test]
    fn a_turn_about_a_line_keeps_the_line_and_takes_the_start_of_the_arc_over_its_end() {
        let at = |k: usize| PLACES[k];
        let (once, thrice) = (motions()[6].motion(at), motions()[7].motion(at));
        let direction = (PLACES[3] - PLACES[0]).normalized().expect("two places apart");
        let across = |p: Vec3| (p - PLACES[0]).perpendicular_to(direction);
        for p in [PLACES[0], PLACES[3]] {
            assert!(once.apply_point(p).coincides(p, 1e-12), "a point of the axis stays");
        }
        // Across the axis the start comes to the direction of the end; along it, it stays as far.
        let turned = once.apply_point(PLACES[1]);
        let expected = across(PLACES[2]) * (across(PLACES[1]).length() / across(PLACES[2]).length());
        assert!(across(turned).coincides(expected, 1e-12), "{turned:?}");
        assert!((turned - PLACES[1]).dot(direction).abs() < 1e-12);
        // An arc that runs the other way about opens by the rest of the full turn, and leads to the same place: three
        // of these are three of the others.
        let expected = once.then(&once).then(&once).apply_point(PLACES[1]);
        assert!(thrice.apply_point(PLACES[1]).coincides(expected, 1e-12));
    }

    #[test]
    fn a_turn_about_a_line_along_z_is_the_one_about_its_point() {
        let at = |k: usize| if k == 3 { PLACES[0] + Vec3::Z * 5.0 } else { PLACES[k] };
        let p = Vec3::new(4.0, 4.0, 7.0);
        for (center, line) in [(2, 6), (4, 6)] {
            let InstanceMotion::Turn { times, sense, .. } = motions()[center] else {
                panic!("a turn")
            };
            let InstanceMotion::Turn { axis, start, end, .. } = motions()[line] else {
                panic!("a turn")
            };
            let about = InstanceMotion::Turn {
                axis,
                start,
                end,
                times,
                sense,
            };
            let (a, b) = (moved_with(&motions()[center], p, at).0, moved_with(&about, p, at).0);
            assert!(a.place.coincides(b.place, 1e-12), "{:?} against {:?}", a.place, b.place);
        }
    }

    #[test]
    fn a_line_without_a_length_turns_about_something_all_the_same() {
        let motion = InstanceMotion::Share {
            axis: TurnAxis::Line { from: 0, to: 1 },
            angle: 1.0,
        };
        let (moved, by) = moved_with(&motion, PLACES[2], |k| if k == 1 { PLACES[0] } else { PLACES[k] });
        assert!(moved.place.is_finite() && by.iter().all(|(_, d)| d.values.iter().all(|v| v.is_finite())));
    }

    #[test]
    fn the_derivatives_are_those_of_central_differences() {
        /// The step of the differences: their error is of its square times the third derivatives, which are of order 1.
        const H: f64 = 1e-5;
        const NEAR: f64 = 1e-8;
        let p = Vec3::new(4.0, 4.0, 7.0);
        for m in motions() {
            let (moved, by_points) = moved_with(&m, p, |k| PLACES[k]);
            assert!(moved.place.coincides(m.motion(|k| PLACES[k]).apply_point(p), 1e-12));
            let quotient = |place: &dyn Fn(f64) -> Vec3| (place(H) - place(-H)) * (0.5 / H);
            for (axis, e) in [Vec3::X, Vec3::Y, Vec3::Z].into_iter().enumerate() {
                let column = |d: Derivative| d.column(axis);
                let by_p = quotient(&|h| m.motion(|k| PLACES[k]).apply_point(p + e * h));
                assert!(column(moved.by_original).coincides(by_p, NEAR), "{m:?} by the original");
                for k in 0..PLACES.len() {
                    let by_k = quotient(&|h| {
                        m.motion(|i| PLACES[i] + if i == k { e * h } else { Vec3::ZERO })
                            .apply_point(p)
                    });
                    let sum = by_points
                        .iter()
                        .filter(|&&(i, _)| i == k)
                        .fold(Vec3::ZERO, |sum, &(_, d)| sum + column(d));
                    assert!(
                        sum.coincides(by_k, NEAR),
                        "{m:?} by point {k}: {sum:?} against {by_k:?}"
                    );
                }
            }
        }
    }

    #[test]
    fn the_points_a_motion_follows_from_are_those_it_has_derivatives_by() {
        for m in motions() {
            let mut points = m.points();
            let (_, by_points) = moved_with(&m, Vec3::new(4.0, 4.0, 7.0), |k| PLACES[k]);
            let mut by: Vec<usize> = by_points.into_iter().map(|(k, _)| k).collect();
            for named in [&mut points, &mut by] {
                named.sort();
                named.dedup();
            }
            assert_eq!(points, by, "{m:?}");
        }
    }

    #[test]
    fn a_motion_keeps_its_points_under_another_naming() {
        for m in motions() {
            let named = m.map(|k| 10 + k);
            let p = Vec3::new(-1.0, 7.0, 2.0);
            let (a, b) = (m.motion(|k| PLACES[k]), named.motion(|k| PLACES[k - 10]));
            assert_eq!(a.apply_point(p), b.apply_point(p));
        }
    }
}
