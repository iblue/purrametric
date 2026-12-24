//! Where an instance of a pattern lies: the rigid motion that takes a seed to it, from the points of the step, and how
//! the place of a point changes with them.
//!
//! The motion is computed in one place for its two uses: at the solved positions, to place a point that has no unknown
//! (the points named by their IDs), and inside the system of equations, where the point has unknowns and is held at the
//! motion of its original (the points named by their columns).

use pm_numerics::{Motion2, Vec2};

use crate::quantity::{angle_between, opening};

/// The motion from the seed of a pattern to one of its instances, by the points it follows from; `K` names a point.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) enum InstanceMotion<K> {
    /// p ↦ p + Σ timesₖ · (toₖ − fromₖ): so many times along the step of each direction.
    Shift {
        first: StepShift<K>,
        /// The step of the second direction, if the pattern has one.
        second: Option<StepShift<K>>,
    },
    /// p turned about the centre by `times` times the opening of the arc from `start` to `end`, which runs
    /// counterclockwise for `sense` 1 and clockwise for −1.
    Turn {
        center: K,
        start: K,
        end: K,
        times: f64,
        sense: f64,
    },
    /// p turned about the centre by a fixed share of a full turn: `rotation` is the image of the x axis.
    Share { center: K, rotation: Vec2 },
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

/// The rows of the derivative of a point of the plane by another one: the derivatives of its x and of its y.
pub(crate) type Derivative = [Vec2; 2];

/// The most points a motion follows from: the ends of two steps.
const MOST_POINTS: usize = 4;

/// A point under a motion, with its derivatives by its original and by the points the motion follows from.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Moved<K> {
    pub place: Vec2,
    /// By the original: the rotation of the motion.
    pub by_original: Derivative,
    by_points: [Option<(K, Derivative)>; MOST_POINTS],
}

impl<K: Copy> Moved<K> {
    /// The derivatives by the points the motion follows from, each with its point.
    pub fn by_points(&self) -> impl Iterator<Item = (K, Derivative)> + '_ {
        self.by_points.iter().flatten().copied()
    }
}

/// The derivative `factor` · identity.
fn scaled_identity(factor: f64) -> Derivative {
    [Vec2::X * factor, Vec2::Y * factor]
}

/// The derivative of a point that moves by `rate` per unit of a quantity whose derivative is `gradient`.
fn outer(rate: Vec2, gradient: Vec2) -> Derivative {
    [gradient * rate.x, gradient * rate.y]
}

/// The rotation with the image `r` of the x axis, as the rows of its matrix.
fn rows_of(r: Vec2) -> Derivative {
    [Vec2::new(r.x, -r.y), Vec2::new(r.y, r.x)]
}

fn sum(a: Derivative, b: Derivative) -> Derivative {
    [a[0] + b[0], a[1] + b[1]]
}

impl<K: Copy> InstanceMotion<K> {
    /// The points the motion follows from.
    pub fn points(&self) -> impl Iterator<Item = K> + use<K> {
        let ends = |s: StepShift<K>| [Some(s.from), Some(s.to)];
        let points: [Option<K>; MOST_POINTS] = match *self {
            InstanceMotion::Shift { first, second } => {
                let ([a, b], [c, d]) = (ends(first), second.map_or([None, None], ends));
                [a, b, c, d]
            }
            InstanceMotion::Turn { center, start, end, .. } => [Some(center), Some(start), Some(end), None],
            InstanceMotion::Share { center, .. } => [Some(center), None, None, None],
        };
        points.into_iter().flatten()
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
                center,
                start,
                end,
                times,
                sense,
            } => InstanceMotion::Turn {
                center: f(*center),
                start: f(*start),
                end: f(*end),
                times: *times,
                sense: *sense,
            },
            InstanceMotion::Share { center, rotation } => InstanceMotion::Share {
                center: f(*center),
                rotation: *rotation,
            },
        }
    }

    /// The motion where its points lie `at`.
    pub fn motion(&self, at: impl Fn(K) -> Vec2) -> Motion2 {
        let shift = |s: &StepShift<K>| (at(s.to) - at(s.from)) * s.times;
        match *self {
            InstanceMotion::Shift { first, second } => {
                Motion2::translation(shift(&first) + second.as_ref().map_or(Vec2::ZERO, shift))
            }
            InstanceMotion::Turn {
                center,
                start,
                end,
                times,
                sense,
            } => {
                let c = at(center);
                let (angle, _, _) = angle_between(at(start) - c, at(end) - c);
                Motion2::rotation_about(c, times * sense * opening(sense * angle))
            }
            InstanceMotion::Share { center, rotation } => {
                let c = at(center);
                let turned = Motion2::from_rotation(rotation, Vec2::ZERO).apply_vector(c);
                Motion2::from_rotation(rotation, c - turned)
            }
        }
    }

    /// The point `original` under the motion where its points lie `at`, with its derivatives.
    ///
    /// A turn by times · θ, θ the opening with its sign, moves p along J (p − c) per unit of angle, J the quarter turn;
    /// θ follows from the directions of the ends of the arc from the centre ([`angle_between`]).
    pub fn moved(&self, original: Vec2, at: impl Fn(K) -> Vec2 + Copy) -> Moved<K> {
        let place = self.motion(at).apply(original);
        let ends = |s: StepShift<K>| {
            [
                Some((s.from, scaled_identity(-s.times))),
                Some((s.to, scaled_identity(s.times))),
            ]
        };
        match *self {
            InstanceMotion::Shift { first, second } => {
                let ([a, b], [c, d]) = (ends(first), second.map_or([None, None], ends));
                Moved {
                    place,
                    by_original: scaled_identity(1.0),
                    by_points: [a, b, c, d],
                }
            }
            InstanceMotion::Turn {
                center,
                start,
                end,
                times,
                ..
            } => {
                let c = at(center);
                let rotation = self.motion(at).rotation();
                let rate = (place - c).perpendicular() * times;
                let (_, by_start, by_end) = angle_between(at(start) - c, at(end) - c);
                let about = sum(scaled_identity(1.0), rows_of(-rotation));
                Moved {
                    place,
                    by_original: rows_of(rotation),
                    by_points: [
                        Some((center, sum(about, outer(rate, -(by_start + by_end))))),
                        Some((start, outer(rate, by_start))),
                        Some((end, outer(rate, by_end))),
                        None,
                    ],
                }
            }
            InstanceMotion::Share { center, rotation } => Moved {
                place,
                by_original: rows_of(rotation),
                by_points: [
                    Some((center, sum(scaled_identity(1.0), rows_of(-rotation)))),
                    None,
                    None,
                    None,
                ],
            },
        }
    }
}

#[cfg(test)]
mod tests {
    use std::f64::consts::TAU;

    use super::*;
    use pm_numerics::sin_cos;

    /// Points at places apart from each other, named by their index.
    const PLACES: [Vec2; 4] = [
        Vec2::new(1.0, -2.0),
        Vec2::new(6.0, 1.0),
        Vec2::new(2.0, 5.0),
        Vec2::new(-3.0, 4.0),
    ];

    fn motions() -> Vec<InstanceMotion<usize>> {
        let step = |from, to, times| StepShift { from, to, times };
        let turn = |times, sense| InstanceMotion::Turn {
            center: 0,
            start: 1,
            end: 2,
            times,
            sense,
        };
        let (y, x) = sin_cos(TAU / 7.0);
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
                center: 2,
                rotation: Vec2::new(x, y),
            },
        ]
    }

    #[test]
    fn a_motion_goes_so_many_times_along_its_steps_or_about_its_centre() {
        let at = |k: usize| PLACES[k];
        let p = Vec2::new(4.0, 4.0);
        let placed: Vec<Vec2> = motions().iter().map(|m| m.motion(at).apply(p)).collect();
        assert!(placed[0].coincides(p + (PLACES[1] - PLACES[0]) * 3.0, 1e-12));
        let both = (PLACES[1] - PLACES[0]) * 0.25 + (PLACES[3] - PLACES[0]) * 2.0;
        assert!(placed[1].coincides(p + both, 1e-12));
        // One step of a turn takes the direction of the start of the arc to that of its end, the other way round about
        // by the rest of the turn; half of that twice is the same place.
        let (from, to) = (PLACES[1] - PLACES[0], PLACES[2] - PLACES[0]);
        let once = motions()[2].motion(at).apply(PLACES[1]) - PLACES[0];
        let expected = to * (from.length() / to.length());
        assert!(once.coincides(expected, 1e-12), "{once:?} against {expected:?}");
        let half = motions()[4].motion(at);
        let twice = half.then(&half).apply(PLACES[1]) - PLACES[0];
        assert!(twice.coincides(once, 1e-12), "{twice:?} against {once:?}");
        assert!(
            half.apply(PLACES[1]).dist_to_segment(PLACES[1], PLACES[2]) > 1.0,
            "the long way about"
        );
        // Seven shares are a full turn.
        let share = motions()[5].motion(at);
        assert!(share.power(7).apply(p).coincides(p, 1e-12) && !share.apply(p).coincides(p, 1.0));
        assert!(share.apply(PLACES[2]).coincides(PLACES[2], 1e-12), "the centre stays");
    }

    #[test]
    fn the_derivatives_are_those_of_central_differences() {
        /// The step of the differences: their error is of its square times the third derivatives, which are of order 1.
        const H: f64 = 1e-5;
        const NEAR: f64 = 1e-8;
        let p = Vec2::new(4.0, 4.0);
        for m in motions() {
            let moved = m.moved(p, |k| PLACES[k]);
            assert!(moved.place.coincides(m.motion(|k| PLACES[k]).apply(p), 1e-12));
            let quotient = |place: &dyn Fn(f64) -> Vec2| (place(H) - place(-H)) * (0.5 / H);
            for (axis, e) in [Vec2::X, Vec2::Y].into_iter().enumerate() {
                let column = |d: Derivative| Vec2::new(d[0].component(axis), d[1].component(axis));
                let by_p = quotient(&|h| m.motion(|k| PLACES[k]).apply(p + e * h));
                assert!(column(moved.by_original).coincides(by_p, NEAR), "{m:?} by the original");
                for k in 0..PLACES.len() {
                    let by_k = quotient(&|h| {
                        m.motion(|i| PLACES[i] + if i == k { e * h } else { Vec2::ZERO })
                            .apply(p)
                    });
                    let sum = moved
                        .by_points()
                        .filter(|&(i, _)| i == k)
                        .fold(Vec2::ZERO, |sum, (_, d)| sum + column(d));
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
            let mut points: Vec<usize> = m.points().collect();
            let moved = m.moved(Vec2::new(4.0, 4.0), |k| PLACES[k]);
            let mut by: Vec<usize> = moved.by_points().map(|(k, _)| k).collect();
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
            let p = Vec2::new(-1.0, 7.0);
            let (a, b) = (m.motion(|k| PLACES[k]), named.motion(|k| PLACES[k - 10]));
            assert_eq!(a.apply(p), b.apply(p));
        }
    }
}
