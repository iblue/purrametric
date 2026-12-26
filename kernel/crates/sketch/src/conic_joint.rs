//! The start of a solve in which a conic runs on from another curve with its curvature.
//!
//! A conic with its start S, its end E, its apex A and the weight ω of the apex leaves S along the unit vector T with
//! the curvature κ to the side N and the change κ′ of it by the length, where A = S + a·T and, with E − S = x·T + y·N,
//!
//! κ = y / (2 ω² a²) and κ′ = 3 κ² (2 ω² a − x) / y.
//!
//! Both are far from linear in the length a of the first leg and in ω, so that a solve that starts with another
//! curvature may run past the conic it looks for and end where there is none. Its place is known, though: the end
//! keeps its distance y from the tangent, and then a curvature asks for (ω a)² = u² = y / (2 κ), which leaves the
//! length of the leg open, and its change for x = 2 u² / a − κ′ y / (3 κ²). There is such a conic for every length of
//! the leg, provided that the end lies on the side to which the curve bends (y > 0).
//!
//! **Two conics** that run on from each other can meet in the change of their curvature with every corner where it is
//! and other fullnesses. The changes are opposite, each seen into its own conic, so 1 / (κ a) − x / y of the one and of
//! the other add up to 0, which gives the curvature: κ = (1 / a₁ + 1 / a₂) / (x₁ / y₁ + x₂ / y₂). It is there where the
//! angles of the two chords to the tangent add up to less than two right angles.

use std::cmp::Ordering;

use pm_numerics::{ANGULAR_RESOLUTION, Comparison, LINEAR_RESOLUTION, Vec3, classify, compare_exact, sqrt};

use crate::before::Before;
use crate::curve::beyond_resolution;
use crate::entity::{ConicEntity, EntityGeometry};
use crate::id::{EntityId, SketchPointId};
use crate::sketch::Sketch;

/// The least order of a continuity that asks for a curvature: tangency asks for a direction alone.
const CURVATURE: usize = 2;

/// What stays of a conic that is to have another curvature at its start.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Keep {
    /// The length of its first leg: the fullness gives way, and for a change of the curvature the end.
    Leg,
    /// Its end: the fullness gives way, and for a change of the curvature the length of the first leg.
    End,
    /// Neither the one nor the other, for a change of the curvature: both give way as far as a longer leg takes the end
    /// back by as much, d(2 u² / a) / da = −1, so a = √2 u. Where the leg has to grow for the end to stay and this lies
    /// between, their ways in sum are the least there. For a curvature alone the leg stays.
    Neither,
    /// Its fullness: the length of the first leg gives way, and for a change of the curvature the end.
    Fullness,
}

impl<P> ConicEntity<P> {
    /// The same conic run through the other way.
    fn reversed(self) -> ConicEntity<P> {
        ConicEntity {
            start: self.end,
            end: self.start,
            ..self
        }
    }
}

impl ConicEntity<Vec3> {
    /// The conic that leaves the start of this one as a curve does that runs on from there, with its tangent, its
    /// curvature and, from `order` 3 on, the change of that (module doc).
    ///
    /// # Parameters
    /// - `jet`: the tangent of that curve, its curvature vector and the change of that by the length.
    /// - `keep`: what stays of this conic; the distance of its end from the tangent always does.
    ///
    /// # Returns
    /// None where there is no such conic, by more than the linear resolution: the end lies on the other side of the
    /// tangent than the one to which the curve bends, the curve does not bend, or the apex would come to lie behind the
    /// start.
    fn leaving_as(&self, jet: [Vec3; 3], order: usize, keep: Keep) -> Option<ConicEntity<Vec3>> {
        let [tangent, curvature, change] = jet;
        let (side, bend) = (curvature.normalized()?, curvature.length());
        let way = self.end - self.start;
        let beside = way.dot(side);
        let is_there = |length: f64| classify(length, LINEAR_RESOLUTION) == Comparison::Greater;
        if !is_there(beside) {
            return None;
        }
        let twice_squared = beside / bend;
        let by_change = match order {
            ..=CURVATURE => None,
            _ => Some(change.dot(side) * beside / (3.0 * bend * bend)),
        };
        let leg = match (keep, by_change) {
            (Keep::Leg, _) | (Keep::End | Keep::Neither, None) => self.apex.dist(self.start),
            (Keep::Neither, Some(_)) => sqrt(twice_squared),
            (Keep::End, Some(by_change)) => {
                let ahead = way.dot(tangent) + by_change;
                if !is_there(ahead) {
                    return None;
                }
                twice_squared / ahead
            }
            (Keep::Fullness, _) => {
                let rho = self.fullness();
                sqrt(twice_squared / 2.0) * (1.0 - rho) / rho
            }
        };
        if !beyond_resolution(leg) {
            return None;
        }
        let end = match by_change {
            Some(by_change) => self.start + tangent * (twice_squared / leg - by_change) + side * beside,
            None => self.end,
        };
        let weight = sqrt(twice_squared / 2.0) / leg;
        let corners = ConicEntity {
            apex: self.start + tangent * leg,
            end,
            ..*self
        };
        let bent = ConicEntity {
            shoulder: corners.at_fullness(weight / (1.0 + weight)),
            ..corners
        };
        bent.has_shoulder_between().then_some(bent)
    }
}

/// The jets with which two conics leave the start they have in common so that they run on from each other in the change
/// of their curvature as well, with their legs as long and their ends where they are (module doc): the tangent lies
/// evenly between their legs.
///
/// # Returns
/// Per conic the tangent into it, the curvature vector and the change of that by the length. None where there is no
/// such tangent or curvature, as their legs run the same way or their ends lie on two sides of it.
fn between([a, b]: [&ConicEntity<Vec3>; 2]) -> Option<[[Vec3; 3]; 2]> {
    let leg = |conic: &ConicEntity<Vec3>| conic.apex - conic.start;
    let tangent = (leg(a).normalized()? - leg(b).normalized()?).normalized()?;
    let side = (a.end - a.start).perpendicular_to(tangent).normalized()?;
    let is_there = |length: f64| classify(length, LINEAR_RESOLUTION) == Comparison::Greater;
    // Per conic x / y and 1 / a.
    let shape = |conic: &ConicEntity<Vec3>, tangent: Vec3| {
        let (way, leg) = (conic.end - conic.start, leg(conic).length());
        let (ahead, beside) = (way.dot(tangent), way.dot(side));
        (is_there(beside) && beyond_resolution(leg)).then(|| (ahead / beside, 1.0 / leg))
    };
    let ((slope_a, by_leg_a), (slope_b, by_leg_b)) = (shape(a, tangent)?, shape(b, -tangent)?);
    // A sum of slopes of nothing is one of parallel chords.
    if classify(slope_a + slope_b, ANGULAR_RESOLUTION) != Comparison::Greater {
        return None;
    }
    let bend = (by_leg_a + by_leg_b) / (slope_a + slope_b);
    let change = 3.0 * bend * (by_leg_a - bend * slope_a);
    let jet = |tangent: Vec3, change: f64| [tangent, side * bend, side * change - tangent * (bend * bend)];
    Some([jet(tangent, change), jet(-tangent, -change)])
}

/// A way to bend conics so that two curves run on from each other.
struct Bend {
    /// The points it moves by more than the linear resolution, with where they go.
    moves: Vec<(SketchPointId, Vec3)>,
    /// How far the corners of the conics move in sum.
    way: f64,
}

/// A conic at one of its ends.
struct Ending {
    /// Its points, that end as its start.
    points: ConicEntity<SketchPointId>,
    /// Where they lie.
    placed: ConicEntity<Vec3>,
    /// Whether something holds its fullness.
    is_full: bool,
}

impl Ending {
    /// The bend that makes this conic `bent`.
    fn to(&self, bent: &ConicEntity<Vec3>) -> Bend {
        let from = self.placed.to_array();
        let moved = self.points.to_array().into_iter().zip(from).zip(bent.to_array());
        let moved = moved.filter(|((_, from), to)| !from.coincides(*to, LINEAR_RESOLUTION));
        Bend {
            moves: moved.map(|((point, _), to)| (point, to)).collect(),
            way: bent.apex.dist(self.placed.apex) + bent.end.dist(self.placed.end),
        }
    }
}

impl Sketch {
    /// This sketch with the conics that a curvature continuity or a G3 holds to another curve bent so that the two run
    /// on from each other ([`Sketch::bends`]), in the way in which their corners move least, of equal ones the first.
    /// Where there is none, as with an end on the other side of the tangent, they stay. The images of what moves go
    /// along ([`Sketch::lay_out_followers`]).
    ///
    /// # Parameters
    /// - `before`: the sketch before the change, whose analysis knows the conics whose fullness is held.
    ///
    /// # Returns
    /// None if no point moves by more than the linear resolution.
    ///
    /// # Cost
    /// O(constraints), and per such continuity the curves of the two and O(constraints); where something moves a copy
    /// of the sketch, which shares what does not change, and O(points · log points).
    pub(crate) fn conics_run_on(&self, before: Before<'_>) -> Option<Sketch> {
        let mut bent: Option<Sketch> = None;
        let fixed = self.points_fixed_by_constraints();
        let joints = self
            .constraints()
            .filter_map(|(_, c)| c.constraint.smooth_joint().filter(|&(_, order)| order >= CURVATURE));
        for (curves, order) in joints {
            // As the joints before it left the curves.
            let now = bent.as_ref().unwrap_or(self);
            let is_open = |bend: &Bend| {
                let mut moves = bend.moves.iter();
                moves.all(|(point, _)| !now.is_held(*point) && !fixed.contains(point))
            };
            let bends = now.bends(curves, order, before).into_iter().filter(is_open);
            let least = bends.reduce(|least, bend| {
                match compare_exact(
                    bend.way,
                    least.way,
                    "how far two ways to bend a conic move its corners: at a tie the first",
                ) {
                    Ordering::Less => bend,
                    Ordering::Equal | Ordering::Greater => least,
                }
            });
            for (point, to) in least.into_iter().flat_map(|bend| bend.moves) {
                bent.get_or_insert_with(|| self.clone()).set_position(point, to);
            }
        }
        let mut bent = bent?;
        bent.lay_out_followers(&bent.moved_since(self), before.solved);
        Some(bent)
    }

    /// The ways to bend the conics among `curves` so that the two run on from each other with a continuity of the order
    /// `order` where they meet: for a G3 of two conics whose fullness nothing holds both, else one of them as the other
    /// curve lies there. That keeps its fullness where something holds it, else its first leg, its end or neither.
    fn bends(&self, curves: [EntityId; 2], order: usize, before: Before<'_>) -> Vec<Bend> {
        let Some(joint) = self.common_point(curves[0], curves[1]) else {
            return Vec::new();
        };
        let ending = |id: EntityId| {
            let entity = self.entity(id);
            let EntityGeometry::Conic(conic) = &entity.geometry else {
                return None;
            };
            let points = if conic.start == joint { *conic } else { conic.reversed() };
            (points.start == joint).then(|| Ending {
                points,
                placed: points.map(|&p| self.point(p).position),
                is_full: before.solved.analysis().is_fullness_held(&entity.name),
            })
        };
        let endings = curves.map(ending);
        let mut bends = Vec::new();
        if let [Some(a), Some(b)] = &endings
            && order > CURVATURE
            && !a.is_full
            && !b.is_full
            && let Some([into_a, into_b]) = between([&a.placed, &b.placed])
            && let Some(bent_a) = a.placed.leaving_as(into_a, order, Keep::Leg)
            && let Some(bent_b) = b.placed.leaving_as(into_b, order, Keep::Leg)
        {
            let (first, second) = (a.to(&bent_a), b.to(&bent_b));
            bends.push(Bend {
                moves: first.moves.into_iter().chain(second.moves).collect(),
                way: first.way + second.way,
            });
        }
        for (ending, partner) in endings.iter().zip([curves[1], curves[0]]) {
            if let Some(ending) = ending
                && let Some(jet) = self.running_on(partner, joint, ending.placed.apex - ending.placed.start)
            {
                let ways: &[Keep] = match ending.is_full {
                    true => &[Keep::Fullness],
                    false => &[Keep::Leg, Keep::End, Keep::Neither],
                };
                let bent = ways
                    .iter()
                    .filter_map(|&keep| ending.placed.leaving_as(jet, order, keep));
                bends.extend(bent.map(|bent| ending.to(&bent)));
            }
        }
        bends
    }
}

#[cfg(test)]
mod tests {
    use pm_numerics::Vec2;

    use super::*;
    use crate::conic_tests::{bend_of, conic};
    use crate::quantity::{apex_weight, conic_derivatives};
    use crate::test_support::empty;

    /// The conic of the start (0, 0), the end (24, 14) and the apex (15, 0), 0.4 full.
    fn drawn() -> ConicEntity<Vec3> {
        let corners = ConicEntity {
            start: Vec3::ZERO,
            end: Vec3::new(24.0, 14.0, 0.0),
            apex: Vec3::new(15.0, 0.0, 0.0),
            shoulder: Vec3::ZERO,
        };
        ConicEntity {
            shoulder: corners.at_fullness(0.4),
            ..corners
        }
    }

    /// The curvature of a conic at its start and its change by the length, positive to the left.
    fn bend(conic: &ConicEntity<Vec3>) -> [f64; 2] {
        let (weight, ..) = apex_weight(conic.shoulder - conic.middle(), conic.apex - conic.middle());
        bend_of(conic_derivatives(conic.apex - conic.start, conic.end - conic.start, weight).map(Vec3::xy))
    }

    /// The jet along +x with this curvature to the left and this change of it.
    fn jet(curvature: f64, change: f64) -> [Vec3; 3] {
        [
            Vec3::X,
            Vec3::Y * curvature,
            Vec3::Y * change - Vec3::X * (curvature * curvature),
        ]
    }

    #[test]
    fn a_bent_conic_has_the_curvature_and_its_change_and_keeps_what_it_is_to_keep() {
        let was = drawn();
        let mut grown = 0;
        for (curvature, change) in [(0.02, 0.0), (0.2, 0.004), (0.05, -0.001), (0.03, -0.0015)] {
            for order in [2, 3] {
                for keep in [Keep::Leg, Keep::End, Keep::Neither, Keep::Fullness] {
                    let is = was
                        .leaving_as(jet(curvature, change), order, keep)
                        .expect("there is one");
                    let [now, changes] = bend(&is);
                    assert!((now - curvature).abs() < 1e-12, "{keep:?}: {now}");
                    assert!(order == 2 || (changes - change).abs() < 1e-12, "{keep:?}: {changes}");
                    assert!(
                        (is.end.y - was.end.y).abs() < 1e-12,
                        "{keep:?}: the end left its height"
                    );
                    let kept = match (keep, order) {
                        (Keep::Leg, _) | (Keep::Neither, 2) => is.apex.dist(was.apex),
                        (Keep::End, _) => is.end.dist(was.end),
                        (Keep::Fullness, _) => (is.fullness() - was.fullness()).abs(),
                        // Less than the others where the leg has to grow.
                        (Keep::Neither, _) => {
                            let other = |keep| was.leaving_as(jet(curvature, change), order, keep).expect("one");
                            let [leg, end] = [Keep::Leg, Keep::End].map(other);
                            let way = |c: &ConicEntity<Vec3>| c.apex.dist(was.apex) + c.end.dist(was.end);
                            let between = was.apex.x < is.apex.x && is.apex.x < end.apex.x;
                            grown += u32::from(between);
                            if between {
                                (way(&is) - way(&leg).min(way(&end))).max(0.0)
                            } else {
                                0.0
                            }
                        }
                    };
                    assert!(kept < 1e-9, "{keep:?}, {order}: {kept}");
                }
            }
        }
        assert!(grown > 0, "no leg has to grow");
    }

    #[test]
    fn there_is_no_conic_that_bends_away_from_its_end_or_not_at_all() {
        for keep in [Keep::Leg, Keep::End, Keep::Neither, Keep::Fullness] {
            assert!(drawn().leaving_as(jet(-0.05, 0.0), 3, keep).is_none(), "{keep:?}");
            assert!(drawn().leaving_as(jet(0.0, 0.0), 2, keep).is_none(), "{keep:?}");
        }
        // An apex behind the start.
        assert!(drawn().leaving_as(jet(0.01, -0.01), 3, Keep::End).is_none());
    }

    #[test]
    fn two_conics_meet_with_their_corners_where_they_are_where_the_angles_to_their_chords_leave_room() {
        let a = drawn();
        let mirrored = |p: Vec3| Vec3::new(-0.7 * p.x, 0.9 * p.y, 0.0);
        let b = ConicEntity {
            start: mirrored(a.start),
            end: mirrored(a.end),
            apex: mirrored(a.apex),
            shoulder: mirrored(a.shoulder),
        };
        let [into_a, into_b] = between([&a, &b]).expect("both ends lie ahead");
        let bent = [
            a.leaving_as(into_a, 3, Keep::Leg).expect("a conic"),
            b.leaving_as(into_b, 3, Keep::Leg).expect("a conic"),
        ];
        for (is, was) in bent.iter().zip([&a, &b]) {
            assert!(is.apex.dist(was.apex) < 1e-9 && is.end.dist(was.end) < 1e-9);
        }
        // The one is run through against the other.
        let [[curvature_a, change_a], [curvature_b, change_b]] = bent.each_ref().map(bend);
        assert!((curvature_a + curvature_b).abs() < 1e-12 && (change_a - change_b).abs() < 1e-12);
        // Both chords run back over their starts.
        let back = |conic: &ConicEntity<Vec3>| ConicEntity {
            end: Vec3::new(-conic.end.x, conic.end.y, 0.0),
            ..*conic
        };
        assert!(between([&back(&a), &back(&b)]).is_none());
        assert!(between([&a, &a]).is_none(), "legs that run the same way");
    }

    #[test]
    fn a_sketch_without_a_continuity_in_the_curvature_has_nothing_to_bend() {
        let mut s = empty();
        conic(&mut s, Vec2::ZERO, Vec2::new(24.0, 14.0), Vec2::new(15.0, 0.0), 0.4);
        assert!(s.conics_run_on((&s).into()).is_none());
    }
}
