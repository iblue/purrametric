//! The corners and the jumps of curvature along the sides of a grid that only one of two opposite sides has, taken off
//! the sides before the surface they span is formed (see `spanned`).
//!
//! A side that turns at a vertex, or whose curvature jumps there, as where a line runs into an arc, gives this to every
//! line of the spanned surface that runs along it: a crease or a jump of the curvature lies across the whole surface from
//! that side to the other one. Where the opposite side has the like at the same place, it belongs to the shape (an extruded
//! profile, the edges of a prism). Where it does not, nothing says that the surface has it anywhere but along that side,
//! and there the spanned surface is made from the side without it: the energy of the fill then lets it fade from the side
//! into the surface.
//!
//! 1. A jump at a place is taken off a side by a *bump*: a function that is 0 beyond [`REACH`] of the range on either
//!    side of the place, has the jump of its first or second derivative there and is smooth everywhere else.
//! 2. The opposite side has the jump, too, as far as one of its own lies near the place ([`SAME_PLACE`]) and agrees with
//!    it in size and direction ([`ALIKE`]): in space, or once turned as the sides turn along the two others, as far as
//!    they show that they do. The bump is taken off by the rest.
//!
//! 3. So that the corners of the grid stay, the line between the values the bumps have at the two ends of a side is added
//!    back: a line has no curvature, and the opposite side carries none of it.
//!
//! Every weight and the bump follow the places and the sizes of the jumps without a jump of their own. A jump that comes
//! to lie in a corner is none of the side any more, so one near an end counts less and less ([`SAME_PLACE`]).

use std::cmp::Ordering;

use pm_numerics::{
    Mat3, Vec3, clamp_exact, compare_exact, equal_exact, larger_exact, largest_exact, smaller_exact, smoothstep,
};

use super::support::V3;

/// How far a bump reaches to either side of its jump, as a share of the side's range: the length over which the
/// spanned surface turns from its direction or curvature before the jump to that after it. A quarter keeps what is taken
/// off to the part of the side about the jump and lets the curvature change within a hundredth of the way by about a
/// twentieth of its jump.
const REACH: f64 = 0.25;

/// The distance of two jumps on opposite sides, as a share of the range, up to which they count as one jump of the
/// shape, and from which on as two. A hundredth leaves room for a profile whose two copies differ in length by a little;
/// from three hundredths on, two lines side by side would lie across the surface. A jump as near to an end of its side as
/// that counts as one of the corner, in the same measure.
const SAME_PLACE: (f64, f64) = (0.01, 0.03);

/// The agreement of two jumps from which on they count as one, not at all below the first value and in full from the
/// second: twice their product over the sum of their squares, 1 for equal ones and 2r / (1 + r²) for one r times the
/// other. So a jump of half the size of the other (0.8) counts in full and one of an eighth (0.25) not at all.
const ALIKE: (f64, f64) = (0.25, 0.75);

/// The highest value of a bump of the reach 1: of [`corner_bump`] at 0 and, rounded up, of [`bend_bump`].
const HIGHEST: [f64; 2] = [0.2, 0.01];

/// How the sides along u and those along v turn from the one at the start of the other axis to the one at its end, and how
/// far they show that they do, from 0 to 1.
pub(super) type Turns = [(Mat3, f64); 2];

/// The turns of sides that show none.
pub(super) const UNTURNED: Turns = [(Mat3::IDENTITY, 0.0); 2];

/// A jump of the derivatives along a side of a grid.
#[derive(Clone, Copy, Debug)]
pub(super) struct SideJump {
    /// The side: 0 at the start of v, 1 at the end of u, 2 at the end of v, 3 at the start of u. 0 and 2 lie opposite each
    /// other, and 1 and 3.
    pub(super) side: usize,
    /// The place along the side, as a share of the range of the axis it runs along.
    pub(super) at: f64,
    /// The first and the second derivative by that share after the place less those before it.
    pub(super) by: [Vec3; 2],
}

/// The jumps a fill's sides are to lose, and whether the sides are closed.
///
/// Invariant: every jump is the part of one that the opposite side does not have, and one of its two bumps is higher than
/// the resolution given. Established by [`LoneJumps::of`].
pub(super) struct LoneJumps {
    jumps: Vec<SideJump>,
    closed: bool,
}

/// 0 up to the first of `limits`, 1 from the second on, smooth between them.
fn from_to(value: f64, (none, full): (f64, f64)) -> f64 {
    let share = (value - none) / (full - none);
    smoothstep(clamp_exact(share, 0.0, 1.0, "a share of the way, at most all of it"))
}

/// The bump of a jump by 1 of the first derivative at 0, for y = |x| ≤ 1: −(1 − y)⁴ (4 + 6 y + 5 y²) / 20. Its second
/// derivative is at most 0.76, its third does not jump at 0, and it ends with three derivatives of 0.
fn corner_bump(y: f64) -> f64 {
    let left = (1.0 - y) * (1.0 - y);
    -left * left * (4.0 + 6.0 * y + 5.0 * y * y) / 20.0
}

/// The bump of a jump by 1 of the second derivative at 0, for 0 ≤ y = x ≤ 1: −y (1 + y) (1 − y)⁴ / 12, and the opposite of
/// that at −x. The second derivative goes from ½ at 0 to 0 at 1 by at most 1.3 per length; the first and the third do not
/// jump at 0, and it ends with three derivatives of 0.
fn bend_bump(y: f64) -> f64 {
    let left = (1.0 - y) * (1.0 - y);
    -y * (1.0 + y) * left * left / 12.0
}

/// The way from the place `from` to `to` along a side, round a closed one the shorter way.
fn way(from: f64, to: f64, closed: bool) -> f64 {
    let way = to - from;
    if closed { way - way.round() } else { way }
}

/// How far a jump of the opposite side shows that the derivative `order` (0: the first) of `jump` belongs to the shape,
/// from 0 (only this side has it) to 1: the best of them, by its distance and its agreement, in space or once turned with
/// the sides.
fn shared(jump: &SideJump, order: usize, jumps: &[SideJump], closed: bool, turns: &Turns) -> f64 {
    let (turn, weight) = turns[jump.side % 2];
    // (the sides 0 and 3 lie at the start of the other axis)
    let at_start = jump.side == 0 || jump.side == 3;
    let opposite = |other: &&SideJump| other.side == (jump.side + 2) % 4;
    let by_each = jumps.iter().filter(opposite).map(|other| {
        let (one, two) = (jump.by[order], other.by[order]);
        let squares = one.len2() + two.len2();
        if equal_exact(&squares, &0.0, "a sum of squares, exactly 0 where both are") {
            return 0.0;
        }
        let near = 1.0 - from_to(way(jump.at, other.at, closed).abs(), SAME_PLACE);
        let (first, second) = if at_start { (one, two) } else { (two, one) };
        let alike = |first: Vec3| from_to(2.0 * first.dot(second) / squares, ALIKE);
        near * larger_exact(alike(first), weight * alike(turn * first), "two weights of one jump")
    });
    largest_exact(by_each, 0.0, "weights of one jump")
}

impl LoneJumps {
    /// The parts of `jumps` that the opposite side does not have; none whose bumps stay within `resolution`. `closed`:
    /// the sides run round a band. `turns`: how the sides turn along the two others.
    ///
    /// # Cost
    /// The pairs of jumps on opposite sides.
    pub(super) fn of(jumps: &[SideJump], closed: bool, turns: &Turns, resolution: f64) -> LoneJumps {
        let lone = jumps.iter().map(|jump| SideJump {
            by: [0, 1].map(|order| {
                jump.by[order] * (inside(jump.at, closed) * (1.0 - shared(jump, order, jumps, closed, turns)))
            }),
            ..*jump
        });
        let shows = |jump: &SideJump| {
            (0..2).any(|order| {
                let height = jump.by[order].length() * HIGHEST[order] * if order == 0 { REACH } else { REACH * REACH };
                compare_exact(height, resolution, "a height against the bound it is dropped below") == Ordering::Greater
            })
        };
        LoneJumps {
            jumps: lone.filter(shows).collect(),
            closed,
        }
    }

    pub(super) fn is_empty(&self) -> bool {
        self.jumps.is_empty()
    }

    /// What the side `side` loses at the share `at` of its range: the sum of the bumps of its jumps there, less the line
    /// between their values at the ends of a side that is not closed, where it loses nothing.
    ///
    /// # Cost
    /// Three terms per jump.
    pub(super) fn at(&self, side: usize, at: f64) -> Vec3 {
        let bumps = |at: f64| {
            let of_side = self.jumps.iter().filter(|jump| jump.side == side).map(|jump| {
                let x = way(jump.at, at, self.closed);
                let y = smaller_exact(x.abs() / REACH, 1.0, "nothing beyond the reach");
                jump.by[0] * (REACH * corner_bump(y)) + jump.by[1] * (REACH * REACH * bend_bump(y)).copysign(-x)
            });
            of_side.fold(Vec3::ZERO, |sum, bump| sum + bump)
        };
        if self.closed {
            return bumps(at);
        }
        bumps(at) - (bumps(0.0) * (1.0 - at) + bumps(1.0) * at)
    }
}

/// How far a jump at the share `at` lies inside its side and not in a corner, from 0 to 1.
fn inside(at: f64, closed: bool) -> f64 {
    if closed {
        return 1.0;
    }
    from_to(smaller_exact(at, 1.0 - at, "two shares of one range"), SAME_PLACE)
}

#[cfg(test)]
mod tests {
    use super::*;

    const RESOLUTION: f64 = 1e-4;

    /// A jump of the first derivative by `corner` and of the second by `bend`.
    fn jump(side: usize, at: f64, corner: Vec3, bend: Vec3) -> SideJump {
        SideJump {
            side,
            at,
            by: [corner, bend],
        }
    }

    #[test]
    fn the_bumps_have_their_jump_and_no_other_up_to_the_third_derivative() {
        const H: f64 = 1e-3;
        // (the corner's bump is even, the other one odd)
        let corner = |x: f64| corner_bump(x.abs().min(1.0));
        let bend = |x: f64| bend_bump(x.abs().min(1.0)).copysign(-x);
        let slope = |f: &dyn Fn(f64) -> f64, x: f64| (f(x + H) - f(x - H)) / (2.0 * H);
        let second = |f: &dyn Fn(f64) -> f64, x: f64| (f(x + H) - 2.0 * f(x) + f(x - H)) / (H * H);
        assert!((slope(&corner, 2.0 * H) - slope(&corner, -2.0 * H) - 1.0).abs() < 1e-2);
        assert!((second(&corner, 2.0 * H) - second(&corner, -2.0 * H)).abs() < 1e-6);
        assert!((slope(&bend, 2.0 * H) - slope(&bend, -2.0 * H)).abs() < 1e-6);
        assert!((second(&bend, 2.0 * H) - second(&bend, -2.0 * H) - 1.0).abs() < 1e-2);
        for f in [&corner as &dyn Fn(f64) -> f64, &bend] {
            assert_eq!((f(1.0), f(-1.0)), (0.0, 0.0));
            assert!(
                slope(f, 1.0).abs() < 1e-6 && second(f, 1.0).abs() < 1e-3,
                "it ends smoothly"
            );
        }
        for i in 2..1000 {
            let x = i as f64 * H;
            assert!(second(&corner, x).abs() < 0.77, "at {x}");
            assert!((second(&bend, x + H) - second(&bend, x)).abs() < 1.35 * H, "at {x}");
            assert!(corner(x).abs() <= HIGHEST[0] && bend(x).abs() <= HIGHEST[1], "at {x}");
        }
        assert_eq!(corner(0.0), -HIGHEST[0]);
    }

    #[test]
    fn a_jump_both_sides_have_stays_and_a_lone_one_is_taken_off() {
        let by = Vec3::new(0.0, 0.0, 70.0);
        let (corner, bend) = (
            |side, at, by| jump(side, at, by, Vec3::ZERO),
            |side, at, by| jump(side, at, Vec3::ZERO, by),
        );
        for make in [&corner as &dyn Fn(usize, f64, Vec3) -> SideJump, &bend] {
            for (name, jumps, want) in [
                ("no jump", vec![], 0),
                ("a jump of nothing", vec![make(0, 0.4, Vec3::ZERO)], 0),
                ("one below the resolution", vec![make(0, 0.4, by * 1e-6)], 0),
                ("alike", vec![make(0, 0.4, by), make(2, 0.4, by)], 0),
                ("half as large", vec![make(1, 0.4, by), make(3, 0.4, by * 0.5)], 0),
                ("alone", vec![make(0, 0.4, by)], 1),
                ("the other way", vec![make(0, 0.4, by), make(2, 0.4, by * -1.0)], 2),
                ("elsewhere", vec![make(0, 0.4, by), make(2, 0.5, by)], 2),
                ("on the same side", vec![make(0, 0.4, by), make(0, 0.405, by)], 2),
                ("on the side beside", vec![make(0, 0.4, by), make(1, 0.4, by)], 2),
            ] {
                assert_eq!(
                    LoneJumps::of(&jumps, false, &UNTURNED, RESOLUTION).jumps.len(),
                    want,
                    "{name}"
                );
            }
        }
        // a corner is not the jump of curvature opposite
        let lone = LoneJumps::of(&[corner(0, 0.4, by), bend(2, 0.4, by)], false, &UNTURNED, RESOLUTION);
        assert_eq!(lone.jumps.len(), 2);
    }

    #[test]
    fn a_side_loses_its_bumps_and_no_corner_moves() {
        let by = Vec3::new(0.0, 0.0, 70.0);
        for at in [0.4, 0.1, 0.02, 0.0, 1.0] {
            let lone = LoneJumps::of(&[jump(1, at, by, by)], false, &UNTURNED, 0.0);
            assert_eq!(
                (lone.at(1, 0.0), lone.at(1, 1.0)),
                (Vec3::ZERO, Vec3::ZERO),
                "with the jump at {at}"
            );
            assert_eq!(lone.at(0, at), Vec3::ZERO, "another side");
        }
        // round a closed side a bump runs on across the seam
        let lone = LoneJumps::of(&[jump(0, 0.95, by, Vec3::ZERO)], true, &UNTURNED, RESOLUTION);
        assert!((lone.at(0, 0.05) - lone.at(0, 0.85)).length() < 1e-9 && lone.at(0, 0.05).length() > 0.1);
    }

    #[test]
    fn the_sides_change_without_a_jump_where_a_place_slides_past_the_other_or_into_a_corner() {
        let by = Vec3::new(0.0, 0.0, 70.0);
        for (closed, from) in [(false, 0.3), (true, 0.3), (false, -0.1), (false, 0.9)] {
            let steepest = |steps: usize| {
                let sides = |i: usize| {
                    let at = from + 0.2 * i as f64 / steps as f64;
                    let mut jumps = vec![jump(0, 0.4, by, by)];
                    // (beyond the end of the side there is none)
                    if closed || (0.0..=1.0).contains(&at) {
                        jumps.push(jump(2, at, by * 0.8, by * 0.8));
                    }
                    let lone = LoneJumps::of(&jumps, closed, &UNTURNED, 0.0);
                    move |place: f64| [lone.at(0, place), lone.at(2, place)]
                };
                let moved = |i: usize| {
                    let (from, to) = (sides(i), sides(i + 1));
                    let places = (0..=50).map(|k| k as f64 / 50.0);
                    places
                        .flat_map(|place| [0, 1].map(|side| (from(place)[side] - to(place)[side]).length()))
                        .fold(0.0, f64::max)
                };
                (0..steps).map(moved).fold(0.0, f64::max) * steps as f64
            };
            let (coarse, fine) = (steepest(400), steepest(1600));
            assert!(
                fine < 1.05 * coarse,
                "from {from}: a jump would grow by four: {coarse}, {fine}"
            );
        }
    }
}
