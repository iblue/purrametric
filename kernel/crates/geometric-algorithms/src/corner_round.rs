//! The round of a corner of a chain in a plane ([`GeometricAlgorithmsChain::round_corner`]): the circle of a given
//! radius on the inner side of the corner that touches the piece before it and the piece after it. The fillet of a
//! sketch is built on it, for curves of every kind.
//!
//! **The circle grows out of the corner.** The circle of the radius r touches a curve at the parameter t if its centre
//! lies at the distance r on the normal there, on the inner side n: q(t) = C(t) + r·n(t). For both curves it is one
//! point, q₁(t₁) = q₂(t₂), two equations for two contacts. A line and a circle, or two splines, have several such
//! circles; the one that rounds the corner is the end of the family that starts at the corner itself with r = 0 and
//! t₁, t₂ at the ends that meet there. It is followed from there to the radius asked for, so no other circle can be
//! taken for it, and a curve is read at the contacts alone: how it runs beyond them, e.g. a bend sharper than the
//! circle farther along, does not matter.
//!
//! **How the contacts move.** With the curvature k of the curve towards the centre dq/dt = C′·(1 − r·k), so
//! q₁′·dt₁ − q₂′·dt₂ = (n₂ − n₁)·dr. The step of the radius is controlled as that of every march by how far the
//! contacts turn over it ([`marched`]); between two lines, whose contacts do not turn, it is one step.
//!
//! **Where the family ends** no larger circle rounds the corner:
//!
//! | The end | Why |
//! |---|---|
//! | [`CornerRoundError::Short`] | a contact reaches the other end of its piece |
//! | [`CornerRoundError::Tight`] | 1 − r·k vanishes: the curve bends as sharply as the circle, which cuts it beyond |
//! | [`CornerRoundError::Closes`] | the tangents at the contacts become parallel: the arc is half a circle or none |

use std::cmp::Ordering;

use pm_geometry::{ChainPiece, CurveChain, CurveEval, Plane};
use pm_numerics::{
    CORRECTOR_TARGET, Comparison, LINEAR_RESOLUTION, Newton, SolveError, Vec2, Vec3, clamp_exact, compare_exact,
    compare_with_tolerance, solve_small,
};

use crate::blend_build::{Refused, aim_of, marched, refusal, way_of};
use crate::march::{MARCH_CORRECTOR_SHRINKS, MARCH_CORRECTOR_STEPS};

/// The circle that rounds a corner ([`GeometricAlgorithmsChain::round_corner`](crate::GeometricAlgorithmsChain)).
///
/// Invariant: `touches` are the points of the two pieces at `feet`, inside their ranges or at an end; both lie at the
/// radius from `center`, on the normals of the pieces there. Established by `round_corner`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CornerRound {
    /// The centre of the circle.
    pub center: Vec3,
    /// The parameters at which it touches the piece before the corner and the piece after it.
    pub feet: [f64; 2],
    /// The points there.
    pub touches: [Vec3; 2],
}

/// Why no circle of a radius rounds a corner
/// ([`GeometricAlgorithmsChain::round_corner`](crate::GeometricAlgorithmsChain)).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CornerRoundError {
    /// The chain goes straight on at the corner or runs back the way it came: nothing is there to round.
    NoCorner,
    /// The piece with this index is too short: a circle of the radius would touch it past its other end.
    Short {
        /// The index of the piece.
        piece: usize,
    },
    /// The piece with this index bends towards the centre at least as sharply as the circle where it would touch.
    Tight {
        /// The index of the piece.
        piece: usize,
    },
    /// The pieces run parallel where a circle of a smaller radius touches them.
    Closes,
}

/// A curve where a circle touches it.
#[derive(Clone, Copy)]
struct Contact {
    /// The parameter.
    t: f64,
    /// The point of the curve.
    at: Vec3,
    /// The derivative of the curve by its parameter.
    rate: Vec3,
    /// The unit tangent in the direction of the chain.
    along: Vec3,
    /// The unit normal in the plane towards the centre.
    inward: Vec3,
    /// The curvature towards the centre, in 1/mm: positive where the curve bends to its side.
    bend: f64,
}

/// A circle of the family: its radius, the contacts, and how fast their parameters change with the radius.
#[derive(Clone, Copy)]
struct Touching {
    radius: f64,
    contacts: [Contact; 2],
    rates: [f64; 2],
}

/// The two pieces at a corner in their plane.
struct Pair<'a> {
    pieces: [&'a ChainPiece; 2],
    plane: &'a Plane,
    /// The unit vector across the plane about which the chain turns to the left at the corner.
    axis: Vec3,
    /// The radius asked for, the size over which two directions are told apart.
    size: f64,
}

/// The unit tangent of `piece` at `t` in the direction of the chain.
fn along(piece: &ChainPiece, t: f64) -> Vec3 {
    let tangent = piece.tangent_at(t).normalized();
    tangent.expect("a piece of a chain is regular")
}

impl Pair<'_> {
    /// The curve of `side` at its parameter `t`.
    fn contact(&self, side: usize, t: f64) -> Contact {
        let piece = self.pieces[side];
        let d = piece.curve.derivatives(t, 2);
        let along = along(piece, t);
        let inward = self.axis.cross(along);
        Contact {
            t,
            at: d.at(0),
            rate: d.at(1),
            along,
            inward,
            bend: d.curvature().expect("a piece of a chain is regular").dot(inward),
        }
    }

    /// The equation of the contacts for the circle of `radius`: the centre from the one less that from the other, in
    /// the coordinates of the plane, and its derivatives by the two parameters.
    fn apart(&self, contacts: &[Contact; 2], radius: f64) -> (Vec2, [Vec2; 2]) {
        let frame = self.plane.frame();
        let flat = |v: Vec3| Vec2::new(v.dot(frame.x()), v.dot(frame.y()));
        let [a, b] = contacts;
        let rate = |c: &Contact| flat(c.rate * (1.0 - radius * c.bend));
        let gap = (a.at - b.at) + (a.inward - b.inward) * radius;
        (flat(gap), [rate(a), -rate(b)])
    }

    /// The circle of `radius` with these contacts; none where the family ends there: it is as large as the circle of
    /// curvature of a piece at its contact, or the pieces are parallel there.
    fn touching(&self, contacts: [Contact; 2], radius: f64) -> Option<Touching> {
        if (0..2).any(|side| !is_flatter(&contacts[side], radius)) || !self.is_open(&contacts) {
            return None;
        }
        let (_, [a, b]) = self.apart(&contacts, radius);
        let frame = self.plane.frame();
        let turn = contacts[1].inward - contacts[0].inward;
        let rates = solve_small([[a.x, b.x], [a.y, b.y]], [turn.dot(frame.x()), turn.dot(frame.y())])?;
        Some(Touching {
            radius,
            contacts,
            rates,
        })
    }

    /// Whether the chain still turns to its side from the one contact to the other, over the size of the circle.
    fn is_open(&self, [a, b]: &[Contact; 2]) -> bool {
        match b.along.side_within(a.inward, self.size, LINEAR_RESOLUTION) {
            Comparison::Greater => true,
            Comparison::Within | Comparison::Less => false,
        }
    }

    /// The circle of `radius` that follows `from`.
    ///
    /// # Errors
    /// Where there is none, or it lies too far from `from` to tell that it follows.
    fn step(&self, from: &Touching, radius: f64) -> Result<Touching, Refused> {
        let more = radius - from.radius;
        let ranges = self.pieces.map(|p| (p.t0, p.t1));
        let start = [0, 1].map(|side| {
            let (t0, t1) = ranges[side];
            let aimed = from.contacts[side].t + from.rates[side] * more;
            clamp_exact(
                aimed,
                t0,
                t1,
                "a parameter as aimed at, held in the range the curve is known over",
            )
        });
        let found = Newton::solve_within(
            |t: &[f64; 2]| {
                let (gap, [a, b]) = self.apart(&[self.contact(0, t[0]), self.contact(1, t[1])], radius);
                ([gap.x, gap.y], [[a.x, b.x], [a.y, b.y]])
            },
            start,
            (ranges.map(|(t0, _)| t0), ranges.map(|(_, t1)| t1)),
            CORRECTOR_TARGET,
            (MARCH_CORRECTOR_STEPS, MARCH_CORRECTOR_SHRINKS),
        )
        .map_err(Refused::Failed)?;
        let contacts = [self.contact(0, found[0]), self.contact(1, found[1])];
        let to = self
            .touching(contacts, radius)
            .ok_or(Refused::Failed(SolveError::NotConverged))?;
        refusal(ways(from, &to)).map_or(Ok(to), Err)
    }

    /// Why the family ends at `last`, the largest circle that was found: by the measure that has come down farthest
    /// from 1 towards 0, where each of the ends lies ([`CornerRoundError`]).
    fn end_after(&self, last: &Touching, first: usize) -> CornerRoundError {
        let [a, b] = &last.contacts;
        let mut measures = vec![(b.along.dot(a.inward), CornerRoundError::Closes)];
        for (side, contact) in last.contacts.iter().enumerate() {
            let piece = self.pieces[side];
            let far = if side == 0 {
                piece.start_parameter()
            } else {
                piece.end_parameter()
            };
            let index = first + side;
            measures.push((
                (far - contact.t).abs() / (piece.t1 - piece.t0),
                CornerRoundError::Short { piece: index },
            ));
            measures.push((
                1.0 - last.radius * contact.bend,
                CornerRoundError::Tight { piece: index },
            ));
        }
        let nearer = |a: (f64, CornerRoundError), b: (f64, CornerRoundError)| {
            let order = compare_exact(
                b.0,
                a.0,
                "shares of one kind, the least of which names the end; a tie is the first",
            );
            if order == Ordering::Less { b } else { a }
        };
        measures.into_iter().reduce(nearer).expect("there are five measures").1
    }
}

/// Whether a circle of `radius` is smaller than the circle of curvature of the curve at the contact, or the curve bends
/// the other way.
fn is_flatter(contact: &Contact, radius: f64) -> bool {
    match compare_with_tolerance(radius * contact.bend, 1.0, LINEAR_RESOLUTION * contact.bend.abs()) {
        Comparison::Less => true,
        Comparison::Within | Comparison::Greater => false,
    }
}

/// The ways of both contacts over the step from one circle to another ([`way_of`]).
fn ways(from: &Touching, to: &Touching) -> [[f64; 3]; 2] {
    [0, 1].map(|side| {
        let moving = |s: &Touching| (s.contacts[side].at, s.contacts[side].rate * s.rates[side]);
        way_of(moving(from), moving(to), to.radius - from.radius)
    })
}

/// See [`crate::GeometricAlgorithmsChain::round_corner`].
pub(crate) fn round_corner(
    chain: &CurveChain,
    plane: &Plane,
    corner: usize,
    radius: f64,
) -> Result<CornerRound, CornerRoundError> {
    let pieces = chain.pieces();
    assert!(
        corner + 1 < pieces.len(),
        "a corner lies between two pieces of the chain, got the end of piece {corner} of {}",
        pieces.len()
    );
    assert!(
        radius.is_finite() && compare_with_tolerance(radius, 0.0, LINEAR_RESOLUTION) == Comparison::Greater,
        "a corner is rounded by a radius beyond the linear resolution, got {radius}"
    );
    let pair = [&pieces[corner], &pieces[corner + 1]];
    let ends = [pair[0].end_parameter(), pair[1].start_parameter()];
    let [arriving, leaving] = [0, 1].map(|side| along(pair[side], ends[side]));
    let normal = plane.frame().z();
    let axis = match leaving.side_within(normal.cross(arriving), radius, LINEAR_RESOLUTION) {
        Comparison::Greater => normal,
        Comparison::Less => -normal,
        Comparison::Within => return Err(CornerRoundError::NoCorner),
    };
    let pair = Pair {
        pieces: pair,
        plane,
        axis,
        size: radius,
    };
    let start = pair
        .touching([pair.contact(0, ends[0]), pair.contact(1, ends[1])], 0.0)
        .ok_or(CornerRoundError::NoCorner)?;
    let mut last = start;
    let grown = marched(
        start,
        radius,
        |s| s.radius,
        |from, r| pair.step(from, r),
        |from, to| aim_of(ways(from, to)),
        |s| last = *s,
    );
    let round = grown.map_err(|_| pair.end_after(&last, corner))?;
    let [a, b] = round.contacts;
    Ok(CornerRound {
        center: ((a.at + a.inward * radius) + (b.at + b.inward * radius)) * 0.5,
        feet: [a.t, b.t],
        touches: [a.at, b.at],
    })
}

#[cfg(test)]
mod tests {
    use std::f64::consts::{FRAC_PI_2, PI};
    use std::sync::Arc;

    use pm_geometry::{Circle, ConicArc, Curve, Ellipse, Frame, KnotVector, Line, NurbsCurve};
    use pm_numerics::{SplitMix64, sin_cos, sqrt};

    use super::*;
    use crate::{GeometricAlgorithmsChain, GeometricAlgorithmsCurve, Join};

    /// Within this of a closed form, in mm: well above the target of the corrector.
    const CLOSE: f64 = 1e-6;

    /// How many corners the random tests try.
    const CASES: u64 = 400;

    /// The plane z = 0 with its normal up.
    fn ground() -> Plane {
        Plane::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel"))
    }

    /// The direction at the angle `a` from x in the plane z = 0.
    fn direction(a: f64) -> Vec3 {
        let (sin, cos) = sin_cos(a);
        Vec3::new(cos, sin, 0.0)
    }

    /// The line of the length `length` that leaves the origin at the angle `a`.
    fn line(a: f64, length: f64) -> ChainPiece {
        ChainPiece::new(Curve::Line(Line::new(Vec3::ZERO, direction(a))), 0.0, length, false)
    }

    /// The arc of `radius` that leaves the origin at the angle `a` and bends to the left, or to the right where `left`
    /// is false, over the angle `opening`.
    fn arc(a: f64, radius: f64, opening: f64, left: bool) -> ChainPiece {
        let side = if left { 1.0 } else { -1.0 };
        let center = direction(a + side * FRAC_PI_2) * radius;
        let frame = Frame::new(center, Vec3::Z * side, -center).expect("not parallel");
        ChainPiece::new(Curve::Circle(Circle::new(frame, radius)), 0.0, opening, false)
    }

    /// The conic of the fullness `rho` that leaves the origin at the angle `a` towards an apex at the distance `leg`
    /// and ends at `end`.
    fn conic(a: f64, leg: f64, end: Vec3, rho: f64) -> ChainPiece {
        let knots = KnotVector::new(2, vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0], false).expect("valid knots");
        let points = vec![Vec3::ZERO, direction(a) * leg, end];
        let weights = vec![1.0, rho / (1.0 - rho), 1.0];
        let curve = NurbsCurve::new(Arc::new(knots), points, weights).expect("regular");
        assert!((ConicArc::rho_of(curve.weight(1)) - rho).abs() < CLOSE);
        ChainPiece::new(Curve::Nurbs(Arc::new(curve)), 0.0, 1.0, false)
    }

    /// The chain that arrives at the origin along `first` run backwards and leaves it along `second`.
    fn corner(first: &ChainPiece, second: &ChainPiece) -> CurveChain {
        let arriving = ChainPiece::new(first.curve.clone(), first.t0, first.t1, !first.reversed);
        CurveChain::new(vec![arriving, second.clone()], false)
    }

    /// Asserts that the circle touches both pieces inside: at the radius from the centre, on the normal there, on the
    /// same side of both, and with no place of a piece nearer to the centre beside the contact.
    fn assert_touches(chain: &CurveChain, round: &CornerRound, radius: f64, case: &str) {
        for (side, piece) in chain.pieces().iter().enumerate() {
            let t = round.feet[side];
            assert!((piece.t0..=piece.t1).contains(&t), "{case}: {t} beside piece {side}");
            let at = piece.curve.eval(t);
            assert!(
                at.dist(round.touches[side]) < CLOSE,
                "{case}: the contact of piece {side}"
            );
            let arm = round.center - at;
            assert!(
                (arm.length() - radius).abs() < CLOSE,
                "{case}: {} from piece {side}",
                arm.length()
            );
            let along = along(piece, t);
            assert!(
                arm.dot(along).abs() < CLOSE * (1.0 + radius),
                "{case}: not across piece {side}"
            );
            for step in [-1e-3, 1e-3] {
                let beside = (t + step * (piece.t1 - piece.t0)).clamp(piece.t0, piece.t1);
                assert!(
                    piece.curve.eval(beside).dist(round.center) > radius - CLOSE,
                    "{case}: piece {side} runs through the circle"
                );
            }
        }
    }

    #[test]
    fn a_corner_of_two_lines_has_the_circle_of_its_bisector() {
        for opening in [0.05, 0.7, FRAC_PI_2, 2.5, 3.1] {
            for turned in [opening, -opening] {
                let chain = corner(&line(0.3, 200.0), &line(0.3 + turned, 200.0));
                let round = chain.round_corner(&ground(), 0, 2.0).expect("long lines");
                let (sin, cos) = sin_cos(opening / 2.0);
                let center = direction(0.3 + turned / 2.0) * (2.0 / sin);
                assert!(round.center.dist(center) < CLOSE, "{turned}: {:?}", round.center);
                for foot in round.feet {
                    assert!((foot - 2.0 * cos / sin).abs() < CLOSE, "{turned}: {foot}");
                }
                assert_touches(&chain, &round, 2.0, "two lines");
            }
        }
    }

    #[test]
    fn a_line_and_a_quarter_circle_have_the_circle_that_touches_it_from_inside() {
        // The line along −x, the circle of the radius 5 about (−5, 0) from the origin up.
        let chain = corner(&line(PI, 6.0), &arc(FRAC_PI_2, 5.0, FRAC_PI_2, true));
        let round = chain
            .round_corner(&ground(), 0, 1.0)
            .expect("a line and a quarter circle");
        assert!(round.center.dist(Vec3::new(sqrt(15.0) - 5.0, 1.0, 0.0)) < CLOSE);
        assert_touches(&chain, &round, 1.0, "a line and an arc");
    }

    /// A curve of a random kind that leaves the origin at the angle `a`: a line, an arc, a conic or an arc of an
    /// ellipse.
    fn drawn(r: &mut SplitMix64, a: f64) -> (&'static str, ChainPiece) {
        let left = r.between(0.0, 1.0) < 0.5;
        let side = if left { 1.0 } else { -1.0 };
        match r.between(0.0, 4.0) as usize {
            0 => ("line", line(a, r.between(5.0, 60.0))),
            1 => ("arc", arc(a, r.between(5.0, 60.0), r.between(0.3, 3.0), left)),
            2 => {
                let leg = r.between(5.0, 40.0);
                let end = direction(a) * r.between(0.0, 60.0) + direction(a + side * FRAC_PI_2) * r.between(5.0, 40.0);
                ("conic", conic(a, leg, end, r.between(0.1, 0.95)))
            }
            _ => {
                let (long, short) = (r.between(10.0, 60.0), r.between(4.0, 9.0));
                // At the end of an axis, where the ellipse runs across it.
                let (major, start) = if r.between(0.0, 1.0) < 0.5 {
                    (direction(a - side * FRAC_PI_2), 0.0)
                } else {
                    (direction(a) * -1.0, FRAC_PI_2)
                };
                let place = |t: f64| {
                    Ellipse::new(
                        Frame::new(Vec3::ZERO, Vec3::Z * side, major).expect("a frame"),
                        long,
                        short,
                    )
                    .eval(t)
                };
                let frame = Frame::new(-place(start), Vec3::Z * side, major).expect("a frame");
                let ellipse = Curve::Ellipse(Ellipse::new(frame, long, short));
                (
                    "ellipse",
                    ChainPiece::new(ellipse, start, start + r.between(0.5, 3.0), false),
                )
            }
        }
    }

    #[test]
    fn a_circle_that_grew_out_of_a_corner_touches_both_curves_and_is_the_crossing_of_their_offsets() {
        let (mut both, mut alone, mut beside) = (0, 0, Vec::new());
        for case in 0..CASES {
            let mut r = SplitMix64::new(case);
            let opening = r.between(0.3, 2.9);
            let (one, first) = drawn(&mut r, 0.0);
            let (other, second) = drawn(&mut r, opening);
            let chain = corner(&first, &second);
            let radius = r.between(0.2, 8.0);
            let case = format!("case {case}, {one} and {other}, radius {radius}");
            let grown = chain.round_corner(&ground(), 0, radius);
            if let Ok(round) = &grown {
                assert_touches(&chain, round, radius, &case);
            }
            // The chain arrives against `first`, so the inner side is on its right.
            let crossing = chain.offset_in(&ground(), -radius, Join::Mitre).ok().filter(|moved| {
                let center = moved[0].end;
                chain
                    .pieces()
                    .iter()
                    .all(|p| (p.curve.project(center, p.t0, p.t1).1 - radius).abs() < LINEAR_RESOLUTION)
            });
            match (grown, crossing) {
                (Ok(round), Some(moved)) if round.center.dist(moved[0].end) < LINEAR_RESOLUTION => both += 1,
                (Ok(_), Some(_)) => beside.push(case),
                (Ok(_), None) => {
                    let is_known = [one, other].iter().all(|kind| ["line", "arc"].contains(kind));
                    assert!(!is_known, "{case}: the offset has no such circle");
                    alone += 1;
                }
                (Err(why), Some(_)) => beside.push(format!("{case}: {why:?}")),
                (Err(_), None) => {}
            }
        }
        assert!(beside.is_empty(), "{beside:#?}");
        // Of a line and an arc the offset has every circle; of the others none where the whole curve has no offset.
        assert!(
            both > CASES / 2 && alone > 0,
            "{both} by both, {alone} by the growth alone"
        );
    }

    #[test]
    fn a_bend_sharper_than_the_circle_beyond_the_contact_does_not_matter() {
        // A conic close to its legs: nearly straight at its start, with a radius of curvature far below 3 at the apex.
        let full = conic(0.0, 30.0, Vec3::new(30.0, 30.0, 0.0), 0.95);
        let chain = corner(&line(FRAC_PI_2, 20.0), &full);
        let round = chain
            .round_corner(&ground(), 0, 3.0)
            .expect("a circle at the straight start");
        assert_touches(&chain, &round, 3.0, "a full conic");
        assert!(
            chain.offset_in(&ground(), 3.0, Join::Mitre).is_err(),
            "the whole conic has no offset"
        );
    }

    #[test]
    fn where_no_circle_of_the_radius_rounds_the_corner_the_reason_is_told() {
        let told = |first: &ChainPiece, second: &ChainPiece, radius: f64| {
            corner(first, second).round_corner(&ground(), 0, radius).map(|_| ())
        };
        let long = line(PI, 100.0);
        let up = line(FRAC_PI_2, 100.0);
        assert_eq!(told(&long, &line(0.0, 100.0), 1.0), Err(CornerRoundError::NoCorner));
        assert_eq!(told(&long, &long, 1.0), Err(CornerRoundError::NoCorner));
        assert_eq!(
            told(&line(PI, 5.0), &up, 6.0),
            Err(CornerRoundError::Short { piece: 0 })
        );
        assert_eq!(
            told(&long, &line(FRAC_PI_2, 5.0), 6.0),
            Err(CornerRoundError::Short { piece: 1 })
        );
        // Half a circle of the radius 2 over the line: the largest circle between them has half of it, and touches both
        // where they are parallel.
        let hook = arc(FRAC_PI_2, 2.0, PI, true);
        assert_eq!(told(&long, &hook, 0.99), Ok(()));
        assert_eq!(told(&long, &hook, 1.01), Err(CornerRoundError::Closes));
    }

    #[test]
    fn a_circle_grows_up_to_the_circle_of_curvature_of_a_piece() {
        // A conic that bends into the corner, the more the nearer it comes to its shoulder.
        let chain = corner(
            &line(PI, 100.0),
            &conic(FRAC_PI_2, 20.0, Vec3::new(-20.0, 20.0, 0.0), 0.8),
        );
        let (mut fits, mut fails) = (9.0, 20.0);
        for _ in 0..30 {
            let radius = (fits + fails) / 2.0;
            match chain.round_corner(&ground(), 0, radius) {
                Ok(_) => fits = radius,
                Err(why) => {
                    assert_eq!(why, CornerRoundError::Tight { piece: 1 }, "{radius}");
                    fails = radius;
                }
            }
        }
        let last = chain.round_corner(&ground(), 0, fits).expect("the largest that fits");
        assert_touches(&chain, &last, fits, "the largest circle");
        let bend = chain.pieces()[1]
            .curve
            .derivatives(last.feet[1], 2)
            .curvature()
            .expect("regular")
            .length();
        assert!((1.0 / bend - fits).abs() < 0.01 * fits, "{fits} against {}", 1.0 / bend);
    }

    #[test]
    fn a_chain_run_backwards_or_a_part_of_a_longer_one_has_the_same_circle() {
        let (first, second) = (
            conic(PI, 20.0, Vec3::new(-30.0, 15.0, 0.0), 0.6),
            arc(1.0, 25.0, 1.5, true),
        );
        let chain = corner(&first, &second);
        let round = chain.round_corner(&ground(), 0, 4.0).expect("a circle");
        assert_touches(&chain, &round, 4.0, "a conic and an arc");
        let back = corner(&second, &first)
            .round_corner(&ground(), 0, 4.0)
            .expect("a circle");
        assert!(back.center.dist(round.center) < CLOSE);
        assert!((back.feet[0] - round.feet[1]).abs() < CLOSE && (back.feet[1] - round.feet[0]).abs() < CLOSE);
        let before = Line::new(Vec3::new(-30.0, 15.0, 0.0), Vec3::Y);
        let longer =
            std::iter::once(ChainPiece::new(Curve::Line(before), 0.0, 9.0, true)).chain(chain.pieces().iter().cloned());
        let longer = CurveChain::new(longer.collect(), false);
        assert!(
            longer
                .round_corner(&ground(), 1, 4.0)
                .expect("a circle")
                .center
                .dist(round.center)
                < CLOSE
        );
    }
}
