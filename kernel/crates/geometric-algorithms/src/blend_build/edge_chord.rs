//! The cross section of a chamfer that is measured from its edge ([`EdgeChord`]): its own system of four equations, its
//! solve from a neighbouring cross section, the first cross section, and the proof that a place of the edge has none.
//!
//! With E the point of the edge at u, T its unit tangent there and P_k the contact point on the support k at its
//! parameters, both contact points lie in the plane across the edge, and each has one more equation:
//!
//! | The contact point | Equations |
//! |---|---|
//! | of a given length ℓ | (P − E) · T = 0, (\|P − E\|² − ℓ²) / 2ℓ = 0 |
//! | beside the angle α in the other one, Q, of the length ℓ | (P − E) · T = 0, (P − Q) · W = 0 |
//!
//! with W = (sin α · (E − Q) − cos α · R(E − Q)) / ℓ, the unit normal of the chord from Q at the angle α to its way
//! back to the edge, R the quarter turn about T from that way to the side of the other support
//! ([`SupportSide::quarter_turn`]). All values are lengths. The equations of a given length read their own support
//! alone, so nothing about the other one, neither its curvature nor how the edge opens, can take such a contact point
//! away. They become singular where the support turns back towards the edge, at the farthest point it reaches.
//!
//! No equation has a ball. In the record of a solution ([`SectionSolution`]) the point of the edge takes the place of
//! the centre, from which the contact points have their distances. A march therefore follows the contact points
//! themselves ([`Build::moving_points`]): the edge can run straight on while a contact point turns.
//!
//! **The first cross section** has no neighbour to start from ([`Build::edge_chord_grown_at`]). A contact point of a
//! given length comes out of the edge on its own support as its length grows. The one beside an angle is turned to: the
//! chord at the angle 0 is the way back to the edge, which meets the other support there, and as the angle grows to α
//! its point runs over the support away from the edge. How the supports open at the edge is not asked: where the other
//! support bends towards the chord it meets it also at an angle by which they do not turn at the edge.
//!
//! **A support without a contact point** ([`Build::without_contact`]). The plane across the edge cuts the support in a
//! curve, and the contact point is the first point of it from the edge on whose miss is zero (see the next table).
//! Where the curve runs from the edge out of the reach of the body, or around back to the edge, without one, there is
//! none: a proof, however far the solve of a cross section came. What another branch of the same surface does counts
//! for nothing, such as the far side of a rod.
//!
//! **Where a curve on a support meets the contact curve.** A point X of the support lies in the plane across the edge of
//! one cross section near it, and there its miss tells on which side of the contact curve it lies
//! ([`beyond_contact`]), below zero on the side of the edge:
//!
//! | The contact point of the support | The miss of X |
//! |---|---|
//! | of a given length ℓ | \|X − E\| − ℓ, the distance negative where the support does not run |
//! | beside the angle in the other one, Q | −(X − Q) · W, the distance of X from the line of the chord |
//!
//! Neither asks for the cross section: the second needs Q, which its own support alone determines
//! ([`Build::given_contact`]). So a walk along the curve finds the first place where the miss is zero without the
//! contact curve as a curve ([`first_on_contact`]), also beyond the ends of the edge, where no fit reaches yet. The
//! contact point beside an angle runs off to infinity where the supports turn by no more than the angle, and there
//! the miss stays as regular as anywhere: the walk passes such a place without a step more.

use std::cmp::Ordering;
use std::f64::consts::TAU;

use pm_geometry::{
    BlendSupport, BlendSurface, Blended, Circle, Curve, CurveEval, EdgeChord, Frame, Line, Plane, SectionSolution,
    SupportSide, Surface, SurfaceEval, Symmetry, unroll,
};
use pm_numerics::{
    ANGULAR_RESOLUTION, Box2, Box3, CORRECTOR_TARGET, Comparison, GN_MAX_SHRINKS, LINEAR_RESOLUTION, NEWTON_MAX_STEPS,
    Newton, SolveError, Transform, Vec2, Vec3, clamp_exact, classify, compare_exact, compare_with_tolerance, cos, sin,
    solve_small,
};
use pm_trace::{Counter, Trace};

use super::Build;
use super::support::{Orientation, SupportPoint};
use super::system::{FIRST_SCALE, MovingPoint, Refused, SectionPlane, aim_of, marched, refusal, way_of};
use crate::meeting::{Walked, first_place};
use crate::{BranchEnds, GeometricAlgorithmsSurface, Hints, SearchRegion};

/// The system of a chord measured from its edge at one x ([`Build::edge_chord_in`]).
///
/// Invariant: all of it is that of one x, one u and one size. Established by [`Build::edge_chord_in`].
#[derive(Clone, Copy)]
struct ChordEvaluation {
    /// Both supports at their contact points.
    points: [SupportPoint; 2],
    value: [f64; 4],
    jacobian: [[f64; 4]; 4],
    /// The derivative by u at fixed x.
    partial: [f64; 4],
}

impl ChordEvaluation {
    /// Sets the equation `row` to `equation` on the contact point on `side`, whose march follows the edge.
    fn set(&mut self, row: usize, side: SupportSide, equation: OwnEquation) {
        let column = 2 * side.index();
        self.value[row] = equation.value;
        self.jacobian[row][column..column + 2].copy_from_slice(&equation.by_place);
        self.partial[row] = equation.by_march;
    }
}

/// An equation on a contact point that reads its own support alone, at one point of it.
#[derive(Clone, Copy)]
struct OwnEquation {
    value: f64,
    /// The derivatives by the parameters of the support.
    by_place: [f64; 2],
    /// The derivative at a fixed point of the support by what a march of the contact point follows ([`Contact::at`]):
    /// the place u along the edge, or the angle of a chord that turns.
    by_march: f64,
}

impl OwnEquation {
    /// (P − E) · T = 0: `own` lies in the plane across the edge.
    fn across_the_edge(own: &SupportPoint, plane: &SectionPlane) -> OwnEquation {
        let from_edge = own.point - plane.point;
        OwnEquation {
            value: from_edge.dot(plane.tangent),
            by_place: [own.su, own.sv].map(|by| by.dot(plane.tangent)),
            by_march: from_edge.dot(plane.tangent_rate) - plane.rate.dot(plane.tangent),
        }
    }

    /// (P − E) · d = 0: `own` lies straight above or below the edge as seen across the direction d, `direction`, or at
    /// it.
    fn beside_the_edge(own: &SupportPoint, plane: &SectionPlane, direction: Vec3) -> OwnEquation {
        OwnEquation {
            value: (own.point - plane.point).dot(direction),
            by_place: [own.su, own.sv].map(|by| by.dot(direction)),
            by_march: -plane.rate.dot(direction),
        }
    }

    /// (|P − O|² − ℓ²) / 2ℓ = 0: `own` lies at the length ℓ, `length`, from the point O, `origin`, which moves with the
    /// point of the edge.
    fn at_length(own: &SupportPoint, plane: &SectionPlane, origin: Vec3, length: f64) -> OwnEquation {
        let way = (own.point - origin) * (1.0 / length);
        OwnEquation {
            value: (way.dot(way) - 1.0) * length / 2.0,
            by_place: [own.su, own.sv].map(|by| way.dot(by)),
            by_march: -way.dot(plane.rate),
        }
    }

    /// (P − Q) · W = 0: `own` lies on the line of the chord from the point Q, `from`, with `normal` its normal W and
    /// `direction` its direction, by which the normal changes as the chord turns about Q ([`ChordTurn`]). A march
    /// follows it by the angle of the chord.
    fn on_the_chord(own: &SupportPoint, from: Vec3, normal: Vec3, direction: Vec3) -> OwnEquation {
        let way = own.point - from;
        OwnEquation {
            value: way.dot(normal),
            by_place: [own.su, own.sv].map(|by| by.dot(normal)),
            by_march: way.dot(direction),
        }
    }

    /// The same equation for a march at one place of the edge, on which it does not depend.
    fn at_one_place(self) -> OwnEquation {
        OwnEquation { by_march: 0.0, ..self }
    }
}

/// The turn of a chord about the tangent: the side of the contact point it starts at and the sine and the cosine of its
/// angle, over the length it starts at. The linear maps from the way back to the edge to the normal W of the chord (see
/// the module) and to its direction.
#[derive(Clone, Copy)]
pub(super) struct ChordTurn {
    given: SupportSide,
    sin: f64,
    cos: f64,
}

impl ChordTurn {
    fn new(given: SupportSide, length: f64, angle: f64) -> ChordTurn {
        ChordTurn {
            given,
            sin: sin(angle) / length,
            cos: cos(angle) / length,
        }
    }

    /// The normal of the chord, towards the edge, with `v` the way back to the edge and `tangent` its tangent.
    pub(super) fn normal(&self, v: Vec3, tangent: Vec3) -> Vec3 {
        v * self.sin - self.given.quarter_turn(v, tangent) * self.cos
    }

    /// The change of the normal where the tangent alone changes, by `tangent_rate`.
    fn by_tangent(&self, v: Vec3, tangent_rate: Vec3) -> Vec3 {
        self.given.quarter_turn(v, tangent_rate) * -self.cos
    }

    /// The direction of the chord from the contact point it starts at to the other one, `v` and `tangent` as for
    /// [`Self::normal`]: the derivative of the normal by the angle.
    pub(super) fn direction(&self, v: Vec3, tangent: Vec3) -> Vec3 {
        v * self.cos + self.given.quarter_turn(v, tangent) * self.sin
    }
}

/// What fixes the contact point of `chord` on the support `side`: the side and the length of the contact point it is
/// told from, its own or beside an angle the one the chord starts at, and the turn of the chord from there; empty where
/// its own length is given.
pub(super) fn measure_on(chord: EdgeChord, side: SupportSide) -> ((SupportSide, f64), Option<ChordTurn>) {
    match chord {
        EdgeChord::LengthAngle {
            side: given,
            length,
            angle,
        } if given != side => ((given, length), Some(ChordTurn::new(given, length, angle))),
        EdgeChord::LengthAngle { length, .. } => ((side, length), None),
        EdgeChord::Lengths(lengths) => ((side, lengths[side.index()]), None),
    }
}

/// A contact point that its own support alone determines, as a march follows it.
///
/// Invariant: `point` is the point of the support at `place`; `place_rate` and `rate` are the derivatives of both by
/// `at`. Established by [`Build::contact_by`].
#[derive(Clone, Copy)]
struct Contact {
    /// What the march follows: the place u along the edge, or the angle of a chord that turns.
    at: f64,
    place: Vec2,
    place_rate: Vec2,
    point: Vec3,
    rate: Vec3,
}

impl Contact {
    /// The way of the point over the step to `next`, as a march reads it ([`way_of`]).
    fn way_to(&self, next: &Contact) -> [[f64; 3]; 1] {
        [way_of(
            (self.point, self.rate),
            (next.point, next.rate),
            next.at - self.at,
        )]
    }
}

/// The contact point of a given length at one place of the edge (see the module).
///
/// Invariant: `contact` lies in the plane across the edge at the place u it is followed by, at its length from the point
/// of the edge there, where the support leads away from the edge. Established by [`Build::given_contact`].
#[derive(Clone, Copy)]
struct GivenContact {
    /// The point of the edge and its derivative by u.
    edge: MovingPoint,
    contact: Contact,
}

impl Build<'_> {
    /// The system of the chord `chord` in `plane` at the unknowns x (see the module). Empty at a pole of a support.
    ///
    /// # Cost
    /// The derivatives of both supports.
    fn edge_chord_in(
        &self,
        plane: &SectionPlane,
        x: &[f64; 4],
        chord: EdgeChord,
        orientation: &Orientation,
    ) -> Option<ChordEvaluation> {
        let points = [
            self.support_point_in(0, x[0], x[1], orientation)?,
            self.support_point_in(1, x[2], x[3], orientation)?,
        ];
        let (tangent, tangent_rate) = (plane.tangent, plane.tangent_rate);
        let mut at = ChordEvaluation {
            points,
            value: [0.0; 4],
            jacobian: [[0.0; 4]; 4],
            partial: [0.0; 4],
        };
        for side in [SupportSide::Left, SupportSide::Right] {
            let k = side.index();
            let own = &points[k];
            at.set(2 * k, side, OwnEquation::across_the_edge(own, plane));
            let row = 2 * k + 1;
            if let Some(length) = chord.given_length(side) {
                at.set(row, side, OwnEquation::at_length(own, plane, plane.point, length));
            } else if let EdgeChord::LengthAngle {
                side: given,
                length,
                angle,
            } = chord
            {
                let other = &points[1 - k];
                let turn = ChordTurn::new(given, length, angle);
                let (between, to_edge) = (own.point - other.point, plane.point - other.point);
                let normal = turn.normal(to_edge, tangent);
                at.value[row] = between.dot(normal);
                at.partial[row] =
                    between.dot(turn.normal(plane.rate, tangent) + turn.by_tangent(to_edge, tangent_rate));
                for (column, by) in [2 * k, 2 * k + 1].into_iter().zip([own.su, own.sv]) {
                    at.jacobian[row][column] = by.dot(normal);
                }
                // The other contact point moves the start of the chord and with it the way back to the edge.
                for (column, by) in [2 - 2 * k, 3 - 2 * k].into_iter().zip([other.su, other.sv]) {
                    at.jacobian[row][column] = -by.dot(normal) - between.dot(turn.normal(by, tangent));
                }
            }
        }
        Some(at)
    }

    /// The cross section at u of the chord `chord` solved from the start x0, with its derivatives by u; its parameters
    /// on the sheet of the start ([`Self::settled`]).
    ///
    /// # Errors
    /// Those of Newton, also where a support does not reach its length or the chord does not meet the other support;
    /// [`SolveError::Singular`] at a pole of a support and where a support turns back towards the edge;
    /// [`SolveError::NotConverged`] where the solution is another one of its equations ([`Self::is_contact`]).
    ///
    /// # Cost
    /// A Newton solve of the system of four unknowns.
    pub(super) fn solve_edge_chord(
        &self,
        u: f64,
        x0: [f64; 4],
        chord: EdgeChord,
    ) -> Result<SectionSolution, SolveError> {
        Trace::count(Counter::BlendSections, 1);
        let plane = self.section_plane(u);
        let orientation = Orientation::default();
        let (x, at) = self.settled(
            x0,
            |x| self.edge_chord_in(&plane, x, chord, &orientation),
            |at| (at.value, at.jacobian),
            |at| Self::conditioned_target(&at.jacobian, &at.points[0], &at.points[1]),
        )?;
        for side in [SupportSide::Left, SupportSide::Right] {
            let [own, other] = [side, side.other()].map(|side| &at.points[side.index()]);
            let from = measure_on(chord, side).1.map(|turn| (other.point, turn));
            if !self.is_contact(side, own, &plane, from) {
                return Err(SolveError::NotConverged);
            }
        }
        let rate = solve_small(at.jacobian, at.partial.map(|p| -p)).ok_or(SolveError::Singular)?;
        let [a, b] = at.points;
        Ok(SectionSolution {
            u,
            x,
            rate,
            ball: plane.point,
            ball_rate: plane.rate,
            radius: chord.lever(),
            radius_rate: 0.0,
            radius_accel: 0.0,
            contacts: [a.point, b.point],
            contact_rates: [a.su * rate[0] + a.sv * rate[1], b.su * rate[2] + b.sv * rate[3]],
        })
    }

    /// Whether `own`, a point of the support `side` in `plane` at which the equation of the contact point there holds, is
    /// that contact point; `from` the contact point its chord starts at beside an angle, with the turn of the chord,
    /// empty at a given length.
    ///
    /// The equation has other solutions. At a length: the point behind the edge, where the support does not run, or the
    /// one after the support has turned back towards the edge. Beside an angle: the point where the support crosses the
    /// line of the chord once more, and one on that line behind the contact point the chord starts at, as on a plane
    /// that opens by less than the angle. At the contact point the support leads outward ([`Self::leads`]), beside an
    /// angle ahead on the chord by more than the linear resolution.
    ///
    /// # Cost
    /// O(1).
    fn is_contact(
        &self,
        side: SupportSide,
        own: &SupportPoint,
        plane: &SectionPlane,
        from: Option<(Vec3, ChordTurn)>,
    ) -> bool {
        let Some((from, turn)) = from else {
            return self.leads(side, own, plane.tangent, own.point - plane.point);
        };
        let back = plane.point - from;
        let along = (own.point - from).dot(turn.direction(back, plane.tangent));
        classify(along, LINEAR_RESOLUTION) == Comparison::Greater
            && self.leads(side, own, plane.tangent, -turn.normal(back, plane.tangent))
    }

    /// Whether the support `side` leads outward at its point `own`, in the plane across the edge with the tangent
    /// `tangent`: at a given length `outward` is the way from the edge, so that a point farther along the support lies
    /// farther from the edge; beside an angle it points from the side of the edge onto the chord. Where the support
    /// turns to lead the other way it runs along the circle about the edge, or along the chord, and the equations are
    /// singular.
    ///
    /// # Cost
    /// O(1).
    fn leads(&self, side: SupportSide, own: &SupportPoint, tangent: Vec3, outward: Vec3) -> bool {
        let (Some(runs), Some(outward)) = (self.runs_from_edge(side, own, tangent), outward.normalized()) else {
            return false;
        };
        classify(runs.dot(outward), ANGULAR_RESOLUTION) == Comparison::Greater
    }

    /// The direction in which the support `side` runs from the edge at its point `own`, in the plane across the edge with
    /// the tangent `tangent`; empty where the support lies in that plane.
    ///
    /// # Cost
    /// O(1).
    fn runs_from_edge(&self, side: SupportSide, own: &SupportPoint, tangent: Vec3) -> Option<Vec3> {
        side.quarter_turn(own.normal * self.sigma(side.index()), tangent)
            .normalized()
    }

    /// The start of the solve at u from the solution `from` of a chord measured from its edge: each contact point carried
    /// along with the edge ([`Self::carried`]), with `predicted` the parameters the rates of `from` give.
    ///
    /// # Cost
    /// A point of the edge and the first derivatives of both supports.
    pub(super) fn carried_with_the_edge(&self, from: &SectionSolution, u: f64, predicted: [f64; 4]) -> [f64; 4] {
        let edge = self.course().eval(u);
        let [left, right] = [0, 1].map(|side| {
            let way = from.contacts[side] - from.ball;
            let rate = from.contact_rates[side] - from.ball_rate;
            let predicted = Vec2::new(predicted[2 * side], predicted[2 * side + 1]);
            self.carried(side, edge + way + rate * (u - from.u), predicted)
        });
        [left.x, left.y, right.x, right.y]
    }

    /// The parameters on the support `side` from which the solve of a contact point starts, `carried` the point its
    /// neighbour gives once it has moved along with the edge, its way from the point of the edge changed by the rate of
    /// that way over the step: from there onto the tangent plane of the support at `predicted`, the parameters its rates
    /// give.
    ///
    /// The point of the edge at the new place is known, so that only the way from it is predicted, and that is off by a
    /// small part of itself where the edge turns by a small angle. The parameters alone are off by a part of the whole
    /// path of the contact point, which along a bent edge exceeds a small length: from there Newton goes to the point at
    /// the same length behind the edge ([`Self::leads`]).
    ///
    /// `predicted` itself where the support has no normal there.
    ///
    /// # Cost
    /// The first derivatives of the support.
    fn carried(&self, side: usize, carried: Vec3, predicted: Vec2) -> Vec2 {
        // Beyond the end of its data a support has no point.
        let [x, y] = Self::held([predicted.x, predicted.y], self.bounds_on(side, predicted));
        let at = self.definition.support_at(side).surface().derivatives(x, y, 1);
        at.tangent_step_to(carried)
            .map_or(Vec2::new(x, y), |step| Vec2::new(x, y) + step)
    }

    /// The cross section at `at` of the chord `chord` without a neighbour (see the module): each contact point of a given
    /// length grown out of the edge ([`Self::given_contact_grown`]), the one beside an angle turned to from there
    /// ([`Self::contact_turned_to`]). `seeds` are the parameters on the left and the right support of a point near
    /// edge(at); while a recording runs, `grown` receives the contact points on the way.
    ///
    /// A contact point is so the one that is reached first along its support from the edge, and not the point at the
    /// same length on its far side, or behind the edge.
    ///
    /// # Errors
    /// Those of both ways and of the solve of the whole cross section.
    ///
    /// # Cost
    /// Those of both ways and one Newton solve of four unknowns.
    pub(super) fn edge_chord_grown_at(
        &self,
        at: f64,
        seeds: [Vec2; 2],
        chord: EdgeChord,
        grown: &mut Vec<Vec3>,
    ) -> Result<SectionSolution, SolveError> {
        let places = match chord {
            EdgeChord::Lengths([left, right]) => {
                let left = self.given_contact_grown((SupportSide::Left, left), at, seeds[0], grown)?;
                let right = self.given_contact_grown((SupportSide::Right, right), at, seeds[1], grown)?;
                [left.contact.place, right.contact.place]
            }
            EdgeChord::LengthAngle { side, length, angle } => {
                let given = self.given_contact_grown((side, length), at, seeds[side.index()], grown)?;
                let seed = seeds[side.other().index()];
                let other = self.contact_turned_to((side, length, angle), &given, seed, grown)?;
                match side {
                    SupportSide::Left => [given.contact.place, other.place],
                    SupportSide::Right => [other.place, given.contact.place],
                }
            }
        };
        let [left, right] = places;
        self.solve_edge_chord(at, [left.x, left.y, right.x, right.y], chord)
    }

    /// Whether the contact points of the solution `s` of a chord measured from its edge lie in their order about the
    /// edge, with the edge beyond the chord by more than the linear resolution: the left one, the right one and the
    /// point of the edge turn about the tangent in the sense of x × y = T, with x along the chord and y towards the
    /// edge.
    ///
    /// Where the edge opens the other way than at the start, or a support that bends round it crosses the other one
    /// before its length, the contact points have passed each other; where the edge does not open, the chord runs
    /// through it. Neither has a cross section.
    ///
    /// # Cost
    /// O(1).
    pub(super) fn edge_lies_beyond(&self, s: &SectionSolution) -> bool {
        let (Some(along), Some(tangent)) = ((s.contacts[1] - s.contacts[0]).normalized(), s.ball_rate.normalized())
        else {
            return false;
        };
        let middle = (s.contacts[0] + s.contacts[1]) * 0.5;
        match classify((s.ball - middle).dot(tangent.cross(along)), LINEAR_RESOLUTION) {
            Comparison::Greater => true,
            Comparison::Less | Comparison::Within => false,
        }
    }
}

impl Build<'_> {
    /// The point of the support `side` at which both `equations` of the point alone hold, solved from the parameters
    /// `start`, as a march follows it by the value `at` of what the equations depend on; with the support there. Its
    /// parameters lie on the sheet of the start.
    ///
    /// # Errors
    /// Those of Newton; [`SolveError::Singular`] at a pole of the support and where the equations do not tell its
    /// points apart.
    ///
    /// # Cost
    /// A Newton solve of two unknowns.
    fn contact_by(
        &self,
        side: SupportSide,
        at: f64,
        start: Vec2,
        equations: impl Fn(&SupportPoint) -> [OwnEquation; 2],
    ) -> Result<(Contact, SupportPoint), SolveError> {
        let orientation = Orientation::default();
        let k = side.index();
        let evaluated = |place: Vec2| {
            let own = self.support_point_in(k, place.x, place.y, &orientation)?;
            Some((own, equations(&own)))
        };
        let ([x, y], [near_x, near_y]) = self.newton(
            [start.x, start.y],
            self.bounds_on(k, start),
            |x: &[f64; 2]| {
                let (_, equations) = evaluated(Vec2::new(x[0], x[1]))?;
                Some((equations.map(|e| e.value), equations.map(|e| e.by_place)))
            },
            CORRECTOR_TARGET,
        )?;
        let place = self.support_unrolled(k, Vec2::new(x, y), Vec2::new(near_x, near_y));
        let (own, equations) = evaluated(place).ok_or(SolveError::Singular)?;
        let rate =
            solve_small(equations.map(|e| e.by_place), equations.map(|e| -e.by_march)).ok_or(SolveError::Singular)?;
        let contact = Contact {
            at,
            place,
            place_rate: Vec2::new(rate[0], rate[1]),
            point: own.point,
            rate: own.su * rate[0] + own.sv * rate[1],
        };
        Ok((contact, own))
    }

    /// The contact point on the support `side` at the length `length` from the edge at u, solved from the parameters
    /// `start` by the two equations of the module that read this support alone.
    ///
    /// # Errors
    /// Those of [`Self::contact_by`], also where the support does not reach the length and where it turns back towards
    /// the edge; [`SolveError::NotConverged`] where the solution is another one of its equations
    /// ([`Self::is_contact`]).
    ///
    /// # Cost
    /// That of [`Self::contact_by`].
    fn given_contact(
        &self,
        (side, length): (SupportSide, f64),
        u: f64,
        start: Vec2,
    ) -> Result<GivenContact, SolveError> {
        let plane = self.section_plane(u);
        let (contact, own) = self.contact_by(side, u, start, |own| {
            [
                OwnEquation::across_the_edge(own, &plane),
                OwnEquation::at_length(own, &plane, plane.point, length),
            ]
        })?;
        if !self.is_contact(side, &own, &plane, None) {
            return Err(SolveError::NotConverged);
        }
        Ok(GivenContact {
            edge: (plane.point, plane.rate),
            contact,
        })
    }

    /// The contact point of [`Self::given_contact`] at u without a neighbour, by continuation in its length
    /// ([`Self::grown_within`]): from a thousandth of it ([`FIRST_SCALE`]), at which the point lies on the tangent plane
    /// of the support at `seed`, its parameters at a point near edge(u). While a recording runs, `grown` receives the
    /// point at each length on the way.
    ///
    /// # Errors
    /// [`SolveError::Singular`] at a pole of the support at the seed and where the support lies in the plane across the
    /// edge there; that of the continuation or of the solve at the full length.
    ///
    /// # Cost
    /// Those of the continuation and of one solve, each of two unknowns.
    fn given_contact_grown(
        &self,
        (side, length): (SupportSide, f64),
        u: f64,
        seed: Vec2,
        grown: &mut Vec<Vec3>,
    ) -> Result<GivenContact, SolveError> {
        let plane = self.section_plane(u);
        let orientation = Orientation::default();
        let k = side.index();
        let beside = self
            .support_point_in(k, seed.x, seed.y, &orientation)
            .ok_or(SolveError::Singular)?;
        // The edge lies beside its support by up to its tolerance, more than the first lengths: they are measured from
        // the point of the support there, moved into the plane across the edge.
        let origin = beside.point - plane.tangent * (beside.point - plane.point).dot(plane.tangent);
        let at_scale = |x: &[f64; 2], scale: f64| {
            let own = self.support_point_in(k, x[0], x[1], &orientation)?;
            let equations = [
                OwnEquation::across_the_edge(&own, &plane),
                OwnEquation::at_length(&own, &plane, origin, length * scale),
            ];
            Some((own.point, equations))
        };
        let runs = self
            .runs_from_edge(side, &beside, plane.tangent)
            .ok_or(SolveError::Singular)?;
        let surface = self.definition.support_at(k).surface();
        let step = surface
            .derivatives(seed.x, seed.y, 1)
            .resolved_parameters_of(runs)
            .ok_or(SolveError::Singular)?
            * (length * FIRST_SCALE);
        let start = seed + step;
        let [x, y] = self.grown_within(
            [start.x, start.y],
            self.bounds_on(k, start),
            FIRST_SCALE,
            |x, scale| at_scale(x, scale).map(|(_, e)| (e.map(|e| e.value), e.map(|e| e.by_place))),
            |x, scale| {
                if Trace::records_steps()
                    && let Some((point, _)) = at_scale(x, scale)
                {
                    grown.push(point);
                }
            },
        )?;
        self.given_contact((side, length), u, Vec2::new(x, y))
    }

    /// The contact point beside the angle `angle` in the contact point `given`, which lies on the support `side` at the
    /// length `length` from the edge: turned to from the edge, where the chord at the angle 0 meets the other support,
    /// whose parameters at a point near the edge are `seed`. The chord turns about `given` in steps ([`marched`]), each
    /// solved from the one before. While a recording runs, `grown` receives the point at each angle on the way.
    ///
    /// While the point runs over its support without a stop, no point it has passed lies on the line of the chord again:
    /// it is the first one from the edge at each angle.
    ///
    /// # Errors
    /// Those of [`Self::contact_by`] at the edge; that of the march, which ends where the chord touches the support,
    /// where the point runs off to infinity and where the support ends.
    ///
    /// # Cost
    /// A solve of two unknowns per step of the march, about ten for a quarter turn.
    fn contact_turned_to(
        &self,
        (given_side, length, angle): (SupportSide, f64, f64),
        given: &GivenContact,
        seed: Vec2,
        grown: &mut Vec<Vec3>,
    ) -> Result<Contact, SolveError> {
        let plane = self.section_plane(given.contact.at);
        let side = given_side.other();
        let from = given.contact.point;
        let back = plane.point - from;
        let at_angle = |angle: f64, start: Vec2| {
            let turn = ChordTurn::new(given_side, length, angle);
            let normal = turn.normal(back, plane.tangent);
            let direction = turn.direction(back, plane.tangent);
            let (contact, own) = self.contact_by(side, angle, start, |own| {
                [
                    OwnEquation::across_the_edge(own, &plane).at_one_place(),
                    OwnEquation::on_the_chord(own, from, normal, direction),
                ]
            })?;
            if self.is_contact(side, &own, &plane, Some((from, turn))) {
                Ok(contact)
            } else {
                Err(SolveError::NotConverged)
            }
        };
        let step = |at: &Contact, angle: f64| {
            let turned = angle - at.at;
            let start = self.carried(
                side.index(),
                at.point + at.rate * turned,
                at.place + at.place_rate * turned,
            );
            let next = at_angle(angle, start).map_err(Refused::Failed)?;
            refusal(at.way_to(&next)).map_or(Ok(next), Err)
        };
        let mut keep = |contact: &Contact| {
            if Trace::records_steps() {
                grown.push(contact.point);
            }
        };
        let at_edge = at_angle(0.0, seed)?;
        keep(&at_edge);
        marched(at_edge, angle, |c| c.at, step, |at, next| aim_of(at.way_to(next)), keep)
            .map_err(|stopped| stopped.error)
    }

    /// The contact point of [`Self::given_contact`] at u, marched from the known one `from` ([`marched`]): each step
    /// starts its solve from the contact point before, carried along with the edge ([`Self::carried`]).
    ///
    /// # Errors
    /// That of the march.
    ///
    /// # Cost
    /// A solve of two unknowns per step of the march, one where the contact point hardly turns on the way.
    fn given_contact_from(
        &self,
        given: (SupportSide, f64),
        from: &GivenContact,
        u: f64,
    ) -> Result<GivenContact, SolveError> {
        let step = |from: &GivenContact, u: f64| {
            let (at, (edge, edge_rate)) = (&from.contact, from.edge);
            let du = u - at.at;
            let way = at.point - edge + (at.rate - edge_rate) * du;
            let start = self.carried(
                given.0.index(),
                self.course().eval(u) + way,
                at.place + at.place_rate * du,
            );
            let next = self.given_contact(given, u, start).map_err(Refused::Failed)?;
            refusal(at.way_to(&next.contact)).map_or(Ok(next), Err)
        };
        let aim = |at: &GivenContact, next: &GivenContact| aim_of(at.contact.way_to(&next.contact));
        marched(*from, u, |at| at.contact.at, step, aim, |_| ()).map_err(|stopped| stopped.error)
    }

    /// The place u of the edge whose plane across it holds `p`, by Newton from `near`: the root of (p − E) · T.
    ///
    /// # Errors
    /// [`SolveError::Unheld`] where the edge is not defined at `near`; those of Newton, also where the edge ends before
    /// the place.
    ///
    /// # Cost
    /// The derivatives of the edge up to the second order per step.
    fn place_across(&self, p: Vec3, near: f64) -> Result<f64, SolveError> {
        let system = |u: &[f64; 1]| {
            if self.course().domain(u[0], u[0]).range.is_none() {
                return ([0.0], [[0.0]], false);
            }
            let plane = self.section_plane(u[0]);
            let way = p - plane.point;
            let slope = way.dot(plane.tangent_rate) - plane.rate.dot(plane.tangent);
            ([way.dot(plane.tangent)], [[slope]], true)
        };
        let budget = (NEWTON_MAX_STEPS, GN_MAX_SHRINKS);
        let bounds = ([f64::NEG_INFINITY], [f64::INFINITY]);
        Ok(Newton::solve_held(system, [near], bounds, CORRECTOR_TARGET, budget)?[0])
    }
}

/// What the plane across the edge at one place tells about the chord of a chamfer measured from the edge
/// ([`GeometricAlgorithmsBlendSurface::chord_verdict`](crate::GeometricAlgorithmsBlendSurface::chord_verdict)).
#[derive(Clone, Debug)]
pub enum ChordVerdict {
    /// The chord cuts the edge off, between the contact points at these parameters of the supports, left and right.
    CutsOff([Vec2; 2]),
    /// Both contact points exist, at these parameters, and the chord between them runs through the edge or over it.
    PassesOver([Vec2; 2]),
    /// This support has no contact point, however far the solve of a cross section came: a proof. With the curve on
    /// which its measure puts the point, for the faces that go on from the support.
    Misses(SupportSide, Box<ContactLocus>),
    /// No contact points were found, which proves nothing.
    Undecided,
}

/// The curve across the edge on which one contact point of a chamfer lies by the measure of its own side, whatever face
/// it stands on: the circle of its length around the place of the edge, or the chord at its angle from the other
/// contact point.
///
/// Invariant: outside `range` the curve has left the reach of the body it was asked for. Established by
/// [`GeometricAlgorithmsBlendSurface::chord_verdict`](crate::GeometricAlgorithmsBlendSurface::chord_verdict).
#[derive(Clone, Debug)]
pub struct ContactLocus {
    /// The circle, or the line from the other contact point along the chord by its arc length.
    pub curve: Curve,
    /// The parameters of the curve within the reach.
    pub range: (f64, f64),
}

impl Build<'_> {
    /// What the plane across the edge at u tells about the chord `chord`; `seeds` are the parameters on the left and the
    /// right support of a point near edge(u), and no point of the body lies farther than `reach` from it.
    ///
    /// # Cost
    /// The first cross section there; where it is not found, up to two proofs ([`Self::without_contact`]).
    pub(super) fn chord_verdict(&self, u: f64, seeds: [Vec2; 2], chord: EdgeChord, reach: f64) -> ChordVerdict {
        if let Ok(found) = self.edge_chord_grown_at(u, seeds, chord, &mut Vec::new()) {
            let [a, b, c, d] = found.x;
            let places = [Vec2::new(a, b), Vec2::new(c, d)];
            let given = [0, 1].map(|side| self.definition.given_place(side, places[side]));
            return if self.edge_lies_beyond(&found) {
                ChordVerdict::CutsOff(given)
            } else {
                ChordVerdict::PassesOver(given)
            };
        }
        [SupportSide::Left, SupportSide::Right]
            .into_iter()
            .find_map(|side| Some((side, self.without_contact(side, u, seeds, chord, reach)?)))
            .map_or(ChordVerdict::Undecided, |(side, locus)| {
                ChordVerdict::Misses(side, Box::new(locus))
            })
    }

    /// The proof that the support `side` has no contact point of `chord` in the plane across the edge at u (see the
    /// module): the curve in which that plane cuts the support, followed from the edge to the side the support runs to,
    /// comes back to the edge, or lies farther from it than `reach`, before its miss is zero within the linear
    /// resolution. `seeds` as for [`Self::chord_verdict`].
    ///
    /// # Returns
    /// The curve on which the contact point would lie. Empty where nothing is proven: a point of the curve has no miss,
    /// the support ends before the reach, the search for the curve leaves a region undecided or fails, or beside an
    /// angle the contact point the chord starts at is not found.
    ///
    /// # Cost
    /// The intersection of the support with a plane through a known point of both, O(1) in closed form and otherwise a
    /// trace as far as the reach; the walk along that branch ([`first_place`]).
    fn without_contact(
        &self,
        side: SupportSide,
        u: f64,
        seeds: [Vec2; 2],
        chord: EdgeChord,
        reach: f64,
    ) -> Option<ContactLocus> {
        let k = side.index();
        let BlendSupport::Surface(surface, _) = self.definition.support_at(k) else {
            return None;
        };
        let plane = self.section_plane(u);
        let near = self.support_point_in(k, seeds[k].x, seeds[k].y, &Orientation::default())?;
        let runs = self.runs_from_edge(side, &near, plane.tangent)?;
        let (beside, _) = self
            .contact_by(side, u, seeds[k], |own| {
                [
                    OwnEquation::across_the_edge(own, &plane),
                    OwnEquation::beside_the_edge(own, &plane, runs),
                ]
            })
            .ok()?;
        let frame = Frame::new(plane.point, plane.tangent, runs)?;
        let (given, turn) = measure_on(chord, side);
        // At a given length the miss reads of the contact point only its length and its side of the edge.
        let (contact, locus) = match &turn {
            None => {
                let around = Curve::Circle(Circle::new(frame, given.1));
                (runs * given.1, (around, (0.0, TAU)))
            }
            Some(turn) => {
                let from = self.given_contact_grown(given, u, seeds[given.0.index()], &mut Vec::new());
                let from = from.ok()?.contact.point;
                let along = turn.direction(plane.point - from, plane.tangent).normalized()?;
                // The chord starts at the length from the edge.
                let reach = reach + given.1;
                (from - plane.point, (Curve::Line(Line::new(from, along)), (0.0, reach)))
            }
        };
        let across = Surface::Plane(Plane::new(frame));
        let region = SearchRegion {
            uv_a: surface.grown_range(Box2::from_points([beside.place]), reach),
            uv_b: Box2::from_points([Vec2::ZERO]).expanded(reach),
            space: Box3::from_points([plane.point]).expanded(reach),
        };
        let hints = Hints {
            through: vec![beside.point],
            ..Hints::default()
        };
        let cut = surface
            .intersect_through(&across, &region, &hints, LINEAR_RESOLUTION)
            .ok()?;
        if !cut.uncertain.is_empty() || !cut.regions.is_empty() {
            return None;
        }
        let at_edge = cut.points.iter().position(|p| p.hint == Some(0))?;
        // The branch that leaves the edge as the support does, from there to its other end.
        let (branch, range, end) = cut.branches.iter().find_map(|branch| {
            let BranchEnds::Open(first, last) = branch.ends else {
                return None;
            };
            let ways = [
                (first, (branch.t0, branch.t1), last),
                (last, (branch.t1, branch.t0), first),
            ];
            ways.into_iter().find_map(|(start, range, end)| {
                let leaves = branch.curve.derivative(range.0).dot(runs) * (range.1 - range.0);
                (start == at_edge && classify(leaves, LINEAR_RESOLUTION) == Comparison::Greater)
                    .then_some((branch, range, end))
            })
        })?;
        let at = |t: f64, _: &mut ()| {
            let on = branch.curve.derivatives(t, 1);
            let here = Measured {
                plane,
                way: on.at(0) - plane.point,
                velocity: on.at(1),
                contact,
                contact_rate: Vec3::ZERO,
                turn,
                edge_point: plane.point,
            };
            Ok(here.passed(t, (), 0.0))
        };
        if first_place(&at, range, (), LINEAR_RESOLUTION).ok()?.is_some() {
            return None;
        }
        let around = end == at_edge;
        let out_of_reach = compare_with_tolerance(cut.points[end].position.dist(plane.point), reach, LINEAR_RESOLUTION)
            != Comparison::Less;
        (around || out_of_reach).then_some(ContactLocus {
            curve: locus.0,
            range: locus.1,
        })
    }
}

/// The place at which a curve on a support first meets the contact curve of a chamfer measured from its edge
/// ([`GeometricAlgorithmsBlended::first_on_contact`](crate::GeometricAlgorithmsBlended::first_on_contact)).
///
/// Invariant: the point of the curve at `t` lies in the plane across the edge at `u`, as far from `edge_point` as the
/// contact point there within the tolerance of the walk. Established by the walk.
///
/// # Cost
/// 40 bytes, `Copy`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ContactCrossing {
    /// The parameter of the curve.
    pub t: f64,
    /// The parameter of the edge at the cross section whose contact point lies there.
    pub u: f64,
    /// The point of the edge at `u`.
    pub edge_point: Vec3,
}

/// Where a walk on a support stands along the edge ([`ContactGauge`]).
#[derive(Clone, Copy)]
struct GaugePlace {
    /// The place of the edge whose plane across it holds the point of the walk.
    u: f64,
    /// The contact point of the given length from which the next one is marched; empty where the symmetry of a folded
    /// blend carries it.
    known: Option<GivenContact>,
}

/// What measures how far a point of a support lies beyond its contact curve with a chamfer measured from its edge, by
/// the miss of the module.
///
/// # Cost
/// A borrow of the blend and the transform into the space of its definition.
struct ContactGauge<'a> {
    blend: &'a Blended,
    /// The side and the length of the contact point the miss is read from: that of the support itself, or beside an
    /// angle the one the chord starts at.
    given: (SupportSide, f64),
    /// The chord from there; empty where the length of the support itself is given.
    turn: Option<ChordTurn>,
    /// What solves the contact points of a blend that does not fold, with its surface and the motion into the space of
    /// its definition.
    solver: Option<(Build<'a>, &'a BlendSurface, Transform)>,
}

impl<'a> ContactGauge<'a> {
    /// The gauge of the support `side` of `blend`.
    ///
    /// # Preconditions
    /// The section of `blend` is measured from its edge.
    ///
    /// # Cost
    /// That of [`Build::of_surface`].
    fn of(blend: &'a Blended, side: SupportSide) -> ContactGauge<'a> {
        let chord = blend
            .edge_chord()
            .expect("the contact curve is sought of a chamfer measured from its edge");
        let (given, turn) = measure_on(chord, side);
        let solver = blend
            .procedural()
            .map(|surface| (Build::of_surface(surface), surface, surface.placement().inverse()));
        ContactGauge {
            blend,
            given,
            turn,
            solver,
        }
    }

    /// The place of a walk that starts near the place `near` of the edge: the contact point of the given length there,
    /// or at the end of the data of the blend before it.
    ///
    /// # Errors
    /// Those of [`Build::given_contact`].
    ///
    /// # Cost
    /// An evaluation of the fit and a solve on one support; none folded.
    fn start(&self, near: f64) -> Result<GaugePlace, SolveError> {
        let known = match &self.solver {
            None => None,
            Some((build, surface, _)) => {
                let (lo, hi) = surface.data_range();
                let at = if surface.is_closed() {
                    near
                } else {
                    clamp_exact(
                        near,
                        lo,
                        hi,
                        "the place a walk starts near, held to the data, whose ends are the bounds",
                    )
                };
                let fitted = surface.fitted_point(at);
                let place = match self.given.0 {
                    SupportSide::Left => fitted.left,
                    SupportSide::Right => fitted.right,
                };
                Some(build.given_contact(self.given, at, place)?)
            }
        };
        Ok(GaugePlace { u: near, known })
    }

    /// The point `point` of the support, which a curve passes with `velocity`, against the contact curve in the cross
    /// section near `place`, which moves there.
    ///
    /// # Errors
    /// Those of the search for the place along the edge ([`Build::place_across`]) and of the march of the contact point
    /// ([`Build::given_contact_from`]).
    ///
    /// # Cost
    /// O(1) folded; otherwise both of these.
    fn measured(&self, (point, velocity): (Vec3, Vec3), place: &mut GaugePlace) -> Result<Measured, SolveError> {
        let (u, plane, contact, position) = match (&self.solver, self.blend.symmetry) {
            (Some((build, surface, inwards)), _) => {
                let known = place
                    .known
                    .as_ref()
                    .expect("a walk starts at a contact point where a solver finds them");
                let u = build.place_across(inwards.apply_point(point), place.u)?;
                let next = build.given_contact_from(self.given, known, u)?;
                place.known = Some(next);
                let plane = build.section_plane(u);
                (
                    u,
                    plane,
                    (next.contact.point, next.contact.rate),
                    surface.placement().apply_point(plane.point),
                )
            }
            (None, Some(symmetry)) => {
                let shifted = self.blend.t_ref + symmetry.shift(self.blend.reference_centre(), point);
                let u = match symmetry {
                    Symmetry::Translation(_) => shifted,
                    Symmetry::Rotation(_) => unroll(shifted, place.u, TAU),
                };
                let on_edge = self.blend.folded_centre_at(u);
                let contact = self.blend.folded_contact_at(self.given.0, u);
                let rate = symmetry.velocity_at(on_edge);
                let tangent = rate.normalized().ok_or(SolveError::Singular)?;
                let plane = SectionPlane {
                    point: on_edge,
                    rate,
                    tangent,
                    tangent_rate: symmetry.velocity_at(on_edge + tangent) - rate,
                };
                (u, plane, (contact, symmetry.velocity_at(contact)), on_edge)
            }
            (None, None) => unreachable!("a blend folds by a symmetry or has a surface of its own to solve"),
        };
        place.u = u;
        let (point, velocity) = match &self.solver {
            Some((_, _, inwards)) => (inwards.apply_point(point), inwards.apply_vector(velocity)),
            None => (point, velocity),
        };
        Ok(Measured {
            plane,
            way: point - plane.point,
            velocity,
            contact: contact.0 - plane.point,
            contact_rate: contact.1,
            turn: self.turn,
            edge_point: position,
        })
    }
}

/// A point of a support in the plane across the edge that holds it, against the contact curve there
/// ([`ContactGauge::measured`]).
struct Measured {
    plane: SectionPlane,
    /// From the point of the edge to the point.
    way: Vec3,
    /// The velocity of the point along the curve that passes it.
    velocity: Vec3,
    /// From the point of the edge to the contact point of the given length.
    contact: Vec3,
    /// The derivative of that contact point by u.
    contact_rate: Vec3,
    /// The chord that starts there; empty where it is the contact point of the support itself.
    turn: Option<ChordTurn>,
    /// The point of the edge, in the world.
    edge_point: Vec3,
}

impl Measured {
    /// Whether the point lies on the side of the edge on which the support runs, as a factor: 1 there, −1 on the other
    /// side. Within the linear resolution, at the edge itself or straight above it, 1.
    fn side(&self) -> f64 {
        let along = self.contact * (1.0 / self.contact.length());
        match classify(self.way.dot(along), LINEAR_RESOLUTION) {
            Comparison::Less => -1.0,
            Comparison::Within | Comparison::Greater => 1.0,
        }
    }

    /// The miss of the point (see the module).
    fn miss(&self) -> f64 {
        match &self.turn {
            None => self.side() * self.way.length() - self.contact.length(),
            Some(turn) => (self.contact - self.way).dot(turn.normal(-self.contact, self.plane.tangent)),
        }
    }

    /// Whether a point without a miss is a contact point: beside an angle it lies ahead on the chord by more than the
    /// linear resolution. Where the supports turn by less than the angle, the line of the chord meets the support
    /// behind the contact point it starts at.
    fn is_ahead(&self) -> bool {
        self.turn.is_none_or(|turn| {
            let direction = turn.direction(-self.contact, self.plane.tangent);
            classify((self.way - self.contact).dot(direction), LINEAR_RESOLUTION) == Comparison::Greater
        })
    }

    /// The point as the place of a walk at the parameter `t` of its curve, with `foot` where the walk stands along the
    /// edge.
    ///
    /// The place along the edge moves at u′ = v · T / (E′ · T − (X − E) · T′) while the point X moves at v. At a given
    /// length the miss changes by the part of v along the way from the edge alone, since that length stays. Beside an
    /// angle the line of the chord moves with u as well: −(X − Q) · W changes by −v · W + (Q′ · W − (X − Q) · W′) · u′.
    ///
    /// # Errors
    /// [`SolveError::Singular`] where the planes across the edge meet in front of the point, so that it has no place of
    /// its own along the edge.
    fn walked(&self, t: f64, foot: GaugePlace) -> Result<Walked<GaugePlace>, SolveError> {
        let tangent = self.plane.tangent;
        let advance = self.plane.rate.dot(tangent) - self.way.dot(self.plane.tangent_rate);
        let ahead = compare_exact(
            advance,
            0.0,
            "how far the plane across the edge moves at the point as computed, which divides: at zero or below the \
             planes have met before it",
        ) == Ordering::Greater;
        if !ahead {
            return Err(SolveError::Singular);
        }
        Ok(self.passed(t, foot, self.velocity.dot(tangent) / advance))
    }

    /// [`Self::walked`] with the speed `along_edge` at which the place along the edge moves: zero for a curve in one
    /// plane across the edge.
    fn passed<F>(&self, t: f64, foot: F, along_edge: f64) -> Walked<F> {
        let SectionPlane {
            rate,
            tangent,
            tangent_rate,
            ..
        } = self.plane;
        let (rate, speed) = match &self.turn {
            None => (self.velocity.dot(self.outward()), self.velocity.length()),
            Some(turn) => {
                let back = -self.contact;
                let normal = turn.normal(back, tangent);
                let normal_rate = turn.normal(rate - self.contact_rate, tangent) + turn.by_tangent(back, tangent_rate);
                let by_edge = [
                    self.contact_rate.dot(normal) * along_edge,
                    (self.contact - self.way).dot(normal_rate) * along_edge,
                ];
                (
                    by_edge[0] + by_edge[1] - self.velocity.dot(normal),
                    self.velocity.length() + by_edge[0].abs() + by_edge[1].abs(),
                )
            }
        };
        Walked {
            t,
            miss: self.miss(),
            rate,
            speed,
            position: self.edge_point,
            foot,
        }
    }

    /// The direction in which the distance of the point from the edge grows, signed by its side. At the edge the way has
    /// none: the point leaves it by the part of its velocity across the edge.
    fn outward(&self) -> Vec3 {
        match classify(self.way.length(), LINEAR_RESOLUTION) {
            Comparison::Greater => self.way * (self.side() / self.way.length()),
            Comparison::Less | Comparison::Within => {
                let across = self
                    .velocity
                    .perpendicular_to(self.plane.tangent)
                    .normalized()
                    .unwrap_or(Vec3::ZERO);
                match classify(across.dot(self.contact), LINEAR_RESOLUTION) {
                    Comparison::Less => -across,
                    Comparison::Within | Comparison::Greater => across,
                }
            }
        }
    }
}

/// The body of [`GeometricAlgorithmsBlended::beyond_contact`](crate::GeometricAlgorithmsBlended::beyond_contact), which
/// documents it.
pub(super) fn beyond_contact(blend: &Blended, side: SupportSide, p: Vec3, near: f64) -> Result<f64, SolveError> {
    let gauge = ContactGauge::of(blend, side);
    let mut place = gauge.start(near)?;
    Ok(gauge.measured((p, Vec3::ZERO), &mut place)?.miss())
}

/// The body of [`GeometricAlgorithmsBlended::first_on_contact`](crate::GeometricAlgorithmsBlended::first_on_contact),
/// which documents it.
pub(super) fn first_on_contact(
    blend: &Blended,
    side: SupportSide,
    curve: &Curve,
    range: (f64, f64),
    near: f64,
    tol: f64,
) -> Result<Option<ContactCrossing>, SolveError> {
    let gauge = ContactGauge::of(blend, side);
    let measured = |t: f64, place: &mut GaugePlace| {
        let on = curve.derivatives(t, 1);
        gauge.measured((on.at(0), on.at(1)), place)
    };
    let at = |t: f64, place: &mut GaugePlace| {
        let here = measured(t, place)?;
        here.walked(t, *place)
    };
    let Some(mut found) = first_place(&at, range, gauge.start(near)?, tol)? else {
        return Ok(None);
    };
    if !measured(found.t, &mut found.foot)?.is_ahead() {
        return Err(SolveError::Unheld);
    }
    Ok(Some(ContactCrossing {
        t: found.t,
        u: found.foot.u,
        edge_point: found.position,
    }))
}

#[cfg(test)]
#[path = "edge_chord_tests.rs"]
mod tests;
