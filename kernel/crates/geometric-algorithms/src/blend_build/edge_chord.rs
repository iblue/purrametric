//! The cross section of a chamfer that is measured from its edge ([`EdgeChord`]): its own system of four equations, its
//! solve from a neighbouring cross section, and the first cross section by continuation in the size.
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
    BlendSurface, Blended, Curve, CurveEval, EdgeChord, SectionSolution, SupportSide, SurfaceEval, Symmetry, unroll,
};
use pm_numerics::{
    ANGULAR_RESOLUTION, CORRECTOR_TARGET, Comparison, GN_MAX_SHRINKS, LINEAR_RESOLUTION, NEWTON_MAX_STEPS, Newton,
    SolveError, Transform, Vec2, Vec3, atan2, clamp_exact, classify, compare_exact, cos, sin, solve_small,
};
use pm_trace::{Counter, Trace};

use super::Build;
use super::support::{Orientation, SupportPoint};
use super::system::{FIRST_SCALE, MovingPoint, Refused, SectionPlane, aim_of, marched, refusal, way_of};
use crate::meeting::{Walked, first_place};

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
    /// Sets the equation `row` to `equation` on the contact point on `side`.
    fn set(&mut self, row: usize, side: SupportSide, equation: OwnEquation) {
        let column = 2 * side.index();
        self.value[row] = equation.value;
        self.jacobian[row][column..column + 2].copy_from_slice(&equation.by_place);
        self.partial[row] = equation.by_u;
    }
}

/// An equation on a contact point that reads its own support alone, at one point of it.
#[derive(Clone, Copy)]
struct OwnEquation {
    value: f64,
    /// The derivatives by the parameters of the support.
    by_place: [f64; 2],
    /// The derivative by u at a fixed point of the support.
    by_u: f64,
}

impl OwnEquation {
    /// (P − E) · T = 0: `own` lies in the plane across the edge.
    fn across_the_edge(own: &SupportPoint, plane: &SectionPlane) -> OwnEquation {
        let from_edge = own.point - plane.point;
        OwnEquation {
            value: from_edge.dot(plane.tangent),
            by_place: [own.su, own.sv].map(|by| by.dot(plane.tangent)),
            by_u: from_edge.dot(plane.tangent_rate) - plane.rate.dot(plane.tangent),
        }
    }

    /// (|P − O|² − ℓ²) / 2ℓ = 0: `own` lies at the length ℓ, `length`, from the point O, `origin`, which moves with the
    /// point of the edge.
    fn at_length(own: &SupportPoint, plane: &SectionPlane, origin: Vec3, length: f64) -> OwnEquation {
        let way = (own.point - origin) * (1.0 / length);
        OwnEquation {
            value: (way.dot(way) - 1.0) * length / 2.0,
            by_place: [own.su, own.sv].map(|by| way.dot(by)),
            by_u: -way.dot(plane.rate),
        }
    }
}

/// The turn of a chord about the tangent: the side of the contact point it starts at and the sine and the cosine of its
/// angle, over the length it starts at. The linear maps from the way back to the edge to the normal W of the chord (see
/// the module) and to its direction.
#[derive(Clone, Copy)]
struct ChordTurn {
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
    fn normal(&self, v: Vec3, tangent: Vec3) -> Vec3 {
        v * self.sin - self.given.quarter_turn(v, tangent) * self.cos
    }

    /// The change of the normal where the tangent alone changes, by `tangent_rate`.
    fn by_tangent(&self, v: Vec3, tangent_rate: Vec3) -> Vec3 {
        self.given.quarter_turn(v, tangent_rate) * -self.cos
    }

    /// The direction of the chord from the contact point it starts at to the other one, `v` and `tangent` as for
    /// [`Self::normal`].
    fn direction(&self, v: Vec3, tangent: Vec3) -> Vec3 {
        v * self.cos + self.given.quarter_turn(v, tangent) * self.sin
    }
}

/// The contact point of a given length at one place of the edge, which its own support alone determines (see the
/// module).
///
/// Invariant: `point` is the point of the support at `place`; it lies in the plane across the edge at `u`, at its length
/// from the point of the edge there, where the support leads away from the edge. `place_rate` and `rate` are the
/// derivatives of both by u. Established by [`Build::given_contact`].
#[derive(Clone, Copy)]
struct GivenContact {
    u: f64,
    /// The point of the edge and its derivative by u.
    edge: MovingPoint,
    place: Vec2,
    place_rate: Vec2,
    point: Vec3,
    rate: Vec3,
}

impl GivenContact {
    /// The way of the point over the step to `next`, as a march reads it ([`way_of`]).
    fn way_to(&self, next: &GivenContact) -> [[f64; 3]; 1] {
        [way_of(
            (self.point, self.rate),
            (next.point, next.rate),
            next.u - self.u,
        )]
    }
}

impl Build<'_> {
    /// The system of the chord `chord` in `plane` at the unknowns x (see the module), with the lengths measured from
    /// `origins`, per side: the point of the edge for a cross section, a point of the support beside it for the first
    /// steps of the continuation, whose lengths come down to the distance between the edge and its supports. Empty at a
    /// pole of a support.
    ///
    /// The partial derivative by u is that of origins that move with the point of the edge.
    ///
    /// # Cost
    /// The derivatives of both supports.
    fn edge_chord_in(
        &self,
        plane: &SectionPlane,
        x: &[f64; 4],
        chord: EdgeChord,
        origins: [Vec3; 2],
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
                at.set(row, side, OwnEquation::at_length(own, plane, origins[k], length));
            } else if let EdgeChord::LengthAngle {
                side: given,
                length,
                angle,
            } = chord
            {
                let other = &points[1 - k];
                let turn = ChordTurn::new(given, length, angle);
                let (between, to_edge) = (own.point - other.point, origins[1 - k] - other.point);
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
    /// [`SolveError::NotConverged`] where the solution is the other one of its equations ([`Self::leads_from_edge`]).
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
            |x| self.edge_chord_in(&plane, x, chord, [plane.point; 2], &orientation),
            |at| (at.value, at.jacobian),
            |at| Self::conditioned_target(&at.jacobian, &at.points[0], &at.points[1]),
        )?;
        for side in [SupportSide::Left, SupportSide::Right] {
            let [own, other] = [side, side.other()].map(|side| &at.points[side.index()]);
            // Beside an angle from the side of the edge onto the chord.
            let outward = match chord {
                EdgeChord::LengthAngle {
                    side: given,
                    length,
                    angle,
                } if given != side => {
                    -ChordTurn::new(given, length, angle).normal(plane.point - other.point, plane.tangent)
                }
                EdgeChord::Lengths(_) | EdgeChord::LengthAngle { .. } => own.point - plane.point,
            };
            if !self.leads(side, own, plane.tangent, outward) {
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

    /// Whether the support `side` leads outward at its contact point `own`, in the plane across the edge with the tangent
    /// `tangent`: at a given length `outward` is the way from the edge, so that a point farther along the support lies
    /// farther from the edge; beside an angle it points from the side of the edge onto the chord.
    ///
    /// The equation of a contact point has a second solution, at which the support leads the other way: at a length the
    /// point behind the edge, where the support does not run, or the one after the support has turned back towards the
    /// edge; beside an angle the point where the support crosses the line of the chord once more. Between the two the
    /// support runs along the circle about the edge, or along the chord, and the equations are singular.
    ///
    /// # Cost
    /// O(1).
    fn leads(&self, side: SupportSide, own: &SupportPoint, tangent: Vec3, outward: Vec3) -> bool {
        // The direction in which the support runs from the edge, in the plane across it.
        let runs = side.quarter_turn(own.normal * self.sigma(side.index()), tangent);
        let (Some(runs), Some(outward)) = (runs.normalized(), outward.normalized()) else {
            return false;
        };
        classify(runs.dot(outward), ANGULAR_RESOLUTION) == Comparison::Greater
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

    /// The cross section at `at` of the chord `chord` by continuation in its size: from a chord a thousandth of the
    /// size ([`FIRST_SCALE`]), whose contact points lie on the tangent planes of the supports beside the edge, to the
    /// full one ([`Self::grown`]). `seeds` are the parameters on the left and the right support of a point near
    /// edge(at); while a recording runs, `grown` receives the middle of the chord at each size on the way.
    ///
    /// A contact point is so the one that is reached first along its support from the edge, and not the point at the
    /// same length on its far side, or behind the edge.
    ///
    /// # Errors
    /// [`SolveError::Singular`] at a pole of a support at its seed; [`SolveError::NotConverged`] where the chord at the
    /// given angle misses the tangent plane of the other support at the edge; the error of the continuation or of the
    /// solve at the full size.
    ///
    /// # Cost
    /// That of the continuation and one Newton solve.
    pub(super) fn edge_chord_grown_at(
        &self,
        at: f64,
        seeds: [Vec2; 2],
        chord: EdgeChord,
        grown: &mut Vec<Vec3>,
    ) -> Result<SectionSolution, SolveError> {
        let plane = self.section_plane(at);
        let orientation = Orientation::default();
        let mut supports = [None; 2];
        for (k, seed) in seeds.into_iter().enumerate() {
            supports[k] = self.support_point_in(k, seed.x, seed.y, &orientation);
        }
        let [Some(a), Some(b)] = supports else {
            return Err(SolveError::Singular);
        };
        let points = [a, b];
        // Towards the side of the centre, across the edge.
        let normals = [0, 1].map(|k| (points[k].normal * self.sigma(k)).perpendicular_to(plane.tangent));
        let turn = normals[0].cross(normals[1]);
        let opening = atan2(turn.length(), normals[0].dot(normals[1]));
        let lengths = chord.lengths_at(opening).ok_or(SolveError::NotConverged)?;
        // The edge lies beside its supports by up to its tolerance, more than the first lengths: they are measured from
        // the point of each support there, moved into the plane across the edge.
        let origins = points.map(|p| p.point - plane.tangent * (p.point - plane.point).dot(plane.tangent));
        let mut x = [seeds[0].x, seeds[0].y, seeds[1].x, seeds[1].y];
        for side in [SupportSide::Left, SupportSide::Right] {
            let k = side.index();
            let runs = side
                .quarter_turn(normals[k], plane.tangent)
                .normalized()
                .ok_or(SolveError::Singular)?;
            let surface = self.definition.support_at(k).surface();
            let step = surface
                .derivatives(seeds[k].x, seeds[k].y, 1)
                .resolved_parameters_of(runs)
                .ok_or(SolveError::Singular)?
                * (lengths[k] * FIRST_SCALE);
            x[2 * k] += step.x;
            x[2 * k + 1] += step.y;
        }
        let at_scale = |x: &[f64; 4], scale: f64| {
            self.edge_chord_in(&plane, x, chord.similar(scale, false), origins, &orientation)
        };
        let x = self.grown(
            x,
            FIRST_SCALE,
            |x, scale| at_scale(x, scale).map(|e| (e.value, e.jacobian)),
            |x, scale| {
                if Trace::records_steps()
                    && let Some(e) = at_scale(x, scale)
                {
                    grown.push((e.points[0].point + e.points[1].point) * 0.5);
                }
            },
        )?;
        self.solve_edge_chord(at, x, chord)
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
    /// The contact point on the support `side` at the length `length` from the edge at u, solved from the parameters
    /// `start` by the two equations of the module that read this support alone; its parameters on the sheet of the
    /// start.
    ///
    /// # Errors
    /// Those of Newton, also where the support does not reach the length; [`SolveError::Singular`] at a pole of the
    /// support and where it turns back towards the edge; [`SolveError::NotConverged`] where the solution is the other
    /// one of its equations ([`Self::leads`]).
    ///
    /// # Cost
    /// A Newton solve of two unknowns.
    fn given_contact(
        &self,
        (side, length): (SupportSide, f64),
        u: f64,
        start: Vec2,
    ) -> Result<GivenContact, SolveError> {
        let plane = self.section_plane(u);
        let orientation = Orientation::default();
        let k = side.index();
        let at = |place: Vec2| {
            let own = self.support_point_in(k, place.x, place.y, &orientation)?;
            let equations = [
                OwnEquation::across_the_edge(&own, &plane),
                OwnEquation::at_length(&own, &plane, plane.point, length),
            ];
            Some((own, equations))
        };
        let ([x, y], [near_x, near_y]) = self.newton(
            [start.x, start.y],
            self.bounds_on(k, start),
            |x: &[f64; 2]| {
                let (_, equations) = at(Vec2::new(x[0], x[1]))?;
                Some((equations.map(|e| e.value), equations.map(|e| e.by_place)))
            },
            CORRECTOR_TARGET,
        )?;
        let place = self.support_unrolled(k, Vec2::new(x, y), Vec2::new(near_x, near_y));
        let (own, equations) = at(place).ok_or(SolveError::Singular)?;
        if !self.leads(side, &own, plane.tangent, own.point - plane.point) {
            return Err(SolveError::NotConverged);
        }
        let rate =
            solve_small(equations.map(|e| e.by_place), equations.map(|e| -e.by_u)).ok_or(SolveError::Singular)?;
        Ok(GivenContact {
            u,
            edge: (plane.point, plane.rate),
            place,
            place_rate: Vec2::new(rate[0], rate[1]),
            point: own.point,
            rate: own.su * rate[0] + own.sv * rate[1],
        })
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
            let (du, (edge, edge_rate)) = (u - from.u, from.edge);
            let way = from.point - edge + (from.rate - edge_rate) * du;
            let start = self.carried(
                given.0.index(),
                self.course().eval(u) + way,
                from.place + from.place_rate * du,
            );
            let next = self.given_contact(given, u, start).map_err(Refused::Failed)?;
            refusal(from.way_to(&next)).map_or(Ok(next), Err)
        };
        marched(*from, u, |at| at.u, step, |at, next| aim_of(at.way_to(next)), |_| ()).map_err(|stopped| stopped.error)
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
        let (given, turn) = match chord {
            EdgeChord::LengthAngle {
                side: given,
                length,
                angle,
            } if given != side => ((given, length), Some(ChordTurn::new(given, length, angle))),
            EdgeChord::LengthAngle { length, .. } => ((side, length), None),
            EdgeChord::Lengths(lengths) => ((side, lengths[side.index()]), None),
        };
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
                    (next.point, next.rate),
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
        let SectionPlane {
            rate,
            tangent,
            tangent_rate,
            ..
        } = self.plane;
        let advance = rate.dot(tangent) - self.way.dot(tangent_rate);
        let ahead = compare_exact(
            advance,
            0.0,
            "how far the plane across the edge moves at the point as computed, which divides: at zero or below the \
             planes have met before it",
        ) == Ordering::Greater;
        if !ahead {
            return Err(SolveError::Singular);
        }
        let along_edge = self.velocity.dot(tangent) / advance;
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
        Ok(Walked {
            t,
            miss: self.miss(),
            rate,
            speed,
            position: self.edge_point,
            foot,
        })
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
