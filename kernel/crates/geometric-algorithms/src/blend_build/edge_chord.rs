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
//! **Where a curve on a support meets the contact curve.** A point of the support lies in the plane across the edge of
//! one cross section near it, and there its distance from the edge against that of the contact point tells on which
//! side of the contact curve it lies ([`beyond_contact`]). That distance changes no faster than the point moves, so a
//! walk along the curve finds the first place without the contact curve as a curve ([`first_on_contact`]), also beyond
//! the ends of the edge, where no fit reaches yet.

use std::cmp::Ordering;
use std::f64::consts::TAU;
use std::sync::Arc;

use pm_geometry::{
    BlendSection, BlendSupport, Blended, Curve, CurveEval, EdgeChord, Line, SectionSolution, SupportSide, SurfaceEval,
    Symmetry, unroll,
};
use pm_numerics::{
    ANGULAR_RESOLUTION, Box2, CORRECTOR_TARGET, Comparison, GN_MAX_SHRINKS, LINEAR_RESOLUTION, MODEL_EXTENT,
    NEWTON_MAX_STEPS, Newton, SolveError, Vec2, Vec3, atan2, classify, compare_exact, cos, sin, solve_small,
};
use pm_trace::{Counter, Trace};

use super::support::{Orientation, SupportPoint};
use super::system::{FIRST_SCALE, SectionPlane};
use super::{Build, grown_section, solution_at};
use crate::GeometricAlgorithmsCurve;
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

/// The quarter turn of a chord about the tangent and the sine and cosine of its angle, over the length it starts at:
/// the linear map from the way back to the edge to the normal W of the chord (see the module).
struct ChordTurn {
    given: SupportSide,
    along: f64,
    across: f64,
}

impl ChordTurn {
    fn new(given: SupportSide, length: f64, angle: f64) -> ChordTurn {
        ChordTurn {
            given,
            along: sin(angle) / length,
            across: cos(angle) / length,
        }
    }

    /// The image of `v` with the tangent `tangent`.
    fn normal(&self, v: Vec3, tangent: Vec3) -> Vec3 {
        v * self.along - self.given.quarter_turn(v, tangent) * self.across
    }

    /// The change of the image of `v` where the tangent alone changes, by `tangent_rate`.
    fn by_tangent(&self, v: Vec3, tangent_rate: Vec3) -> Vec3 {
        self.given.quarter_turn(v, tangent_rate) * -self.across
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
            let (own, columns) = (&points[k], [2 * k, 2 * k + 1]);
            let from_edge = own.point - plane.point;
            at.value[2 * k] = from_edge.dot(tangent);
            at.partial[2 * k] = from_edge.dot(tangent_rate) - plane.rate.dot(tangent);
            for (column, by) in columns.into_iter().zip([own.su, own.sv]) {
                at.jacobian[2 * k][column] = by.dot(tangent);
            }
            let row = 2 * k + 1;
            let length = match chord {
                EdgeChord::Lengths(lengths) => Some(lengths[k]),
                EdgeChord::LengthAngle {
                    side: given, length, ..
                } => (given == side).then_some(length),
            };
            if let Some(length) = length {
                let way = (own.point - origins[k]) * (1.0 / length);
                at.value[row] = (way.dot(way) - 1.0) * length / 2.0;
                at.partial[row] = -way.dot(plane.rate);
                for (column, by) in columns.into_iter().zip([own.su, own.sv]) {
                    at.jacobian[row][column] = way.dot(by);
                }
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
                for (column, by) in columns.into_iter().zip([own.su, own.sv]) {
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
        if ![SupportSide::Left, SupportSide::Right]
            .into_iter()
            .all(|side| self.leads_from_edge(side, &plane, &at.points, chord))
        {
            return Err(SolveError::NotConverged);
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

    /// Whether the support `side` leads from the edge at its contact point, one of the solutions `points` in `plane`:
    /// at a given length away from the edge, so that a point farther along the support lies farther from the edge;
    /// beside an angle from the side of the edge onto the chord.
    ///
    /// The equation of a contact point has a second solution, at which the support leads the other way: at a length the
    /// point behind the edge, where the support does not run, or the one after the support has turned back towards the
    /// edge; beside an angle the point where the support crosses the line of the chord once more. Between the two the
    /// support runs along the circle about the edge, or along the chord, and the equations are singular.
    ///
    /// # Cost
    /// O(1).
    fn leads_from_edge(
        &self,
        side: SupportSide,
        plane: &SectionPlane,
        points: &[SupportPoint; 2],
        chord: EdgeChord,
    ) -> bool {
        let (own, other) = (&points[side.index()], &points[side.other().index()]);
        // The direction in which the support runs from the edge, in the plane across it.
        let runs = side.quarter_turn(own.normal * self.sigma(side.index()), plane.tangent);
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
        let (Some(runs), Some(outward)) = (runs.normalized(), outward.normalized()) else {
            return false;
        };
        classify(runs.dot(outward), ANGULAR_RESOLUTION) == Comparison::Greater
    }

    /// The start of the solve at u from the solution `from` of a chord measured from its edge: each contact point is
    /// carried along with the edge, its way from the point of the edge changed by the rate of that way over the step,
    /// and from there onto the tangent plane of its support at `predicted`, the parameters the rates of `from` give.
    ///
    /// The point of the edge at u is known, so that only the way from it is predicted, and that is off by a small part
    /// of itself where the edge turns by a small angle. The parameters alone are off by a part of the whole path of the
    /// contact point, which along a bent edge exceeds a small length: from there Newton goes to the point at the same
    /// length behind the edge ([`Self::leads_from_edge`]).
    ///
    /// A side keeps `predicted` where its support has no normal there.
    ///
    /// # Cost
    /// A point of the edge and the first derivatives of both supports.
    pub(super) fn carried_with_the_edge(&self, from: &SectionSolution, u: f64, predicted: [f64; 4]) -> [f64; 4] {
        let edge = self.course().eval(u);
        // Beyond the end of its data a support has no point.
        let mut start = Self::held(predicted, self.bounds(&predicted));
        for side in 0..2 {
            let way = from.contacts[side] - from.ball;
            let rate = from.contact_rates[side] - from.ball_rate;
            let carried = edge + way + rate * (u - from.u);
            let surface = self.definition.support_at(side).surface();
            let at = surface.derivatives(start[2 * side], start[2 * side + 1], 1);
            if let Some(step) = at.tangent_step_to(carried) {
                start[2 * side] += step.x;
                start[2 * side + 1] += step.y;
            }
        }
        start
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

/// The body of
/// [`GeometricAlgorithmsBlendSurface::angle_misses`](crate::GeometricAlgorithmsBlendSurface::angle_misses), which
/// documents it.
pub(super) fn angle_misses(
    supports: [BlendSupport; 2],
    section: &BlendSection,
    edge: Curve,
    range: (f64, f64),
    (u, seeds): (f64, [Vec2; 2]),
    region: Box2,
) -> bool {
    let Some(EdgeChord::LengthAngle { side, length, angle }) = section.edge_chord() else {
        return false;
    };
    // The contact point of the given length needs nothing of the chord.
    let both = Arc::new(BlendSection::EdgeChord(EdgeChord::Lengths([length; 2])));
    grown_section(supports, both, edge, range, (u, seeds), |build, s| {
        let BlendSupport::Surface(other, _) = build.definition.support_at(side.other().index()) else {
            return Ok(false);
        };
        let (from, tangent) = (s.contacts[side.index()], build.section_plane(u).tangent);
        let back = (s.ball - from) * (1.0 / length);
        let along = back * cos(angle) + side.quarter_turn(back, tangent) * sin(angle);
        let Some(along) = along.normalized() else {
            return Ok(false);
        };
        // Up to its poles and the ends of its data: beyond the apex of a cone lies no part of the support.
        let held = other.held_at_ends(region);
        if held.is_empty() {
            return Ok(false);
        }
        let region = other.domain(held).range;
        if region.is_empty() {
            return Ok(false);
        }
        let chord = Curve::Line(Line::new(from, along));
        let met = chord.intersect_surface(other, 0.0, MODEL_EXTENT, region, LINEAR_RESOLUTION);
        Ok(met.is_ok_and(|met| met.points.is_empty() && met.sections.is_empty()))
    })
    .unwrap_or(false)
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

/// A point of a support against the cross section of a chamfer measured from its edge in whose plane it lies.
struct Across {
    /// The place of the cross section along the edge.
    u: f64,
    /// The plane of the cross section.
    plane: SectionPlane,
    /// From the point of the edge to the point.
    way: Vec3,
    /// From the point of the edge to the contact point of the side.
    contact: Vec3,
    /// The derivative of `contact` by u.
    contact_rate: Vec3,
}

impl Across {
    /// The point `p` near the place `near` of the edge against the contact point of `blend` with the support `side`.
    ///
    /// # Errors
    /// As for [`beyond_contact`].
    ///
    /// # Cost
    /// As for [`beyond_contact`].
    fn of(blend: &Blended, side: SupportSide, p: Vec3, near: f64) -> Result<Across, SolveError> {
        if let Some(surface) = blend.procedural() {
            let build = Build::of_surface(surface);
            let placement = surface.placement();
            let u = build.place_across(placement.inverse().apply_point(p), near)?;
            let s = solution_at(surface, &build, u).map_err(|_| SolveError::Unheld)?;
            let k = side.index();
            let plane = build.section_plane(u);
            let plane = SectionPlane {
                point: placement.apply_point(plane.point),
                rate: placement.apply_vector(plane.rate),
                tangent: placement.apply_direction(plane.tangent),
                tangent_rate: placement.apply_vector(plane.tangent_rate),
            };
            return Ok(Across {
                u,
                plane,
                way: p - plane.point,
                contact: placement.apply_vector(s.contacts[k] - s.ball),
                contact_rate: placement.apply_vector(s.contact_rates[k] - s.ball_rate),
            });
        }
        let symmetry = blend.symmetry.ok_or(SolveError::Unheld)?;
        let shifted = blend.t_ref + symmetry.shift(blend.reference_centre(), p);
        let u = match symmetry {
            Symmetry::Translation(_) => shifted,
            Symmetry::Rotation(_) => unroll(shifted, near, TAU),
        };
        let (point, at) = (blend.folded_centre_at(u), blend.folded_contact_at(side, u));
        let rate = symmetry.velocity_at(point);
        let tangent = rate.normalized().ok_or(SolveError::Singular)?;
        Ok(Across {
            u,
            plane: SectionPlane {
                point,
                rate,
                tangent,
                tangent_rate: symmetry.velocity_at(point + tangent) - rate,
            },
            way: p - point,
            contact: at - point,
            contact_rate: symmetry.velocity_at(at) - rate,
        })
    }

    /// Whether the point lies on the side of the edge on which the support runs, as a factor: 1 there, −1 on the other
    /// side. Within the linear resolution, at the edge itself or straight above it, 1.
    fn side(&self) -> f64 {
        let along = self.contact * (1.0 / self.contact.length());
        match classify(self.way.dot(along), LINEAR_RESOLUTION) {
            Comparison::Less => -1.0,
            Comparison::Within | Comparison::Greater => 1.0,
        }
    }

    /// How far the point lies beyond the contact point ([`beyond_contact`]).
    fn miss(&self) -> f64 {
        self.side() * self.way.length() - self.contact.length()
    }

    /// The place of a walk along a curve that passes the point with the velocity `velocity` at its parameter `t`: with
    /// w the unit vector of the way from the edge, signed by its side, the miss changes by velocity · w − ℓ′ · u′, ℓ′
    /// the change of the length of the contact point by u and u′ = velocity · T / (E′ · T − way · T′) that of the place
    /// along the edge.
    ///
    /// # Errors
    /// [`SolveError::Singular`] where the planes across the edge meet in front of the point, so that it has no place of
    /// its own along the edge.
    fn walked(&self, t: f64, velocity: Vec3) -> Result<Walked<f64>, SolveError> {
        let SectionPlane {
            point,
            rate,
            tangent,
            tangent_rate,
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
        let along_edge = velocity.dot(tangent) / advance;
        // At the edge the way has no direction: the point leaves it by the part of its velocity across the edge.
        let direction = match classify(self.way.length(), LINEAR_RESOLUTION) {
            Comparison::Greater => self.way * (self.side() / self.way.length()),
            Comparison::Less | Comparison::Within => {
                let across = velocity.perpendicular_to(tangent).normalized().unwrap_or(Vec3::ZERO);
                match classify(across.dot(self.contact), LINEAR_RESOLUTION) {
                    Comparison::Less => -across,
                    Comparison::Within | Comparison::Greater => across,
                }
            }
        };
        let length_rate = self.contact.dot(self.contact_rate) / self.contact.length() * along_edge;
        Ok(Walked {
            t,
            miss: self.miss(),
            rate: velocity.dot(direction) - length_rate,
            speed: velocity.length() + length_rate.abs(),
            position: point,
            foot: self.u,
        })
    }
}

/// The body of [`GeometricAlgorithmsBlended::beyond_contact`](crate::GeometricAlgorithmsBlended::beyond_contact), which
/// documents it.
pub(super) fn beyond_contact(blend: &Blended, side: SupportSide, p: Vec3, near: f64) -> Result<f64, SolveError> {
    Ok(Across::of(blend, side, p, near)?.miss())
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
    let at = |t: f64, u: &mut f64| -> Result<Walked<f64>, SolveError> {
        let on = curve.derivatives(t, 1);
        let across = Across::of(blend, side, on.at(0), *u)?;
        *u = across.u;
        across.walked(t, on.at(1))
    };
    Ok(first_place(&at, range, near, tol)?.map(|found| ContactCrossing {
        t: found.t,
        u: found.foot,
        edge_point: found.position,
    }))
}

#[cfg(test)]
#[path = "edge_chord_tests.rs"]
mod tests;
