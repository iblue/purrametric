//! The system of the cross section of a blend and its Newton: the radius along the edge, the values and the Jacobian of
//! the four equations, the solve from a neighbouring cross section with the predictor of the implicit function
//! theorem, the march with a step control by the turn of the ball, the first cross section by continuation in the
//! radius, and the second order of the solution.

use std::cmp::Ordering;
use std::f64::consts::TAU;
use std::sync::Arc;

use pm_geometry::{BlendSection, BlendStart, BlendSupport, DRAWN_CHORDS, Law, SectionSolution};
use pm_numerics::{
    Box2, CORRECTOR_TARGET, Comparison, LINEAR_RESOLUTION, Newton, SolveError, TracedPoints, TracedPolyline, Vec2,
    Vec3, clamp_exact, classify, compare_exact, compare_with_tolerance, larger_exact, same_parameter, smaller_exact,
    solve_small,
};
use pm_trace::{Counter, Module, Tagged, Trace, TraceValue};

use super::Build;
use super::run_out::RUN_OUT_CORRECTOR_TARGET;
use super::support::SupportPoint;
use crate::march::{MARCH_MAX_ANGLE, MARCH_TARGET_ANGLE};

/// How often a range is halved at most to find a place: the bisection for the place where the cross sections end, which
/// therefore lies within a thousandth (2⁻¹⁰) of a chunk, the ends tried where the fit of a chunk fails, the doubling
/// steps of the radius towards the first cross section, and the step of a march halved because no solution follows
/// ([`Build::march`]), down to a thousandth of its way. After 10 halvings the step of the radius is a thousandth of it:
/// so close that the predictor of first order is off by a millionth of it, well inside the basin of Newton wherever the
/// cross section varies smoothly.
pub const BLEND_MARCH_HALVINGS: usize = 10;

/// Most attempts of a step of one march ([`Build::march`]), those refused included: 2¹⁰, as many steps as the halving
/// of the whole way over [`BLEND_MARCH_HALVINGS`] levels allowed before. A step turns the ball by about
/// [`MARCH_TARGET_ANGLE`], so a whole turn of the ball takes some 63 steps; the most a march of the part tests took is
/// 487 attempts, along the chord of a chamfer that meets a cylinder in a slow line. A march that has not arrived after
/// them fails, so that a march costs at most this many Newton solves, also where its steps shrink without end towards a
/// fold of the path of the ball.
pub const BLEND_MARCH_STEPS: usize = 1 << BLEND_MARCH_HALVINGS;

/// Why a step of the march ([`Build::march`]) was refused.
enum Refused {
    /// Newton found a solution, but its ball turned, or Newton moved it from the predictor, further than a step may
    /// ([`Build::follows`]): the factor of the step at the aim of the march, below 1.
    TooLong(f64),
    /// No solution that follows: the error of Newton, or [`SolveError::NotConverged`] where its solution lies on
    /// another sheet or side of a support, or has no cross section where the march needs one.
    Failed(SolveError),
}

impl Build<'_> {
    /// The radius at u and its first two derivatives by u: the course at the fraction f = s(u) / L of the arc length
    /// of the edge from t0, r′ = law′(f) · |E′| / L and r″ = law′(f) · (T · E″) / L, the change of the speed of the
    /// edge, all three from [`Curve::arc_length_from`]; every course is piecewise linear in f ([`Law`]), so law″ = 0
    /// within a piece.
    pub(super) fn radius(&self, u: f64) -> Result<[f64; 3], SolveError> {
        let law = match self.definition.section().as_ref() {
            BlendSection::Circular(law) => law,
            // The offsets are constant ([`BlendDefinition::new`]); the larger one with [`Self::sigma`] gives
            // both.
            BlendSection::Chamfer(left, right) => {
                let size = larger_exact(
                    left.at(0.0),
                    right.at(0.0),
                    "stored sizes of the cross section, the larger of which is its lever; a tie changes nothing",
                );
                return Ok([size, 0.0, 0.0]);
            }
        };
        if let Law::Constant(r) = law {
            return Ok([*r, 0.0, 0.0]);
        }
        if compare_exact(
            self.data.length(),
            0.0,
            "the stored length, exactly zero where the course is constant and the arc length is skipped",
        ) == Ordering::Equal
        {
            return Ok([law.at(0.0), 0.0, 0.0]);
        }
        let [s, speed, speed_rate, _] = self.course().arc_length_from(self.definition.t0(), u, 2)?;
        let f = s / self.data.length();
        let slope = law.derivative(f);
        Ok([
            law.at(f),
            slope * speed / self.data.length(),
            slope * speed_rate / self.data.length(),
        ])
    }

    /// The system of the cross section at u for the unknowns x: values and Jacobian, and with them the centre of the
    /// ball, its partial derivative by u at fixed x, and the contact points. Empty at a pole of a support.
    #[allow(
        clippy::type_complexity,
        reason = "the values, the Jacobian and the partial derivative of one evaluation of the system"
    )]
    pub(super) fn system(
        &self,
        u: f64,
        x: &[f64; 4],
        r: [f64; 3],
    ) -> Option<([f64; 4], [[f64; 4]; 4], [f64; 4], Vec3)> {
        let a = self.support_point(0, x[0], x[1])?;
        let b = self.support_point(1, x[2], x[3])?;
        let (sa, sb) = (self.sigma(0) * r[0], self.sigma(1) * r[0]);
        let ca = a.point + a.normal * sa;
        let cb = b.point + b.normal * sb;
        let ed = self.course().derivatives(u, 2);
        let speed = ed.at(1).length();
        let t = ed.at(1) * (1.0 / speed);
        let t_rate = (ed.at(2) - t * t.dot(ed.at(2))) * (1.0 / speed);
        let d = ca - cb;
        let value = [d.x, d.y, d.z, (ca - ed.at(0)).dot(t)];
        let (au, av) = (a.su + a.nu * sa, a.sv + a.nv * sa);
        let (bu, bv) = (b.su + b.nu * sb, b.sv + b.nv * sb);
        let mut jacobian = [[0.0; 4]; 4];
        for (k, row) in jacobian.iter_mut().take(3).enumerate() {
            *row = [au.component(k), av.component(k), -bu.component(k), -bv.component(k)];
        }
        jacobian[3] = [au.dot(t), av.dot(t), 0.0, 0.0];
        let ball_by_u = a.normal * (self.sigma(0) * r[1]);
        let du = ball_by_u - b.normal * (self.sigma(1) * r[1]);
        let partial = [
            du.x,
            du.y,
            du.z,
            ball_by_u.dot(t) - ed.at(1).dot(t) + (ca - ed.at(0)).dot(t_rate),
        ];
        Some((value, jacobian, partial, ca))
    }

    /// The bounds of the unknowns for a Newton from x: where each support by a surface ends near its contact point
    /// ([`Surface::search_bounds`]), unbounded elsewhere; s on a support by a curve within its window about the start
    /// ([`CurveSupport::window`]: the reach of the curve, continued beyond the end of its data where it is), the angle
    /// about it unbounded.
    ///
    /// A cross section is solved from a neighbouring one, so its contact points lie near the start, and an end of a
    /// support beyond the window binds no such Newton. Decision: not the whole domains, which for a support that is
    /// itself a blend surface (a round over an earlier round) cost the fits of all its chunks up to the extent of the
    /// model.
    pub(crate) fn bounds(&self, x: &[f64; 4]) -> ([f64; 4], [f64; 4]) {
        let near = |side: usize| match self.definition.support_at(side) {
            BlendSupport::Surface(s, _) => s.search_bounds(Vec2::new(x[2 * side], x[2 * side + 1])),
            BlendSupport::Curve(c) => {
                let window = c.window(x[2 * side]);
                Box2::new(
                    Vec2::new(window.lo(), f64::NEG_INFINITY),
                    Vec2::new(window.hi(), f64::INFINITY),
                )
            }
        };
        let (a, b) = (near(0), near(1));
        (
            [a.min.x, a.min.y, b.min.x, b.min.y],
            [a.max.x, a.max.y, b.max.x, b.max.y],
        )
    }

    /// The cross section at u solved from the start x0, with its derivatives. Its parameters on a periodic support are
    /// the representatives next to the start ([`SurfaceEval::unrolled`]): the solution lies on the sheet of its start.
    ///
    /// Addition: the sheet of the start. Newton is unbounded in a periodic direction of a support, and where the
    /// contact point turns fast about the pole of a support it can converge to the right ball a period off: the round
    /// of the meridian edge of a lemon torus, marched from 0.0085 to 0.0097 towards the pole, found the torus u at
    /// 7.948 instead of 1.664 (from the predictor 1.084). A fit through the exact cross sections, each marched from
    /// the nearest one known, then held parameters a period apart; its deviation measures only the circles, not the
    /// parameters, and the contact points it carried lay up to 72 mm off. A Newton started from them near the core
    /// found another ball, which has no cross section, and whether the round built tipped with its radius (it failed at
    /// r = 2, 3, 5, 8 and 11 and built between). Whoever creates a periodic parameter picks the representative next to
    /// the one before. Rejected: a step of half a period or more as no convergence, to be halved, which drops a ball
    /// that is right and ends a chunk where there are cross sections; the parameters in the deviation of the fit,
    /// which measures the jump but does not undo it; rejecting a chunk by the error of the contact points it carries
    /// ([`Self::contact_error`]), which comes after the chunk is built.
    pub(crate) fn solve(&self, u: f64, x0: [f64; 4]) -> Result<SectionSolution, SolveError> {
        if let Some(limit) = self.run_out_at(u) {
            return Ok(limit.solution);
        }
        Trace::count(Counter::BlendSections, 1);
        let r = self.radius(u)?;
        let (lower, upper) = self.bounds(&x0);
        let start = std::array::from_fn(|i| {
            clamp_exact(
                x0[i],
                lower[i],
                upper[i],
                "a start value clamped into the bounds of Newton, whose ends are the bounds",
            )
        });
        let x = Newton::solve(
            |x: &[f64; 4]| match self.system(u, x, r) {
                Some((value, jacobian, _, _)) => (value, jacobian),
                None => ([f64::NAN; 4], [[0.0; 4]; 4]),
            },
            start,
            lower,
            upper,
            CORRECTOR_TARGET,
        )?;
        // A residual of the target leaves the solution off by the target times the amplification of the system:
        // where that exceeds the accuracy of the point, the solve goes on to the residual that keeps the point within
        // it, as far as the rounding of the supports allows.
        let (value, jacobian, _, _) = self.system(u, &x, r).ok_or(SolveError::Singular)?;
        let (a, b) = (
            self.support_point(0, x[0], x[1]).ok_or(SolveError::Singular)?,
            self.support_point(1, x[2], x[3]).ok_or(SolveError::Singular)?,
        );
        let target = Self::conditioned_target(&jacobian, &a, &b)?;
        // Beside a run-out the rates of the cross sections are extrapolated to the end, and they need the residual of
        // the run-out ([`RUN_OUT_CORRECTOR_TARGET`]), which the accuracy of the point does not ask for.
        let target = if matches!(self.definition.start(), BlendStart::RunOuts(_)) {
            smaller_exact(
                target,
                RUN_OUT_CORRECTOR_TARGET,
                "two targets of one solve, the smaller of which both meet; a tie is either",
            )
        } else {
            target
        };
        let corrected = Newton::solve_from(
            |x: &[f64; 4]| match self.system(u, x, r) {
                Some((value, jacobian, _, _)) => (value, jacobian),
                None => ([f64::NAN; 4], [[0.0; 4]; 4]),
            },
            (value, jacobian),
            x,
            lower,
            upper,
            target,
        )
        .unwrap_or(x);
        let on_sheet = |side: usize| {
            let near = Vec2::new(start[2 * side], start[2 * side + 1]);
            self.support_unrolled(side, Vec2::new(corrected[2 * side], corrected[2 * side + 1]), near)
        };
        let (ua, ub) = (on_sheet(0), on_sheet(1));
        let solved = [ua.x, ua.y, ub.x, ub.y];
        // The supports evaluated above serve where the solution kept their place to the bit.
        let same = solved.iter().zip(&x).all(|(p, q)| p.to_bits() == q.to_bits());
        let (a, b) = if same {
            (a, b)
        } else {
            (
                self.support_point(0, solved[0], solved[1])
                    .ok_or(SolveError::Singular)?,
                self.support_point(1, solved[2], solved[3])
                    .ok_or(SolveError::Singular)?,
            )
        };
        let x = solved;
        let (_, jacobian, partial, ball) = self.system(u, &x, r).ok_or(SolveError::Singular)?;
        let rate = solve_small(jacobian, partial.map(|p| -p)).ok_or(SolveError::Singular)?;
        let sa = self.sigma(0) * r[0];
        let ball_rate = (a.su + a.nu * sa) * rate[0] + (a.sv + a.nv * sa) * rate[1] + a.normal * (self.sigma(0) * r[1]);
        Ok(SectionSolution {
            u,
            x,
            rate,
            ball,
            ball_rate,
            radius: r[0],
            radius_rate: r[1],
            radius_accel: r[2],
            contacts: [a.point, b.point],
            contact_rates: [a.su * rate[0] + a.sv * rate[1], b.su * rate[2] + b.sv * rate[3]],
        })
    }

    /// The residual the solve of a cross section corrects to: [`CORRECTOR_TARGET`] over the amplification of the system
    /// where that exceeds 1, the target itself elsewhere.
    ///
    /// Derivation: Newton stops where every equation is within its target t; the solution is then off by
    /// δx = J⁻¹ · δF with |δF|∞ ≤ t, and each coordinate of a point of the cross section, the centre of the ball
    /// (rows of the Jacobian of its first support) and the contact points (S_u, S_v of their supports), by at most
    /// t · Σₖ |(M · J⁻¹)ₘₖ| for its row m of M. The amplification is the largest such sum. The exact cross sections are
    /// what the fit measures itself and the contact points it carries against, so their points are to be accurate to
    /// [`CORRECTOR_TARGET`], [`pm_numerics::FIT_ACCURACY`] over [`pm_numerics::TARGET_DIVISOR`]: with a residual of
    /// that target over the amplification, every point is. One rule for every cross section: beside a run-out the
    /// amplification grows like the inverse of the opening of the supports, on a ball that rolls along a curve like the
    /// speed of its foot against the ball (up to R / ρ, with ρ the distance of the contact curve from the centre of
    /// curvature), and beside a fold of the path of the ball like the speed of the ball against the edge. Where the
    /// sections are well conditioned the amplification is small (2 on two planes at a right angle), and Newton has met
    /// the target with room on its last, quadratic, step, so the solution stays as it is.
    ///
    /// Why: near the fold of a round between a cylinder and a floor the exact contact point solved from two starts lay
    /// 7 · 10⁻⁷ apart, 70 times the target, and the error a chunk recorded for its contact points (3.7 · 10⁻⁷) did not
    /// hold for the exact cross section the surface solves later. Replaced: a thousandth of the target for blends that
    /// roll along a curve, a case known to be badly conditioned, which missed the fold and asked the last step of every
    /// cross section of those blends, conditioned or not; the round of r = 13.82 over a hole of r = 10.65, 0.03 from
    /// its axis, builds the same with this rule. Kept: the residual of a blend that runs out
    /// ([`RUN_OUT_CORRECTOR_TARGET`]), which its rates need beyond the accuracy of its points.
    ///
    /// # Errors
    /// [`SolveError::Singular`] where the Jacobian has no inverse.
    ///
    /// # Cost
    /// Four solves of the Jacobian, O(1).
    pub(super) fn conditioned_target(
        jacobian: &[[f64; 4]; 4],
        a: &SupportPoint,
        b: &SupportPoint,
    ) -> Result<f64, SolveError> {
        let mut inverse = [[0.0; 4]; 4];
        for (k, column) in inverse.iter_mut().enumerate() {
            let unit = std::array::from_fn(|i| if i == k { 1.0 } else { 0.0 });
            *column = solve_small(*jacobian, unit).ok_or(SolveError::Singular)?;
        }
        let amplified = |row: [f64; 4]| -> f64 {
            inverse
                .iter()
                .map(|column| (0..4).map(|j| row[j] * column[j]).sum::<f64>().abs())
                .sum()
        };
        let rows = (0..3).flat_map(|i| {
            [
                [jacobian[i][0], jacobian[i][1], 0.0, 0.0],
                [a.su.component(i), a.sv.component(i), 0.0, 0.0],
                [0.0, 0.0, b.su.component(i), b.sv.component(i)],
            ]
        });
        let amplification = rows.map(amplified).fold(1.0, |most, m| {
            larger_exact(
                most,
                m,
                "amplifications of one system, the largest of which bounds every point; at most 1 leaves the target",
            )
        });
        Ok(CORRECTOR_TARGET / amplification)
    }

    /// The cross section at u marched from the known one `from` in steps along the branch of its ball: each step solves
    /// Newton from the predictor x + dx/du · Δu of the solution before and keeps the solution where it follows
    /// ([`Self::follows`]). The first step tries the whole way. After a step kept, the next is the one over which the
    /// ball would turn by [`MARCH_TARGET_ANGLE`] ([`Self::aim`]), at most the rest of the way, and right after a step
    /// refused at most as long as the one kept; a step refused as too long for its turn is shortened likewise, at most
    /// halved; a step refused because Newton found no solution that follows is halved. The march fails where a step
    /// halved because no solution follows falls below a thousandth of the way ([`BLEND_MARCH_HALVINGS`]), where a step
    /// falls to the parameter resolution, and after [`BLEND_MARCH_STEPS`] attempts.
    ///
    /// Decision: a step control by the turn of the ball, as the tracing of the intersection of two surfaces has, aiming
    /// at [`MARCH_TARGET_ANGLE`] below the bound [`MARCH_MAX_ANGLE`] of [`Self::follows`], so that a step at the aim
    /// passes also where the turn grows a little along it. The aim reads the turn of the step before, so that a march
    /// along a ball turning at a constant rate refuses no step after its first. Where the turn grows faster than the step
    /// along the way, a step at the aim is refused, and the step after the one kept then does not grow, the rule of a
    /// step control after a rejection, so that the march does not alternate between steps kept and refused. Rejected:
    /// halving the way into a tree of steps (the march before), which refuses each step at every level above the one
    /// that passes, about twice the solves, and whose depth bounded the shortest step relative to the whole way also
    /// where the turn bounds it: where the foot of a ball on the rim of a hole turns about 200 times as fast as the ball
    /// near the axis of the hole, steps of a thousandth of the way still turned too far.
    ///
    /// Decision: the shortest step relative to the way only where no solution follows, as before: it ends the march soon
    /// where the cross sections end, which the bisection for that end asks often. A step the turn shortens has no such
    /// bound but the parameter resolution and the attempts: near the axis of the hole above the steps fell to 6 · 10⁻⁴
    /// with 0.57 of the way of 6.9 still to go, and the march arrived. Rejected: the rest of the way over the attempts
    /// left as the shortest step, which ended that march; a shortest length of the motion of the ball, which a ball that
    /// speeds up towards a fold of its path keeps above while the steps in u shrink without end.
    ///
    /// Consequence: the march reaches no cross section at a fold of the path of the ball, where the ball turns without
    /// bound, only those before it; the bisection for the end of the cross sections ends the range there.
    ///
    /// # Errors
    /// The error of the last Newton that failed, or [`SolveError::NotConverged`] where the march ends without one (see
    /// above).
    ///
    /// # Cost
    /// A Newton solve per attempt; along a ball whose rate turns by φ in all, about φ / [`MARCH_TARGET_ANGLE`] steps
    /// and the first attempts over the whole way and its halves, at most [`BLEND_MARCH_STEPS`].
    pub(crate) fn march(&self, from: &SectionSolution, u: f64) -> Result<SectionSolution, SolveError> {
        let mut at = *from;
        let mut h = u - from.u;
        let shortest = h.abs() / f64::from(1u32 << BLEND_MARCH_HALVINGS);
        let mut error = SolveError::NotConverged;
        let mut refused = false;
        for _ in 0..BLEND_MARCH_STEPS {
            let rest = u - at.u;
            let last = compare_exact(
                rest.abs(),
                h.abs(),
                "the rest of the way against the step, both differences of the places of the march",
            ) != Ordering::Greater;
            let next = if last { u } else { at.u + h };
            // A step within the parameter resolution reaches no other place: the solve there gives the solution before
            // (beside a run-out its limit), and the march would stand still.
            if !last && same_parameter(at.u, next) {
                return Err(error);
            }
            match self.step(&at, next) {
                Ok(s) if last => return Ok(s),
                Ok(s) => {
                    h = match (Self::aim(&at, &s), refused) {
                        (Some(factor), false) => h * factor,
                        // No turn the resolution tells: nothing bounds the next step but the way.
                        (None, false) => rest,
                        // After a step refused, the next one grows no longer than the one kept: the turn grew along the
                        // way faster than in proportion to the step.
                        (Some(factor), true) => {
                            h * smaller_exact(factor, 1.0, "the aim of a step against no growth; a tie is the step")
                        }
                        (None, true) => h,
                    };
                    at = s;
                    refused = false;
                }
                Err(Refused::TooLong(factor)) => {
                    refused = true;
                    h *= larger_exact(
                        factor,
                        0.5,
                        "the aim of a step refused, at most halved as a refused step is: a tie halves either way",
                    );
                }
                Err(Refused::Failed(e)) => {
                    refused = true;
                    error = e;
                    h /= 2.0;
                    if compare_exact(
                        h.abs(),
                        shortest,
                        "a step halved or aimed from the way against the way halved as often as allowed",
                    ) == Ordering::Less
                    {
                        return Err(error);
                    }
                }
            }
        }
        Err(error)
    }

    /// The cross section at u solved from the predictor of `from` where it follows `from` ([`Self::follows`]), and on a
    /// blend that runs out or rolls along a curve where it has a cross section.
    ///
    /// # Errors
    /// [`Refused::TooLong`] with the factor of the step at the aim ([`Self::aim`]) where the solution is no
    /// continuation of `from` only because the ball turned, or Newton moved it, further than the step allows;
    /// [`Refused::Failed`] with the error of Newton, or [`SolveError::NotConverged`] where the solution does not follow
    /// otherwise or has no cross section where it needs one.
    fn step(&self, from: &SectionSolution, u: f64) -> Result<SectionSolution, Refused> {
        let du = u - from.u;
        let predicted = std::array::from_fn(|i| from.x[i] + from.rate[i] * du);
        // Towards a run-out the two balls that touch both supports come together: the other one has no cross section,
        // since the contact points lie on the wrong sides of its shoulder, and a step that lands on it is too long.
        let runs_out = matches!(self.definition.start(), BlendStart::RunOuts(_));
        // A ball on a curve lies at the same distance from it on the far side of the curve too, the other solution of
        // the same contact point, and a long step can land there: on the round of r = 6 over a hole of r = 10.65 the
        // step over a whole span landed 6 above the top of the block, where no cross section stands.
        let on_a_curve = matches!(self.definition.left(), BlendSupport::Curve(_))
            || matches!(self.definition.right(), BlendSupport::Curve(_));
        let s = self.solve(u, predicted).map_err(Refused::Failed)?;
        if !Self::turns_within(from, &s) {
            let [moved, _, _] = Self::ways(from, &s);
            // A step that moves the ball by no more than the resolution turns it by nothing the resolution tells, and
            // a shorter one would not correct less: Newton found another place, which no step is too long for. Beside
            // a run-out, where the system is badly conditioned, Newton moved the ball by 6 · 10⁻⁵ from steps of any
            // length down to 10⁻⁹, and a march that took that for a turn shortened its step 1,000 times.
            return Err(match classify(moved, LINEAR_RESOLUTION) {
                Comparison::Greater => Refused::TooLong(
                    Self::aim(from, &s).expect("a step refused for its turn turned beyond the linear resolution"),
                ),
                Comparison::Less | Comparison::Within => Refused::Failed(SolveError::NotConverged),
            });
        }
        if self.follows(from, &s) && (!(runs_out || on_a_curve) || self.cross_section(&s).is_ok()) {
            Ok(s)
        } else {
            Err(Refused::Failed(SolveError::NotConverged))
        }
    }

    /// The ways of the ball over the step from `from` to `to`, as lengths: how far the predictor moved it, |B′ · Δu|;
    /// how far Newton moved it from the predictor; and how far the rate at `to` would have moved it differently,
    /// |(B′(to) − B′(from)) · Δu|, its turn over the step.
    fn ways(from: &SectionSolution, to: &SectionSolution) -> [f64; 3] {
        let du = to.u - from.u;
        let step = from.ball_rate * du;
        [
            step.length(),
            (to.ball - from.ball - step).length(),
            ((to.ball_rate - from.ball_rate) * du).length(),
        ]
    }

    /// Whether over the step from `from` to `to` the rate of the ball turned, and Newton moved the ball from the
    /// predictor, by at most [`MARCH_MAX_ANGLE`] of the way the predictor moved it ([`Self::ways`]), within the linear
    /// resolution: the first condition of [`Self::follows`].
    fn turns_within(from: &SectionSolution, to: &SectionSolution) -> bool {
        let [moved, corrected, turned] = Self::ways(from, to);
        let within = |way: f64| match compare_with_tolerance(way, moved * MARCH_MAX_ANGLE, LINEAR_RESOLUTION) {
            Comparison::Less | Comparison::Within => true,
            Comparison::Greater => false,
        };
        within(turned) && within(corrected)
    }

    /// The factor of the step from `from` to `to` at which its ball would turn by [`MARCH_TARGET_ANGLE`]: the turn and
    /// the correction of Newton ([`Self::ways`]), the larger of both, grow in proportion to the step, as both are
    /// about ½ |B″| Δu² against the way |B′ Δu| the predictor moved the ball. Empty where neither exceeds the linear
    /// resolution, so that the step tells no turn.
    fn aim(from: &SectionSolution, to: &SectionSolution) -> Option<f64> {
        let [moved, corrected, turned] = Self::ways(from, to);
        let way = larger_exact(
            turned,
            corrected,
            "two ways of one step, the larger of which bounds it; a tie is the same way",
        );
        match classify(way, LINEAR_RESOLUTION) {
            Comparison::Greater => Some(MARCH_TARGET_ANGLE * moved / way),
            Comparison::Less | Comparison::Within => None,
        }
    }

    /// Whether `to` is the cross section the march from `from` leads to: over the step the rate of the ball changed by
    /// at most [`MARCH_MAX_ANGLE`] of itself, Newton moved the ball from the predictor by at most as much, both measured
    /// as lengths over the step against the way the predictor moved the ball and within the linear resolution, and its
    /// parameters on periodic supports lie on the sheet of `from` as well as of the predictor.
    ///
    /// Why: the balls along an edge are one branch among all balls that touch both supports, and a predictor over a
    /// long step can lie nearer to another. The predictor is of first order, B + B′ · Δu, off the branch by about
    /// ½ |B″| Δu² ≈ ½ |B′(to) − B′(from)| · |Δu|: a step over which the rate changes by φ of itself leaves Newton a way
    /// of φ/2 of the step to the branch, and a ball of another branch within it is as close to the predictor as the
    /// right one. Bounding φ by the turn a step of tracing a branch may take ([`MARCH_MAX_ANGLE`], as for the
    /// intersection of two surfaces) bounds the way Newton has to go on the branch to half of the bound, and a solution
    /// farther from the predictor than the bound, or whose rate turned further, is not the continuation. The march
    /// shortens such a step ([`Self::march`]): the bound is its step control, a change of the rate of the ball rather
    /// than a length of u, so the same for every model and parametrization of the edge.
    ///
    /// Cases: the chamfer of distance 1 along a circular edge of radius 35.7 between a plane and the wall of a loft
    /// marched over a span of 70° of the edge in one step. Newton moved the ball 28 mm from the predictor, 0.6 of the
    /// step, to another ball, which touches the plane at a radius of 34.2 inside the edge instead of 36.4 outside it,
    /// and the wall 1.4 high instead of 0.6; it has no cross section, the march ended there, and the chamfer failed as
    /// too big for every size. The round of the edge of a spindle cut by a revolved arc, whose span of 0.64 in u has its
    /// first samples of the fit marched from its start, found a ball 80 to 100 mm off the branch for r = 12, though
    /// every step of 1/64 of the span stays on it; a fit through such a point does not converge at that place.
    ///
    /// Rejected: Newton correcting the predictor by at most the way the predictor moved the ball (the rule before),
    /// which allows a turn of up to about two radians and took the chamfer above; asking that a cross section exists,
    /// which a ball of another branch may pass, and which costs a cross section per step; a limit on the step in u,
    /// which knows no length of the branch; the corrector measured against a fixed length, which depends on the model.
    ///
    /// The sheet: the same ball lies a period off in the parameters of a periodic support where the predictor
    /// overshoots, as it does from a place where the parameters move fast. At r = 20 of the round of the spindle the
    /// rate at the start of the span led the predictor 2π off; the fit of the cross sections measures the circles, not
    /// the parameters, and so carried contact points up to 203 mm off, from which the exact cross section of the
    /// surface found other balls. Where the sheets of the start and of the predictor differ, the step is too long to
    /// tell.
    ///
    /// # Cost
    /// O(1), and the representative of a parameter per periodic support.
    pub(crate) fn follows(&self, from: &SectionSolution, to: &SectionSolution) -> bool {
        let on_branch = Self::turns_within(from, to);
        on_branch
            && (0..2).all(|side| self.same_foot(side, from, to))
            && (0..2).all(|side| {
                let at = |x: &[f64; 4]| Vec2::new(x[2 * side], x[2 * side + 1]);
                let (place, before) = (at(&to.x), at(&from.x));
                let unrolled = self.support_unrolled(side, place, before);
                let same = |a: f64, b: f64| {
                    compare_exact(
                        a,
                        b,
                        "a parameter against its representative, the same bits unless moved by a whole period",
                    ) == Ordering::Equal
                };
                same(unrolled.x, place.x) && same(unrolled.y, place.y)
            })
    }

    /// Whether the balls `from` and `to` touch the curve the support `side` rolls on from the same side of its centres
    /// of curvature; always on a support by a surface.
    ///
    /// Why: a ball over a closed curve stands square to it twice, at the nearest and at the farthest point of it, and
    /// both are cross sections. The first has (C − P) · P″ − |P′|² below 0, the second above; between them lies the
    /// centre of curvature, where the foot turns as fast as the ball passes it. On the round of r = 13 whose contact
    /// curve runs 0.86 past the axis of a hole of r = 10.65, the predictor over the turn landed on the far side of the
    /// rim, 1.7 from the near one, less than the step: [`Self::follows`] took it, and the fit through both did not
    /// converge. Rejected: asking Newton to correct the parameter by less than the predictor moved it, which the fast
    /// turn itself defeats; a shorter step near the turn, which knows no length of the turn.
    ///
    /// # Cost
    /// The derivatives of the curve at both feet.
    fn same_foot(&self, side: usize, from: &SectionSolution, to: &SectionSolution) -> bool {
        let BlendSupport::Curve(curve) = self.definition.support_at(side) else {
            return true;
        };
        let turn = |s: &SectionSolution| {
            let foot = curve.at(s.x[2 * side], s.x[2 * side + 1]);
            let along = foot.su.length();
            classify(
                (s.ball - foot.point).dot(foot.suu) - along * along,
                LINEAR_RESOLUTION * along,
            )
        };
        !matches!(
            (turn(from), turn(to)),
            (Comparison::Less, Comparison::Greater) | (Comparison::Greater, Comparison::Less)
        )
    }

    /// The first cross section, at the start ([`BlendStart`]): at a known cross section solved there with the full
    /// radius; at the edge by continuation in the radius: at radius 0 both contact points are edge(t0), at the seeds;
    /// the radius grows in [`BLEND_MARCH_HALVINGS`] doubling steps from 2⁻ᴷ·r to r, each solved from the one before.
    pub(crate) fn first(&self) -> Result<SectionSolution, SolveError> {
        let mut grown = Vec::new();
        let first = self.first_of(&mut grown)?;
        Trace::step(Module::GeometricAlgorithms, "procedural.first", || {
            let mut values = self.drawn_solution(&first);
            values.push(Tagged::value("centre.grown", TracedPoints::new(grown)));
            (
                format!("start {:?}, radius {}", self.definition.start(), first.radius),
                values,
            )
        });
        Ok(first)
    }

    /// The solution of [`Self::first`]; while a recording runs, `grown` receives the centre at each radius on the way.
    fn first_of(&self, grown: &mut Vec<Vec3>) -> Result<SectionSolution, SolveError> {
        let (at, seeds) = match *self.definition.start() {
            BlendStart::Section(u, [a, b]) => return self.solve(u, [a.x, a.y, b.x, b.y]),
            BlendStart::Edge(seeds) => (self.definition.t0(), seeds),
            BlendStart::RunOuts(r) => r.start,
        };
        let r = self.radius(at)?;
        let mut x = [seeds[0].x, seeds[0].y, seeds[1].x, seeds[1].y];
        let (lower, upper) = self.bounds(&x);
        for k in (0..=BLEND_MARCH_HALVINGS).rev() {
            let scale = 1.0 / (1u64 << k) as f64;
            let rk = r.map(|v| v * scale);
            let start = std::array::from_fn(|i| {
                clamp_exact(
                    x[i],
                    lower[i],
                    upper[i],
                    "a start value clamped into the bounds of Newton, whose ends are the bounds",
                )
            });
            x = Newton::solve(
                |x: &[f64; 4]| match self.system(at, x, rk) {
                    Some((value, jacobian, _, _)) => (value, jacobian),
                    None => ([f64::NAN; 4], [[0.0; 4]; 4]),
                },
                start,
                lower,
                upper,
                CORRECTOR_TARGET,
            )?;
            if Trace::records_steps()
                && let Some((_, _, _, ball)) = self.system(at, &x, rk)
            {
                grown.push(ball);
            }
        }
        self.solve(at, x)
    }

    /// What a step draws of one solution: the centre, the contact points and the cross section through them.
    pub(super) fn drawn_solution(&self, s: &SectionSolution) -> Vec<Arc<dyn TraceValue>> {
        let mut values = vec![
            Tagged::value("centre", TracedPoints::new(vec![s.ball])),
            Tagged::value("contact.point", TracedPoints::new(s.contacts.to_vec())),
        ];
        if let Ok(section) = self.cross_section(s) {
            values.push(if self.definition.is_chord() {
                Tagged::value("ball", TracedPolyline::new(vec![s.contacts[0], s.contacts[1]]))
            } else {
                Tagged::value(
                    "ball",
                    TracedPolyline::arc(section.centre, section.x, section.y, (0.0, TAU), DRAWN_CHORDS),
                )
            });
        }
        values
    }

    /// The second derivatives by u along the solution `s`: of its unknowns x″ and of the centre of the ball B″, from
    /// the second derivative of the system, F_x · x″ = −(F_xx[x′, x′] + 2 F_xu · x′ + F_uu), with the Jacobian F_x of
    /// [`Self::system`]. For the centre from support A, C_A = S_A + σ_A·r·n_A, its second derivative along the path is
    /// K_A · x_A″ + Q_A with K_A the columns S_u + σr·n_u, S_v + σr·n_v of the Jacobian and Q_A = S″[w, w] +
    /// σr·n″[w, w] + 2σr′·n′[w] + σr″·n ([`SupportBend::along`], w = x_A′); the equations C_A = C_B take the
    /// difference. The plane of the cross section, f = (C_A − E)·T, has f″ = (C_A″ − E″)·T + 2(C_A′ − E′)·T′ + (C_A −
    /// E)·T″, with T′ and T″ of the unit tangent from the edge up to its third derivative. B″ = C_A″.
    ///
    /// Addition: what the derivatives of the frame of the cross section need, which tilts with B′ / |B′|
    /// ([`Self::section_rate`]).
    ///
    /// # Errors
    /// [`SolveError::Singular`] at a pole of a support or where the Jacobian is singular.
    ///
    /// # Cost
    /// The derivatives of both supports up to the third order, the edge up to the third, one solve of four unknowns.
    pub(crate) fn accelerations(&self, s: &SectionSolution) -> Result<([f64; 4], Vec3), SolveError> {
        let r = [s.radius, s.radius_rate, s.radius_accel];
        let (_, jacobian, _, _) = self.system(s.u, &s.x, r).ok_or(SolveError::Singular)?;
        let bend = |side: usize| -> Result<(SupportPoint, Vec3), SolveError> {
            let (point, bend) = self
                .support_bent(side, s.x[2 * side], s.x[2 * side + 1])
                .ok_or(SolveError::Singular)?;
            let w = Vec2::new(s.rate[2 * side], s.rate[2 * side + 1]);
            let sigma = self.sigma(side);
            let q = bend.along(&point, w, r.map(|v| v * sigma));
            Ok((point, q))
        };
        let ((a, qa), (_, qb)) = (bend(0)?, bend(1)?);
        let ed = self.course().derivatives(s.u, 3);
        let (e0, e1, e2, e3) = (ed.at(0), ed.at(1), ed.at(2), ed.at(3));
        let speed = e1.length();
        let t = e1 * (1.0 / speed);
        let speed_rate = t.dot(e2);
        let t_rate = (e2 - t * speed_rate) * (1.0 / speed);
        let speed_accel = (e2.dot(e2) + e1.dot(e3) - speed_rate * speed_rate) / speed;
        let t_accel = (e3 - t * speed_accel - t_rate * (2.0 * speed_rate)) * (1.0 / speed);
        let d = qa - qb;
        let plane = qa.dot(t) - e2.dot(t) + (s.ball_rate - e1).dot(t_rate) * 2.0 + (s.ball - e0).dot(t_accel);
        let accel = solve_small(jacobian, [-d.x, -d.y, -d.z, -plane]).ok_or(SolveError::Singular)?;
        let sa = self.sigma(0) * r[0];
        let ball_accel = (a.su + a.nu * sa) * accel[0] + (a.sv + a.nv * sa) * accel[1] + qa;
        Ok((accel, ball_accel))
    }
}
