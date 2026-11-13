//! The system of the cross section of a blend and its Newton: the radius along the edge, the values and the Jacobian of
//! the four equations, the solve from a neighbouring cross section with the predictor of the implicit function
//! theorem, the march with halved steps, the first cross section by continuation in the radius, and the second order
//! of the solution.

use std::cmp::Ordering;
use std::f64::consts::TAU;
use std::sync::Arc;

use pm_geometry::{BlendSection, BlendStart, BlendSupport, DRAWN_CHORDS, Law, SectionSolution};
use pm_numerics::{
    Box2, CORRECTOR_TARGET, Comparison, LINEAR_RESOLUTION, Newton, SolveError, TracedPoints, TracedPolyline, Vec2,
    Vec3, clamp_exact, classify, compare_exact, compare_with_tolerance, larger_exact, solve_small,
};
use pm_trace::{Counter, Module, Tagged, Trace, TraceValue};

use super::Build;
use super::support::SupportPoint;

/// How often the step from a known cross section to the one wanted is halved at most when Newton does not converge
/// from the predictor. After 10 halvings the step is a thousandth of the way: so close that the predictor of first
/// order is off by a millionth of it, well inside the basin of Newton wherever the cross section varies smoothly;
/// failing there means that the cross section ends. The same depth bounds the bisection for the place where it ends,
/// which therefore lies within a thousandth of a chunk.
pub const BLEND_MARCH_HALVINGS: usize = 10;

/// The residual a badly conditioned cross section is corrected to, as far as the rounding of the supports allows, in
/// mm: a thousandth of [`CORRECTOR_TARGET`]. Two systems need it, in which that target leaves the exact cross sections
/// scattered by more than [`pm_numerics::FIT_ACCURACY`], so that a fit through them stalls:
/// - a surface that runs out, conditioned like the inverse of the opening, where the opening is about a hundredth, as
///   beside the end of the fit (a blend of r = 20 on two tubes of 7.25 mm stalled on its last span at 8 · 10⁻⁶ mm);
/// - a ball that rolls along a curve, whose foot turns up to R / ρ times as fast as the ball moves, with ρ the distance
///   of the contact curve from the centre of curvature of the curve (a round of r = 13.82 over a hole of r = 10.65,
///   0.03 from its axis, stalled at 2 · 10⁻⁶ mm after 319 spans, and needs 170 with this target).
///
/// A Newton step more costs little: Newton converges quadratically there.
pub(super) const CONDITIONED_CORRECTOR_TARGET: f64 = CORRECTOR_TARGET / 1000.0;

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
    fn system(&self, u: f64, x: &[f64; 4], r: [f64; 3]) -> Option<([f64; 4], [[f64; 4]; 4], [f64; 4], Vec3)> {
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
        // Beside a run-out, and on a ball that rolls along a curve, the system is badly conditioned, which multiplies
        // what is left of the residual in the solution. Where the rounding of the supports allows no less, the solution
        // above stands.
        let badly_conditioned = matches!(self.definition.start(), BlendStart::RunOuts(_))
            || matches!(self.definition.left(), BlendSupport::Curve(_))
            || matches!(self.definition.right(), BlendSupport::Curve(_));
        let x = if badly_conditioned {
            Newton::solve(
                |x: &[f64; 4]| match self.system(u, x, r) {
                    Some((value, jacobian, _, _)) => (value, jacobian),
                    None => ([f64::NAN; 4], [[0.0; 4]; 4]),
                },
                x,
                lower,
                upper,
                CONDITIONED_CORRECTOR_TARGET,
            )
            .unwrap_or(x)
        } else {
            x
        };
        let on_sheet = |side: usize| {
            let near = Vec2::new(start[2 * side], start[2 * side + 1]);
            self.support_unrolled(side, Vec2::new(x[2 * side], x[2 * side + 1]), near)
        };
        let (a, b) = (on_sheet(0), on_sheet(1));
        let x = [a.x, a.y, b.x, b.y];
        let (_, jacobian, partial, ball) = self.system(u, &x, r).ok_or(SolveError::Singular)?;
        let rate = solve_small(jacobian, partial.map(|p| -p)).ok_or(SolveError::Singular)?;
        let a = self.support_point(0, x[0], x[1]).ok_or(SolveError::Singular)?;
        let b = self.support_point(1, x[2], x[3]).ok_or(SolveError::Singular)?;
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

    /// The cross section at u marched from the known one `from`: Newton from the predictor x + dx/du · Δu; where it
    /// does not converge, or finds another ball ([`Self::follows`]), first to the middle and from there on, at most
    /// [`BLEND_MARCH_HALVINGS`] times halved.
    pub(crate) fn march(&self, from: &SectionSolution, u: f64, depth: usize) -> Result<SectionSolution, SolveError> {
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
        let solved = self.solve(u, predicted).and_then(|s| {
            if self.follows(from, &s) && (!(runs_out || on_a_curve) || self.cross_section(&s).is_ok()) {
                Ok(s)
            } else {
                Err(SolveError::NotConverged)
            }
        });
        match solved {
            Ok(s) => Ok(s),
            Err(error) if depth >= BLEND_MARCH_HALVINGS => Err(error),
            Err(_) => {
                let middle = self.march(from, from.u + du / 2.0, depth + 1)?;
                self.march(&middle, u, depth + 1)
            }
        }
    }

    /// Whether `to` is the cross section the march from `from` leads to: Newton moved its ball from the predictor by no
    /// more than the predictor moved it from `from`, within the linear resolution, and its parameters on periodic
    /// supports lie on the sheet of `from` as well as of the predictor.
    ///
    /// Why: the balls along an edge are one branch among all balls that touch both supports, and a predictor over a
    /// long step can lie nearer to another. The round of the edge of a spindle cut by a revolved arc, whose span of
    /// 0.64 in u has its first samples of the fit marched from its start, found a ball 80 to 100 mm off the branch for
    /// r = 12, though every step of 1/64 of the span stays on it. A fit through such a point does not converge at that
    /// place, and the round failed as too big at the end of its edge, with a cross section everywhere along it.
    /// Rejected: a limit on the step in u, which knows no length of the branch; asking only that a cross section
    /// exists, which that other ball passes; the corrector measured against a length, which depends on the model, where
    /// this rule says that Newton has to correct a predictor, not replace it.
    ///
    /// The sheet: the same ball lies a period off in the parameters of a periodic support where the predictor
    /// overshoots, as it does from a place where the parameters move fast. At r = 20 of the same round the rate at the
    /// start of the span led the predictor 2π off; the fit of the cross sections measures the circles, not the
    /// parameters, and so carried contact points up to 203 mm off, from which the exact cross section of the surface
    /// found other balls. Where the sheets of the start and of the predictor differ, the step is too long to tell.
    ///
    /// # Cost
    /// O(1), and the representative of a parameter per periodic support.
    pub(crate) fn follows(&self, from: &SectionSolution, to: &SectionSolution) -> bool {
        let step = from.ball_rate * (to.u - from.u);
        let corrected = (to.ball - from.ball - step).length();
        let on_branch = match compare_with_tolerance(corrected, step.length(), LINEAR_RESOLUTION) {
            Comparison::Less | Comparison::Within => true,
            Comparison::Greater => false,
        };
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
