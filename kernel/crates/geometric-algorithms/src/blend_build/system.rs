//! The system of the cross section of a blend and its Newton: the radius along the edge, the values and the Jacobian of
//! the four equations, the solve from a neighbouring cross section with the predictor of the implicit function
//! theorem, the march with a step control by the turn of the ball, the first cross section by continuation in the
//! radius, and the second order of the solution.

use std::cell::{Cell, Ref, RefCell};
use std::cmp::Ordering;
use std::f64::consts::TAU;
use std::sync::Arc;

use pm_geometry::{
    BallSize, BlendRunOuts, BlendSection, BlendStart, BlendSupport, DRAWN_CHORDS, Law, RunOutStart, SectionProfile,
    SectionSolution,
};
use pm_numerics::{
    ANGULAR_RESOLUTION, Box2, CORRECTOR_TARGET, Comparison, GN_MAX_SHRINKS, LINEAR_RESOLUTION, NEWTON_MAX_STEPS,
    Newton, SolveError, TracedPoints, TracedPolyline, Vec2, Vec3, clamp_exact, classify, compare_exact,
    compare_with_tolerance, larger_exact, part_bounds, same_parameter, smaller_exact, solve_small,
};
use pm_trace::{Counter, Module, Tagged, Trace, TraceValue};

use super::Build;
use super::run_out::RUN_OUT_CORRECTOR_TARGET;
use super::support::{Orientation, SupportPoint};
use crate::march::{MARCH_MAX_ANGLE, MARCH_TARGET_ANGLE};

/// How often a range is halved at most to find a place: the bisection for the place where the cross sections end, which
/// therefore lies within a thousandth (2⁻¹⁰) of a chunk, the ends tried where the fit of a chunk fails, the doubling
/// steps of the radius towards the first cross section, and the step of a march halved because no solution follows
/// ([`Build::march`]), down to a thousandth of its way. After 10 halvings the step of the radius is a thousandth of it:
/// so close that the predictor of first order is off by a millionth of it, well inside the basin of Newton wherever the
/// cross section varies smoothly.
pub const BLEND_MARCH_HALVINGS: usize = 10;

/// Most attempts of a step of one march ([`Build::march`]), those refused included: 2¹⁰, as many steps as the halving
/// of the whole way over [`BLEND_MARCH_HALVINGS`] levels allows. A step turns the ball by about
/// [`MARCH_TARGET_ANGLE`], so a whole turn of the ball takes some 63 steps; a slow march, such as along the chord of a
/// chamfer that meets a cylinder in a slow line, takes some hundreds of attempts. A march that has not arrived after
/// them fails, so that a march costs at most this many Newton solves, also where its steps shrink without end towards a
/// fold of the path of the ball.
pub const BLEND_MARCH_STEPS: usize = 1 << BLEND_MARCH_HALVINGS;

/// The first scale of the radius in a continuation from radius 0 ([`Build::grown`]), and its shortest step: 2⁻ᴷ, K
/// halvings ([`BLEND_MARCH_HALVINGS`]).
pub(super) const FIRST_SCALE: f64 = 1.0 / BLEND_MARCH_STEPS as f64;

/// Why a step of a march ([`marched`]) was refused.
pub(crate) enum Refused {
    /// Newton found a solution, but what it carries (the ball of a cross section, a contact) turned, or Newton moved it
    /// from the predictor, further than a step may ([`refusal`]): the factor of the step at the aim of the march, below
    /// 1.
    TooLong(f64),
    /// No solution that follows: the error of Newton, or [`SolveError::NotConverged`] where its solution lies on
    /// another sheet or side of a support, or has no cross section where the march needs one.
    Failed(SolveError),
}

/// A march that ended before its aim. The location is an interval on
/// the guide or a signed step from a centre in model space. The marcher
/// supplies the first failed correction and the final extent separately.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Stopped<I = (f64, f64)> {
    /// Error of the correction or step control.
    pub(super) error: SolveError,
    /// The failed step in the marcher's coordinates.
    pub(super) interval: I,
    /// True if the minimum step was reached before the attempt budget ran out.
    pub(super) settled: bool,
}

impl<I> Stopped<I> {
    /// Preserve the first rejected calculation over all step reductions.
    /// Where only step control failed, report the unresolved step itself.
    pub(super) fn new(first: Option<(I, SolveError)>, unresolved: I, settled: bool) -> Self {
        let (interval, error) = first.unwrap_or((unresolved, SolveError::NotConverged));
        Self {
            error,
            interval,
            settled,
        }
    }
}

impl Stopped {
    /// Evidence of this march, before a search for the extent of the available sections.
    pub(super) fn rejection(self) -> pm_geometry::SectionRejection {
        pm_geometry::SectionRejection::March {
            from: self.interval.0,
            to: self.interval.1,
            error: self.error,
            settled: self.settled,
        }
    }
}

/// The centres of the balls on both supports at the unknowns of a cross section, and the derivatives of their
/// difference by the unknowns ([`Build::offsets`]): the first three equations of every system of a cross section.
///
/// Invariant: `centres` and `columns` are those of `a` and `b` at the radius they were made for. Established by
/// [`Build::offsets`].
#[derive(Clone, Copy)]
pub(super) struct Offsets {
    /// The left support at its contact point.
    pub(super) a: SupportPoint,
    /// The right support at its contact point.
    pub(super) b: SupportPoint,
    /// The centre of the ball from the left support and from the right one.
    pub(super) centres: [Vec3; 2],
    /// The derivatives of the difference of both centres by (u, v) of the left and of the right support.
    pub(super) columns: [Vec3; 4],
}

/// The plane of the cross sections at one u: the point E of the course there, its derivative E′ by u, its unit
/// tangent T = E′ / |E′| and T′; what the fourth equation of the system of a cross section reads of the course, the
/// same for every unknown at that u.
///
/// Invariant: the four values are those of one course at one u. Established by [`Build::section_plane`].
#[derive(Clone, Copy)]
pub(super) struct SectionPlane {
    pub(super) point: Vec3,
    pub(super) rate: Vec3,
    pub(super) tangent: Vec3,
    pub(super) tangent_rate: Vec3,
}

/// The motion of a cross section per radius at a fixed u ([`Build::radius_response`]): of its unknowns, of its contact
/// points and of the centre of its ball, what a width changes with its radius.
///
/// Invariant: all three are those of one solution. Established by [`Build::radius_response`].
#[derive(Clone, Copy)]
struct RadiusResponse {
    x: [f64; 4],
    contacts: [Vec3; 2],
    ball: Vec3,
}

/// The system of a cross section evaluated at one x ([`Build::system_in`]): the offsets of the balls there, the
/// values, the Jacobian and the partial derivative by u at fixed x.
///
/// Invariant: all of them are those of one x, one u and one radius. Established by [`Build::system_in`].
#[derive(Clone, Copy)]
pub(super) struct Evaluation {
    offsets: Offsets,
    value: [f64; 4],
    jacobian: [[f64; 4]; 4],
    partial: [f64; 4],
}

impl Offsets {
    /// The values and the Jacobian of the system of a cross section whose fourth equation holds the centre from the
    /// left support in the plane through `point` perpendicular to the unit vector `normal`: both centres agree, and
    /// (C_A − point) · normal = 0.
    ///
    /// # Cost
    /// O(1).
    pub(super) fn equations(&self, point: Vec3, normal: Vec3) -> ([f64; 4], [[f64; 4]; 4]) {
        let row = [self.columns[0].dot(normal), self.columns[1].dot(normal), 0.0, 0.0];
        self.closed_by((self.centres[0] - point).dot(normal), row)
    }

    /// The equations of the ball whose contact point on the support `side`, instead of its centre, lies in the plane
    /// through `point` with the normal `normal`: values and Jacobian. They stay regular where the centre stands still
    /// while the contact point moves on, at a centre of curvature of that support.
    pub(super) fn equations_at_contact(&self, side: usize, point: Vec3, normal: Vec3) -> ([f64; 4], [[f64; 4]; 4]) {
        let support = [self.a, self.b][side];
        let mut row = [0.0; 4];
        row[2 * side] = support.su.dot(normal);
        row[2 * side + 1] = support.sv.dot(normal);
        self.closed_by((support.point - point).dot(normal), row)
    }

    /// The three equations that both centres are one, with a fourth of the value `value` and the derivatives `row`.
    fn closed_by(&self, value: f64, row: [f64; 4]) -> ([f64; 4], [[f64; 4]; 4]) {
        let d = self.centres[0] - self.centres[1];
        let mut jacobian = [[0.0; 4]; 4];
        for (k, row) in jacobian.iter_mut().take(3).enumerate() {
            *row = self.columns.map(|c| c.component(k));
        }
        jacobian[3] = row;
        ([d.x, d.y, d.z, value], jacobian)
    }
}

impl Build<'_> {
    /// The radius at u and its first two derivatives by u: the course at the fraction f = s(u) / L of the arc length
    /// of the edge from t0, r′ = law′(f) · |E′| / L and r″ = law″(f) · (|E′| / L)² + law′(f) · (T · E″) / L, with the
    /// speed of the edge and its change, all from [`Curve::arc_length_from`] ([`Law::derivative`],
    /// [`Law::second_derivative`]). A constant course gives r′ = r″ = 0 exactly.
    ///
    /// # Errors
    /// Those of the arc length of the edge.
    ///
    /// # Cost
    /// O(1) for a constant course; one arc length from t0 otherwise.
    pub(super) fn radius(&self, u: f64) -> Result<[f64; 3], SolveError> {
        let section = self.definition.section();
        let law = match section.as_ref() {
            BlendSection::Ball { .. } => section
                .ball_radius()
                .expect("a ball whose size is no width has a radius ([`BlendDefinition::new`])"),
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
            BlendSection::EdgeChord(chord) => return Ok([chord.lever(), 0.0, 0.0]),
        };
        self.course_at(law, u)
    }

    /// The width of a ball whose contact points lie the course of a width apart ([`BallSize::Width`]) at u, with its
    /// first two derivatives by u as [`Self::radius`] takes those of a radius ([`Self::course_at`]); empty for every
    /// other section.
    ///
    /// # Errors
    /// Those of the arc length of the edge.
    ///
    /// # Cost
    /// O(1) for a constant course; one arc length from t0 otherwise.
    pub(super) fn width(&self, u: f64) -> Result<Option<[f64; 3]>, SolveError> {
        match self.definition.section().ball_size() {
            Some(BallSize::Width(law)) => self.course_at(law, u).map(Some),
            Some(BallSize::Radius(_)) | None => Ok(None),
        }
    }

    /// The course `law` of a size at u and its first two derivatives by u: the course at the fraction f = s(u) / L of
    /// the arc length of the edge from t0, f′ = |E′| / L and f″ = (T · E″) / L, so value′ = law′(f) · f′ and
    /// value″ = law″(f) · f′² + law′(f) · f″, with the speed of the edge and its change from
    /// [`Curve::arc_length_from`] ([`Law::derivative`], [`Law::second_derivative`]). A constant course gives
    /// value′ = value″ = 0 exactly.
    ///
    /// # Errors
    /// Those of the arc length of the Edge. A varying course with zero
    /// recorded length returns [`SolveError::Singular`]. A size at or
    /// below linear resolution returns [`SolveError::NotConverged`].
    ///
    /// # Cost
    /// O(1) for a constant course; one arc length from t0 otherwise.
    fn course_at(&self, law: &Law, u: f64) -> Result<[f64; 3], SolveError> {
        let size = if law.is_constant() {
            [law.at(0.0), 0.0, 0.0]
        } else {
            let length = self.data.length();
            if compare_exact(
                length,
                0.0,
                "zero as the stored divisor cannot define a fraction of travel",
            ) == Ordering::Equal
            {
                return Err(SolveError::Singular);
            }
            let [s, speed, speed_rate, _] = self.edge_course().arc_length_from(self.definition.t0(), u, 2)?;
            let (f, rate) = (s / length, speed / length);
            let (slope, bend) = (law.derivative(f), law.second_derivative(f));
            [
                law.at(f),
                slope * rate,
                bend * (rate * rate) + slope * speed_rate / length,
            ]
        };
        // Continuing the polynomial beyond a control can take either
        // size through zero. A regular ball requires a positive size.
        match classify(size[0], LINEAR_RESOLUTION) {
            Comparison::Less | Comparison::Within => Err(SolveError::NotConverged),
            Comparison::Greater => Ok(size),
        }
    }

    /// The centres of the balls of radius `r` on both supports at the unknowns x, with the derivatives of their
    /// difference by x: the centre on support A is C_A = S_A + σ_A·r·n_A, and the columns of C_A − C_B by (u_A, v_A,
    /// u_B, v_B) are S_u + σr·n_u, S_v + σr·n_v of A and the negated ones of B. Empty at a pole of a support.
    ///
    /// # Cost
    /// The derivatives of both supports up to the second order.
    pub(super) fn offsets(&self, x: &[f64; 4], r: f64) -> Option<Offsets> {
        self.offsets_in(x, r, &Orientation::default())
    }

    /// [`Self::offsets`] with the supports oriented as the other places of one solve ([`Orientation`]).
    ///
    /// # Cost
    /// As for [`Self::offsets`], without the normals of the supports where `orientation` has them.
    pub(super) fn offsets_in(&self, x: &[f64; 4], r: f64, orientation: &Orientation) -> Option<Offsets> {
        let a = self.support_point_in(0, x[0], x[1], orientation)?;
        let b = self.support_point_in(1, x[2], x[3], orientation)?;
        let (sa, sb) = (self.sigma(0) * r, self.sigma(1) * r);
        let centres = [a.point + a.normal * sa, b.point + b.normal * sb];
        let columns = [
            a.su + a.nu * sa,
            a.sv + a.nv * sa,
            -(b.su + b.nu * sb),
            -(b.sv + b.nv * sb),
        ];
        Some(Offsets { a, b, centres, columns })
    }

    /// The plane of the cross sections at u ([`SectionPlane`]).
    ///
    /// # Cost
    /// The derivatives of the course up to the second order.
    pub(super) fn section_plane(&self, u: f64) -> SectionPlane {
        let ed = self.course().derivatives(u, 2);
        let speed = ed.at(1).length();
        let tangent = ed.at(1) * (1.0 / speed);
        let tangent_rate = (ed.at(2) - tangent * tangent.dot(ed.at(2))) * (1.0 / speed);
        SectionPlane {
            point: ed.at(0),
            rate: ed.at(1),
            tangent,
            tangent_rate,
        }
    }

    /// The system of the cross section in `plane` for the unknowns x and the radius r with its derivatives by u: see
    /// [`Self::system`]. Empty at a pole of a support.
    ///
    /// # Cost
    /// The derivatives of both supports up to the second order.
    pub(super) fn system_in(
        &self,
        plane: &SectionPlane,
        x: &[f64; 4],
        r: [f64; 3],
        orientation: &Orientation,
    ) -> Option<Evaluation> {
        let o = self.offsets_in(x, r[0], orientation)?;
        let (value, jacobian) = o.equations(plane.point, plane.tangent);
        let ball_by_u = o.a.normal * (self.sigma(0) * r[1]);
        let du = ball_by_u - o.b.normal * (self.sigma(1) * r[1]);
        let partial = [
            du.x,
            du.y,
            du.z,
            ball_by_u.dot(plane.tangent) - plane.rate.dot(plane.tangent)
                + (o.centres[0] - plane.point).dot(plane.tangent_rate),
        ];
        Some(Evaluation {
            offsets: o,
            value,
            jacobian,
            partial,
        })
    }

    /// The system of the cross section at u for the unknowns x: values and Jacobian, and with them the centre of the
    /// ball, its partial derivative by u at fixed x, and the contact points. Empty at a pole of a support.
    ///
    /// # Cost
    /// The derivatives of the course and of both supports up to the second order; for many x at one u,
    /// [`Self::section_plane`] once and [`Self::system_in`] per x.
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
        let e = self.system_in(&self.section_plane(u), x, r, &Orientation::default())?;
        Some((e.value, e.jacobian, e.partial, e.offsets.centres[0]))
    }

    /// Newton on the unknowns from `x0` to the residual `target`, for the equations `equations` (empty at a pole of a
    /// support): the start clamped into `bounds`, the bounds about it ([`Self::bounds`]), within which Newton stays.
    /// The solution as Newton leaves it, its parameters on a periodic support not yet unrolled ([`Self::on_sheet`]),
    /// and the clamped start.
    ///
    /// # Preconditions
    /// `bounds` are the lower and the upper bounds of the unknowns about `x0`, lower ≤ upper.
    ///
    /// # Errors
    /// That of Newton.
    ///
    /// # Cost
    /// One evaluation of `equations` per iteration of Newton.
    pub(super) fn newton<const N: usize>(
        &self,
        x0: [f64; N],
        (lower, upper): ([f64; N], [f64; N]),
        equations: impl Fn(&[f64; N]) -> Option<([f64; N], [[f64; N]; N])>,
        target: f64,
    ) -> Result<([f64; N], [f64; N]), SolveError> {
        let start = Self::held(x0, (lower, upper));
        let x = Newton::solve(
            |x: &[f64; N]| equations(x).unwrap_or(([f64::NAN; N], [[0.0; N]; N])),
            start,
            lower,
            upper,
            target,
        )?;
        Ok((x, start))
    }

    /// The start `x0` of a solve held to the bounds of its unknowns ([`Self::bounds`]): a start predicted from a
    /// neighbouring cross section can lie beyond the end of the data of a support, where nothing can be evaluated.
    ///
    /// # Cost
    /// O(1).
    pub(super) fn held<const N: usize>(x0: [f64; N], (lower, upper): ([f64; N], [f64; N])) -> [f64; N] {
        std::array::from_fn(|i| {
            clamp_exact(
                x0[i],
                lower[i],
                upper[i],
                "a start value clamped into the bounds of Newton, whose ends are the bounds",
            )
        })
    }

    /// The unknowns `x` with the parameters on each support as the representatives next to those of `near`
    /// ([`Self::support_unrolled`]): a solution on the sheet of its start.
    ///
    /// # Cost
    /// The representative of a parameter per periodic support.
    pub(super) fn on_sheet(&self, x: [f64; 4], near: [f64; 4]) -> [f64; 4] {
        let unrolled = |side: usize| {
            let at = |x: &[f64; 4]| Vec2::new(x[2 * side], x[2 * side + 1]);
            self.support_unrolled(side, at(&x), at(&near))
        };
        let (a, b) = (unrolled(0), unrolled(1));
        [a.x, a.y, b.x, b.y]
    }

    /// The bounds of the unknowns for a Newton from x: where each support by a surface ends near its contact point
    /// ([`Surface::search_bounds`]), unbounded elsewhere; s on a support by a curve within its window about the start
    /// ([`CurveSupport::window`]: the reach of the curve, continued beyond the end of its data where it is), the angle
    /// about it unbounded.
    ///
    /// A cross section is solved from a neighbouring one, so its contact points lie near the start, and an end of a
    /// support beyond the window binds no such Newton.
    pub(crate) fn bounds(&self, x: &[f64; 4]) -> ([f64; 4], [f64; 4]) {
        let [(a, b), (c, d)] = [0, 1].map(|side| self.bounds_on(side, Vec2::new(x[2 * side], x[2 * side + 1])));
        ([a[0], a[1], c[0], c[1]], [b[0], b[1], d[0], d[1]])
    }

    /// The bounds of the parameters of the contact point on the support `side` for a Newton from `place`
    /// ([`Self::bounds`]).
    pub(super) fn bounds_on(&self, side: usize, place: Vec2) -> ([f64; 2], [f64; 2]) {
        let near = match self.definition.support_at(side) {
            BlendSupport::Surface(s, _) => s.search_bounds(place),
            BlendSupport::Curve(c) => {
                let window = c.window(place.x);
                Box2::new(
                    Vec2::new(window.lo(), f64::NEG_INFINITY),
                    Vec2::new(window.hi(), f64::INFINITY),
                )
            }
        };
        ([near.min.x, near.min.y], [near.max.x, near.max.y])
    }

    /// The cross section at u solved from the start x0, with its derivatives. Its parameters on a periodic support are
    /// the representatives next to the start ([`SurfaceEval::unrolled`]): the solution lies on the sheet of its start.
    ///
    /// Newton is unbounded in a periodic direction of a support, and where the contact point turns fast about the pole
    /// of a support it can converge to the right ball a period off. Taking the representatives next to the start keeps
    /// neighbouring cross sections on one sheet, so that a fit through them carries contact points next to each other;
    /// its deviation measures only the circles, not the parameters. Whoever creates a periodic parameter picks the
    /// representative next to the one before.
    ///
    /// At a run-out it is the limit, and beside one whose cross sections the blend models the modelled one
    /// ([`Self::beside_run_out`]).
    pub(crate) fn solve(&self, u: f64, x0: [f64; 4]) -> Result<SectionSolution, SolveError> {
        if let Some(limit) = self.run_out_at(u) {
            return Ok(limit.solution);
        }
        if let Some(model) = self.beside_run_out(u) {
            return Ok(self.modelled(model, u, x0)?.0);
        }
        if let Some(chord) = self.definition.section().edge_chord() {
            return self.solve_edge_chord(u, x0, chord);
        }
        match self.width(u)? {
            Some(width) => self.solve_width(u, x0, width),
            None => Ok(self.solve_at_radius(u, x0, self.radius(u)?)?.0),
        }
    }

    /// The cross section at u of the ball of the radius `r` (with its first two derivatives by u) solved from the
    /// start x0, with its derivatives, and the evaluation of the system at the solution: what [`Self::solve`] gives for
    /// a section of a radius, and each step of the solve of a width ([`Self::solve_width`]).
    ///
    /// # Errors
    /// As for [`Self::solve`].
    ///
    /// # Cost
    /// A Newton solve of the system of four unknowns.
    fn solve_at_radius(&self, u: f64, x0: [f64; 4], r: [f64; 3]) -> Result<(SectionSolution, Evaluation), SolveError> {
        Trace::count(Counter::BlendSections, 1);
        let plane = self.section_plane(u);
        let orientation = Orientation::default();
        let (x, at) = self.settled(
            x0,
            |x| self.system_in(&plane, x, r, &orientation),
            |at| (at.value, at.jacobian),
            |at| {
                let target = Self::conditioned_target(&at.jacobian, &at.offsets.a, &at.offsets.b)?;
                // Beside a run-out the rates of the cross sections are extrapolated to the end, and they need the
                // residual of the run-out ([`RUN_OUT_CORRECTOR_TARGET`]), which the accuracy of the point does not ask
                // for.
                Ok(if matches!(self.definition.start(), BlendStart::RunOuts(_)) {
                    smaller_exact(
                        target,
                        RUN_OUT_CORRECTOR_TARGET,
                        "two targets of one solve, the smaller of which both meet; a tie is either",
                    )
                } else {
                    target
                })
            },
        )?;
        let Offsets { a, b, centres, .. } = at.offsets;
        let ball = centres[0];
        let rate = solve_small(at.jacobian, at.partial.map(|p| -p)).ok_or(SolveError::Singular)?;
        let sa = self.sigma(0) * r[0];
        let ball_rate = (a.su + a.nu * sa) * rate[0] + (a.sv + a.nv * sa) * rate[1] + a.normal * (self.sigma(0) * r[1]);
        let solution = SectionSolution {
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
        };
        Ok((solution, at))
    }

    /// The unknowns of one cross section from the start `x0`, on the sheet of the start ([`Self::on_sheet`]), with the
    /// evaluation of its system there: Newton to the target of the corrector and on to the residual that `target` asks
    /// for at the unknowns found. A residual of the target leaves the solution off by the target times the
    /// amplification of the system: where that exceeds the accuracy of the point ([`Self::conditioned_target`]), the
    /// solve goes on to the residual that keeps the point within it, as far as the rounding of the supports allows.
    ///
    /// # Parameters
    /// - `evaluate`: the system at the unknowns; empty at a pole of a support.
    /// - `equations`: the values and the Jacobian of an evaluation.
    /// - `target`: the residual the solve goes on to from an evaluation.
    ///
    /// # Errors
    /// That of Newton; [`SolveError::Singular`] where the system has no evaluation at the solution; that of `target`.
    ///
    /// # Cost
    /// One evaluation of the system per iteration of Newton.
    pub(super) fn settled<E: Copy>(
        &self,
        x0: [f64; 4],
        evaluate: impl Fn(&[f64; 4]) -> Option<E>,
        equations: impl Fn(&E) -> ([f64; 4], [[f64; 4]; 4]),
        target: impl Fn(&E) -> Result<f64, SolveError>,
    ) -> Result<([f64; 4], E), SolveError> {
        // The system with its last evaluation kept: a Newton ends at the unknowns it evaluated last, where what follows
        // reads the system again.
        // It is lent, not handed out: the iterations of Newton read only its values and Jacobian.
        let last: RefCell<Option<([u64; 4], Option<E>)>> = RefCell::new(None);
        let kept = |x: &[f64; 4]| -> Ref<'_, Option<E>> {
            let bits = x.map(f64::to_bits);
            if !matches!(&*last.borrow(), Some((at, _)) if *at == bits) {
                *last.borrow_mut() = Some((bits, evaluate(x)));
            }
            Ref::map(last.borrow(), |kept| &kept.as_ref().expect("kept just above").1)
        };
        let system = |x: &[f64; 4]| kept(x).as_ref().map(&equations);
        let (lower, upper) = self.bounds(&x0);
        let (x, start) = self.newton(x0, (lower, upper), system, CORRECTOR_TARGET)?;
        let found = (*kept(&x)).ok_or(SolveError::Singular)?;
        let target = target(&found)?;
        let corrected = Newton::solve_from(
            |x: &[f64; 4]| system(x).unwrap_or(([f64::NAN; 4], [[0.0; 4]; 4])),
            equations(&found),
            x,
            lower,
            upper,
            target,
        )
        .unwrap_or(x);
        let solved = self.on_sheet(corrected, start);
        // The evaluation above serves where the solution kept its place.
        let same = solved.iter().zip(&x).all(|(p, q)| p.to_bits() == q.to_bits());
        let at = if same {
            found
        } else {
            (*kept(&solved)).ok_or(SolveError::Singular)?
        };
        Ok((solved, at))
    }

    /// The motion of the cross section of the solution `s` (evaluated as `at`) per radius at fixed u: dx/dr =
    /// −F_x⁻¹ F_r with F_r the derivative of the system by the radius, σ_A n_A − σ_B n_B for the centres and
    /// σ_A n_A · T for the plane, and with it the motion of the contact points A_r, B_r and of the centre of the ball
    /// C_r = K_A · x_A,r + σ_A n_A ([`RadiusResponse`]).
    ///
    /// # Errors
    /// [`SolveError::Singular`] where the Jacobian has no inverse.
    ///
    /// # Cost
    /// The tangent of the course at u and one solve of four unknowns.
    fn radius_response(&self, s: &SectionSolution, at: &Evaluation) -> Result<RadiusResponse, SolveError> {
        let Offsets { a, b, .. } = at.offsets;
        let (sa, sb) = (self.sigma(0), self.sigma(1));
        let tangent = self.section_plane(s.u).tangent;
        let centres = a.normal * sa - b.normal * sb;
        let by_radius = [centres.x, centres.y, centres.z, a.normal.dot(tangent) * sa];
        let x = solve_small(at.jacobian, by_radius.map(|p| -p)).ok_or(SolveError::Singular)?;
        let r = s.radius;
        Ok(RadiusResponse {
            x,
            contacts: [a.su * x[0] + a.sv * x[1], b.su * x[2] + b.sv * x[3]],
            ball: (a.su + a.nu * (sa * r)) * x[0] + (a.sv + a.nv * (sa * r)) * x[1] + a.normal * sa,
        })
    }

    /// The radius of the ball whose contact points lie `width` apart between two planes with the normals of the
    /// supports at the unknowns x: the contact points lie at C − σ_A r n_A and C − σ_B r n_B, so they lie
    /// r · |σ_A n_A − σ_B n_B| apart, and r = w / |σ_A n_A − σ_B n_B| ([`pm_geometry::BallSize::radius_of_width`] in
    /// vector form). Where the supports are not planes, the start of the solve of a width ([`Self::solve_width`]).
    ///
    /// # Errors
    /// [`SolveError::Singular`] at a pole of a support; [`SolveError::NotConverged`] where the normals do not turn by
    /// more than the angular resolution: the supports are tangent there and no ball of the width touches both.
    ///
    /// # Cost
    /// The first derivatives of both supports.
    fn planar_radius(&self, x: &[f64; 4], width: f64) -> Result<f64, SolveError> {
        let normal = |side: usize| {
            self.support_point(side, x[2 * side], x[2 * side + 1])
                .map(|p| p.normal * self.sigma(side))
                .ok_or(SolveError::Singular)
        };
        let turn = (normal(0)? - normal(1)?).length();
        match classify(turn, ANGULAR_RESOLUTION) {
            Comparison::Greater => Ok(width / turn),
            Comparison::Less | Comparison::Within => Err(SolveError::NotConverged),
        }
    }

    /// The cross section at u of a width ([`BallSize::Width`]) of the value and derivatives `width` from the start x0:
    /// the ball whose contact points lie the width apart. Newton on its radius r for g(r) = |A(r) − B(r)| − w, each
    /// step a solve of the system of that radius ([`Self::solve_at_radius`]) from the unknowns of the step before,
    /// with g′(r) = ĝ · (A_r − B_r) ([`Self::radius_response`]), started from the radius of the planar wedge of the
    /// normals at x0 ([`Self::planar_radius`]) to the target of the corrector, a length. Then the rate of the radius
    /// from g′(u) = w′: r′ = (w′ − ĝ · (A_u − B_u)) / (ĝ · (A_r − B_r)) with the motion A_u, B_u of the contact points
    /// at the fixed radius, and the rates of the solution moved by r′ times the response to the radius; the second
    /// derivative of the radius comes with the second order of the solution ([`Self::width_acceleration`]).
    ///
    /// A radius whose system has no solve is no iterate ([`Newton::solve_held`]): the step to it is shrunk.
    ///
    /// # Errors
    /// Those of the planar radius and of the solve at it; [`SolveError::NotConverged`] where Newton on the radius does
    /// not converge, the radius ends within the linear resolution of 0, or the contact points coincide;
    /// [`SolveError::Singular`] where the width does not change with the radius (ĝ · (A_r − B_r) = 0).
    ///
    /// # Cost
    /// A few solves of the system of four unknowns, each a Newton warm started from the one before, and a solve of
    /// four unknowns per step for the response to the radius.
    fn solve_width(&self, u: f64, x0: [f64; 4], width: [f64; 3]) -> Result<SectionSolution, SolveError> {
        let x0 = Self::held(x0, self.bounds(&x0));
        let start = RefCell::new(x0);
        let at_radius = |r: f64| -> Result<(SectionSolution, RadiusResponse, f64, f64), SolveError> {
            let (s, at) = self.solve_at_radius(u, *start.borrow(), [r, 0.0, 0.0])?;
            *start.borrow_mut() = s.x;
            let response = self.radius_response(&s, &at)?;
            let apart = s.contacts[0] - s.contacts[1];
            let along = apart.normalized().ok_or(SolveError::NotConverged)?;
            let slope = along.dot(response.contacts[0] - response.contacts[1]);
            Ok((s, response, apart.length() - width[0], slope))
        };
        let planar = self.planar_radius(&x0, width[0])?;
        // A radius whose system has no solve is no iterate: Newton shrinks the step to it, and where the start radius
        // has none, the failure of its solve is the failure of the width.
        let failure = Cell::new(None);
        let solved = Newton::solve_held(
            |r: &[f64; 1]| match at_radius(r[0]) {
                Ok((_, _, gap, slope)) => ([gap], [[slope]], true),
                Err(e) => {
                    failure.set(Some(e));
                    ([0.0], [[0.0]], false)
                }
            },
            [planar],
            ([0.0], [f64::INFINITY]),
            CORRECTOR_TARGET,
            (NEWTON_MAX_STEPS, GN_MAX_SHRINKS),
        );
        let [r] = match solved {
            Err(SolveError::Unheld) => {
                return Err(failure
                    .get()
                    .expect("a start that is not held is one whose solve failed"));
            }
            other => other?,
        };
        match classify(r, LINEAR_RESOLUTION) {
            Comparison::Greater => {}
            Comparison::Less | Comparison::Within => return Err(SolveError::NotConverged),
        }
        let (s, response, _, slope) = at_radius(r)?;
        if compare_exact(
            slope,
            0.0,
            "a rate of a width, zero only where the radius moves nothing",
        ) == Ordering::Equal
        {
            return Err(SolveError::Singular);
        }
        let along = (s.contacts[0] - s.contacts[1])
            .normalized()
            .ok_or(SolveError::NotConverged)?;
        let r1 = (width[1] - along.dot(s.contact_rates[0] - s.contact_rates[1])) / slope;
        Ok(SectionSolution {
            rate: std::array::from_fn(|i| s.rate[i] + response.x[i] * r1),
            ball_rate: s.ball_rate + response.ball * r1,
            radius_rate: r1,
            contact_rates: [
                s.contact_rates[0] + response.contacts[0] * r1,
                s.contact_rates[1] + response.contacts[1] * r1,
            ],
            ..s
        })
    }

    /// The second derivative of the radius of a width ([`BallSize::Width`]) along the solution `s`, from
    /// g″(u) = w″ for g = |D|, D = A − B: g″ = ĝ · D″ + (|D′|² − (ĝ · D′)²) / |D|, with D″ = D″₀ + (A_r − B_r) · r″,
    /// D″₀ the second derivative of the contact points at r″ = 0 (A″ = K_A · x″₀ + S_A″[x′_A, x′_A] from
    /// [`Self::accelerations`]) and x″ = x″₀ + x_r · r″ linear in it ([`Self::radius_response`]).
    ///
    /// # Preconditions
    /// The section is a width and `s` its solution ([`Self::solve_width`]).
    ///
    /// # Errors
    /// Those of [`Self::accelerations`] and of the response to the radius; [`SolveError::Singular`] where the width
    /// does not change with the radius.
    ///
    /// # Cost
    /// That of [`Self::accelerations`] and of the second derivatives of both supports, a solve of the system once more.
    pub(super) fn width_acceleration(&self, s: &SectionSolution) -> Result<f64, SolveError> {
        let width = self.width(s.u)?.expect("the section of a width has a width");
        let still = SectionSolution {
            radius_accel: 0.0,
            ..*s
        };
        let (accel, _) = self.accelerations(&still)?;
        let (_, at) = self.solve_at_radius(s.u, s.x, [s.radius, s.radius_rate, 0.0])?;
        let response = self.radius_response(s, &at)?;
        let contact_accel = |side: usize| -> Result<Vec3, SolveError> {
            let [uv, w] = s.on_support(side);
            let (point, bend) = self.support_bent(side, uv.x, uv.y).ok_or(SolveError::Singular)?;
            Ok(point.su * accel[2 * side] + point.sv * accel[2 * side + 1] + bend.along(&point, w, [0.0; 3]))
        };
        let d = s.contacts[0] - s.contacts[1];
        let d_rate = s.contact_rates[0] - s.contact_rates[1];
        let d_accel = contact_accel(0)? - contact_accel(1)?;
        let length = d.length();
        let along = d * (1.0 / length);
        let slope = along.dot(response.contacts[0] - response.contacts[1]);
        if compare_exact(
            slope,
            0.0,
            "a rate of a width, zero only where the radius moves nothing",
        ) == Ordering::Equal
        {
            return Err(SolveError::Singular);
        }
        let across = (d_rate.dot(d_rate) - along.dot(d_rate) * along.dot(d_rate)) / length;
        Ok((width[2] - across - along.dot(d_accel)) / slope)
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
    /// Newton from the predictor of the solution before ([`Self::predicted`]) and keeps the solution where it follows
    /// ([`Self::follows`]). The first step tries the whole way. After a step kept, the next is the one over which the
    /// ball would turn by [`MARCH_TARGET_ANGLE`] ([`aim_of`]), at most the rest of the way, and right after a step
    /// refused at most as long as the one kept; a step refused as too long for its turn is shortened likewise, at most
    /// halved; a step refused because Newton found no solution that follows is halved. The march fails where a step
    /// halved because no solution follows falls below a thousandth of the way ([`BLEND_MARCH_HALVINGS`]), where a step
    /// falls to the parameter resolution, and after [`BLEND_MARCH_STEPS`] attempts.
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
        self.march_trailed(from, u, None, None).map_err(|stopped| stopped.error)
    }

    /// [`Self::march`] that appends every solution it keeps to `trail` (the one at `u` included), and tells where it
    /// ends before `u` whether it has tried every step ([`Stopped`]); with `predicted`, the first attempt, over the
    /// whole way, starts Newton there and not at the predictor of `from` (the later ones, over shorter steps, do not:
    /// they are made where it failed).
    ///
    /// # Errors
    /// As for [`Self::march`], with the solutions kept so far in `trail`.
    ///
    /// # Cost
    /// As for [`Self::march`], and a copy of 240 bytes per step kept.
    pub(super) fn march_trailed(
        &self,
        from: &SectionSolution,
        u: f64,
        mut trail: Option<&mut Vec<SectionSolution>>,
        mut predicted: Option<[f64; 4]>,
    ) -> Result<SectionSolution, Stopped> {
        marched(
            *from,
            u,
            |s| s.u,
            |at, next| self.step(at, next, predicted.take()),
            |at, next| aim_of(self.ways(at, next)),
            |kept| {
                if let Some(trail) = trail.as_deref_mut() {
                    trail.push(*kept);
                }
            },
        )
    }

    /// The cross section at u solved from the predictor of `from` (or from `predicted`, where the caller knows a
    /// better one) where it follows `from` ([`Self::follows`]), and on a blend that runs out or rolls along a curve
    /// where it has a cross section.
    ///
    /// # Errors
    /// [`Refused::TooLong`] with the factor of the step at the aim ([`aim_of`]) where the solution is no
    /// continuation of `from` only because the ball turned, or Newton moved it, further than the step allows;
    /// [`Refused::Failed`] with the error of Newton, or [`SolveError::NotConverged`] where the solution does not follow
    /// otherwise or has no cross section where it needs one.
    fn step(&self, from: &SectionSolution, u: f64, predicted: Option<[f64; 4]>) -> Result<SectionSolution, Refused> {
        let predicted = predicted.unwrap_or_else(|| self.predicted(from, u));
        // Towards a run-out the two balls that touch both supports come together: the other one has no cross section,
        // since the contact points lie on the wrong sides of its shoulder, and a step that lands on it is too long.
        let runs_out = matches!(self.definition.start(), BlendStart::RunOuts(_));
        // A ball on a curve lies at the same distance from it on the far side of the curve too, the other solution of
        // the same contact point, and a long step can land there: on the round of r = 6 over a hole of r = 10.65 the
        // step over a whole span landed 6 above the top of the block, where no cross section stands.
        let on_a_curve = matches!(self.definition.left(), BlendSupport::Curve(_))
            || matches!(self.definition.right(), BlendSupport::Curve(_));
        let s = self.solve(u, predicted).map_err(Refused::Failed)?;
        if let Some(refused) = refusal(self.ways(from, &s)) {
            return Err(refused);
        }
        if self.follows(from, &s) && (!(runs_out || on_a_curve) || self.cross_section(&s).is_ok()) {
            Ok(s)
        } else {
            Err(Refused::Failed(SolveError::NotConverged))
        }
    }

    /// The start of the solve at u from the solution `from`: its unknowns moved on by their rates, x + dx/du · Δu; of a
    /// chord measured from its edge carried along with the edge ([`Self::carried_with_the_edge`]).
    ///
    /// # Cost
    /// O(1), for a chord measured from its edge the first derivatives of both supports.
    fn predicted(&self, from: &SectionSolution, u: f64) -> [f64; 4] {
        let linear = std::array::from_fn(|i| from.x[i] + from.rate[i] * (u - from.u));
        match self.definition.section().edge_chord() {
            Some(_) => self.carried_with_the_edge(from, u, linear),
            None => linear,
        }
    }

    /// The points of a cross section whose motion a march follows, each with its derivative by u: the centre of the
    /// ball, given twice; of a chord measured from its edge, which no ball fixes, both contact points.
    pub(super) fn moving_points(&self, s: &SectionSolution) -> [(Vec3, Vec3); 2] {
        match self.definition.section().edge_chord() {
            Some(_) => [0, 1].map(|side| (s.contacts[side], s.contact_rates[side])),
            None => [(s.ball, s.ball_rate); 2],
        }
    }

    /// The ways of the moving points ([`Self::moving_points`]) over the step from `from` to `to` ([`way_of`]), the way
    /// each is moved at least as long as that of the ball.
    ///
    /// A contact point of a chord measured from its edge stands still where the edge is curved with a radius as large
    /// as its distance from there, and runs back beyond. Its rate vanishes there, and no step is so short that the rate
    /// does not change by a large part of itself. It is the edge, whose point stands for the ball of such a chord, that
    /// goes on: a change of the rate that is small against its way tells no turn.
    fn ways(&self, from: &SectionSolution, to: &SectionSolution) -> [[f64; 3]; 2] {
        let (before, after) = (self.moving_points(from), self.moving_points(to));
        let du = to.u - from.u;
        let along = (from.ball_rate * du).length();
        [0, 1].map(|k| {
            let [moved, corrected, turned] = way_of(before[k], after[k], du);
            let moved = larger_exact(
                moved,
                along,
                "the ways of two points over one step, the larger of which measures it; a tie is either",
            );
            [moved, corrected, turned]
        })
    }

    /// Whether `to` is the cross section the march from `from` leads to: over the step the rate of the ball changed by
    /// at most [`MARCH_MAX_ANGLE`] of itself, Newton moved the ball from the predictor by at most as much, both measured
    /// as lengths over the step against the way the predictor moved the ball and within the linear resolution, and its
    /// parameters on periodic supports lie on the sheet of `from` as well as of the predictor.
    ///
    /// The balls along an edge are one branch among all balls that touch both supports, and a predictor over a long
    /// step can lie nearer to another. The predictor B + B′ · Δu is off the branch by about ½ |B″| Δu²: a step over
    /// which the rate changes by φ of itself leaves Newton a way of φ/2 of the step to the branch. Bounding φ by
    /// [`MARCH_MAX_ANGLE`] bounds that way to half of the bound, so a solution farther from the predictor, or whose
    /// rate turned further, is not the continuation. The bound is a change of the rate of the ball, not a length of u,
    /// and so the same for every model and parametrization of the edge.
    ///
    /// The sheet: the same ball lies a period off in the parameters of a periodic support where the predictor
    /// overshoots, as it does from a place where the parameters move fast. Where the sheets of the start and of the
    /// predictor differ, the step is too long to tell.
    ///
    /// # Cost
    /// O(1), and the representative of a parameter per periodic support.
    pub(crate) fn follows(&self, from: &SectionSolution, to: &SectionSolution) -> bool {
        let on_branch = self.ways(from, to).into_iter().all(turns_within);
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
                        "a parameter against its representative, the same values unless moved by a whole period",
                    ) == Ordering::Equal
                };
                same(unrolled.x, place.x) && same(unrolled.y, place.y)
            })
    }

    /// Whether the balls `from` and `to` touch the curve the support `side` rolls on from the same side of its centres
    /// of curvature; always on a support by a surface.
    ///
    /// A ball over a closed curve stands square to it twice, at the nearest and at the farthest point of it, and both
    /// are cross sections: the first has (C − P) · P″ − |P′|² below 0, the second above, and the centre of curvature
    /// lies between them. A step from one to the other does not follow ([`Self::follows`]).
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

    /// The first cross section, at the start ([`BlendStart`], [`RunOutStart`]): at a known cross section solved there
    /// with the full radius; at the edge by continuation in the radius ([`Self::grown_at`]): at radius 0 both contact
    /// points are edge(u), at the seeds.
    pub(crate) fn first(&self) -> Result<SectionSolution, SolveError> {
        let mut grown = Vec::new();
        let first = self.first_of(&mut grown)?;
        Trace::step(Module::GeometricAlgorithms, "procedural.first", || {
            let mut values = self.drawn_solution(&first);
            let on_the_way = match self.definition.section().edge_chord() {
                Some(_) => "contact.grown",
                None => "centre.grown",
            };
            values.push(Tagged::value(on_the_way, TracedPoints::new(grown)));
            (
                format!("start {:?}, radius {}", self.definition.start(), first.radius),
                values,
            )
        });
        Ok(first)
    }

    /// The solution of [`Self::first`]; while a recording runs, `grown` receives what [`Self::grown_at`] passes on the
    /// way.
    fn first_of(&self, grown: &mut Vec<Vec3>) -> Result<SectionSolution, SolveError> {
        let (at, seeds) = match *self.definition.start() {
            BlendStart::Section(u, [a, b])
            | BlendStart::RunOuts(BlendRunOuts {
                start: RunOutStart::Section(u, [a, b]),
                ..
            }) => {
                return self.solve(u, [a.x, a.y, b.x, b.y]);
            }
            BlendStart::Edge(seeds) => (self.definition.t0(), seeds),
            BlendStart::RunOuts(BlendRunOuts {
                start: RunOutStart::Grown(u, seeds),
                ..
            }) => (u, seeds),
        };
        self.grown_at(at, seeds, grown)
    }

    /// The cross section at `at` by continuation in the radius ([`Self::grown`]), with the centre held in the plane of
    /// the cross section there: at radius 0 both contact points are edge(at), at `seeds`, the parameters on the left
    /// and the right support of a point near it; while a recording runs, `grown` receives the centre at each radius on
    /// the way. A chord measured from its edge has no ball to grow: its contact points come out of the edge on their own
    /// ([`Self::edge_chord_grown_at`]).
    ///
    /// # Errors
    /// The error of the continuation, or of the solve at the full radius ([`Self::solve`]).
    ///
    /// # Cost
    /// Those of the continuation and one Newton solve.
    pub(crate) fn grown_at(
        &self,
        at: f64,
        seeds: [Vec2; 2],
        grown: &mut Vec<Vec3>,
    ) -> Result<SectionSolution, SolveError> {
        if let Some(chord) = self.definition.section().edge_chord() {
            return self.edge_chord_grown_at(at, seeds, chord, grown);
        }
        let x = [seeds[0].x, seeds[0].y, seeds[1].x, seeds[1].y];
        // A width grows the ball of its planar wedge at the edge, from which its solve finds its own radius.
        let r = match self.width(at)? {
            Some(width) => [self.planar_radius(&x, width[0])?, 0.0, 0.0],
            None => self.radius(at)?,
        };
        let plane = self.section_plane(at);
        let orientation = Orientation::default();
        let x = self.grown(
            x,
            0.0,
            |x, scale| {
                self.system_in(&plane, x, r.map(|v| v * scale), &orientation)
                    .map(|e| (e.value, e.jacobian))
            },
            |x, scale| {
                if Trace::records_steps()
                    && let Some(e) = self.system_in(&plane, x, r.map(|v| v * scale), &orientation)
                {
                    grown.push(e.offsets.centres[0]);
                }
            },
        )?;
        self.solve(at, x)
    }

    /// [`Self::grown_within`] of the ball of a cross section, within the bounds about `x` ([`Self::bounds`]).
    pub(super) fn grown(
        &self,
        x: [f64; 4],
        from: f64,
        system: impl Fn(&[f64; 4], f64) -> Option<([f64; 4], [[f64; 4]; 4])>,
        solved: impl FnMut(&[f64; 4], f64),
    ) -> Result<[f64; 4], SolveError> {
        self.grown_within(x, self.bounds(&x), from, system, solved)
    }

    /// The unknowns of a ball of the full radius by continuation in the radius from `x`, the unknowns of a ball at the
    /// scale `from` of it, 0 for the ball of radius 0: the system `system` at the unknowns and the scale of the radius
    /// gives its equations and their Jacobian. The scale grows from `from` by steps from [`FIRST_SCALE`], 2⁻ᴷ, to 1
    /// ([`BLEND_MARCH_HALVINGS`]), each solve started at the solution before, within `bounds`, the bounds about `x`. A
    /// step doubles; a step that Newton does not solve is halved and tried again, and the step after a solved one is
    /// doubled again, up to doubling the scale, as a march halves a step that does not follow. Where every step from 0
    /// is solved the scales are 2⁻ᴷ, 2⁻ᴷ⁺¹, …, 1. `solved` receives each solution on the way with its scale. A single
    /// contact point at a length from the edge grows the same way, its length in place of the radius.
    ///
    /// # Preconditions
    /// `from` is a whole multiple of 2⁻ᴷ in [0, 1], so that every scale on the way is a sum of powers of two. At 1, `x`
    /// is a ball of the full radius already, as solved for a system nearby, and the continuation is the one Newton
    /// solve of it at the full radius.
    ///
    /// # Errors
    /// That of the last Newton where a step falls below 2⁻ᴷ; [`SolveError::NotConverged`] where [`BLEND_MARCH_STEPS`]
    /// solves do not reach the full radius.
    ///
    /// # Cost
    /// K + 1 Newton solves from 0 where every step is solved. Where the ball stops existing at a scale on the way, the
    /// steps up to it, and then for each halving of the step down to 2⁻ᴷ up to three: the doubled step and the step
    /// before it tried again, both refused, and the halved one. That is at most about 4 K from 0, and at most about
    /// 4 j + 1 from a scale less than 2ʲ⁻ᴷ below the one where the ball stops. Where Newton fails here and there on the
    /// way, a halving and a doubling each time; at most [`BLEND_MARCH_STEPS`].
    pub(super) fn grown_within<const N: usize>(
        &self,
        x: [f64; N],
        bounds: ([f64; N], [f64; N]),
        from: f64,
        system: impl Fn(&[f64; N], f64) -> Option<([f64; N], [[f64; N]; N])>,
        mut solved: impl FnMut(&[f64; N], f64),
    ) -> Result<[f64; N], SolveError> {
        let first = FIRST_SCALE;
        let (mut x, mut scale, mut step) = (x, from, first);
        for _ in 0..BLEND_MARCH_STEPS {
            let next = smaller_exact(
                scale + step,
                1.0,
                "a scale and the full one, sums of powers of two that are exact; a tie takes the full scale",
            );
            match self.newton(x, bounds, |x| system(x, next), CORRECTOR_TARGET) {
                Ok((at, _)) => {
                    (x, scale) = (at, next);
                    solved(&x, scale);
                    if compare_exact(scale, 1.0, "a sum of powers of two against the full scale, both exact")
                        == Ordering::Equal
                    {
                        return Ok(x);
                    }
                    step = smaller_exact(
                        2.0 * step,
                        scale,
                        "a doubled step against the scale, powers of two; a tie doubles the scale",
                    );
                }
                Err(error) => {
                    step /= 2.0;
                    if compare_exact(
                        step,
                        first,
                        "a step halved from a power of two against the first, both exact",
                    ) == Ordering::Less
                    {
                        return Err(error);
                    }
                }
            }
        }
        Err(SolveError::NotConverged)
    }

    /// What a step draws of one solution: the centre, the contact points and the cross section through them.
    pub(super) fn drawn_solution(&self, s: &SectionSolution) -> Vec<Arc<dyn TraceValue>> {
        let mut values = vec![
            Tagged::value("centre", TracedPoints::new(vec![s.ball])),
            Tagged::value("contact.point", TracedPoints::new(s.contacts.to_vec())),
        ];
        if let Ok(section) = self.cross_section(s) {
            let profile = self.definition.profile();
            values.push(match profile {
                SectionProfile::Chord => Tagged::value("ball", TracedPolyline::new(vec![s.contacts[0], s.contacts[1]])),
                SectionProfile::Circle => Tagged::value(
                    "ball",
                    TracedPolyline::arc(section.centre, section.x, section.y, (0.0, TAU), DRAWN_CHORDS),
                ),
                // The curve over its band, from the left contact point at −1 to the right one at 1.
                SectionProfile::Conic { .. } => Tagged::value(
                    "ball",
                    TracedPolyline::new(
                        part_bounds(-1.0, 1.0, DRAWN_CHORDS)
                            .map(|v| {
                                let (a, b) = profile.point(v);
                                section.centre + section.x * a + section.y * b
                            })
                            .collect(),
                    ),
                ),
            });
        }
        values
    }

    /// The second derivative by u of the centre of the ball along the solution `s`, B″: what the derivatives of the
    /// frame of the cross section need, which tilts with B′ / |B′| ([`Self::section_rate`]). That of the system
    /// ([`Self::accelerations`]), and that of the model where the cross section comes from it
    /// ([`Self::beside_run_out`]).
    ///
    /// # Errors
    /// Those of [`Self::accelerations`] or of the model.
    ///
    /// # Cost
    /// That of [`Self::accelerations`] or of the model.
    pub(crate) fn ball_acceleration(&self, s: &SectionSolution) -> Result<Vec3, SolveError> {
        match self.beside_run_out(s.u) {
            Some(model) => Ok(self.modelled(model, s.u, s.x)?.1),
            None => Ok(self.accelerations(s)?.1),
        }
    }

    /// The second derivatives by u along the solution `s` of the system: of its unknowns x″ and of the centre of the
    /// ball B″, from the second derivative of the system, F_x · x″ = −(F_xx[x′, x′] + 2 F_xu · x′ + F_uu), with the
    /// Jacobian F_x of [`Self::system`]. For the centre from support A, C_A = S_A + σ_A·r·n_A, its second derivative
    /// along the path is K_A · x_A″ + Q_A with K_A the columns S_u + σr·n_u, S_v + σr·n_v of the Jacobian and Q_A =
    /// S″[w, w] + σr·n″[w, w] + 2σr′·n′[w] + σr″·n ([`SupportBend::along`], w = x_A′); the equations C_A = C_B take the
    /// difference. The plane of the cross section, f = (C_A − E)·T, has f″ = (C_A″ − E″)·T + 2(C_A′ − E′)·T′ + (C_A −
    /// E)·T″, with T′ and T″ of the unit tangent from the edge up to its third derivative. B″ = C_A″.
    ///
    /// # Preconditions
    /// `s` solves the system: a modelled cross section beside a run-out ([`Self::beside_run_out`]) does not.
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
            let [uv, w] = s.on_support(side);
            let (point, bend) = self.support_bent(side, uv.x, uv.y).ok_or(SolveError::Singular)?;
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

/// A point whose motion along the edge a march follows, with its derivative by u.
pub(crate) type MovingPoint = (Vec3, Vec3);

/// The ways of a moving point, here the ball B of a cross section, over a step of the length `du` from `from` to `to`,
/// as lengths: how far its rate moves it, |B′ · Δu|, which is how far the predictor of a ball moved it; how far the
/// solution lies from there, as far as Newton moved a ball from the predictor; and how far the rate at `to` would have
/// moved it differently, |(B′(to) − B′(from)) · Δu|, its turn over the step.
pub(crate) fn way_of((start, rate): MovingPoint, (end, end_rate): MovingPoint, du: f64) -> [f64; 3] {
    let step = rate * du;
    [
        step.length(),
        (end - start - step).length(),
        ((end_rate - rate) * du).length(),
    ]
}

/// Whether over a step with the ways of one moving point ([`way_of`]) its rate turned, and Newton moved it from the
/// predictor, by at most [`MARCH_MAX_ANGLE`] of the way the predictor moved it, within the linear resolution: the first
/// condition of [`Build::follows`], for each of the points.
fn turns_within([moved, corrected, turned]: [f64; 3]) -> bool {
    let within = |way: f64| match compare_with_tolerance(way, moved * MARCH_MAX_ANGLE, LINEAR_RESOLUTION) {
        Comparison::Less | Comparison::Within => true,
        Comparison::Greater => false,
    };
    within(turned) && within(corrected)
}

/// The factor of a step at which its moving points would turn by [`MARCH_TARGET_ANGLE`], from their ways ([`way_of`]),
/// the smaller one of two points: the turn and the correction of Newton, the larger of both, grow in proportion to the
/// step, as both are about 0.5 |B″| Δu² against the way |B′ Δu| the predictor moved the ball. Empty where neither
/// exceeds the linear resolution, so that the step tells no turn.
///
/// # Cost
/// O(1).
pub(crate) fn aim_of<const N: usize>(ways: [[f64; 3]; N]) -> Option<f64> {
    ways.into_iter()
        .filter_map(|[moved, corrected, turned]| {
            let way = larger_exact(
                turned,
                corrected,
                "two ways of one step, the larger of which bounds it; a tie is the same way",
            );
            match classify(way, LINEAR_RESOLUTION) {
                Comparison::Greater => Some(MARCH_TARGET_ANGLE * moved / way),
                Comparison::Less | Comparison::Within => None,
            }
        })
        .reduce(|a, b| {
            smaller_exact(
                a,
                b,
                "the factors of two points, the smaller of which serves both; a tie is it",
            )
        })
}

/// Why a step of a march is refused for the ways of its moving points ([`way_of`]), here one or two balls; empty where
/// each turned, and was moved by Newton, no further than a step allows ([`turns_within`]).
///
/// A step that moves the ball by no more than the resolution turns it by nothing the resolution tells, and a shorter
/// one would not correct less: Newton found another place, which no step is too long for. Beside a run-out, where the
/// system is badly conditioned, Newton moved the ball by 6 · 10⁻⁵ from steps of any length down to 10⁻⁹, and a march
/// that took that for a turn shortened its step 1,000 times.
///
/// # Cost
/// O(1).
pub(crate) fn refusal<const N: usize>(ways: [[f64; 3]; N]) -> Option<Refused> {
    let least = ways
        .into_iter()
        .filter(|&way| !turns_within(way))
        .map(|[moved, _, _]| moved)
        .reduce(|a, b| smaller_exact(a, b, "the ways of two points over one step; a tie is either"))?;
    Some(match classify(least, LINEAR_RESOLUTION) {
        Comparison::Greater => {
            Refused::TooLong(aim_of(ways).expect("a step refused for its turn turned beyond the linear resolution"))
        }
        Comparison::Less | Comparison::Within => Refused::Failed(SolveError::NotConverged),
    })
}

/// The solution at u marched from the known one `from` in steps along its branch: the control of the steps of
/// [`Build::march`], which describes it, for whatever is solved at a place from a neighbouring solution: a cross
/// section or a single contact point along the edge, the circle in a corner by its radius.
///
/// # Parameters
/// - `place`: the place u of a solution.
/// - `step`: the solution at a place solved from a known one, where it follows it.
/// - `aim`: the factor of the step between two solutions at which what they carry would turn by
///   [`MARCH_TARGET_ANGLE`] ([`aim_of`]); empty where the step tells no turn.
/// - `keep`: receives every solution the march keeps, the one at u included, in their order.
///
/// # Errors
/// Where the march ends before u: the first error of `step`, or [`SolveError::NotConverged`] where only the control of
/// the steps failed, and whether every step was tried ([`Stopped`]).
///
/// # Cost
/// One call of `step` per attempt, at most [`BLEND_MARCH_STEPS`].
pub(crate) fn marched<S: Copy>(
    from: S,
    u: f64,
    place: impl Fn(&S) -> f64,
    mut step: impl FnMut(&S, f64) -> Result<S, Refused>,
    aim: impl Fn(&S, &S) -> Option<f64>,
    mut keep: impl FnMut(&S),
) -> Result<S, Stopped> {
    let mut at = from;
    let mut h = u - place(&from);
    let shortest = h.abs() / f64::from(1u32 << BLEND_MARCH_HALVINGS);
    let mut first = None;
    let mut refused = false;
    for _ in 0..BLEND_MARCH_STEPS {
        let rest = u - place(&at);
        let last = compare_exact(
            rest.abs(),
            h.abs(),
            "the rest of the way against the step, both differences of the places of the march",
        ) != Ordering::Greater;
        let next = if last { u } else { place(&at) + h };
        // A step within the parameter resolution reaches no other place: the solve there gives the solution before
        // (beside a run-out its limit), and the march would stand still.
        if !last && same_parameter(place(&at), next) {
            return Err(Stopped::new(first, (place(&at), u), true));
        }
        match step(&at, next) {
            Ok(s) => {
                keep(&s);
                if last {
                    return Ok(s);
                }
                h = match (aim(&at, &s), refused) {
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
                first.get_or_insert(((place(&at), next), e));
                h /= 2.0;
                if compare_exact(
                    h.abs(),
                    shortest,
                    "a step halved or aimed from the way against the way halved as often as allowed",
                ) == Ordering::Less
                {
                    return Err(Stopped::new(first, (place(&at), u), true));
                }
            }
        }
    }
    Err(Stopped::new(first, (place(&at), u), false))
}
