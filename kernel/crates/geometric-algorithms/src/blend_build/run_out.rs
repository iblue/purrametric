//! The ends of a blend where its supports become tangent: whether the offsets collapse there, the limit of the cross
//! section at such an end, and the cross sections beside it.
//!
//! **The place across the edge.** The centre of a ball that touches both supports lies where their offsets cross. They
//! cross at the opening of the supports, the angle between the normals at both contact points, and towards a tangent
//! end it closes to 0. What the supports leave each other by there, a waviness of either or the rounding of a solve,
//! moves the crossing by itself over the opening, and the motion of the crossing by itself over the opening squared. So
//! a solve from both supports tells less and less of where a cross section lies across the edge, and at the end
//! nothing.
//!
//! **Both ways to the end.** The definition says per end which of them the blend goes.
//!
//! At a [`RunOutEnd::Tangent`] end the supports are taken at their word: every cross section is solved from both,
//! however near to the end the fit asks for it. The limit at the end follows from cross sections beside it
//! ([`Build::limit_from_beside`]), and only where a solve does not resolve the motion of the ball
//! ([`Build::resolves_its_motion`]) that motion is one between that of the last cross section that does and that of the
//! limit ([`Build::node`]). Supports whose cross sections do not run into such a limit within the accuracy of the fit
//! let the build fail there.
//!
//! At a [`RunOutEnd::Modelled`] end the cross sections beside it are modelled, place and motion
//! ([`Build::beside_run_out`]).
//!
//! **The model.** The last cross section whose solve tells its motion is the anchor ([`Build::run_out_anchor`]). Over
//! the way from there to the end the place across the edge comes from a cubic for the centre of the ball seen from the
//! guide: it goes on with the motion and the acceleration of the ball at the anchor and ends at the limit, the ball
//! over the point where the supports touch. Everything else comes from each support by itself, which tells it as well
//! there as anywhere: the centre at the distance r from the support, at that place and in the plane across the guide,
//! and the contact point on the support ([`Build::modelled`]). An error of the place slides the ball along two supports
//! that are almost one, and counts only times their opening.
//!
//! **The contact points.** A contact curve and its place on the support are compared at one parameter, so both have to
//! lie in one plane, that of the cross section. A ball of a support by itself touches it beside that plane: its centre
//! lies in the plane across the guide, and the foot of the centre on a support that leans along the guide by δ′ against
//! the path of the ball lies r·δ′ along it. So the contact point is asked for in the plane of the cross section, and
//! only its place across the edge comes from the ball.
//!
//! **Supports that turn the other way.** A support is known to a small angle only, and beside the end the two open by
//! less than that. They can turn the other way there, and a ball of each by itself then puts the left contact point
//! right of the right one. A band has no width there, not a negative one: both contact points take the place halfway
//! between ([`in_order`]).

use std::cmp::Ordering;

use pm_geometry::{BesideRunOut, BlendSupport, ModelledBall, RunOutEnd, RunOutSection, SectionSolution};
use pm_numerics::{
    ANGULAR_RESOLUTION, CORRECTOR_TARGET, Comparison, Jet, Jet3, SolveError, Vec2, Vec3, classify, compare_exact,
    compare_with_tolerance, exceeds_local_tolerance, largest_exact, residual_rounding_at, same_parameter, solve_small,
    sqrt,
};

use super::Build;
use super::support::{Orientation, SupportPoint};

/// The weights of the derivative at the end of a range from values there and at 1, 2, 3 and 4 steps beside it, over the
/// step: the polynomial of degree 4 through them, differentiated at the end, exact up to that degree.
const RUN_OUT_END_RATE: [f64; 5] = [-25.0 / 12.0, 4.0, -3.0, 4.0 / 3.0, -1.0 / 4.0];

/// The step of [`RUN_OUT_END_RATE`] as a fraction of the stretch from a run-out to the last break of the edge before
/// it at which the cross section is conditioned ([`RUN_OUT_CONDITIONED_OPENING_SQUARED`]). Its error falls with the
/// fifth power of the step and the system is conditioned like the inverse of the opening, which grows with the
/// distance from the end, so the cross sections lie where the fit would place its nodes after a few halvings; 32 gives
/// a step of about 3 % of the stretch, where the opening of a stretch that closes linearly still is 3 % of its largest.
const RUN_OUT_SPAN_DIVISOR: f64 = 32.0;

/// The residual a cross section of a blend that runs out is corrected to, as far as the rounding of the supports allows,
/// in mm: a thousandth of [`CORRECTOR_TARGET`], below the target that keeps its points accurate
/// ([`Build::conditioned_target`]). The anchor of a run-out extrapolates the rates of the cross sections beside the end
/// ([`RUN_OUT_CONDITIONED_OPENING_SQUARED`]), and a rate carries the residual times 1 / opening², the point only times
/// 1 / opening: a residual that keeps the point within its target leaves the rates off by up to the target over the
/// opening, 4 · 10⁻⁶ mm at the opening of the anchor. A blend of r = 20 on two tubes of 7.25 mm stalled on its last
/// span at 8 · 10⁻⁶ mm with the plain target.
///
/// A Newton step more costs little: Newton converges quadratically there.
pub(super) const RUN_OUT_CORRECTOR_TARGET: f64 = CORRECTOR_TARGET / 1000.0;

/// The square of the least opening of the supports at a break of the edge beside a run-out up to which the stretch of
/// [`RUN_OUT_SPAN_DIVISOR`] reaches: the opening is the sine of the angle between the normals of both supports at the
/// contact points, which closes to 0 at the run-out. The system of the cross section is conditioned like the inverse of
/// the opening there, so a solution carries what is left of its residual times 1 / opening in its point, and its
/// derivatives by u, solved with its Jacobian off by that error of the point, carry it times 1 / opening². For those
/// rates to stay within the accuracy of the fit, the opening² must be at least [`RUN_OUT_CORRECTOR_TARGET`] /
/// [`pm_numerics::FIT_ACCURACY`], 10⁻⁵ (an opening of 3 · 10⁻³): where it is, the system resolves the motion of the
/// circle that the differences at the end extrapolate.
const RUN_OUT_CONDITIONED_OPENING_SQUARED: f64 = RUN_OUT_CORRECTOR_TARGET / pm_numerics::FIT_ACCURACY;

/// The opening of the supports beside a tangent end of a blend up to which a cross section tells where its contact
/// points lie: the sine of the angle between their normals, for angles so small the angle itself, 3 · 10⁻³
/// (the square root of [`RUN_OUT_CONDITIONED_OPENING_SQUARED`]). Nearer to the end the blend goes for the limit there
/// ([`RunOutEnd::Tangent`], [`RunOutEnd::Modelled`]).
///
/// # Cost
/// O(1).
///
/// # Examples
/// ```
/// let opening = pm_geometric_algorithms::run_out_opening();
/// assert!((opening * opening - 1e-5).abs() < 1e-12);
/// ```
pub fn run_out_opening() -> f64 {
    sqrt(RUN_OUT_CONDITIONED_OPENING_SQUARED)
}

/// How long the stretch from the anchor of a run-out ([`Build::run_out_anchor`]) to the end may be at most, as a
/// multiple of the part of it next to the end that is known not to be conditioned: the bisection between the anchor
/// and that part stops once what lies between them is no longer than that part, so the stretch is at most twice it.
const RUN_OUT_ANCHOR_REACH: f64 = 2.0;

/// Where the centre of a ball beside a run-out lies ([`Build::line_beside`]): on the line through `place` across both
/// `across` and `along`. Each a function of u with its first two derivatives.
struct CentreLine {
    /// The modelled place of the ball.
    place: Jet3<f64, 3>,
    /// The normal both supports have nearly in common.
    normal: Jet3<f64, 3>,
    /// The unit tangent of the guide.
    along: Jet3<f64, 3>,
}

/// Which point of a ball that touches a support a condition is asked of ([`Condition`]).
#[derive(Clone, Copy)]
enum PointOfBall {
    Contact,
    Centre,
}

/// What a ball that touches one support fulfils ([`Build::touching`]): one of its points lies in the plane of the
/// places X with X · D = L, both functions of u with their first N − 1 derivatives.
struct Condition<const N: usize> {
    of: PointOfBall,
    /// The direction D of the plane.
    across: Jet3<f64, N>,
    /// The level L of the plane.
    level: Jet<f64, N>,
}

/// A ball that touches one support ([`Build::touching`]), with its first N − 1 derivatives by u.
struct Touching<const N: usize> {
    /// The parameters of its contact point.
    place: [Vec2; N],
    contact: Jet3<f64, N>,
    centre: Jet3<f64, N>,
}

impl<const N: usize> Touching<N> {
    /// The point of the ball that a condition is asked of.
    fn point(&self, of: PointOfBall) -> Jet3<f64, N> {
        match of {
            PointOfBall::Contact => self.contact,
            PointOfBall::Centre => self.centre,
        }
    }
}

/// The places of both contact points of a cross section across the edge, the left one first and growing to the right,
/// each with its first derivative by u, from those a ball on each support by itself has: these where they come in that
/// order, and the place halfway between for both where the left one lies right of the right one. The change between the
/// two is continuous: the places meet there.
///
/// # Errors
/// [`SolveError::NotConverged`] where they lie the wrong way round by more than the largest local tolerance: supports
/// that turn the other way so far tell a side of their own, and no band of this one lies between them.
///
/// # Cost
/// O(1).
pub(super) fn in_order([left, right]: [Jet<f64, 2>; 2]) -> Result<[Jet<f64, 2>; 2], SolveError> {
    let reversed = left.value() - right.value();
    if exceeds_local_tolerance(reversed) {
        return Err(SolveError::NotConverged);
    }
    match compare_exact(
        reversed,
        0.0,
        "how far two places lie the wrong way round: at none both answers are the one place, so either side serves",
    ) {
        Ordering::Greater => Ok([left.plus(right).times(Jet::constant(0.5)); 2]),
        Ordering::Less | Ordering::Equal => Ok([left, right]),
    }
}

impl Build<'_> {
    /// Whether the ball at the run-out at `end` has no neighbours: at the point of the parameters `seeds` the offset of
    /// a support by the radius there collapses to a curve, the centre of curvature of a cylinder or a sphere of the
    /// radius of the ball. The offset of a support by a curve is the tube of the radius about it and does not collapse
    /// so. A mitre of two rounds of the radius of the blend has such an end, the offsets of both being
    /// their axes; every ball then lies on one point of the axes, and there is no path of the centre to march along.
    /// Asked first, since it costs two evaluations against the failed Newtons of the continuation in the radius.
    ///
    /// # Cost
    /// An evaluation of each support with its first derivatives.
    pub(super) fn offset_collapses(&self, end: f64, seeds: [Vec2; 2]) -> bool {
        let Ok(r) = self.radius(end) else {
            return false;
        };
        [0, 1].into_iter().any(|side| {
            // A curve has no area to collapse: its offset is the tube of the radius about it.
            if matches!(self.definition.support_at(side), BlendSupport::Curve(_)) {
                return false;
            }
            let Some(p) = self.support_point(side, seeds[side].x, seeds[side].y) else {
                return false;
            };
            let s = self.sigma(side) * r[0];
            let (du, dv) = (p.su + p.nu * s, p.sv + p.nv * s);
            let speed = p.su.cross(p.sv).length();
            // The area of the offset per area of the support is the product of 1 − s·κ over both principal directions.
            classify(du.cross(dv).length() / speed, ANGULAR_RESOLUTION) != Comparison::Greater
        })
    }

    /// The limit of the cross section at the run-out at u, if u is an end of the range where the surface runs out.
    pub(super) fn run_out_at(&self, u: f64) -> Option<&RunOutSection> {
        [self.definition.t0(), self.definition.t1()]
            .iter()
            .zip(self.data.run_outs())
            .find_map(|(&end, limit)| limit.as_ref().filter(|_| same_parameter(u, end)))
    }

    /// The ball beside a run-out from which the cross section at u comes ([`Self::modelled`]): u lies on the way to an
    /// end that the blend models ([`RunOutEnd::Modelled`]), past its anchor and up to the end, the anchor not included
    /// and the end included.
    ///
    /// # Cost
    /// O(1).
    pub(super) fn beside_run_out(&self, u: f64) -> Option<&ModelledBall> {
        let limits = self.data.run_outs().iter().flatten();
        let mut modelled = limits.filter_map(|limit| match &limit.beside {
            BesideRunOut::Solved { .. } => None,
            BesideRunOut::Modelled(ball) => Some(ball),
        });
        modelled.find(|ball| {
            let part = ball.part(u).value();
            let order = |bound: f64| compare_exact(part, bound, "a place on the way to a run-out, of one parameter");
            order(0.0) == Ordering::Greater && order(1.0) != Ordering::Greater
        })
    }

    /// Whether the blend models cross sections beside an end ([`RunOutEnd::Modelled`]).
    ///
    /// # Cost
    /// O(1).
    pub(super) fn models_sections(&self) -> bool {
        let ends = self.definition.run_out_ends();
        ends.iter().any(|end| matches!(end, Some(RunOutEnd::Modelled(_))))
    }

    /// Whether the cross section of the solution `s` beside a run-out is conditioned: whether every solve there
    /// resolves the motion of its circle ([`Self::is_conditioned_at`] its unknowns).
    ///
    /// # Cost
    /// An evaluation of each support with its first derivatives.
    pub(super) fn is_conditioned(&self, s: &SectionSolution) -> bool {
        self.is_conditioned_at(&s.x)
    }

    /// Whether a cross section with the unknowns `x` (the parameters of its contact points on both supports) beside a
    /// run-out is conditioned: whether a solve to the residual of a run-out, [`RUN_OUT_CORRECTOR_TARGET`], the most
    /// any solve there leaves, resolves the motion of its circle ([`Self::opens_at_least`]
    /// [`RUN_OUT_CONDITIONED_OPENING_SQUARED`]). Known before a cross section is solved, it places what the build
    /// takes from the cross sections beside the end: the march of the spine, the step of the rates at the end and the
    /// anchor of their model.
    ///
    /// # Cost
    /// An evaluation of each support with its first derivatives.
    pub(super) fn is_conditioned_at(&self, x: &[f64; 4]) -> bool {
        self.opens_at_least(x, RUN_OUT_CONDITIONED_OPENING_SQUARED)
    }

    /// Whether the solution `s` beside a run-out resolves the motion of its circle by the residual its solve reached:
    /// the rates of its unknowns carry that residual times 1 / opening², which must stay within
    /// [`pm_numerics::FIT_ACCURACY`], so the opening at its contact points is at least √(residual / accuracy)
    /// ([`Self::opens_at_least`]). The residual is the largest value of the equations of its cross section at its
    /// unknowns, and no less than the rounding at the size of its ball ([`residual_rounding_at`]), below which no
    /// residual is known. [`Self::is_conditioned`] is this for the most residual a solve there leaves; a solve that went
    /// below it resolves the motion nearer to the end. Not resolved at a pole of a support.
    ///
    /// # Cost
    /// An evaluation of the system of the cross section, the derivatives of both supports up to the second order.
    pub(super) fn resolves_its_motion(&self, s: &SectionSolution) -> bool {
        let Ok(r) = self.radius(s.u) else {
            return false;
        };
        let Some((value, ..)) = self.system(s.u, &s.x, r) else {
            return false;
        };
        let residual = largest_exact(
            value.map(f64::abs),
            residual_rounding_at(s.ball.max_norm()),
            "the values of the equations and the rounding below which none is known, the largest of which bounds the \
             residual; a tie changes nothing",
        );
        self.opens_at_least(&s.x, residual / pm_numerics::FIT_ACCURACY)
    }

    /// Whether the supports open at the contact points of the unknowns `x` by at least the square root of
    /// `opening_squared`: the opening is the sine of the angle between their normals there. A support with a pole at
    /// a contact point gives no opening, and they count as not opening so.
    ///
    /// # Cost
    /// An evaluation of each support with its first derivatives.
    fn opens_at_least(&self, x: &[f64; 4], opening_squared: f64) -> bool {
        let Some(opening) = self.opening_at(x) else {
            return false;
        };
        // The opening is a sine measured from two normals, against a bound of conditioning: within the angular
        // resolution of the bound either side serves, and the bound is the decision.
        match compare_with_tolerance(opening, sqrt(opening_squared), ANGULAR_RESOLUTION) {
            Comparison::Greater | Comparison::Within => true,
            Comparison::Less => false,
        }
    }

    /// The opening of the supports at the contact points of the unknowns `x`: the sine of the angle between their
    /// normals. None at a pole of a support.
    ///
    /// # Cost
    /// An evaluation of each support with its first derivatives.
    pub(super) fn opening_at(&self, x: &[f64; 4]) -> Option<f64> {
        let (a, b) = (self.support_point(0, x[0], x[1])?, self.support_point(1, x[2], x[3])?);
        Some(a.normal.cross(b.normal).length())
    }

    /// The limit of the cross section at the end `k` of [t0, t1], from the cross section `first`, where the march of
    /// the build starts, in the way the definition names for that end; none at an end that is no run-out, or where a
    /// contact curve meets the edge while the supports still open.
    ///
    /// # Errors
    /// Those of [`Self::limit_from_beside`] and [`Self::modelled_limit`].
    ///
    /// # Cost
    /// Those of [`Self::limit_from_beside`] and [`Self::modelled_limit`].
    pub(super) fn run_out_section(
        &self,
        k: usize,
        first: SectionSolution,
    ) -> Result<Option<RunOutSection>, SolveError> {
        match self.definition.run_out_ends()[k] {
            Some(RunOutEnd::Tangent(seeds)) => self.limit_from_beside(k, seeds, first).map(Some),
            Some(RunOutEnd::Modelled(seeds)) => self.modelled_limit(k, seeds, first).map(Some),
            Some(RunOutEnd::Meets) | None => Ok(None),
        }
    }

    /// The end `k` of [t0, t1] with the breaks of the edge strictly between u and it, in the order of a march from u.
    ///
    /// # Cost
    /// The breaks of the edge.
    fn march_to_end(&self, k: usize, u: f64) -> (f64, Vec<f64>) {
        let (t0, t1) = (self.definition.t0(), self.definition.t1());
        let less = |a: f64, b: f64| compare_exact(a, b, "a break of the edge against an end of a march");
        let between = |b: f64, (lo, hi): (f64, f64)| less(lo, b) == Ordering::Less && less(b, hi) == Ordering::Less;
        let breaks = self.course().spans(t0, t1).into_iter();
        if k == 0 {
            let mut towards: Vec<f64> = breaks.filter(|&b| between(b, (t0, u))).collect();
            towards.reverse();
            (t0, towards)
        } else {
            (t1, breaks.filter(|&b| between(b, (u, t1))).collect())
        }
    }

    /// The limit of the cross section at the end `k` of [t0, t1], where the supports touch in the point of the
    /// parameters `seeds`, from the cross sections beside it: the system is singular there, its centre S + σ·r·n and
    /// contact points are known in closed form, and the motion of the centre, of the circle and of the contact points
    /// are the limits of those of the cross sections that come up to it. All of these are analytic in u across the end,
    /// though the Jacobian is not invertible there, so they follow from [`RUN_OUT_END_RATE`] over cross sections beside
    /// the end, at a step of [`RUN_OUT_SPAN_DIVISOR`] of the stretch from the end to the break of the edge nearest to
    /// it up to which every break from `first` on is conditioned ([`RUN_OUT_CONDITIONED_OPENING_SQUARED`]), from
    /// `first` itself where the first break is not. The anchor of the model of the motion of the ball beside the end
    /// lies from there on, next to where the cross sections are no longer conditioned ([`Self::run_out_anchor`]).
    ///
    /// The rates at the run-out come from these differences alone, not from closed forms. They decide no accuracy:
    /// every span of the fit is measured at its middle against an exact cross section, and a worse rate at the end
    /// only halves the last span further.
    ///
    /// # Errors
    /// [`SolveError`] where a cross section beside the end has no solution, or a support has a pole at `seeds`.
    ///
    /// # Cost
    /// A march through the spans of the edge from `first` and through [`RUN_OUT_END_RATE`]`.len() − 1` cross sections;
    /// that of [`Self::run_out_anchor`].
    fn limit_from_beside(
        &self,
        k: usize,
        seeds: [Vec2; 2],
        first: SectionSolution,
    ) -> Result<RunOutSection, SolveError> {
        // Through the breaks between the start of the march and the end of the range, then the cross sections beside the
        // end from the far one in.
        let (end, towards) = self.march_to_end(k, first.u);
        // The march goes on through the breaks that are not conditioned, as the path to the cross sections beside.
        let mut path = vec![first];
        let (mut inner, mut conditioned) = (0, true);
        for u in towards {
            let at = self.march(&path[path.len() - 1], u)?;
            conditioned = conditioned && self.is_conditioned(&at);
            if conditioned {
                inner = path.len();
            }
            path.push(at);
        }
        let (unconditioned, inner) = (path.get(inner + 1).map_or(end, |s| s.u), path[inner]);
        let step = (inner.u - end) / RUN_OUT_SPAN_DIVISOR;
        let count = RUN_OUT_END_RATE.len() - 1;
        let far = end + step * count as f64;
        // From the last solution of the path before the far cross section beside the end, on the side away from it.
        let mut at = *path
            .iter()
            .rev()
            .find(|s| {
                compare_exact(
                    (s.u - far) * step,
                    0.0,
                    "a place of the march against the far cross section beside the end, of one parameter",
                ) == Ordering::Greater
            })
            .unwrap_or(&first);
        let mut beside: Vec<SectionSolution> = Vec::with_capacity(count);
        for j in (1..=count).rev() {
            at = self.march(&at, end + step * j as f64)?;
            beside.push(at);
        }
        beside.reverse();
        let place = |side: usize| {
            let near = beside[0].on_support(side)[0];
            self.support_unrolled(side, seeds[side], near)
        };
        let (a_uv, b_uv) = (place(0), place(1));
        let a = self.support_point(0, a_uv.x, a_uv.y).ok_or(SolveError::Singular)?;
        let b = self.support_point(1, b_uv.x, b_uv.y).ok_or(SolveError::Singular)?;
        let r = self.radius(end)?;
        let rate_of = |at_end: Vec3, of: &dyn Fn(&SectionSolution) -> Vec3| {
            let sum = beside
                .iter()
                .zip(&RUN_OUT_END_RATE[1..])
                .fold(at_end * RUN_OUT_END_RATE[0], |sum, (s, &c)| sum + of(s) * c);
            sum * (1.0 / step)
        };
        let x = [a_uv.x, a_uv.y, b_uv.x, b_uv.y];
        let rate = std::array::from_fn(|i| {
            let sum = beside
                .iter()
                .zip(&RUN_OUT_END_RATE[1..])
                .fold(x[i] * RUN_OUT_END_RATE[0], |sum, (s, &c)| sum + s.x[i] * c);
            sum / step
        });
        let ball = a.point + a.normal * (self.sigma(0) * r[0]);
        let solution = SectionSolution {
            u: end,
            x,
            rate,
            ball,
            // The ball stays on both offsets of the supports, so it moves in their common tangent plane: what the
            // differences leave along the normal would tilt the plane of the circle.
            ball_rate: {
                let moved = rate_of(ball, &|s| s.ball);
                moved - a.normal * a.normal.dot(moved)
            },
            radius: r[0],
            radius_rate: r[1],
            radius_accel: r[2],
            contacts: [a.point, b.point],
            contact_rates: [
                rate_of(a.point, &|s| s.contacts[0]),
                rate_of(b.point, &|s| s.contacts[1]),
            ],
        };
        let rate = beside
            .iter()
            .zip(&RUN_OUT_END_RATE[1..])
            .try_fold(self.fit_point(&solution)? * RUN_OUT_END_RATE[0], |sum, (s, &c)| {
                Ok::<_, SolveError>(sum + self.fit_point(s)? * c)
            })?
            * (1.0 / step);
        let anchor = self.run_out_anchor(end, (inner, unconditioned), beside.iter().rev())?;
        let anchor = (anchor, self.accelerations(&anchor)?.1);
        Ok(RunOutSection {
            solution,
            beside: BesideRunOut::Solved { rate, anchor },
        })
    }

    /// The limit of the cross section at the end `k` of [t0, t1], where the supports touch in the point of the
    /// parameters `seeds`, with the ball beside it by which the cross sections up to there are modelled
    /// ([`Self::modelled`]).
    ///
    /// 1. **Anchor.** The march from `first`, where that of the build starts, towards the end goes through the breaks
    ///    of the edge up to the first one whose cross section is not conditioned ([`Self::is_conditioned`]); the anchor
    ///    lies between ([`Self::run_out_anchor`]).
    /// 2. **Limit.** The ball lies over the point where the supports touch, the middle between the centres at the
    ///    distance r from either there. The cubic for the ball ends at it.
    /// 3. **Slip.** Without a slip the model leaves the contact points at the end as far apart as the angle the
    ///    supports lack to be tangent opens the band, r times it. What each lacks to the point where the supports touch
    ///    is its slip; on a support by a curve what the centre of its ball lacks to the one over that point
    ///    ([`Self::tells_across`]).
    ///
    /// # Errors
    /// [`SolveError`] where a cross section on the way to the anchor has no solution, a support has a pole at `seeds`,
    /// or the model has no cross section at the end.
    ///
    /// # Cost
    /// A march through the spans of the edge from `first`; that of [`Self::run_out_anchor`]; the second order of the
    /// anchor, that of [`Self::balls_beside`] and that of [`Self::modelled`].
    fn modelled_limit(&self, k: usize, seeds: [Vec2; 2], first: SectionSolution) -> Result<RunOutSection, SolveError> {
        let (end, towards) = self.march_to_end(k, first.u);
        let (mut inner, mut unconditioned) = (first, end);
        for u in towards {
            let at = self.march(&inner, u)?;
            if !self.is_conditioned(&at) {
                unconditioned = u;
                break;
            }
            inner = at;
        }
        let anchor = self.run_out_anchor(end, (inner, unconditioned), [].iter())?;
        let places: [Vec2; 2] =
            std::array::from_fn(|side| self.support_unrolled(side, seeds[side], anchor.on_support(side)[0]));
        let x = [places[0].x, places[0].y, places[1].x, places[1].y];
        let (at_anchor, _) = self.common_normal(&anchor.x, anchor.radius)?;
        let (at_end, over) = self.common_normal(&x, self.radius(end)?[0])?;
        // The centre seen from the guide, in the part f of the way h: B − E = c₀ + c₁·f + c₂·f² + c₃·f³.
        let (h, from) = (end - anchor.u, self.course().derivatives(anchor.u, 2));
        let accel = self.accelerations(&anchor)?.1;
        let (c0, c1, c2) = (
            anchor.ball - from.at(0),
            (anchor.ball_rate - from.at(1)) * h,
            (accel - from.at(2)) * (h * h / 2.0),
        );
        let over_the_end = (over[0] + over[1]) * 0.5 - self.course().eval(end);
        let mut ball = ModelledBall {
            way: [anchor.u, end],
            centre: [c0, c1, c2, over_the_end - c0 - c1 - c2],
            normals: [at_anchor, at_end],
            slip: [Vec3::ZERO; 2],
        };
        let alone = self.balls_beside(&self.line_beside(&ball, end)?, self.radius(end)?, x)?;
        ball.slip = std::array::from_fn(|side| {
            let of = self.tells_across(side);
            let touch = match of {
                PointOfBall::Contact => self.definition.support_position(side, places[side]),
                PointOfBall::Centre => over[side],
            };
            touch - alone[side].point(of).at(0)
        });
        let solution = self.modelled(&ball, end, x)?.0;
        self.cross_section(&solution)?;
        Ok(RunOutSection {
            solution,
            beside: BesideRunOut::Modelled(ball),
        })
    }

    /// The common normal of both supports at the unknowns `x`, towards the centre of the ball: the direction halfway
    /// between their normals; with the middle between the centres at the distance `r` from either.
    ///
    /// # Errors
    /// [`SolveError::Singular`] at a pole of a support, or where the normals are opposite.
    ///
    /// # Cost
    /// An evaluation of each support with its first derivatives.
    fn common_normal(&self, x: &[f64; 4], r: f64) -> Result<(Vec3, [Vec3; 2]), SolveError> {
        let o = self.offsets(x, r).ok_or(SolveError::Singular)?;
        let normal = o.a.normal * self.sigma(0) + o.b.normal * self.sigma(1);
        Ok((normal.normalized().ok_or(SolveError::Singular)?, o.centres))
    }

    /// The line on which the cross section at u of the modelled ball `model` has the centre of its ball: in the plane
    /// across the guide, and there at the modelled place across the edge ([`Self::modelled`], steps 1 and 2).
    ///
    /// # Errors
    /// [`SolveError::Singular`] where the guide stands still.
    ///
    /// # Cost
    /// The derivatives of the guide up to the third order.
    fn line_beside(&self, model: &ModelledBall, u: f64) -> Result<CentreLine, SolveError> {
        let part = model.part(u);
        let still = |v: Vec3| Jet3::of([v, Vec3::ZERO, Vec3::ZERO]);
        let coefficients = model.centre.iter().rev();
        let from_guide = coefficients.fold(still(Vec3::ZERO), |sum, &c| sum.times(part).plus(still(c)));
        let [at_anchor, at_end] = model.normals;
        let normal = still(at_anchor).plus(still(at_end - at_anchor).times(part));
        let ed = self.course().derivatives(u, 3);
        let velocity = Jet3::of([ed.at(1), ed.at(2), ed.at(3)]);
        Ok(CentreLine {
            place: Jet3::of([ed.at(0), ed.at(1), ed.at(2)]).plus(from_guide),
            normal,
            along: velocity.times(velocity.reciprocal_length().ok_or(SolveError::Singular)?),
        })
    }

    /// The ball of the radius `r` (with its first two derivatives by u) that touches the support `side` alone and
    /// fulfils both `conditions`, from the parameters `start` of its contact point, on their sheet, with its first
    /// N − 1 derivatives by u.
    ///
    /// Two equations in the two parameters x, X·D = L for the point X = S + h·n of each condition, with h = 0 for the
    /// contact point and σ·r for the centre. With K the columns S_u + h·n_u and S_v + h·n_v, the first derivative of
    /// both equations gives x′, where X′ = K·x′ + h′·n, and the second one x″, where X″ = K·x″ + Q
    /// ([`SupportBend::along`](super::support::SupportBend::along)).
    ///
    /// # Preconditions
    /// 1 ≤ N ≤ 3.
    ///
    /// # Errors
    /// That of Newton; [`SolveError::Singular`] at a pole of the support or where the conditions do not tell a place.
    ///
    /// # Cost
    /// A Newton solve of two unknowns, an evaluation of the support with its second derivatives per iteration; its
    /// derivatives up to the third order.
    fn touching<const N: usize>(
        &self,
        side: usize,
        r: [f64; 3],
        conditions: &[Condition<N>; 2],
        start: Vec2,
    ) -> Result<Touching<N>, SolveError> {
        let height = |of: PointOfBall| match of {
            PointOfBall::Contact => [0.0; 3],
            PointOfBall::Centre => r.map(|value| value * self.sigma(side)),
        };
        let columns = |p: &SupportPoint, h: [f64; 3]| [p.su + p.nu * h[0], p.sv + p.nv * h[0]];
        let above = |p: &SupportPoint, h: [f64; 3]| p.point + p.normal * h[0];
        let jacobian = |p: &SupportPoint| {
            conditions
                .each_ref()
                .map(|c| columns(p, height(c.of)).map(|k| k.dot(c.across.at(0))))
        };
        let orientation = Orientation::default();
        let system = |x: &[f64; 2]| {
            let p = self.support_point_in(side, x[0], x[1], &orientation)?;
            let off = |c: &Condition<N>| above(&p, height(c.of)).dot(c.across.at(0)) - c.level.value();
            Some((conditions.each_ref().map(off), jacobian(&p)))
        };
        let bounds = self.bounds_on(side, start);
        let (x, from) = self.newton([start.x, start.y], bounds, system, CORRECTOR_TARGET)?;
        let found = self.support_unrolled(side, Vec2::new(x[0], x[1]), Vec2::new(from[0], from[1]));
        let (p, bend) = self.support_bent(side, found.x, found.y).ok_or(SolveError::Singular)?;
        // The derivatives of a point at the height h with the first n − 1 of the parameters, the n-th left out.
        let derivative = |place: &[Vec2; N], h: [f64; 3], n: usize| match n {
            1 => p.normal * h[1],
            _ => bend.along(&p, place[1], h),
        };
        let mut place = [found; N];
        let point_of = |place: &[Vec2; N], of: PointOfBall, known: usize| {
            let h = height(of);
            let [su, sv] = columns(&p, h);
            Jet3::of(std::array::from_fn(|n| match n {
                0 => above(&p, h),
                _ if n < known => derivative(place, h, n) + su * place[n].x + sv * place[n].y,
                _ if n == known => derivative(place, h, n),
                _ => Vec3::ZERO,
            }))
        };
        for n in 1..N {
            // What each condition changes by without the n-th derivative of the parameters, which makes up for it.
            let left = conditions
                .each_ref()
                .map(|c| -point_of(&place, c.of, n).dot(c.across).minus(c.level).derivative(n));
            let [u, v] = solve_small(jacobian(&p), left).ok_or(SolveError::Singular)?;
            place[n] = Vec2::new(u, v);
        }
        Ok(Touching {
            contact: point_of(&place, PointOfBall::Contact, N),
            centre: point_of(&place, PointOfBall::Centre, N),
            place,
        })
    }

    /// The balls of the radius `r` (with its first two derivatives by u) that touch either support alone and have their
    /// centre on `line`, from the start `x0` of their contact points. Each is told as well as its support offset by the
    /// radius, however little the supports open.
    ///
    /// # Errors
    /// Those of [`Self::touching`] on either support.
    ///
    /// # Cost
    /// Twice that of [`Self::touching`].
    fn balls_beside(&self, line: &CentreLine, r: [f64; 3], x0: [f64; 4]) -> Result<[Touching<3>; 2], SolveError> {
        let on_line = [line.along.cross(line.normal), line.along].map(|across| Condition {
            of: PointOfBall::Centre,
            across,
            level: line.place.dot(across),
        });
        let touching = |side: usize| self.touching(side, r, &on_line, Vec2::new(x0[2 * side], x0[2 * side + 1]));
        Ok([touching(0)?, touching(1)?])
    }

    /// The point of a ball on the support `side` that tells its place across the edge: the contact point, and on a
    /// support by a curve, whose contact point moves along the curve alone, the centre of the ball.
    fn tells_across(&self, side: usize) -> PointOfBall {
        match self.definition.support_at(side) {
            BlendSupport::Surface(..) => PointOfBall::Contact,
            BlendSupport::Curve(_) => PointOfBall::Centre,
        }
    }

    /// The cross section at u of the ball `model` beside a run-out, from the start `x0` of its unknowns, on their
    /// sheet; with the second derivative by u of the centre of its ball (as [`Self::ball_acceleration`]). See the
    /// module for what is modelled and why.
    ///
    /// 1. **Place across the edge.** At the part f of the way h from the anchor uₐ to the end the ball lies at
    ///    P = E + c₀ + c₁·f + c₂·f² + c₃·f³ across the edge, with E the point of the guide. c₀ to c₂ are the place, the
    ///    motion and the acceleration of the ball at the anchor against the guide, c₃ lets P end at the ball of the
    ///    limit. So P goes on with two derivatives from the cross sections before the anchor.
    /// 2. **Direction across the edge.** W = T × N, with the tangent T of the guide and the normal N of both supports,
    ///    which turns from that at the anchor to that at the end in proportion to f.
    /// 3. **Centre on each support by itself** ([`Self::balls_beside`]): at the distance r from the support, in the
    ///    plane across the guide and at the place P in the direction W.
    /// 4. **Ball.** The middle B between both centres. They lie apart by what the supports lack to hold one ball there.
    /// 5. **Contact points on the supports.** In the plane of the cross section, (X − B)·B′ = −r·r′, and across it
    ///    where the ball of step 3 touches the support ([`Self::tells_across`]), moved by the slip of the limit times
    ///    f³. So both come together at the end, although the supports still open a little there where they are tangent
    ///    only within a tolerance. Between two surfaces that turn the other way both lie at one place ([`in_order`]).
    ///    In space they are the points of the circle of the cross section next to those places
    ///    ([`Self::contact_on_support`] has those on the supports).
    ///
    /// # Errors
    /// Those of [`Self::touching`] on either support; [`SolveError::NotConverged`] where both centres lie farther
    /// apart than the largest local tolerance: no ball touches both supports there within what a model may carry; that
    /// of [`in_order`]; [`SolveError::Singular`] where the ball stands still.
    ///
    /// # Cost
    /// Four times that of [`Self::touching`].
    pub(super) fn modelled(
        &self,
        model: &ModelledBall,
        u: f64,
        x0: [f64; 4],
    ) -> Result<(SectionSolution, Vec3), SolveError> {
        let r = self.radius(u)?;
        let line = self.line_beside(model, u)?;
        let alone = self.balls_beside(&line, r, x0)?;
        let [left, right] = [0, 1].map(|side| alone[side].centre);
        if exceeds_local_tolerance(left.at(0).dist(right.at(0))) {
            return Err(SolveError::NotConverged);
        }
        let ball = left.plus(right).times(Jet::constant(0.5));
        // The plane of the cross section, (X − B)·B′ = −r·r′, in the unit direction of the motion.
        let motion = Jet3::of([ball.at(1), ball.at(2)]);
        let by_speed = motion.reciprocal_length().ok_or(SolveError::Singular)?;
        let along = motion.times(by_speed);
        let growing = Jet::new([r[0] * r[1], r[1] * r[1] + r[0] * r[2]]).times(by_speed);
        let part = model.part(u);
        let slipped = part.times(part).times(part).lower::<2>();
        let across = along.cross(line.normal.lower());
        let tells = [0, 1].map(|side| self.tells_across(side));
        let told = [0, 1].map(|side| {
            let slip = Jet3::of([model.slip[side], Vec3::ZERO]).times(slipped);
            alone[side].point(tells[side]).lower().plus(slip).dot(across)
        });
        // The centre of the ball and a contact point of it have no order across the edge.
        let places = match tells {
            [PointOfBall::Contact, PointOfBall::Contact] => in_order(told)?,
            [PointOfBall::Centre, _] | [_, PointOfBall::Centre] => told,
        };
        let contact = |side: usize| {
            let conditions = [
                Condition {
                    of: PointOfBall::Contact,
                    across: along,
                    level: ball.lower().dot(along).minus(growing),
                },
                Condition {
                    of: tells[side],
                    across,
                    level: places[side],
                },
            ];
            self.touching(side, r, &conditions, alone[side].place[0])
        };
        let on = [contact(0)?, contact(1)?];
        let on_circle = |side: usize| {
            let to = on[side].contact.at(0) - ball.at(0);
            let to = to.normalized().ok_or(SolveError::NotConverged)?;
            Ok::<_, SolveError>(ball.at(0) + to * r[0])
        };
        let unknowns = |k: usize| {
            let [left, right] = [0, 1].map(|side| on[side].place[k]);
            [left.x, left.y, right.x, right.y]
        };
        let solution = SectionSolution {
            u,
            x: unknowns(0),
            rate: unknowns(1),
            ball: ball.at(0),
            ball_rate: ball.at(1),
            radius: r[0],
            radius_rate: r[1],
            radius_accel: r[2],
            contacts: [on_circle(0)?, on_circle(1)?],
            contact_rates: [0, 1].map(|side| on[side].contact.at(1)),
        };
        Ok((solution, ball.at(2)))
    }

    /// The anchor of the run-out at `end` ([`BesideRunOut::Solved`], [`ModelledBall::way`]): a conditioned cross
    /// section ([`Self::is_conditioned`]) next to the part of the way to the end where the cross sections are not,
    /// found by bisection between `inner`, conditioned, and `unconditioned`, the place of the first cross section
    /// towards the end that is not (a break of the edge, or the end itself). The cross sections `known` on the way,
    /// from the far one towards the end, narrow that bracket first as places of the bisection would: one between that
    /// is conditioned becomes the anchor, the first one that is not its other side. The bisection stops once the way
    /// left between them is at most the distance of the place not conditioned from the end, so the stretch from the
    /// anchor to the end is at most [`RUN_OUT_ANCHOR_REACH`] times the part of it known not to be conditioned. Where
    /// `unconditioned` already lies so, the anchor is `inner` itself: a trace that halves its spans towards the end
    /// keeps its last conditioned break.
    ///
    /// # Preconditions
    /// `inner` is a cross section of the range, `unconditioned` lies between it and `end` or is `end`, and the cross
    /// section at `unconditioned`, other than at `end`, is not conditioned. `known` are cross sections of the march from
    /// `inner` towards the end, in the order of their distance from it, the farthest first; those outside the bracket
    /// are passed over. An `inner` that is not conditioned itself (the start of the march, where no break before the
    /// end is) stays the anchor unless the bisection finds a conditioned one nearer to the end.
    ///
    /// # Errors
    /// [`SolveError`] where the march to a place of the bisection fails.
    ///
    /// # Cost
    /// An evaluation of both supports per cross section known within the bracket; a march and such an evaluation per
    /// halving, log₂ of the bracket over the part of the way that is not conditioned; none where `unconditioned` lies
    /// close enough to the end.
    pub(super) fn run_out_anchor<'k>(
        &self,
        end: f64,
        (inner, unconditioned): (SectionSolution, f64),
        known: impl Iterator<Item = &'k SectionSolution>,
    ) -> Result<SectionSolution, SolveError> {
        let from_end = |u: f64| (end - u).abs();
        // Places of one march towards the end, constructed: their order is that of their distances from it.
        let nearer = |a: f64, b: f64| {
            compare_exact(
                from_end(a),
                from_end(b),
                "places of one march towards the end, constructed: their order is that of the march",
            ) == Ordering::Less
        };
        let (mut anchor, mut beyond) = (inner, unconditioned);
        for s in known {
            if !(nearer(s.u, anchor.u) && nearer(beyond, s.u)) {
                continue;
            }
            if self.is_conditioned(s) {
                anchor = *s;
            } else {
                beyond = s.u;
                break;
            }
        }
        loop {
            // Places of the bisection, constructed: within the bound either side gives a stretch short enough.
            let (bracket, not_conditioned) = ((beyond - anchor.u).abs(), from_end(beyond));
            if compare_exact(
                bracket,
                (RUN_OUT_ANCHOR_REACH - 1.0) * not_conditioned,
                "places of a bisection against its bound, constructed: at either side the stretch is short enough",
            ) != Ordering::Greater
            {
                return Ok(anchor);
            }
            let middle = (anchor.u + beyond) / 2.0;
            // Halved down to the resolution of the parameter, the bisection has nothing left to tell apart.
            if same_parameter(middle, anchor.u) || same_parameter(middle, beyond) {
                return Ok(anchor);
            }
            let at = self.march(&anchor, middle)?;
            if self.is_conditioned(&at) {
                anchor = at;
            } else {
                beyond = middle;
            }
        }
    }
}
