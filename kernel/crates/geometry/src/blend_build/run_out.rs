//! The ends of a blend where its supports become tangent: whether the offsets collapse there, and the limit of the
//! cross section at such an end from the cross sections beside it.

use std::cmp::Ordering;

use pm_numerics::{
    ANGULAR_RESOLUTION, Comparison, SolveError, Vec2, Vec3, classify, compare_exact, compare_with_tolerance,
    same_parameter, sqrt,
};

use super::Build;
use super::system::CONDITIONED_CORRECTOR_TARGET;
use crate::blend_surface::{RunOutSection, SectionSolution};

/// The weights of the derivative at the end of a range from values there and at 1, 2, 3 and 4 steps beside it, over the
/// step: the polynomial of degree 4 through them, differentiated at the end, exact up to that degree.
const RUN_OUT_END_RATE: [f64; 5] = [-25.0 / 12.0, 4.0, -3.0, 4.0 / 3.0, -1.0 / 4.0];

/// The step of [`RUN_OUT_END_RATE`] as a fraction of the stretch from a run-out to the last break of the edge before
/// it at which the cross section is conditioned ([`RUN_OUT_CONDITIONED_OPENING_SQUARED`]). Its error falls with the
/// fifth power of the step and the system is conditioned like the inverse of the opening, which grows with the
/// distance from the end, so the cross sections lie where the fit would place its nodes after a few halvings; 32 gives
/// a step of about 3 % of the stretch, where the opening of a stretch that closes linearly still is 3 % of its largest.
const RUN_OUT_SPAN_DIVISOR: f64 = 32.0;

/// The square of the least opening of the supports at a break of the edge beside a run-out up to which the stretch of
/// [`RUN_OUT_SPAN_DIVISOR`] reaches: the opening is the sine of the angle between the normals of both supports at the
/// contact points, which closes to 0 at the run-out. The system of the cross section is conditioned like the inverse of
/// the opening there, so a solution carries what is left of its residual times 1 / opening in its point, and its
/// derivatives by u, solved with its Jacobian off by that error of the point, carry it times 1 / opening². For those
/// rates to stay within the accuracy of the fit, the opening² must be at least [`CONDITIONED_CORRECTOR_TARGET`] /
/// [`pm_numerics::FIT_ACCURACY`], 10⁻⁵ (an opening of 3 · 10⁻³): where it is, the system resolves the motion of the
/// circle that the differences at the end extrapolate.
///
/// Why: a trace of an edge that ends where its supports become tangent refines its spans towards that singular end,
/// and its last span set the step of the rates at the end. On the rim rounded up to the tangent point of its wall with
/// a boss that span was 2.4 · 10⁻⁵ long, with an opening of 2 · 10⁻⁶ at its break: the cross sections beside the end
/// turned the plane of the circle by up to 30°, the limit at the run-out came out 12.6° off the cross sections before
/// them, and the fitted circle left its radius (|Y| up to 1.8 for r = 1.5875) and folded beside the band, which only
/// the band was measured against. Every intersection with the surface there subdivided down to its limit.
const RUN_OUT_CONDITIONED_OPENING_SQUARED: f64 = CONDITIONED_CORRECTOR_TARGET / pm_numerics::FIT_ACCURACY;

impl Build<'_> {
    /// Whether the ball at the run-out at `end` has no neighbours: at the point of the parameters `seeds` the offset of
    /// a support by the radius there collapses to a curve, the centre of curvature of a cylinder or a sphere of the
    /// radius of the ball. A mitre of two rounds of the radius of the blend has such an end, the offsets of both being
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

    /// Whether the cross section of the solution `s` beside a run-out resolves the motion of its circle: the opening of the supports at its contact points, the sine of the angle between their normals, at
    /// least √[`RUN_OUT_CONDITIONED_OPENING_SQUARED`]. A support with a pole at a contact point gives no opening, and
    /// the cross section counts as not conditioned.
    ///
    /// # Cost
    /// An evaluation of each support with its first derivatives.
    pub(super) fn is_conditioned(&self, s: &SectionSolution) -> bool {
        let (Some(a), Some(b)) = (
            self.support_point(0, s.x[0], s.x[1]),
            self.support_point(1, s.x[2], s.x[3]),
        ) else {
            return false;
        };
        // The opening is a sine measured from two normals, against a bound of conditioning: within the angular
        // resolution of the bound either side serves, and the bound is the decision.
        match compare_with_tolerance(
            a.normal.cross(b.normal).length(),
            sqrt(RUN_OUT_CONDITIONED_OPENING_SQUARED),
            ANGULAR_RESOLUTION,
        ) {
            Comparison::Greater | Comparison::Within => true,
            Comparison::Less => false,
        }
    }

    /// The limit of the cross section at the end `k` of [t0, t1], where the supports touch in the point of the
    /// parameters `seeds`: the system is singular there, its centre S + σ·r·n and contact points are known in closed
    /// form, and the motion of the centre, of the circle and of the contact points are the limits of those of the cross
    /// sections that come up to it. All of these are analytic in u across the end, though the Jacobian is not
    /// invertible there, so they follow from [`RUN_OUT_END_RATE`] over cross sections beside the end, at a step of
    /// [`RUN_OUT_SPAN_DIVISOR`] of the stretch from the end to the break of the edge nearest to it up to which every
    /// break from `first` on is conditioned ([`RUN_OUT_CONDITIONED_OPENING_SQUARED`]), from `first` itself where the
    /// first break is not.
    ///
    /// Decision: the stretch up to the last conditioned break, not the last span of the edge. A trace of an edge that
    /// ends at the tangent point of its supports refines its spans towards that singular end, so the last span can lie
    /// wholly where the system resolves no rate: 2.4 · 10⁻⁵ long on the rim rounded up to the tangent point of its wall
    /// with a boss, whose rate at the end came out 12.6° off the cross sections before it. Over the stretch the edge
    /// joins its pieces at least C2 (a trace) and the differences hold to the order of that join; their accuracy is
    /// decided by the fit, which measures its last span at its middle. Rejected: the closed form of the second order
    /// (below); leaving the breaks of the stretch out of the nodes of the fit, which smoothed the circles further but
    /// stalled the fit of the round of r = 1 of a partly revolved region (a trace joins its pieces only C2, and the
    /// contact points missed the accuracy beside such a join).
    ///
    /// Decision: rates from differences at the run-out alone, against the rule of closed forms for the nodes of the fit
    /// ([`Self::fit_over`]). The second order of the singular system would need the second fundamental forms of both
    /// offset supports for the direction of the spine (the root of a quadratic form) and, for the frame of the circle,
    /// its third order. Differences here decide no accuracy: every span of the fit is measured at its middle against an
    /// exact cross section, and a worse rate at the end only halves the last span further. Rejected: stopping the fit
    /// short of the end, which leaves a gap in the surface for a band that has no width there but a real extent.
    ///
    /// # Errors
    /// [`SolveError`] where a cross section beside the end has no solution, or a support has a pole at `seeds`.
    ///
    /// # Cost
    /// A march through the spans of the edge from `first` and through [`RUN_OUT_END_RATE`]`.len() − 1` cross sections.
    pub(super) fn run_out_section(
        &self,
        k: usize,
        seeds: [Vec2; 2],
        first: SectionSolution,
    ) -> Result<RunOutSection, SolveError> {
        let (end, breaks) = (
            if k == 0 {
                self.definition.t0()
            } else {
                self.definition.t1()
            },
            self.course().spans(self.definition.t0(), self.definition.t1()),
        );
        // Through the breaks between the start of the march and the end of the range, then the cross sections beside the
        // end from the far one in.
        let mut towards: Vec<f64> = breaks
            .iter()
            .copied()
            .filter(|&b| {
                let between = |lo: f64, hi: f64| {
                    compare_exact(lo, b, "a break of the edge against the end of a march") == Ordering::Less
                        && compare_exact(b, hi, "a break of the edge against the end of a march") == Ordering::Less
                };
                if k == 0 {
                    between(end, first.u)
                } else {
                    between(first.u, end)
                }
            })
            .collect();
        if k == 0 {
            towards.reverse();
        }
        // The march goes on through the breaks that are not conditioned, as the path to the cross sections beside.
        let mut path = vec![first];
        let (mut inner, mut conditioned) = (first, true);
        for u in towards {
            let at = self.march(&path[path.len() - 1], u, 0)?;
            conditioned = conditioned && self.is_conditioned(&at);
            if conditioned {
                inner = at;
            }
            path.push(at);
        }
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
            at = self.march(&at, end + step * j as f64, 0)?;
            beside.push(at);
        }
        beside.reverse();
        let place = |side: usize| {
            let near = Vec2::new(beside[0].x[2 * side], beside[0].x[2 * side + 1]);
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
        let anchor = (inner, self.accelerations(&inner)?.1);
        Ok(RunOutSection { solution, rate, anchor })
    }
}
