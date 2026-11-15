//! The ends of a blend where its supports become tangent: whether the offsets collapse there, and the limit of the
//! cross section at such an end from the cross sections beside it.

use std::cmp::Ordering;

use pm_geometry::{RunOutSection, SectionSolution};
use pm_numerics::{
    ANGULAR_RESOLUTION, Comparison, SolveError, Vec2, Vec3, classify, compare_exact, compare_with_tolerance,
    same_parameter, sqrt,
};

use super::Build;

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
/// in mm: a thousandth of [`pm_numerics::CORRECTOR_TARGET`], below the target that keeps its points accurate
/// ([`Build::conditioned_target`]). The anchor of a run-out extrapolates the rates of the cross sections beside the end
/// ([`RUN_OUT_CONDITIONED_OPENING_SQUARED`]), and a rate carries the residual times 1 / opening², the point only times
/// 1 / opening: a residual that keeps the point within its target leaves the rates off by up to the target over the
/// opening, 4 · 10⁻⁶ mm at the opening of the anchor. A blend of r = 20 on two tubes of 7.25 mm stalled on its last
/// span at 8 · 10⁻⁶ mm with the plain target.
///
/// A Newton step more costs little: Newton converges quadratically there.
pub(super) const RUN_OUT_CORRECTOR_TARGET: f64 = pm_numerics::CORRECTOR_TARGET / 1000.0;

/// The square of the least opening of the supports at a break of the edge beside a run-out up to which the stretch of
/// [`RUN_OUT_SPAN_DIVISOR`] reaches: the opening is the sine of the angle between the normals of both supports at the
/// contact points, which closes to 0 at the run-out. The system of the cross section is conditioned like the inverse of
/// the opening there, so a solution carries what is left of its residual times 1 / opening in its point, and its
/// derivatives by u, solved with its Jacobian off by that error of the point, carry it times 1 / opening². For those
/// rates to stay within the accuracy of the fit, the opening² must be at least [`RUN_OUT_CORRECTOR_TARGET`] /
/// [`pm_numerics::FIT_ACCURACY`], 10⁻⁵ (an opening of 3 · 10⁻³): where it is, the system resolves the motion of the
/// circle that the differences at the end extrapolate.
///
/// Why: a trace of an edge that ends where its supports become tangent refines its spans towards that singular end,
/// and its last span set the step of the rates at the end. On the rim rounded up to the tangent point of its wall with
/// a boss that span was 2.4 · 10⁻⁵ long, with an opening of 2 · 10⁻⁶ at its break: the cross sections beside the end
/// turned the plane of the circle by up to 30°, the limit at the run-out came out 12.6° off the cross sections before
/// them, and the fitted circle left its radius (|Y| up to 1.8 for r = 1.5875) and folded beside the band, which only
/// the band was measured against. Every intersection with the surface there subdivided down to its limit.
const RUN_OUT_CONDITIONED_OPENING_SQUARED: f64 = RUN_OUT_CORRECTOR_TARGET / pm_numerics::FIT_ACCURACY;

/// How long the stretch from the anchor of a run-out ([`Build::run_out_anchor`]) to the end may be at most, as a
/// multiple of the part of it next to the end that is known not to be conditioned: the bisection between the anchor
/// and that part stops once what lies between them is no longer than that part, so the stretch is at most twice it.
///
/// Why: the motion of the ball beside the run-out is modelled over the stretch by a quadratic ([`Build::node`]),
/// whose error in the velocity is B⁗ / 6 · (u − uₐ)² · (u − t): it vanishes at the end, but its slope there, the error
/// of the acceleration that turns the plane of the circle, grows with the square of the stretch. Bounded by the part
/// that is not conditioned, the stretch is of the size of the part where the model is needed at all. 2: the bisection
/// stops once its bracket is no longer than the part known not to be conditioned, so the anchor lies at most that far
/// beyond it.
const RUN_OUT_ANCHOR_REACH: f64 = 2.0;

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
    /// first break is not. The anchor of the model of the motion of the ball beside the end lies from there on, next to
    /// where the cross sections are no longer conditioned ([`Self::run_out_anchor`]).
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
    /// A march through the spans of the edge from `first` and through [`RUN_OUT_END_RATE`]`.len() − 1` cross sections;
    /// that of [`Self::run_out_anchor`].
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
        let anchor = self.run_out_anchor(end, (inner, unconditioned), beside.iter().rev())?;
        let anchor = (anchor, self.accelerations(&anchor)?.1);
        Ok(RunOutSection { solution, rate, anchor })
    }

    /// The anchor of the run-out at `end` ([`RunOutSection::anchor`]): a conditioned cross section
    /// ([`Self::is_conditioned`]) next to the part of the way to the end where the cross sections are not, found by
    /// bisection between `inner`, conditioned, and `unconditioned`, the place of the first cross section towards the
    /// end that is not (a break of the edge, or the end itself). The cross sections `known` on the way, from the far one
    /// towards the end, narrow that bracket first as places of the bisection would: one between that is conditioned
    /// becomes the anchor, the first one that is not its other side. The bisection stops once the way left between them
    /// is at most the distance of the place not conditioned from the end, so the stretch from the anchor to the end is
    /// at most [`RUN_OUT_ANCHOR_REACH`] times the part of it known not to be conditioned. Where `unconditioned` already
    /// lies so, the anchor is `inner` itself: a trace that halves its spans towards the end keeps its last conditioned
    /// break.
    ///
    /// Why: the stretch the motion of the ball is modelled over ([`Self::node`]) must be short, since the error of the
    /// model grows with its square (see the constant). The breaks of the edge bound it only where they crowd at the
    /// end, as on a trace; an edge of one span puts its last conditioned break, or else the start of the march, at the
    /// middle of the edge. On the round of r = 5 along a loft rail of one span over [0, 121.8] that runs out at its
    /// end, the anchor lay at 60.9, the modelled velocity of the ball left the true one by 2 · 10⁻⁵ within 0.05 of the
    /// end, the fitted circle missed the contact points by 3.5 · 10⁻⁵ there, the fit stalled and the blend failed as
    /// unsupported; the cross sections there were not conditioned over the last 0.06 only.
    ///
    /// Decision: a bisection of the way, not the breaks of the edge refined towards the end, which are a property of
    /// the curve and not of the conditioning, and not the nodes of the fit, which are asked one by one and each would
    /// need the anchor before it.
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
