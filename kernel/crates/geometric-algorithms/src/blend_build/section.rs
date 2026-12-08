//! The cross section of a blend from a solution of its system: the circle or the chord with its contact points, its
//! derivatives by u in closed form for the nodes of the fit, and its deviation from a fitted point.

use std::cmp::Ordering;

use pm_geometry::{
    BlendGuide, BlendStart, ContactPoint, CrossSection, DomainLimit, MIN_CHORD_WIDTH, SectionPoint, SectionSolution,
};
use pm_numerics::{
    Comparison, LINEAR_RESOLUTION, MODEL_EXTENT, Placement, Range, SolveError, Vec2, Vec3, atan2, classify,
    compare_exact, compare_with_tolerance, largest_exact, sin_cos, sqrt,
};

use super::Build;

/// The characteristic circle of the balls at a solution of the system, with the places of its contact points on it
/// ([`Build::circle_of`]).
///
/// Invariant: `e` and `across` are perpendicular unit vectors, both perpendicular to the motion of the ball; `rho` > 0.
/// Established by [`Build::circle_of`].
struct SectionCircleOf {
    /// The centre of the circle.
    centre: Vec3,
    /// The shoulder direction: towards the edge, at place 0.
    e: Vec3,
    /// The direction at place π/2.
    across: Vec3,
    /// The radius of the circle.
    rho: f64,
    /// The places of the contact points, left and right: their angles about the centre from `e`.
    places: [f64; 2],
}

impl Build<'_> {
    /// The derivative by u of the point of the fit of a solution ([`Self::fit_point`]): of the centre M, the radius
    /// vectors X and Y and the parameters of the contact points, in closed form from the solution and its second
    /// order ([`Self::accelerations`]). With a = B′ / |B′|, σ = |B′|: a′ = (B″ − a (a·B″)) / σ; the offset c = −r·r′ /
    /// σ has c′ = −(r′² + r·r″) / σ + r·r′·(a·B″) / σ²; M = B + a·c, ρ = √(r² − c²) with ρ′ = (r·r′ − c·c′) / ρ; the
    /// shoulder direction e = w / |w| with w = (E − M) − a (a·(E − M)) has e′ = (w′ − e (e·w′)) / |w|; X = ρ·e,
    /// Y = ρ·(e × a). The parameters move by the rates of the solution, dx/du.
    ///
    /// # Preconditions
    /// The solution has a cross section ([`Self::cross_section`]).
    ///
    /// # Errors
    /// As for [`Self::accelerations`].
    ///
    /// # Cost
    /// That of [`Self::accelerations`] and a first derivative of the edge.
    pub(crate) fn section_rate(&self, s: &SectionSolution) -> Result<SectionPoint, SolveError> {
        if let Some(limit) = self.run_out_at(s.u) {
            return Ok(limit.rate);
        }
        if self.definition.is_chord() {
            return self.chord_rate(s);
        }
        let (_, ball_accel) = self.accelerations(s)?;
        Ok(self.circle_rate(s, ball_accel))
    }

    /// The point of the fit at a node and its derivative by u ([`Self::fit_point`], [`Self::section_rate`]) of the
    /// solution `s`. A node takes the motion of its own cross section wherever that resolves it
    /// ([`Self::resolves_its_motion`], by the residual its solve reached). Only where it does not, inside the stretch
    /// from the anchor of a run-out ([`RunOutSection::anchor`]) to the end, the motion of the ball is modelled:
    /// B′(u) = B′ₐ + B″ₐ·(u − uₐ) + Δ·((u − uₐ) / h)², h = t − uₐ, the quadratic with the velocity and the
    /// acceleration of the ball at the anchor and the velocity of the limit at the end t, whose Δ = B′ₜ − B′ₐ − B″ₐ·h.
    /// The centre, the contact points and their rates stay those of the solution. So the order in which the supports
    /// touch at the end, which sets how long the stretch whose cross sections are not conditioned is, decides nothing:
    /// a node there takes the model only where its own motion is not known.
    ///
    /// # Errors
    /// Those of [`Self::fit_point`] and [`Self::section_rate`].
    ///
    /// # Cost
    /// That of [`Self::section_rate`]; inside the stretch of a run-out an evaluation of the system of the solution in
    /// addition.
    pub(super) fn node(&self, s: &SectionSolution) -> Result<[SectionPoint; 2], SolveError> {
        let anchored = [self.definition.t0(), self.definition.t1()]
            .into_iter()
            .zip(self.data.run_outs())
            .find_map(|(end, limit)| {
                let limit = limit.as_ref()?;
                let (anchor, accel) = limit.anchor;
                // Strictly between the anchor and the end, by the fraction of the stretch: the end is the limit
                // itself, the anchor a node of its own.
                let h = end - anchor.u;
                let f = (s.u - anchor.u) / h;
                let inside = compare_exact(f, 0.0, "a place on the stretch of a run-out, of one parameter")
                    == Ordering::Greater
                    && compare_exact(f, 1.0, "a place on the stretch of a run-out, of one parameter") == Ordering::Less;
                (inside && !self.definition.is_chord() && !self.resolves_its_motion(s)).then(|| {
                    let delta = limit.solution.ball_rate - anchor.ball_rate - accel * h;
                    let d = s.u - anchor.u;
                    (
                        anchor.ball_rate + accel * d + delta * (f * f),
                        accel + delta * (2.0 * f / h),
                    )
                })
            });
        match anchored {
            Some((ball_rate, ball_accel)) => {
                let modelled = SectionSolution { ball_rate, ..*s };
                Ok([self.fit_point(&modelled)?, self.circle_rate(&modelled, ball_accel)])
            }
            None => Ok([self.fit_point(s)?, self.section_rate(s)?]),
        }
    }

    /// The derivative by u of the point of the fit of the solution `s` on a circle ([`Self::section_rate`]), with
    /// `ball_accel` the second derivative of its ball.
    ///
    /// # Preconditions
    /// As for [`Self::section_rate`].
    fn circle_rate(&self, s: &SectionSolution, ball_accel: Vec3) -> SectionPoint {
        let (r, r1, r2) = (s.radius, s.radius_rate, s.radius_accel);
        let speed = s.ball_rate.length();
        let a = s.ball_rate * (1.0 / speed);
        let speed_rate = a.dot(ball_accel);
        let a_rate = (ball_accel - a * speed_rate) * (1.0 / speed);
        let c = -r * r1 / speed;
        let c_rate = -(r1 * r1 + r * r2) / speed + r * r1 * speed_rate / (speed * speed);
        let centre = s.ball + a * c;
        let centre_rate = s.ball_rate + a_rate * c + a * c_rate;
        let rho = sqrt(r * r - c * c);
        let rho_rate = (r * r1 - c * c_rate) / rho;
        let ed = self.edge_course().derivatives(s.u, 1);
        let (to_edge, to_edge_rate) = (ed.at(0) - centre, ed.at(1) - centre_rate);
        let along = a.dot(to_edge);
        let w = to_edge - a * along;
        let w_rate = to_edge_rate - a_rate * along - a * (a_rate.dot(to_edge) + a.dot(to_edge_rate));
        let length = w.length();
        let e = w * (1.0 / length);
        let e_rate = (w_rate - e * e.dot(w_rate)) * (1.0 / length);
        let across = e.cross(a);
        let across_rate = e_rate.cross(a) + e.cross(a_rate);
        SectionPoint {
            centre: centre_rate,
            x: e * rho_rate + e_rate * rho,
            y: across * rho_rate + across_rate * rho,
            left: Vec2::new(s.rate[0], s.rate[1]),
            right: Vec2::new(s.rate[2], s.rate[3]),
        }
    }

    /// The derivative by u of the point of the fit of a chord, in closed form from the first order of the solution:
    /// with d = R − L and x = d / |d|, M′ = (L′ + R′) / 2, X′ = d′ / 2, x′ = (d′ − x (x·d′)) / |d|; for the normal
    /// y = w / |w| with w = (M − B) − x (x·(M − B)), w′ = (M − B)′ − x′ (x·(M − B)) − x (x′·(M − B) + x·(M − B)′) and
    /// y′ = (w′ − y (y·w′)) / |w|. The parameters move by the rates of the solution.
    ///
    /// # Preconditions
    /// The solution has a cross section ([`Self::cross_section`]).
    ///
    /// # Errors
    /// [`SolveError::Singular`] where the contact points or the centre and the chord coincide, which the precondition
    /// leaves only to rounding.
    ///
    /// # Cost
    /// O(1): the first order of the solution is at hand, without the second order a circle needs.
    fn chord_rate(&self, s: &SectionSolution) -> Result<SectionPoint, SolveError> {
        let d = s.contacts[1] - s.contacts[0];
        let d_rate = s.contact_rates[1] - s.contact_rates[0];
        let width = d.length();
        let x = d.normalized().ok_or(SolveError::Singular)?;
        let x_rate = (d_rate - x * x.dot(d_rate)) * (1.0 / width);
        let middle_rate = (s.contact_rates[0] + s.contact_rates[1]) * 0.5;
        let to = (s.contacts[0] + s.contacts[1]) * 0.5 - s.ball;
        let to_rate = middle_rate - s.ball_rate;
        let along = x.dot(to);
        let w = to - x * along;
        let w_rate = to_rate - x_rate * along - x * (x_rate.dot(to) + x.dot(to_rate));
        let y = w.normalized().ok_or(SolveError::Singular)?;
        Ok(SectionPoint {
            centre: middle_rate,
            x: d_rate * 0.5,
            y: (w_rate - y * y.dot(w_rate)) * (1.0 / w.length()),
            left: Vec2::new(s.rate[0], s.rate[1]),
            right: Vec2::new(s.rate[2], s.rate[3]),
        })
    }

    /// The cross section of a solution on a chord, whose contact points lie on the sides of the shoulder
    /// ([`Self::cross_section`]): the line through them, see the module.
    ///
    /// # Errors
    /// [`SolveError::NotConverged`] where the contact points lie closer than [`MIN_CHORD_WIDTH`], or the centre lies on
    /// the line through them: the supports have become tangent, and the chord has no side away from the centre.
    ///
    /// # Cost
    /// O(1).
    fn chord_section(&self, s: &SectionSolution) -> Result<CrossSection, SolveError> {
        let d = s.contacts[1] - s.contacts[0];
        match classify(d.length(), MIN_CHORD_WIDTH) {
            Comparison::Greater => {}
            Comparison::Less | Comparison::Within => return Err(SolveError::NotConverged),
        }
        let centre = (s.contacts[0] + s.contacts[1]) * 0.5;
        let along = d.normalized().ok_or(SolveError::NotConverged)?;
        let to = centre - s.ball;
        let w = to - along * along.dot(to);
        match classify(w.length(), LINEAR_RESOLUTION) {
            Comparison::Greater => {}
            Comparison::Less | Comparison::Within => return Err(SolveError::NotConverged),
        }
        let y = w.normalized().ok_or(SolveError::NotConverged)?;
        let contact = |side: usize, v: f64| ContactPoint {
            position: s.contacts[side],
            uv: Vec2::new(s.x[2 * side], s.x[2 * side + 1]),
            v,
        };
        Ok(CrossSection {
            ball: s.ball,
            centre,
            x: d * 0.5,
            y,
            contacts: [contact(0, -1.0), contact(1, 1.0)],
            contact_rates: s.contact_rates,
        })
    }

    /// Whether `u` lies beyond [t0, t1], on a continuation of the surface.
    fn beyond_the_range(&self, u: f64) -> bool {
        Range::new(self.definition.t0(), self.definition.t1()).holds(u) != Placement::Within
    }

    /// The cross section of a solution: the characteristic circle of the balls ([`Self::circle_of`]) with both contact
    /// points on their sides of its shoulder; where a spine guides the cross sections ([`BlendGuide::Spine`]), with the
    /// contact points in their order around the circle, the left one first: the edge lies on its supports only within
    /// its tolerance, and beside the run-out at which the spine ends the band is narrower than that, so the point of
    /// the edge tells no side there.
    ///
    /// # Errors
    /// [`SolveError::NotConverged`] where there is no circle ([`Self::circle_of`]), or the contact points lie on the
    /// wrong sides of the shoulder, on a spine in the wrong order.
    pub(super) fn cross_section(&self, s: &SectionSolution) -> Result<CrossSection, SolveError> {
        let circle = self.circle_of(s)?;
        let [vl, vr] = circle.places;
        let rho = circle.rho;
        // Each contact point on its side of the shoulder by more than the linear resolution along the circle (the
        // place times the radius); within it the point lies at the shoulder, and the sides are not decided, unless the
        // surface runs out, where both contact points come up to the shoulder.
        let (left, right) = match self.definition.guide() {
            BlendGuide::Edge => (
                classify(vl * rho, LINEAR_RESOLUTION),
                classify(vr * rho, LINEAR_RESOLUTION),
            ),
            // The width of the band along the circle, against the resolution as each side is: the left contact point
            // lies before the right one as it lies before the shoulder on the edge.
            BlendGuide::Spine(_) => match classify((vr - vl) * rho, LINEAR_RESOLUTION) {
                Comparison::Greater => (Comparison::Less, Comparison::Greater),
                Comparison::Within => (Comparison::Within, Comparison::Within),
                Comparison::Less => (Comparison::Greater, Comparison::Less),
            },
        };
        // Only over the range of the surface, where its ends are known: a continuation beyond the far end of a surface
        // that runs out at its other end, where the supports become tangent once more, has no section there, like any
        // other surface. No limit section holds the fit at such a place, and the plane of the circle turns freely there
        // as the band closes (see [`Self::section_deviation`]).
        let runs_out = matches!(self.definition.start(), BlendStart::RunOuts(_)) && !self.beyond_the_range(s.u);
        match (left, right) {
            (Comparison::Less, Comparison::Greater) => {}
            (Comparison::Less | Comparison::Within, Comparison::Greater | Comparison::Within) if runs_out => {}
            (Comparison::Within | Comparison::Greater, _) | (_, Comparison::Less | Comparison::Within) => {
                return Err(SolveError::NotConverged);
            }
        }
        if self.definition.is_chord() {
            return self.chord_section(s);
        }
        // At the run-out itself both contact points lie at the shoulder by definition, with what rounding leaves of it.
        let (vl, vr) = if self.run_out_at(s.u).is_some() {
            (0.0, 0.0)
        } else {
            (vl, vr)
        };
        let (x, y) = (circle.e * rho, circle.across * rho);
        Ok(CrossSection {
            ball: s.ball,
            centre: circle.centre,
            x,
            y,
            contacts: [
                ContactPoint {
                    position: s.contacts[0],
                    uv: Vec2::new(s.x[0], s.x[1]),
                    v: vl,
                },
                ContactPoint {
                    position: s.contacts[1],
                    uv: Vec2::new(s.x[2], s.x[3]),
                    v: vr,
                },
            ],
            contact_rates: s.contact_rates,
        })
    }

    /// The signed lengths along the circle of the solution `s` from its shoulder point to its contact points, left and
    /// right ([`Self::circle_of`]): negative for a contact point on the left of the shoulder, positive on the right,
    /// where the cross section has each ([`Self::cross_section`]). Where the band is narrow, the shoulder point lies at
    /// the point of the edge moved along the motion of the ball into the plane of the circle, so these tell where the
    /// contact curves pass that point of the edge ([`GeometricAlgorithmsBlendSurface::contact_offsets`]).
    ///
    /// [`GeometricAlgorithmsBlendSurface::contact_offsets`]: crate::GeometricAlgorithmsBlendSurface::contact_offsets
    ///
    /// # Errors
    /// As for [`Self::circle_of`].
    ///
    /// # Cost
    /// O(1).
    pub(super) fn contact_offsets(&self, s: &SectionSolution) -> Result<[f64; 2], SolveError> {
        let circle = self.circle_of(s)?;
        Ok(circle.places.map(|v| v * circle.rho))
    }

    /// The characteristic circle of the balls at the solution `s`, before its contact points are checked against the
    /// shoulder ([`Self::cross_section`]): with a the direction of the motion of the ball, it lies in the plane
    /// perpendicular to a at the offset c = −r·r′ / |M′| from the ball, with radius ρ = √(r² − c²); for a constant
    /// radius c = 0. The shoulder direction e is the part of edge(u) − centre perpendicular to a, also where a spine
    /// guides the cross sections ([`BlendGuide::Spine`]), so that the cross sections of a blend that runs over its
    /// spine have the places v of those of the blend along the edge, at a joint as anywhere; the place of a contact
    /// point is its angle about the centre from e, growing towards e × a. The ball moves forward along the curve that
    /// guides the cross sections.
    ///
    /// # Errors
    /// [`SolveError::NotConverged`] where there is no circle: the ball does not move forward along the edge (the edge
    /// is more tightly curved than the radius), the radius changes faster than the ball moves, or the edge passes
    /// through the axis of the circle.
    ///
    /// # Cost
    /// O(1).
    fn circle_of(&self, s: &SectionSolution) -> Result<SectionCircleOf, SolveError> {
        let speed = s.ball_rate.length();
        // Only a speed of exactly zero leaves the ball no direction of motion.
        if compare_exact(speed, 0.0, "a length, not negative, whose zero alone has no direction") == Ordering::Equal {
            return Err(SolveError::NotConverged);
        }
        let a = s.ball_rate * (1.0 / speed);
        let Some(tangent) = self.course().derivative(s.u).normalized() else {
            return Err(SolveError::NotConverged);
        };
        // The ball moves forward along the edge by more than the linear resolution over the radius, the extent of
        // the cross section the direction of its motion tilts; within it the cross section is not decided.
        match a.side_within(tangent, s.radius, LINEAR_RESOLUTION) {
            Comparison::Greater => {}
            Comparison::Less | Comparison::Within => return Err(SolveError::NotConverged),
        }
        let c = -s.radius * s.radius_rate / speed;
        // An offset of the circle within the linear resolution of the radius leaves a circle of no radius.
        match compare_with_tolerance(c.abs(), s.radius, LINEAR_RESOLUTION) {
            Comparison::Less => {}
            Comparison::Within | Comparison::Greater => return Err(SolveError::NotConverged),
        }
        let rho = sqrt(s.radius * s.radius - c * c);
        let centre = s.ball + a * c;
        let to_edge = self.edge_course().eval(s.u) - centre;
        let e = (to_edge - a * a.dot(to_edge))
            .normalized()
            .ok_or(SolveError::NotConverged)?;
        let across = e.cross(a);
        let place = |p: Vec3| {
            let d = p - centre;
            atan2(d.dot(across), d.dot(e))
        };
        Ok(SectionCircleOf {
            centre,
            e,
            across,
            rho,
            places: [place(s.contacts[0]), place(s.contacts[1])],
        })
    }

    /// The point of the fit of a solution.
    pub(crate) fn fit_point(&self, s: &SectionSolution) -> Result<SectionPoint, SolveError> {
        let c = self.cross_section(s)?;
        Ok(SectionPoint {
            centre: c.centre,
            x: c.x,
            y: c.y,
            left: c.contacts[0].uv,
            right: c.contacts[1].uv,
        })
    }

    /// The deviation of a fitted point from an exact one, a bound over all v: |ΔM| + √(|ΔX|² + |ΔY|²), because
    /// |cos v · a + sin v · b| ≤ √(|a|² + |b|²).
    pub(crate) fn deviation(f: SectionPoint, e: SectionPoint) -> f64 {
        let (dx, dy) = (f.x - e.x, f.y - e.y);
        (f.centre - e.centre).length() + sqrt(dx.dot(dx) + dy.dot(dy))
    }

    /// The deviation of the fitted point `f` from the exact solution `s`: [`Self::deviation`], and on a surface that
    /// runs out how far the fitted circle lies from the ball of `s`, at both contact points and between them.
    ///
    /// Beside a run-out the band between the contact points decides, not the whole circle: the motion of the ball is
    /// conditioned like the inverse of the opening, so the plane of the circle turns freely about the common normal of
    /// the supports as the band closes, and the narrow band lies at the shoulder, where the axis of that turn pierces
    /// the circle. The contact points are measured as anywhere ([`Self::contact_deviation`]).
    ///
    /// # Errors
    /// Those of the point of the fit of `s` ([`Self::fit_point`]).
    ///
    /// # Cost
    /// An exact cross section at hand; on a surface that runs out three points of the circle.
    pub(super) fn section_deviation(&self, f: SectionPoint, s: &SectionSolution) -> Result<f64, SolveError> {
        // Over the band of a chord, v in [−1, 1], |ΔM + v · ΔX| ≤ |ΔM| + |ΔX|; its Y is no part of the surface.
        if self.definition.is_chord() {
            let e = self.fit_point(s)?;
            return Ok((f.centre - e.centre).length() + (f.x - e.x).length());
        }
        if !matches!(self.definition.start(), BlendStart::RunOuts(_)) {
            return Ok(Build::deviation(f, self.fit_point(s)?));
        }
        let c = self.cross_section(s)?;
        let (vl, vr) = (c.contacts[0].v, c.contacts[1].v);
        let off = |v: f64| {
            let (sin_v, cos_v) = sin_cos(v);
            ((f.centre + f.x * cos_v + f.y * sin_v).dist(s.ball) - s.radius).abs()
        };
        Ok(largest_exact(
            [off(vl), off((vl + vr) / 2.0)],
            off(vr),
            "distances of a band from a ball, the largest of which bounds it; a tie changes nothing",
        ))
    }

    /// Why the range of u ends at a solution, or nothing if its cross section counts: [`DomainLimit::ModelExtent`]
    /// where the centre of the ball lies outside the model space, [`DomainLimit::NoSection`] where the solution has
    /// no cross section.
    ///
    /// Beyond the end of its edge the ball can run off to infinity (like 1 / (u* − u)²), where it still has cross
    /// sections. Every body lies in the model space, so nothing beyond it is asked of a blend: the range ends there, as
    /// a branch of an intersection curve does. Measured in the space of the definition, because the fits are shared
    /// with the moved copies (see the module).
    pub(super) fn section_end(&self, s: &SectionSolution) -> Option<DomainLimit> {
        if compare_exact(
            s.ball.max_norm(),
            MODEL_EXTENT,
            "a coordinate against the edge of the model space, a bound and no measurement",
        ) == Ordering::Greater
        {
            Some(DomainLimit::ModelExtent)
        } else if self.cross_section(s).is_err() {
            Some(DomainLimit::NoSection)
        } else {
            None
        }
    }
}
