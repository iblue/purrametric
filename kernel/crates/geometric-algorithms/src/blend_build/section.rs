//! The cross section of a blend from a solution of its system: the circle, the chord or the conic with its contact
//! points, its derivatives by u in closed form for the nodes of the fit, and its deviation from a fitted point.

use std::cmp::Ordering;

use pm_geometry::{
    BesideRunOut, BlendGuide, BlendStart, ConicArc, ContactPoint, CrossSection, DomainLimit, MIN_CHORD_WIDTH,
    SectionPoint, SectionProfile, SectionSolution,
};
use pm_numerics::{
    ANGULAR_RESOLUTION, Comparison, Jet3, LINEAR_RESOLUTION, MODEL_EXTENT, Placement, Range, SolveError, Vec2, Vec3,
    atan2, classify, compare_exact, largest_exact, sin_cos, sqrt,
};

use super::Build;

/// The circle of the cross section at a solution of the system, the great circle of its ball through both contact
/// points, with the places of its contact points on it ([`Build::circle_of`]).
///
/// Invariant: `e` and `across` are perpendicular unit vectors, both in the plane of the centre and the contact points;
/// `rho` > 0. Established by [`Build::circle_of`].
struct SectionCircleOf {
    /// The centre of the circle.
    centre: Vec3,
    /// The shoulder direction at place 0.
    e: Vec3,
    /// The direction at place π/2.
    across: Vec3,
    /// The radius of the circle.
    rho: f64,
    /// The places of the contact points, left and right: their angles about the centre from `e`.
    places: [f64; 2],
}

impl Build<'_> {
    /// A regular roll guided by its centres. Both contact directions
    /// determine its angular coordinate independently of the Edge.
    pub(super) fn regular_spine(&self) -> bool {
        matches!(
            (self.definition.guide(), self.definition.start()),
            (BlendGuide::Spine(_), BlendStart::Section(..))
        )
    }

    /// The derivative by u of the point of the fit of a solution ([`Self::fit_point`]): of the centre M, the vectors X
    /// and Y and the parameters of the contact points, in closed form from the solution: of the great circle of the
    /// ball through both contact points with its second order ([`Self::ball_acceleration`], [`Self::circle_rate`]; for
    /// a width with the second derivative of its radius, [`Self::width_acceleration`]), of a chord
    /// ([`Self::chord_rate`]) and of a conic ([`Self::conic_rate`]) from its first order.
    ///
    /// # Preconditions
    /// The solution has a cross section ([`Self::cross_section`]).
    ///
    /// # Errors
    /// As for [`Self::ball_acceleration`] on a circle and [`Self::chord_rate`] on a chord.
    ///
    /// # Cost
    /// That of [`Self::ball_acceleration`] and a first derivative of the edge on a circle; O(1) on a chord and a conic.
    pub(crate) fn section_rate(&self, s: &SectionSolution) -> Result<SectionPoint, SolveError> {
        if let Some(limit) = self.run_out_at(s.u)
            && let BesideRunOut::Solved { rate, .. } = limit.beside
        {
            return Ok(rate);
        }
        match self.definition.profile() {
            SectionProfile::Chord => self.chord_rate(s),
            SectionProfile::Conic { .. } => Ok(self.conic_rate(s)),
            SectionProfile::Circle => {
                // The radius of a width is solved per place, and its second derivative with the second order.
                let s = match self.width(s.u)? {
                    Some(_) => SectionSolution {
                        radius_accel: self.width_acceleration(s)?,
                        ..*s
                    },
                    None => *s,
                };
                Ok(self.circle_rate(&s, self.ball_acceleration(&s)?))
            }
        }
    }

    /// The point of the fit at a node and its derivative by u ([`Self::fit_point`], [`Self::section_rate`]) of the
    /// solution `s`. A node takes the motion of its own cross section wherever that resolves it
    /// ([`Self::resolves_its_motion`], by the residual its solve reached). Only where it does not, inside the stretch
    /// from the anchor of a run-out whose cross sections are solved ([`BesideRunOut::Solved`]) to the end, the motion
    /// of the ball is modelled: B′(u) = B′ₐ + B″ₐ·(u − uₐ) + Δ·((u − uₐ) / h)², h = t − uₐ, the quadratic with the
    /// velocity and the acceleration of the ball at the anchor and the velocity of the limit at the end t, whose Δ =
    /// B′ₜ − B′ₐ − B″ₐ·h. The centre, the contact points and their rates stay those of the solution. So the order in
    /// which the supports touch at the end, which sets how long the stretch whose cross sections are not conditioned
    /// is, decides nothing: a node there takes the model only where its own motion is not known.
    ///
    /// # Errors
    /// Those of [`Self::fit_point`] and [`Self::section_rate`].
    ///
    /// # Cost
    /// That of [`Self::section_rate`]; inside the stretch of such a run-out an evaluation of the system of the solution
    /// in addition.
    pub(super) fn node(&self, s: &SectionSolution) -> Result<[SectionPoint; 2], SolveError> {
        let anchored = [self.definition.t0(), self.definition.t1()]
            .into_iter()
            .zip(self.data.run_outs())
            .find_map(|(end, limit)| {
                let limit = limit.as_ref()?;
                let BesideRunOut::Solved { anchor, .. } = limit.beside else {
                    return None;
                };
                let (anchor, accel) = anchor;
                // Strictly between the anchor and the end, by the fraction of the stretch: the end is the limit
                // itself, the anchor a node of its own.
                let h = end - anchor.u;
                let f = (s.u - anchor.u) / h;
                let inside = compare_exact(f, 0.0, "a place on the stretch of a run-out, of one parameter")
                    == Ordering::Greater
                    && compare_exact(f, 1.0, "a place on the stretch of a run-out, of one parameter") == Ordering::Less;
                (inside && self.definition.profile().is_circle() && !self.resolves_its_motion(s)).then(|| {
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
    /// `ball_accel` the second derivative of its ball. The circle is the great circle of the ball through both contact
    /// points ([`Self::circle_of`]): its centre M is the centre of the ball, M′ = B′, its radius r with r′, and its
    /// plane lies across a = N / |N|, N = B′ − r′·w ([`Self::lean`]), with N′ = B″ − r″·w − r′·w′ and
    /// a′ = (N′ − a (a·N′)) / |N|. For E the reference point of [`Self::circle_of`],
    /// the shoulder direction e = q / |q| with q = (E − M) − a (a·(E − M)) has
    /// e′ = (q′ − e (e·q′)) / |q|; X = r·e, Y = r·(e × a). The parameters move by the rates of the solution, dx/du.
    ///
    /// # Preconditions
    /// As for [`Self::section_rate`].
    fn circle_rate(&self, s: &SectionSolution, ball_accel: Vec3) -> SectionPoint {
        let (r, r1, r2) = (s.radius, s.radius_rate, s.radius_accel);
        let (n, n_rate) = match self
            .lean(s)
            .expect("a solution with a cross section has the plane of its circle")
        {
            Some((w, w_rate)) => (s.ball_rate - w * r1, ball_accel - w * r2 - w_rate * r1),
            None => (s.ball_rate, ball_accel),
        };
        let length = n.length();
        let a = n * (1.0 / length);
        let a_rate = (n_rate - a * a.dot(n_rate)) * (1.0 / length);
        let (centre, centre_rate) = (s.ball, s.ball_rate);
        let (radial, rate) = if self.regular_spine() {
            (
                Self::mid_radius(s.contacts, centre),
                Self::mid_radius(s.contact_rates, centre_rate),
            )
        } else {
            let ed = self.edge_course().derivatives(s.u, 1);
            (ed.at(0) - centre, ed.at(1) - centre_rate)
        };
        let along = a.dot(radial);
        let q = radial - a * along;
        let q_rate = rate - a_rate * along - a * (a_rate.dot(radial) + a.dot(rate));
        let length = q.length();
        let e = q * (1.0 / length);
        let e_rate = (q_rate - e * e.dot(q_rate)) * (1.0 / length);
        let across = e.cross(a);
        let across_rate = e_rate.cross(a) + e.cross(a_rate);
        SectionPoint {
            centre: centre_rate,
            x: e * r1 + e_rate * r,
            y: across * r1 + across_rate * r,
            left: Vec2::new(s.rate[0], s.rate[1]),
            right: Vec2::new(s.rate[2], s.rate[3]),
        }
    }

    /// How the plane of the cross section of the solution `s`, the plane of the centre of its ball and both contact
    /// points, leans against the motion of the ball: the vector w and its derivative w′ by u with which N = B′ − r′·w
    /// lies across that plane. None where the radius does not change there (r′ = r″ = 0, the course of a constant): the
    /// plane is then that across the motion of the ball, N = B′, exactly.
    ///
    /// With m_A and m_B the unit vectors from the contact points to the centre of the ball, the motion of the centre has
    /// the part B′·m_A = B′·m_B = r′ along both, since the contact points move on their supports, across them. So
    /// w = (m_A + m_B) / (1 + m_A·m_B), the vector of the plane with w·m_A = w·m_B = 1, takes that part away; with
    /// d = B − A, m′ = (d′ − m (m·d′)) / |d| for each contact point A.
    ///
    /// # Errors
    /// [`SolveError::NotConverged`] where the radius changes while the contact points lie opposite each other on the
    /// ball, within the angular resolution: no plane through both and the centre is the one of the cross section.
    ///
    /// # Cost
    /// O(1).
    #[allow(
        clippy::type_complexity,
        reason = "a vector and its derivative, where they exist and are needed"
    )]
    fn lean(&self, s: &SectionSolution) -> Result<Option<(Vec3, Vec3)>, SolveError> {
        let still = |rate: f64| {
            compare_exact(
                rate,
                0.0,
                "a rate of a course, exactly zero where the radius does not change, as a constant course gives it",
            ) == Ordering::Equal
        };
        if still(s.radius_rate) && still(s.radius_accel) {
            return Ok(None);
        }
        let to_centre = |side: usize| {
            let d = s.ball - s.contacts[side];
            let d_rate = s.ball_rate - s.contact_rates[side];
            let length = d.length();
            let m = d * (1.0 / length);
            (m, (d_rate - m * m.dot(d_rate)) * (1.0 / length))
        };
        let ((ma, ma_rate), (mb, mb_rate)) = (to_centre(0), to_centre(1));
        let sum = ma + mb;
        // |m_A + m_B| is the angle by which the contact points lie short of opposite each other, to the first order.
        match classify(sum.length(), ANGULAR_RESOLUTION) {
            Comparison::Greater => {}
            Comparison::Less | Comparison::Within => return Err(SolveError::NotConverged),
        }
        let denominator = 1.0 + ma.dot(mb);
        let g_rate = ma_rate.dot(mb) + ma.dot(mb_rate);
        Ok(Some((
            sum * (1.0 / denominator),
            (ma_rate + mb_rate) * (1.0 / denominator) - sum * (g_rate / (denominator * denominator)),
        )))
    }

    /// The sign of the outer side of a chord, on which the edge lies, along the way to it from the point its contact
    /// points are measured from: 1 from the centre of two offsets, on the other side of the chord, −1 from the point of
    /// the edge itself ([`pm_geometry::BlendSection::EdgeChord`]).
    ///
    /// # Cost
    /// O(1).
    fn outward(&self) -> f64 {
        match self.definition.section().edge_chord() {
            Some(_) => -1.0,
            None => 1.0,
        }
    }

    /// The derivative by u of the point of the fit of a chord, in closed form from the first order of the solution:
    /// with d = R − L and x = d / |d|, M′ = (L′ + R′) / 2, X′ = d′ / 2, x′ = (d′ − x (x·d′)) / |d|; for the normal
    /// y = w / |w| with w = (M − B) − x (x·(M − B)), w′ = (M − B)′ − x′ (x·(M − B)) − x (x′·(M − B) + x·(M − B)′) and
    /// y′ = (w′ − y (y·w′)) / |w|, both reversed where the chord is measured from its edge ([`Self::outward`]). The
    /// parameters move by the rates of the solution.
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
            y: (w_rate - y * y.dot(w_rate)) * (self.outward() / w.length()),
            left: Vec2::new(s.rate[0], s.rate[1]),
            right: Vec2::new(s.rate[2], s.rate[3]),
        })
    }

    /// The derivative by u of the point of the fit of a conic ([`Self::conic_section`]), in closed form from the first
    /// order of the solution: M′ = (L′ + R′) / 2, X′ = (R′ − L′) / 2, and the apex with its rate from those of the
    /// centre of the ball and of the contact points ([`ConicArc::apex_of`] on jets), Y′ = P1′ − M′. The parameters
    /// move by the rates of the solution.
    ///
    /// # Preconditions
    /// The solution has a cross section ([`Self::cross_section`]) on a conic.
    ///
    /// # Cost
    /// O(1): the first order of the solution is at hand.
    fn conic_rate(&self, s: &SectionSolution) -> SectionPoint {
        let jet = |point: Vec3, rate: Vec3| Jet3::<f64, 2>::of([point, rate]);
        let apex = ConicArc::apex_of(
            jet(s.ball, s.ball_rate),
            jet(s.contacts[0], s.contact_rates[0]),
            jet(s.contacts[1], s.contact_rates[1]),
        );
        let middle_rate = (s.contact_rates[0] + s.contact_rates[1]) * 0.5;
        SectionPoint {
            centre: middle_rate,
            x: (s.contact_rates[1] - s.contact_rates[0]) * 0.5,
            y: apex.at(1) - middle_rate,
            left: Vec2::new(s.rate[0], s.rate[1]),
            right: Vec2::new(s.rate[2], s.rate[3]),
        }
    }

    /// The cross section of a solution on a conic of the weight `weight`, whose contact points lie on the sides of the
    /// shoulder ([`Self::cross_section`]): the arc of the folded conic between them ([`ConicArc::of_ball_weighted`]) in
    /// the frame of the middle M of the contact points, half the chord X and the apex less M as Y, the contact points
    /// at v = ∓1 ([`pm_geometry::SectionProfile::Conic`]).
    ///
    /// # Errors
    /// [`SolveError::NotConverged`] where the contact points lie closer than [`MIN_CHORD_WIDTH`], or the apex is not
    /// decided: the tangents of the supports run almost parallel ([`ConicArc::of_ball`]).
    ///
    /// # Cost
    /// O(1).
    fn conic_section(&self, s: &SectionSolution, weight: f64) -> Result<CrossSection, SolveError> {
        let d = s.contacts[1] - s.contacts[0];
        match classify(d.length(), MIN_CHORD_WIDTH) {
            Comparison::Greater => {}
            Comparison::Less | Comparison::Within => return Err(SolveError::NotConverged),
        }
        let arc =
            ConicArc::of_ball_weighted(s.ball, s.contacts[0], s.contacts[1], weight).ok_or(SolveError::NotConverged)?;
        let centre = (s.contacts[0] + s.contacts[1]) * 0.5;
        let contact = |side: usize, v: f64| ContactPoint {
            position: s.contacts[side],
            uv: s.on_support(side)[0],
            v,
        };
        Ok(CrossSection {
            ball: s.ball,
            centre,
            x: d * 0.5,
            y: arc.apex - centre,
            contacts: [contact(0, -1.0), contact(1, 1.0)],
            contact_rates: s.contact_rates,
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
        let y = w.normalized().ok_or(SolveError::NotConverged)? * self.outward();
        let contact = |side: usize, v: f64| ContactPoint {
            position: s.contacts[side],
            uv: s.on_support(side)[0],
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

    /// The cross section of a solution: the great circle of its ball through both contact points ([`Self::circle_of`])
    /// with both contact points on their sides of its shoulder, on a chord the line through them and on a conic its arc
    /// between them ([`Self::chord_section`], [`Self::conic_section`]); where a spine guides the cross sections
    /// ([`BlendGuide::Spine`]), and where they are modelled beside a run-out ([`Self::beside_run_out`]), with the
    /// contact points in their order around the circle, the left one first: the edge lies on its supports only within
    /// its tolerance, and beside a run-out the band is narrower than that, so the point of the edge tells no side
    /// there. A chord measured from its edge has no circle: its contact points lie on their sides where the edge lies
    /// beyond the chord ([`Self::edge_lies_beyond`]).
    ///
    /// # Errors
    /// [`SolveError::NotConverged`] where there is no circle ([`Self::circle_of`]), or the contact points lie on the
    /// wrong sides of the shoulder, on a spine in the wrong order, or of an edge a chord is measured from.
    pub(super) fn cross_section(&self, s: &SectionSolution) -> Result<CrossSection, SolveError> {
        if self.definition.section().edge_chord().is_some() {
            return if self.edge_lies_beyond(s) {
                self.chord_section(s)
            } else {
                Err(SolveError::NotConverged)
            };
        }
        let circle = self.circle_of(s)?;
        let [vl, vr] = circle.places;
        let rho = circle.rho;
        // Each contact point on its side of the shoulder by more than the linear resolution along the circle (the
        // place times the radius); within it the point lies at the shoulder, and the sides are not decided, unless the
        // surface runs out, where both contact points come up to the shoulder.
        let edge_tells = matches!(self.definition.guide(), BlendGuide::Edge) && self.beside_run_out(s.u).is_none();
        let (left, right) = if edge_tells {
            (
                classify(vl * rho, LINEAR_RESOLUTION),
                classify(vr * rho, LINEAR_RESOLUTION),
            )
        } else {
            // The width of the band along the circle, against the resolution as each side is: the left contact point
            // lies before the right one as it lies before the shoulder on the edge.
            match classify((vr - vl) * rho, LINEAR_RESOLUTION) {
                Comparison::Greater => (Comparison::Less, Comparison::Greater),
                Comparison::Within => (Comparison::Within, Comparison::Within),
                Comparison::Less => (Comparison::Greater, Comparison::Less),
            }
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
        match self.definition.profile() {
            SectionProfile::Chord => return self.chord_section(s),
            SectionProfile::Conic { weight, .. } => return self.conic_section(s, weight),
            SectionProfile::Circle => {}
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
    /// the point of the edge moved across the plane of the circle into it, so these tell where the
    /// contact curves pass that point of the edge ([`GeometricAlgorithmsBlendSurface::contact_offsets`]).
    ///
    /// The contact points of a chord measured from its edge have their distances from the point of the edge.
    ///
    /// [`GeometricAlgorithmsBlendSurface::contact_offsets`]: crate::GeometricAlgorithmsBlendSurface::contact_offsets
    ///
    /// # Errors
    /// As for [`Self::circle_of`].
    ///
    /// # Cost
    /// O(1).
    pub(super) fn contact_offsets(&self, s: &SectionSolution) -> Result<[f64; 2], SolveError> {
        if self.definition.section().edge_chord().is_some() {
            return Ok([-s.contacts[0].dist(s.ball), s.contacts[1].dist(s.ball)]);
        }
        let circle = self.circle_of(s)?;
        Ok(circle.places.map(|v| v * circle.rho))
    }

    /// From the ball centre to the middle of the chord. The same
    /// linear combination gives its rate from the three velocities.
    fn mid_radius([left, right]: [Vec3; 2], centre: Vec3) -> Vec3 {
        ((left - centre) + (right - centre)) * 0.5
    }

    /// The unit normal of the plane of the cross section of the solution `s`, along the motion of its ball: that of
    /// N = B′ − r′·w ([`Self::lean`]).
    ///
    /// # Errors
    /// Those of [`Self::lean`]; [`SolveError::NotConverged`] where N vanishes.
    ///
    /// # Cost
    /// O(1).
    pub(super) fn facing(&self, s: &SectionSolution) -> Result<Vec3, SolveError> {
        let n = match self.lean(s)? {
            Some((w, _)) => s.ball_rate - w * s.radius_rate,
            None => s.ball_rate,
        };
        let speed = n.length();
        // Only a length of exactly zero leaves the plane no direction.
        if compare_exact(speed, 0.0, "a length, not negative, whose zero alone has no direction") == Ordering::Equal {
            return Err(SolveError::NotConverged);
        }
        Ok(n * (1.0 / speed))
    }

    /// The circle of the cross section at the solution `s`, before its contact points are checked against the shoulder
    /// ([`Self::cross_section`]): the great circle of the ball through both contact points, about the centre of the
    /// ball with its radius r, in the plane of the centre and the contact points ([`Self::facing`]), the cross section
    /// of the constant blend with the radius at that place: across the motion of the ball without its part along the
    /// contact normals, and across the motion itself where the radius does not change.
    /// Project the direction from the centre to the reference point into the section plane.
    /// On a regular spine the middle of the chord gives the bisector of the two radii.
    /// On the Edge and at a tangent run-out the reference is the point of the Edge at u.
    /// The contact angles grow from this direction e towards e × N.
    ///
    /// # Errors
    /// [`SolveError::NotConverged`] where there is no circle: the radius lies within the linear resolution of zero or
    /// below, the plane of the cross section does not move forward along the edge (the edge is more tightly curved
    /// than the radius, or the radius changes while the contact points lie opposite each other on the ball), or the
    /// edge passes through its axis.
    ///
    /// # Cost
    /// O(1).
    fn circle_of(&self, s: &SectionSolution) -> Result<SectionCircleOf, SolveError> {
        // A ball whose radius lies within the linear resolution of zero or below has no great circle: the course of
        // the radius ends there.
        match classify(s.radius, LINEAR_RESOLUTION) {
            Comparison::Greater => {}
            Comparison::Less | Comparison::Within => return Err(SolveError::NotConverged),
        }
        let a = self.facing(s)?;
        // The normal planes of a guide transport a constant ball forward
        // only at a minimum of the distance from the guide to its centre.
        // At a stationary inflection a fitted speed can have either sign.
        let velocity = if self.definition.section().constant_ball_radius().is_some() {
            let d = self.course().derivatives(s.u, 2);
            if !d.is_minimum_of_distance(s.ball) {
                return Err(SolveError::NotConverged);
            }
            d.at(1)
        } else {
            self.course().derivative(s.u)
        };
        let Some(tangent) = velocity.normalized() else {
            return Err(SolveError::NotConverged);
        };
        // The plane moves forward along the edge by more than the linear resolution over the radius, the extent of
        // the cross section its direction tilts; within it the cross section is not decided.
        match a.side_within(tangent, s.radius, LINEAR_RESOLUTION) {
            Comparison::Greater => {}
            Comparison::Less | Comparison::Within => return Err(SolveError::NotConverged),
        }
        let centre = s.ball;
        let radial = if self.regular_spine() {
            Self::mid_radius(s.contacts, centre)
        } else {
            self.edge_course().eval(s.u) - centre
        };
        let e = (radial - a * a.dot(radial))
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
            rho: s.radius,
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
        // Over the band of a chord and a conic, v in [−1, 1], |ΔM + a(v) · ΔX + b(v) · ΔY| ≤ |ΔM| + |a| · |ΔX| + |b| ·
        // |ΔY| with the bounds of the profile over the band: 1 and 0 on a chord, whose Y is no part of the surface, 1
        // and ρ on a conic.
        let profile = self.definition.profile();
        if !profile.is_circle() {
            let e = self.fit_point(s)?;
            let (along, across) = profile.band_reach();
            return Ok((f.centre - e.centre).length() + (f.x - e.x).length() * along + (f.y - e.y).length() * across);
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
    pub(super) fn section_end(&self, s: &SectionSolution) -> Option<(DomainLimit, pm_geometry::SectionRejection)> {
        if compare_exact(
            s.ball.max_norm(),
            MODEL_EXTENT,
            "a coordinate against the edge of the model space, a bound and no measurement",
        ) == Ordering::Greater
        {
            Some((
                DomainLimit::ModelExtent,
                pm_geometry::SectionRejection::Domain(DomainLimit::ModelExtent),
            ))
        } else {
            self.cross_section(s).err().map(|error| {
                (
                    DomainLimit::NoSection,
                    pm_geometry::SectionRejection::Solve { at: s.u, error },
                )
            })
        }
    }
}
