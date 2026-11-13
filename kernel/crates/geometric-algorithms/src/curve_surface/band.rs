//! The general way of a curve against a surface with a signed distance d (a plane, a cylinder, a cone, a sphere, a
//! torus with R > r): the band of the curve in one dimension, {t : |g(t)| ≤ τ} with g = d ∘ C, decided by enclosures
//! of g over pieces of the curve ([`pm_numerics::Band`]), and its points and sections from the result of each part of
//! the band.
//!
//! **Enclosures over a piece.** Each piece of the curve has its polynomial Taylor piece B with certified bounds δ of
//! |C − B| and δ′ of |C′ − B′| ([`Curve::approximate`]); d is 1-Lipschitz, so g lies within δ of d ∘ B. Every bound
//! is rounded outward. In this order:
//!
//! - **By the first order:** the range of d over the box of B ([`Implicit::distance_over`]) widened by δ: above τ,
//!   below −τ, or within [−τ, τ].
//! - **By the levels:** the level of the surface offset by τ + δ along B ([`Implicit::level_along`] over ranges), a
//!   polynomial with the sign of d ∘ B − (τ + δ), all of whose Bernstein coefficients are positive: beyond the band
//!   (likewise below by −τ − δ); the levels offset by ±(τ − δ) with the signs that put d ∘ B within τ − δ, where
//!   δ < τ: within it. The level of a curve that lies on the surface is about constant along it, so its coefficients
//!   decide at once where a bound of the first or the second order of d would need pieces as short as √(τ · r).
//! - **Monotone:** g′ = ∇d(C) · C′ keeps its sign, ∇d in the cone of the gradients over the box of B grown by δ and C′
//!   within δ′ of the hull of the hodograph of B (`monotone` of the implicit way of two surfaces).
//! - **Curved:** g″ = ∇d · C″ + C′ᵀ D²d C′ keeps its sign: its value at the middle m, within h · (L₃ + 3 L₁ L₂ K₂ +
//!   L₁³ K₃) over the piece (g‴ = ∇d · C‴ + 3 C″ᵀ D²d C′ + D³d[C′, C′, C′]), h the half width, Lₖ the bounds of |C⁽ᵏ⁾|
//!   ([`pm_geometry::CurveEval::derivative_bounds_to_fourth`]) and K₂, K₃ those of D²d and D³d over the box
//!   ([`Implicit::higher_derivative_bounds`]); where the surface has them (a plane, a cylinder, a sphere, a cone, a
//!   torus off its axis and its middle circle).
//!
//! **Result.** Only the range of the job counts: the band is not followed beyond its ends (see [`pm_numerics::Band`]
//! for the rule at an end). A crossing of the band is a point `Transversal` at the zero of g, or at the end of the
//! range where the curve ends within the band; a touch a point `Tangential` at the extremum of g; each with the part
//! of the band as its zone. A lying part is a section with its curve in the parameter plane fitted, its deviation the
//! largest |g| at the start values of the part, as the probes measure it. A point keeps only where its foot lies in
//! the range of the face, as every point of the intersection; a section is not clipped (see the module above). Every
//! result is decided against τ: its origin is `Within` with the enclosure of g (at a point its value widened by the
//! accuracy of g, over a section the hull of the enclosures of its pieces). A part the enclosures cannot decide at the
//! minimum size of a node fails the intersection with [`IntersectionError::NotConverged`] at its middle, which a caller
//! that searches a region turns into an undecided region of its rim; so does a search beyond
//! [`pm_numerics::BAND_MAX_PARTS`] parts. A failure is never an empty result.
//!
//! Deviation (5.7 of the plan, "a section of the curve as the undecided region"): no undecided sections in the result
//! of a curve against a surface. Its callers read points and sections and would take an undecided section for
//! nothing; a failure at its place is what every caller already handles, and the intersection of two surfaces makes
//! it an undecided region of the rim it searched.
//!
//! Decision: the band for every curve with Taylor pieces of its own bounds against every surface with a signed
//! distance, where the closed forms do not decide: one way that decides crossings, touches and sections by
//! enclosures. Rejected: the signed distance at start values and the walks along the curve from a point on the
//! surface, which decided a touch by two samples beside it and a section only over the whole range, and which miss a
//! dip between two start values that the halving by the turn of the normal does not resolve. A curve without Taylor
//! pieces (an intersection curve) and, until the bounds of the procedural surfaces are tight enough, a curve on a
//! surface keep the probes (see [`Job::band_gap`]).

use std::cmp::Ordering;

use pm_geometry::{Curve, CurveApproximation, CurveEval, Implicit, LEVEL_POINTS, PIECE_POINTS};
use pm_numerics::{
    Band, BandBounds, BandError, BandPart, Box3, LowerBound, MIN_FEATURE_FACTOR, Range, UpperBound, Vec3, Verdict,
    compare_exact, is_sliver, largest_exact, parameter_resolution_at,
};

use super::Job;
use crate::curve_distance::samples;
use crate::surface_traced::implicit::{distance_along, monotone};
use crate::{Contact, CurveSurfaceIntersection, CurveSurfacePoint, IntersectionError, Origin, PROJECTION_TARGET};

impl Job<'_> {
    /// The enclosures of the band of the curve against the surface, where the band is the general way (see the
    /// module): the surface has a signed distance, and the curve Taylor pieces over its range from bounds of its own
    /// ([`Curve::has_own_derivative_bounds`]) with a finite bound of its speed, which sets the width below which a
    /// piece is not halved: the minimum size of a node along the curve, not below [`WIDTH_RESOLUTIONS`] parameter
    /// resolutions. Empty where the band does not apply.
    ///
    /// Decision: not for a curve whose bounds are borrowed, a curve on a surface (a parameter line of a procedural
    /// surface, a curve on a blend), whose Taylor pieces bound their deviation through the bounds of the higher
    /// derivatives of that surface by the chain rule; the probes decide them. Kept until the surfaces answer for the
    /// curves they carry (a curve on a blend against its own support is not to be computed at all); then the band
    /// takes every curve on a surface, and this switch and the probes for them go, once the band holds the time of the
    /// probes. Measured with the band for them, over all part tests: 5,076 calls, together from 85 to 518 ms, the sum
    /// of all calls of a curve against a surface from 1.46 to 2.18 s; 21 calls above 5 ms that are not without it,
    /// 20 parameter lines of guided lofts along the plane of the top of an extrusion (127 parts each, 5 to 10 ms on a
    /// loaded machine, where the probes take 0.3 to 0.6 ms) and one curve on a blend against a plane (259 parts, 7 ms).
    ///
    /// # Cost
    /// A Taylor piece and the bounds of the derivatives of the curve over the range.
    pub(super) fn band_gap(&self) -> Option<Gap<'_>> {
        if !self.curve.has_own_derivative_bounds() {
            return None;
        }
        let implicit = self.surface.implicit()?;
        // The joins of the pieces of the curve inside the range: a part of the band lies in one piece.
        let joints: Vec<f64> = self
            .curve
            .joints(self.t0, self.t1)
            .into_iter()
            .map(|(t, _)| t)
            .filter(|&t| {
                compare_exact(
                    t,
                    self.t0,
                    "a join of the curve against the start of the range, both parameters",
                ) == Ordering::Greater
                    && compare_exact(
                        t,
                        self.t1,
                        "a join of the curve against the end of the range, both parameters",
                    ) == Ordering::Less
            })
            .collect();
        // A curve without bounds of its higher derivatives has no Taylor pieces anywhere: the probes decide. Asked
        // over its first piece, where the bounds hold one piece.
        let first = joints.first().copied().unwrap_or(self.t1);
        self.curve.approximate(self.t0, first)?;
        let speed = self
            .curve
            .derivative_bound(self.t0, self.t1)
            .filter(|s| s.is_finite())?;
        let magnitude = largest_exact(
            [self.t0.abs(), self.t1.abs()],
            0.0,
            "magnitudes of the ends of a range, the larger of which sets its resolution; a tie changes nothing",
        );
        let width = largest_exact(
            [
                MIN_FEATURE_FACTOR * self.tol / speed,
                WIDTH_RESOLUTIONS * parameter_resolution_at(magnitude),
            ],
            0.0,
            "the width of a piece and the resolution, the larger of which bounds the halving; a tie changes nothing",
        );
        Some(Gap {
            curve: self.curve,
            implicit,
            tol: self.tol,
            width,
            joints,
        })
    }

    /// The general way by the band of the curve against a surface with a signed distance, with its enclosures `gap`
    /// ([`Job::band_gap`]), see the module.
    ///
    /// # Errors
    /// [`IntersectionError::NotConverged`] where the band is undecided, gives up or a refinement fails (only for
    /// values that are not numbers); those of [`Job::fitted`] for a section.
    ///
    /// # Cost
    /// Per piece of the band its Taylor piece, a range of the distance over a box and up to four levels over ranges,
    /// the cone of the gradients over its box, and where it is curved the derivatives of the curve and of the distance
    /// at its middle; per border, crossing and touch a root search on the exact curve; per section its fit. No
    /// allocation per piece.
    pub(super) fn banded(&self, gap: &Gap<'_>) -> Result<CurveSurfaceIntersection, IntersectionError> {
        let (g, bend) = distance_along(self.curve, gap.implicit);
        let slope = |t: f64| {
            let (_, s) = g(t);
            (s, bend(t))
        };
        let bounds = BandBounds {
            tau: self.tol,
            accuracy: PROJECTION_TARGET,
            width: gap.width,
            cuts: &gap.joints,
        };
        let parts = Band::find(
            (self.t0, self.t1),
            bounds,
            |a, b| gap.verdict(a, b),
            &g,
            slope,
            |a, b| gap.curved(a, b),
        );
        self.results_of_band(parts, &g)
    }

    /// The points and sections of the parts of the band `parts`, see the module.
    ///
    /// # Errors
    /// As for [`Job::banded`].
    fn results_of_band(
        &self,
        parts: Result<Vec<BandPart>, BandError>,
        g: &impl Fn(f64) -> (f64, f64),
    ) -> Result<CurveSurfaceIntersection, IntersectionError> {
        let fail = |t: f64| IntersectionError::NotConverged(self.curve.eval(t));
        let parts = parts.map_err(|e| match e {
            BandError::Undecided { t0, t1 } | BandError::NotConverged { t0, t1 } => fail(t0 + (t1 - t0) / 2.0),
            BandError::PartLimit { t } => fail(t),
        })?;
        // The enclosure of g at a point of the band: its value widened by the accuracy of g.
        let at = |t: f64| Range::around(g(t).0, PROJECTION_TARGET);
        let mut points = Vec::new();
        let mut sections = Vec::new();
        for part in parts {
            match part {
                BandPart::Crossing { t, zone } => {
                    points.extend(self.banded_point(t, zone, Contact::Transversal, at(t)));
                }
                BandPart::Touch { t, zone, gap } => {
                    points.extend(self.banded_point(t, zone, Contact::Tangential, gap));
                }
                BandPart::Lying { t0, t1, gap } => {
                    if is_sliver(t0, t1) {
                        points.extend(self.banded_point(t0, (t0, t1), Contact::Transversal, gap));
                        continue;
                    }
                    // The deviation as the probes measure it, the largest |g| at the start values of the part.
                    let measured = largest_exact(
                        samples(self.curve, t0, t1).into_iter().map(|t| g(t).0.abs()),
                        0.0,
                        "distances at the start values of a section, the largest of which is its deviation",
                    );
                    let mut section = self.fitted(t0, t1, measured)?;
                    section.origin = Origin::Within(gap);
                    sections.push(section);
                }
            }
        }
        Ok(self.finish(points, sections))
    }

    /// The point of the band at t with `contact`, the part `zone` of the band about it and the enclosure `gap` of g
    /// there as its origin; empty where its foot lies outside the range of the face ([`Job::located`]), as every point
    /// of the intersection.
    fn banded_point(&self, t: f64, zone: (f64, f64), contact: Contact, gap: Range) -> Option<CurveSurfacePoint> {
        let point = self.located(t, contact)?;
        Some(CurveSurfacePoint {
            zone: Range::new(zone.0, zone.1),
            origin: Origin::Within(gap),
            ..point
        })
    }
}

/// The enclosures of g = d ∘ C over the pieces of the curve, see the module.
pub(super) struct Gap<'g> {
    curve: &'g Curve,
    implicit: Implicit<'g>,
    tol: f64,
    /// The width of a piece below which it is not halved, in the parameter of the curve.
    width: f64,
    /// The joins of the pieces of the curve inside the range of the job, ascending ([`CurveEval::joints`]): a part
    /// that holds one is decided by the box of the curve alone, and cut there.
    joints: Vec<f64>,
}

impl Gap<'_> {
    /// True if a join of the pieces of the curve lies strictly inside (a, b).
    ///
    /// # Cost
    /// A binary search over the joins.
    fn holds_joint(&self, a: f64, b: f64) -> bool {
        let after = self.joints.partition_point(|&t| {
            compare_exact(t, a, "joins against the start of a part, both parameters") != Ordering::Greater
        });
        self.joints.get(after).is_some_and(|&t| {
            compare_exact(t, b, "a join against the end of a part, both parameters") == Ordering::Less
        })
    }

    /// What the enclosures of g prove over [a, b], see the module.
    ///
    /// # Cost
    /// A Taylor piece, a range of the distance over a box, up to four levels over ranges and a cone of the gradients;
    /// the proof of the curvature where nothing else decides. No allocation.
    fn verdict(&self, a: f64, b: f64) -> Verdict {
        if self.holds_joint(a, b) {
            // Over several pieces the order zero alone: the box of the curve against the distance of the surface.
            let enclosure = self.implicit.distance_over(&self.curve.bounding_box(a, b));
            return match (
                compare_exact(
                    enclosure.lo(),
                    self.tol,
                    "a certified lower bound of g against τ: the bound decides",
                ),
                compare_exact(
                    enclosure.hi(),
                    -self.tol,
                    "a certified upper bound of g against −τ: the bound decides",
                ),
            ) {
                (Ordering::Greater, _) => Verdict::Above,
                (_, Ordering::Less) => Verdict::Below,
                _ => Verdict::Open,
            };
        }
        let Some(piece) = self.curve.approximate(a, b) else {
            return Verdict::Open;
        };
        let tau = self.tol;
        let deviation = piece.deviation;
        // d is 1-Lipschitz: g lies within δ of d over the box of the Taylor piece.
        let hull = Box3::from_points(piece.segment.hull());
        let enclosure = self.implicit.distance_over(&hull).plus(Range::around(0.0, deviation));
        let (lo, hi) = (
            compare_exact(
                enclosure.lo(),
                tau,
                "a certified lower bound of g against τ: the bound is the decision",
            ),
            compare_exact(
                enclosure.hi(),
                -tau,
                "a certified upper bound of g against −τ: the bound is the decision",
            ),
        );
        if lo == Ordering::Greater {
            return Verdict::Above;
        }
        if hi == Ordering::Less {
            return Verdict::Below;
        }
        let band = Range::new(-tau, tau);
        let inside = compare_exact(
            enclosure.lo(),
            -tau,
            "a certified lower bound of g against −τ: the bound is the decision",
        ) != Ordering::Less
            && compare_exact(
                enclosure.hi(),
                tau,
                "a certified upper bound of g against τ: the bound is the decision",
            ) != Ordering::Greater;
        if inside {
            return Verdict::Within(enclosure);
        }
        // The enclosure meets the band (it is neither above nor below it); cut to it, it holds g where the levels put
        // g within the band.
        if let Some(verdict) = self.by_levels(&piece, enclosure.meet_exact(band).unwrap_or(band)) {
            return verdict;
        }
        if monotone(self.implicit, &piece.segment, deviation, piece.slope_deviation) {
            return Verdict::Monotone;
        }
        match self.curved(a, b) {
            Ordering::Equal => Verdict::Open,
            sign => Verdict::Curved(sign),
        }
    }

    /// The verdicts of the levels of the offsets of the surface along the Taylor piece `piece` over ranges (see the
    /// module): beyond the band, within it in the range `within` (the enclosure of the first order cut to the band),
    /// or empty where they decide neither or the surface has no level.
    ///
    /// # Cost
    /// Up to four levels over ranges, each O(degree²) products of polynomials of ranges; no allocation.
    fn by_levels(&self, piece: &CurveApproximation, within: Range) -> Option<Verdict> {
        let tau = self.tol;
        let deviation = piece.deviation;
        // A Taylor piece is polynomial: its Bernstein points are those of its hull, its weights one.
        let mut points = [Vec3::ZERO; PIECE_POINTS];
        let mut count = 0;
        for p in piece.segment.hull() {
            assert!(
                count < PIECE_POINTS,
                "a Taylor piece is at most cubic, within the places of a piece"
            );
            points[count] = p;
            count += 1;
        }
        let ones = [1.0; PIECE_POINTS];
        let (points, weights) = (&points[..count], &ones[..count]);
        let mut level = [Range::point(0.0); LEVEL_POINTS];
        // Whether every coefficient of the level offset by `offset`, a range, satisfies `keep`; empty where the
        // surface has no level along the piece.
        let mut all = |offset: f64, keep: fn(Range) -> bool| -> Option<bool> {
            let n = self.implicit.level_along(points, weights, offset, &mut level)?;
            Some(level[..n].iter().all(|&c| keep(c)))
        };
        let outer = (UpperBound::new(tau) + UpperBound::new(deviation)).value();
        if all(outer, |c| sign(c.lo()) == Ordering::Greater)? {
            return Some(Verdict::Above);
        }
        if all(-outer, |c| sign(c.hi()) == Ordering::Less)? {
            return Some(Verdict::Below);
        }
        let inner = LowerBound::new(tau).minus(UpperBound::new(deviation)).value();
        if compare_exact(
            inner,
            0.0,
            "a certified lower bound of the room left in the band, against zero",
        ) != Ordering::Greater
        {
            return None;
        }
        let high = all(inner, |c| sign(c.hi()) != Ordering::Greater)?;
        (high && all(-inner, |c| sign(c.lo()) != Ordering::Less)?).then_some(Verdict::Within(within))
    }

    /// The sign of g″ where it is proven over [a, b], see the module; `Equal` where it is not, the surface has no
    /// bounds of the derivatives of its distance, or the searches do not take the curve by Taylor pieces
    /// ([`Curve::has_taylor_pieces`]).
    ///
    /// Decision: for now no proof of the curvature of a curve on a plane, a cylinder, a cone or a sphere, although such
    /// a curve has the bounds it needs, so that the search of a curve against a surface stays as it was before those
    /// curves had bounds. The proof should take them, a gain and no risk, but it changes the results bit for bit;
    /// lifting the gate is a change of its own, to be measured.
    ///
    /// # Cost
    /// The derivatives of the curve to the second order and their bounds, a distance, its second derivative and its
    /// bounds over a box.
    fn curved(&self, a: f64, b: f64) -> Ordering {
        if self.holds_joint(a, b) || !self.curve.has_taylor_pieces() {
            return Ordering::Equal;
        }
        let Some([l1, l2, l3, _]) = self.curve.derivative_bounds_to_fourth(a, b) else {
            return Ordering::Equal;
        };
        let middle = a + (b - a) / 2.0;
        let h = Range::new(a, b).reach_from(middle);
        let d = self.curve.derivatives(middle, 2);
        let (p, c1, c2) = (d.at(0), d.at(1), d.at(2));
        let (_, gradient) = self.implicit.signed_distance(p);
        let Some(hessian) = self.implicit.second_derivative(p) else {
            return Ordering::Equal;
        };
        let reach = l1 * h;
        let bounds = Box3::from_point(p).expanded(reach.value());
        let Some((k2, k3)) = self.implicit.higher_derivative_bounds(&bounds) else {
            return Ordering::Equal;
        };
        let value = gradient.dot(c2) + c1.dot(hessian * c1);
        let third = l3 + UpperBound::new(3.0) * l1 * l2 * k2 + l1 * l1 * l1 * k3;
        // The value at the middle carries the rounding of its products, at most a few units in the last place of the
        // magnitude of its terms.
        let magnitude = UpperBound::new(c2.length()) + UpperBound::length(c1) * UpperBound::length(c1) * k2;
        let rounding = UpperBound::new(CURVED_ROUNDINGS * f64::EPSILON / 2.0) * magnitude;
        let spread = (third * h + rounding).value();
        if compare_exact(
            value - spread,
            0.0,
            "a certified lower bound of g″ against zero: the bound is the decision",
        ) == Ordering::Greater
        {
            Ordering::Greater
        } else if compare_exact(
            value + spread,
            0.0,
            "a certified upper bound of g″ against zero: the bound is the decision",
        ) == Ordering::Less
        {
            Ordering::Less
        } else {
            Ordering::Equal
        }
    }
}

/// The sign of a bound of a coefficient of a level: the bound is the decision, and a bound of 0 lets the piece reach
/// the offset surface.
fn sign(bound: f64) -> Ordering {
    compare_exact(
        bound,
        0.0,
        "a bound of a coefficient of a level, against zero: the bound is the decision",
    )
}

/// The least width of a part of the band, in parameter resolutions at the larger magnitude of the ends of the range:
/// two, so that the halves of the narrowest part that is still halved are each at least one resolution wide and their
/// ends distinct parameters.
const WIDTH_RESOLUTIONS: f64 = 2.0;

/// The rounding of g″ at the middle of a piece in units of half the spacing of the numbers about its magnitude: 32.
/// Its value ∇d · C″ + C′ᵀ D²d C′ takes three products and two sums for the first term, nine products, six sums and
/// three more of each for the quadratic form, each rounding by half a unit of its result, and the derivatives and the
/// distance at the middle come with a few units each from their evaluators; twice the count of the operations leaves
/// room for those. Counted at the formula, not proven per type.
const CURVED_ROUNDINGS: f64 = 32.0;

#[cfg(test)]
mod tests {
    use std::f64::consts::{FRAC_1_SQRT_2, FRAC_PI_2, TAU};
    use std::sync::Arc;

    use pm_geometry::{Cylinder, Frame, KnotVector, Line, NurbsCurve, NurbsSurface, Plane, Surface};
    use pm_numerics::{Box2, LINEAR_RESOLUTION, Vec2, cbrt, sqrt};

    use super::*;
    use crate::GeometricAlgorithmsCurve;

    /// The tolerance of the tests: the linear resolution, the tolerance of most intersections.
    const TOL: f64 = LINEAR_RESOLUTION;

    /// The radius of the cylinders of the tests.
    const RADIUS: f64 = 10.0;

    /// The frame of space.
    fn axes() -> Frame {
        Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel")
    }

    /// The segment from `a` to `b` as a NURBS curve of degree 1 over [0, |b − a|]: a curve without a closed form against
    /// the analytic surfaces, which takes the band.
    fn nurbs_line(a: Vec3, b: Vec3) -> Curve {
        let length = a.dist(b);
        let knots = KnotVector::new(1, vec![0.0, 0.0, length, length], false).expect("knots");
        Curve::Nurbs(Arc::new(
            NurbsCurve::new(Arc::new(knots), vec![a, b], Vec::new()).expect("regular"),
        ))
    }

    /// The same segment as a line over [0, |b − a|], which the closed forms take.
    fn line(a: Vec3, b: Vec3) -> Curve {
        Curve::Line(Line::new(a, (b - a).normalized().expect("a segment")))
    }

    /// The cylinder of [`RADIUS`] about z.
    fn cylinder() -> Surface {
        Surface::Cylinder(Cylinder::new(axes(), RADIUS))
    }

    /// The quarter of the cylinder of [`RADIUS`] about z from the angle π/4 to 3π/4, z from −10 to 10, as one rational
    /// Bézier patch of degree (2, 1) over [0, 1]²: the same points, a surface the general way takes on its patches.
    fn quarter_cylinder() -> Surface {
        let quadratic = Arc::new(KnotVector::new(2, vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0], false).expect("knots"));
        let linear = Arc::new(KnotVector::new(1, vec![0.0, 0.0, 1.0, 1.0], false).expect("knots"));
        let h = RADIUS * FRAC_1_SQRT_2;
        let arc = [
            Vec3::new(h, h, 0.0),
            Vec3::new(0.0, 2.0 * h, 0.0),
            Vec3::new(-h, h, 0.0),
        ];
        let mut points = Vec::new();
        let mut weights = Vec::new();
        // The points row by row along v, u the outer index.
        for (k, p) in arc.iter().enumerate() {
            for z in [-10.0, 10.0] {
                points.push(*p + Vec3::Z * z);
                weights.push(if k == 1 { FRAC_1_SQRT_2 } else { 1.0 });
            }
        }
        Surface::Nurbs(Arc::new(
            NurbsSurface::new(quadratic, linear, points, weights).expect("a patch"),
        ))
    }

    /// The plane z = 0 as a bilinear NURBS patch over [−200, 200]² with the parameters (x, y).
    fn plane_patch() -> Surface {
        let linear = Arc::new(KnotVector::new(1, vec![-200.0, -200.0, 200.0, 200.0], false).expect("knots"));
        let corners = [(-200.0, -200.0), (200.0, -200.0), (-200.0, 200.0), (200.0, 200.0)];
        let points = corners.iter().map(|&(x, y)| Vec3::new(x, y, 0.0)).collect();
        Surface::Nurbs(Arc::new(
            NurbsSurface::new(Arc::clone(&linear), linear, points, Vec::new()).expect("a patch"),
        ))
    }

    /// The intersection of `curve` over [0, `length`] with `surface` over `uv` at [`TOL`].
    fn intersect(curve: &Curve, surface: &Surface, length: f64, uv: Box2) -> CurveSurfaceIntersection {
        curve.intersect_surface(surface, 0.0, length, uv, TOL).expect("decided")
    }

    /// The unit square, the range of a patch.
    fn unit() -> Box2 {
        Box2::new(Vec2::ZERO, Vec2::new(1.0, 1.0))
    }

    /// A range of 400 mm about the origin, of the plane in both directions and of a cylinder along its axis.
    fn wide() -> Box2 {
        Box2::new(Vec2::new(-200.0, -200.0), Vec2::new(200.0, 200.0))
    }

    /// A turn of a cylinder and 400 mm along its axis.
    fn turn() -> Box2 {
        Box2::new(Vec2::new(0.0, -200.0), Vec2::new(TAU, 200.0))
    }

    /// Two turns about the axis of a sphere from the south to the north pole.
    fn sphere_range() -> Box2 {
        Box2::new(Vec2::new(-TAU, -FRAC_PI_2), Vec2::new(TAU, FRAC_PI_2))
    }

    /// Two turns of a torus in both directions.
    fn torus_range() -> Box2 {
        Box2::new(Vec2::new(-TAU, -TAU), Vec2::new(TAU, TAU))
    }

    #[test]
    fn a_line_touching_a_cylinder_patch() {
        // C1: the line y = r along x touches the cylinder at (0, r, 0). As a NURBS curve against the cylinder it takes
        // the band, as a line against the cylinder the closed form, as a line against the quarter as a rational patch
        // the general way on patches: one point `Tangential` at the same place within the tolerance.
        let (a, b) = (Vec3::new(-5.0, RADIUS, 0.0), Vec3::new(5.0, RADIUS, 0.0));
        let length = a.dist(b);
        let touch = Vec3::new(0.0, RADIUS, 0.0);
        let banded = intersect(&nurbs_line(a, b), &cylinder(), length, turn());
        let closed = intersect(&line(a, b), &cylinder(), length, turn());
        let patched = intersect(&line(a, b), &quarter_cylinder(), length, unit());
        for (way, x) in [("band", &banded), ("closed form", &closed), ("patches", &patched)] {
            assert!(x.sections.is_empty(), "{way}: {x:?}");
            assert_eq!(x.points.len(), 1, "{way}: {x:?}");
            assert_eq!(x.points[0].contact, Contact::Tangential, "{way}: {x:?}");
            assert!(x.points[0].position.dist(touch) <= TOL, "{way}: {x:?}");
        }
        // The band says how it decided: within the tolerance, the touch with its zone, the part of the line within
        // the tolerance of the cylinder, ±√(2 · r · τ) along it.
        let point = banded.points[0];
        let Origin::Within(gap) = point.origin else {
            panic!("the band decides within the tolerance: {point:?}")
        };
        assert!(gap.lo() >= -TOL && gap.hi() <= TOL, "{gap:?}");
        let half = sqrt(2.0 * RADIUS * TOL);
        assert!(
            (point.zone.hi() - point.zone.lo() - 2.0 * half).abs() < 0.01 * half,
            "{point:?}"
        );
        // The closed form decides the touch against the tolerance as well: within it, the distance at the point.
        let Origin::Within(gap) = closed.points[0].origin else {
            panic!("a touch is decided within the tolerance: {:?}", closed.points[0])
        };
        assert!(gap.lo() <= 0.0 && gap.hi() >= 0.0 && gap.hi() <= TOL, "{gap:?}");
    }

    #[test]
    fn a_line_lying_on_a_plane_patch() {
        // C2: a line of 100 mm in the plane z = 0: one section over the whole line and no point, from the band (a NURBS
        // curve against the plane), the closed form (a line against the plane) and the general way (a line against
        // the plane as a patch).
        let (a, b) = (Vec3::new(-30.0, 10.0, 0.0), Vec3::new(70.0, 10.0, 0.0));
        let length = a.dist(b);
        let plane = Surface::Plane(Plane::new(axes()));
        let banded = intersect(&nurbs_line(a, b), &plane, length, wide());
        let closed = intersect(&line(a, b), &plane, length, wide());
        let patched = intersect(&line(a, b), &plane_patch(), length, wide());
        for (way, x) in [("band", &banded), ("closed form", &closed), ("patches", &patched)] {
            assert!(x.points.is_empty(), "{way}: {x:?}");
            assert_eq!(x.sections.len(), 1, "{way}: {x:?}");
            let s = &x.sections[0];
            assert!(s.t0 == 0.0 && s.t1 == length, "{way}: {s:?}");
        }
        assert!(matches!(banded.sections[0].origin, Origin::Within(_)));
    }

    /// The parts of the band and the result of `curve` over [t0, t1] against `surface` over `uv` at [`TOL`].
    fn counted(curve: &Curve, surface: &Surface, (t0, t1): (f64, f64), uv: Box2) -> (u64, CurveSurfaceIntersection) {
        let (x, record) = pm_trace::Trace::record(
            pm_trace::TraceLevel::Spans,
            "Test".to_string(),
            pm_trace::monotonic_clock,
            || curve.intersect_surface(surface, t0, t1, uv, TOL).expect("decided"),
        );
        let parts = record.expect("recorded").counters.get(pm_trace::Counter::BandParts);
        (parts, x)
    }

    /// A quarter of the circle of the radius `r` about z in the plane z = 0, from the angle `from`, as one rational
    /// quadratic Bézier piece over [0, 1]: a curve that lies on the cylinder of radius r about z and on the sphere of
    /// radius r about the origin, which no closed form takes.
    fn quarter_circle(r: f64, from: f64) -> Curve {
        let (s0, c0) = pm_numerics::sin_cos(from);
        let (s1, c1) = pm_numerics::sin_cos(from + std::f64::consts::FRAC_PI_2);
        let corner = Vec3::new(c0 + c1, s0 + s1, 0.0) * r;
        let knots = KnotVector::new(2, vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0], false).expect("knots");
        let points = vec![Vec3::new(c0, s0, 0.0) * r, corner, Vec3::new(c1, s1, 0.0) * r];
        Curve::Nurbs(Arc::new(
            NurbsCurve::new(Arc::new(knots), points, vec![1.0, FRAC_1_SQRT_2, 1.0]).expect("regular"),
        ))
    }

    /// The most parts of the band a section of 100 mm within the tolerance of a plane, a cylinder or a sphere takes:
    /// 96, the budget of the test of its cost (the gate of the band in one dimension), 10 % above the measurement: 1
    /// on the plane (one part over the range), 87 on the cylinder and the sphere, where the Taylor pieces of the
    /// rational quarter circle are no finer than its deviation allows (about a tenth of the range).
    const SECTION_PARTS: u64 = 96;

    /// The most parts of the band one touch takes, the line touching the cylinder of C1: 3, as measured: the whole line
    /// is undecided, each half a monotone or a curved part with the extremum of the distance at its end, and
    /// the ends of the range lie beyond the band on both sides.
    const TOUCH_PARTS: u64 = 3;

    #[test]
    fn a_section_of_a_hundred_millimetres_takes_a_few_parts_of_the_band_whatever_the_surface_it_lies_on() {
        // The cost of a section along a surface within the tolerance (the gate of the band in one dimension): a
        // straight line in a plane, a quarter circle of 100 mm on a cylinder and on a sphere of radius 200 / π. The
        // levels of the offsets of the surface along a curve that lies on it are about constant, so the enclosures of
        // a piece decide it however long it is, where a bound of the first or second order of d would need pieces of
        // about √(τ · r).
        let r = 200.0 / std::f64::consts::PI;
        let plane = Surface::Plane(Plane::new(axes()));
        let cylinder = Surface::Cylinder(Cylinder::new(axes(), r));
        let sphere = Surface::Sphere(pm_geometry::Sphere::new(axes(), r));
        let line = nurbs_line(Vec3::new(-50.0, 3.0, 0.0), Vec3::new(50.0, 3.0, 0.0));
        let arc = quarter_circle(r, 0.3);
        let turn_and_half = Box2::new(Vec2::new(-TAU, -TAU), Vec2::new(TAU, TAU));
        let cases = [
            ("plane", &line, &plane, (0.0, 100.0), wide()),
            ("cylinder", &arc, &cylinder, (0.0, 1.0), turn()),
            ("sphere", &arc, &sphere, (0.0, 1.0), turn_and_half),
        ];
        for (name, curve, surface, range, uv) in cases {
            let (parts, x) = counted(curve, surface, range, uv);
            assert!(x.points.is_empty(), "{name}: {x:?}");
            assert_eq!(x.sections.len(), 1, "{name}: {x:?}");
            assert!(
                x.sections[0].t0 == range.0 && x.sections[0].t1 == range.1,
                "{name}: {x:?}"
            );
            assert!(
                (1..=SECTION_PARTS).contains(&parts),
                "{name}: {parts} parts of the band"
            );
        }
    }

    #[test]
    fn a_touch_takes_a_few_parts_of_the_band() {
        // The cost of a touch: the line of C1 against the cylinder.
        let (a, b) = (Vec3::new(-5.0, RADIUS, 0.0), Vec3::new(5.0, RADIUS, 0.0));
        let (parts, x) = counted(&nurbs_line(a, b), &cylinder(), (0.0, a.dist(b)), turn());
        assert_eq!(x.points.len(), 1, "{x:?}");
        assert!((1..=TOUCH_PARTS).contains(&parts), "{parts} parts of the band");
    }

    /// The curve z = 0 for x ≤ 0 and z = c · x³ for x > 0 over x ∈ [−1, 1], as a cubic B-spline with a simple knot at 0
    /// (C2 there, as x³ is), the parameter x: the control points at the Greville abscissae −1, −⅔, 0, ⅔, 1, the last at
    /// the height c, whose basis function is x³ over [0, 1].
    fn leaving(c: f64) -> Curve {
        let knots = KnotVector::new(3, vec![-1.0, -1.0, -1.0, -1.0, 0.0, 1.0, 1.0, 1.0, 1.0], false).expect("knots");
        let points = vec![
            Vec3::new(-1.0, 0.0, 0.0),
            Vec3::new(-2.0 / 3.0, 0.0, 0.0),
            Vec3::new(0.0, 0.0, 0.0),
            Vec3::new(2.0 / 3.0, 0.0, 0.0),
            Vec3::new(1.0, 0.0, c),
        ];
        Curve::Nurbs(Arc::new(
            NurbsCurve::new(Arc::new(knots), points, Vec::new()).expect("regular"),
        ))
    }

    /// The points of a result as (t, contact) and its sections as (t0, t1).
    type Summary = (Vec<(f64, Contact)>, Vec<(f64, f64)>);

    /// The points and sections of a result as (t, contact) and (t0, t1).
    fn summary(x: &CurveSurfaceIntersection) -> Summary {
        (
            x.points.iter().map(|p| (p.t, p.contact)).collect(),
            x.sections.iter().map(|s| (s.t0, s.t1)).collect(),
        )
    }

    #[test]
    fn a_line_ending_at_a_plane_or_a_cylinder_meets_it_exactly_while_its_end_lies_within_the_band() {
        // The end of a line swept from 2τ beyond the surface to 2τ before it, in steps of τ/8: the band gives one point
        // `Transversal` while the end lies within τ of the surface or the line crosses it, at the zero where the line
        // reaches the surface and at the end where it ends within τ of it, and nothing beyond; never a section, never
        // nothing within the band. Against a plane obliquely, against a cylinder radially.
        let plane = Surface::Plane(Plane::new(axes()));
        let radial = Vec3::new(0.6, 0.8, 0.0);
        for k in -16..=16 {
            let c = f64::from(k) * TOL / 8.0;
            let cases = [
                (
                    "plane",
                    Vec3::new(0.0, 0.0, 5.0),
                    Vec3::new(3.0, 0.0, c),
                    &plane,
                    wide(),
                ),
                (
                    "cylinder",
                    radial * (RADIUS + 5.0),
                    radial * (RADIUS + c),
                    &cylinder(),
                    turn(),
                ),
            ];
            for (name, a, b, surface, uv) in cases {
                let length = a.dist(b);
                let banded = intersect(&nurbs_line(a, b), surface, length, uv);
                let closed = intersect(&line(a, b), surface, length, uv);
                assert!(banded.sections.is_empty(), "{name} {c}: {banded:?}");
                if c > TOL {
                    assert!(banded.points.is_empty(), "{name} {c}: {banded:?}");
                } else {
                    assert_eq!(banded.points.len(), 1, "{name} {c}: {banded:?}");
                    let p = banded.points[0];
                    assert_eq!(p.contact, Contact::Transversal, "{name} {c}: {p:?}");
                    // The zero lies at the length of the line less the overshoot c along it, the end where the line
                    // ends above the surface.
                    let zero = length * (5.0 / (5.0 - c));
                    let expected = if c > 0.0 { length } else { zero };
                    assert!((p.t - expected).abs() < 1e-9, "{name} {c}: {p:?} against {expected}");
                }
                // Deviation, open (5d of the plan): the closed forms give nothing where the line ends within τ above
                // the surface without reaching it (0 < c ≤ τ), where the band gives the point at the end; elsewhere
                // both give the same (see `the_closed_forms_at_the_ends_of_the_range_against_the_rule_of_the_band`).
                if c > 0.0 && c <= TOL {
                    assert_eq!(summary(&closed), (Vec::new(), Vec::new()), "{name} {c}");
                } else {
                    let (band, form) = (summary(&banded), summary(&closed));
                    assert_eq!(band.0.len(), form.0.len(), "{name} {c}: {band:?} {form:?}");
                    for (x, y) in band.0.iter().zip(&form.0) {
                        assert!((x.0 - y.0).abs() < 1e-9 && x.1 == y.1, "{name} {c}: {band:?} {form:?}");
                    }
                }
            }
        }
    }

    /// What a closed form gives for a curve that ends within 2τ of a surface, against the rule of the band at the ends.
    #[derive(Clone, Copy, Debug, PartialEq, Eq)]
    enum AtTheEnd {
        /// The result the rule asks for: one point `Transversal` where the end lies within τ, at the zero where the
        /// curve reaches the surface, nothing beyond τ.
        AsTheRule,
        /// Nothing where the end lies within τ of the surface without the curve reaching it (0 < g ≤ τ at the end).
        NothingWithinTheBand,
    }

    /// A curve of the closed forms over its range that ends with the signed distance `c` from its surface, with the
    /// surface and its range: built per value of `c`.
    type Ending = fn(f64) -> (Curve, (f64, f64), Surface, Box2);

    /// The circle of radius 3 about (5, 0, 0) in the plane z = 0 from the angle 0, where it lies 8 from the z axis, to
    /// the angle where it lies `rho` from it: a conic whose distance from an axis falls monotonically along it.
    fn circle_to(rho: f64) -> (Curve, (f64, f64)) {
        let frame = Frame::new(Vec3::new(5.0, 0.0, 0.0), Vec3::Z, Vec3::X).expect("not parallel");
        // |(5, 0) + 3 (cos t, sin t)|² = 34 + 30 cos t.
        let end = pm_numerics::acos((rho * rho - 34.0) / 30.0);
        (Curve::Circle(pm_geometry::Circle::new(frame, 3.0)), (0.0, end))
    }

    /// The line from 5 beyond `rho` to `rho` from the z axis along the direction (0.6, 0.8, 0) in the plane z = 0.
    fn line_to(rho: f64) -> (Curve, (f64, f64)) {
        let radial = Vec3::new(0.6, 0.8, 0.0);
        (line(radial * (rho + 5.0), radial * rho), (0.0, 5.0))
    }

    /// The radius of the sphere, the cylinder and the tube of the torus, and of the cone at z = 0, in the tests of the
    /// ends of the closed forms.
    const END_RADIUS: f64 = 6.0;

    /// The major radius of the torus of the tests of the ends of the closed forms.
    const END_MAJOR: f64 = 4.0;

    /// The half angle of the cone of the tests of the ends of the closed forms.
    const END_HALF_ANGLE: f64 = 0.3;

    #[test]
    fn the_closed_forms_at_the_ends_of_the_range_against_the_rule_of_the_band() {
        // Deviation, open (5d of the plan): the end of a curve swept from 2τ beyond the surface to 2τ before it, in
        // steps of τ/8, through every closed form that decides an end. Where the curve reaches the surface or ends
        // beyond τ the closed forms give what the band gives; where it ends within τ of the surface without reaching
        // it, the band gives a point `Transversal` at the end (9.2.3), and the closed forms marked so give nothing.
        // This test records which do, until 5d decides. The values of c lie between the multiples of τ/8, so that
        // none of them lies on ±τ or on 0, where the rounding of the construction would decide.
        let cases: [(&str, Ending, AtTheEnd); 10] = [
            (
                "line × plane",
                |c| {
                    let curve = line(Vec3::new(0.0, 0.0, 5.0), Vec3::new(3.0, 0.0, c));
                    let length = Vec3::new(3.0, 0.0, c - 5.0).length();
                    (curve, (0.0, length), Surface::Plane(Plane::new(axes())), wide())
                },
                AtTheEnd::NothingWithinTheBand,
            ),
            (
                "circle × plane",
                |c| {
                    // The circle of radius 5 about (0, 0, 3) in the plane y = 0, from the angle where it lies c above
                    // the plane z = 0 up to the angle 0.
                    let frame = Frame::new(Vec3::new(0.0, 0.0, 3.0), -Vec3::Y, Vec3::X).expect("not parallel");
                    let start = pm_numerics::asin((c - 3.0) / 5.0);
                    let curve = Curve::Circle(pm_geometry::Circle::new(frame, 5.0));
                    (curve, (start, 0.0), Surface::Plane(Plane::new(axes())), wide())
                },
                AtTheEnd::NothingWithinTheBand,
            ),
            (
                "line × cylinder",
                |c| {
                    let (curve, range) = line_to(END_RADIUS + c);
                    (
                        curve,
                        range,
                        Surface::Cylinder(Cylinder::new(axes(), END_RADIUS)),
                        turn(),
                    )
                },
                AtTheEnd::NothingWithinTheBand,
            ),
            (
                "circle × cylinder",
                |c| {
                    let (curve, range) = circle_to(END_RADIUS + c);
                    (
                        curve,
                        range,
                        Surface::Cylinder(Cylinder::new(axes(), END_RADIUS)),
                        turn(),
                    )
                },
                AtTheEnd::AsTheRule,
            ),
            (
                "line × sphere",
                |c| {
                    let (curve, range) = line_to(END_RADIUS + c);
                    let sphere = Surface::Sphere(pm_geometry::Sphere::new(axes(), END_RADIUS));
                    (curve, range, sphere, sphere_range())
                },
                AtTheEnd::AsTheRule,
            ),
            (
                "circle × sphere",
                |c| {
                    let (curve, range) = circle_to(END_RADIUS + c);
                    let sphere = Surface::Sphere(pm_geometry::Sphere::new(axes(), END_RADIUS));
                    (curve, range, sphere, sphere_range())
                },
                AtTheEnd::NothingWithinTheBand,
            ),
            (
                "line × cone",
                |c| {
                    let (curve, range) = line_to(END_RADIUS + c / pm_numerics::cos(END_HALF_ANGLE));
                    let cone = Surface::Cone(pm_geometry::Cone::new(axes(), END_RADIUS, END_HALF_ANGLE));
                    (curve, range, cone, turn())
                },
                AtTheEnd::AsTheRule,
            ),
            (
                "circle × cone",
                |c| {
                    let (curve, range) = circle_to(END_RADIUS + c / pm_numerics::cos(END_HALF_ANGLE));
                    let cone = Surface::Cone(pm_geometry::Cone::new(axes(), END_RADIUS, END_HALF_ANGLE));
                    (curve, range, cone, turn())
                },
                AtTheEnd::NothingWithinTheBand,
            ),
            (
                "line × torus",
                |c| {
                    let (curve, range) = line_to(END_MAJOR + 2.0 + c);
                    let torus = Surface::Torus(pm_geometry::Torus::new(axes(), END_MAJOR, 2.0));
                    (curve, range, torus, torus_range())
                },
                AtTheEnd::AsTheRule,
            ),
            (
                "circle × torus",
                |c| {
                    let (curve, range) = circle_to(END_MAJOR + 2.0 + c);
                    let torus = Surface::Torus(pm_geometry::Torus::new(axes(), END_MAJOR, 2.0));
                    (curve, range, torus, torus_range())
                },
                AtTheEnd::NothingWithinTheBand,
            ),
        ];
        for (name, ending, expected) in cases {
            for k in -16..16 {
                let c = (f64::from(k) + 0.5) * TOL / 8.0;
                let (curve, (t0, t1), surface, uv) = ending(c);
                let x = curve.intersect_surface(&surface, t0, t1, uv, TOL).expect("decided");
                assert!(x.sections.is_empty(), "{name} {c}: {x:?}");
                let point = match expected {
                    AtTheEnd::AsTheRule => c <= TOL,
                    AtTheEnd::NothingWithinTheBand => c <= 0.0,
                };
                if !point {
                    assert!(x.points.is_empty(), "{name} {c}: {x:?}");
                    continue;
                }
                assert_eq!(x.points.len(), 1, "{name} {c}: {x:?}");
                let p = x.points[0];
                assert_eq!(p.contact, Contact::Transversal, "{name} {c}: {p:?}");
                // Where the curve ends within the band above the surface, the point is the end.
                if c > 0.0 {
                    assert!(
                        p.t == t0 || p.t == t1,
                        "{name} {c}: {p:?} not at an end of [{t0}, {t1}]"
                    );
                }
            }
        }
    }

    #[test]
    fn the_probes_give_nothing_where_a_curve_ends_within_the_band_without_reaching_the_surface() {
        // Deviation, open (5d of the plan): the general way before the band, the probes, which a curve on a surface
        // still takes (as every curve did on main before phase 5b), decides an end like the closed forms: a point
        // where the curve reaches the surface, nothing where it ends within τ above it. A line on a tilted plane, as a
        // curve on that plane, against the plane z = 0, its end swept as in the tests of the band.
        let plane = Surface::Plane(Plane::new(axes()));
        for k in -16..16 {
            let c = (f64::from(k) + 0.5) * TOL / 8.0;
            let (a, b) = (Vec3::new(0.0, 0.0, 5.0), Vec3::new(3.0, 0.0, c));
            let length = a.dist(b);
            let frame = Frame::new(a, Vec3::Y, (b - a).normalized().expect("a direction")).expect("not parallel");
            let pcurve = pm_geometry::PCurve::Line2(pm_geometry::Line2::new(Vec2::ZERO, Vec2::new(1.0, 0.0)));
            let curve = Curve::Surface(Arc::new(pm_geometry::SurfaceCurve::new(
                Surface::Plane(Plane::new(frame)),
                pcurve,
            )));
            assert!(!curve.has_own_derivative_bounds(), "the curve takes the probes");
            let x = intersect(&curve, &plane, length, wide());
            assert!(x.sections.is_empty(), "{c}: {x:?}");
            if c > 0.0 {
                assert!(x.points.is_empty(), "{c}: {x:?}");
            } else {
                assert_eq!(summary(&x).0.len(), 1, "{c}: {x:?}");
                assert_eq!(x.points[0].contact, Contact::Transversal, "{c}: {x:?}");
            }
        }
    }

    #[test]
    fn a_line_touching_a_cylinder_at_its_end_touches_it_there() {
        // The tangent of C1 ending at its point of contact: one point `Tangential` at the end, from the band as from
        // the closed form.
        let (a, b) = (Vec3::new(-5.0, RADIUS, 0.0), Vec3::new(0.0, RADIUS, 0.0));
        for x in [
            intersect(&nurbs_line(a, b), &cylinder(), 5.0, turn()),
            intersect(&line(a, b), &cylinder(), 5.0, turn()),
        ] {
            assert_eq!(summary(&x), (vec![(5.0, Contact::Tangential)], Vec::new()), "{x:?}");
        }
    }

    #[test]
    fn a_point_of_the_band_whose_foot_lies_outside_the_face_is_dropped() {
        // A line through the plane z = 0 at x = 20: one point over the plane, none over a range of the plane that ends
        // at x = 10; the band does not move it to the nearest place of the range.
        let (a, b) = (Vec3::new(-30.0, 0.0, -1.0), Vec3::new(70.0, 0.0, 1.0));
        let length = a.dist(b);
        let plane = Surface::Plane(Plane::new(axes()));
        let curve = nurbs_line(a, b);
        assert_eq!(intersect(&curve, &plane, length, wide()).points.len(), 1);
        let short = Box2::new(Vec2::new(-200.0, -200.0), Vec2::new(10.0, 200.0));
        let x = intersect(&curve, &plane, length, short);
        assert_eq!(summary(&x), (Vec::new(), Vec::new()), "{x:?}");
    }

    #[test]
    fn a_curve_leaving_the_surface_it_lies_on() {
        // C5: the curve lies on the plane z = 0 up to x = 0 and leaves it with z = c · x³: within the tolerance up to
        // x = (τ / c)^⅓, where g″ = 6 c x does not keep away from zero: one section up to there, no point.
        let c = 1.0;
        let curve = leaving(c);
        for x in [-0.5, 0.0, 0.3, 0.9] {
            let z = if x > 0.0 { c * x * x * x } else { 0.0 };
            assert!(curve.eval(x).dist(Vec3::new(x, 0.0, z)) < 1e-14, "{x}");
        }
        let plane = Surface::Plane(Plane::new(axes()));
        let x = curve
            .intersect_surface(&plane, -1.0, 1.0, wide(), TOL)
            .expect("decided");
        assert!(x.points.is_empty(), "{x:?}");
        assert_eq!(x.sections.len(), 1, "{x:?}");
        let s = &x.sections[0];
        assert_eq!(s.t0, -1.0, "{s:?}");
        // The end of the section is the border of the band, g = τ to the accuracy of the search, the target of a
        // projection: at x = ∛(τ / c) to that over the slope 3 c x² there.
        let end = cbrt(TOL / c);
        let slack = PROJECTION_TARGET / (3.0 * c * end * end);
        assert!((s.t1 - end).abs() <= slack, "{s:?} against {end}");
        assert!(s.deviation <= TOL + PROJECTION_TARGET, "{s:?}");
    }
}
