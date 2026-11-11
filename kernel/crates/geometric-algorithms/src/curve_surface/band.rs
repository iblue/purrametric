//! The general way of a curve against a surface with a signed distance d (a plane, a cylinder, a cone, a sphere, a
//! torus with R > r): the band of the curve in one dimension, {t : |g(t)| ≤ τ} with g = d ∘ C, decided by enclosures
//! of g over pieces of the curve ([`pm_numerics::Band`]), and its points and sections from the result of each part of
//! the band.
//!
//! **Enclosures over a piece.** Each piece of the curve has its polynomial Taylor piece B with certified bounds δ of
//! |C − B| and δ′ of |C′ − B′| ([`Curve::approximate`]); d is 1-Lipschitz, so g lies within δ of d ∘ B. In this order:
//!
//! - **Beyond the band:** the distance at the middle of the box of B, less half its diagonal and δ, above τ (or the
//!   other way below −τ); otherwise the level of the surface offset by τ + δ along B ([`Implicit::level_along`]), a
//!   polynomial with the sign of d ∘ B − (τ + δ), all of whose Bernstein coefficients are positive (likewise below by
//!   −τ − δ).
//! - **Within it:** the levels offset by ±(τ − δ) along B with the signs that put d ∘ B within τ − δ, where δ < τ. The
//!   level of a curve that lies on the surface is about constant along it, so its coefficients decide at once where a
//!   bound of the first or the second order of d would need pieces as short as √(τ · r).
//! - **Monotone:** g′ = ∇d(C) · C′ keeps its sign, ∇d in the cone of the gradients over the box of B grown by δ and C′
//!   within δ′ of the hull of the hodograph of B (`monotone` of the implicit way of two surfaces).
//! - **Curved:** g″ = ∇d · C″ + C′ᵀ D²d C′ keeps its sign: its value at the middle m, within h · (L₃ + 3 L₁ L₂ K₂ +
//!   L₁³ K₃) over the piece (g‴ = ∇d · C‴ + 3 C″ᵀ D²d C′ + D³d[C′, C′, C′]), h the half width, Lₖ the bounds of |C⁽ᵏ⁾|
//!   ([`pm_geometry::CurveEval::derivative_bounds_to_fourth`]) and K₂, K₃ those of D²d and D³d over the box
//!   ([`Implicit::higher_derivative_bounds`]); where the surface has them (a plane, a cylinder, a sphere).
//!
//! **Result.** A crossing of the band is a point `Transversal` at the zero of g, a touch a point `Tangential` at the
//! extremum of g, each with the part of the band as its zone; a lying part a section with its curve in the parameter
//! plane fitted, its deviation the largest |g| at the start values of the part, as the probes measure it. A point
//! keeps only where its foot lies in the range of the face, as every point of the intersection; a section is not
//! clipped (see the module above). A part the enclosures cannot decide at the minimum size of a node fails the
//! intersection with [`IntersectionError::NotConverged`] at its middle, which a caller that searches a region turns
//! into an undecided region of its rim; so does a search beyond [`pm_numerics::BAND_MAX_PARTS`] parts.
//!
//! Deviation (5.7 of the plan, "a section of the curve as the undecided region"): no undecided sections in the result
//! of a curve against a surface. Its callers read points and sections and would take an undecided section for
//! nothing; a failure at its place is what every caller already handles, and the intersection of two surfaces makes
//! it an undecided region of the rim it searched.
//!
//! Decision: the band for every curve with Taylor pieces against every surface with a signed distance, where the
//! closed forms do not decide: one way that decides crossings, touches and sections by enclosures. Rejected: the
//! signed distance at start values and the walks along the curve from a point on the surface, which decided a touch
//! by two samples beside it and a section only over the whole range, and which miss a dip between two start values
//! that the halving by the turn of the normal does not resolve. A curve without Taylor pieces (an intersection curve)
//! keeps the probes until it is a NURBS curve with bounds.

use std::cmp::Ordering;

use pm_geometry::{Curve, CurveApproximation, CurveEval, Implicit};
use pm_numerics::{
    Band, BandError, BandPart, Box3, LowerBound, MIN_FEATURE_FACTOR, Placement, Range, UpperBound, Vec3, Verdict,
    compare_exact, is_sliver, larger_exact, largest_exact, parameter_resolution_at, smaller_exact,
};

use super::Job;
use crate::curve_distance::samples;
use crate::surface_traced::implicit::{distance_along, monotone};
use crate::{Contact, CurveSurfaceIntersection, CurveSurfacePoint, IntersectionError, Origin, PROJECTION_TARGET};

impl Job<'_> {
    /// The enclosures of the band of the curve against the surface, where the band is the general way (see the
    /// module): the surface has a signed distance, and the curve Taylor pieces over its range with a finite bound of its
    /// speed, which sets the width below which a piece is not halved: the minimum size of a node along the curve, not
    /// below the parameter resolution. Empty where the band does not apply, and for a curve on a surface.
    ///
    /// Decision: not for a curve on a surface (a parameter line of a procedural surface, a contact curve), whose Taylor
    /// pieces bound their deviation through the bounds of the higher derivatives of that surface by the chain rule.
    /// Those bounds are loose (risk 3 of the plan), so a piece decides within the band only where it is very short,
    /// and each costs the bounds of the surface over it: over all part tests the band took 5,064 such calls from 74 to
    /// 1,418 ms, 51 of them above 5 ms (a parameter line of a guided loft along the plane of the top of an extrusion
    /// 377 parts and 13 ms, where nine probes decide it in 0.6 ms; a line on a torus 1,049 parts and 30 ms). The probes
    /// decide them until the bounds of the procedural surfaces are tight enough (see the gate of the band in the plan).
    ///
    /// # Cost
    /// A Taylor piece and the bounds of the derivatives of the curve over the range.
    pub(super) fn band_gap(&self) -> Option<Gap<'_>> {
        if matches!(self.curve, Curve::Surface(_)) {
            return None;
        }
        let implicit = self.surface.implicit()?;
        // A curve without bounds of its higher derivatives has no Taylor pieces anywhere: the probes decide.
        self.curve.approximate(self.t0, self.t1)?;
        let speed = self
            .curve
            .derivative_bounds_to_fourth(self.t0, self.t1)
            .map(|[speed, ..]| speed.value())
            .filter(|s| s.is_finite())?;
        let magnitude = largest_exact(
            [self.t0.abs(), self.t1.abs()],
            0.0,
            "magnitudes of the ends of a range, the larger of which sets its resolution; a tie changes nothing",
        );
        let width = largest_exact(
            [
                MIN_FEATURE_FACTOR * self.tol / speed,
                2.0 * parameter_resolution_at(magnitude),
            ],
            0.0,
            "the width of a piece and the resolution, the larger of which bounds the halving; a tie changes nothing",
        );
        Some(Gap {
            curve: self.curve,
            implicit,
            tol: self.tol,
            width,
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
    /// Per piece of the band its Taylor piece, a distance and up to four levels, the cone of the gradients over its
    /// box, and where it is curved the derivatives of the curve and of the distance at its middle; per border, crossing
    /// and touch a root search on the exact curve; per section its fit.
    pub(super) fn banded(&self, gap: &Gap<'_>) -> Result<CurveSurfaceIntersection, IntersectionError> {
        let implicit = gap.implicit;
        let (g, bend) = distance_along(self.curve, implicit);
        let slope = |t: f64| {
            let (_, s) = g(t);
            (s, bend(t))
        };
        let parts = Band::find(
            (self.t0, self.t1),
            self.outer(),
            (self.tol, PROJECTION_TARGET, gap.width),
            |a, b| gap.verdict(a, b),
            &g,
            slope,
            |a, b| gap.curved(a, b),
        );
        self.results_of_band(parts, &g)
    }

    /// The range over which the band follows a part beyond the range of the job: as far again as the range is long
    /// ([`BAND_REACH`]) beyond each end, where the curve is defined ([`CurveEval::domain`]). A part that reaches beyond
    /// that, or beyond the curve's Taylor pieces, ends there (see [`pm_numerics::Band::find`]).
    ///
    /// Decision: a reach of the length of the range, not the way to the model space that the walks along the curve
    /// took to decide the contact of a point at an end. The band beyond an end decides only how a part that reaches the
    /// end continues, a touch or a crossing within a band part's width of it; a part that stays within the band for as
    /// long as the range is lies along the surface there, and following it to the model space cost a parameter line of
    /// a guided loft along the plane it lies in two million evaluations of the curve (thirteen times those of the
    /// feature) for the same results.
    ///
    /// # Cost
    /// The domain of the curve.
    fn outer(&self) -> (f64, f64) {
        let reach = BAND_REACH * (self.t1 - self.t0);
        self.curve
            .domain(self.t0 - reach, self.t1 + reach)
            .range
            .map_or((self.t0, self.t1), |r| {
                (
                    smaller_exact(
                        r.lo(),
                        self.t0,
                        "the domain and the range, both of the curve; a tie the same",
                    ),
                    larger_exact(
                        r.hi(),
                        self.t1,
                        "the domain and the range, both of the curve; a tie the same",
                    ),
                )
            })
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
        let mut points = Vec::new();
        let mut sections = Vec::new();
        for part in parts {
            match part {
                BandPart::Crossing { t, zone } => {
                    points.extend(self.banded_point(t, zone, Contact::Transversal, g));
                }
                BandPart::Touch { t, zone, .. } => {
                    points.extend(self.banded_point(t, zone, Contact::Tangential, g));
                }
                BandPart::Lying { t0, t1, gap } => {
                    // The part of the section in the range; one that only reaches the range at an end is the point
                    // where the curve ends on the surface.
                    let (t0, t1) = (
                        larger_exact(
                            t0,
                            self.t0,
                            "the start of a section against that of the range, ends of pieces",
                        ),
                        smaller_exact(
                            t1,
                            self.t1,
                            "the end of a section against that of the range, ends of pieces",
                        ),
                    );
                    if compare_exact(t0, t1, "the ends of a section cut to the range") == Ordering::Greater {
                        continue;
                    }
                    if is_sliver(t0, t1) {
                        points.extend(self.banded_point(t0, (t0, t1), Contact::Transversal, g));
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

    /// The point of the band at t with `contact`, the part `zone` of the band about it and the gap g(t) as its origin;
    /// empty where its foot lies outside the range of the face ([`Job::located`]). A point beyond an end of the range
    /// (the band followed beyond it) whose part of the band reaches into the range is the point at that end: the curve
    /// meets the surface there within the tolerance, and the end is the place of the part that the range holds; a
    /// point whose part lies wholly beyond the range is dropped.
    fn banded_point(
        &self,
        t: f64,
        zone: (f64, f64),
        contact: Contact,
        g: &impl Fn(f64) -> (f64, f64),
    ) -> Option<CurveSurfacePoint> {
        let point = self.located(t, contact).or_else(|| {
            let end = match compare_exact(t, self.t0, "a point against the start of the range, a found parameter") {
                Ordering::Less => self.t0,
                Ordering::Equal | Ordering::Greater => self.t1,
            };
            let reaches = Range::new(zone.0, zone.1).holds(end) == Placement::Within;
            reaches.then(|| self.located(end, contact)).flatten()
        })?;
        Some(CurveSurfacePoint {
            zone: Range::new(zone.0, zone.1),
            origin: Origin::Within(Range::point(g(point.t).0)),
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
}

impl Gap<'_> {
    /// What the enclosures of g prove over [a, b], see the module.
    ///
    /// # Cost
    /// A Taylor piece, a distance, up to four levels and a cone of the gradients.
    fn verdict(&self, a: f64, b: f64) -> Verdict {
        let Some(piece) = self.curve.approximate(a, b) else {
            return Verdict::Open;
        };
        let tau = self.tol;
        let deviation = piece.deviation;
        let segment = &piece.segment;
        let hull = Box3::from_points(segment.hull());
        // Beyond the band by the first order: d is 1-Lipschitz, so over the box it lies within half its diagonal of d
        // at its middle.
        let (middle, _) = self.implicit.signed_distance(hull.center());
        let reach = (UpperBound::new(hull.diagonal() / 2.0) + UpperBound::new(deviation)).value();
        if compare_exact(
            middle - reach,
            tau,
            "a certified lower bound of g against τ: the bound is the decision",
        ) == Ordering::Greater
        {
            return Verdict::Above;
        }
        if compare_exact(
            middle + reach,
            -tau,
            "a certified upper bound of g against −τ: the bound is the decision",
        ) == Ordering::Less
        {
            return Verdict::Below;
        }
        if let Some(verdict) = self.by_levels(&piece) {
            return verdict;
        }
        if monotone(self.implicit, segment, deviation, piece.slope_deviation) {
            return Verdict::Monotone;
        }
        if self.curved(a, b) != Ordering::Equal {
            return Verdict::Curved;
        }
        Verdict::Open
    }

    /// The verdicts of the levels of the offsets of the surface along the Taylor piece `piece` (see the module):
    /// beyond the band, within it, or empty where they decide neither or the surface has no level.
    ///
    /// # Cost
    /// Up to four levels, each O(degree²) products of polynomials.
    fn by_levels(&self, piece: &CurveApproximation) -> Option<Verdict> {
        let tau = self.tol;
        let deviation = piece.deviation;
        // A Taylor piece is polynomial: its Bernstein points are those of its hull, its weights one.
        let points: Vec<Vec3> = piece.segment.hull().collect();
        let weights = vec![1.0; points.len()];
        let (points, weights) = (points.as_slice(), weights.as_slice());
        // A coefficient against 0, a bound of the level along the piece: the bound is the decision, and a coefficient
        // of 0 lets the piece reach the offset surface.
        let sign = |c: f64| compare_exact(c, 0.0, "a coefficient of a level, a bound of it, against zero");
        let all = |coefficients: &[f64], keep: &dyn Fn(Ordering) -> bool| coefficients.iter().all(|&c| keep(sign(c)));
        let outer = (UpperBound::new(tau) + UpperBound::new(deviation)).value();
        let above = self.implicit.level_along(points, weights, outer)?;
        if all(&above, &|s| s == Ordering::Greater) {
            return Some(Verdict::Above);
        }
        let below = self.implicit.level_along(points, weights, -outer)?;
        if all(&below, &|s| s == Ordering::Less) {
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
        let high = self.implicit.level_along(points, weights, inner)?;
        if !all(&high, &|s| s != Ordering::Greater) {
            return None;
        }
        let low = self.implicit.level_along(points, weights, -inner)?;
        all(&low, &|s| s != Ordering::Less).then_some(Verdict::Within(Range::new(-tau, tau)))
    }

    /// The sign of g″ where it is proven over [a, b], see the module; `Equal` where it is not, or the surface has no
    /// bounds of the derivatives of its distance.
    ///
    /// # Cost
    /// The derivatives of the curve to the second order and their bounds, a distance, its second derivative and its
    /// bounds over a box.
    fn curved(&self, a: f64, b: f64) -> Ordering {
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
        let third = l3 + UpperBound::new(3.0) * l1 * l2 * UpperBound::new(k2) + l1 * l1 * l1 * UpperBound::new(k3);
        // The value at the middle carries the rounding of its products, at most a few units in the last place of the
        // magnitude of its terms.
        let magnitude =
            UpperBound::new(c2.length()) + UpperBound::length(c1) * UpperBound::length(c1) * UpperBound::new(k2);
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

/// How far beyond each end of its range the band of a curve follows a part that reaches the end, in lengths of the
/// range: one. Far enough to find the other border of a touch or a crossing at the end, whose part is far shorter than
/// a range in which the curve meets the surface at all; a part longer than that lies along the surface beyond the end
/// as well. See [`Job::outer`].
const BAND_REACH: f64 = 1.0;

/// The rounding of g″ at the middle of a piece in units of half the spacing of the numbers about its magnitude: 32.
/// Its value ∇d · C″ + C′ᵀ D²d C′ takes three products and two sums for the first term, nine products, six sums and
/// three more of each for the quadratic form, each rounding by half a unit of its result, and the derivatives and the
/// distance at the middle come with a few units each from their evaluators; twice the count of the operations leaves
/// room for those. Counted at the formula, not proven per type.
const CURVED_ROUNDINGS: f64 = 32.0;

#[cfg(test)]
mod tests {
    use std::f64::consts::{FRAC_1_SQRT_2, TAU};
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
        assert_eq!(closed.points[0].origin, Origin::Constructed);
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
    /// 115, the budget of the test of its cost (the gate of the band in one dimension), 10 % above the measurement: 3
    /// on the plane (one part over the range and one beyond each end, where the band follows the line), 105 on the
    /// cylinder and the sphere, where the Taylor pieces of the rational quarter circle are no finer than its deviation
    /// allows (about a tenth of the range) and the band follows the circle beyond the ends of the arc.
    const SECTION_PARTS: u64 = 115;

    /// The most parts of the band one touch takes, the line touching the cylinder of C1: 3, as measured: the whole line
    /// is one curved part (the second derivative of the distance along it keeps its sign), split at its extremum, and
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
            assert!(parts <= SECTION_PARTS, "{name}: {parts} parts of the band");
        }
    }

    #[test]
    fn a_touch_takes_a_few_parts_of_the_band() {
        // The cost of a touch: the line of C1 against the cylinder.
        let (a, b) = (Vec3::new(-5.0, RADIUS, 0.0), Vec3::new(5.0, RADIUS, 0.0));
        let (parts, x) = counted(&nurbs_line(a, b), &cylinder(), (0.0, a.dist(b)), turn());
        assert_eq!(x.points.len(), 1, "{x:?}");
        assert!(parts <= TOUCH_PARTS, "{parts} parts of the band");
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
