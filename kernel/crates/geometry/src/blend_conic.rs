//! The conic cross section of a blend ([`crate::BallCurve::Conic`]): the rational quadratic arc between the contact
//! points of the ball of the radius, tangent to both supports there.
//!
//! The ball rolls as for a circle; its feet L and R on the supports are the contact points. The arc is the rational
//! quadratic Bézier curve with the control points L, P1, R and the weights 1, w, 1, where P1 is the apex in which the
//! tangents of the supports meet in the plane of the cross section. Those are the tangents of the circle of the ball at
//! L and R, so with C the centre of the ball and 2α the angle L C R, P1 = C + (L + R − 2C) / (1 + cos 2α). The triangle
//! L, P1, R is isosceles, and the point at t = 1/2, the shoulder, lies on its axis at M + ρ · (P1 − M) with M the middle
//! of L and R: w = ρ / (1 − ρ). Below ρ = 1/2 the arc is an ellipse, at 1/2 a parabola, above a hyperbola; the circle of
//! the ball itself is w = cos α.
//!
//! The place v across the cross section is linear in the parameter t of the Bézier curve, v = (t − 1/2) · |R − L|, so
//! that the contact points lie at ∓|R − L| / 2 as on the chord of a chamfer. Beyond the contact points the curve runs on
//! as the same conic, by [`CONIC_REACH`] of t on each side, no farther than where a weight of the one rational quadratic
//! over the whole reach keeps [`CONIC_REACH_WEIGHT`] of its value on the band: the end weights of a hyperbola fall
//! towards its asymptote, the middle weight of an ellipse towards the half turn its arc may span.

use std::cmp::Ordering;
use std::sync::Arc;

use pm_numerics::{
    ANGULAR_RESOLUTION, Comparison, Jet, Jet3, LINEAR_RESOLUTION, Transform, Vec3, clamp_exact, classify,
    compare_exact, smaller_exact, sqrt,
};

use crate::curve::Curve;
use crate::knots::KnotVector;
use crate::nurbs::NurbsCurve;

/// How far the curve of a conic cross section reaches beyond each contact point in the parameter t of its Bézier
/// curve, whose band runs from 0 to 1, at most: half the band. On a parabola at a right-angled edge that is about one
/// width of the band beyond each contact point, twice the half width a cut of the band asks for around it, as the range
/// of a chord has (`CHORD_RANGE_MARGIN`).
pub const CONIC_REACH: f64 = 0.5;

/// The halvings of the search for the reach of a conic narrowed by a condition on its control points
/// ([`ConicArc::within`]), and of a curvature-continuous section alike: 40 take the parameter to 2⁻⁴⁰ of the reach, far
/// below any resolution.
pub(crate) const CONIC_REACH_HALVINGS: usize = 40;

/// The least fraction of its value on the band that each weight of the arc over its whole reach keeps, the one
/// rational quadratic over [−δ, 1 + δ] (a curve of degree 2 has no inner knots): its end weights are 1 on the band
/// and fall on a hyperbola, towards the asymptote where the curve runs off to infinity and the speed of the parameter
/// grows with the inverse square of the weight; its middle weight is w on the band and falls on an ellipse, to 0 where
/// the arc spans a half turn of the ellipse, beyond which it would be negative. A half keeps the curve within four
/// times its speed on the band and every weight positive.
pub const CONIC_REACH_WEIGHT: f64 = 0.5;

/// The degree of a conic as a NURBS curve.
const CONIC_DEGREE: usize = 2;

/// The arc of a conic cross section: the control points left, apex and right with the weights 1, `weight`, 1, and how
/// far its curve reaches beyond the contact points.
///
/// Invariant: `weight` > 0; `left` and `right` differ; `apex` is the point in which the tangents of the arc at `left` and
/// `right` meet, which lies on the axis of the isosceles triangle; 0 ≤ `reach` ≤ the reach of [`ConicArc::of_ball`].
/// Established by [`ConicArc::of_ball`], narrowed by [`ConicArc::within`] and kept by [`ConicArc::transformed`].
///
/// # Cost
/// 88 bytes, `Copy`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ConicArc {
    /// The left contact point, at t = 0.
    pub left: Vec3,
    /// The apex where the tangents at both contact points meet.
    pub apex: Vec3,
    /// The right contact point, at t = 1.
    pub right: Vec3,
    /// The weight of the apex.
    pub weight: f64,
    /// How far the curve reaches in t beyond each contact point ([`ConicArc::reach`]).
    reach: f64,
}

impl ConicArc {
    /// The weight of the apex for the shoulder at the fraction `rho` from the middle of the contact points towards the
    /// apex: w = ρ / (1 − ρ).
    ///
    /// # Preconditions
    /// 0 < `rho` < 1.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::ConicArc;
    ///
    /// assert_eq!(ConicArc::weight_of(0.5), 1.0);
    /// ```
    pub fn weight_of(rho: f64) -> f64 {
        assert!(
            compare_exact(
                rho,
                0.0,
                "the shape of a conic as the user gives it, checked as the precondition"
            ) == Ordering::Greater
                && compare_exact(
                    rho,
                    1.0,
                    "the shape of a conic as the user gives it, checked as the precondition"
                ) == Ordering::Less,
            "the shape of a conic lies strictly between 0 and 1, got {rho}"
        );
        rho / (1.0 - rho)
    }

    /// The fraction ρ at which the shoulder lies for the weight `weight` of the apex, the inverse of
    /// [`ConicArc::weight_of`]: ρ = w / (1 + w).
    ///
    /// # Preconditions
    /// `weight` > 0 and finite.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::ConicArc;
    ///
    /// assert_eq!(ConicArc::rho_of(1.0), 0.5);
    /// assert!((ConicArc::weight_of(ConicArc::rho_of(3.0)) - 3.0).abs() < 1e-14);
    /// ```
    pub fn rho_of(weight: f64) -> f64 {
        assert!(
            weight.is_finite()
                && compare_exact(
                    weight,
                    0.0,
                    "a weight as the caller gives it, checked as the precondition"
                ) == Ordering::Greater,
            "the weight of the apex of a conic is positive and finite, got {weight}"
        );
        weight / (1.0 + weight)
    }

    /// The arc of the ball with the centre `centre` that touches its supports at `left` and `right`, with the shoulder at
    /// `rho`; empty where the apex is not decided: where turning a support by the angular resolution would move it by
    /// more than the linear resolution, the edge of a blade whose tangents run almost parallel. The apex moves by
    /// r · sin α / cos² α per angle a tangent turns.
    ///
    /// # Preconditions
    /// `left` and `right` lie at the same distance r > 0 from `centre` and differ; 0 < `rho` < 1.
    ///
    /// # Cost
    /// O(1): two square roots.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::ConicArc;
    /// use pm_numerics::Vec3;
    ///
    /// // The ball of radius 1 in the corner of two perpendicular planes, a parabola.
    /// let arc = ConicArc::of_ball(Vec3::ZERO, Vec3::new(1.0, 0.0, 0.0), Vec3::new(0.0, 1.0, 0.0), 0.5)
    ///     .expect("a right angle decides its apex");
    /// assert!((arc.apex - Vec3::new(1.0, 1.0, 0.0)).length() < 1e-12);
    /// ```
    pub fn of_ball(centre: Vec3, left: Vec3, right: Vec3, rho: f64) -> Option<ConicArc> {
        ConicArc::of_ball_weighted(centre, left, right, ConicArc::weight_of(rho))
    }

    /// The arc of [`ConicArc::of_ball`] for the weight `weight` of its apex instead of its shoulder.
    ///
    /// # Preconditions
    /// As for [`ConicArc::of_ball`]; `weight` > 0.
    ///
    /// # Cost
    /// O(1): two square roots.
    pub fn of_ball_weighted(centre: Vec3, left: Vec3, right: Vec3, weight: f64) -> Option<ConicArc> {
        let (l, r) = (left - centre, right - centre);
        let radius = sqrt(l.length() * r.length());
        let cos_two = l.dot(r) / (radius * radius);
        // sin² α = (1 − cos 2α) / 2, held in [0, 1] against the rounding of the cosine.
        let sin_sq = clamp_exact(
            (1.0 - cos_two) / 2.0,
            0.0,
            1.0,
            "a squared sine from a rounded cosine, which lies in [0, 1] exactly",
        );
        let cos_sq = 1.0 - sin_sq;
        match classify(radius * sqrt(sin_sq) * ANGULAR_RESOLUTION, LINEAR_RESOLUTION * cos_sq) {
            Comparison::Greater => return None,
            Comparison::Less | Comparison::Within => {}
        }
        Some(ConicArc {
            left,
            apex: ConicArc::apex_of(Jet3::of([centre]), Jet3::of([left]), Jet3::of([right])).at(0),
            right,
            weight,
            reach: ConicArc::reach_of_weight(weight),
        })
    }

    /// The apex of the arc of the ball with the centre `centre` that touches its supports at `left` and `right`, where
    /// the tangents of its circle at both contact points meet: C + (L + R − 2C) / (1 + cos 2α) with cos 2α =
    /// (L − C) · (R − C) / r², r² = |L − C| · |R − C| ([`ConicArc::of_ball`]). On jets of the three points along a
    /// variable, the apex with its derivatives along it, for the rate of a conic along the edge of a blend surface.
    ///
    /// # Preconditions
    /// As for [`ConicArc::of_ball`], where the apex is decided.
    ///
    /// # Cost
    /// O(N²): products, quotients and square roots of jets.
    pub fn apex_of<const N: usize>(centre: Jet3<f64, N>, left: Jet3<f64, N>, right: Jet3<f64, N>) -> Jet3<f64, N> {
        let (l, r) = (left.minus(centre), right.minus(centre));
        let squared = l.dot(l).root().times(r.dot(r).root());
        let cos_two = l.dot(r).over(squared);
        centre.plus(l.plus(r).times(Jet::constant(1.0).plus(cos_two).reciprocal()))
    }

    /// The distance between the contact points.
    ///
    /// # Cost
    /// O(1).
    pub fn width(&self) -> f64 {
        (self.right - self.left).length()
    }

    /// The numerator and the denominator of the blossom of the rational form at (s, t): the point of the arc at t for
    /// s = t, a control point of the piece over [s, t] for s ≠ t.
    fn blossom(&self, s: f64, t: f64) -> (Vec3, f64) {
        let (a, b, c) = ((1.0 - s) * (1.0 - t), (1.0 - s) * t + s * (1.0 - t), s * t);
        (
            self.left * a + self.apex * (self.weight * b) + self.right * c,
            a + self.weight * b + c,
        )
    }

    /// The point at the parameter t of the Bézier curve: the left contact point at 0, the shoulder at 1/2, the right
    /// contact point at 1.
    ///
    /// # Preconditions
    /// t lies within the reach of the arc ([`ConicArc::reach`]), where the denominator is positive.
    ///
    /// # Cost
    /// O(1).
    pub fn point(&self, t: f64) -> Vec3 {
        let (numerator, denominator) = self.blossom(t, t);
        numerator * (1.0 / denominator)
    }

    /// How far the curve of the arc reaches in t beyond each contact point: as [`ConicArc::of_ball`] sets it
    /// ([`ConicArc::reach_of_weight`] of its weight), or as [`ConicArc::within`] narrowed it.
    ///
    /// # Cost
    /// O(1).
    pub fn reach(&self) -> f64 {
        self.reach
    }

    /// The arc with its reach narrowed so that every control point of its curve ([`ConicArc::curve`]) satisfies
    /// `keep`, e.g. lies off the axis of a rotation that sweeps it: the largest reach up to the present one that does,
    /// found by halving it [`CONIC_REACH_HALVINGS`] times where it does not; empty where the band alone does not (its
    /// control points at reach 0, the contact points and the apex).
    ///
    /// # Preconditions
    /// The control points satisfy `keep` the less, the farther the reach: the predicate holds on an interval of the
    /// reach from 0.
    ///
    /// # Cost
    /// Up to [`CONIC_REACH_HALVINGS`] times three control points.
    pub fn within(&self, keep: impl Fn(Vec3) -> bool) -> Option<ConicArc> {
        let holds = |reach: f64| {
            let (a, b) = (-reach, 1.0 + reach);
            [self.blossom(a, a), self.blossom(a, b), self.blossom(b, b)]
                .into_iter()
                .all(|(n, d)| keep(n * (1.0 / d)))
        };
        if holds(self.reach) {
            return Some(*self);
        }
        if !holds(0.0) {
            return None;
        }
        let (mut near, mut far) = (0.0, self.reach);
        for _ in 0..CONIC_REACH_HALVINGS {
            let middle = (near + far) / 2.0;
            if holds(middle) {
                near = middle;
            } else {
                far = middle;
            }
        }
        Some(ConicArc { reach: near, ..*self })
    }

    /// How far an arc of the weight `weight` reaches in t beyond each contact point by itself: [`CONIC_REACH`], no
    /// farther than where a weight of the rational quadratic over [−δ, 1 + δ] falls to [`CONIC_REACH_WEIGHT`] of its
    /// value on the band. Its weights are 1 − 2 (w − 1) δ (1 + δ) at both ends (1 on the band) and w + 2 (w − 1) δ
    /// (1 + δ) in the middle (w on the band): on a hyperbola (w > 1) the ends fall, on an ellipse (w < 1) the middle, a
    /// parabola keeps them all. A function of the weight alone, so the conics of one weight along a blend surface reach
    /// alike ([`crate::SectionProfile::Conic`]).
    ///
    /// # Preconditions
    /// `weight` > 0.
    ///
    /// # Cost
    /// O(1): a square root.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{CONIC_REACH, ConicArc};
    ///
    /// assert_eq!(ConicArc::reach_of_weight(1.0), CONIC_REACH);
    /// assert!(ConicArc::reach_of_weight(9.0) < CONIC_REACH);
    /// ```
    pub fn reach_of_weight(weight: f64) -> f64 {
        let w = weight;
        // The weight that falls reaches c times its value on the band where δ (1 + δ) = k.
        let k = match compare_exact(
            w,
            1.0,
            "the weight as the shape of the user gives it: at 1 no weight falls, and the bound goes to infinity",
        ) {
            Ordering::Greater => (1.0 - CONIC_REACH_WEIGHT) / (2.0 * (w - 1.0)),
            Ordering::Less => (1.0 - CONIC_REACH_WEIGHT) * w / (2.0 * (1.0 - w)),
            Ordering::Equal => return CONIC_REACH,
        };
        smaller_exact(
            CONIC_REACH,
            (sqrt(1.0 + 4.0 * k) - 1.0) / 2.0,
            "two bounds of the reach, of which the smaller holds both; a tie changes nothing",
        )
    }

    /// The place v of the parameter t: (t − 1/2) · width.
    fn place(&self, t: f64) -> f64 {
        (t - 0.5) * self.width()
    }

    /// The range of the place v the curve of the arc covers ([`ConicArc::curve`]): the band from −width / 2 to
    /// width / 2 and the reach beyond it.
    ///
    /// # Cost
    /// O(1).
    pub fn place_range(&self) -> (f64, f64) {
        let reach = self.reach();
        (self.place(-reach), self.place(1.0 + reach))
    }

    /// The arc as a NURBS curve over the place v ([`ConicArc::place_range`]): the one rational quadratic over the reach
    /// [−δ, 1 + δ], its control points the blossoms H(−δ), b(−δ, 1 + δ) and H(1 + δ) of the arc, whose weights stay
    /// positive within the reach ([`ConicArc::reach`]).
    ///
    /// # Cost
    /// Three control points and six knots on the heap.
    pub fn curve(&self) -> Curve {
        let reach = self.reach();
        let (a, b) = (-reach, 1.0 + reach);
        let homogeneous = [self.blossom(a, a), self.blossom(a, b), self.blossom(b, b)];
        let points = homogeneous.iter().map(|&(n, d)| n * (1.0 / d)).collect();
        let weights = homogeneous.iter().map(|&(_, d)| d).collect();
        let (va, vb) = (self.place(a), self.place(b));
        let knots = Arc::new(
            KnotVector::new(CONIC_DEGREE, vec![va, va, va, vb, vb, vb], false)
                .expect("the places of the ends of a conic ascend strictly"),
        );
        Curve::Nurbs(Arc::new(
            NurbsCurve::new(knots, points, weights).expect("the weights of a conic within its reach are positive"),
        ))
    }

    /// The place v of the point `p` of the arc ([`ConicArc::curve`]), the inverse of the curve in closed form: with the
    /// barycentric coordinates (b0, b1, b2) of p in the triangle left, apex, right (in its plane), which are
    /// ((1 − t)², 2 w t (1 − t), t²) / D(t) on the arc, t = (b2 + b1 / (2w)) / (b0 + b2 + b1 / w), whose denominator is
    /// 1 / D(t) > 0. A point off the arc within a tolerance gives the place of a point of the arc near it.
    ///
    /// # Preconditions
    /// `p` lies on the arc or near it, within its reach.
    ///
    /// # Cost
    /// O(1).
    pub fn place_of(&self, p: Vec3) -> f64 {
        let normal = (self.apex - self.left).cross(self.right - self.left);
        let area = normal.dot(normal);
        // The barycentric coordinate of a corner: the area of the triangle of p and the other two corners.
        let part = |a: Vec3, b: Vec3| (a - p).cross(b - p).dot(normal) / area;
        let (b0, b1, b2) = (
            part(self.apex, self.right),
            part(self.right, self.left),
            part(self.left, self.apex),
        );
        let half = b1 / (2.0 * self.weight);
        self.place((b2 + half) / (b0 + b2 + 2.0 * half))
    }

    /// The arc moved by the rigid motion `t`.
    ///
    /// # Preconditions
    /// `t` is a rigid motion.
    ///
    /// # Cost
    /// O(1).
    pub fn transformed(&self, t: &Transform) -> ConicArc {
        ConicArc {
            left: t.apply_point(self.left),
            apex: t.apply_point(self.apex),
            right: t.apply_point(self.right),
            weight: self.weight,
            reach: self.reach,
        }
    }

    /// The arc of this weight and reach on the control points `left`, `apex` and `right`: the conic of the same shape
    /// in the frame of another triangle, as a procedural blend surface carries it from place to place
    /// ([`crate::SectionProfile::Conic`]).
    ///
    /// # Preconditions
    /// `left` and `right` differ; `apex` lies on the axis of their triangle, off the line through them.
    ///
    /// # Cost
    /// O(1).
    pub fn on_triangle(&self, left: Vec3, apex: Vec3, right: Vec3) -> ConicArc {
        ConicArc {
            left,
            apex,
            right,
            ..*self
        }
    }

    /// The signed distance of `x` beyond the arc, seen from `centre` in the plane of the arc: along the ray from the
    /// centre through x (projected into the plane), the distance of x from the centre less that of the point where the
    /// ray meets the arc within its reach, the one nearest the shoulder where it meets it twice. Positive beyond the arc,
    /// towards the apex; negative on the side of the centre. Where the ray meets the arc nowhere within its reach (x
    /// lies outside the sector of the band and its reach), the distance from the line of the contact points, away from
    /// the centre, as on a chord.
    ///
    /// On the ray the distance is radial, which near the arc is its distance along the normal divided by the cosine of
    /// the angle between ray and normal: the same side, never smaller.
    ///
    /// # Preconditions
    /// `centre` lies off the line of the contact points, in the plane of the arc.
    ///
    /// # Cost
    /// O(1): one quadratic equation.
    pub fn beyond(&self, x: Vec3, centre: Vec3) -> f64 {
        let normal = (self.left - centre)
            .cross(self.right - centre)
            .normalized()
            .expect("the centre of a conic section lies off the line of its contact points");
        let d = x - centre;
        let d = d - normal * normal.dot(d);
        // (H(t) − C · D(t)) × d = 0 along the normal: a (1 − t)² + 2 b t (1 − t) + c t² = 0.
        let side = |p: Vec3| normal.dot(p.cross(d));
        let (a, b, c) = (
            side(self.left - centre),
            self.weight * side(self.apex - centre),
            side(self.right - centre),
        );
        let reach = self.reach();
        let (q2, q1, q0) = (a - 2.0 * b + c, 2.0 * (b - a), a);
        // The roots in the form that loses no digits to cancellation: q = −(q1 + sign(q1) √Δ) / 2, roots q / q2 and
        // q0 / q. A vanishing q2 gives an infinite root and the linear one; none where Δ < 0.
        let discriminant = q1 * q1 - 4.0 * q2 * q0;
        let roots: Vec<f64> = match compare_exact(
            discriminant,
            0.0,
            "a discriminant of a quadratic, whose double root at zero gives the same t for both signs",
        ) {
            Ordering::Less => Vec::new(),
            Ordering::Equal | Ordering::Greater => {
                let s = sqrt(discriminant);
                let q = match compare_exact(q1, 0.0, "the sign of a coefficient, either sign at zero") {
                    Ordering::Less => -(q1 - s) / 2.0,
                    Ordering::Equal | Ordering::Greater => -(q1 + s) / 2.0,
                };
                vec![q / q2, q0 / q]
            }
        };
        let within = |t: f64| {
            t.is_finite()
                && compare_exact(
                    t,
                    -reach,
                    "a root against the reach, which bounds where the arc is a curve",
                ) != Ordering::Less
                && compare_exact(
                    t,
                    1.0 + reach,
                    "a root against the reach, which bounds where the arc is a curve",
                ) != Ordering::Greater
        };
        let met = roots
            .into_iter()
            .filter(|&t| within(t) && compare_exact((self.point(t) - centre).dot(d), 0.0, "the side of the ray a point of the arc lies on, a product of lengths whose zero is the centre itself") == Ordering::Greater)
            .min_by(|&s, &t| compare_exact((s - 0.5).abs(), (t - 0.5).abs(), "distances of two roots from the shoulder, the nearer of which is the arc; a tie keeps the first"));
        match met {
            Some(t) => d.length() - (self.point(t) - centre).length(),
            None => {
                let middle = (self.left + self.right) * 0.5;
                let away = (middle - centre)
                    .perpendicular_to(
                        (self.right - self.left)
                            .normalized()
                            .expect("the contact points of a conic section differ"),
                    )
                    .normalized()
                    .expect("the centre of a conic section lies off the line of its contact points");
                (x - middle).dot(away)
            }
        }
    }

    /// The radius of curvature of the arc at its contact points, the same at both: a² · 2 w² / h with a the distance
    /// of the apex from a contact point and h the distance of the other contact point from the tangent through the
    /// first (the curvature of a rational quadratic at its end); the radius of the ball for w = cos α.
    ///
    /// What the touch of second order of the arc with a smooth neighbour of its support is measured with.
    ///
    /// # Cost
    /// O(1).
    pub fn contact_radius(&self) -> f64 {
        let tangent = self.apex - self.left;
        let a = tangent.length();
        let h = tangent.cross(self.right - self.left).length() / a;
        a * a * 2.0 * self.weight * self.weight / h
    }
}

#[cfg(test)]
mod tests {
    use std::f64::consts::FRAC_1_SQRT_2;

    use super::*;
    use crate::eval::CurveEval;

    const TOL: f64 = 1e-12;

    /// The ball of radius 2 in the corner of the planes y = 0 and x = 0, centre (2, 2): contacts (2, 0) and (0, 2).
    fn corner(rho: f64) -> ConicArc {
        ConicArc::of_ball(
            Vec3::new(2.0, 2.0, 0.0),
            Vec3::new(2.0, 0.0, 0.0),
            Vec3::new(0.0, 2.0, 0.0),
            rho,
        )
        .expect("a right angle decides its apex")
    }

    #[test]
    fn the_apex_is_where_the_tangents_meet_and_the_shoulder_lies_at_rho() {
        for rho in [0.2, 0.5, 0.7] {
            let arc = corner(rho);
            assert!(
                arc.apex.length() < TOL,
                "the corner of the planes is the apex, got {:?}",
                arc.apex
            );
            let middle = Vec3::new(1.0, 1.0, 0.0);
            let shoulder = middle + (arc.apex - middle) * rho;
            assert!((arc.point(0.5) - shoulder).length() < TOL);
            assert!((arc.point(0.0) - arc.left).length() < TOL);
            assert!((arc.point(1.0) - arc.right).length() < TOL);
        }
    }

    #[test]
    fn the_arc_of_a_weight_is_that_of_its_shoulder() {
        for rho in [0.2, 0.5, 0.9] {
            let by_rho = corner(rho);
            let by_weight = ConicArc::of_ball_weighted(
                Vec3::new(2.0, 2.0, 0.0),
                Vec3::new(2.0, 0.0, 0.0),
                Vec3::new(0.0, 2.0, 0.0),
                ConicArc::weight_of(rho),
            )
            .expect("a right angle decides its apex");
            assert_eq!(by_weight, by_rho);
        }
    }

    #[test]
    fn the_apex_on_jets_moves_with_the_ball_and_its_contact_points() {
        // A ball that grows and turns along a variable s: centre (2 + s, 2, s²), contact points on the planes y = 0
        // and x = 0 at a quarter turn about it, tilted with s.
        let points = |s: f64| {
            let centre = Vec3::new(2.0 + s, 2.0, s * s);
            let (left, right) = (Vec3::new(2.0 + s, 0.0, s), Vec3::new(0.0, 2.0 + s * s, -s));
            (centre, left, right)
        };
        let apex = |s: f64| {
            let (c, l, r) = points(s);
            ConicArc::apex_of(Jet3::of([c]), Jet3::of([l]), Jet3::of([r])).at(0)
        };
        let (c, l, r) = points(0.0);
        let rates = (
            Vec3::new(1.0, 0.0, 0.0),
            Vec3::new(1.0, 0.0, 1.0),
            Vec3::new(0.0, 0.0, -1.0),
        );
        let moving = ConicArc::apex_of(Jet3::of([c, rates.0]), Jet3::of([l, rates.1]), Jet3::of([r, rates.2]));
        assert!(
            moving.at(0).length() < TOL,
            "the corner of the planes is the apex at s = 0"
        );
        let step = 1e-6;
        let difference = (apex(step) - apex(-step)) * (0.5 / step);
        assert!(
            (moving.at(1) - difference).length() < 1e-8,
            "{:?} against {difference:?}",
            moving.at(1)
        );
    }

    #[test]
    fn the_weight_of_the_circle_of_the_ball_gives_the_circle() {
        // At a right angle the circle is the conic with w = cos 45°, ρ = w / (1 + w).
        let rho = FRAC_1_SQRT_2 / (1.0 + FRAC_1_SQRT_2);
        let arc = corner(rho);
        for t in [-0.3, 0.0, 0.25, 0.5, 0.9, 1.2] {
            let p = arc.point(t);
            assert!(
                ((p - Vec3::new(2.0, 2.0, 0.0)).length() - 2.0).abs() < 1e-12,
                "{t}: {p:?}"
            );
        }
        assert!((arc.contact_radius() - 2.0).abs() < 1e-12);
    }

    #[test]
    fn a_parabola_is_flatter_at_its_contacts_than_the_ball() {
        // κ(0) = h / (2 w² a²) = 2 / (2 · 1 · 4): the radius 4 against the ball of 2.
        assert!((corner(0.5).contact_radius() - 4.0).abs() < 1e-12);
    }

    #[test]
    fn the_curve_is_the_arc_over_the_place_and_reaches_beyond_the_contacts() {
        for rho in [0.15, 0.5, 0.7] {
            let arc = corner(rho);
            let curve = arc.curve();
            let half = arc.width() / 2.0;
            assert!((curve.eval(-half) - arc.left).length() < TOL);
            assert!((curve.eval(half) - arc.right).length() < TOL);
            assert!((curve.eval(0.0) - arc.point(0.5)).length() < TOL);
            let (lo, hi) = arc.place_range();
            assert!(lo < -half && hi > half);
            let reach = arc.reach();
            assert!((curve.eval(lo) - arc.point(-reach)).length() < 1e-10);
            assert!((curve.eval(hi) - arc.point(1.0 + reach)).length() < 1e-10);
            // Tangent to the supports at the contact points: along x = 0 at the right, along y = 0 at the left.
            assert!(curve.derivative(half).x.abs() < 1e-12);
            assert!(curve.derivative(-half).y.abs() < 1e-12);
        }
    }

    #[test]
    fn a_hyperbola_stops_before_its_asymptote_and_an_ellipse_before_its_half_turn() {
        let hyperbola = corner(0.9);
        let reach = ConicArc::reach_of_weight(hyperbola.weight);
        assert!(reach < CONIC_REACH);
        let (_, end) = hyperbola.blossom(1.0 + reach, 1.0 + reach);
        assert!((end - CONIC_REACH_WEIGHT).abs() < 1e-12);
        let ellipse = corner(0.15);
        let reach = ConicArc::reach_of_weight(ellipse.weight);
        assert!(reach < CONIC_REACH);
        let (_, middle) = ellipse.blossom(-reach, 1.0 + reach);
        assert!((middle - CONIC_REACH_WEIGHT * ellipse.weight).abs() < 1e-12);
        assert_eq!(ConicArc::reach_of_weight(corner(0.5).weight), CONIC_REACH);
        assert_eq!(corner(0.7).reach(), ConicArc::reach_of_weight(corner(0.7).weight));
    }

    #[test]
    fn beyond_is_positive_towards_the_apex_and_negative_towards_the_centre() {
        let arc = corner(0.5);
        let centre = Vec3::new(2.0, 2.0, 0.0);
        let shoulder = arc.point(0.5);
        let towards_apex = (arc.apex - shoulder).normalized().expect("apart");
        assert!((arc.beyond(shoulder + towards_apex * 0.1, centre) - 0.1).abs() < 1e-12);
        assert!((arc.beyond(shoulder - towards_apex * 0.1, centre) + 0.1).abs() < 1e-12);
        assert!(arc.beyond(arc.point(0.2), centre).abs() < 1e-12);
        assert!(arc.beyond(arc.apex, centre) > 0.0);
        assert!(arc.beyond(centre + Vec3::new(0.1, 0.1, 0.0), centre) < 0.0);
    }

    #[test]
    fn a_blade_without_an_opening_has_no_apex() {
        // Contacts almost opposite: the tangents run almost parallel and meet far off.
        let tiny = 1e-9;
        let left = Vec3::new(1.0, tiny, 0.0);
        let right = Vec3::new(-1.0, tiny, 0.0);
        let r = left.length();
        assert!(ConicArc::of_ball(Vec3::ZERO, left, right * (r / right.length()), 0.5).is_none());
    }

    #[test]
    fn the_place_of_a_point_of_the_arc_is_its_place() {
        for rho in [0.15, 0.5, 0.8] {
            let arc = corner(rho);
            let curve = arc.curve();
            let (lo, hi) = arc.place_range();
            for k in 0..=10 {
                let v = lo + (hi - lo) * f64::from(k) / 10.0;
                assert!((arc.place_of(curve.eval(v)) - v).abs() < 1e-9, "{rho} {v}");
            }
        }
    }

    #[test]
    fn a_reach_narrowed_keeps_its_control_points_where_asked() {
        let arc = corner(0.5);
        // Keep the curve on the side x > 0.5 of the plane x = 0.5, which the contact point (0, 2) of the right lies off.
        assert!(arc.within(|p| p.x > 0.5).is_none());
        // Keep it below y = 2.5: the reach shrinks until the last control point lies there.
        let narrowed = arc.within(|p| p.y < 2.5).expect("the band lies below");
        assert!(narrowed.reach() < arc.reach());
        let Curve::Nurbs(n) = narrowed.curve() else {
            unreachable!("a NURBS curve")
        };
        assert!(n.points().iter().all(|p| p.y < 2.5));
        assert!((narrowed.point(0.3) - arc.point(0.3)).length() < TOL);
        assert_eq!(arc.within(|_| true), Some(arc));
    }

    #[test]
    fn a_moved_arc_moves_its_points() {
        let arc = corner(0.4);
        let motion = Transform::from_translation(Vec3::new(0.0, 0.0, 3.0));
        let moved = arc.transformed(&motion);
        assert!((moved.point(0.3) - motion.apply_point(arc.point(0.3))).length() < TOL);
    }

    #[test]
    fn an_arc_on_another_triangle_keeps_its_shape_in_it() {
        let arc = corner(0.4);
        // The triangle moved: the arc moved.
        let motion = Transform::from_translation(Vec3::new(0.0, 0.0, 3.0));
        let [l, a, r] = [arc.left, arc.apex, arc.right].map(|p| motion.apply_point(p));
        assert_eq!(arc.on_triangle(l, a, r), arc.transformed(&motion));
        // The triangle stretched across its base: the shoulder still lies at rho from the middle towards the apex.
        let middle = (arc.left + arc.right) * 0.5;
        let apex = middle + (arc.apex - middle) * 2.5;
        let stretched = arc.on_triangle(arc.left, apex, arc.right);
        assert!((stretched.point(0.5) - (middle + (apex - middle) * 0.4)).length() < TOL);
        assert_eq!((stretched.weight, stretched.reach()), (arc.weight, arc.reach()));
    }
}
