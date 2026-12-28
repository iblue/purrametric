//! A point and its derivatives up to an order, evaluated in one call: for surfaces, curves in space and curves in the
//! parameter plane, with what follows from them (normal, fundamental forms, curvature).

use std::cmp::Ordering;

use pm_numerics::{
    ANGULAR_RESOLUTION, Comparison, LINEAR_RESOLUTION, MIN_FEATURE_FACTOR, SymmetricEigen2, UMBILIC_RESOLUTION, Vec2,
    Vec3, binomial, classify, compare_exact, compare_with_tolerance, smallest_exact, sqrt,
};

use crate::domain::ParameterAxis;

/// The highest order of the derivatives that `derivatives` delivers. The second is needed everywhere (curvature,
/// fundamental forms, Newton on critical points, fits joined C2), the third for the second derivative of an offset,
/// which contains the derivative of the normal of its base, and for the constraint G3 in the sketch.
pub const MAX_DERIVATIVE_ORDER: usize = 3;

/// The number of partial derivatives of a surface up to [`MAX_DERIVATIVE_ORDER`]: (o + 1)(o + 2) / 2 with o =
/// [`MAX_DERIVATIVE_ORDER`]. Follows from it.
pub const DERIVATIVE_SLOTS: usize = (MAX_DERIVATIVE_ORDER + 1) * (MAX_DERIVATIVE_ORDER + 2) / 2;

/// The order one above [`MAX_DERIVATIVE_ORDER`], the fourth: what a construction asks of its parts whose own
/// derivatives contain one more of theirs (a sweep of its spine, an offset surface of its base). Follows from it.
pub const NEXT_DERIVATIVE_ORDER: usize = MAX_DERIVATIVE_ORDER + 1;

/// The number of partial derivatives of the order [`NEXT_DERIVATIVE_ORDER`] of a surface, ∂uⁱ ∂v⁴⁻ⁱ S for
/// i = 0 … 4. Follows from it.
pub const FOURTH_DERIVATIVES: usize = NEXT_DERIVATIVE_ORDER + 1;

/// The number of partial derivatives of the fifth order of a surface, ∂uⁱ ∂v⁵⁻ⁱ S for i = 0 … 5: one more than of
/// the fourth. Follows from it.
pub const FIFTH_DERIVATIVES: usize = FOURTH_DERIVATIVES + 1;

/// The slot of ∂^(i+j)S / ∂u^i ∂v^j: ordered by i + j and then by falling i.
pub(crate) const fn slot(i: usize, j: usize) -> usize {
    let k = i + j;
    k * (k + 1) / 2 + j
}

/// The orders (i, j) of each slot, the inverse of [`slot`].
const SLOT_ORDERS: [(usize, usize); DERIVATIVE_SLOTS] = {
    let mut orders = [(0, 0); DERIVATIVE_SLOTS];
    let (mut k, mut at) = (0, 0);
    while k <= MAX_DERIVATIVE_ORDER {
        let mut j = 0;
        while j <= k {
            orders[at] = (k - j, j);
            j += 1;
            at += 1;
        }
        k += 1;
    }
    orders
};

/// The derivative of the order N − 1 of a surface along the straight line t ↦ (u, v) + t·d from its partial derivatives
/// of that order, place j holding ∂uʲ ∂vᴺ⁻¹⁻ʲ S: Σⱼ C(N − 1, j)·d.xʲ·d.yᴺ⁻¹⁻ʲ·partials[j], the rule of Leibniz on a
/// linear argument.
///
/// # Cost
/// O(N²) products, no allocation.
pub(crate) fn along_line<const N: usize>(partials: &[Vec3; N], d: Vec2) -> Vec3 {
    let order = N - 1;
    let power = |x: f64, n: usize| (0..n).fold(1.0, |p, _| p * x);
    (0..N).fold(Vec3::ZERO, |sum, j| {
        sum + partials[j] * (binomial(order, j) * power(d.x, j) * power(d.y, order - j))
    })
}

/// Asserts that an order of derivatives is supported.
fn assert_order(order: usize) {
    assert!(
        order <= MAX_DERIVATIVE_ORDER,
        "derivatives are delivered up to the order {MAX_DERIVATIVE_ORDER}, asked for {order}"
    );
}

/// How far the image of a change of the parameters may miss the unit tangent it stands for
/// ([`SurfaceDerivatives::resolved_parameters_of`]): a hundred times the angular resolution. An image rounds by about the
/// rate times the unit roundoff, so this bounds the rate near 5 · 10⁶ per length of the derivatives, at which the squared
/// length of the image, which a normal curvature divides by, still holds to about 5 · 10⁻³. The angular resolution itself
/// is too tight: it refuses rates near 10⁵, which regular surfaces reach beside a pole. Depends on
/// [`ANGULAR_RESOLUTION`].
pub const RATE_RESOLUTION: f64 = 100.0 * ANGULAR_RESOLUTION;

/// A point of a surface and all partial derivatives up to `order`.
///
/// Invariant: `order` ≤ [`MAX_DERIVATIVE_ORDER`]; slots above `order` are zero. Established by
/// [`SurfaceDerivatives::new`] and [`SurfaceDerivatives::from_fn`].
///
/// # Cost
/// 248 bytes, `Copy`, no heap.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SurfaceDerivatives {
    order: usize,
    values: [Vec3; DERIVATIVE_SLOTS],
}

impl SurfaceDerivatives {
    /// All derivatives up to `order` zero, to be filled with [`SurfaceDerivatives::set`] by the surface.
    ///
    /// # Preconditions
    /// `order` ≤ [`MAX_DERIVATIVE_ORDER`].
    pub fn new(order: usize) -> SurfaceDerivatives {
        assert_order(order);
        SurfaceDerivatives {
            order,
            values: [Vec3::ZERO; DERIVATIVE_SLOTS],
        }
    }

    /// All derivatives up to `order`, the derivative i times by u and j times by v given by `value(i, j)`. Each is
    /// written into the result as it is computed; filling [`SurfaceDerivatives::new`] and returning it copies the
    /// whole once more.
    ///
    /// # Preconditions
    /// `order` ≤ [`MAX_DERIVATIVE_ORDER`].
    ///
    /// # Cost
    /// One call of `value` per derivative up to `order`, no allocation.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::SurfaceDerivatives;
    /// use pm_numerics::Vec3;
    ///
    /// // The plane (u, v, 0) at (2, 3): its point and its two constant tangents.
    /// let d = SurfaceDerivatives::from_fn(1, |i, j| match (i, j) {
    ///     (0, 0) => Vec3::new(2.0, 3.0, 0.0),
    ///     (1, 0) => Vec3::X,
    ///     _ => Vec3::Y,
    /// });
    /// assert_eq!(d.normal(), Some(Vec3::Z));
    /// ```
    #[inline]
    pub fn from_fn(order: usize, mut value: impl FnMut(usize, usize) -> Vec3) -> SurfaceDerivatives {
        assert_order(order);
        SurfaceDerivatives {
            order,
            values: std::array::from_fn(|k| {
                let (i, j) = SLOT_ORDERS[k];
                if i + j <= order { value(i, j) } else { Vec3::ZERO }
            }),
        }
    }

    /// The order up to which the derivatives are present.
    pub fn order(&self) -> usize {
        self.order
    }

    /// Sets the derivative i times by u and j times by v.
    ///
    /// # Preconditions
    /// i + j ≤ `order`.
    pub fn set(&mut self, i: usize, j: usize, value: Vec3) {
        assert!(
            i + j <= self.order,
            "the derivative ({i}, {j}) lies above the order {}",
            self.order
        );
        self.values[slot(i, j)] = value;
    }

    /// The derivative i times by u and j times by v; (0, 0) is the point.
    ///
    /// # Preconditions
    /// i + j ≤ `order`.
    #[inline]
    pub fn at(&self, i: usize, j: usize) -> Vec3 {
        assert!(
            i + j <= self.order,
            "the derivative ({i}, {j}) lies above the order {}",
            self.order
        );
        self.values[slot(i, j)]
    }

    /// S_u × S_v normalized; empty where the product vanishes (at a pole the surface's `normal` gives the limit).
    ///
    /// # Preconditions
    /// `order` ≥ 1.
    pub fn normal(&self) -> Option<Vec3> {
        self.at(1, 0).cross(self.at(0, 1)).normalized()
    }

    /// The unit normal oriented like `normal` (the normal the surface gives at the point, ±N / |N| with N = S_u × S_v)
    /// and its derivatives along the parameter lines by Weingarten's rule, n_w = (N_w − n (n · N_w)) / |N| with
    /// N_u = S_uu × S_v + S_u × S_uv and N_v = S_uv × S_v + S_u × S_vv, each with the sign that orients N; empty where
    /// N vanishes (a pole), where no direction is left.
    ///
    /// # Preconditions
    /// `order` ≥ 2; `normal` is parallel to N where N does not vanish.
    ///
    /// # Cost
    /// Five cross products and two normalizations, no allocation.
    pub fn oriented_normal(&self, normal: Vec3) -> Option<OrientedNormal> {
        let big = self.at(1, 0).cross(self.at(0, 1));
        let sign = match compare_exact(
            normal.dot(big),
            0.0,
            "the normal of the surface is parallel to N, so the product is ± its length, not zero",
        ) {
            Ordering::Less => -1.0,
            Ordering::Equal | Ordering::Greater => 1.0,
        };
        self.oriented_normal_by(sign)
    }

    /// [`SurfaceDerivatives::oriented_normal`] with the sign that orients N given: +1 where the normal of the surface
    /// lies along N = S_u × S_v, −1 against it, as it was found at this or at a place near it (the sign is that of a
    /// whole piece of the surface where N does not vanish: a continuous normal cannot change it elsewhere).
    ///
    /// # Preconditions
    /// `order` ≥ 2; `sign` is 1 or −1.
    ///
    /// # Cost
    /// As for [`SurfaceDerivatives::oriented_normal`].
    pub fn oriented_normal_by(&self, sign: f64) -> Option<OrientedNormal> {
        assert!(
            self.order >= 2,
            "the derivatives of the normal need the order 2, got {}",
            self.order
        );
        let (su, sv) = (self.at(1, 0), self.at(0, 1));
        let big = su.cross(sv);
        let length = big.length();
        // As for every normalization, only a length of exactly zero leaves no direction.
        if compare_exact(length, 0.0, "a length, not negative, whose zero alone has no direction") == Ordering::Equal {
            return None;
        }
        let n = big * (sign / length);
        let derive = |dn: Vec3| {
            let dn = dn * sign;
            (dn - n * n.dot(dn)) * (1.0 / length)
        };
        Some(OrientedNormal {
            n,
            nu: derive(self.at(2, 0).cross(sv) + su.cross(self.at(1, 1))),
            nv: derive(self.at(1, 1).cross(sv) + su.cross(self.at(0, 2))),
            sign,
            length,
        })
    }

    /// The first and second fundamental form for the normal of [`SurfaceDerivatives::normal`]; empty where it is, and
    /// where the tangents are so nearly parallel that the squared area of the first form is lost to rounding.
    ///
    /// # Preconditions
    /// `order` ≥ 2.
    pub fn fundamental_forms(&self) -> Option<FundamentalForms> {
        assert!(
            self.order >= 2,
            "the fundamental forms need the order 2, got {}",
            self.order
        );
        let n = self.normal()?;
        let (su, sv) = (self.at(1, 0), self.at(0, 1));
        let forms = FundamentalForms {
            e: su.dot(su),
            f: su.dot(sv),
            g: sv.dot(sv),
            l: self.at(2, 0).dot(n),
            m: self.at(1, 1).dot(n),
            n: self.at(0, 2).dot(n),
        };
        let regular = compare_exact(
            forms.e * forms.g - forms.f * forms.f,
            0.0,
            "a squared area as computed, which the curvatures divide by: positive or lost to rounding",
        ) == Ordering::Greater;
        regular.then_some(forms)
    }

    /// The normal curvature in the unit tangent direction `direction` and its derivative by arc length along the
    /// geodesic that leaves the point in that direction, for the normal oriented like `normal` (positive where the
    /// surface bends towards it): (κ_n, dκ_n/ds). E.g. the curvature across an edge of a face and how it changes
    /// stepping into the face, whose sum with that of the neighbouring face tells a G3 joint.
    ///
    /// Along the geodesic γ with γ′ = `direction` (in the parameter plane δ, with S_u δ_u + S_v δ_v = `direction`) the
    /// speed stays 1 and the parameters turn by δ′, the part of −S_ij δ_i δ_j in the tangent plane mapped back into the
    /// parameter plane, so κ_n = II(δ, δ) and dκ_n/ds = n′ · A + n · (T + 2·B), with A = S_ij δ_i δ_j, T = S_ijk δ_i
    /// δ_j δ_k, B = S_ij δ_i δ′_j and n′ = n_u δ_u + n_v δ_v by Weingarten's rule
    /// ([`SurfaceDerivatives::oriented_normal`]). Every path with the same tangent and no geodesic curvature at the
    /// point has the same rate, the normal section through `direction` among them: it is the rate of the curvature of
    /// the section across an edge.
    ///
    /// # Parameters
    /// - `normal`: the normal the curvature is signed by, parallel to S_u × S_v.
    /// - `direction`: the unit tangent the geodesic leaves in, in the tangent plane.
    ///
    /// # Returns
    /// The normal curvature in 1/mm and its rate in 1/mm²; none where the normal vanishes (a pole) or `direction` has
    /// no resolved change of the parameters ([`SurfaceDerivatives::resolved_parameters_of`]).
    ///
    /// # Preconditions
    /// `order` = [`MAX_DERIVATIVE_ORDER`]; `normal` is parallel to N = S_u × S_v where N does not vanish; `direction`
    /// is a unit vector.
    ///
    /// # Cost
    /// A few dozen products and two solutions of the first fundamental form; no allocation.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Frame, Sphere, SurfaceEval};
    /// use pm_numerics::Vec3;
    ///
    /// // On a sphere of radius 2 every normal section is a great circle: κ_n = −1/2 for the outward normal, constant.
    /// let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    /// let sphere = Sphere::new(frame, 2.0);
    /// let d = sphere.derivatives(0.3, 0.4, 3);
    /// let normal = d.normal().expect("regular");
    /// let direction = d.at(1, 0).normalized().expect("regular");
    /// let (curvature, rate) = d.normal_curvature_rate(normal, direction).expect("regular");
    /// assert!((curvature + 0.5).abs() < 1e-12 && rate.abs() < 1e-12);
    /// ```
    pub fn normal_curvature_rate(&self, normal: Vec3, direction: Vec3) -> Option<(f64, f64)> {
        let (oriented, delta) = self.curvature_direction(normal, direction)?;
        // The geodesic moves along δ, and its unit tangent turns by its acceleration, which is normal to the surface:
        // nothing in the tangent plane.
        self.curvature_motion(&oriented, delta, delta, Vec3::ZERO)
    }

    /// The normal curvature in the unit tangent direction `direction` and its derivative by a parameter w along which
    /// the point moves in the parameter plane with the rate `motion` and the direction turns with the rate `turning`
    /// in space, staying a unit vector in the tangent plane, for the normal oriented like `normal`: (κ_n, dκ_n/dw).
    /// E.g. the curvature of the trace of a support in the plane of a cross section at its contact point, as the
    /// contact point moves along the support and the plane turns with it.
    ///
    /// With δ the parameters of the direction (S_u δ_u + S_v δ_v = `direction`) and m = `motion`, the direction stays
    /// the image of δ: its rate is t′ = S_ij δ_i m_j + S_i δ′_i, so δ′ is the tangential part of t′ − S_ij δ_i m_j
    /// mapped into the parameter plane. Its length stays 1, so κ_n = n · S_ij δ_i δ_j, whose derivative is
    /// dκ_n/dw = n′ · A + n · (T + 2·B), with A = S_ij δ_i δ_j, T = S_ijk δ_i δ_j m_k, B = S_ij δ_i δ′_j and
    /// n′ = n_u m_u + n_v m_v by Weingarten's rule ([`SurfaceDerivatives::oriented_normal`]). The geodesic rate of
    /// [`SurfaceDerivatives::normal_curvature_rate`] is the case m = δ with t′ normal to the surface.
    ///
    /// # Parameters
    /// - `normal`: the normal the curvature is signed by, parallel to S_u × S_v.
    /// - `direction`: the unit tangent whose normal curvature is taken, in the tangent plane.
    /// - `motion`: the rate of the parameters of the point.
    /// - `turning`: the rate of `direction` in space; only its part in the tangent plane is read, since the part
    ///   along the normal follows from `motion` for a direction that stays in the tangent plane.
    ///
    /// # Returns
    /// The normal curvature in 1/mm and its rate in 1/mm per unit of w; none where the normal vanishes (a pole) or
    /// `direction` has no resolved change of the parameters ([`SurfaceDerivatives::resolved_parameters_of`]).
    ///
    /// # Preconditions
    /// `order` = [`MAX_DERIVATIVE_ORDER`]; `normal` is parallel to N = S_u × S_v where N does not vanish; `direction`
    /// is a unit vector.
    ///
    /// # Cost
    /// A few dozen products and two solutions of the first fundamental form; no allocation.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Cylinder, Frame, SurfaceEval};
    /// use pm_numerics::{Vec2, Vec3, cos, sin};
    ///
    /// // A cylinder of radius 2 about z, with the direction at the angle φ from the axis: κ_n = −sin²φ / 2 for the
    /// // outward normal. Turning φ at the rate 1 changes it by −sin φ cos φ, wherever the point moves.
    /// let cylinder = Cylinder::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel"), 2.0);
    /// let (u, v, phi) = (0.3, 1.0, 0.6);
    /// let d = cylinder.derivatives(u, v, 3);
    /// let (around, axis) = (d.at(1, 0).normalized().expect("regular"), d.at(0, 1).normalized().expect("regular"));
    /// let direction = axis * cos(phi) + around * sin(phi);
    /// let turning = around * cos(phi) - axis * sin(phi);
    /// let (curvature, rate) = d
    ///     .normal_curvature_motion(d.normal().expect("regular"), direction, Vec2::new(0.2, -0.5), turning)
    ///     .expect("regular");
    /// assert!((curvature + sin(phi) * sin(phi) / 2.0).abs() < 1e-12);
    /// assert!((rate + sin(phi) * cos(phi)).abs() < 1e-12);
    /// ```
    pub fn normal_curvature_motion(
        &self,
        normal: Vec3,
        direction: Vec3,
        motion: Vec2,
        turning: Vec3,
    ) -> Option<(f64, f64)> {
        let (oriented, delta) = self.curvature_direction(normal, direction)?;
        self.curvature_motion(&oriented, delta, motion, turning)
    }

    /// The oriented normal and the resolved parameters of `direction`, what the rates of a normal curvature start
    /// from; none where the normal vanishes or the parameters are not resolved.
    ///
    /// # Preconditions
    /// As for [`SurfaceDerivatives::normal_curvature_motion`].
    fn curvature_direction(&self, normal: Vec3, direction: Vec3) -> Option<(OrientedNormal, Vec2)> {
        assert!(
            self.order == MAX_DERIVATIVE_ORDER,
            "the rate of a curvature needs the order {MAX_DERIVATIVE_ORDER}, got {}",
            self.order
        );
        Some((self.oriented_normal(normal)?, self.resolved_parameters_of(direction)?))
    }

    /// (κ_n, dκ_n/dw) of [`SurfaceDerivatives::normal_curvature_motion`] for the oriented normal `oriented`, the
    /// parameters `delta` of the unit direction, the rate `motion` of the parameters and the rate `turning` of the
    /// direction.
    ///
    /// # Preconditions
    /// `order` = [`MAX_DERIVATIVE_ORDER`]; N does not vanish (`oriented` exists); `delta` is resolved.
    ///
    /// # Returns
    /// None only where the fundamental forms have no normal, which `oriented` rules out but for rounding.
    fn curvature_motion(
        &self,
        oriented: &OrientedNormal,
        delta: Vec2,
        motion: Vec2,
        turning: Vec3,
    ) -> Option<(f64, f64)> {
        let n = oriented.n;
        let second = |a: Vec2, b: Vec2| {
            self.at(2, 0) * (a.x * b.x) + self.at(1, 1) * (a.x * b.y + a.y * b.x) + self.at(0, 2) * (a.y * b.y)
        };
        let a = second(delta, delta);
        // The direction already resolved on this tangent basis, so the same linear system is nonsingular.
        let turn = self
            .parameters_of(turning - second(delta, motion))
            .expect("the normal exists, so S_u and S_v span the tangent plane");
        let (du, dv, mu, mv) = (delta.x, delta.y, motion.x, motion.y);
        let third = self.at(3, 0) * (du * du * mu)
            + self.at(2, 1) * (du * du * mv + 2.0 * du * dv * mu)
            + self.at(1, 2) * (2.0 * du * dv * mv + dv * dv * mu)
            + self.at(0, 3) * (dv * dv * mv);
        let b = second(delta, turn);
        let dn = oriented.rate(motion);
        let curvature = self.fundamental_forms()?.normal_curvature(delta) * oriented.sign;
        Some((curvature, dn.dot(a) + n.dot(third + b * 2.0)))
    }

    /// |∇h|², the square of how much the curvature changes from place to place, in 1/mm⁴: h is the second fundamental
    /// form, ∇h its covariant derivative, and the square that of its components in an orthonormal frame of the tangent
    /// plane. It depends on the surface alone, not on its parameters or on its facing; it is 0 on planes, spheres and
    /// cylinders of revolution, and on an extrusion the square of the rate of the curvature of the profile.
    ///
    /// ∇h is symmetric in its three places (the equations of Codazzi), so ∇h(d, d, d), which is the rate of the normal
    /// curvature in the direction d ([`SurfaceDerivatives::normal_curvature_rate`]), says all of it: in a frame (e₁, e₂)
    /// it is c₀ x³ + 3 c₁ x² y + 3 c₂ x y² + c₃ y³ for d = (x, y), and |∇h|² = c₀² + 3 c₁² + 3 c₂² + c₃².
    ///
    /// ## Algorithm
    /// 1. The rates along e₁ and e₂ are c₀ and c₃.
    /// 2. Those along the two diagonals are (±c₀ + 3 c₁ ± 3 c₂ + c₃) / 2√2, whose sum and difference give c₁ and c₂.
    ///
    /// # Returns
    /// None where the normal vanishes (a pole) or a direction has no resolved change of the parameters.
    ///
    /// # Preconditions
    /// `order` = [`MAX_DERIVATIVE_ORDER`].
    ///
    /// # Cost
    /// Four times [`SurfaceDerivatives::normal_curvature_rate`]; no allocation.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Frame, Sphere, SurfaceEval, Torus};
    /// use pm_numerics::Vec3;
    ///
    /// let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    /// let change = |d: pm_geometry::SurfaceDerivatives| d.squared_curvature_change().expect("regular");
    /// assert!(change(Sphere::new(frame, 2.0).derivatives(0.3, 0.4, 3)) < 1e-20);
    /// assert!(change(Torus::new(frame, 5.0, 2.0).derivatives(0.3, 0.4, 3)) > 1e-6);
    /// ```
    pub fn squared_curvature_change(&self) -> Option<f64> {
        let normal = self.normal()?;
        let first = self.at(1, 0).normalized()?;
        let second = normal.cross(first);
        let rate = |direction: Vec3| Some(self.normal_curvature_rate(normal, direction.normalized()?)?.1);
        let (c0, c3) = (rate(first)?, rate(second)?);
        let (rising, falling) = (rate(first + second)?, rate(second - first)?);
        let root = sqrt(2.0);
        let c1 = (root * (rising + falling) - c3) / 3.0;
        let c2 = (root * (rising - falling) - c0) / 3.0;
        Some(c0 * c0 + 3.0 * (c1 * c1 + c2 * c2) + c3 * c3)
    }

    /// How much the normal curvature in the unit tangent direction `direction` changes at most when that direction is
    /// turned within the tangent plane by the angle `turn`: |dκ_n/dφ| · turn + (κ₁ − κ₂) · turn². In the basis of
    /// `direction` and the unit vector perpendicular to it in the tangent plane, with δ and δ⊥ their parameters, the
    /// second fundamental form is [[κ, m], [m, κ⊥]] (κ = II(δ, δ), m = II(δ, δ⊥), κ⊥ = II(δ⊥, δ⊥)): the first derivative
    /// by the angle is 2 · m, and the second is bounded by twice the difference of the principal curvatures, κ₁ − κ₂ =
    /// √((κ − κ⊥)² + 4 · m²). The normal curvature along a principal direction (m = 0) changes only to second order,
    /// along any other one to first. E.g. how far the rounding of a direction, by `turn`, carries the normal curvature
    /// taken along it.
    ///
    /// The parameters are those the surface takes for the directions ([`SurfaceDerivatives::parameters_of`]), resolved
    /// or not: where they are not (S_u and S_v nearly parallel across the direction), the bound is the sensitivity of
    /// the normal curvature as the surface computes it.
    ///
    /// # Returns
    /// The bound in 1/mm, not negative; none where the surface has no normal.
    ///
    /// # Preconditions
    /// `order` ≥ 2; `direction` is a unit vector in the tangent plane; `turn` ≥ 0.
    ///
    /// # Cost
    /// The fundamental forms and two solutions of the first one; no allocation.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Cylinder, Frame, SurfaceEval};
    /// use pm_numerics::Vec3;
    ///
    /// // A cylinder of radius 2: along its axis and around it the normal curvature is stationary (principal), so it
    /// // changes only to second order, by (1/2) · turn²; at 45° it changes at the rate 1/2.
    /// let cylinder = Cylinder::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel"), 2.0);
    /// let d = cylinder.derivatives(0.0, 0.0, 2);
    /// let along = d.normal_curvature_change(Vec3::Z, 1e-3).expect("regular");
    /// assert!((along - 0.5e-6).abs() < 1e-12);
    /// let diagonal = (Vec3::Y + Vec3::Z).normalized().expect("not zero");
    /// let across = d.normal_curvature_change(diagonal, 1e-3).expect("regular");
    /// assert!((across - (0.5e-3 + 0.5e-6)).abs() < 1e-12);
    /// ```
    pub fn normal_curvature_change(&self, direction: Vec3, turn: f64) -> Option<f64> {
        let (normal, forms) = (self.normal()?, self.fundamental_forms()?);
        let delta = self.parameters_of(direction)?;
        let across = self.parameters_of(normal.cross(direction))?;
        let (along, twist, beside) = (
            forms.second(delta, delta),
            forms.second(delta, across),
            forms.second(across, across),
        );
        let spread = sqrt((along - beside) * (along - beside) + 4.0 * twist * twist);
        Some(2.0 * twist.abs() * turn + spread * turn * turn)
    }

    /// How much more a curve through the point bends towards the normal of the surface than the surface does along the
    /// tangent of the curve: κ_C · n − κ_n(t), the curvature vector of the curve ([`CurveDerivatives::curvature`])
    /// along the normal [`SurfaceDerivatives::normal`] less the normal curvature of the surface in the direction of the
    /// tangent of the curve, projected into the tangent plane, in the parameter plane
    /// ([`FundamentalForms::normal_curvature`]), in 1 / length. Where the curve is tangent to the surface, the second
    /// derivative along the curve's arc length of its signed distance from the surface: the curve leaves the surface
    /// by ½ Δκ s² over the arc s, the second order of a touch. Empty where the surface has no normal, the curve no
    /// tangent or one along the normal, or the direction of its tangent in the parameter plane is not resolved
    /// ([`SurfaceDerivatives::resolved_parameters_of`], as at a fold).
    ///
    /// # Preconditions
    /// `self` and `curve` are of order ≥ 2.
    ///
    /// # Cost
    /// The fundamental forms and a solution of the first one; no allocation.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Circle, CurveEval, Frame, Sphere, SurfaceEval};
    /// use pm_numerics::Vec3;
    ///
    /// // A circle of radius 1 touching a sphere of radius 2 from inside at (2, 0, 0), in a plane through the normal there:
    /// // it bends by 1 against the outward normal, the sphere by 1/2, so the circle bends 1/2 more.
    /// let sphere = Sphere::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel"), 2.0);
    /// let circle = Circle::new(Frame::new(Vec3::X, Vec3::Y, Vec3::X).expect("not parallel"), 1.0);
    /// assert!(circle.eval(0.0).dist(Vec3::new(2.0, 0.0, 0.0)) < 1e-12);
    /// let gap = sphere.derivatives(0.0, 0.0, 2).normal_curvature_gap(&circle.derivatives(0.0, 2));
    /// assert!(gap.is_some_and(|g| (g + 0.5).abs() < 1e-12));
    /// ```
    pub fn normal_curvature_gap(&self, curve: &CurveDerivatives) -> Option<f64> {
        let (curvature, normal, forms) = (curve.curvature()?, self.normal()?, self.fundamental_forms()?);
        let tangent = curve.at(1).perpendicular_to(normal).normalized()?;
        let direction = self.resolved_parameters_of(tangent)?;
        Some(curvature.dot(normal) - forms.normal_curvature(direction))
    }

    /// The image S_u · d.x + S_v · d.y of a change d of the parameters: the direction in space it stands for, e.g. a
    /// principal direction of [`FundamentalForms::principal`], whose image is a unit vector.
    ///
    /// # Preconditions
    /// `order` ≥ 1.
    pub fn image(&self, d: Vec2) -> Vec3 {
        self.at(1, 0) * d.x + self.at(0, 1) * d.y
    }

    /// The change (du, dv) of the parameters whose image S_u · du + S_v · dv comes nearest to `w`: the solution of the
    /// normal equations with the first fundamental form. For a vector in the tangent plane exactly its parameters,
    /// e.g. the direction of a curve on the surface in the parameter plane. Empty where S_u and S_v are parallel.
    ///
    /// # Preconditions
    /// `order` ≥ 1.
    pub fn parameters_of(&self, w: Vec3) -> Option<Vec2> {
        let (su, sv) = (self.at(1, 0), self.at(0, 1));
        let (e, f, g) = (su.dot(su), su.dot(sv), sv.dot(sv));
        let det = e * g - f * f;
        let positive = compare_exact(
            det,
            0.0,
            "a Gram determinant as computed, not negative but by rounding: a positive one divides, and parallel \
             derivatives have no normal",
        ) == Ordering::Greater;
        if !positive || su.cross(sv).normalized().is_none() {
            return None;
        }
        let (a, b) = (su.dot(w), sv.dot(w));
        Some(Vec2::new((g * a - f * b) / det, (e * b - f * a) / det))
    }

    /// [`Self::parameters_of`] for a unit vector `w` in the tangent plane, empty where the change of the parameters is
    /// not resolved: its image S_u · du + S_v · dv misses `w` by more than [`RATE_RESOLUTION`]. So it is where S_u and
    /// S_v are nearly parallel, as at a fold of a surface or on its continuation: the rate is then so large that the
    /// rounding of its image exceeds the direction it stands for, and the squared length of that image may even vanish
    /// or turn negative, so nothing derived from the rate means anything.
    ///
    /// # Preconditions
    /// `order` ≥ 1; `w` is a unit vector.
    pub fn resolved_parameters_of(&self, w: Vec3) -> Option<Vec2> {
        let rate = self.parameters_of(w)?;
        let image = self.at(1, 0) * rate.x + self.at(0, 1) * rate.y;
        match classify((image - w).length(), RATE_RESOLUTION) {
            Comparison::Less | Comparison::Within => Some(rate),
            Comparison::Greater => None,
        }
    }

    /// The parameter step to the projection of `point` on the tangent plane at
    /// these derivatives. Returns `None` if there is no tangential displacement,
    /// no normal or no resolved parameter direction ([`Self::resolved_parameters_of`]).
    ///
    /// # Preconditions
    /// The order is at least one.
    ///
    /// # Errors
    /// None. An unavailable prediction is represented by `None`.
    ///
    /// # Cost
    /// Constant time and storage.
    pub fn tangent_step_to(&self, point: Vec3) -> Option<Vec2> {
        let along = (point - self.at(0, 0)).perpendicular_to(self.normal()?);
        Some(self.resolved_parameters_of(along.normalized()?)? * along.length())
    }

    /// The second derivative (u″, v″) of a curve on the surface with the rate `rate` = (u′, v′) and the second derivative
    /// `second` in space: C″ = S_u u″ + S_v v″ + S_uu u′² + 2 S_uv u′v′ + S_vv v′², solved for the tangential part
    /// ([`SurfaceDerivatives::parameters_of`]).
    ///
    /// # Parameters
    /// - `rate`: the first derivative of the curve in the parameter plane.
    /// - `second`: the second derivative of the curve in space.
    ///
    /// # Returns
    /// The second derivative in the parameter plane; nothing where the surface is singular.
    ///
    /// # Preconditions
    /// The order is at least 2.
    ///
    /// # Cost
    /// O(1).
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Cylinder, Frame, SurfaceEval};
    /// use pm_numerics::{Vec2, Vec3};
    ///
    /// // Around a cylinder of radius 2 at unit speed, with the rate 1/2: the angle grows evenly.
    /// let cylinder = Cylinder::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel"), 2.0);
    /// let d = cylinder.derivatives(0.0, 0.0, 2);
    /// let around = d.acceleration_of(Vec2::new(0.5, 0.0), Vec3::X * -0.5).expect("regular");
    /// assert!(around.length() < 1e-15);
    /// ```
    pub fn acceleration_of(&self, rate: Vec2, second: Vec3) -> Option<Vec2> {
        let bent = self.at(2, 0) * (rate.x * rate.x)
            + self.at(1, 1) * (2.0 * rate.x * rate.y)
            + self.at(0, 2) * (rate.y * rate.y);
        self.parameters_of(second - bent)
    }

    /// The gradient and the Hessian of D(u, v) = ½·|S(u, v) − p|² at the point: the gradient ((S − p) · S_u, (S − p) ·
    /// S_v) and the Hessian with the entries S_i · S_j + (S − p) · S_ij for i, j in {u, v}. The gradient vanishes
    /// where `p` projects onto the surface; the Hessian is the Jacobian Newton needs for that projection. The
    /// counterpart of [`CurveDerivatives::squared_distance_derivatives`] on a surface.
    ///
    /// # Preconditions
    /// `order` ≥ 2.
    pub fn squared_distance_derivatives(&self, p: Vec3) -> ([f64; 2], [[f64; 2]; 2]) {
        assert!(
            self.order >= 2,
            "the derivatives of a distance need the order 2, got {}",
            self.order
        );
        let offset = self.at(0, 0) - p;
        let (su, sv) = (self.at(1, 0), self.at(0, 1));
        let cross = su.dot(sv) + offset.dot(self.at(1, 1));
        (
            [offset.dot(su), offset.dot(sv)],
            [
                [su.dot(su) + offset.dot(self.at(2, 0)), cross],
                [cross, sv.dot(sv) + offset.dot(self.at(0, 2))],
            ],
        )
    }

    /// The rate at which the foot of a point moves in the parameter plane as the point moves: for the point `p` whose
    /// foot on the surface is this point, moving with the velocity `rate`, the velocity H⁻¹ · (rate · S_u, rate · S_v)
    /// of the parameters of its foot, with H the Hessian of ½·|S − p|² ([`Self::squared_distance_derivatives`]). It is
    /// the derivative of the equations of the foot, (S − p) · S_u = (S − p) · S_v = 0. Empty where H is not positive
    /// definite as computed: `p` lies at or beyond a centre of curvature of the surface, where the foot is no nearest
    /// point or does not move smoothly, or S_u and S_v are parallel.
    ///
    /// # Preconditions
    /// `order` ≥ 2; the point is the foot of `p`.
    ///
    /// # Cost
    /// O(1).
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Frame, Sphere, Surface, SurfaceEval};
    /// use pm_numerics::Vec3;
    ///
    /// // A point at twice the radius of a sphere: its foot moves half as fast as the point moves around the centre.
    /// let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    /// let sphere = Surface::Sphere(Sphere::new(frame, 3.0));
    /// let at = sphere.derivatives(0.4, 0.2, 2);
    /// let p = at.at(0, 0) * 2.0;
    /// let rate = at.foot_rate(p, at.at(1, 0)).expect("inside the centre of curvature");
    /// assert!((rate.x - 0.5).abs() < 1e-12 && rate.y.abs() < 1e-12);
    /// ```
    pub fn foot_rate(&self, p: Vec3, rate: Vec3) -> Option<Vec2> {
        let (_, h) = self.squared_distance_derivatives(p);
        let det = h[0][0] * h[1][1] - h[0][1] * h[1][0];
        let definite = compare_exact(
            det,
            0.0,
            "a determinant as computed: only a positive one divides, and what rounding leaves of a singular Hessian \
             gives a rate that its caller measures against the surface",
        ) == Ordering::Greater
            && compare_exact(
                h[0][0],
                0.0,
                "a diagonal entry of a Hessian as computed, positive where it is definite",
            ) == Ordering::Greater;
        if !definite {
            return None;
        }
        let (a, b) = (rate.dot(self.at(1, 0)), rate.dot(self.at(0, 1)));
        Some(Vec2::new(
            (h[1][1] * a - h[0][1] * b) / det,
            (h[0][0] * b - h[1][0] * a) / det,
        ))
    }

    /// The derivatives of the curve on the surface whose curve in the parameter plane has the derivatives `c` at the
    /// place of these derivatives, up to the order of `c`, by the chain rule: C′ = S_u u′ + S_v v′; C″ = S_uu u′² +
    /// 2 S_uv u′ v′ + S_vv v′² + S_u u″ + S_v v″; C‴ = S_uuu u′³ + 3 S_uuv u′² v′ + 3 S_uvv u′ v′² + S_vvv v′³ +
    /// 3 (S_uu u′ u″ + S_uv (u′ v″ + u″ v′) + S_vv v′ v″) + S_u u‴ + S_v v‴.
    ///
    /// # Preconditions
    /// The derivatives of the surface are those at the point of `c` (its value is not read) and reach its order.
    ///
    /// # Cost
    /// O(1), no allocation.
    pub fn along_curve(&self, c: &PCurveDerivatives) -> CurveDerivatives {
        let order = c.order();
        assert!(
            order <= self.order,
            "the chain rule of the order {order} needs the derivatives of the surface up to it, got {}",
            self.order
        );
        let mut d = CurveDerivatives::new(order);
        d.set(0, self.at(0, 0));
        let at = |k: usize| if k <= order { c.at(k) } else { Vec2::ZERO };
        let (d1, d2, d3) = (at(1), at(2), at(3));
        let (u1, v1, u2, v2, u3, v3) = (d1.x, d1.y, d2.x, d2.y, d3.x, d3.y);
        if order >= 1 {
            d.set(1, self.at(1, 0) * u1 + self.at(0, 1) * v1);
        }
        if order >= 2 {
            d.set(
                2,
                self.at(2, 0) * (u1 * u1)
                    + self.at(1, 1) * (2.0 * u1 * v1)
                    + self.at(0, 2) * (v1 * v1)
                    + self.at(1, 0) * u2
                    + self.at(0, 1) * v2,
            );
        }
        if order >= 3 {
            d.set(
                3,
                self.at(3, 0) * (u1 * u1 * u1)
                    + self.at(2, 1) * (3.0 * u1 * u1 * v1)
                    + self.at(1, 2) * (3.0 * u1 * v1 * v1)
                    + self.at(0, 3) * (v1 * v1 * v1)
                    + (self.at(2, 0) * (u1 * u2) + self.at(1, 1) * (u1 * v2 + u2 * v1) + self.at(0, 2) * (v1 * v2))
                        * 3.0
                    + self.at(1, 0) * u3
                    + self.at(0, 1) * v3,
            );
        }
        d
    }

    /// The fourth derivative of the curve on the surface whose curve in the parameter plane has the derivatives `c` up
    /// to the third order and `next` of the fourth at the place of these derivatives, by the chain rule one order above
    /// [`Self::along_curve`]: C⁗ = D⁴S[c′⁴] + 6 D³S[c′, c′, c″] + 3 D²S[c″, c″] + 4 D²S[c′, c‴] + DS[c⁗], each form
    /// DᵐS[w₁, …, wₘ] the sum over the choices of the coordinate u or v of each wⱼ, gathered by partial derivative.
    ///
    /// # Parameters
    /// - `fourth`: the partial derivatives of the fourth order there, place i holding ∂uⁱ ∂v⁴⁻ⁱ S
    ///   ([`crate::SurfaceEval::fourth_derivatives`]).
    /// - `c`: the derivatives of the curve in the parameter plane up to the third order; its value is not read.
    /// - `next`: its fourth derivative.
    ///
    /// # Preconditions
    /// These derivatives and `c` reach the order [`MAX_DERIVATIVE_ORDER`].
    ///
    /// # Cost
    /// O(1), no allocation.
    pub(crate) fn fourth_along_curve(
        &self,
        fourth: &[Vec3; FOURTH_DERIVATIVES],
        c: &PCurveDerivatives,
        next: Vec2,
    ) -> Vec3 {
        let (d1, d2, d3) = (c.at(1), c.at(2), c.at(3));
        let (u1, v1, u2, v2, u3, v3) = (d1.x, d1.y, d2.x, d2.y, d3.x, d3.y);
        along_line(fourth, d1)
            + (self.at(3, 0) * (u1 * u1 * u2)
                + self.at(2, 1) * (u1 * (2.0 * v1 * u2 + u1 * v2))
                + self.at(1, 2) * (v1 * (v1 * u2 + 2.0 * u1 * v2))
                + self.at(0, 3) * (v1 * v1 * v2))
                * 6.0
            + self.at(2, 0) * (3.0 * u2 * u2 + 4.0 * u1 * u3)
            + self.at(1, 1) * (6.0 * u2 * v2 + 4.0 * (u1 * v3 + u3 * v1))
            + self.at(0, 2) * (3.0 * v2 * v2 + 4.0 * v1 * v3)
            + self.at(1, 0) * next.x
            + self.at(0, 1) * next.y
    }

    /// The part along `normal` of the derivative of order `lower.len() + 1` of the curve on the surface through the
    /// point that follows the derivatives `lower` in space as nearly as the surface allows: its rate in the parameter
    /// plane is a′ = [`Self::parameters_of`] of `lower[0]`, its acceleration a″ = [`Self::acceleration_of`] of a′ and
    /// `lower[1]` where `lower` has two derivatives and 0 otherwise, its higher derivatives 0, and its derivative in
    /// space follows by [`Self::along_curve`]. Of one derivative w this is the second fundamental form II(w, w) in the
    /// normal `normal`, the normal curvature along w times |w|²; of two, the term of the third order that a curve on the
    /// surface with this tangent and second derivative has along `normal` (its tangential part a‴ does not reach the
    /// normal). What the other side of an Edge asks of the normal part of the derivatives of order 2 and 3 across it.
    ///
    /// # Parameters
    /// - `normal`: the unit vector the part is taken along: the surface's normal, or the common normal of two surfaces.
    /// - `lower`: the first derivative of the curve in space, and the second for the order 3.
    ///
    /// # Returns
    /// The normal part; nothing where S_u and S_v are parallel, which leaves no rate.
    ///
    /// # Preconditions
    /// One or two derivatives in `lower`; the derivatives of the surface reach the order `lower.len() + 1`; `normal` is
    /// a unit vector.
    ///
    /// # Cost
    /// O(1), no allocation.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Cylinder, Frame, SurfaceEval};
    /// use pm_numerics::Vec3;
    ///
    /// // Around a cylinder of radius 2 about z the normal curvature is 1/2, along its axis 0.
    /// let cylinder = Cylinder::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel"), 2.0);
    /// let d = cylinder.derivatives(0.0, 0.0, 2);
    /// let inward = -Vec3::X;
    /// assert!((d.normal_term(inward, &[Vec3::Y]).expect("regular") - 0.5).abs() < 1e-15);
    /// assert!(d.normal_term(inward, &[Vec3::Z]).expect("regular").abs() < 1e-15);
    /// ```
    pub fn normal_term(&self, normal: Vec3, lower: &[Vec3]) -> Option<f64> {
        let order = lower.len() + 1;
        assert!(
            (2..=MAX_DERIVATIVE_ORDER).contains(&order),
            "a normal term of the order 2 or 3, from one or two lower derivatives, got {} of them",
            lower.len()
        );
        assert!(normal.is_unit(), "a part is taken along a unit vector, got {normal:?}");
        let rate = self.parameters_of(lower[0])?;
        let mut curve = PCurveDerivatives::new(order);
        curve.set(1, rate);
        if let [_, second] = lower {
            curve.set(2, self.acceleration_of(rate, *second)?);
        }
        Some(self.along_curve(&curve).at(order).dot(normal))
    }

    /// The derivative of order `order` across an Edge, matched to what lies on the other side of it: `own` holds the
    /// derivatives of the orders 1 to `order` across the Edge into the Face (those below `order` already matched), and
    /// the result is the last of them with the condition of its order met, the rest of it kept.
    ///
    /// | Order | Result |
    /// |---|---|
    /// | 1 | `own[0]` turned about the tangent of the Edge into the plane normal to `normal`, onto the side of the Face (normal × tangent), keeping its length and its part along the tangent |
    /// | 2 | `own[1]` with its part along `normal` set to the [`Self::normal_term`] of the other side along `own[0]` |
    /// | 3 | `own[2]` with its part along `normal` set to the [`Self::normal_term`] of the other side along `own[0]` and `own[1]` |
    ///
    /// With two surfaces in `sides` (an Edge between two Faces that are both rebuilt) the term is the mean of their
    /// terms, and `normal` their common normal; the order 1 reads no surface.
    ///
    /// # Parameters
    /// - `order`: the order of the condition, 1 to 3.
    /// - `own`: the derivatives of the orders 1 to `order` across the Edge, into the Face.
    /// - `tangent`: the unit tangent of the Edge in the sense in which the Loop of the Face runs along it, the Face on
    ///   its left seen from the outward normal.
    /// - `normal`: the outward unit normal of the other side at the place.
    /// - `sides`: the derivatives of the surfaces of the other side at the place, up to `order`.
    ///
    /// # Returns
    /// The matched derivative of order `order`; nothing where a surface of the other side has no rate along `own[0]`
    /// ([`Self::normal_term`]).
    ///
    /// # Preconditions
    /// `order` is 1 to 3 and `own` has `order` derivatives; `normal` is a unit vector and `tangent` a unit vector not
    /// parallel to it (the Edge lies on the other side, so its tangent lies in the tangent plane there within the
    /// tolerance of the Edge); for the orders 2 and 3, one or two surfaces in `sides`.
    ///
    /// # Cost
    /// O(1) per surface, no allocation.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::SurfaceDerivatives;
    /// use pm_numerics::Vec3;
    ///
    /// // An Edge along x on a floor facing up (+z): a derivative across that rises at 45° is laid flat into the floor,
    /// // on the side of the Face (+y), at the same length.
    /// let own = Vec3::new(0.0, 1.0, 1.0);
    /// let matched = SurfaceDerivatives::matched_cross_derivative(1, &[own], Vec3::X, Vec3::Z, &[]).expect("order 1");
    /// assert!(matched.dist(Vec3::new(0.0, std::f64::consts::SQRT_2, 0.0)) < 1e-15);
    /// ```
    pub fn matched_cross_derivative(
        order: usize,
        own: &[Vec3],
        tangent: Vec3,
        normal: Vec3,
        sides: &[SurfaceDerivatives],
    ) -> Option<Vec3> {
        assert!(
            (1..=MAX_DERIVATIVE_ORDER).contains(&order) && own.len() == order,
            "a condition of the order 1 to {MAX_DERIVATIVE_ORDER} on as many derivatives, got the order {order} on {}",
            own.len()
        );
        assert!(
            normal.is_unit() && tangent.is_unit(),
            "a match to unit directions, got {normal:?} and {tangent:?}"
        );
        if order == 1 {
            let along = tangent
                .perpendicular_to(normal)
                .normalized()
                .expect("the tangent of an Edge lies in the tangent plane of the other side, which it lies on");
            let share = own[0].dot(along);
            let across = (own[0] - along * share).length();
            return Some(along * share + normal.cross(along) * across);
        }
        assert!(
            (1..=2).contains(&sides.len()),
            "the other side of an Edge is one surface or the mean of two, got {}",
            sides.len()
        );
        let mut sum = 0.0;
        for side in sides {
            sum += side.normal_term(normal, &own[..order - 1])?;
        }
        let term = sum / sides.len() as f64;
        Some(own[order - 1].perpendicular_to(normal) + normal * term)
    }

    /// The derivatives of the parameter line through the point up to the same order: the u line (`axis` U, v fixed)
    /// with the derivatives (k, 0), or the v line (`axis` V, u fixed) with (0, k).
    pub fn along(&self, axis: ParameterAxis) -> CurveDerivatives {
        let mut line = CurveDerivatives::new(self.order);
        for k in 0..=self.order {
            line.set(
                k,
                match axis {
                    ParameterAxis::U => self.at(k, 0),
                    ParameterAxis::V => self.at(0, k),
                },
            );
        }
        line
    }
}

/// The unit normal of a surface at a point with its derivatives along the parameter lines
/// ([`SurfaceDerivatives::oriented_normal`]).
///
/// Invariant: `n` = `sign` · (S_u × S_v) / `length` with `length` > 0 and `sign` ±1; `nu` and `nv` are orthogonal to
/// `n`. Established by [`SurfaceDerivatives::oriented_normal`].
///
/// # Cost
/// 80 bytes, `Copy`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct OrientedNormal {
    /// The unit normal.
    pub n: Vec3,
    /// ∂n / ∂u.
    pub nu: Vec3,
    /// ∂n / ∂v.
    pub nv: Vec3,
    /// The sign that orients S_u × S_v like the normal: −1 or +1.
    pub sign: f64,
    /// |S_u × S_v|.
    pub length: f64,
}

impl OrientedNormal {
    /// Velocity of the oriented unit normal for the given velocity in the parameter plane.
    /// It is perpendicular to the normal, and changes sign with the orientation.
    ///
    /// # Preconditions
    /// The velocity is finite and expressed in the parameters used for the partial derivatives.
    pub fn rate(&self, velocity: Vec2) -> Vec3 {
        self.nu * velocity.x + self.nv * velocity.y
    }
}

/// The first fundamental form (e, f, g) and the second (l, m, n) of a surface at a point.
///
/// # Cost
/// 48 bytes, `Copy`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FundamentalForms {
    /// S_u · S_u.
    pub e: f64,
    /// S_u · S_v.
    pub f: f64,
    /// S_v · S_v.
    pub g: f64,
    /// S_uu · n.
    pub l: f64,
    /// S_uv · n.
    pub m: f64,
    /// S_vv · n.
    pub n: f64,
}

impl FundamentalForms {
    /// The second fundamental form as a bilinear form of two directions in the parameter plane: l·a_u·b_u +
    /// m·(a_u·b_v + a_v·b_u) + n·a_v·b_v. Of one direction with itself, the change of the height above the tangent
    /// plane along it, to second order.
    pub fn second(&self, a: Vec2, b: Vec2) -> f64 {
        self.l * a.x * b.x + self.m * (a.x * b.y + a.y * b.x) + self.n * a.y * b.y
    }

    /// The mean curvature H = (κ₁ + κ₂) / 2 = (l·g − 2·m·f + n·e) / (2·(e·g − f²)), for the normal of the forms:
    /// positive where the surface bends towards the normal on average; a plane has 0, a sphere of radius r with the
    /// normal outwards −1/r, a cylinder of radius r −1/(2r).
    ///
    /// # Preconditions
    /// e·g − f² > 0. It is |S_u × S_v|², which [`SurfaceDerivatives::fundamental_forms`] establishes: it gives the
    /// forms only where the normal exists.
    pub fn mean_curvature(&self) -> f64 {
        let first = self.e * self.g - self.f * self.f;
        assert!(
            compare_exact(first, 0.0, "a squared area as computed, checked as the precondition") == Ordering::Greater,
            "a mean curvature needs a regular point, got the first form ({}, {}, {})",
            self.e,
            self.f,
            self.g
        );
        (self.l * self.g - 2.0 * self.m * self.f + self.n * self.e) / (2.0 * first)
    }

    /// The Gaussian curvature K = κ₁ · κ₂ = (l·n − m²) / (e·g − f²): independent of the normal; a plane and a cylinder
    /// have 0, a sphere of radius r 1/r², a saddle a negative one.
    ///
    /// # Preconditions
    /// As for [`FundamentalForms::mean_curvature`].
    pub fn gaussian_curvature(&self) -> f64 {
        let first = self.e * self.g - self.f * self.f;
        assert!(
            compare_exact(first, 0.0, "a squared area as computed, checked as the precondition") == Ordering::Greater,
            "a Gaussian curvature needs a regular point, got the first form ({}, {}, {})",
            self.e,
            self.f,
            self.g
        );
        (self.l * self.n - self.m * self.m) / first
    }

    /// The principal curvatures k1 ≥ k2 and their directions, for the normal of the forms.
    ///
    /// The first form is factored as L·Lᵀ (Cholesky, L lower triangular with the diagonal √e and √(e·g − f²) / √e), so
    /// that the shape operator becomes the symmetric matrix L⁻¹ · II · L⁻ᵀ in coordinates orthonormal in space; its
    /// eigenvalues are the principal curvatures ([`SymmetricEigen2`]) and an eigenvector w gives the direction L⁻ᵀ · w
    /// in the parameter plane, of length 1 in the first form. Where the curvatures agree within
    /// [`UMBILIC_RESOLUTION`] of the larger magnitude (a plane, a sphere, an umbilic of a free form), every direction
    /// is principal: then both are the mean curvature, and the directions are the u line and the direction
    /// perpendicular to it.
    ///
    /// # Returns
    /// The curvatures and directions, [`Principal`].
    ///
    /// # Preconditions
    /// As for [`FundamentalForms::mean_curvature`]: e·g − f² > 0 (a regular point).
    ///
    /// # Cost
    /// Two square roots and one arctangent with its sine and cosine; no allocation.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::FundamentalForms;
    ///
    /// // A cylinder of radius 2 with u around (|S_u| = 2) and v along the axis, the normal outwards: around it bends
    /// // away from the normal (−1/2), along the axis not at all.
    /// let forms = FundamentalForms { e: 4.0, f: 0.0, g: 1.0, l: -2.0, m: 0.0, n: 0.0 };
    /// let principal = forms.principal();
    /// assert_eq!((principal.k1, principal.k2), (0.0, -0.5));
    /// assert!(!principal.umbilic);
    /// // The direction of k2 runs around: along u, of length 1/2 in the parameter so that its image is a unit vector.
    /// assert!((principal.d2.x.abs() - 0.5).abs() < 1e-15 && principal.d2.y.abs() < 1e-15);
    /// ```
    pub fn principal(&self) -> Principal {
        let first = self.e * self.g - self.f * self.f;
        assert!(
            compare_exact(first, 0.0, "a squared area as computed, checked as the precondition") == Ordering::Greater
                && compare_exact(self.e, 0.0, "a squared length, positive where the area is") == Ordering::Greater,
            "principal curvatures need a regular point, got the first form ({}, {}, {})",
            self.e,
            self.f,
            self.g
        );
        // L = [[a, 0], [b, c]] with L·Lᵀ the first form.
        let a = sqrt(self.e);
        let b = self.f / a;
        let c = sqrt(first) / a;
        // S = L⁻¹ · II · L⁻ᵀ, written out.
        let s11 = self.l / (a * a);
        let s12 = (self.m - self.l * b / a) / (a * c);
        let s22 = (self.n - 2.0 * b * self.m / a + b * b * self.l / (a * a)) / (c * c);
        let eigen = SymmetricEigen2::new(s11, s12, s22);
        // From orthonormal coordinates w to the parameter plane: L⁻ᵀ · w.
        let to_parameters = |w: Vec2| Vec2::new(w.x / a - b * w.y / (a * c), w.y / c);
        let scale = eigen.mean().abs() + eigen.radius();
        let umbilic = compare_exact(
            eigen.radius(),
            0.0,
            "a radius of eigenvalues, not negative: exactly zero for a multiple of the identity",
        ) == Ordering::Equal
            || match classify(eigen.radius(), UMBILIC_RESOLUTION * scale) {
                Comparison::Less | Comparison::Within => true,
                Comparison::Greater => false,
            };
        if umbilic {
            return Principal {
                k1: eigen.mean(),
                k2: eigen.mean(),
                d1: to_parameters(Vec2::new(1.0, 0.0)),
                d2: to_parameters(Vec2::new(0.0, 1.0)),
                umbilic,
            };
        }
        let w = eigen.axis();
        Principal {
            k1: eigen.larger(),
            k2: eigen.smaller(),
            d1: to_parameters(w),
            d2: to_parameters(w.perpendicular()),
            umbilic,
        }
    }

    /// The normal curvature in the direction (du, dv): (l du² + 2 m du dv + n dv²) / (e du² + 2 f du dv + g dv²),
    /// positive where the surface bends towards the normal.
    ///
    /// # Preconditions
    /// `direction` is not zero.
    pub fn normal_curvature(&self, direction: Vec2) -> f64 {
        let (du, dv) = (direction.x, direction.y);
        let first = self.e * du * du + 2.0 * self.f * du * dv + self.g * dv * dv;
        assert!(
            compare_exact(first, 0.0, "a squared length as computed, checked as the precondition") == Ordering::Greater,
            "a normal curvature needs a direction, got {direction:?}"
        );
        (self.l * du * du + 2.0 * self.m * du * dv + self.n * dv * dv) / first
    }
}

/// The principal curvatures of a surface at a point and their directions in the parameter plane
/// ([`FundamentalForms::principal`]), for the normal of the forms: positive where the surface bends towards it.
///
/// Invariant: `k1` ≥ `k2`; `d1` and `d2` are unit vectors in the first fundamental form and perpendicular in it, `d1`
/// the direction of `k1`; `umbilic` exactly where the curvatures are equal within [`UMBILIC_RESOLUTION`], and then
/// `k1` = `k2` and the directions are those of the parameter lines made perpendicular (every direction is principal).
/// Established by [`FundamentalForms::principal`].
///
/// # Cost
/// 56 bytes, `Copy`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Principal {
    /// The larger principal curvature, in 1/mm.
    pub k1: f64,
    /// The smaller principal curvature, in 1/mm.
    pub k2: f64,
    /// The direction of `k1` in the parameter plane, of length 1 in the first fundamental form: its image
    /// S_u · d1.x + S_v · d1.y is a unit vector in space.
    pub d1: Vec2,
    /// The direction of `k2`, as `d1`.
    pub d2: Vec2,
    /// True where both curvatures are equal (a plane, a sphere, the umbilics of a general surface).
    pub umbilic: bool,
}

impl Principal {
    /// The curvatures and directions for the opposite normal: −k2 and −k1 swap places with their directions, so that
    /// `k1` stays the larger. E.g. for the normal of a face where it points against the normal of its surface.
    pub fn negated(&self) -> Principal {
        Principal {
            k1: -self.k2,
            k2: -self.k1,
            d1: self.d2,
            d2: self.d1,
            umbilic: self.umbilic,
        }
    }

    /// The mean curvature (k1 + k2) / 2.
    pub fn mean(&self) -> f64 {
        (self.k1 + self.k2) / 2.0
    }

    /// The Gaussian curvature k1 · k2.
    pub fn gaussian(&self) -> f64 {
        self.k1 * self.k2
    }

    /// The larger magnitude of the two curvatures, max(|k1|, |k2|): the bound of the normal curvature in every
    /// direction, and of the turn of the unit normal per unit of length moved on the surface in any direction (the
    /// shape operator, whose eigenvalues are k1 and k2). Taken as |mean| + (k1 − k2) / 2, which is that maximum because
    /// `k1` ≥ `k2`.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::FundamentalForms;
    ///
    /// // A cylinder of radius 2 with the normal outwards: −1/2 around it, 0 along the axis.
    /// let forms = FundamentalForms { e: 4.0, f: 0.0, g: 1.0, l: -2.0, m: 0.0, n: 0.0 };
    /// assert_eq!(forms.principal().largest_magnitude(), 0.5);
    /// ```
    pub fn largest_magnitude(&self) -> f64 {
        self.mean().abs() + (self.k1 - self.k2) / 2.0
    }

    /// Whether the offset of the surface by `distance` along its normal is a surface at this point: along a principal
    /// direction the offset is the surface scaled by 1 − `distance` · k, so it stays one, not turned inside out, where
    /// that is positive for both curvatures: where the offset moves towards a centre of curvature (`distance` · k > 0),
    /// the radius 1 / |k| is longer than |`distance`| by more than the linear resolution
    /// ([`Principal::radius_clears`]).
    ///
    /// # Preconditions
    /// `distance` is finite.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Frame, Sphere, SurfaceEval};
    /// use pm_numerics::Vec3;
    ///
    /// // A sphere of radius 3, whose normal points away from its centre: it has an offset outwards by any distance,
    /// // and inwards by less than its radius.
    /// let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    /// let at = Sphere::new(frame, 3.0).derivatives(0.3, 0.4, 2);
    /// let principal = at.fundamental_forms().expect("off the poles").principal();
    /// assert!(principal.clears(10.0) && principal.clears(-2.0));
    /// assert!(!principal.clears(-3.0) && !principal.clears(-4.0));
    /// ```
    pub fn clears(&self, distance: f64) -> bool {
        self.radii_towards(distance)
            .all(|radius| Principal::radius_clears(radius, distance.abs()))
    }

    /// On which side of the nearest centre of curvature the offset of the surface by `distance` along its normal lies,
    /// the shortest principal radius it moves towards against its length: `Greater` short of every centre, `Within` at
    /// one, where the offset collapses and a ball of that radius touches the surface along a curve, `Less` beyond one,
    /// where the offset is turned inside out and a ball of that radius that touches the surface here crosses it.
    ///
    /// Tells a ball that is too large for a surface from one that just fits it, which [`Principal::clears`] does not:
    /// that asks whether the offset is a surface, with room for the least size of a feature.
    ///
    /// # Preconditions
    /// `distance` is finite.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::FundamentalForms;
    /// use pm_numerics::Comparison;
    ///
    /// // A cylinder of radius 2 with the normal outwards: inwards its axis lies at 2, outwards there is no centre.
    /// let forms = FundamentalForms { e: 4.0, f: 0.0, g: 1.0, l: -2.0, m: 0.0, n: 0.0 };
    /// let sides = [-1.5, -2.0, -2.5, 2.5].map(|distance| forms.principal().side_of_centre(distance));
    /// assert_eq!(sides, [Comparison::Greater, Comparison::Within, Comparison::Less, Comparison::Greater]);
    /// ```
    pub fn side_of_centre(&self, distance: f64) -> Comparison {
        let shortest = smallest_exact(
            self.radii_towards(distance),
            f64::INFINITY,
            "principal radii at one point, the shorter of which the offset reaches first; a tie changes nothing",
        );
        compare_with_tolerance(shortest, distance.abs(), LINEAR_RESOLUTION)
    }

    /// The least factor by which the offset of the surface by `distance` along its normal scales a principal direction:
    /// 1 − `distance` · k for the curvature that shrinks it most. 1 where the surface is flat, between 0 and 1 short of
    /// a centre of curvature, 0 at one, where the offset collapses, and negative beyond it, where the offset is turned
    /// inside out ([`Principal::side_of_centre`] tells these places apart at the linear resolution).
    ///
    /// Without a unit and finite also where a principal radius is infinite, so that it can be compared along a curve
    /// on the surface to find where it is least.
    ///
    /// # Preconditions
    /// `distance` is finite.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::FundamentalForms;
    ///
    /// // A cylinder of radius 2 with the normal outwards: inwards the offset by 1 halves the circle, the one by 2 is
    /// // its axis; outwards and along the axis nothing shrinks.
    /// let forms = FundamentalForms { e: 4.0, f: 0.0, g: 1.0, l: -2.0, m: 0.0, n: 0.0 };
    /// let stretches = [-1.0, -2.0, -3.0, 1.0].map(|distance| forms.principal().stretch(distance));
    /// assert_eq!(stretches, [0.5, 0.0, -0.5, 1.0]);
    /// ```
    pub fn stretch(&self, distance: f64) -> f64 {
        smallest_exact(
            [self.k1, self.k2].map(|curvature| 1.0 - distance * curvature),
            f64::INFINITY,
            "the scales of the principal directions at one point, the smaller of which counts; a tie changes nothing",
        )
    }

    /// The principal radii of curvature whose centres lie on the side the offset by `distance` moves to.
    fn radii_towards(&self, distance: f64) -> impl Iterator<Item = f64> {
        [self.k1, self.k2].into_iter().filter_map(move |curvature| {
            let towards = compare_exact(
                curvature * distance,
                0.0,
                "the product of a curvature and a distance: positive where both have one sign",
            ) == Ordering::Greater;
            towards.then(|| 1.0 / curvature.abs())
        })
    }

    /// Whether a radius of curvature, offset towards its centre by the distance, leaves a radius the offset is a
    /// surface with: one that is regular at the linear resolution ([`pm_numerics::is_regular_within`]), longer than
    /// the least size of a feature, [`MIN_FEATURE_FACTOR`] resolutions, by more than the resolution. What is left
    /// within the resolution of that size, or below it, is no radius of a surface: a move by the resolution changes
    /// its normals by any amount. The one rule for the radius of an analytic surface and the principal radii of every
    /// other one ([`Principal::clears`]).
    ///
    /// # Preconditions
    /// Neither is negative.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::Principal;
    ///
    /// assert!(Principal::radius_clears(20.0, 5.0));
    /// assert!(!Principal::radius_clears(20.0, 20.0) && !Principal::radius_clears(20.0, 25.0));
    /// // A radius of 2 offset by 1.9999 leaves a ten-thousandth, the least size of a feature: no surface.
    /// assert!(Principal::radius_clears(2.0, 1.99) && !Principal::radius_clears(2.0, 1.9999));
    /// ```
    pub fn radius_clears(radius: f64, distance: f64) -> bool {
        match compare_with_tolerance(
            radius - distance,
            MIN_FEATURE_FACTOR * LINEAR_RESOLUTION,
            LINEAR_RESOLUTION,
        ) {
            Comparison::Greater => true,
            Comparison::Within | Comparison::Less => false,
        }
    }
}

/// A point of a curve in space and its derivatives C, C′, C″, C‴ up to `order`.
///
/// Invariant: `order` ≤ [`MAX_DERIVATIVE_ORDER`]; entries above `order` are zero. Established by
/// [`CurveDerivatives::new`].
///
/// # Cost
/// 104 bytes, `Copy`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CurveDerivatives {
    order: usize,
    values: [Vec3; MAX_DERIVATIVE_ORDER + 1],
}

impl CurveDerivatives {
    /// All derivatives up to `order` zero, to be filled by the curve.
    ///
    /// # Preconditions
    /// `order` ≤ [`MAX_DERIVATIVE_ORDER`].
    pub fn new(order: usize) -> CurveDerivatives {
        assert_order(order);
        CurveDerivatives {
            order,
            values: [Vec3::ZERO; MAX_DERIVATIVE_ORDER + 1],
        }
    }

    /// The order up to which the derivatives are present.
    pub fn order(&self) -> usize {
        self.order
    }

    /// The arc length of the curve at this place, `length`, with its derivatives by the parameter up to `order`: s′ =
    /// |C′|, s″ = C′·C″ / s′ and s‴ = (C″·C″ + C′·C‴ − s″²) / s′; the slots above `order` are 0.
    ///
    /// # Preconditions
    /// The derivatives are present up to `order`; the curve is regular here for `order` ≥ 2.
    ///
    /// # Cost
    /// O(1).
    pub(crate) fn arc_length(&self, length: f64, order: usize) -> [f64; MAX_DERIVATIVE_ORDER + 1] {
        let mut out = [length, 0.0, 0.0, 0.0];
        if order >= 1 {
            out[1] = self.at(1).length();
        }
        if order >= 2 {
            out[2] = self.at(1).dot(self.at(2)) / out[1];
        }
        if order >= 3 {
            out[3] = (self.at(2).dot(self.at(2)) + self.at(1).dot(self.at(3)) - out[2] * out[2]) / out[1];
        }
        out
    }

    /// Sets the k-th derivative.
    ///
    /// # Preconditions
    /// k ≤ `order`.
    pub fn set(&mut self, k: usize, value: Vec3) {
        assert!(
            k <= self.order,
            "the derivative {k} lies above the order {}",
            self.order
        );
        self.values[k] = value;
    }

    /// The k-th derivative; 0 is the point.
    ///
    /// # Preconditions
    /// k ≤ `order`.
    pub fn at(&self, k: usize) -> Vec3 {
        assert!(
            k <= self.order,
            "the derivative {k} lies above the order {}",
            self.order
        );
        self.values[k]
    }

    /// Whether a stationary distance to a point has a resolved minimum.
    ///
    /// The second derivative of half the squared distance is
    /// |C′|² − (q − C) · C″. Moving q by one linear resolution changes it
    /// by at most that resolution times |C″|.
    ///
    /// # Parameters
    /// `q` is the point whose distance is stationary at this parameter.
    ///
    /// # Returns
    /// True for positive curvature of the squared distance beyond that
    /// uncertainty. An unresolved stationary point gives false.
    ///
    /// # Preconditions
    /// The order is at least two.
    ///
    /// # Errors
    /// None.
    ///
    /// # Cost
    /// Constant time without allocation.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::CurveDerivatives;
    /// use pm_numerics::Vec3;
    /// let mut circle = CurveDerivatives::new(2);
    /// circle.set(0, Vec3::X);
    /// circle.set(1, Vec3::Y);
    /// circle.set(2, -Vec3::X);
    /// assert!(circle.is_minimum_of_distance(Vec3::X * 2.0));
    /// assert!(!circle.is_minimum_of_distance(Vec3::ZERO));
    /// ```
    pub fn is_minimum_of_distance(&self, q: Vec3) -> bool {
        let v = self.at(1);
        let a = self.at(2);
        match compare_with_tolerance((q - self.at(0)).dot(a), v.dot(v), LINEAR_RESOLUTION * a.length()) {
            Comparison::Less => true,
            Comparison::Within | Comparison::Greater => false,
        }
    }

    /// The curvature vector (C″ − (C″ · T) T) / |C′|² with T = C′ / |C′|; empty where C′ vanishes.
    ///
    /// # Preconditions
    /// `order` ≥ 2.
    pub fn curvature(&self) -> Option<Vec3> {
        assert!(self.order >= 2, "the curvature needs the order 2, got {}", self.order);
        let d1 = self.at(1);
        let t = d1.normalized()?;
        let d2 = self.at(2);
        Some(d2.perpendicular_to(t) * (1.0 / d1.dot(d1)))
    }

    /// The derivatives of the same curve by its length s instead of its parameter, up to the same order: the unit tangent
    /// T, the curvature vector κ and its rate. With the speed v = |C′| and its derivatives v′ and v″ by the parameter
    /// they follow from C″ = v² κ + v′ T and C‴ = v³ κ′ + 3 v v′ κ + v″ T. Empty where C′ vanishes.
    ///
    /// # Preconditions
    /// The order lies between 1 and 3.
    ///
    /// # Cost
    /// Constant time without allocation.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Circle, Curve, CurveEval, Frame};
    /// use pm_numerics::Vec3;
    /// // A circle of radius 2 at the angle 0: by its length it turns back with 1/2, and that turns with 1/4.
    /// let circle = Curve::Circle(Circle::new(Frame::WORLD, 2.0));
    /// let by_length = circle.derivatives(0.0, 3).by_length().expect("a circle moves");
    /// assert!(by_length.at(1).coincides(Vec3::Y, 1e-14));
    /// assert!(by_length.at(2).coincides(Vec3::X * -0.5, 1e-14));
    /// assert!(by_length.at(3).coincides(Vec3::Y * -0.25, 1e-14));
    /// ```
    pub fn by_length(&self) -> Option<CurveDerivatives> {
        assert!(
            (1..=3).contains(&self.order),
            "the derivatives by the length are known for the orders 1 to 3, got {}",
            self.order
        );
        let tangent = self.at(1).normalized()?;
        let [_, speed, speed_rate, speed_second] = self.arc_length(0.0, self.order);
        let mut by_length = CurveDerivatives::new(self.order);
        by_length.set(0, self.at(0));
        by_length.set(1, tangent);
        if self.order >= 2 {
            let bend = (self.at(2) - tangent * speed_rate) * (1.0 / (speed * speed));
            by_length.set(2, bend);
            if self.order == 3 {
                let rest = self.at(3) - bend * (3.0 * speed * speed_rate) - tangent * speed_second;
                by_length.set(3, rest * (1.0 / (speed * speed * speed)));
            }
        }
        Some(by_length)
    }

    /// The signed curvature about `axis`: (C′ × C″) · axis / |C′|³, positive where the curve bends counterclockwise
    /// seen from the tip of `axis`. For a curve in a plane with the unit normal `axis` it is the curvature with its
    /// sign, the length of [`CurveDerivatives::curvature`]. Empty where C′ vanishes.
    ///
    /// # Preconditions
    /// `order` ≥ 2.
    pub fn curvature_about(&self, axis: Vec3) -> Option<f64> {
        assert!(self.order >= 2, "the curvature needs the order 2, got {}", self.order);
        let (d1, d2) = (self.at(1), self.at(2));
        let speed = d1.length();
        let moves = compare_exact(
            speed,
            0.0,
            "a length as computed: only a derivative of length 0 has no direction, any other one divides",
        ) == Ordering::Greater;
        moves.then(|| d1.cross(d2).dot(axis) / (speed * speed * speed))
    }

    /// The first and second derivative of D(t) = ½·|C(t) − p|² at the point: ((C − p) · C′, C′ · C′ + (C − p) · C″).
    /// D′ vanishes where `p` projects onto the curve; D″ is the derivative Newton needs for that projection.
    ///
    /// # Preconditions
    /// The order is at least 2.
    pub fn squared_distance_derivatives(&self, p: Vec3) -> (f64, f64) {
        assert!(
            self.order >= 2,
            "the derivatives of a distance need the order 2, got {}",
            self.order
        );
        let (d1, d2) = (self.at(1), self.at(2));
        let offset = self.at(0) - p;
        (offset.dot(d1), d1.dot(d1) + offset.dot(d2))
    }
}

/// A point of a curve in the parameter plane and its derivatives up to `order`.
///
/// Invariant: `order` ≤ [`MAX_DERIVATIVE_ORDER`]; entries above `order` are zero. Established by
/// [`PCurveDerivatives::new`].
///
/// # Cost
/// 72 bytes, `Copy`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PCurveDerivatives {
    order: usize,
    values: [Vec2; MAX_DERIVATIVE_ORDER + 1],
}

impl PCurveDerivatives {
    /// All derivatives up to `order` zero, to be filled by the curve.
    ///
    /// # Preconditions
    /// `order` ≤ [`MAX_DERIVATIVE_ORDER`].
    pub fn new(order: usize) -> PCurveDerivatives {
        assert_order(order);
        PCurveDerivatives {
            order,
            values: [Vec2::ZERO; MAX_DERIVATIVE_ORDER + 1],
        }
    }

    /// The order up to which the derivatives are present.
    pub fn order(&self) -> usize {
        self.order
    }

    /// Sets the k-th derivative.
    ///
    /// # Preconditions
    /// k ≤ `order`.
    pub fn set(&mut self, k: usize, value: Vec2) {
        assert!(
            k <= self.order,
            "the derivative {k} lies above the order {}",
            self.order
        );
        self.values[k] = value;
    }

    /// The k-th derivative; 0 is the point.
    ///
    /// # Preconditions
    /// k ≤ `order`.
    pub fn at(&self, k: usize) -> Vec2 {
        assert!(
            k <= self.order,
            "the derivative {k} lies above the order {}",
            self.order
        );
        self.values[k]
    }

    /// The signed curvature (C′ × C″) / |C′|³, positive where the curve bends counterclockwise (to the left of its
    /// direction), as [`CurveDerivatives::curvature_about`] the normal of the plane. Empty where C′ vanishes.
    ///
    /// # Preconditions
    /// `order` ≥ 2.
    pub fn curvature(&self) -> Option<f64> {
        assert!(self.order >= 2, "the curvature needs the order 2, got {}", self.order);
        let (d1, d2) = (self.at(1), self.at(2));
        let speed = d1.length();
        let moves = compare_exact(
            speed,
            0.0,
            "a length as computed: only a derivative of length 0 has no direction, any other one divides",
        ) == Ordering::Greater;
        moves.then(|| d1.cross(d2) / (speed * speed * speed))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The derivatives at (0.4, 0.3) of the graph z = f(x, y) with x = u + a v and y = b v + c u², f = x³/9 + x y² / 7.
    fn graph(a: f64, b: f64, c: f64, (x, y): (f64, f64)) -> SurfaceDerivatives {
        use crate::{KnotVector, NurbsSurface, SurfaceEval};
        // One Bézier patch of degree 6 over [0, 1]² through the graph, fitted at as many places as it has points.
        let knots = std::sync::Arc::new(KnotVector::clamped_uniform(6, 1).expect("one span"));
        let at = |u: f64, v: f64| {
            let (x, y) = (u + a * v, b * v + c * u * u);
            Vec3::new(x, y, x * x * x / 9.0 + x * y * y / 7.0)
        };
        let mut square = pm_numerics::Matrix::zeros(7, 7);
        for i in 0..7 {
            let basis = knots.basis(i as f64 / 6.0, 0);
            (0..7).for_each(|r| square[(i, r)] = basis.at(0, r));
        }
        let mut squared = pm_numerics::Matrix::zeros(7, 7);
        for (i, j) in (0..7).flat_map(|i| (0..7).map(move |j| (i, j))) {
            squared[(i, j)] = (0..7).map(|k| square[(k, i)] * square[(k, j)]).sum();
        }
        let factored = squared.cholesky().expect("the places settle the points");
        let through = |values: Vec<Vec3>| -> Vec<Vec3> {
            let right: Vec<Vec3> = (0..7)
                .map(|r| (0..7).fold(Vec3::ZERO, |sum, i| sum + values[i] * square[(i, r)]))
                .collect();
            factored.solve_points(&right)
        };
        let rows: Vec<Vec<Vec3>> = (0..7)
            .map(|i| through((0..7).map(|j| at(i as f64 / 6.0, j as f64 / 6.0)).collect()))
            .collect();
        let columns: Vec<Vec<Vec3>> = (0..7)
            .map(|j| through(rows.iter().map(|row| row[j]).collect()))
            .collect();
        let points = (0..7)
            .flat_map(|i| columns.iter().map(move |column| column[i]))
            .collect();
        let surface = NurbsSurface::new(knots.clone(), knots, points, Vec::new()).expect("a graph is regular");
        // The parameters of the place (x, y).
        let (mut u, mut v) = (x, y);
        for _ in 0..60 {
            (u, v) = (x - a * v, (y - c * u * u) / b);
        }
        surface.derivatives(u, v, 3)
    }

    #[test]
    fn the_change_of_the_curvature_belongs_to_the_surface_and_not_to_its_parameters() {
        let straight = graph(0.0, 1.0, 0.0, (0.4, 0.3))
            .squared_curvature_change()
            .expect("regular");
        let oblique = graph(0.3, 1.2, 0.2, (0.4, 0.3))
            .squared_curvature_change()
            .expect("regular");
        assert!(straight > 0.1, "{straight}");
        assert!((straight - oblique).abs() < 1e-6 * straight, "{straight} {oblique}");
    }

    #[test]
    fn the_change_of_the_curvature_of_a_torus_is_the_known_one() {
        use crate::{Frame, SurfaceEval, Torus};
        // Along the circle of latitude the curvature is cos v / w with w = R + r cos v and along the section 1/r. The
        // only components that do not vanish are the three alike of the derivative along the section of that of the
        // latitude: (cos v / w)′ / r = −R sin v / (r w²).
        let (major, minor, v) = (5.0, 2.0, 0.7);
        let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame");
        let d = Torus::new(frame, major, minor).derivatives(0.3, v, 3);
        let wide = major + minor * pm_numerics::cos(v);
        let component = major * pm_numerics::sin(v) / (minor * wide * wide);
        let change = d.squared_curvature_change().expect("regular");
        assert!(
            (change - 3.0 * component * component).abs() < 1e-12 * change,
            "{change}"
        );
    }

    #[test]
    fn the_acceleration_of_a_curve_on_a_surface_inverts_the_chain_rule() {
        // A curve on a torus with the rate (u', v') and the second derivative (u'', v''): what the chain rule makes of
        // them in space gives them back, also with a part along the normal, which no curve on the surface has.
        let frame = crate::Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
        let torus = crate::Surface::Torus(crate::Torus::new(frame, 5.0, 2.0));
        let (rate, second) = (Vec2::new(0.7, -0.3), Vec2::new(-0.2, 0.9));
        let d = crate::SurfaceEval::derivatives(&torus, 0.4, 1.1, 2);
        let mut on = PCurveDerivatives::new(2);
        on.set(0, Vec2::new(0.4, 1.1));
        on.set(1, rate);
        on.set(2, second);
        let bent = d.along_curve(&on).at(2);
        let normal = crate::SurfaceEval::normal(&torus, 0.4, 1.1);
        for w in [bent, bent + normal * 3.0] {
            let back = d.acceleration_of(rate, w).expect("a regular tangent plane");
            assert!((back - second).length() < 1e-12, "{back:?}");
        }
        // Where the surface is singular there is none: both parameters run one way.
        let mut flat = SurfaceDerivatives::new(2);
        flat.set(1, 0, Vec3::X);
        flat.set(0, 1, Vec3::X);
        assert_eq!(flat.acceleration_of(rate, bent), None);
    }

    #[test]
    fn the_derivatives_along_a_curve_on_a_surface_follow_the_chain_rule() {
        // On the cylinder of radius 2 about z the curve u = 3t, v = t² is (2 cos 3t, 2 sin 3t, t²).
        let frame = crate::Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
        let cylinder = crate::Surface::Cylinder(crate::Cylinder::new(frame, 2.0));
        let t: f64 = 0.4;
        let (sine, cosine) = pm_numerics::sin_cos(3.0 * t);
        let mut on = PCurveDerivatives::new(3);
        on.set(0, Vec2::new(3.0 * t, t * t));
        on.set(1, Vec2::new(3.0, 2.0 * t));
        on.set(2, Vec2::new(0.0, 2.0));
        on.set(3, Vec2::ZERO);
        let along = crate::SurfaceEval::derivatives(&cylinder, 3.0 * t, t * t, 3).along_curve(&on);
        let exact = [
            Vec3::new(2.0 * cosine, 2.0 * sine, t * t),
            Vec3::new(-6.0 * sine, 6.0 * cosine, 2.0 * t),
            Vec3::new(-18.0 * cosine, -18.0 * sine, 2.0),
            Vec3::new(54.0 * sine, -54.0 * cosine, 0.0),
        ];
        for (k, exact) in exact.into_iter().enumerate() {
            assert!(along.at(k).dist(exact) < 1e-12, "the derivative {k}: {:?}", along.at(k));
        }
        // Up to the order of the curve alone.
        let mut first = PCurveDerivatives::new(1);
        first.set(0, on.at(0));
        first.set(1, on.at(1));
        let along = crate::SurfaceEval::derivatives(&cylinder, 3.0 * t, t * t, 3).along_curve(&first);
        assert_eq!(along.order(), 1);
        assert!(along.at(1).dist(Vec3::new(-6.0 * sine, 6.0 * cosine, 2.0 * t)) < 1e-12);
    }

    #[test]
    fn derivatives_built_by_a_function_are_those_set_one_by_one() {
        let value = |i: usize, j: usize| Vec3::new(i as f64, j as f64, (i * 10 + j) as f64);
        for order in 0..=MAX_DERIVATIVE_ORDER {
            let mut set = SurfaceDerivatives::new(order);
            for i in 0..=order {
                for j in 0..=order - i {
                    set.set(i, j, value(i, j));
                }
            }
            assert_eq!(SurfaceDerivatives::from_fn(order, value), set, "order {order}");
        }
    }

    #[test]
    fn slots_follow_the_order_and_falling_i() {
        let order = [
            (0, 0),
            (1, 0),
            (0, 1),
            (2, 0),
            (1, 1),
            (0, 2),
            (3, 0),
            (2, 1),
            (1, 2),
            (0, 3),
        ];
        for (index, (i, j)) in order.into_iter().enumerate() {
            assert_eq!(slot(i, j), index);
        }
        assert_eq!(DERIVATIVE_SLOTS, order.len());
    }

    #[test]
    fn the_derivatives_of_the_normal_of_a_sphere_point_turn_it_by_the_curvature_and_follow_its_orientation() {
        // The sphere of radius 2 at the equator, as below, with S_uv = 0: n = (1, 0, 0) moves with the point, so
        // n_u = S_u / 2 and n_v = S_v / 2; with the normal turned inwards, n and both derivatives turn with it. At a
        // pole, where S_u vanishes, nothing.
        let mut d = SurfaceDerivatives::new(2);
        d.set(0, 0, Vec3::new(2.0, 0.0, 0.0));
        d.set(1, 0, Vec3::new(0.0, 2.0, 0.0));
        d.set(0, 1, Vec3::new(0.0, 0.0, 2.0));
        d.set(2, 0, Vec3::new(-2.0, 0.0, 0.0));
        d.set(0, 2, Vec3::new(-2.0, 0.0, 0.0));
        let out = d.oriented_normal(Vec3::X).expect("a regular point");
        assert_eq!(
            (out.n, out.nu, out.nv),
            (Vec3::X, Vec3::new(0.0, 1.0, 0.0), Vec3::new(0.0, 0.0, 1.0))
        );
        assert_eq!((out.sign, out.length), (1.0, 4.0));
        let inwards = d.oriented_normal(-Vec3::X).expect("a regular point");
        assert_eq!((inwards.n, inwards.nu, inwards.nv), (-out.n, -out.nu, -out.nv));
        assert_eq!(inwards.sign, -1.0);
        let mut pole = d;
        pole.set(1, 0, Vec3::ZERO);
        assert_eq!(pole.oriented_normal(Vec3::X), None);
        assert_eq!(pole.oriented_normal_by(1.0), None);
    }

    #[test]
    fn the_normal_oriented_by_a_sign_is_the_normal_oriented_like_the_surface_that_has_it() {
        // The same sphere point: the sign the surface's normal gives (1 outwards, −1 inwards) oriented by itself is
        // what the normal of the surface orients, whatever the place it was found at.
        let mut d = SurfaceDerivatives::new(2);
        d.set(0, 0, Vec3::new(2.0, 0.0, 0.0));
        d.set(1, 0, Vec3::new(0.0, 2.0, 0.0));
        d.set(0, 1, Vec3::new(0.0, 0.0, 2.0));
        d.set(2, 0, Vec3::new(-2.0, 0.0, 0.0));
        d.set(0, 2, Vec3::new(-2.0, 0.0, 0.0));
        for (normal, sign) in [(Vec3::X, 1.0), (-Vec3::X, -1.0)] {
            assert_eq!(d.oriented_normal_by(sign), d.oriented_normal(normal));
        }
    }

    #[test]
    fn fundamental_forms_of_a_sphere_point() {
        // The sphere of radius 2 at the equator, u along x: S_u = (0, 2, 0), S_v = (0, 0, 2), normal (1, 0, 0),
        // S_uu = S_vv = (−2, 0, 0), so both normal curvatures are −1/2.
        let mut d = SurfaceDerivatives::new(2);
        d.set(0, 0, Vec3::new(2.0, 0.0, 0.0));
        d.set(1, 0, Vec3::new(0.0, 2.0, 0.0));
        d.set(0, 1, Vec3::new(0.0, 0.0, 2.0));
        d.set(2, 0, Vec3::new(-2.0, 0.0, 0.0));
        d.set(0, 2, Vec3::new(-2.0, 0.0, 0.0));
        assert_eq!(d.normal(), Some(Vec3::X));
        let forms = d.fundamental_forms().expect("the normal exists");
        assert_eq!((forms.e, forms.f, forms.g), (4.0, 0.0, 4.0));
        assert_eq!(forms.normal_curvature(Vec2::new(1.0, 0.0)), -0.5);
        assert_eq!(forms.normal_curvature(Vec2::new(1.0, 1.0)), -0.5);
        assert_eq!(forms.second(Vec2::new(1.0, 0.0), Vec2::new(1.0, 0.0)), forms.l);
        assert_eq!(forms.second(Vec2::new(1.0, 0.0), Vec2::new(0.0, 1.0)), forms.m);
        assert_eq!(forms.mean_curvature(), -0.5);
        assert_eq!(forms.gaussian_curvature(), 0.25);
    }

    #[test]
    fn the_largest_magnitude_of_the_principal_curvatures_is_that_of_the_one_farther_from_zero() {
        // Both of one sign, either sign, and a saddle whose negative curvature is the larger in magnitude; the umbilic
        // case of equal curvatures, where the radius of the eigenvalues is zero, is the general case with k1 = k2.
        for (k1, k2, largest) in [
            (0.5, 0.25, 0.5),
            (-0.25, -0.5, 0.5),
            (1.0, -3.0, 3.0),
            (3.0, -1.0, 3.0),
            (-2.0, -2.0, 2.0),
            (0.0, 0.0, 0.0),
        ] {
            let principal = Principal {
                k1,
                k2,
                d1: Vec2::new(1.0, 0.0),
                d2: Vec2::new(0.0, 1.0),
                umbilic: k1 == k2,
            };
            assert_eq!(principal.largest_magnitude(), largest, "k1 = {k1}, k2 = {k2}");
            assert_eq!(
                principal.negated().largest_magnitude(),
                largest,
                "negated, k1 = {k1}, k2 = {k2}"
            );
        }
    }

    #[test]
    fn the_mean_curvature_is_the_mean_of_the_principal_curvatures_in_any_parametrization() {
        // A cylinder of radius 2 about z at (2, 0, 0) with skewed parameters: S_u = (0, 2, 0) around, S_v = (0, 1, 3)
        // along z and around. The principal curvatures are −1/2 (around) and 0 (along the axis): H = −1/4, also when
        // the normal is turned.
        let mut d = SurfaceDerivatives::new(2);
        d.set(1, 0, Vec3::new(0.0, 2.0, 0.0));
        d.set(0, 1, Vec3::new(0.0, 1.0, 3.0));
        // S_uu = −2·(1, 0, 0); the circle of the parameter line v = const through S_v/3·3: S_uv = −1·(1, 0, 0) and
        // S_vv = −(1/2)·(1, 0, 0) from the turn 1/2 per unit v of radius 2.
        d.set(2, 0, Vec3::new(-2.0, 0.0, 0.0));
        d.set(1, 1, Vec3::new(-1.0, 0.0, 0.0));
        d.set(0, 2, Vec3::new(-0.5, 0.0, 0.0));
        let forms = d.fundamental_forms().expect("the normal exists");
        assert!((forms.mean_curvature() + 0.25).abs() < 1e-15);
        assert!(forms.gaussian_curvature().abs() < 1e-15, "a cylinder is developable");
        let turned = FundamentalForms {
            l: -forms.l,
            m: -forms.m,
            n: -forms.n,
            ..forms
        };
        assert!((turned.mean_curvature() - 0.25).abs() < 1e-15);
        // A plane has none.
        let mut plane = SurfaceDerivatives::new(2);
        plane.set(1, 0, Vec3::X);
        plane.set(0, 1, Vec3::new(1.0, 1.0, 0.0));
        assert_eq!(plane.fundamental_forms().expect("regular").mean_curvature(), 0.0);
        // The saddle z = x·y at the origin: principal curvatures ±1.
        let mut saddle = SurfaceDerivatives::new(2);
        saddle.set(1, 0, Vec3::X);
        saddle.set(0, 1, Vec3::Y);
        saddle.set(1, 1, Vec3::Z);
        let saddle = saddle.fundamental_forms().expect("regular");
        assert_eq!(saddle.mean_curvature(), 0.0);
        assert_eq!(saddle.gaussian_curvature(), -1.0);
    }

    #[test]
    fn the_normal_of_a_saddle_turns_across_the_motion_on_either_axis() {
        // At the origin of z = x y the upward normal has partials -Y and -X.
        let mut saddle = SurfaceDerivatives::new(2);
        saddle.set(1, 0, Vec3::X);
        saddle.set(0, 1, Vec3::Y);
        saddle.set(1, 1, Vec3::Z);
        let up = saddle.oriented_normal(Vec3::Z).expect("regular saddle");
        let down = saddle.oriented_normal(-Vec3::Z).expect("regular saddle");
        let motion = Vec2::new(2., -1.);
        assert_eq!(up.rate(motion), Vec3::new(1., -2., 0.));
        assert_eq!(down.rate(motion), -up.rate(motion));
        assert_eq!(up.rate(Vec2::ZERO), Vec3::ZERO);
    }

    #[test]
    fn a_rate_the_derivatives_do_not_resolve_is_refused() {
        let mut well = SurfaceDerivatives::new(1);
        well.set(1, 0, Vec3::X);
        well.set(0, 1, Vec3::Y);
        let w = Vec3::new(0.6, 0.8, 0.0);
        assert_eq!(well.resolved_parameters_of(w), well.parameters_of(w));
        // S_v leans off S_u by 2·10⁻⁸: the rate is near 10⁷, and its image rounds by more than the angular resolution.
        let su = Vec3::new(-0.19, -0.17, 0.97).normalized().expect("not zero");
        let across = su.cross(Vec3::X).normalized().expect("not parallel");
        let mut fold = SurfaceDerivatives::new(1);
        fold.set(1, 0, su);
        fold.set(0, 1, su * -18.0 + across * 3.6e-7);
        let normal = fold.at(1, 0).cross(fold.at(0, 1));
        let tangent = fold.at(1, 0).cross(normal).normalized().expect("not parallel");
        assert!(fold.parameters_of(tangent).is_some());
        assert_eq!(fold.resolved_parameters_of(tangent), None);
        assert_eq!(fold.tangent_step_to(fold.at(0, 0) + tangent), None);
    }

    #[test]
    fn a_tangent_step_preserves_length_and_ignores_the_normal_displacement() {
        let mut d = SurfaceDerivatives::new(1);
        d.set(0, 0, Vec3::X);
        d.set(1, 0, Vec3::X * 2.0);
        d.set(0, 1, Vec3::X + Vec3::Y);
        let move_by = Vec2::new(2.0, -1.0);
        let target = d.at(0, 0) + d.image(move_by) + Vec3::Z;
        let step = d.tangent_step_to(target).expect("a regular basis");
        assert!((step - move_by).length() < super::RATE_RESOLUTION);
        assert!(d.tangent_step_to(d.at(0, 0) + Vec3::Z).is_none());
        d.set(0, 1, Vec3::X);
        assert!(d.tangent_step_to(target).is_none());
    }

    #[test]
    fn the_parameters_of_a_tangent_vector_reproduce_it() {
        let mut d = SurfaceDerivatives::new(1);
        d.set(1, 0, Vec3::new(2.0, 0.0, 0.0));
        d.set(0, 1, Vec3::new(1.0, 3.0, 0.0));
        let w = Vec3::new(4.0, 6.0, 0.0);
        let uv = d.parameters_of(w).expect("a regular tangent plane");
        assert!((d.at(1, 0) * uv.x + d.at(0, 1) * uv.y - w).length() < 1e-14);
        // A vector off the tangent plane: its projection.
        let off = d.parameters_of(w + Vec3::Z * 5.0).expect("a regular tangent plane");
        assert!((off - uv).length() < 1e-14);
        let mut flat = SurfaceDerivatives::new(1);
        flat.set(1, 0, Vec3::X);
        flat.set(0, 1, Vec3::X * 2.0);
        assert_eq!(flat.parameters_of(w), None);
    }

    #[test]
    fn a_vanishing_tangent_plane_has_no_normal() {
        let mut d = SurfaceDerivatives::new(2);
        d.set(0, 1, Vec3::Z);
        assert_eq!(d.normal(), None);
        assert_eq!(d.fundamental_forms(), None);
    }

    #[test]
    fn curvature_of_a_circle_points_to_the_centre() {
        let mut d = CurveDerivatives::new(2);
        d.set(0, Vec3::new(3.0, 0.0, 0.0));
        d.set(1, Vec3::new(0.0, 3.0, 0.0));
        d.set(2, Vec3::new(-3.0, 0.0, 0.0));
        let k = d.curvature().expect("C′ does not vanish");
        assert!((k - Vec3::new(-1.0 / 3.0, 0.0, 0.0)).length() < 1e-15);
        assert_eq!(CurveDerivatives::new(2).curvature(), None);
    }

    #[test]
    fn the_derivatives_by_the_length_do_not_depend_on_the_speed() {
        // (t, t², t³) at t = 1, and the same curve run by t = 1 + w + w² + w³ at w = 0
        let (d1, d2, d3) = (
            Vec3::new(1.0, 2.0, 3.0),
            Vec3::new(0.0, 2.0, 6.0),
            Vec3::new(0.0, 0.0, 6.0),
        );
        let (t1, t2, t3) = (1.0, 2.0, 6.0);
        let derivatives = |values: [Vec3; 3]| {
            let mut d = CurveDerivatives::new(3);
            values
                .into_iter()
                .enumerate()
                .for_each(|(k, value)| d.set(k + 1, value));
            d.by_length().expect("C′ does not vanish")
        };
        let one = derivatives([d1, d2, d3]);
        let other = derivatives([
            d1 * t1,
            d2 * (t1 * t1) + d1 * t2,
            d3 * (t1 * t1 * t1) + d2 * (3.0 * t1 * t2) + d1 * t3,
        ]);
        for order in 1..=3 {
            assert!((one.at(order) - other.at(order)).length() < 1e-14, "order {order}");
        }
        // the unit tangent, and the curvature vector square to it
        assert!((one.at(1).length() - 1.0).abs() < 1e-15 && one.at(1).dot(one.at(2)).abs() < 1e-15);
        assert!(CurveDerivatives::new(3).by_length().is_none());
    }

    #[test]
    fn a_curve_in_the_plane_bending_left_has_a_positive_curvature() {
        // A circle of radius 3 run counterclockwise at (3, 0), as the same circle in space about z.
        let mut d = PCurveDerivatives::new(2);
        d.set(1, Vec2::new(0.0, 3.0));
        d.set(2, Vec2::new(-3.0, 0.0));
        let mut space = CurveDerivatives::new(2);
        space.set(1, Vec3::new(0.0, 3.0, 0.0));
        space.set(2, Vec3::new(-3.0, 0.0, 0.0));
        assert_eq!(d.curvature(), space.curvature_about(Vec3::Z));
        assert!((d.curvature().expect("C′ does not vanish") - 1.0 / 3.0).abs() < 1e-15);
        // Run the other way, it bends right.
        d.set(1, Vec2::new(0.0, -3.0));
        assert!((d.curvature().expect("C′ does not vanish") + 1.0 / 3.0).abs() < 1e-15);
        assert_eq!(PCurveDerivatives::new(2).curvature(), None);
    }

    #[test]
    fn the_signed_curvature_is_the_length_of_the_curvature_vector_with_its_sense() {
        let mut d = CurveDerivatives::new(2);
        d.set(1, Vec3::new(0.0, 3.0, 0.0));
        d.set(2, Vec3::new(-3.0, 0.0, 0.0));
        let length = d.curvature().expect("C′ does not vanish").length();
        let k = d.curvature_about(Vec3::Z).expect("C′ does not vanish");
        assert!((k - length).abs() < 1e-15 && k > 0.0);
        assert_eq!(d.curvature_about(-Vec3::Z), Some(-k));
        assert_eq!(CurveDerivatives::new(2).curvature_about(Vec3::Z), None);
    }

    #[test]
    fn the_parameter_lines_take_their_derivatives_from_one_index() {
        let mut d = SurfaceDerivatives::new(2);
        let value = |i: usize, j: usize| Vec3::new(i as f64, j as f64, 1.0);
        for (i, j) in [(0, 0), (1, 0), (0, 1), (2, 0), (1, 1), (0, 2)] {
            d.set(i, j, value(i, j));
        }
        let (u_line, v_line) = (d.along(ParameterAxis::U), d.along(ParameterAxis::V));
        assert_eq!((u_line.order(), v_line.order()), (2, 2));
        for k in 0..=2 {
            assert_eq!(u_line.at(k), value(k, 0));
            assert_eq!(v_line.at(k), value(0, k));
        }
    }

    #[test]
    fn the_squared_distance_is_stationary_at_the_foot() {
        // The circle of radius 3 about the origin at t = 0, against the point (5, 0, 0) on its normal: D′ = 0 and
        // D″ = |C′|² + (C − p) · C″ = 9 + (−2)·(−3) = 15. A point off the normal gives D′ = (C − p) · C′.
        let mut d = CurveDerivatives::new(2);
        d.set(0, Vec3::new(3.0, 0.0, 0.0));
        d.set(1, Vec3::new(0.0, 3.0, 0.0));
        d.set(2, Vec3::new(-3.0, 0.0, 0.0));
        assert_eq!(d.squared_distance_derivatives(Vec3::new(5.0, 0.0, 0.0)), (0.0, 15.0));
        for offset in [-1.0, 0.0, LINEAR_RESOLUTION / 2.0, 2.0 * LINEAR_RESOLUTION, 5.0] {
            let p = Vec3::X * offset;
            assert_eq!(d.is_minimum_of_distance(p), offset > LINEAR_RESOLUTION);
        }
        d.set(2, Vec3::ZERO);
        assert!(d.is_minimum_of_distance(Vec3::ZERO));
        assert_eq!(d.squared_distance_derivatives(Vec3::new(3.0, 1.0, 0.0)).0, -3.0);
    }

    #[test]
    fn the_foot_of_a_point_on_the_surface_moves_as_its_parameters() {
        use crate::{Frame, Surface, SurfaceEval, Torus};
        // The special case of a point on the surface: moving along S_u moves the foot along u at the rate 1.
        let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
        let torus = Surface::Torus(Torus::new(frame, 5.0, 1.5));
        let at = torus.derivatives(0.7, 1.1, 2);
        let along_u = at.foot_rate(at.at(0, 0), at.at(1, 0)).expect("a regular point");
        let along_v = at.foot_rate(at.at(0, 0), at.at(0, 1)).expect("a regular point");
        assert!((along_u - Vec2::new(1.0, 0.0)).length() < 1e-12, "{along_u:?}");
        assert!((along_v - Vec2::new(0.0, 1.0)).length() < 1e-12, "{along_v:?}");
        // Moving along the normal leaves the foot where it is.
        let normal = at.normal().expect("a regular point");
        assert!(at.foot_rate(at.at(0, 0), normal).expect("a regular point").length() < 1e-12);
    }

    #[test]
    fn the_rate_of_a_foot_is_the_difference_of_the_feet_of_two_near_points() {
        use crate::{Frame, Surface, SurfaceEval, Torus};
        use pm_numerics::{Box2, LINEAR_RESOLUTION};
        // The general case, a point off the surface moving in any direction, against the feet themselves.
        let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
        let torus = Surface::Torus(Torus::new(frame, 5.0, 1.5));
        let uv = Vec2::new(0.7, 1.1);
        let at = torus.derivatives(uv.x, uv.y, 2);
        let region = Box2::new(Vec2::new(0.0, 0.0), Vec2::new(2.0, 2.0));
        for offset in [0.4, -0.3] {
            let p = at.at(0, 0) + at.normal().expect("a regular point") * offset;
            let rate = Vec3::new(0.3, -0.5, 0.8);
            let step = 1e-5;
            let foot = |q: Vec3| torus.foot(q, uv, region, LINEAR_RESOLUTION).expect("a foot");
            let measured = (foot(p + rate * step) - foot(p - rate * step)) * (0.5 / step);
            let given = at.foot_rate(p, rate).expect("inside the centres of curvature");
            assert!((given - measured).length() < 1e-6, "{given:?} against {measured:?}");
        }
    }

    #[test]
    fn a_point_at_or_beyond_the_centre_of_curvature_has_no_rate_of_its_foot() {
        use crate::{Frame, Sphere, Surface, SurfaceEval};
        let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
        let sphere = Surface::Sphere(Sphere::new(frame, 3.0));
        let at = sphere.derivatives(0.4, 0.2, 2);
        // At the centre every point of the sphere is a foot; beyond it this point is the farthest, not the nearest.
        assert!(at.foot_rate(Vec3::ZERO, at.at(1, 0)).is_none());
        assert!(at.foot_rate(at.at(0, 0) * -0.5, at.at(1, 0)).is_none());
        assert!(at.foot_rate(at.at(0, 0) * 0.5, at.at(1, 0)).is_some());
    }

    #[test]
    fn the_squared_distance_on_a_surface_is_that_on_its_parameter_lines() {
        // The general case (a surface) against the special one (each parameter line, a curve): the diagonal of the
        // Hessian and the gradient are the derivatives along the lines.
        let mut d = SurfaceDerivatives::new(2);
        d.set(0, 0, Vec3::new(2.0, 0.0, 0.0));
        d.set(1, 0, Vec3::new(0.0, 2.0, 0.0));
        d.set(0, 1, Vec3::new(0.0, 0.5, 2.0));
        d.set(2, 0, Vec3::new(-2.0, 0.0, 0.0));
        d.set(1, 1, Vec3::new(0.0, 0.0, 1.0));
        d.set(0, 2, Vec3::new(-2.0, 1.0, 0.0));
        let p = Vec3::new(3.0, 1.0, -0.5);
        let (gradient, hessian) = d.squared_distance_derivatives(p);
        for axis in ParameterAxis::ALL {
            let (slope, curvature) = d.along(axis).squared_distance_derivatives(p);
            let i = axis.index();
            assert_eq!(gradient[i], slope);
            assert_eq!(hessian[i][i], curvature);
        }
        // S_u · S_v + (S − p) · S_uv = 1 + (−1, −1, 0.5) · (0, 0, 1).
        assert_eq!(hessian[0][1], 1.5);
        assert_eq!(hessian[1][0], hessian[0][1]);
    }

    #[test]
    #[should_panic(expected = "need the order 2")]
    fn the_derivatives_of_a_distance_on_a_surface_need_the_second_order() {
        SurfaceDerivatives::new(1).squared_distance_derivatives(Vec3::ZERO);
    }

    #[test]
    #[should_panic(expected = "need the order 2")]
    fn the_derivatives_of_a_distance_need_the_second_order() {
        CurveDerivatives::new(1).squared_distance_derivatives(Vec3::ZERO);
    }

    #[test]
    #[should_panic(expected = "lies above the order")]
    fn reading_above_the_order_is_a_bug() {
        PCurveDerivatives::new(1).at(2);
    }

    #[test]
    #[should_panic(expected = "up to the order")]
    fn an_order_above_the_maximum_is_a_bug() {
        SurfaceDerivatives::new(MAX_DERIVATIVE_ORDER + 1);
    }

    /// The principal curvatures of `surface` at (u, v) with their directions in space, for the normal S_u × S_v.
    fn principal_at(surface: &crate::Surface, u: f64, v: f64) -> (Principal, Vec3, Vec3) {
        use crate::SurfaceEval;
        let d = surface.derivatives(u, v, 2);
        let principal = d.fundamental_forms().expect("a regular point").principal();
        (principal, d.image(principal.d1), d.image(principal.d2))
    }

    fn close(a: f64, b: f64) -> bool {
        (a - b).abs() < 1e-12
    }

    #[test]
    fn a_sphere_is_umbilic_with_the_inverse_radius_bending_away_from_its_outward_normal() {
        let frame = crate::Frame::new(Vec3::new(1.0, 2.0, 3.0), Vec3::Z, Vec3::X).expect("not parallel");
        let sphere = crate::Surface::Sphere(crate::Sphere::new(frame, 4.0));
        let (principal, d1, d2) = principal_at(&sphere, 0.7, 0.4);
        assert!(principal.umbilic);
        assert!(close(principal.k1, -0.25) && close(principal.k2, -0.25));
        // Every direction is principal; the two given are unit vectors and perpendicular in space.
        assert!(close(d1.length(), 1.0) && close(d2.length(), 1.0) && d1.dot(d2).abs() < 1e-12);
        assert!(close(principal.gaussian(), 1.0 / 16.0) && close(principal.mean(), -0.25));
    }

    #[test]
    fn a_cylinder_bends_around_its_axis_and_not_along_it() {
        let frame = crate::Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
        let cylinder = crate::Surface::Cylinder(crate::Cylinder::new(frame, 2.0));
        let (principal, d1, d2) = principal_at(&cylinder, 1.1, 5.0);
        assert!(!principal.umbilic);
        assert!(close(principal.k1, 0.0) && close(principal.k2, -0.5));
        assert!(
            d1.is_parallel_within(Vec3::Z, 1.0, 1e-12),
            "k1 along the axis, got {d1:?}"
        );
        assert!(d2.is_perpendicular_within(Vec3::Z, 1.0, 1e-12));
        // The opposite normal swaps them: the cylinder seen from inside bends towards it around the axis.
        let inside = principal.negated();
        assert!(close(inside.k1, 0.5) && close(inside.k2, 0.0) && inside.d1 == principal.d2);
    }

    #[test]
    fn a_torus_bends_by_its_tube_and_by_its_circle_about_the_axis() {
        // R = 5, r = 2 at v = 0.3 on the tube: around the tube −1/r, around the axis −cos v / (R + r cos v).
        let frame = crate::Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
        let torus = crate::Surface::Torus(crate::Torus::new(frame, 5.0, 2.0));
        let v = 0.3_f64;
        let (principal, _, d2) = principal_at(&torus, 0.2, v);
        let about_axis = -pm_numerics::cos(v) / (5.0 + 2.0 * pm_numerics::cos(v));
        assert!(close(principal.k1, about_axis), "{principal:?}");
        assert!(close(principal.k2, -0.5), "{principal:?}");
        // The tube bends in the plane through the axis, so its direction has no part about the axis.
        let about = crate::SurfaceEval::derivatives(&torus, 0.2, v, 1)
            .at(1, 0)
            .normalized()
            .expect("regular");
        assert!(d2.is_perpendicular_within(about, 1.0, 1e-12));
        // On the inside of the ring (v = π) the circle about the axis bends the other way: a saddle.
        let (inner, _, _) = principal_at(&torus, 0.2, std::f64::consts::PI);
        assert!(close(inner.k1, 1.0 / 3.0) && close(inner.k2, -0.5) && inner.gaussian() < 0.0);
    }

    #[test]
    fn the_principal_curvatures_agree_with_the_mean_and_gaussian_curvature_of_a_skew_parametrization() {
        // The general form against the closed forms of H and K on a skewed cylinder and a saddle.
        let mut d = SurfaceDerivatives::new(2);
        d.set(1, 0, Vec3::new(0.0, 2.0, 0.0));
        d.set(0, 1, Vec3::new(0.0, 1.0, 3.0));
        d.set(2, 0, Vec3::new(-2.0, 0.0, 0.0));
        d.set(1, 1, Vec3::new(-1.0, 0.0, 0.0));
        d.set(0, 2, Vec3::new(-0.5, 0.0, 0.0));
        let mut saddle = SurfaceDerivatives::new(2);
        saddle.set(1, 0, Vec3::X);
        saddle.set(0, 1, Vec3::new(0.5, 1.0, 0.0));
        saddle.set(1, 1, Vec3::Z);
        for derivatives in [d, saddle] {
            let forms = derivatives.fundamental_forms().expect("regular");
            let principal = forms.principal();
            assert!(close(principal.mean(), forms.mean_curvature()), "{principal:?}");
            assert!(close(principal.gaussian(), forms.gaussian_curvature()), "{principal:?}");
            // Each direction has its curvature as normal curvature, and they are perpendicular in space.
            assert!(close(forms.normal_curvature(principal.d1), principal.k1));
            assert!(close(forms.normal_curvature(principal.d2), principal.k2));
            assert!(
                derivatives
                    .image(principal.d1)
                    .dot(derivatives.image(principal.d2))
                    .abs()
                    < 1e-12
            );
            assert!(close(derivatives.image(principal.d1).length(), 1.0));
        }
    }

    #[test]
    fn a_plane_is_umbilic_without_curvature() {
        let forms = FundamentalForms {
            e: 1.0,
            f: 0.5,
            g: 2.0,
            l: 0.0,
            m: 0.0,
            n: 0.0,
        };
        let principal = forms.principal();
        assert!(principal.umbilic);
        assert_eq!((principal.k1, principal.k2), (0.0, 0.0));
    }

    #[test]
    fn an_offset_lies_short_of_at_or_beyond_the_centre_of_curvature_on_its_side() {
        // A saddle: the radius 2 towards the normal, the radius 4 against it.
        let saddle = FundamentalForms {
            e: 1.0,
            f: 0.0,
            g: 1.0,
            l: 0.5,
            m: 0.0,
            n: -0.25,
        }
        .principal();
        for (distance, side) in [
            (0.0, Comparison::Greater),
            (1.9, Comparison::Greater),
            (2.0, Comparison::Within),
            (2.0 + 2.0 * LINEAR_RESOLUTION, Comparison::Less),
            (-3.9, Comparison::Greater),
            (-4.0, Comparison::Within),
            (-5.0, Comparison::Less),
        ] {
            assert_eq!(saddle.side_of_centre(distance), side, "{distance}");
            // The least stretch has the sign of that side, 1 − d/2 towards the normal and 1 + d/4 against it.
            let stretch = saddle.stretch(distance);
            let expected = if distance > 0.0 {
                1.0 - distance / 2.0
            } else {
                1.0 + distance / 4.0
            };
            assert!((stretch - expected).abs() <= 1e-12, "{distance}: {stretch}");
            assert!(side == Comparison::Within || (stretch > 0.0) == (side == Comparison::Greater));
            assert_eq!(saddle.negated().stretch(-distance), stretch, "{distance}");
            // The opposite normal sees the same centres at the opposite distances.
            assert_eq!(saddle.negated().side_of_centre(-distance), side, "{distance}");
            // Only an offset short of every centre can be a surface.
            assert!(!saddle.clears(distance) || side == Comparison::Greater, "{distance}");
        }
        // The nearer of two centres on one side counts.
        let dome = FundamentalForms {
            e: 1.0,
            f: 0.0,
            g: 1.0,
            l: 0.5,
            m: 0.0,
            n: 0.25,
        }
        .principal();
        assert_eq!(
            [1.0, 3.0, 5.0].map(|d| dome.side_of_centre(d)),
            [Comparison::Greater, Comparison::Less, Comparison::Less]
        );
    }

    #[test]
    #[should_panic(expected = "regular point")]
    fn principal_curvatures_of_a_singular_point_are_a_bug() {
        let forms = FundamentalForms {
            e: 1.0,
            f: 1.0,
            g: 1.0,
            l: 0.0,
            m: 0.0,
            n: 0.0,
        };
        forms.principal();
    }

    #[test]
    fn the_rate_of_the_normal_curvature_is_that_of_finite_differences_along_the_geodesic() {
        // A torus at a general point, leaving in a direction between its principal ones, and the surface seen from
        // inside: the analytic rate against the central difference of κ_n along the path that follows the geodesic
        // to the second order, uv(s) = uv₀ + δ s + δ′ s² / 2 (the cubic term of the path changes κ_n by an even
        // amount in s, which the central difference cancels).
        use crate::SurfaceEval;
        let frame = crate::Frame::new(Vec3::new(0.5, -1.0, 2.0), Vec3::Z, Vec3::X).expect("not parallel");
        let torus = crate::Surface::Torus(crate::Torus::new(frame, 5.0, 2.0));
        let (u, v) = (0.4, 0.7);
        let d = torus.derivatives(u, v, 3);
        for flip in [1.0, -1.0] {
            let normal = d.normal().expect("regular") * flip;
            let (su, sv) = (
                d.at(1, 0).normalized().expect("regular"),
                d.at(0, 1).normalized().expect("regular"),
            );
            let direction = (su * 0.8 + sv * 0.6).normalized().expect("not parallel");
            let (curvature, rate) = d.normal_curvature_rate(normal, direction).expect("regular");
            let delta = d.parameters_of(direction).expect("regular");
            let second = d.at(2, 0) * (delta.x * delta.x)
                + d.at(1, 1) * (2.0 * delta.x * delta.y)
                + d.at(0, 2) * (delta.y * delta.y);
            let n = normal.normalized().expect("unit");
            let turn = d.parameters_of(-(second - n * n.dot(second))).expect("regular");
            let kappa = |s: f64| {
                let at = Vec2::new(u, v) + delta * s + turn * (s * s / 2.0);
                let forms = torus.derivatives(at.x, at.y, 2).fundamental_forms().expect("regular");
                forms.normal_curvature(delta + turn * s) * flip
            };
            assert!((kappa(0.0) - curvature).abs() < 1e-12);
            let h = 1e-4;
            let difference = (kappa(h) - kappa(-h)) / (2.0 * h);
            assert!((difference - rate).abs() < 1e-7, "{difference} against {rate}");
            assert!(rate.abs() > 1e-3, "a rate worth testing, {rate}");
        }
    }

    #[test]
    fn the_rate_of_the_normal_curvature_along_a_moving_point_with_a_turning_direction_is_that_of_differences() {
        // A torus at a general point, the point moving along uv(w) = uv₀ + m w + c w² / 2 and the direction the unit
        // image of the parameters (cos φ(w), sin φ(w)) there, φ(w) = φ₀ + ω w: the analytic rate, given the rate of the
        // direction by central differences, against the central difference of κ_n(w). The normal both ways.
        use crate::SurfaceEval;
        let frame = crate::Frame::new(Vec3::new(0.5, -1.0, 2.0), Vec3::Z, Vec3::X).expect("not parallel");
        let torus = crate::Surface::Torus(crate::Torus::new(frame, 5.0, 2.0));
        let (start, motion, bend) = (Vec2::new(0.4, 0.7), Vec2::new(0.3, -0.8), Vec2::new(-0.5, 0.2));
        let (phi, omega) = (0.9, 1.7);
        let at = |w: f64| start + motion * w + bend * (w * w / 2.0);
        let parameters = |w: f64| {
            let (sin, cos) = pm_numerics::sin_cos(phi + omega * w);
            Vec2::new(cos, sin)
        };
        let direction = |w: f64| {
            let p = at(w);
            torus
                .derivatives(p.x, p.y, 1)
                .image(parameters(w))
                .normalized()
                .expect("regular")
        };
        let h = 1e-4;
        let turning = (direction(h) - direction(-h)) * (0.5 / h);
        let d = torus.derivatives(start.x, start.y, 3);
        for flip in [1.0, -1.0] {
            let normal = d.normal().expect("regular") * flip;
            let (curvature, rate) = d
                .normal_curvature_motion(normal, direction(0.0), motion, turning)
                .expect("regular");
            let kappa = |w: f64| {
                let p = at(w);
                let forms = torus.derivatives(p.x, p.y, 2).fundamental_forms().expect("regular");
                forms.normal_curvature(parameters(w)) * flip
            };
            assert!((kappa(0.0) - curvature).abs() < 1e-12);
            let difference = (kappa(h) - kappa(-h)) / (2.0 * h);
            assert!((difference - rate).abs() < 1e-7, "{difference} against {rate}");
            assert!(rate.abs() > 1e-2, "a rate worth testing, {rate}");
        }
        // Moving along the direction with a direction that turns only out of the tangent plane is the geodesic, to the
        // rounding of the projection of that turn into the tangent plane.
        let normal = d.normal().expect("regular");
        let delta = d.parameters_of(direction(0.0)).expect("regular");
        let (k, rate) = d
            .normal_curvature_motion(normal, direction(0.0), delta, normal * 3.0)
            .expect("regular");
        let (geodesic_k, geodesic_rate) = d.normal_curvature_rate(normal, direction(0.0)).expect("regular");
        assert!((k - geodesic_k).abs() < 1e-15 && (rate - geodesic_rate).abs() < 1e-14);
    }

    #[test]
    fn the_change_of_the_normal_curvature_bounds_that_of_a_turned_direction() {
        // On a torus, at a point off its equators, in several directions: the normal curvature of the direction turned
        // by the angle in the tangent plane, measured directly, differs from that of the direction by at most the
        // bound, and by nearly as much where the direction is not principal (first order).
        let frame = crate::Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
        let torus = crate::Surface::Torus(crate::Torus::new(frame, 5.0, 2.0));
        let d = crate::SurfaceEval::derivatives(&torus, 0.4, 1.1, 2);
        let (normal, forms) = (d.normal().expect("regular"), d.fundamental_forms().expect("regular"));
        let curvature = |w: Vec3| forms.normal_curvature(d.resolved_parameters_of(w).expect("regular"));
        let su = d.at(1, 0).normalized().expect("regular");
        let sv = normal.cross(su);
        let turn = 1e-4;
        for angle in [0.0, 0.3, 0.9, 1.4] {
            let w = su * pm_numerics::cos(angle) + sv * pm_numerics::sin(angle);
            let turned = su * pm_numerics::cos(angle + turn) + sv * pm_numerics::sin(angle + turn);
            let change = (curvature(turned) - curvature(w)).abs();
            let bound = d.normal_curvature_change(w, turn).expect("regular");
            assert!(change <= bound * (1.0 + 1e-6), "{angle}: {change} above {bound}");
        }
        // Along a principal direction only the second order remains.
        let principal = forms.principal();
        let along = d.image(principal.d1).normalized().expect("regular");
        let bound = d.normal_curvature_change(along, turn).expect("regular");
        assert!(
            (bound - (principal.k1 - principal.k2) * turn * turn).abs() < 1e-12,
            "{bound}"
        );
    }

    #[test]
    fn the_normal_curvature_along_a_tube_of_a_torus_does_not_change() {
        // Around the tube the normal section is the circle of the tube at every point.
        use crate::SurfaceEval;
        let frame = crate::Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
        let torus = crate::Surface::Torus(crate::Torus::new(frame, 5.0, 2.0));
        let d = torus.derivatives(1.0, 0.3, 3);
        let along_tube = d.at(0, 1).normalized().expect("regular");
        let (curvature, rate) = d
            .normal_curvature_rate(d.normal().expect("regular"), along_tube)
            .expect("regular");
        assert!(
            (curvature + 0.5).abs() < 1e-12 && rate.abs() < 1e-12,
            "{curvature} {rate}"
        );
    }

    #[test]
    fn a_curve_lying_on_a_surface_bends_with_it_and_one_touching_it_bends_by_the_difference() {
        // A circle of latitude of a sphere lies on it: its curvature along the normal is the normal curvature of the
        // sphere along it, the gap zero (the special case of a curve on the surface). The tangent line there touches
        // the sphere: it does not bend, so the gap is minus the normal curvature of the sphere, 1/r in size.
        use crate::{Circle, CurveEval, Frame, Line, Sphere, SurfaceEval};
        let (r, latitude) = (2.0, 0.4);
        let sphere = Sphere::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel"), r);
        let (s, c) = pm_numerics::sin_cos(latitude);
        let circle = Circle::new(
            Frame::new(Vec3::new(0.0, 0.0, r * s), Vec3::Z, Vec3::X).expect("not parallel"),
            r * c,
        );
        let d = sphere.derivatives(0.0, latitude, 2);
        assert!(circle.eval(0.0).dist(d.at(0, 0)) < 1e-12);
        let on = d.normal_curvature_gap(&circle.derivatives(0.0, 2)).expect("regular");
        assert!(on.abs() < 1e-12, "{on}");
        let tangent = Line::new(d.at(0, 0), Vec3::Y);
        let off = d.normal_curvature_gap(&tangent.derivatives(0.0, 2)).expect("regular");
        assert!((off.abs() - 1.0 / r).abs() < 1e-12, "{off}");
    }

    #[test]
    fn a_curve_without_a_tangent_has_no_gap() {
        // A curve whose derivatives all vanish has no tangent to bend along.
        use crate::{Frame, Sphere, SurfaceEval};
        let sphere = Sphere::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel"), 2.0);
        let d = sphere.derivatives(0.0, 0.0, 2);
        assert!(d.normal_curvature_gap(&CurveDerivatives::new(2)).is_none());
    }

    /// A torus of the radii 5 and 2 about z: curved differently in its two directions, and with a third-order term.
    fn torus() -> crate::Surface {
        let frame = crate::Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
        crate::Surface::Torus(crate::Torus::new(frame, 5.0, 2.0))
    }

    #[test]
    fn a_normal_term_is_the_derivative_of_a_curve_on_the_surface_along_the_normal() {
        // The general case: the curve on the surface with the rate and acceleration the term takes, differentiated by
        // differences of its points, against the chain rule of the term.
        let surface = torus();
        let (u, v) = (0.4, 1.1);
        let d = crate::SurfaceEval::derivatives(&surface, u, v, MAX_DERIVATIVE_ORDER);
        let normal = d.normal().expect("regular");
        let (rate, acceleration) = (Vec2::new(0.7, -0.3), Vec2::new(-0.2, 0.9));
        let at = |t: f64| {
            let p = Vec2::new(u, v) + rate * t + acceleration * (t * t / 2.0);
            crate::SurfaceEval::eval(&surface, p.x, p.y)
        };
        let h = 1e-2;
        let second = (at(h) - at(0.0) * 2.0 + at(-h)) * (1.0 / (h * h));
        let third = (at(2.0 * h) - at(h) * 2.0 + at(-h) * 2.0 - at(-2.0 * h)) * (1.0 / (2.0 * h * h * h));
        let first = d.image(rate);
        let in_space = d.image(acceleration)
            + d.at(2, 0) * (rate.x * rate.x)
            + d.at(1, 1) * (2.0 * rate.x * rate.y)
            + d.at(0, 2) * (rate.y * rate.y);
        let of_two = d.normal_term(normal, &[first]).expect("regular");
        let of_three = d.normal_term(normal, &[first, in_space]).expect("regular");
        assert!(
            (of_two - second.dot(normal)).abs() < 1e-3,
            "{of_two} against {}",
            second.dot(normal)
        );
        assert!(
            (of_three - third.dot(normal)).abs() < 1e-3,
            "{of_three} against {}",
            third.dot(normal)
        );
        // Of one derivative it is the second fundamental form.
        let forms = d.fundamental_forms().expect("regular");
        assert!((of_two - forms.second(rate, rate)).abs() < 1e-12);
    }

    #[test]
    fn a_matched_first_derivative_lies_in_the_tangent_plane_on_the_side_of_the_face_at_its_length() {
        let (tangent, normal) = (Vec3::new(1.0, 0.0, 0.0), Vec3::new(0.0, 0.6, 0.8));
        let own = Vec3::new(0.3, 1.0, -0.5);
        let matched = SurfaceDerivatives::matched_cross_derivative(1, &[own], tangent, normal, &[]).expect("order 1");
        assert!(matched.dot(normal).abs() < 1e-15);
        assert!((matched.length() - own.length()).abs() < 1e-15);
        assert!((matched.dot(tangent) - own.dot(tangent)).abs() < 1e-15);
        assert!(matched.dot(normal.cross(tangent)) > 0.0);
        // A derivative that leaves the Edge on the other side of the Face is turned round onto the side of the Face.
        let back = SurfaceDerivatives::matched_cross_derivative(1, &[-own], tangent, normal, &[]).expect("order 1");
        assert!(back.dot(normal.cross(tangent)) > 0.0);
        // The special case: a derivative that meets the condition already is kept.
        let kept = SurfaceDerivatives::matched_cross_derivative(1, &[matched], tangent, normal, &[]).expect("order 1");
        assert!(kept.dist(matched) < 1e-15);
    }

    #[test]
    fn a_matched_derivative_of_order_two_or_three_changes_only_its_normal_part() {
        let d = crate::SurfaceEval::derivatives(&torus(), 0.4, 1.1, MAX_DERIVATIVE_ORDER);
        let normal = d.normal().expect("regular");
        let tangent = d.at(1, 0).normalized().expect("regular");
        let first = d.image(Vec2::new(0.2, 0.9));
        let (second, third) = (Vec3::new(0.4, -1.0, 2.0), Vec3::new(-3.0, 0.5, 1.0));
        let own = [first, second, third];
        for order in 2..=3 {
            let matched = SurfaceDerivatives::matched_cross_derivative(order, &own[..order], tangent, normal, &[d])
                .expect("regular");
            let term = d.normal_term(normal, &own[..order - 1]).expect("regular");
            assert!((matched.dot(normal) - term).abs() < 1e-12);
            let kept = own[order - 1].perpendicular_to(normal);
            assert!(matched.perpendicular_to(normal).dist(kept) < 1e-12);
        }
    }

    #[test]
    fn the_match_to_two_surfaces_takes_the_mean_of_their_terms_and_a_flat_side_none() {
        use crate::{Frame, Plane, SurfaceEval};
        let d = SurfaceEval::derivatives(&torus(), 0.4, 1.1, MAX_DERIVATIVE_ORDER);
        let normal = d.normal().expect("regular");
        let tangent = d.at(1, 0).normalized().expect("regular");
        let plane = Plane::new(Frame::new(Vec3::ZERO, normal, tangent).expect("not parallel"));
        let flat = SurfaceEval::derivatives(&plane, 0.0, 0.0, MAX_DERIVATIVE_ORDER);
        let own = [
            d.image(Vec2::new(0.2, 0.9)),
            Vec3::new(0.4, -1.0, 2.0),
            Vec3::new(-3.0, 0.5, 1.0),
        ];
        for order in 2..=3 {
            let match_to = |sides: &[SurfaceDerivatives]| {
                SurfaceDerivatives::matched_cross_derivative(order, &own[..order], tangent, normal, sides)
                    .expect("regular")
                    .dot(normal)
            };
            assert!(match_to(&[flat]).abs() < 1e-12);
            assert!((match_to(&[d, flat]) - match_to(&[d]) / 2.0).abs() < 1e-12);
        }
    }
}
