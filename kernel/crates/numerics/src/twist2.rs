//! Twists of the plane: the velocities of the one-parameter groups of rigid motions that keep its orientation. A twist
//! ξ = (ω, v) moves the plane with the angular velocity ω and, in the frame that moves with it, the velocity v; after
//! the time σ the group has moved it by exp(σξ): x ↦ Rot(σω)·x + σ·J(σω)·v, with J(α) = f₁(α)·I + f₂(α)·⊥,
//! f₁(α) = sin α / α, f₂(α) = (1 − cos α) / α and ⊥ the quarter turn. J is regular for every angle, so exp(σξ) is
//! smooth in ξ through a translation (ω = 0).
//!
//! Every motion R that keeps the orientation is exp of a twist, whose angle R fixes only up to whole turns: the motion
//! once around a band that turns by 254° about a point is exp of the twist turning by 254°, not by −106°, although both
//! give the same motion. The powers R^σ = exp(σξ) for every real σ are what a map that goes around by R takes along its
//! period, e.g. a map of least strain of a ring, R^s ∘ Ψ with Ψ periodic.

use crate::math::sin_cos;
use crate::motion2::Motion2;
use crate::vector::Vec2;

/// The largest |α| at which f₁, f₂ and their first two derivatives are taken from their Taylor series rather than
/// their closed forms: at 0.1 the closed forms lose about 1e-13 to cancellation (their numerators are of the order α³
/// against terms of the order α), and the series, cut after α⁷, leave a remainder below 1e-13 as well. Depends on
/// nothing else.
pub const TWIST_SERIES_BELOW: f64 = 0.1;

/// A twist of the plane: the angular velocity `angle` (rad per unit of time, counterclockwise) and the velocity
/// `velocity` in the frame that moves.
///
/// Invariant: both finite. Established by [`Twist2::new`] and [`Twist2::of`].
///
/// # Cost
/// 24 bytes, `Copy`, no heap.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Twist2 {
    angle: f64,
    velocity: Vec2,
}

/// The image of a point or a vector under exp(σξ), with its derivatives by the coordinates (ω, v_x, v_y) of the twist
/// ξ, in that order, and the second derivatives by pairs of them.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Twisted {
    /// The image.
    pub value: Vec2,
    /// Its derivatives by ω, v_x and v_y.
    pub first: [Vec2; 3],
    /// Its second derivatives by pairs of ω, v_x and v_y; symmetric.
    pub second: [[Vec2; 3]; 3],
}

/// f₁ = sin α / α and f₂ = (1 − cos α) / α at `alpha`, each with its first and second derivative: [f, f′, f″].
fn kernels(alpha: f64) -> ([f64; 3], [f64; 3]) {
    if alpha.abs() < TWIST_SERIES_BELOW {
        let a2 = alpha * alpha;
        let f1 = [
            1.0 - a2 / 6.0 * (1.0 - a2 / 20.0 * (1.0 - a2 / 42.0 * (1.0 - a2 / 72.0))),
            -alpha / 3.0 * (1.0 - a2 / 10.0 * (1.0 - a2 / 28.0 * (1.0 - a2 / 54.0))),
            -1.0 / 3.0 + a2 / 10.0 - a2 * a2 / 168.0 + a2 * a2 * a2 / 6480.0,
        ];
        let f2 = [
            alpha / 2.0 * (1.0 - a2 / 12.0 * (1.0 - a2 / 30.0 * (1.0 - a2 / 56.0))),
            0.5 - a2 / 8.0 + a2 * a2 / 144.0 - a2 * a2 * a2 / 5760.0,
            -alpha / 4.0 + alpha * a2 / 36.0 - alpha * a2 * a2 / 960.0 + alpha * a2 * a2 * a2 / 50400.0,
        ];
        return (f1, f2);
    }
    let (s, c) = sin_cos(alpha);
    let (a, a2, a3) = (alpha, alpha * alpha, alpha * alpha * alpha);
    let f1 = [s / a, (a * c - s) / a2, (2.0 * s - 2.0 * a * c - a2 * s) / a3];
    let f2 = [
        (1.0 - c) / a,
        (a * s - (1.0 - c)) / a2,
        (a2 * c - 2.0 * a * s + 2.0 * (1.0 - c)) / a3,
    ];
    (f1, f2)
}

/// J(α)·w for the kernel values `f1`, `f2` of one order: f₁·w + f₂·⊥w.
fn applied(f1: f64, f2: f64, w: Vec2) -> Vec2 {
    w * f1 + w.perpendicular() * f2
}

impl Twist2 {
    /// The twist of no motion.
    pub const ZERO: Twist2 = Twist2 {
        angle: 0.0,
        velocity: Vec2::ZERO,
    };

    /// The twist of the angular velocity `angle` (rad, counterclockwise) and the velocity `velocity` in the frame that
    /// moves.
    ///
    /// # Preconditions
    /// Both finite.
    pub fn new(angle: f64, velocity: Vec2) -> Twist2 {
        assert!(
            angle.is_finite() && velocity.x.is_finite() && velocity.y.is_finite(),
            "a twist is finite, got the angle {angle} and the velocity {velocity:?}"
        );
        Twist2 { angle, velocity }
    }

    /// The twist ξ with exp(ξ) = `motion` whose angle lies nearest `near` among the angle of `motion` and those whole
    /// turns from it: the logarithm of the motion on the branch of `near`, e.g. of the motion once around a band the
    /// twist that turns as far as the band does.
    ///
    /// # Preconditions
    /// The angle chosen is not a whole number of turns other than none: exp of a twist turning by a whole turn is a
    /// rotation by it, never a translation.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::{Motion2, Twist2, Vec2};
    ///
    /// // A turn by 254° about (1, 2) is the motion turning by −106°, but the twist on the branch of 4.4 rad turns by
    /// // 254°, and once along it the plane comes to the same place.
    /// let degrees = std::f64::consts::PI / 180.0;
    /// let r = Motion2::rotation_about(Vec2::new(1.0, 2.0), 254.0 * degrees);
    /// let twist = Twist2::of(r, 4.4);
    /// assert!((twist.angle() - 254.0 * degrees).abs() < 1e-12);
    /// assert!(twist.exp(1.0).apply(Vec2::new(3.0, 0.0)).coincides(r.apply(Vec2::new(3.0, 0.0)), 1e-12));
    /// ```
    pub fn of(motion: Motion2, near: f64) -> Twist2 {
        let tau = std::f64::consts::TAU;
        let base = motion.angle();
        let angle = base + tau * ((near - base) / tau).round();
        let (f1, f2) = kernels(angle);
        // J = [[f₁, −f₂], [f₂, f₁]]: its inverse is [[f₁, f₂], [−f₂, f₁]] over f₁² + f₂² = 2 (1 − cos α) / α².
        let det = f1[0] * f1[0] + f2[0] * f2[0];
        assert!(
            det > 0.0,
            "a twist turns by no whole number of turns other than none, got the angle {angle}"
        );
        let t = motion.shift();
        let velocity = Vec2::new(f1[0] * t.x + f2[0] * t.y, -f2[0] * t.x + f1[0] * t.y) * (1.0 / det);
        Twist2 { angle, velocity }
    }

    /// The angular velocity ω.
    pub fn angle(&self) -> f64 {
        self.angle
    }

    /// The velocity v in the frame that moves.
    pub fn velocity(&self) -> Vec2 {
        self.velocity
    }

    /// The point the group of the twist keeps, the centre about which it turns: ⊥v / ω, where its velocity ω ⊥x + v
    /// vanishes; none for a translation (ω = 0), which keeps no point.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::{Motion2, Twist2, Vec2};
    ///
    /// let xi = Twist2::of(Motion2::rotation_about(Vec2::new(3.0, -1.0), 0.8), 0.8);
    /// assert!(xi.center().expect("a turn").coincides(Vec2::new(3.0, -1.0), 1e-12));
    /// assert!(Twist2::new(0.0, Vec2::X).center().is_none());
    /// ```
    pub fn center(&self) -> Option<Vec2> {
        (self.angle != 0.0).then(|| self.velocity.perpendicular() * (1.0 / self.angle))
    }

    /// The twist moved by `angle` in ω and `velocity` in v: e.g. by a step of a solve.
    pub fn moved(&self, angle: f64, velocity: Vec2) -> Twist2 {
        Twist2::new(self.angle + angle, self.velocity + velocity)
    }

    /// The same twist seen in the plane mirrored in the x axis, m ∘ exp(σξ) ∘ m = exp(σ ξ′) with m(x, y) = (x, −y):
    /// the angle changes its sign, the velocity is mirrored.
    pub fn mirrored(&self) -> Twist2 {
        Twist2 {
            angle: -self.angle,
            velocity: Vec2::new(self.velocity.x, -self.velocity.y),
        }
    }

    /// exp(σξ) for σ = `sigma`: the motion after the time σ; exp(ξ) is the motion the twist is the logarithm of, and
    /// exp(σξ) ∘ exp(τξ) = exp((σ + τ)ξ).
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::{Twist2, Vec2};
    ///
    /// // Half the time twice is the whole time.
    /// let xi = Twist2::new(1.3, Vec2::new(2.0, -1.0));
    /// let p = Vec2::new(0.5, 4.0);
    /// let twice = xi.exp(0.5).then(&xi.exp(0.5));
    /// assert!(twice.apply(p).coincides(xi.exp(1.0).apply(p), 1e-13));
    /// ```
    pub fn exp(&self, sigma: f64) -> Motion2 {
        let alpha = sigma * self.angle;
        let (f1, f2) = kernels(alpha);
        let (s, c) = sin_cos(alpha);
        Motion2::from_rotation(Vec2::new(c, s), applied(f1[0], f2[0], self.velocity) * sigma)
    }

    /// exp(σξ) of the point `x`, σ = `sigma`, with its derivatives by ω, v_x and v_y and the second ones: by ω,
    /// σ Rot ⊥x + σ² J′ v; by v_i, σ J e_i; by ω twice, −σ² Rot x + σ³ J″ v; by ω and v_i, σ² J′ e_i; by v twice, 0.
    ///
    /// # Cost
    /// One sine and cosine, and a few dozen products.
    pub fn moved_point(&self, sigma: f64, x: Vec2) -> Twisted {
        let alpha = sigma * self.angle;
        let (f1, f2) = kernels(alpha);
        let (s, c) = sin_cos(alpha);
        let turned = Motion2::from_rotation(Vec2::new(c, s), Vec2::ZERO);
        let rx = turned.apply_vector(x);
        let v = self.velocity;
        let (s2, s3) = (sigma * sigma, sigma * sigma * sigma);
        let by_angle = rx.perpendicular() * sigma + applied(f1[1], f2[1], v) * s2;
        let by_velocity = [Vec2::X, Vec2::Y].map(|e| applied(f1[0], f2[0], e) * sigma);
        let angle_velocity = [Vec2::X, Vec2::Y].map(|e| applied(f1[1], f2[1], e) * s2);
        let twice = rx * -s2 + applied(f1[2], f2[2], v) * s3;
        Twisted {
            value: rx + applied(f1[0], f2[0], v) * sigma,
            first: [by_angle, by_velocity[0], by_velocity[1]],
            second: [
                [twice, angle_velocity[0], angle_velocity[1]],
                [angle_velocity[0], Vec2::ZERO, Vec2::ZERO],
                [angle_velocity[1], Vec2::ZERO, Vec2::ZERO],
            ],
        }
    }

    /// exp(σξ) of the vector `w`, σ = `sigma`: turned by σω, not shifted; with its derivatives as
    /// [`Twist2::moved_point`] gives them: by ω, σ Rot ⊥w; by ω twice, −σ² Rot w; the others 0.
    pub fn moved_vector(&self, sigma: f64, w: Vec2) -> Twisted {
        let (s, c) = sin_cos(sigma * self.angle);
        let rw = Motion2::from_rotation(Vec2::new(c, s), Vec2::ZERO).apply_vector(w);
        let zero = [Vec2::ZERO; 3];
        Twisted {
            value: rw,
            first: [rw.perpendicular() * sigma, Vec2::ZERO, Vec2::ZERO],
            second: [[rw * -(sigma * sigma), Vec2::ZERO, Vec2::ZERO], zero, zero],
        }
    }
}

#[cfg(test)]
mod tests {
    use std::f64::consts::TAU;

    use super::*;

    /// The twists the tests take: a turn of either sense, one near the series, a translation and a large turn.
    fn twists() -> Vec<Twist2> {
        vec![
            Twist2::new(1.3, Vec2::new(2.0, -1.0)),
            Twist2::new(-0.7, Vec2::new(-0.5, 3.0)),
            Twist2::new(0.08, Vec2::new(1.0, 1.0)),
            Twist2::new(0.0, Vec2::new(4.0, -2.0)),
            Twist2::new(4.4, Vec2::new(-3.0, 0.5)),
        ]
    }

    #[test]
    fn exp_of_the_logarithm_is_the_motion() {
        let p = Vec2::new(-1.5, 2.5);
        for xi in twists() {
            let m = xi.exp(1.0);
            let back = Twist2::of(m, xi.angle());
            assert!((back.angle() - xi.angle()).abs() < 1e-12, "{xi:?}");
            assert!(back.velocity().coincides(xi.velocity(), 1e-11), "{xi:?}: {back:?}");
            assert!(back.exp(1.0).apply(p).coincides(m.apply(p), 1e-12));
        }
    }

    #[test]
    fn the_logarithm_takes_the_branch_nearest_the_angle_asked_for() {
        let m = Motion2::rotation_about(Vec2::new(1.0, 2.0), 3.0);
        assert!((Twist2::of(m, 0.0).angle() - 3.0).abs() < 1e-12);
        assert!((Twist2::of(m, -3.0).angle() - (3.0 - TAU)).abs() < 1e-12);
        // Both branches give the motion once along them, and both turn about its fixed point.
        let p = Vec2::new(0.3, -0.2);
        for near in [0.0, -3.0, 9.0] {
            let xi = Twist2::of(m, near);
            assert!(xi.exp(1.0).apply(p).coincides(m.apply(p), 1e-11));
            assert!(
                xi.exp(0.37)
                    .apply(Vec2::new(1.0, 2.0))
                    .coincides(Vec2::new(1.0, 2.0), 1e-11)
            );
        }
    }

    #[test]
    fn a_translation_is_its_own_velocity_and_its_powers_are_fractions_of_it() {
        let m = Motion2::translation(Vec2::new(5.0, -1.0));
        let xi = Twist2::of(m, 0.0);
        assert_eq!(xi.angle(), 0.0);
        assert!(xi.velocity().coincides(Vec2::new(5.0, -1.0), 1e-15));
        assert!(xi.exp(0.3).apply(Vec2::ZERO).coincides(Vec2::new(1.5, -0.3), 1e-15));
    }

    #[test]
    fn the_times_add() {
        let p = Vec2::new(0.5, 4.0);
        for xi in twists() {
            for (s, t) in [(0.5, 0.5), (0.2, -0.9), (1.7, 0.4)] {
                let both = xi.exp(s).then(&xi.exp(t));
                assert!(both.apply(p).coincides(xi.exp(s + t).apply(p), 1e-12), "{xi:?} {s} {t}");
            }
        }
    }

    #[test]
    fn the_series_and_the_closed_forms_agree_where_they_meet() {
        let (below, above) = (kernels(TWIST_SERIES_BELOW * (1.0 - 1e-12)), kernels(TWIST_SERIES_BELOW));
        for k in 0..3 {
            assert!((below.0[k] - above.0[k]).abs() < 1e-12, "f₁ order {k}");
            assert!((below.1[k] - above.1[k]).abs() < 1e-12, "f₂ order {k}");
        }
    }

    #[test]
    fn the_derivatives_are_those_of_differences() {
        let h = 1e-6;
        let (p, w) = (Vec2::new(-1.5, 2.5), Vec2::new(0.6, 0.8));
        for xi in twists() {
            for sigma in [1.0, -1.0, 0.35, 2.0] {
                let coordinates = |x: Twist2| [x.angle, x.velocity.x, x.velocity.y];
                let with = |c: [f64; 3]| Twist2::new(c[0], Vec2::new(c[1], c[2]));
                let point = xi.moved_point(sigma, p);
                let vector = xi.moved_vector(sigma, w);
                assert!(point.value.coincides(xi.exp(sigma).apply(p), 1e-13));
                assert!(vector.value.coincides(xi.exp(sigma).apply_vector(w), 1e-14));
                for i in 0..3 {
                    let moved = |d: f64| {
                        let mut c = coordinates(xi);
                        c[i] += d;
                        with(c)
                    };
                    let (plus, minus) = (moved(h), moved(-h));
                    let first = (plus.moved_point(sigma, p).value - minus.moved_point(sigma, p).value) * (0.5 / h);
                    assert!(first.coincides(point.first[i], 1e-7), "{xi:?} σ {sigma} by {i}");
                    let first = (plus.moved_vector(sigma, w).value - minus.moved_vector(sigma, w).value) * (0.5 / h);
                    assert!(first.coincides(vector.first[i], 1e-7), "{xi:?} σ {sigma} by {i}");
                    for j in 0..3 {
                        let second =
                            (plus.moved_point(sigma, p).first[j] - minus.moved_point(sigma, p).first[j]) * (0.5 / h);
                        assert!(
                            second.coincides(point.second[i][j], 1e-6),
                            "{xi:?} σ {sigma} by {i} {j}"
                        );
                        let second =
                            (plus.moved_vector(sigma, w).first[j] - minus.moved_vector(sigma, w).first[j]) * (0.5 / h);
                        assert!(
                            second.coincides(vector.second[i][j], 1e-6),
                            "{xi:?} σ {sigma} by {i} {j}"
                        );
                    }
                }
            }
        }
    }

    #[test]
    fn mirrored_it_is_the_motion_seen_in_the_mirror() {
        let mirror = |p: Vec2| Vec2::new(p.x, -p.y);
        let p = Vec2::new(0.7, -2.0);
        for xi in twists() {
            for sigma in [1.0, 0.4] {
                let seen = xi.mirrored().exp(sigma).apply(p);
                assert!(seen.coincides(mirror(xi.exp(sigma).apply(mirror(p))), 1e-12));
            }
        }
    }

    #[test]
    fn the_centre_is_kept_by_every_time_of_the_twist() {
        for xi in twists() {
            match xi.center() {
                Some(c) => {
                    for sigma in [0.3, 1.0, -2.0] {
                        assert!(xi.exp(sigma).apply(c).coincides(c, 1e-11), "{xi:?} σ {sigma}");
                    }
                }
                None => assert_eq!(xi.angle(), 0.0, "only a translation keeps no point"),
            }
        }
    }
}
