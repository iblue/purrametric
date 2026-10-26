//! The coordinate systems that place the analytic types: [`Frame`] in space and [`Frame2`] in the parameter plane.
//!
//! All axes are stored, not computed from two of them: a transformed frame then has exactly the bits the transform
//! delivers, and a mirrored surface keeps its parametrization. For that a frame may be left-handed (`mirrored`).

use pm_numerics::{ANGULAR_RESOLUTION, PARAMETER_RESOLUTION, Transform, Vec2, Vec3, sin_cos};

/// A coordinate system in space: an origin and three unit axes, pairwise perpendicular.
///
/// Invariant: `x`, `y`, `z` are unit vectors, pairwise perpendicular, within [`ANGULAR_RESOLUTION`]; `mirrored` is
/// true exactly if z = −(x × y), the frame is left-handed. Established by [`Frame::new`] and [`Frame::from_axes`],
/// kept by [`Frame::transformed`] (rigid motions only).
///
/// # Cost
/// 104 bytes, `Copy`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Frame {
    origin: Vec3,
    x: Vec3,
    y: Vec3,
    z: Vec3,
    mirrored: bool,
}

/// True if `v` has length 1 within [`ANGULAR_RESOLUTION`] (relative deviations of a unit vector after normalizing and
/// rigid motions are a few ulps, far below it).
pub(crate) fn is_unit3(v: Vec3) -> bool {
    (v.dot(v) - 1.0).abs() <= ANGULAR_RESOLUTION
}

/// True if `v` has length 1 within [`ANGULAR_RESOLUTION`].
pub(crate) fn is_unit2(v: Vec2) -> bool {
    (v.dot(v) - 1.0).abs() <= ANGULAR_RESOLUTION
}

/// Asserts that a transform is a rigid motion: scale 1 within [`PARAMETER_RESOLUTION`]. A scaling would change the
/// length parameters of the geometry and every curve in the parameter plane on it.
pub(crate) fn assert_rigid(t: &Transform) {
    assert!(
        (t.scale() - 1.0).abs() <= PARAMETER_RESOLUTION,
        "geometry is transformed by rigid motions only, got the scale {}",
        t.scale()
    );
}

impl Frame {
    /// The right-handed frame at `origin` with the axis `z` (normalized), `x` = `x_hint` without its part along `z`
    /// (normalized) and y = z × x. Empty if `x_hint` is parallel to `z` within [`ANGULAR_RESOLUTION`].
    ///
    /// # Preconditions
    /// `z` is not zero.
    ///
    /// # Cost
    /// O(1), two square roots.
    pub fn new(origin: Vec3, z: Vec3, x_hint: Vec3) -> Option<Frame> {
        let Some(z) = z.normalized() else {
            panic!("the axis of a frame must not be zero");
        };
        let along = x_hint - z * x_hint.dot(z);
        if along.length() <= ANGULAR_RESOLUTION * x_hint.length() {
            return None;
        }
        let x = along.normalized()?;
        let y = z.cross(x);
        Some(Frame {
            origin,
            x,
            y,
            z,
            mirrored: false,
        })
    }

    /// The frame with exactly these axes; `mirrored` follows from their orientation. Fills a gap: the parameter lines
    /// of a surface and the image of a frame in a plane have their axes already.
    ///
    /// # Preconditions
    /// `x`, `y`, `z` are unit vectors, pairwise perpendicular, within [`ANGULAR_RESOLUTION`].
    pub fn from_axes(origin: Vec3, x: Vec3, y: Vec3, z: Vec3) -> Frame {
        assert!(
            is_unit3(x) && is_unit3(y) && is_unit3(z),
            "the axes of a frame are unit vectors, got {x:?}, {y:?}, {z:?}"
        );
        assert!(
            x.dot(y).abs() <= ANGULAR_RESOLUTION
                && y.dot(z).abs() <= ANGULAR_RESOLUTION
                && z.dot(x).abs() <= ANGULAR_RESOLUTION,
            "the axes of a frame are perpendicular, got {x:?}, {y:?}, {z:?}"
        );
        Frame {
            origin,
            x,
            y,
            z,
            mirrored: x.cross(y).dot(z) < 0.0,
        }
    }

    /// The origin.
    pub fn origin(&self) -> Vec3 {
        self.origin
    }

    /// The first axis.
    pub fn x(&self) -> Vec3 {
        self.x
    }

    /// The second axis.
    pub fn y(&self) -> Vec3 {
        self.y
    }

    /// The third axis.
    pub fn z(&self) -> Vec3 {
        self.z
    }

    /// True if the frame is left-handed, z = −(x × y), after a reflection.
    pub fn is_mirrored(&self) -> bool {
        self.mirrored
    }

    /// σ of the formulas of the analytic types: 1 for a right-handed frame, −1 for a mirrored one. The normal of a
    /// surface is S_u × S_v, which is σ times the formula for the right-handed frame.
    pub fn sigma(&self) -> f64 {
        if self.mirrored { -1.0 } else { 1.0 }
    }

    /// The image under `t`: the origin with `apply_point`, the axes with `apply_vector`, `mirrored` toggled if `t`
    /// reflects.
    ///
    /// # Preconditions
    /// `t` is a rigid motion (scale 1 within [`PARAMETER_RESOLUTION`]).
    pub fn transformed(&self, t: &Transform) -> Frame {
        assert_rigid(t);
        Frame {
            origin: t.apply_point(self.origin),
            x: t.apply_vector(self.x),
            y: t.apply_vector(self.y),
            z: t.apply_vector(self.z),
            mirrored: self.mirrored != t.is_mirror(),
        }
    }

    /// The coordinates of `p` in this frame: ((p − origin) · x, (p − origin) · y, (p − origin) · z).
    pub fn local(&self, p: Vec3) -> Vec3 {
        let d = p - self.origin;
        Vec3::new(d.dot(self.x), d.dot(self.y), d.dot(self.z))
    }

    /// The coordinates of the direction `d` in this frame: (d · x, d · y, d · z), without the origin.
    pub fn local_vector(&self, d: Vec3) -> Vec3 {
        Vec3::new(d.dot(self.x), d.dot(self.y), d.dot(self.z))
    }

    /// The point with the coordinates `local` in this frame: origin + a·x + b·y + c·z. Inverse of [`Frame::local`].
    pub fn global(&self, local: Vec3) -> Vec3 {
        self.origin + self.x * local.x + self.y * local.y + self.z * local.z
    }

    /// The radial direction r(angle) = cos(angle)·x + sin(angle)·y.
    pub fn radial(&self, angle: f64) -> Vec3 {
        let (s, c) = sin_cos(angle);
        self.x * c + self.y * s
    }

    /// The k-th derivative of the radial direction: r, r′ = −sin·x + cos·y, r″ = −r, r‴ = −r′, repeating.
    pub fn radial_derivative(&self, angle: f64, k: usize) -> Vec3 {
        let (s, c) = sin_cos(angle);
        let r = self.x * c + self.y * s;
        let dr = self.y * c - self.x * s;
        match k % 4 {
            0 => r,
            1 => dr,
            2 => -r,
            _ => -dr,
        }
    }
}

/// A coordinate system in the parameter plane: an origin and two unit axes, y = x turned by +90° or −90°, so that a
/// circle may run clockwise in (u, v) and still keep the parameter of its circle in space.
///
/// Invariant: `x` is a unit vector and `y` is `x` turned by ±90°, within [`ANGULAR_RESOLUTION`]. Established by
/// [`Frame2::new`].
///
/// # Cost
/// 48 bytes, `Copy`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Frame2 {
    origin: Vec2,
    x: Vec2,
    y: Vec2,
}

impl Frame2 {
    /// The frame with these axes.
    ///
    /// # Preconditions
    /// `x` is a unit vector and `y` is `x` turned by +90° or −90°, within [`ANGULAR_RESOLUTION`].
    pub fn new(origin: Vec2, x: Vec2, y: Vec2) -> Frame2 {
        assert!(
            is_unit2(x) && is_unit2(y) && x.dot(y).abs() <= ANGULAR_RESOLUTION,
            "the axes of a frame in the plane are perpendicular unit vectors, got {x:?} and {y:?}"
        );
        Frame2 { origin, x, y }
    }

    /// The origin.
    pub fn origin(&self) -> Vec2 {
        self.origin
    }

    /// The first axis.
    pub fn x(&self) -> Vec2 {
        self.x
    }

    /// The second axis.
    pub fn y(&self) -> Vec2 {
        self.y
    }

    /// True if y is x turned by −90°: a curve on this frame runs clockwise.
    pub fn is_mirrored(&self) -> bool {
        self.x.cross(self.y) < 0.0
    }

    /// The point with the coordinates `local`: origin + a·x + b·y.
    pub fn global(&self, local: Vec2) -> Vec2 {
        self.origin + self.x * local.x + self.y * local.y
    }

    /// The coordinates of `p` in this frame.
    pub fn local(&self, p: Vec2) -> Vec2 {
        let d = p - self.origin;
        Vec2::new(d.dot(self.x), d.dot(self.y))
    }

    /// The same frame with the origin moved by `d`.
    pub fn shifted(&self, d: Vec2) -> Frame2 {
        Frame2 {
            origin: self.origin + d,
            ..*self
        }
    }
}

#[cfg(test)]
mod tests {
    use std::f64::consts::FRAC_PI_2;

    use pm_numerics::Mat3;

    use super::*;

    fn close(a: Vec3, b: Vec3) -> bool {
        a.dist(b) <= 1e-12
    }

    #[test]
    fn new_builds_a_right_handed_frame() {
        let f = Frame::new(
            Vec3::new(1.0, 2.0, 3.0),
            Vec3::new(0.0, 0.0, 2.0),
            Vec3::new(1.0, 1.0, 5.0),
        )
        .expect("the hint is not parallel to z");
        assert!(close(f.z(), Vec3::Z));
        assert!(close(f.x(), Vec3::new(1.0, 1.0, 0.0) * (1.0 / pm_numerics::sqrt(2.0))));
        assert!(close(f.y(), f.z().cross(f.x())));
        assert!(!f.is_mirrored());
        assert_eq!(f.sigma(), 1.0);
    }

    #[test]
    fn new_is_empty_for_a_parallel_hint() {
        assert_eq!(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::new(0.0, 0.0, -3.0)), None);
    }

    #[test]
    fn local_and_global_are_inverse() {
        let f = Frame::new(Vec3::new(1.0, -2.0, 0.5), Vec3::new(1.0, 1.0, 1.0), Vec3::X).expect("not parallel");
        let p = Vec3::new(3.0, 4.0, -5.0);
        assert!(close(f.global(f.local(p)), p));
    }

    #[test]
    fn local_vector_ignores_the_origin() {
        let f = Frame::new(Vec3::new(1.0, -2.0, 0.5), Vec3::new(1.0, 1.0, 1.0), Vec3::X).expect("not parallel");
        let (a, b) = (Vec3::new(3.0, 4.0, -5.0), Vec3::new(-1.0, 2.0, 7.0));
        assert!(close(f.local_vector(a - b), f.local(a) - f.local(b)));
        let l = f.local_vector(Vec3::new(2.0, 0.0, 1.0));
        assert!(close(f.x() * l.x + f.y() * l.y + f.z() * l.z, Vec3::new(2.0, 0.0, 1.0)));
    }

    #[test]
    fn the_azimuth_of_local_coordinates_inverts_radial() {
        let f = Frame::new(Vec3::new(1.0, -2.0, 0.5), Vec3::new(1.0, 1.0, 1.0), Vec3::X).expect("not parallel");
        for angle in [0.0, 1.0, 3.0, -2.5] {
            let p = f.origin() + f.radial(angle) * 2.0 + f.z() * 0.7;
            assert!((f.local(p).azimuth() - angle).abs() < 1e-14, "{angle}");
        }
    }

    #[test]
    fn a_reflection_toggles_mirrored() {
        let f = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
        let mirror = Transform::new(
            Mat3::from_rows(Vec3::new(-1.0, 0.0, 0.0), Vec3::Y, Vec3::Z),
            Vec3::new(1.0, 0.0, 0.0),
        );
        let g = f.transformed(&mirror);
        assert!(g.is_mirrored());
        assert_eq!(g.sigma(), -1.0);
        assert!(close(g.x(), -Vec3::X));
        assert!(close(g.origin(), Vec3::X));
        assert_eq!(Frame::from_axes(g.origin(), g.x(), g.y(), g.z()), g);
    }

    #[test]
    #[should_panic(expected = "rigid motions")]
    fn transformed_rejects_a_scaling() {
        let f = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
        f.transformed(&Transform::from_scale(2.0));
    }

    #[test]
    fn radial_derivatives_repeat_every_four() {
        let f = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
        assert!(close(f.radial(FRAC_PI_2), Vec3::Y));
        assert!(close(f.radial_derivative(0.0, 1), Vec3::Y));
        assert!(close(f.radial_derivative(0.3, 2), -f.radial(0.3)));
        assert!(close(f.radial_derivative(0.3, 5), f.radial_derivative(0.3, 1)));
    }

    #[test]
    fn frame2_may_be_clockwise() {
        let f = Frame2::new(Vec2::new(1.0, 1.0), Vec2::new(0.0, 1.0), Vec2::new(1.0, 0.0));
        assert!(f.is_mirrored());
        let p = Vec2::new(3.0, -2.0);
        assert!((f.global(f.local(p)) - p).length() < 1e-15);
        assert_eq!(f.shifted(Vec2::new(1.0, 0.0)).origin(), Vec2::new(2.0, 1.0));
    }

    #[test]
    #[should_panic(expected = "perpendicular unit vectors")]
    fn frame2_rejects_oblique_axes() {
        Frame2::new(Vec2::ZERO, Vec2::new(1.0, 0.0), Vec2::new(1.0, 1.0));
    }
}
