//! The enum of all surfaces. Stored, referenced by the topology and passed to higher layers is always this enum;
//! it forwards every method of [`SurfaceEval`] to its variant with one `match`.

use std::fmt;
use std::hash::Hasher;
use std::sync::Arc;

use pm_numerics::{BitHash, Box2, Box3, Transform, Vec3};
use pm_trace::{Counter, Trace};

use crate::cone::Cone;
use crate::cylinder::Cylinder;
use crate::derivatives::SurfaceDerivatives;
use crate::domain::Domain;
use crate::eval::SurfaceEval;
use crate::extrusion::ExtrusionSurface;
use crate::normal_cone::NormalCone;
use crate::plane::Plane;
use crate::sphere::Sphere;
use crate::torus::Torus;

/// A surface: one of the analytic types, copied, or a procedural type, shared behind an [`Arc`]. Only the variants of
/// the types that exist are present; a new type is a new variant, and every `match` without a wildcard reports where
/// it has to be handled.
///
/// Invariant: those of the variant. Cloning is cheap: at most one reference count.
///
/// # Cost
/// 128 bytes (the largest analytic variant plus the tag).
#[derive(Clone, Debug, PartialEq)]
pub enum Surface {
    /// A plane.
    Plane(Plane),
    /// A circular cylinder.
    Cylinder(Cylinder),
    /// A half of a circular cone.
    Cone(Cone),
    /// A sphere.
    Sphere(Sphere),
    /// A torus, also apple and lemon.
    Torus(Torus),
    /// A profile curve swept along a direction.
    Extrusion(Arc<ExtrusionSurface>),
}

/// Forwards a method to the variant.
macro_rules! each {
    ($self:expr, $s:ident => $body:expr) => {
        match $self {
            Surface::Plane($s) => $body,
            Surface::Cylinder($s) => $body,
            Surface::Cone($s) => $body,
            Surface::Sphere($s) => $body,
            Surface::Torus($s) => $body,
            Surface::Extrusion($s) => $body,
        }
    };
}

impl SurfaceEval for Surface {
    fn eval(&self, u: f64, v: f64) -> Vec3 {
        Trace::count(Counter::SurfaceEvaluations, 1);
        each!(self, s => s.eval(u, v))
    }

    fn derivatives(&self, u: f64, v: f64, order: usize) -> SurfaceDerivatives {
        Trace::count(Counter::SurfaceEvaluations, 1);
        each!(self, s => s.derivatives(u, v, order))
    }

    fn normal(&self, u: f64, v: f64) -> Vec3 {
        each!(self, s => s.normal(u, v))
    }

    fn periods(&self) -> (Option<f64>, Option<f64>) {
        each!(self, s => s.periods())
    }

    fn domain(&self, within: Box2) -> Domain {
        each!(self, s => s.domain(within))
    }

    fn bounding_box(&self, region: Box2) -> Box3 {
        each!(self, s => s.bounding_box(region))
    }

    fn normal_cone(&self, region: Box2) -> NormalCone {
        each!(self, s => s.normal_cone(region))
    }

    fn spans(&self, region: Box2) -> (Vec<f64>, Vec<f64>) {
        each!(self, s => s.spans(region))
    }

    fn transformed(&self, t: &Transform) -> Surface {
        each!(self, s => s.transformed(t))
    }
}

/// A short description for developers (logs, traces, debuggers), e.g. `torus R=20 r=2`. Never shown to the user of
/// the application.
impl fmt::Display for Surface {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Surface::Plane(_) => write!(f, "plane"),
            Surface::Cylinder(c) => write!(f, "cylinder r={}", c.radius()),
            Surface::Cone(c) => write!(f, "cone r={} half angle={}", c.radius(), c.half_angle()),
            Surface::Sphere(s) => write!(f, "sphere r={}", s.radius()),
            Surface::Torus(t) => write!(f, "torus R={} r={}", t.major(), t.minor()),
            Surface::Extrusion(e) => write!(f, "extrusion of {}", e.profile()),
        }
    }
}

impl BitHash for Surface {
    /// The number of the variant in the order of declaration, then the variant.
    fn bit_hash<H: Hasher>(&self, state: &mut H) {
        let variant: u32 = match self {
            Surface::Plane(_) => 0,
            Surface::Cylinder(_) => 1,
            Surface::Cone(_) => 2,
            Surface::Sphere(_) => 3,
            Surface::Torus(_) => 4,
            Surface::Extrusion(_) => 5,
        };
        variant.bit_hash(state);
        each!(self, x => x.bit_hash(state));
    }
}

#[cfg(test)]
mod tests {
    use pm_numerics::Vec2;

    use super::*;
    use crate::frame::Frame;

    #[test]
    fn the_enum_forwards_to_the_variant() {
        let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
        let s = Surface::Cylinder(Cylinder::new(frame, 2.0));
        assert!((s.eval(0.0, 1.0) - Vec3::new(2.0, 0.0, 1.0)).length() < 1e-15);
        assert_eq!(s.normal(0.0, 0.0), Vec3::X);
        assert_eq!(s.periods().0, Some(std::f64::consts::TAU));
        let region = Box2::new(Vec2::new(0.0, 0.0), Vec2::new(1.0, 1.0));
        assert_eq!(s.domain(region).range, region);
    }

    #[test]
    fn only_surfaces_periodic_in_both_directions_are_doubly_periodic() {
        let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
        assert!(Surface::Torus(Torus::new(frame, 20.0, 2.0)).is_doubly_periodic());
        assert!(!Surface::Torus(Torus::new(frame, 1.0, 2.0)).is_doubly_periodic());
        assert!(!Surface::Cylinder(Cylinder::new(frame, 2.0)).is_doubly_periodic());
        assert!(!Surface::Plane(Plane::new(frame)).is_doubly_periodic());
    }

    #[test]
    fn the_bits_name_the_variant_and_every_field() {
        let bits = |s: &Surface| {
            let mut hasher = Bytes::default();
            s.bit_hash(&mut hasher);
            hasher.0
        };
        let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
        let cylinder = Surface::Cylinder(Cylinder::new(frame, 2.0));
        let sphere = Surface::Sphere(crate::Sphere::new(frame, 2.0));
        assert_eq!(bits(&cylinder), bits(&cylinder.clone()));
        assert_ne!(bits(&cylinder), bits(&sphere), "the same fields in another variant");
        assert_ne!(bits(&cylinder), bits(&Surface::Cylinder(Cylinder::new(frame, 2.5))));
        let profile = crate::Curve::Circle(crate::Circle::new(frame, 3.0));
        let up = Surface::Extrusion(Arc::new(ExtrusionSurface::new(profile.clone(), Vec3::Z)));
        let down = Surface::Extrusion(Arc::new(ExtrusionSurface::new(profile, -Vec3::Z)));
        assert_ne!(bits(&up), bits(&down));
    }

    /// Collects the bytes fed to it.
    #[derive(Default)]
    struct Bytes(Vec<u8>);

    impl Hasher for Bytes {
        fn write(&mut self, bytes: &[u8]) {
            self.0.extend_from_slice(bytes);
        }

        fn finish(&self) -> u64 {
            0
        }
    }

    #[test]
    fn the_enum_stays_small() {
        assert!(std::mem::size_of::<Surface>() <= 128);
    }

    #[test]
    fn the_description_names_the_type_and_its_sizes() {
        let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
        assert_eq!(
            Surface::Torus(Torus::new(frame, 20.0, 2.0)).to_string(),
            "torus R=20 r=2"
        );
        let profile = crate::Curve::Circle(crate::Circle::new(frame, 3.0));
        let extrusion = Surface::Extrusion(Arc::new(ExtrusionSurface::new(profile, Vec3::Z)));
        assert_eq!(extrusion.to_string(), "extrusion of circle r=3");
    }
}
