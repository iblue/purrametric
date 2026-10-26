//! The enum of all surfaces. Stored, referenced by the topology and passed to higher layers is always this enum;
//! it forwards every method of [`SurfaceEval`] to its variant with one `match`.

use std::sync::Arc;

use pm_numerics::{Box2, Box3, Transform, Vec3};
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
    fn the_enum_stays_small() {
        assert!(std::mem::size_of::<Surface>() <= 128);
    }
}
