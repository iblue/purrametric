//! The handler of a plane: it has no steps and no lattice, and every triangle of its points lies in it. Its triangles
//! come from the refinement for the shape alone. Its (u, v) are lengths along two directions, so that a chord in
//! (u, v) is the chord in space.

use super::Handler;
use crate::mesh::MeshQuality;
use crate::tessellate::{Corner, Meshed};

/// The handler of a plane.
#[derive(Clone)]
pub(crate) struct OnPlane;

impl Handler for OnPlane {
    const MEETS_ALWAYS: bool = true;

    fn side_error<M: Meshed>(&self, _on: &M, _quality: MeshQuality, _a: &Corner, _b: &Corner) -> f64 {
        0.0
    }

    fn triangle_meets<M: Meshed>(&self, _on: &M, _quality: MeshQuality, _corners: &[Corner; 3]) -> bool {
        true
    }

    fn chord_follows_lane<M: Meshed>(&self, _on: &M, _quality: MeshQuality, _a: &Corner, _b: &Corner) -> bool {
        // A chord in the (u, v) of a plane is the chord in space.
        true
    }
}

#[cfg(test)]
mod tests {
    use pm_geometry::{Frame, Plane, Surface};
    use pm_numerics::{Box2, Vec2, Vec3};

    use super::*;
    use crate::tessellate::refine::patch;

    /// The handler of a plane as the general case takes it: judged like every other surface.
    #[derive(Clone)]
    struct Judged;

    impl Handler for Judged {
        fn side_error<M: Meshed>(&self, on: &M, quality: MeshQuality, a: &Corner, b: &Corner) -> f64 {
            OnPlane.side_error(on, quality, a, b)
        }

        fn triangle_meets<M: Meshed>(&self, on: &M, quality: MeshQuality, corners: &[Corner; 3]) -> bool {
            OnPlane.triangle_meets(on, quality, corners)
        }
    }

    #[test]
    fn a_plane_refined_for_its_shape_alone_has_the_mesh_of_one_that_is_judged() {
        let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("the axes of the world make a frame");
        let surface = Surface::Plane(Plane::new(frame));
        let quality = MeshQuality::new(0.05, 0.2);
        // Long against its width: its two triangles are not well shaped, and the refinement halves its sides and
        // puts points inside.
        let region = Box2::new(Vec2::new(0.0, 0.0), Vec2::new(9.0, 1.0));
        let alone = patch(&surface, OnPlane, region, quality);
        let judged = patch(&surface, Judged, region, quality);
        assert!(
            alone.points.len() > 4,
            "the rectangle is refined, got {} points",
            alone.points.len()
        );
        assert_eq!(alone.points, judged.points);
        assert_eq!(alone.triangles, judged.triangles);
    }
}
