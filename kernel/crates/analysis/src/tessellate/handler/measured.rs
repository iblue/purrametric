//! The measured quality: the general case, for every surface without a distance in closed form.
//!
//! The quality is judged at the foot of a point of the mesh ([`Foot`]). Measured, the foot is one step from the
//! middle in (u, v) of the corners the point lies between: the surface is evaluated there, and where the point lies
//! beside the point of the surface there, along the surface, by more than the accuracy of a foot, once more at the
//! place its first derivatives lead to. Nothing is iterated.
//!
//! A side meets the quality if the middle of its chord lies within the chord of the surface and the normals at its
//! ends differ by at most the angle ([`error_of_side`]). The point of the surface over the middle of the side in
//! (u, v) bounds the distance of the chord from above: within the chord it settles the side with one evaluation, and
//! only beyond it is the foot taken. A triangle whose sides do meets the quality by the foot of the centre of its
//! facet ([`facet_meets`]).

use pm_geometry::{Surface, SurfaceDerivatives, SurfaceEval};
use pm_numerics::{Box2, Comparison, TARGET_DIVISOR, Vec2, Vec3, classify};

use super::{Foot, Handler, chord_middle, error_of_side, facet_centre, facet_meets};
use crate::mesh::MeshQuality;
use crate::tessellate::{Corner, Meshed, beyond_chord};

/// The accuracy of a foot at `quality`: a distance along the surface, a fraction of the chord, below which two places
/// of the surface are one place for the quality. Depends on [`TARGET_DIVISOR`].
fn foot_accuracy(quality: MeshQuality) -> f64 {
    quality.chord() / TARGET_DIVISOR
}

/// The surface at a place (u, v): its first derivatives there and its normal, turned to the side of the mesh.
struct Over {
    uv: Vec2,
    at: SurfaceDerivatives,
    normal: Vec3,
}

impl Over {
    /// The surface of `on` at `uv`.
    ///
    /// # Cost
    /// One evaluation of the first derivatives; at a pole one of the normal as well.
    fn at<M: Meshed>(on: &M, uv: Vec2) -> Over {
        let at = on.surface().derivatives(uv.x, uv.y, 1);
        Over {
            uv,
            at,
            normal: on.normal_from(uv, &at),
        }
    }

    /// The point of the surface there.
    fn point(&self) -> Vec3 {
        self.at.at(0, 0)
    }
}

/// What measures on a surface (see the module).
///
/// Invariant: `held` is the box of the parameter plane within which the surface is evaluated
/// ([`Surface::held_at_ends`]). Established by [`Measure::on`].
#[derive(Clone)]
pub(crate) struct Measure {
    held: Box2,
}

impl Measure {
    /// The measure on `surface`.
    ///
    /// # Cost
    /// That of [`Surface::held_at_ends`].
    pub(crate) fn on(surface: &Surface) -> Measure {
        Measure {
            held: surface.held_at_ends(Box2::unbounded()),
        }
    }

    /// How far the side between `a` and `b` misses the quality, measured (see the module).
    ///
    /// # Cost
    /// One evaluation of the first derivatives, and one more where the point over the middle of the side lies beyond
    /// the chord from the middle of its chord and beside it.
    pub(crate) fn side<M: Meshed>(&self, on: &M, quality: MeshQuality, a: &Corner, b: &Corner) -> f64 {
        let middle = chord_middle(a, b);
        let over = Over::at(on, (a.uv + b.uv) * 0.5);
        let bound = over.point().dist(middle);
        let deviation = if beyond_chord(bound, quality) {
            self.foot(on, quality, middle, &over).distance
        } else {
            bound
        };
        error_of_side(deviation, quality, a, b)
    }

    /// True if the triangle, whose sides meet the quality, meets it, measured (see the module).
    ///
    /// # Cost
    /// One evaluation of the first derivatives, and one more where the centre of the facet lies beside the point over
    /// the centre of the triangle in (u, v).
    pub(crate) fn triangle<M: Meshed>(&self, on: &M, quality: MeshQuality, corners: &[Corner; 3]) -> bool {
        let over = Over::at(on, (corners[0].uv + corners[1].uv + corners[2].uv) * (1.0 / 3.0));
        let foot = self.foot(on, quality, facet_centre(corners), &over);
        facet_meets(on, foot, quality, corners)
    }

    /// The foot of the point `p` of the mesh of `on`, one step from the place `over`, the middle in (u, v) of the
    /// corners `p` lies between.
    ///
    /// The offset of `p` from the point of the surface at `over` has a part along the normal there, its height, and a
    /// part along the surface. Where the part along the surface is within the accuracy of a foot, `over` is the foot:
    /// the distance is the height and the normal the one there. Otherwise the foot is the place the first derivatives
    /// lead to for that part, held where the surface is evaluated, and the distance the height of `p` over the
    /// surface there. Where the derivatives lead nowhere (they are parallel, as at a pole), `over` stays the foot.
    ///
    /// The limit: one step finds the foot to the second order of the part along the surface over the radius of
    /// curvature. A triangle so large against that radius that the step lands far from the foot is judged by where
    /// it lands, as too coarse or by chance as fine; its sides are judged before it.
    ///
    /// # Cost
    /// One evaluation of the first derivatives where the foot is another place than `over`, nothing otherwise.
    fn foot<M: Meshed>(&self, on: &M, quality: MeshQuality, p: Vec3, over: &Over) -> Foot {
        let offset = p - over.point();
        let height = offset.dot(over.normal);
        let beside = offset - over.normal * height;
        let step = match classify(beside.length(), foot_accuracy(quality)) {
            Comparison::Less | Comparison::Within => None,
            Comparison::Greater => over.at.parameters_of(beside),
        };
        let Some(step) = step else {
            return Foot {
                distance: height.abs(),
                normal: over.normal,
            };
        };
        let (point, normal) = on.place(self.held.held(over.uv + step));
        Foot {
            distance: (p - point).dot(normal).abs(),
            normal,
        }
    }
}

/// The handler that measures: for a surface no type of its own covers (a cone or a torus without a distance near the
/// whole of it).
#[derive(Clone)]
pub(crate) struct Measured(Measure);

impl Measured {
    /// The handler of `surface`.
    pub(crate) fn new(surface: &Surface) -> Measured {
        Measured(Measure::on(surface))
    }
}

impl Handler for Measured {
    fn side_error<M: Meshed>(&self, on: &M, quality: MeshQuality, a: &Corner, b: &Corner) -> f64 {
        self.0.side(on, quality, a, b)
    }

    fn triangle_meets<M: Meshed>(&self, on: &M, quality: MeshQuality, corners: &[Corner; 3]) -> bool {
        self.0.triangle(on, quality, corners)
    }
}

#[cfg(test)]
mod tests {
    use pm_geometry::{AnalyticSurface, Frame, Sphere, Torus};

    use super::*;

    fn frame() -> Frame {
        Frame::new(Vec3::new(1.0, -2.0, 0.5), Vec3::new(0.2, 0.1, 1.0), Vec3::X).expect("not parallel")
    }

    /// The measured foot of `p` from `near` on `surface`, which is `analytic`, against its foot in closed form.
    fn feet(
        analytic: &impl AnalyticSurface,
        surface: &Surface,
        p: Vec3,
        near: Vec2,
        quality: MeshQuality,
    ) -> (Foot, Foot) {
        let measured = Measure::on(surface).foot(surface, quality, p, &Over::at(surface, near));
        (measured, super::super::closed_foot(analytic, surface, p))
    }

    #[test]
    fn a_point_over_the_middle_has_its_foot_there() {
        // A point straight above a place of a sphere: the foot is that place, found with the one evaluation there.
        let sphere = Sphere::new(frame(), 3.0);
        let surface = Surface::Sphere(sphere);
        let near = Vec2::new(0.7, 0.4);
        let (on, normal) = surface.place(near);
        let (measured, closed) = feet(&sphere, &surface, on - normal * 0.05, near, MeshQuality::new(0.01, 0.2));
        assert!((measured.distance - 0.05).abs() < 1e-12);
        assert!((closed.distance - 0.05).abs() < 1e-12);
        assert!(measured.normal.angle(normal) < 1e-12 && closed.normal.angle(normal) < 1e-12);
    }

    #[test]
    fn a_point_beside_the_middle_has_its_foot_one_step_on() {
        // The middle of a chord of the circle on top of the tube of a thin torus, 0.4 rad long: it lies 0.5 inside
        // the circle, over the flank of the tube, a quarter of a radian about the tube from its top. The place over
        // the middle of the parameters is the top of the tube, whose normal is that at both ends of the chord.
        let torus = Torus::new(frame(), 100.0, 2.0);
        let surface = Surface::Torus(torus);
        let top = std::f64::consts::FRAC_PI_2;
        let (a, b) = (surface.eval(0.3, top), surface.eval(0.5, top));
        let near = Vec2::new(0.4, top);
        let quality = MeshQuality::new(1.0, 0.2);
        let (measured, closed) = feet(&torus, &surface, (a + b) * 0.5, near, quality);
        let (_, at_top) = surface.place(near);
        assert!(
            closed.normal.angle(at_top) > 0.2,
            "the foot lies beyond the angle about the tube"
        );
        assert!((measured.distance - closed.distance).abs() < 0.1 * closed.distance);
        assert!(measured.normal.angle(closed.normal) < 0.02);
        // Within the accuracy of a foot the step is not taken: the foot is the place itself.
        let (on, normal) = surface.place(near);
        let beside = surface
            .derivatives(near.x, near.y, 1)
            .at(1, 0)
            .normalized()
            .expect("a tangent");
        let p = on + normal * 0.3 + beside * (0.5 * foot_accuracy(quality));
        let (measured, _) = feet(&torus, &surface, p, near, quality);
        assert_eq!(measured.normal, normal);
        assert!((measured.distance - 0.3).abs() < 1e-12);
    }

    #[test]
    fn a_side_within_the_chord_of_the_point_over_its_middle_is_settled_there() {
        // The measured side error is the closed one where the foot is taken, and at most the bound where it is not.
        let sphere = Sphere::new(frame(), 3.0);
        let surface = Surface::Sphere(sphere);
        let quality = MeshQuality::new(0.01, 0.2);
        let measure = Measure::on(&surface);
        for span in [0.05, 0.1, 0.3, 0.6] {
            let (a, b) = (
                Corner::at(&surface, Vec2::new(0.2, 0.9)),
                Corner::at(&surface, Vec2::new(0.2 + span, 0.9 + 0.3 * span)),
            );
            let measured = measure.side(&surface, quality, &a, &b);
            let closed = super::super::closed_side_error(&sphere, quality, &a, &b);
            if closed > 1.0 {
                assert!(
                    (measured - closed).abs() < 0.05 * closed,
                    "{span}: {measured} against {closed}"
                );
            } else {
                assert!(
                    measured >= closed - 1e-9,
                    "{span}: an upper bound, {measured} against {closed}"
                );
            }
        }
    }
}
