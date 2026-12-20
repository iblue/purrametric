//! What the types of surface differ in: what it means for a side and for a triangle to meet the quality, and the
//! lattice. Each type has its handler in a module of its own; everything else of the tessellation is one
//! implementation, generic over the handler, so that its inner loop makes no dynamic call. The steps and the chart of
//! a type are those of its surface ([`Lay`]).
//!
//! The quality is judged at the foot of a point of the mesh ([`Foot`]): at the middle of every side and at the centre
//! of every triangle. A handler has the foot in closed form where its surface has a distance in closed form (a plane,
//! a cylinder, a cone, a sphere, a ring torus), and nothing is evaluated. Every other handler measures
//! ([`measured`]): the foot is one step from the middle in (u, v) of the corners, one evaluation of the surface or
//! two.

mod blend;
mod cone;
mod cylinder;
mod extrusion;
mod loft;
pub(crate) mod measured;
mod nurbs;
mod offset;
mod plane;
mod sphere;
mod straight;
mod sweep;
mod torus;

use pm_geometry::{AnalyticSurface, Surface, SurfaceEval};
use pm_numerics::{Box2, Vec3, larger_exact, largest_exact};

use super::lattice::Rows;
use super::lay::Lay;
use super::{Corner, Meshed, PERIOD_PIECES, Patch, beyond_angle, beyond_chord, refine};
use crate::mesh::MeshQuality;

/// The handler of a type of surface (see the module).
pub(crate) trait Handler: Clone + Send + Sync {
    /// True if every side and every triangle of a face on the surface meets the quality, whatever its size (a
    /// plane): [`Handler::side_error`] is 0 and [`Handler::triangle_meets`] true for all of them. The refinement
    /// then judges nothing and puts no point; a special case of judging, with the same mesh.
    const MEETS_ALWAYS: bool = false;

    /// How far the side between the corners `a` and `b` misses the quality, as a multiple of it: above 1 the side
    /// misses it.
    ///
    /// # Cost
    /// A closed form, or one evaluation of the surface.
    fn side_error<M: Meshed>(&self, on: &M, quality: MeshQuality, a: &Corner, b: &Corner) -> f64;

    /// True if a triangle whose three sides meet the quality meets it.
    ///
    /// # Cost
    /// A closed form, or one evaluation of the surface.
    fn triangle_meets<M: Meshed>(&self, on: &M, quality: MeshQuality, corners: &[Corner; 3]) -> bool;

    /// Whether the straight segment from `a` to `b` in the chart follows the Lane. This segment bounds the
    /// triangulation. The Surface at its midpoint must lie within the chord of the segment in space.
    ///
    /// The chart axes increase, so each parameter of the midpoint lies between those of the ends. Holding it
    /// there keeps the inverse on the Surface even at a bound where the chart round trip loses precision.
    ///
    /// # Cost
    /// Two chart lookups and one inverse, O(log nodes), and one evaluation of the point.
    fn chord_follows_lane<M: Meshed>(&self, on: &M, lay: &Lay, quality: MeshQuality, a: &Corner, b: &Corner) -> bool {
        let in_chart = (lay.to_plane(a.uv) + lay.to_plane(b.uv)) * 0.5;
        let middle = Box2::from_points([a.uv, b.uv]).held(lay.to_uv(in_chart));
        let over = on.surface().eval(middle.x, middle.y);
        !beyond_chord(over.dist_to_segment(a.point, b.point), quality)
    }

    /// The rows of the lattice of a face with the lay `lay`; none for a type without a lattice, and where the face is
    /// no longer across the rows than one step.
    fn rows(&self, _lay: &Lay, _quality: MeshQuality) -> Option<Rows> {
        None
    }
}

/// What is done with the handler of a surface, whatever its type.
pub(crate) trait WithHandler {
    type Output;

    /// Called with the handler of the surface.
    fn with<H: Handler + 'static>(self, handler: H) -> Self::Output;
}

/// Calls `then` with the handler of `surface`: the one decision by the type of a surface in the tessellation.
pub(crate) fn of<W: WithHandler>(surface: &Surface, then: W) -> W::Output {
    match surface {
        Surface::Plane(_) => then.with(plane::OnPlane),
        Surface::Cylinder(cylinder) => then.with(cylinder::OnCylinder::new(cylinder)),
        Surface::Cone(cone) if cone.is_implicit() => then.with(cone::OnCone::new(cone)),
        Surface::Sphere(sphere) => then.with(sphere::OnSphere::new(sphere)),
        Surface::Torus(torus) if torus.is_implicit() => then.with(torus::OnTorus::new(torus)),
        // A cone or a torus whose distance is no distance near the whole of it (a spindle torus) is measured.
        Surface::Cone(_) | Surface::Torus(_) => then.with(measured::Measured::new(surface)),
        Surface::Nurbs(_) => then.with(nurbs::OnNurbs::new(surface)),
        Surface::Extrusion(_) => then.with(extrusion::OnExtrusion::new(surface)),
        Surface::Blend(_) => then.with(blend::OnBlend::new(surface)),
        Surface::Sweep(_) => then.with(sweep::OnSweep::new(surface)),
        Surface::Loft(_) | Surface::GuidedLoft(_) => then.with(loft::OnLoft::new(surface)),
        Surface::Offset(offset) => then.with(offset::OnOffset::new(surface, offset)),
        Surface::Straight(straight) => then.with(straight::OnStraight::new(surface, straight)),
    }
}

/// The mesh of the rectangle `uv` of `surface` at `quality` ([`super::mesh_patch`]).
pub(crate) fn patch(surface: &Surface, uv: Box2, quality: MeshQuality) -> Patch {
    struct MeshPatch<'a>(&'a Surface, Box2, MeshQuality);
    impl WithHandler for MeshPatch<'_> {
        type Output = Patch;

        fn with<H: Handler + 'static>(self, handler: H) -> Patch {
            refine::patch(self.0, handler, self.1, self.2)
        }
    }
    of(surface, MeshPatch(surface, uv, quality))
}

/// How far the side between the corners `a` and `b` misses the quality: what the handler says of it, and the part of a
/// quarter of a period it spans, around which no side reaches farther ([`PERIOD_PIECES`]): the larger of the two.
///
/// # Cost
/// As [`Handler::side_error`].
pub(crate) fn side_error<M: Meshed, H: Handler>(
    handler: &H,
    on: &M,
    quality: MeshQuality,
    a: &Corner,
    b: &Corner,
) -> f64 {
    let (pu, pv) = on.surface().periods();
    let around = |across: f64, period: Option<f64>| period.map_or(0.0, |p| across.abs() * PERIOD_PIECES as f64 / p);
    largest_exact(
        [
            handler.side_error(on, quality, a, b),
            around(b.uv.x - a.uv.x, pu),
            around(b.uv.y - a.uv.y, pv),
        ],
        0.0,
        "multiples of the quality, the largest of which is the error of the side; a tie changes nothing",
    )
}

/// What a surface is at the foot of a point of the mesh, the place of the surface under it: how far the point lies
/// from the surface there, and the normal there, turned to the side of the mesh ([`Meshed::turned`]).
///
/// The quality is judged at feet: a point of the mesh stands for the place of the surface nearest to it, wherever the
/// parameters of its corners would put it. A chord of a circle about the axis of a thin torus, on top of its tube,
/// cuts inside the circle, and its middle lies over the flank of the tube, where the normal has turned away though it
/// is the same at both ends of the chord.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Foot {
    pub(crate) distance: f64,
    pub(crate) normal: Vec3,
}

/// How far a side misses the quality whose chord lies `deviation` from the surface at its middle: the deviation over
/// the chord, and the angle between the normals at its ends over the angle, the larger of the two. The angle counts
/// only for a side longer in space than the chord: a shorter one deviates from the surface by less than the chord
/// however its normals turn, and where the normal jumps (the apex of a cone) no side however short meets the angle.
pub(crate) fn error_of_side(deviation: f64, quality: MeshQuality, a: &Corner, b: &Corner) -> f64 {
    let by_chord = deviation / quality.chord();
    if !beyond_chord(a.point.dist(b.point), quality) {
        return by_chord;
    }
    larger_exact(
        by_chord,
        a.normal.angle(b.normal) / quality.angle(),
        "multiples of the quality, the larger of which is the error of the side; a tie changes nothing",
    )
}

/// True if a triangle whose sides meet the quality meets it, with `foot` the foot of the centre of its facet: the
/// centre lies within the chord of the surface, the normal at each of its corners lies within the angle of the one at
/// the foot, and its facet, the plane through its three points facing as `on`, faces as the surface at the foot
/// within the angle.
///
/// The facet is what is drawn: a triangle whose points lie on the surface can still be tilted against it or turned
/// over where the map from (u, v) to space bends across it (a long triangle on a flat surface whose parameter lines
/// curve, which deviates nowhere from it), and then covers its neighbours.
///
/// The angle counts only for a triangle longer in space than the chord, as for a side ([`error_of_side`]), and the
/// facet only for one wider than the chord (its height over its longest side): a narrower one lies within the chord
/// of that side whichever way it faces. A facet without area faces every way.
pub(crate) fn facet_meets<M: Meshed>(on: &M, foot: Foot, quality: MeshQuality, corners: &[Corner; 3]) -> bool {
    if beyond_chord(foot.distance, quality) {
        return false;
    }
    let points = corners.map(|corner| corner.point);
    let (longest, width) = Vec3::longest_side_and_width(points);
    if !beyond_chord(longest, quality) {
        return true;
    }
    if corners
        .iter()
        .any(|corner| beyond_angle(corner.normal, foot.normal, quality))
    {
        return false;
    }
    let facet = on.turned(Vec3::area_vector(points));
    !(beyond_chord(width, quality) && beyond_angle(facet, foot.normal, quality))
}

/// The middle of the chord between two corners, in space.
pub(crate) fn chord_middle(a: &Corner, b: &Corner) -> Vec3 {
    (a.point + b.point) * 0.5
}

/// The centre of the facet of a triangle, in space.
pub(crate) fn facet_centre(corners: &[Corner; 3]) -> Vec3 {
    (corners[0].point + corners[1].point + corners[2].point) * (1.0 / 3.0)
}

/// The rows of the lattice of a face by the scales of its lay ([`Lay::scales`]), for a type whose steps are those of
/// the largest curvatures along its parameter lines: the rows run along the direction of the larger curvature, the
/// shorter step, their points the lattice step of that curvature apart and the rows √3/2 of the lattice step of the
/// other, both taken at the largest length of a unit step. None where the face has no step across the rows.
pub(crate) fn rows_by_scales(lay: &Lay, quality: MeshQuality) -> Option<Rows> {
    let scales = lay.scales();
    let curvatures = [scales.curvatures.x, scales.curvatures.y];
    let lengths = [scales.lengths.x, scales.lengths.y];
    let along = usize::from(
        pm_numerics::compare_exact(
            curvatures[1],
            curvatures[0],
            "curvatures along the two parameter lines, the larger of which the rows follow; a tie takes u",
        ) == std::cmp::Ordering::Greater,
    );
    let across = 1 - along;
    lay.steps()[across]?;
    let between_points = super::lay::lattice_step_for(curvatures[along], quality)? / lengths[along];
    let between_rows =
        super::lattice::ROW_HEIGHT * super::lay::lattice_step_for(curvatures[across], quality)? / lengths[across];
    Rows::evenly(along, lay.region(), between_rows, |_| Some(between_points))
}

/// The foot of the point `p` of the mesh of `on` on a surface with a distance in closed form: the distance, and its
/// gradient, the normal of the surface at the nearest point.
pub(crate) fn closed_foot<M: Meshed>(surface: &impl AnalyticSurface, on: &M, p: Vec3) -> Foot {
    let (distance, gradient) = surface.signed_distance(p);
    Foot {
        distance: distance.abs(),
        normal: on.turned(gradient),
    }
}

/// The side error of a face on a surface with a distance in closed form: [`error_of_side`] with the distance of the
/// middle of the chord from the surface.
pub(crate) fn closed_side_error(surface: &impl AnalyticSurface, quality: MeshQuality, a: &Corner, b: &Corner) -> f64 {
    let (distance, _) = surface.signed_distance(chord_middle(a, b));
    error_of_side(distance.abs(), quality, a, b)
}

/// True if a triangle of a face on a surface with a distance in closed form, whose sides meet the quality, meets it:
/// [`facet_meets`] at the foot of the centre of its facet.
pub(crate) fn closed_facet_meets<M: Meshed>(
    surface: &impl AnalyticSurface,
    on: &M,
    quality: MeshQuality,
    corners: &[Corner; 3],
) -> bool {
    facet_meets(on, closed_foot(surface, on, facet_centre(corners)), quality, corners)
}

/// True if the type of `surface` has a lattice: a sphere, a torus, and a surface made of one of them. Their curvature
/// is the same over a face, or nearly; on every other curved type it varies, and a lattice by its largest value puts
/// more points than the refinement alone.
pub(crate) fn has_lattice(surface: &Surface) -> bool {
    match surface {
        Surface::Sphere(_) | Surface::Torus(_) => true,
        Surface::Offset(offset) => has_lattice(offset.base()),
        Surface::Straight(straight) => has_lattice(straight.base()),
        Surface::Plane(_)
        | Surface::Cylinder(_)
        | Surface::Cone(_)
        | Surface::Nurbs(_)
        | Surface::Extrusion(_)
        | Surface::Blend(_)
        | Surface::Sweep(_)
        | Surface::Loft(_)
        | Surface::GuidedLoft(_) => false,
    }
}

#[cfg(test)]
mod tests {
    use std::f64::consts::TAU;

    use pm_geometry::{Cone, Cylinder, Frame, Sphere, Torus};
    use pm_numerics::Vec2;

    use super::*;
    use crate::tessellate::misses_quality;

    fn frame() -> Frame {
        Frame::new(Vec3::new(1.0, -2.0, 0.5), Vec3::new(0.2, 0.1, 1.0), Vec3::X).expect("not parallel")
    }

    fn quality() -> MeshQuality {
        MeshQuality::new(0.01, 0.2)
    }

    /// The quality of [`quality`] with a tenth more of both: what a judgement in closed form and the measured one may
    /// differ by. Both judge at the foot of a point of the mesh, which the closed form has exactly and the measure
    /// one step from the middle of the parameters.
    fn slack() -> MeshQuality {
        MeshQuality::new(1.1 * quality().chord(), 1.1 * quality().angle())
    }

    /// Triangles of `surface` about the places of a grid over `region`, of several sizes and shapes, as their corners.
    fn triangles(surface: &Surface, region: Box2) -> Vec<[Corner; 3]> {
        let shapes = [
            [(0.0, 0.0), (1.0, 0.0), (0.5, 0.9)],
            [(0.0, 0.0), (1.0, 0.2), (0.1, 1.0)],
            [(0.0, 0.0), (1.0, 0.0), (0.5, 0.2)],
            [(0.0, 0.0), (0.2, 0.0), (0.1, 1.0)],
        ];
        let mut all = Vec::new();
        for i in 0..5 {
            for j in 0..5 {
                let at = region.min
                    + Vec2::new(
                        (region.max.x - region.min.x) * (0.1 + 0.2 * f64::from(i)),
                        (region.max.y - region.min.y) * (0.1 + 0.2 * f64::from(j)),
                    );
                for size in [0.02, 0.05, 0.1, 0.2, 0.4, 0.8] {
                    for shape in shapes {
                        all.push(shape.map(|(x, y)| Corner::at(surface, at + Vec2::new(x, y) * size)));
                    }
                }
            }
        }
        all
    }

    /// What a handler says of a triangle at a quality: whether each of its sides meets it, and whether the triangle
    /// does once they do.
    fn judged<H: Handler>(handler: &H, on: &Surface, quality: MeshQuality, corners: &[Corner; 3]) -> ([bool; 3], bool) {
        let sides = [0, 1, 2].map(|i| {
            !misses_quality(side_error(
                handler,
                on,
                quality,
                &corners[(i + 1) % 3],
                &corners[(i + 2) % 3],
            ))
        });
        (sides, handler.triangle_meets(on, quality, corners))
    }

    /// Checks a handler with a closed form against the measured quality over a sweep of triangles: a side and a
    /// triangle it accepts meet the measured quality with a tenth to spare, and it accepts those that meet the
    /// measured quality by a tenth.
    fn check_against_measured<H: Handler>(handler: H, surface: Surface, region: Box2) {
        let measure = measured::Measured::new(&surface);
        let (mut accepted, mut refused) = (0, 0);
        for corners in triangles(&surface, region) {
            let (closed_sides, closed_triangle) = judged(&handler, &surface, quality(), &corners);
            let (loose_sides, loose_triangle) = judged(&measure, &surface, slack(), &corners);
            for i in 0..3 {
                assert!(
                    !closed_sides[i] || loose_sides[i],
                    "a side the closed form accepts misses the measured quality: {corners:?}"
                );
            }
            let closed = closed_sides.iter().all(|&s| s) && closed_triangle;
            if closed {
                assert!(
                    loose_triangle,
                    "a triangle the closed form accepts misses the measured quality: {corners:?}"
                );
                accepted += 1;
            } else {
                refused += 1;
            }
            // The other way round: what the measured quality accepts at a tenth less, the closed form accepts.
            let strict = MeshQuality::new(quality().chord() / 1.1, quality().angle() / 1.1);
            let (strict_sides, strict_triangle) = judged(&measure, &surface, strict, &corners);
            if strict_sides.iter().all(|&s| s) && strict_triangle {
                assert!(
                    closed,
                    "the closed form refuses a triangle well within the measured quality: {corners:?}"
                );
            }
        }
        assert!(
            accepted > 20 && refused > 20,
            "both kinds are among them: {accepted} and {refused}"
        );
    }

    #[test]
    fn the_closed_form_of_a_cylinder_judges_as_the_measured_quality() {
        let cylinder = Cylinder::new(frame(), 2.0);
        check_against_measured(
            cylinder::OnCylinder::new(&cylinder),
            Surface::Cylinder(cylinder),
            Box2::new(Vec2::new(0.0, -1.0), Vec2::new(TAU - 1.0, 4.0)),
        );
    }

    #[test]
    fn the_closed_form_of_a_cone_judges_as_the_measured_quality() {
        let cone = Cone::new(frame(), 1.0, 0.5);
        check_against_measured(
            cone::OnCone::new(&cone),
            Surface::Cone(cone),
            Box2::new(Vec2::new(0.0, 0.0), Vec2::new(TAU - 1.0, 5.0)),
        );
    }

    #[test]
    fn the_closed_form_of_a_sphere_judges_as_the_measured_quality() {
        let sphere = Sphere::new(frame(), 3.0);
        check_against_measured(
            sphere::OnSphere::new(&sphere),
            Surface::Sphere(sphere),
            Box2::new(Vec2::new(0.0, -1.2), Vec2::new(TAU - 1.0, 0.6)),
        );
    }

    #[test]
    fn the_closed_form_of_a_torus_judges_as_the_measured_quality() {
        let torus = Torus::new(frame(), 5.0, 1.5);
        check_against_measured(
            torus::OnTorus::new(&torus),
            Surface::Torus(torus),
            Box2::new(Vec2::new(0.0, 0.0), Vec2::new(TAU - 1.0, TAU - 1.0)),
        );
    }

    #[test]
    fn a_chord_between_two_samples_of_a_lane_follows_the_lane_where_the_surface_over_it_stays_by_the_side() {
        // A quarter turn along a parallel near the pole of a sphere. The chart segment maps to the arc
        // of that parallel, which bulges beyond the chord of the quality.
        let sphere = Sphere::new(frame(), 3.0);
        let surface = Surface::Sphere(sphere);
        let handler = sphere::OnSphere::new(&sphere);
        let lay = Lay::new(
            &surface,
            Box2::new(Vec2::new(0.0, 0.0), Vec2::new(TAU, 1.5)),
            quality(),
            [true, false],
        );
        let near_pole = |u: f64| Corner::at(&surface, Vec2::new(u, 1.45));
        let follows =
            |turn| handler.chord_follows_lane(&surface, &lay, quality(), &near_pole(0.2), &near_pole(0.2 + turn));
        assert!(!follows(TAU / 4.0));
        // A hundredth of a turn apart the arc lies within the chord of the side.
        assert!(follows(TAU / 100.0));
        // The chart of a plane maps a segment to the segment in space, however long.
        let plane = Surface::Plane(pm_geometry::Plane::new(frame()));
        let lay = Lay::new(
            &plane,
            Box2::new(Vec2::ZERO, Vec2::new(1000.0, 2000.0)),
            quality(),
            [false; 2],
        );
        let far = |x: f64| Corner::at(&plane, Vec2::new(x, 2.0 * x));
        assert!(plane::OnPlane.chord_follows_lane(&plane, &lay, quality(), &far(0.0), &far(1000.0)));
    }

    #[test]
    fn a_lane_straight_in_parameters_and_in_space_can_bend_in_the_chart() {
        use std::sync::Arc;

        use pm_geometry::{KnotVector, NurbsSurface};

        // S(u,v) = (u, (1 + u)(v − u), 0). The diagonal v = u is a line along x. The chart stretches its
        // parameter directions at different rates, so the middle of its chord lies off that line.
        let u = Arc::new(KnotVector::clamped_uniform(2, 1).expect("one quadratic span"));
        let v = Arc::new(KnotVector::clamped_uniform(1, 1).expect("one linear span"));
        let points = vec![
            Vec3::ZERO,
            Vec3::Y,
            Vec3::new(0.5, -0.5, 0.0),
            Vec3::new(0.5, 1.0, 0.0),
            Vec3::new(1.0, -2.0, 0.0),
            Vec3::X,
        ];
        let patch = NurbsSurface::new(u, v, points, Vec::new()).expect("the Jacobian is 1 + u");
        let surface = Surface::Nurbs(Arc::new(patch));
        let handler = nurbs::OnNurbs::new(&surface);
        let region = Box2::new(Vec2::ZERO, Vec2::new(1.0, 1.0));
        let lay = Lay::new(&surface, region, quality(), [false; 2]);
        let a = Corner::at(&surface, region.min);
        let b = Corner::at(&surface, region.max);
        assert_eq!(surface.eval(0.5, 0.5), Vec3::X * 0.5);
        assert!(!misses_quality(side_error(&handler, &surface, quality(), &a, &b)));
        assert!(!handler.chord_follows_lane(&surface, &lay, quality(), &a, &b));
        // A line of constant u runs straight in all three spaces.
        let c = Corner::at(&surface, Vec2::new(0.0, 1.0));
        assert!(handler.chord_follows_lane(&surface, &lay, quality(), &a, &c));
    }

    #[test]
    fn a_side_that_spans_more_than_a_quarter_of_a_period_misses_the_quality_whatever_the_chord() {
        let cylinder = Cylinder::new(frame(), 2.0);
        let surface = Surface::Cylinder(cylinder);
        let handler = cylinder::OnCylinder::new(&cylinder);
        // A chord that every side of the cylinder meets: the deviation of a side is at most the radius.
        let coarse = MeshQuality::new(10.0, 10.0);
        let side = |span: f64| {
            let (a, b) = (
                Corner::at(&surface, Vec2::new(0.3, 0.0)),
                Corner::at(&surface, Vec2::new(0.3 + span, 1.0)),
            );
            side_error(&handler, &surface, coarse, &a, &b)
        };
        assert!(!misses_quality(side(TAU / 4.0 - 0.01)));
        assert!(misses_quality(side(TAU / 4.0 + 0.01)));
        assert!(
            misses_quality(side(TAU)),
            "a side around the whole period has no length in space"
        );
        // Along the axis, which does not close, a side may be as long as it likes.
        let along = side_error(
            &handler,
            &surface,
            coarse,
            &Corner::at(&surface, Vec2::new(0.3, 0.0)),
            &Corner::at(&surface, Vec2::new(0.3, 1000.0)),
        );
        assert!(!misses_quality(along));
    }

    #[test]
    fn every_type_of_surface_has_its_handler_and_only_a_sphere_and_a_torus_a_lattice() {
        assert!(has_lattice(&Surface::Sphere(Sphere::new(frame(), 1.0))));
        assert!(has_lattice(&Surface::Torus(Torus::new(frame(), 3.0, 1.0))));
        assert!(!has_lattice(&Surface::Cylinder(Cylinder::new(frame(), 1.0))));
        assert!(!has_lattice(&Surface::Cone(Cone::new(frame(), 1.0, 0.5))));
        // A rectangle of each analytic type meshes with the handler of its type.
        for surface in [
            Surface::Cylinder(Cylinder::new(frame(), 2.0)),
            Surface::Cone(Cone::new(frame(), 1.0, 0.5)),
            Surface::Sphere(Sphere::new(frame(), 3.0)),
            Surface::Torus(Torus::new(frame(), 5.0, 1.5)),
            // A spindle torus has no distance in closed form and is measured.
            Surface::Torus(Torus::new(frame(), 1.0, 1.5)),
        ] {
            let mesh = patch(&surface, Box2::new(Vec2::new(0.2, 0.3), Vec2::new(1.4, 1.1)), quality());
            assert!(mesh.triangles.len() >= 6, "{surface}");
            for triangle in mesh.triangles.chunks(3) {
                let centre = triangle
                    .iter()
                    .fold(Vec3::ZERO, |sum, &k| sum + mesh.points[k as usize])
                    * (1.0 / 3.0);
                let near = mesh.points.iter().map(|p| p.dist(centre)).fold(f64::INFINITY, f64::min);
                assert!(near < 1.0, "{surface}: a triangle far larger than its surface bends");
            }
        }
    }
}
