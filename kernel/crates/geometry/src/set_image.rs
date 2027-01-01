//! The image of a surface under a similarity, taken as a set ([`Surface::set_image`]): the surface of the same kind
//! built from the images of the elements that define it (a point and a normal, an axis and a radius), with the
//! parameters of the surface it came from. What the similarity does beyond that slides the surface along itself (a
//! shift in a plane, a turn of a cylinder about its axis) and moves no point of the image; so a face on the surface
//! moves by what the similarity does to its surface, and not at all where the surface stays where it is.

use std::sync::Arc;

use pm_numerics::{Transform, Vec2, Vec3, largest_exact};

use crate::cylinder::Cylinder;
use crate::eval::{CurveEval, SurfaceEval};
use crate::extrusion::ExtrusionSurface;
use crate::frame::Frame;
use crate::plane::Plane;
use crate::sphere::Sphere;
use crate::surface::Surface;
use crate::torus::Torus;

/// The image of a surface under a similarity as a set ([`Surface::set_image`]).
///
/// Invariant: `surface` is the image of the surface under `motion`, moved along its normals by at most `growth`. Its
/// point (u, v) is that of the point (u, v) of the surface, on an extrusion under a scaling but for a slide along the
/// direction. Established by [`Surface::set_image`].
///
/// # Cost
/// A surface by value, a transform (96 bytes) and a length.
#[derive(Clone, Debug, PartialEq)]
pub struct SetImage {
    /// The image, of the kind of the surface, with its parameters.
    pub surface: Surface,
    /// The motion that carries the surface to the image: rigid for a kind with a frame of its own (a plane, a cylinder,
    /// a cone, a sphere, a torus), for an extrusion the similarity without its slide along the direction, the
    /// similarity itself for every other kind.
    pub motion: Transform,
    /// The largest change of a radius of the surface, in mm, at least 0: how far a point of the surface under `motion`
    /// lies from the image, at most.
    pub growth: f64,
}

impl SetImage {
    /// An upper bound of how far a point of the surface that lies in the convex hull of `points` is from the image: the
    /// largest distance `motion` moves one of them, plus `growth`. A motion p ↦ M p + t moves p by (M − I) p + t, whose
    /// length is convex in p, so its largest value over a convex hull is taken at a corner.
    ///
    /// # Preconditions
    /// `points` is not empty.
    ///
    /// # Cost
    /// One point under the motion per point.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Frame, Plane, Surface};
    /// use pm_numerics::{Transform, Vec2, Vec3};
    ///
    /// let ground = Surface::Plane(Plane::new(Frame::WORLD));
    /// // A shift in the plane slides it along itself: no point of the image moves.
    /// let slid = ground.set_image(&Transform::from_translation(Vec3::new(3.0, 4.0, 0.0)), Vec2::ZERO).expect("a plane");
    /// assert_eq!(slid.reach(&[Vec3::ZERO, Vec3::new(10.0, 10.0, 0.0)]), 0.0);
    /// // A shift along the normal moves every point by its length.
    /// let raised = ground.set_image(&Transform::from_translation(Vec3::new(3.0, 4.0, 2.0)), Vec2::ZERO).expect("a plane");
    /// assert!((raised.reach(&[Vec3::ZERO, Vec3::new(10.0, 10.0, 0.0)]) - 2.0).abs() < 1e-12);
    /// ```
    pub fn reach(&self, points: &[Vec3]) -> f64 {
        assert!(
            !points.is_empty(),
            "the reach of an image is asked over at least one point"
        );
        let moved = largest_exact(
            points.iter().map(|&point| self.motion.apply_point(point).dist(point)),
            0.0,
            "distances of points from their images, the largest of which bounds them all: a tie changes nothing",
        );
        moved + self.growth
    }
}

impl Surface {
    /// The image of the surface under the similarity `by`, taken as a set, for a face about the place `at`.
    ///
    /// Each kind in the table is defined by a few elements, and its image is the kind built from their images, with
    /// the parameters of the surface: the place (u, v) of the image is where the place (u, v) of the surface goes.
    /// The frame of the image is the frame of the surface carried by a rigid motion: the smallest turn that takes the
    /// direction of the surface to its image, about the point at `at`, then the shift that takes the elements onto
    /// their images, less its part along the directions in which the image slides along itself.
    ///
    /// | Kind | Elements and their images | Slides along itself |
    /// |---|---|---|
    /// | plane | a point, the normal | every shift in it, the turn about its normal, a scaling about a point of it |
    /// | cylinder | the axis, the radius times the factor | the shift along the axis, the turn about it |
    /// | cone | the apex, the direction of the axis; the half angle stays | the turn about the axis, a scaling about the apex |
    /// | sphere | the centre, the radius times the factor | every turn about the centre |
    /// | torus | the centre, the direction of the axis, both radii times the factor | the turn about the axis |
    /// | extrusion | the section curve, the direction | the shift along the direction, the scaling along it |
    /// | every other kind | [`SurfaceEval::similar`], no slide known | – |
    ///
    /// An extrusion has no frame: its section goes with `by`, and with it back along the direction by as much as `by`
    /// moves the point at `at` along it.
    ///
    /// # Parameters
    /// - `by`: the similarity; no reflection.
    /// - `at`: the place of the surface about which its direction is turned, e.g. an inner point of the face.
    ///
    /// # Returns
    /// The image with the motion that carries the surface and the growth of the radii ([`SetImage`]). None where `by`
    /// scales and the parameter of the section of an extrusion, or a parameter of a kind outside the table, is a
    /// length, so that the image has other parameters, and where the image is no surface of a kind
    /// ([`SurfaceEval::similar`]).
    ///
    /// # Preconditions
    /// `by` is no reflection; `at` lies in the domain of the surface.
    ///
    /// # Cost
    /// O(1) for the kinds with a frame of their own; that of [`SurfaceEval::similar`] otherwise.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Cylinder, Frame, Surface};
    /// use pm_numerics::{Transform, Vec2, Vec3};
    ///
    /// let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    /// let wall = Surface::Cylinder(Cylinder::new(frame, 5.0));
    /// // Scaled to twice its size about a point of its axis: the radius doubles, the frame stays, and the scaling
    /// // along the axis slides the cylinder along itself.
    /// let grown = wall.set_image(&Transform::from_scale_about(Vec3::new(0.0, 0.0, 7.0), 2.0), Vec2::ZERO).expect("it");
    /// assert_eq!(grown.surface, Surface::Cylinder(Cylinder::new(frame, 10.0)));
    /// assert_eq!((grown.motion, grown.growth), (Transform::IDENTITY, 5.0));
    /// ```
    pub fn set_image(&self, by: &Transform, at: Vec2) -> Option<SetImage> {
        assert!(
            !by.is_mirror(),
            "the image of a surface as a set is taken under no reflection"
        );
        let factor = by.length_factor();
        let about = self.eval(at.x, at.y);
        // The frame turned by the smallest turn that takes its axis to the image of the axis, about the place.
        let turned =
            |frame: &Frame| Transform::from_turn_between(about, frame.z(), by.apply_direction(frame.z()), None);
        // The shift that takes the point `from`, carried by `turn`, onto the image of `from`.
        let onto = |turn: &Transform, from: Vec3| by.apply_point(from) - turn.apply_point(from);
        let image = match self {
            Surface::Plane(plane) => {
                let turn = turned(plane.frame());
                let normal = by.apply_direction(plane.frame().z());
                let shift = onto(&turn, plane.frame().origin());
                let motion = turn.then(&Transform::from_translation(normal * shift.dot(normal)));
                SetImage {
                    surface: Surface::Plane(Plane::new(plane.frame().transformed(&motion))),
                    motion,
                    growth: 0.0,
                }
            }
            Surface::Cylinder(cylinder) => {
                let turn = turned(cylinder.frame());
                let axis = by.apply_direction(cylinder.frame().z());
                let shift = onto(&turn, cylinder.frame().origin());
                let motion = turn.then(&Transform::from_translation(shift - axis * shift.dot(axis)));
                let radius = cylinder.radius() * factor;
                SetImage {
                    surface: Surface::Cylinder(Cylinder::new(cylinder.frame().transformed(&motion), radius)),
                    motion,
                    growth: (radius - cylinder.radius()).abs(),
                }
            }
            Surface::Cone(cone) => {
                let turn = turned(cone.frame());
                let motion = turn.then(&Transform::from_translation(onto(&turn, cone.apex())));
                SetImage {
                    surface: self.transformed(&motion),
                    motion,
                    growth: 0.0,
                }
            }
            Surface::Sphere(sphere) => {
                let motion = Transform::from_translation(onto(&Transform::IDENTITY, sphere.frame().origin()));
                let radius = sphere.radius() * factor;
                SetImage {
                    surface: Surface::Sphere(Sphere::new(sphere.frame().transformed(&motion), radius)),
                    motion,
                    growth: (radius - sphere.radius()).abs(),
                }
            }
            Surface::Torus(torus) => {
                let turn = turned(torus.frame());
                let motion = turn.then(&Transform::from_translation(onto(&turn, torus.frame().origin())));
                let (major, minor) = (torus.major() * factor, torus.minor() * factor);
                SetImage {
                    surface: Surface::Torus(Torus::new(torus.frame().transformed(&motion), major, minor)),
                    motion,
                    growth: (major - torus.major()).abs() + (minor - torus.minor()).abs(),
                }
            }
            Surface::Extrusion(extrusion) => {
                if !by.is_rigid() && extrusion.profile().parameter_is_length() {
                    return None;
                }
                let direction = by.apply_direction(extrusion.direction());
                let slide = (by.apply_point(about) - about).dot(direction);
                let motion = by.then(&Transform::from_translation(-direction * slide));
                // The parameter along the direction is a length and stays, where `by` multiplies the way from the
                // section to the place: the section moves by the difference, and the place lies where `motion` takes
                // it.
                let ahead = Transform::from_translation(direction * ((factor - 1.0) * at.y));
                let section = extrusion.profile().similar(&motion.then(&ahead))?;
                SetImage {
                    surface: Surface::Extrusion(Arc::new(ExtrusionSurface::new(section, direction))),
                    motion,
                    growth: 0.0,
                }
            }
            Surface::Nurbs(_)
            | Surface::Subd(_)
            | Surface::Blend(_)
            | Surface::Sweep(_)
            | Surface::Loft(_)
            | Surface::GuidedLoft(_)
            | Surface::Offset(_) => {
                let keeps_parameters = by.is_rigid() || self.parameters_are_lengths() == [false, false];
                if !keeps_parameters {
                    return None;
                }
                SetImage {
                    surface: self.similar(by)?,
                    motion: *by,
                    growth: 0.0,
                }
            }
        };
        Some(image)
    }
}

#[cfg(test)]
mod tests {
    use std::f64::consts::FRAC_PI_2;

    use super::*;
    use crate::cone::Cone;
    use crate::curve::Curve;
    use crate::ellipse::Ellipse;
    use crate::eval::AnalyticSurface;
    use crate::line::Line;
    use crate::offset_surface::OffsetSurface;

    /// A motion with every part: a turn about a skew axis through a point, a scaling about another and a shift.
    fn motion() -> Transform {
        Transform::from_rotation_about(Vec3::new(1.0, -2.0, 0.5), Vec3::new(1.0, 2.0, -1.0), 0.7)
            .then(&Transform::from_scale_about(Vec3::new(-3.0, 1.0, 2.0), 1.5))
            .then(&Transform::from_translation(Vec3::new(4.0, -1.0, 2.5)))
    }

    /// A frame that lies along no axis of the world.
    fn skew() -> Frame {
        Frame::new(
            Vec3::new(2.0, 1.0, -1.0),
            Vec3::new(1.0, 1.0, 2.0),
            Vec3::new(1.0, 0.0, 0.0),
        )
        .expect("a frame")
    }

    /// The places of a surface the tests look at.
    const PLACES: [(f64, f64); 5] = [(0.3, 0.4), (1.1, -2.0), (2.5, 3.0), (4.0, 0.7), (5.9, -0.9)];

    /// How far the point `p` lies from the analytic surface `surface`.
    fn distance(surface: &Surface, p: Vec3) -> f64 {
        let (distance, _) = match surface {
            Surface::Plane(s) => s.signed_distance(p),
            Surface::Cylinder(s) => s.signed_distance(p),
            Surface::Cone(s) => s.signed_distance(p),
            Surface::Sphere(s) => s.signed_distance(p),
            Surface::Torus(s) => s.signed_distance(p),
            _ => panic!("the distance is asked of an analytic surface"),
        };
        distance.abs()
    }

    /// How far the image under `by` of the point of `surface` at each place lies from `image`, at most.
    fn off_the_image(surface: &Surface, image: &Surface, by: &Transform) -> f64 {
        PLACES
            .iter()
            .map(|&(u, v)| distance(image, by.apply_point(surface.eval(u, v))))
            .fold(0.0, f64::max)
    }

    /// How far the place (u, v) of `image` lies from where its motion and its growth allow, at most.
    fn off_the_bound(surface: &Surface, image: &SetImage) -> f64 {
        PLACES
            .iter()
            .map(|&(u, v)| {
                let carried = image.motion.apply_point(surface.eval(u, v));
                (image.surface.eval(u, v).dist(carried) - image.growth).max(0.0)
            })
            .fold(0.0, f64::max)
    }

    fn analytic() -> Vec<Surface> {
        vec![
            Surface::Plane(Plane::new(skew())),
            Surface::Cylinder(Cylinder::new(skew(), 3.0)),
            Surface::Cone(Cone::new(skew(), 2.0, 0.4)),
            Surface::Sphere(Sphere::new(skew(), 4.0)),
            Surface::Torus(Torus::new(skew(), 6.0, 1.5)),
        ]
    }

    #[test]
    fn the_image_of_each_kind_holds_the_image_of_every_point_with_the_parameters_kept() {
        let by = motion();
        for surface in analytic() {
            let image = surface
                .set_image(&by, Vec2::new(0.3, 0.4))
                .expect("a kind of the table");
            assert!(off_the_image(&surface, &image.surface, &by) < 1e-9, "{surface:?}");
            assert!(off_the_bound(&surface, &image) < 1e-9, "{surface:?}");
            assert!(image.motion.is_rigid(), "{surface:?}");
        }
    }

    #[test]
    fn a_motion_that_slides_a_surface_along_itself_moves_no_point_of_it() {
        let frame = skew();
        let (o, x, z) = (frame.origin(), frame.x(), frame.z());
        let slides = [
            // A plane: a shift in it, a turn about its normal, a scaling about a point of it.
            (
                Surface::Plane(Plane::new(frame)),
                Transform::from_translation(x * 3.0)
                    .then(&Transform::from_rotation_about(o + x, z, 0.8))
                    .then(&Transform::from_scale_about(o + frame.y() * 2.0, 3.0)),
            ),
            // A cylinder: a shift along its axis and a turn about it.
            (
                Surface::Cylinder(Cylinder::new(frame, 3.0)),
                Transform::from_translation(z * 5.0).then(&Transform::from_rotation_about(o, z, 1.3)),
            ),
            // A cone: a turn about its axis and a scaling about its apex.
            (
                Surface::Cone(Cone::new(frame, 2.0, 0.4)),
                Transform::from_rotation_about(o, z, 2.1)
                    .then(&Transform::from_scale_about(Cone::new(frame, 2.0, 0.4).apex(), 0.5)),
            ),
            // A sphere: a turn about any axis through its centre.
            (
                Surface::Sphere(Sphere::new(frame, 4.0)),
                Transform::from_rotation_about(o, Vec3::new(0.3, -1.0, 0.2), 1.9),
            ),
            // A torus: a turn about its axis.
            (
                Surface::Torus(Torus::new(frame, 6.0, 1.5)),
                Transform::from_rotation_about(o, z, 0.6),
            ),
        ];
        let corners = [o, o + x * 20.0, o + z * 20.0, o - frame.y() * 20.0];
        for (surface, by) in slides {
            let image = surface
                .set_image(&by, Vec2::new(0.3, 0.4))
                .expect("a kind of the table");
            assert!(image.reach(&corners) < 1e-9, "{surface:?}: {}", image.reach(&corners));
            assert!(off_the_bound(&surface, &image) < 1e-9, "{surface:?}");
        }
    }

    #[test]
    fn a_plane_is_turned_about_the_place_and_shifted_along_its_normal_only() {
        let plane = Surface::Plane(Plane::new(Frame::WORLD));
        // A quarter turn about the x axis through the place (2, 3): the image is the plane y = 3, and the place stays.
        let by = Transform::from_rotation_about(Vec3::new(2.0, 3.0, 0.0), Vec3::X, FRAC_PI_2);
        let image = plane.set_image(&by, Vec2::new(2.0, 3.0)).expect("a plane");
        assert!(image.surface.eval(2.0, 3.0).dist(Vec3::new(2.0, 3.0, 0.0)) < 1e-12);
        assert!(image.surface.normal(0.0, 0.0).dist(-Vec3::Y) < 1e-12);
        // A shift askew: only its part along the normal moves the plane.
        let by = Transform::from_translation(Vec3::new(5.0, -4.0, 2.0));
        let image = plane.set_image(&by, Vec2::new(2.0, 3.0)).expect("a plane");
        assert!(image.surface.eval(2.0, 3.0).dist(Vec3::new(2.0, 3.0, 2.0)) < 1e-12);
    }

    #[test]
    fn a_cylinder_shifted_across_its_axis_moves_and_scaled_about_a_point_off_its_axis_grows_and_moves() {
        let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame");
        let wall = Surface::Cylinder(Cylinder::new(frame, 5.0));
        let image = wall
            .set_image(&Transform::from_translation(Vec3::new(1.0, 2.0, 3.0)), Vec2::ZERO)
            .expect("a cylinder");
        let Surface::Cylinder(moved) = &image.surface else {
            panic!("a cylinder stays a cylinder");
        };
        assert!(moved.frame().origin().dist(Vec3::new(1.0, 2.0, 0.0)) < 1e-12);
        assert_eq!((moved.radius(), image.growth), (5.0, 0.0));
        // Scaled by 2 about the point (5, 0, 4) of the wall: that point stays on the wall, the axis moves to x = −5.
        let image = wall
            .set_image(&Transform::from_scale_about(Vec3::new(5.0, 0.0, 4.0), 2.0), Vec2::ZERO)
            .expect("a cylinder");
        let Surface::Cylinder(grown) = &image.surface else {
            panic!("a cylinder stays a cylinder");
        };
        assert!(grown.frame().origin().dist(Vec3::new(-5.0, 0.0, 0.0)) < 1e-12);
        assert_eq!((grown.radius(), image.growth), (10.0, 5.0));
    }

    /// The extrusion of an ellipse askew to its direction.
    fn oval() -> Surface {
        let section = Curve::Ellipse(Ellipse::new(skew(), 4.0, 2.0));
        let direction = Vec3::new(0.2, 1.0, 1.5).normalized().expect("not zero");
        Surface::Extrusion(Arc::new(ExtrusionSurface::new(section, direction)))
    }

    #[test]
    fn an_extrusion_goes_with_its_section_and_slides_along_its_direction_only() {
        let (oval, at) = (oval(), Vec2::new(0.3, 0.4));
        let rigid = Transform::from_rotation_about(Vec3::new(1.0, -2.0, 0.5), Vec3::new(1.0, 2.0, -1.0), 0.7);
        for by in [rigid, motion()] {
            let image = oval
                .set_image(&by, at)
                .expect("the parameter of an ellipse is an angle");
            let Surface::Extrusion(moved) = &image.surface else {
                panic!("an extrusion stays an extrusion");
            };
            let along = moved.direction();
            // Every place goes with the motion, and where it scales slides along the direction beside `at`.
            for (u, v) in PLACES {
                let slide = image.surface.eval(u, v) - image.motion.apply_point(oval.eval(u, v));
                let expected = along * ((1.0 - by.length_factor()) * (v - at.y));
                assert!(slide.dist(expected) < 1e-9, "{u}, {v}");
                // The motion itself differs from the similarity by one shift along the direction.
                let off = by.apply_point(oval.eval(u, v)) - image.motion.apply_point(oval.eval(u, v));
                assert!(off.cross(along).length() < 1e-9, "{u}, {v}");
            }
            // The place at `at` moves across the direction only.
            let moved = image.surface.eval(at.x, at.y) - oval.eval(at.x, at.y);
            assert!(moved.dot(along).abs() < 1e-9);
        }
        // A shift along the direction moves nothing, one askew only by its part across it.
        let Surface::Extrusion(extrusion) = &oval else {
            unreachable!("an extrusion as built");
        };
        let along = extrusion.direction();
        let slid = oval
            .set_image(&Transform::from_translation(along * 5.0), at)
            .expect("rigid");
        assert!(slid.reach(&[Vec3::ZERO, Vec3::X * 20.0]) < 1e-12);
        let across = along.cross(Vec3::X).normalized().expect("not parallel");
        let by = Transform::from_translation(along * 5.0 + across * 2.0);
        let shifted = oval.set_image(&by, at).expect("rigid");
        assert!((shifted.reach(&[Vec3::ZERO]) - 2.0).abs() < 1e-12);
    }

    #[test]
    fn an_extrusion_of_a_curve_whose_parameter_is_a_length_has_no_image_under_a_scaling() {
        let line = Curve::Line(Line::new(Vec3::ZERO, Vec3::X));
        let wall = Surface::Extrusion(Arc::new(ExtrusionSurface::new(line, Vec3::Z)));
        assert!(wall.set_image(&Transform::from_scale(2.0), Vec2::ZERO).is_none());
        assert!(
            wall.set_image(&Transform::from_translation(Vec3::Y), Vec2::ZERO)
                .is_some()
        );
    }

    #[test]
    fn another_kind_moves_rigidly_with_its_parameters_and_has_no_image_where_a_scaling_changes_them() {
        // The offset of an extrusion has the length along its direction for a parameter.
        let shell = Surface::Offset(Arc::new(
            OffsetSurface::on(oval(), 0.5).expect("an extrusion carries an offset"),
        ));
        let rigid = Transform::from_rotation_about(Vec3::new(1.0, -2.0, 0.5), Vec3::new(1.0, 2.0, -1.0), 0.7);
        let image = shell
            .set_image(&rigid, Vec2::new(0.3, 0.4))
            .expect("a rigid motion keeps the parameters");
        assert_eq!(image.motion, rigid);
        for (u, v) in PLACES {
            assert!(image.surface.eval(u, v).dist(rigid.apply_point(shell.eval(u, v))) < 1e-9);
        }
        assert!(
            shell
                .set_image(&Transform::from_scale(2.0), Vec2::new(0.3, 0.4))
                .is_none()
        );
    }
}
