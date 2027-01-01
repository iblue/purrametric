//! What becomes of a face in a skin: its image under a local operation ([`FaceImage`]), the points of a base surface at
//! a distance along its normals, with the way its parameters go there ([`Carry`]).

use pm_face_algorithms::prelude::*;
use pm_geometric_algorithms::prelude::*;
use pm_geometry::{Frame2, NormalSide, PCurve, Surface};
use pm_numerics::{ANGULAR_RESOLUTION, Box2, Vec2, compare_exact, equal_exact, same_parameter};
use pm_oriented_geometry::prelude::*;
use pm_topology::{FaceRef, Facing, LaneRef};
use std::cmp::Ordering;

use super::kind::PlaceImages;
use super::moving::Moving;
use super::needed::whole_domain;

/// The image of a face under a local operation ([`crate::OperationsWorld::offset_solid`]): the point S(u, v) of its
/// surface S goes to S′(μ(u, v)) + d · n′(μ(u, v)), with S′ the base surface, μ a map of the parameter plane, d the
/// distance and n′ the normal of S′ on the side the face faces. μ keeps the axes of the plane or exchanges them, gives
/// each a sense and adds a shift: an isometry that maps lines along an axis onto lines along an axis, so that a curve
/// of the face in the parameter plane goes to a curve of the same kind with the same parameter
/// ([`PCurve::affine_image`]).
///
/// | Image | S′ | μ | d |
/// |---|---|---|---|
/// | the identity ([`FaceImage::identity`]) | S | the identity | 0 |
/// | an offset ([`FaceImage::offset`]) | S | the identity | d |
/// | onto another surface ([`FaceImage::onto`]): a drafted face | given | given | 0 |
/// | onto the surface of the face moved ([`FaceImage::moved`]): a face moved by a similarity | given | the identity | 0 |
/// | any of them at a distance ([`FaceImage::at_distance`]) | as it was | as it was | d |
///
/// The image of the face on S′ faces the side the face faces on S where μ keeps the sense of the plane, the other
/// side where μ mirrors it: S′ ∘ μ has the orientation of S. Any image may stand on steps ([`FaceImage::on_steps`]):
/// it moves the face as it is, and decides what happens at the edges to the faces at rest.
///
/// Invariant: the axes of μ lie along the axes of the parameter plane, established by [`FaceImage::onto`]; d is
/// finite, established by [`FaceImage::offset`]. That S′ is regular over what the face needs of it is established by
/// the plan of the skin, which fails with [`super::SkinError::SurfaceEnds`] otherwise.
///
/// # Cost
/// A surface by value (an analytic one, at most about 120 bytes, or an `Arc` to a procedural one), a [`Frame2`] (48
/// bytes) and a distance.
#[derive(Clone, Debug)]
pub struct FaceImage {
    /// S′; none for the surface of the face itself.
    pub(super) base: Option<Surface>,
    /// μ.
    pub(super) carry: Carry,
    /// d, along the normal of S′ on the side the face faces.
    pub(super) distance: f64,
    /// Whether S′ is the surface of the face under a similarity, with its parameters ([`FaceImage::moved`]): then it
    /// is regular wherever the surface of the face is.
    pub(super) similar: bool,
    /// Whether the face stands on steps at its edges to the faces at rest ([`FaceImage::on_steps`]).
    pub(super) on_steps: bool,
}

impl FaceImage {
    /// The identity: the face stays where it is.
    ///
    /// # Examples
    /// ```
    /// use pm_operations::FaceImage;
    ///
    /// assert!(FaceImage::identity().is_identity());
    /// assert_eq!(FaceImage::identity().distance(), 0.0);
    /// ```
    pub fn identity() -> FaceImage {
        FaceImage::offset(0.0)
    }

    /// The offset by `distance`: every point of the face moved along the normal of the face by it, on its own surface
    /// with its own parameters.
    ///
    /// # Parameters
    /// - `distance`: how far, in mm, positive towards the side the face faces; 0 is the identity.
    ///
    /// # Preconditions
    /// `distance` is finite.
    ///
    /// # Examples
    /// ```
    /// use pm_operations::FaceImage;
    ///
    /// let image = FaceImage::offset(2.5);
    /// assert!(!image.is_identity() && image.base().is_none());
    /// assert_eq!(image.distance(), 2.5);
    /// assert!(FaceImage::offset(0.0).is_identity());
    /// ```
    pub fn offset(distance: f64) -> FaceImage {
        assert!(
            distance.is_finite(),
            "a face is offset by a finite distance, got {distance}"
        );
        FaceImage {
            base: None,
            carry: Carry::IDENTITY,
            distance,
            similar: false,
            on_steps: false,
        }
    }

    /// The image on the surface `surface` with the parameters `map` (μ): the point S(u, v) of the face goes to
    /// `surface`(`map`.global((u, v))), at the distance 0.
    ///
    /// # Parameters
    /// - `surface`: S′, the surface the face lies on afterwards.
    /// - `map`: μ, from the parameters of the surface of the face to those of S′.
    ///
    /// # Preconditions
    /// The axes of `map` lie along the axes of the plane, within [`ANGULAR_RESOLUTION`]. `surface` is oriented under
    /// `map` like the surface of the face (see the type). `map` carries every curve of the face in its parameter plane
    /// with its parameter ([`PCurve::affine_image`]): one that exchanges the axes carries no sinusoid.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Frame, Frame2, Plane, Surface};
    /// use pm_numerics::{Vec2, Vec3};
    /// use pm_operations::FaceImage;
    ///
    /// // A plane 5 above the ground plane, whose u runs along y: μ exchanges the axes and turns the second one.
    /// let frame = Frame::new(Vec3::new(0.0, 0.0, 5.0), Vec3::Z, Vec3::Y).expect("a frame");
    /// let lifted = Surface::Plane(Plane::new(frame));
    /// let image = FaceImage::onto(lifted, Frame2::new(Vec2::ZERO, Vec2::new(0.0, -1.0), Vec2::X));
    /// assert!(!image.is_identity() && image.base().is_some());
    /// assert_eq!(image.map().global(Vec2::new(1.0, 2.0)), Vec2::new(2.0, -1.0));
    /// ```
    pub fn onto(surface: Surface, map: Frame2) -> FaceImage {
        let along_axis = |axis: Vec2| {
            [Vec2::X, Vec2::Y]
                .into_iter()
                .any(|plane| axis.is_parallel_within(plane, 1.0, ANGULAR_RESOLUTION))
        };
        // Over the lever 1: the precondition bounds the angle itself.
        assert!(
            along_axis(map.x()) && along_axis(map.y()),
            "the map of the parameters of an image keeps the axes of the plane or exchanges them, got {map:?}"
        );
        FaceImage {
            base: Some(surface),
            carry: Carry(Some(map)),
            distance: 0.0,
            similar: false,
            on_steps: false,
        }
    }

    /// The image on the surface `surface`, which is the surface of the face moved by a similarity, with the
    /// parameters of the face: the point S(u, v) of the face goes to `surface`(u, v), at the distance 0. Such a
    /// surface has the shape of the surface of the face, so it is regular wherever that one is (also at a pole the
    /// face holds), and the skin asks no proof of it as it does of a surface given with [`FaceImage::onto`].
    ///
    /// # Parameters
    /// - `surface`: S′, e.g. the image of the surface of the face as a set
    ///   ([`Surface::set_image`](pm_geometry::Surface::set_image)).
    ///
    /// # Preconditions
    /// `surface` is of the kind of the surface of the face, and the map (u, v) ↦ `surface`(u, v) is the surface of
    /// the face followed by a similarity, up to a change of its radii, or of the section of an extrusion, by one
    /// factor.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Frame, Sphere, Surface};
    /// use pm_numerics::Vec3;
    /// use pm_operations::FaceImage;
    ///
    /// // A ball of radius 10 grown to 15 about its centre.
    /// let grown = Surface::Sphere(Sphere::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame"), 15.0));
    /// let image = FaceImage::moved(grown);
    /// assert!(!image.is_identity() && image.base().is_some());
    /// assert_eq!(image.distance(), 0.0);
    /// ```
    pub fn moved(surface: Surface) -> FaceImage {
        FaceImage {
            base: Some(surface),
            carry: Carry(Some(Frame2::new(Vec2::ZERO, Vec2::X, Vec2::Y))),
            distance: 0.0,
            similar: true,
            on_steps: false,
        }
    }

    /// This image at the distance `distance` along the normal of its surface instead of its own distance: every
    /// point of the face first goes where this image takes it, then along the normal of S′ there.
    ///
    /// # Parameters
    /// - `distance`: how far, in mm, positive towards the side the face faces.
    ///
    /// # Preconditions
    /// `distance` is finite.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Frame, Frame2, Plane, Surface};
    /// use pm_numerics::{Vec2, Vec3};
    /// use pm_operations::FaceImage;
    ///
    /// let above = Frame::new(Vec3::new(0.0, 0.0, 5.0), Vec3::Z, Vec3::X).expect("not parallel");
    /// let lifted = Surface::Plane(Plane::new(above));
    /// let image = FaceImage::onto(lifted, Frame2::new(Vec2::ZERO, Vec2::X, Vec2::Y)).at_distance(2.0);
    /// assert!(image.base().is_some());
    /// assert_eq!(image.distance(), 2.0);
    /// // The identity at a distance is the offset by it.
    /// assert_eq!(FaceImage::identity().at_distance(2.0).distance(), FaceImage::offset(2.0).distance());
    /// ```
    pub fn at_distance(self, distance: f64) -> FaceImage {
        assert!(
            distance.is_finite(),
            "a face is offset by a finite distance, got {distance}"
        );
        FaceImage { distance, ..self }
    }

    /// This image on steps: the face adds to the solid what it sweeps, where it moves out of the material, or takes
    /// it away, where it moves into it, as a boss extruded from the face or a pocket cut along it would. At an edge
    /// to a face whose image is the identity, the face at rest keeps its edge where the side of what the face sweeps
    /// bounds the result, and a step face stands between the edge and its image on this face, on the ruled surface
    /// between them ([`crate::ruled`]): beside a wall falling away from a raised face, or rising beside a sunk one,
    /// a step in the plane of the wall where the wall stands along the move; elsewhere the face at rest grows or is
    /// cut until it meets the image, as without steps: where the step would lie in the material that stays or on the
    /// face at rest itself. At an edge to a face that moves itself the image decides nothing: the two images meet as
    /// without steps.
    ///
    /// # Examples
    /// ```
    /// use pm_operations::FaceImage;
    ///
    /// let raised = FaceImage::offset(1.5).on_steps();
    /// assert!(raised.is_on_steps() && !FaceImage::offset(1.5).is_on_steps());
    /// assert_eq!(raised.distance(), 1.5);
    /// ```
    pub fn on_steps(self) -> FaceImage {
        FaceImage { on_steps: true, ..self }
    }

    /// Whether the face stands on steps at its edges to the faces at rest ([`FaceImage::on_steps`]).
    pub fn is_on_steps(&self) -> bool {
        self.on_steps
    }

    /// Whether a step requested on the Face of `lane` leaves the Edge on its stationary neighbour.
    /// A step can replace the cap of a blend without moving the end of the blend.
    pub(crate) fn leaves_edge(&self, lane: LaneRef<'_>) -> bool {
        if !self.is_on_steps() || self.is_identity() {
            return false;
        }
        let Some(rest) = lane.partner() else { return false };
        let moved = Moving::of(lane.face(), self);
        let standing = Moving::of(rest.face(), &FaceImage::identity());
        PlaceImages::step_along([lane, rest], [&moved, &standing], 0)
    }

    /// S′; none where the image lies on the surface of the face itself.
    pub fn base(&self) -> Option<&Surface> {
        self.base.as_ref()
    }

    /// μ: the frame whose `global` takes the parameters of the face to those of S′.
    pub fn map(&self) -> Frame2 {
        self.carry.frame()
    }

    /// d, in mm along the normal of S′ on the side the face faces.
    pub fn distance(&self) -> f64 {
        self.distance
    }

    /// Whether the image is the identity: on the surface of the face, with its parameters, at the distance 0.
    pub fn is_identity(&self) -> bool {
        self.base.is_none()
            && self.carry.0.is_none()
            && compare_exact(self.distance, 0.0, "a distance as given: exactly zero moves nothing") == Ordering::Equal
    }

    /// The surface of the image of `face` and how the image faces it: the base surface (the surface of the face where
    /// none is given) offset by the distance along the normal of the face, in closed form, and the facing of the face,
    /// the other one where μ mirrors the plane. None where the offset has no closed form or does not exist (a radius
    /// that would not stay positive).
    ///
    /// # Cost
    /// One offset of the base surface.
    pub(crate) fn surface_of(&self, face: FaceRef<'_>) -> Option<(Surface, Facing)> {
        let base = self.base.as_ref().unwrap_or(face.surface());
        let facing = if self.carry.mirrors() {
            face.facing().reversed()
        } else {
            face.facing()
        };
        let found = base
            .offset(self.distance * facing.normal_sign(), self.carry.region(face.uv_box()))
            .ok()?;
        match compare_exact(
            found.deviation,
            0.0,
            "the deviation of an offset is 0 exactly for a closed form",
        ) {
            Ordering::Equal => Some((face.world().shared_surface(found.surface), facing)),
            Ordering::Less | Ordering::Greater => None,
        }
    }

    /// Whether the image of `face` is turned inside out everywhere: at every place of the face the distance reaches the
    /// first centre of curvature of the base surface on the side the face moves to
    /// ([`GeometricAlgorithmsSurface::inverted_over`]: a cylinder towards its axis by its radius or more, a cone past
    /// its axis at the widest place of the face). Such an image has no surface ([`FaceImage::surface_of`] is none), and
    /// the face keeps no region.
    ///
    /// # Cost
    /// O(1); for a round one cross section.
    pub(crate) fn inverts(&self, face: FaceRef<'_>) -> bool {
        let (base, signed) = self.going(face);
        base.inverted_over(signed, self.carry.region(face.uv_box()))
    }

    /// Whether the distance uses up the whole base surface of the image of `face`: a cylinder towards its axis by its
    /// radius or more, but no cone, which has a wider place beyond every face.
    ///
    /// # Cost
    /// As for [`FaceImage::inverts`].
    pub(crate) fn uses_up(&self, face: FaceRef<'_>) -> bool {
        let (base, signed) = self.going(face);
        let region = if base.is_analytic() {
            whole_domain(base)
        } else {
            self.carry.region(face.uv_box())
        };
        base.inverted_over(signed, region)
    }

    /// How far the base surface of the image of `face` can go to the side the face moves to before nothing is left of
    /// it over the box `region` of the parameters of the face ([`GeometricAlgorithmsSurface::offset_reach`]).
    ///
    /// # Cost
    /// As for [`FaceImage::inverts`].
    pub(crate) fn reach_over(&self, face: FaceRef<'_>, region: Box2) -> Option<f64> {
        let (base, signed) = self.going(face);
        base.offset_reach(NormalSide::of(signed), self.carry.region(region))
    }

    /// The base surface of the image of `face`, with the distance along the normal of that surface.
    fn going<'a>(&'a self, face: FaceRef<'a>) -> (&'a Surface, f64) {
        let base = self.base.as_ref().unwrap_or(face.surface());
        let facing = if self.carry.mirrors() {
            face.facing().reversed()
        } else {
            face.facing()
        };
        (base, self.distance * facing.normal_sign())
    }

    /// Whether this image and `other` are one image: the same base surface, the same map, the same distance and both
    /// on steps or neither. Two faces of one surface under one image are one face of the image where they are made one.
    pub(crate) fn is_same_as(&self, other: &FaceImage) -> bool {
        self.base == other.base
            && self.carry.0 == other.carry.0
            && self.on_steps == other.on_steps
            && equal_exact(
                &self.distance,
                &other.distance,
                "distances given by the caller per face: one image is one value",
            )
    }

    /// The image of the face turned around, whose normal is the opposite one: the same surface and map, the distance
    /// along the other normal.
    pub(crate) fn reversed(&self) -> FaceImage {
        FaceImage {
            distance: -self.distance,
            ..self.clone()
        }
    }
}

/// How the parameters of a face go to those of its image: by μ, or not at all where μ is the identity.
///
/// Invariant: the axes of μ lie along the axes of the plane, established by [`FaceImage::onto`].
#[derive(Clone, Copy, Debug)]
pub(super) struct Carry(Option<Frame2>);

impl Carry {
    /// The map of an image that keeps the parameters of the face.
    pub(super) const IDENTITY: Carry = Carry(None);

    /// Whether μ is the identity: the image keeps the parameters of the face.
    pub(super) fn is_identity(self) -> bool {
        self.0.is_none()
    }

    /// μ as a frame: the identity where the parameters stay.
    pub(super) fn frame(self) -> Frame2 {
        self.0.unwrap_or_else(|| Frame2::new(Vec2::ZERO, Vec2::X, Vec2::Y))
    }

    /// Whether μ mirrors the plane: the image faces the other side of its surface.
    pub(super) fn mirrors(self) -> bool {
        self.0.is_some_and(|map| map.is_mirrored())
    }

    /// μ(`uv`).
    pub(super) fn point(self, uv: Vec2) -> Vec2 {
        self.0.map_or(uv, |map| map.global(uv))
    }

    /// The direction `d` of the parameter plane under μ: turned and mirrored as μ turns and mirrors, not moved.
    pub(super) fn direction(self, d: Vec2) -> Vec2 {
        self.0.map_or(d, |map| map.global_vector(d))
    }

    /// The box of the images of the points of `region`: the image of the box, as μ keeps the axes or exchanges them.
    pub(super) fn region(self, region: Box2) -> Box2 {
        match self.0 {
            None => region,
            Some(map) => Box2::from_points(region.corners().map(|corner| map.global(corner))),
        }
    }

    /// The curve `pcurve` under μ, with its parameter.
    ///
    /// # Preconditions
    /// μ carries the curve with its parameter ([`FaceImage::onto`]).
    ///
    /// # Cost
    /// A clone where μ is the identity; O(1) for a line and a conic, O(control points) for a NURBS curve.
    pub(super) fn pcurve(self, pcurve: &PCurve) -> PCurve {
        let Some(map) = self.0 else {
            return pcurve.clone();
        };
        let (image, scale, shift) = pcurve
            .affine_image([map.x(), map.y()], map.origin())
            .expect("the map of an image carries every curve of its face, as its constructor requires");
        assert!(
            equal_exact(
                &scale,
                &1.0,
                "the scale of the parameter under an isometry, which is exactly 1 by construction"
            ) && same_parameter(shift, 0.0),
            "an isometry of the plane keeps the parameter of a curve, got the scale {scale} and the shift {shift}"
        );
        image
    }
}
