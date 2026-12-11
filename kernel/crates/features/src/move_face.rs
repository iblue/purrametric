//! The move face feature: faces of solids moved by a motion (a turn, a scaling and a shift in a frame at the middle of
//! the faces) and along their normals by a distance, out of the material or into it, and the faces around them grown
//! or cut back to meet them ([`OperationsWorld::move_faces`]: the local operation with the image of the surface of
//! each face chosen under the motion, taken as a set, at the distance, and the identity on every other face). A face
//! moves by what the motion does to its surface: where it slides the surface along itself (a shift in a plane, a turn
//! of a cylinder about its axis) the face stays. A round or a chamfer beside a moved face follows it: it is taken
//! out and built again on the result with its cross section. Every face keeps its name, a step face at a tangent
//! neighbour that does not move is named after the edge it stands on, and each result keeps the name of its solid.

use std::cmp::Ordering;

use pm_analysis::prelude::*;
use pm_face_algorithms::prelude::*;
use pm_geometry::{Frame, SurfaceEval};
use pm_naming::{Name, Reference, Token};
use pm_numerics::{Transform, Vec3, compare_exact};
use pm_operations::prelude::*;
use pm_operations::{MoveFacesError, SkinCell};
use pm_oriented_geometry::prelude::*;
use pm_topology::{BodyId, FaceId, ImageError, World};

use crate::error::{FeatureError, OperationError, OperationFailure, OperationKind, ParameterError};
use crate::feature::FeatureHeader;
use crate::local_face::{local_failure, solids_of};
use crate::parameter::{Coordinate, FeatureParameter, NumberSlot, ParameterGeometry, ParameterLocation};
use crate::regeneration::Regeneration;
use pm_expression::NumberKind;

/// The frame the motion of a move face feature is given in: what its axes are. Its origin is the pivot in either, the
/// centroid of the area of the faces chosen.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum MotionSpace {
    /// The axes of the world.
    World,
    /// The axes of the first face chosen at its inner point: z its normal out of the material, x the direction of
    /// the first parameter of its surface there, y = z × x.
    Face,
}

/// The motion of a move face feature: p ↦ c + k · R (p − c) + t, with c the pivot, R the turn by `angle` about the
/// axis `axis` of the frame through c, k the `factor` and t the `shift` along the axes of the frame. The turn and the
/// scaling keep the pivot, so the three commute as far as a handle of a manipulator at c + t goes.
///
/// Invariant: none beyond its fields; that the numbers give a motion is checked when the feature regenerates.
///
/// # Cost
/// 48 bytes, `Copy`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FaceMotion {
    /// The frame the motion is given in.
    pub space: MotionSpace,
    /// t, in mm along the axes of the frame.
    pub shift: Vec3,
    /// The axis of the frame the turn is about.
    pub axis: Coordinate,
    /// The angle of the turn, in rad, right-handed about the axis; of any sign.
    pub angle: f64,
    /// k, the factor of every length; above 0, 1 scales nothing.
    pub factor: f64,
}

impl FaceMotion {
    /// The motion that moves nothing, in the frame of the first face chosen: what a new feature has.
    pub const NEUTRAL: FaceMotion = FaceMotion {
        space: MotionSpace::Face,
        shift: Vec3::ZERO,
        axis: Coordinate::Z,
        angle: 0.0,
        factor: 1.0,
    };

    /// Whether the numbers of the motion move nothing in any frame: no shift, no turn and the factor 1, each exactly
    /// as given.
    ///
    /// # Examples
    /// ```
    /// use pm_features::FaceMotion;
    /// use pm_numerics::Vec3;
    ///
    /// assert!(FaceMotion::NEUTRAL.moves_nothing());
    /// assert!(!FaceMotion { shift: Vec3::X, ..FaceMotion::NEUTRAL }.moves_nothing());
    /// assert!(!FaceMotion { angle: 0.1, ..FaceMotion::NEUTRAL }.moves_nothing());
    /// assert!(!FaceMotion { factor: 2.0, ..FaceMotion::NEUTRAL }.moves_nothing());
    /// ```
    pub fn moves_nothing(&self) -> bool {
        let as_given = |value: f64, neutral: f64| {
            compare_exact(
                value,
                neutral,
                "a number as the user gave it: exactly its neutral value moves nothing",
            ) == Ordering::Equal
        };
        [self.shift.x, self.shift.y, self.shift.z, self.angle]
            .into_iter()
            .all(|value| as_given(value, 0.0))
            && as_given(self.factor, 1.0)
    }

    /// The numbers as the rules of such parameters allow them: the shift and the angle finite, the factor finite and
    /// above 0.
    ///
    /// # Errors
    /// [`ParameterError::MotionUndetermined`] for a component of the shift or an angle that is not a finite number;
    /// [`ParameterError::ScaleNotPositive`] for a factor not above 0 or not a number.
    fn check(&self) -> Result<(), ParameterError> {
        if !(self.shift.is_finite() && self.angle.is_finite()) {
            return Err(ParameterError::MotionUndetermined);
        }
        let positive = self.factor.is_finite()
            && compare_exact(
                self.factor,
                0.0,
                "a factor as the user gave it, checked against the rule of the parameter: above 0",
            ) == Ordering::Greater;
        if !positive {
            return Err(ParameterError::ScaleNotPositive { factor: self.factor });
        }
        Ok(())
    }

    /// The motion in the frame `frame`, whose origin is the pivot: the turn about its axis, the scaling about the
    /// pivot, then the shift along its axes.
    ///
    /// # Preconditions
    /// The numbers pass [`FaceMotion::check`].
    fn transform(&self, frame: &Frame) -> Transform {
        let axis = match self.axis {
            Coordinate::X => frame.x(),
            Coordinate::Y => frame.y(),
            Coordinate::Z => frame.z(),
        };
        Transform::from_rotation_about(frame.origin(), axis, self.angle)
            .then(&Transform::from_scale_about(frame.origin(), self.factor))
            .then(&Transform::from_translation(self.shift_in(frame)))
    }

    /// The shift as a vector of the world, given along the axes of `frame`.
    fn shift_in(&self, frame: &Frame) -> Vec3 {
        frame.x() * self.shift.x + frame.y() * self.shift.y + frame.z() * self.shift.z
    }
}

/// Faces of solids moved by a motion and along their normals by a distance.
///
/// Invariant: at least one reference. Established by [`MoveFaceFeature::new`]. That the distance and the numbers of the
/// motion are valid is checked when it regenerates.
///
/// # Cost
/// The header, the distance, the flag, the motion and a pointer per reference: about 110 bytes plus 8 per reference.
#[derive(Clone, Debug, PartialEq)]
pub struct MoveFaceFeature {
    header: FeatureHeader,
    faces: Vec<Reference>,
    distance: f64,
    flip: bool,
    motion: FaceMotion,
}

impl MoveFaceFeature {
    /// The feature named `name` (e.g. MoveFace 1, drawn with [`crate::Part::new_feature_name`]), not suppressed, with
    /// the motion that moves nothing ([`FaceMotion::NEUTRAL`]).
    ///
    /// # Parameters
    /// - `name`: the name of the feature.
    /// - `faces`: references to the faces to move, of solids.
    /// - `distance`: how far, in mm.
    /// - `flip`: whether the faces move into the material (the solid shrinks) instead of out of it (it grows).
    ///
    /// # Returns
    /// The feature; nothing is resolved or checked before it regenerates.
    ///
    /// # Preconditions
    /// At least one reference.
    ///
    /// # Examples
    /// ```
    /// use pm_features::MoveFaceFeature;
    /// use pm_naming::{EntityKind, Name, Reference, Token};
    ///
    /// let name = Name::numbered(None, Token::MoveFace, 1);
    /// let top = Reference::restore(EntityKind::Face, Name::numbered(None, Token::Face, 1));
    /// let feature = MoveFaceFeature::new(name.clone(), vec![top.clone()], 2.0, true);
    /// assert_eq!(feature.header().name(), &name);
    /// assert_eq!(feature.faces(), &[top][..]);
    /// assert_eq!((feature.distance(), feature.flip()), (2.0, true));
    /// ```
    pub fn new(name: Name, faces: Vec<Reference>, distance: f64, flip: bool) -> MoveFaceFeature {
        assert!(!faces.is_empty(), "a move face feature moves at least one face");
        MoveFaceFeature {
            header: FeatureHeader::new(name),
            faces,
            distance,
            flip,
            motion: FaceMotion::NEUTRAL,
        }
    }

    /// The feature with the motion `motion` instead of its own.
    ///
    /// # Examples
    /// ```
    /// use pm_features::{FaceMotion, MoveFaceFeature};
    /// use pm_naming::{EntityKind, Name, Reference, Token};
    /// use pm_numerics::Vec3;
    ///
    /// let top = Reference::restore(EntityKind::Face, Name::numbered(None, Token::Face, 1));
    /// let lift = FaceMotion { shift: Vec3::new(0.0, 0.0, 2.0), ..FaceMotion::NEUTRAL };
    /// let feature =
    ///     MoveFaceFeature::new(Name::numbered(None, Token::MoveFace, 1), vec![top], 0.0, false).with_motion(lift);
    /// assert_eq!(feature.motion(), &lift);
    /// ```
    pub fn with_motion(self, motion: FaceMotion) -> MoveFaceFeature {
        MoveFaceFeature { motion, ..self }
    }

    /// The name and whether the feature is suppressed.
    pub fn header(&self) -> &FeatureHeader {
        &self.header
    }

    /// The writing access to the header.
    pub(crate) fn header_mut(&mut self) -> &mut FeatureHeader {
        &mut self.header
    }

    /// The numbers the feature has, to read or write: the distance the faces move, then those of the motion (the
    /// components of its shift, its angle, its factor).
    pub(crate) fn numbers(&mut self) -> Vec<(FeatureParameter, NumberSlot<'_>)> {
        let motion = &mut self.motion;
        vec![
            (FeatureParameter::Distance, NumberSlot::length(&mut self.distance)),
            (
                FeatureParameter::Vector(Coordinate::X),
                NumberSlot::length(&mut motion.shift.x),
            ),
            (
                FeatureParameter::Vector(Coordinate::Y),
                NumberSlot::length(&mut motion.shift.y),
            ),
            (
                FeatureParameter::Vector(Coordinate::Z),
                NumberSlot::length(&mut motion.shift.z),
            ),
            (FeatureParameter::Angle, NumberSlot::angle(&mut motion.angle)),
            (
                FeatureParameter::Factor,
                NumberSlot::Real(NumberKind::Plain, &mut motion.factor),
            ),
        ]
    }

    /// The references to the faces to move, each resolved with [`crate::Need::Many`].
    pub fn faces(&self) -> &[Reference] {
        &self.faces
    }

    /// How far the faces move, in mm.
    pub fn distance(&self) -> f64 {
        self.distance
    }

    /// Whether the faces move into the material instead of out of it.
    pub fn flip(&self) -> bool {
        self.flip
    }

    /// The motion of the faces before they move by the distance.
    pub fn motion(&self) -> &FaceMotion {
        &self.motion
    }

    /// The references: the faces.
    pub fn references(&self) -> Vec<&Reference> {
        self.faces.iter().collect()
    }

    /// Replaces reference number `index` in the order of [`MoveFaceFeature::references`], when it is refreshed.
    ///
    /// # Preconditions
    /// `index` is below the number of references.
    pub(crate) fn set_reference(&mut self, index: usize, reference: Reference) {
        *self
            .faces
            .get_mut(index)
            .unwrap_or_else(|| panic!("the move face feature has no reference at {index}")) = reference;
    }

    /// The frame of the motion in `world` for the faces `chosen`, in the order chosen: its origin the pivot, the
    /// centroid of the area of all of them ([`AnalysisFaceRef::area_centroid`], weighted by the areas), its axes those
    /// of the space of the motion ([`MotionSpace`]).
    ///
    /// # Preconditions
    /// `chosen` is not empty.
    ///
    /// # Errors
    /// [`ParameterError::NoPivot`] with the first face whose area has no quadrature.
    ///
    /// # Cost
    /// The quadrature of the area of every face chosen.
    fn frame(&self, world: &World, chosen: &[FaceId]) -> Result<Frame, FeatureError> {
        let (mut area, mut moment) = (0.0, Vec3::ZERO);
        for &id in chosen {
            let face = world.face(id);
            let (part, centroid) = face.area_centroid().map_err(|_| {
                FeatureError::Parameter(ParameterError::NoPivot {
                    face: face.name().clone(),
                })
            })?;
            area += part;
            moment = moment + centroid * part;
        }
        let pivot = moment * (1.0 / area);
        let (z, x) = match self.motion.space {
            MotionSpace::World => (Vec3::Z, Vec3::X),
            MotionSpace::Face => {
                let first = world.face(chosen[0]);
                let uv = first.inner_point();
                (first.normal(uv), first.surface().derivatives(uv.x, uv.y, 1).at(1, 0))
            }
        };
        Ok(Frame::new(pivot, z, x)
            .or_else(|| Frame::new(pivot, z, z.any_perpendicular()))
            .expect("a perpendicular of a direction is not parallel to it"))
    }

    /// The motion as a similarity in `world` for the faces `chosen`: the identity without the pivot where the numbers
    /// of the motion move nothing, else the motion in its frame ([`MoveFaceFeature::frame`]).
    ///
    /// # Preconditions
    /// `chosen` is not empty; the numbers of the motion are valid.
    ///
    /// # Errors
    /// Those of [`MoveFaceFeature::frame`].
    fn similarity(&self, world: &World, chosen: &[FaceId]) -> Result<Transform, FeatureError> {
        if self.motion.moves_nothing() {
            return Ok(Transform::IDENTITY);
        }
        Ok(self.motion.transform(&self.frame(world, chosen)?))
    }

    /// Regenerates the feature:
    ///
    /// 1. **Checking** the distance: finite and at least 0; and the numbers of the motion: the shift and the angle
    ///    finite, the factor above 0.
    /// 2. **Resolving** every face with [`Need::Many`](crate::Need::Many), double hits removed, and grouping the
    ///    faces by their solids, in the order of the names of the solids; each has to be a solid.
    /// 3. **The motion** as a similarity: in its frame at the pivot, the centroid of the area of all faces chosen
    ///    ([`MoveFaceFeature::frame`]); the identity where its numbers move nothing.
    /// 4. **The local operation** on each solid ([`OperationsWorld::move_faces`]): the faces chosen on it on the
    ///    images of their surfaces under the motion, offset by the distance along the normal they face (against it
    ///    with `flip`), every other face at rest, and the blends beside what changes built again on the result. Every
    ///    face keeps its name, a step face is named `Side(edge)` after the edge it stands on, and every solid of the
    ///    result has the name of the solid. A solid none of whose chosen faces moves stays as it is.
    /// 5. **Replacing:** once every solid has its result, each replaces its solid. Several solids of one result keep
    ///    the one name, which the naming at the end of the feature tells apart as pieces.
    /// 6. **Naming** at the end of the feature, as for every feature: the new edges and vertices.
    ///
    /// # Errors
    /// [`ParameterError::DistanceNegative`] for a distance below 0 or not finite;
    /// [`ParameterError::MotionUndetermined`] and [`ParameterError::ScaleNotPositive`] for the numbers of the motion;
    /// [`FeatureError::Reference`] for a face that does not resolve; [`ParameterError::NotSolid`] for a face of a
    /// sheet; [`ParameterError::NoPivot`] for a face whose area has no quadrature; [`ParameterError::NothingLeft`] for
    /// a solid of which nothing is left; [`ParameterError::OnlyBlends`] for a solid on which every face chosen is a
    /// round, a chamfer or a face of a corner of blends; [`FeatureError::Operation`] with
    /// [`OperationError::Image`] and the face whose surface has no image under the motion, or with the error of the
    /// operation ([`OperationKind::OffsetSolid`]) and the face, the edge or the vertex it names (a boolean between
    /// pieces of the solid names none, a blend that is not built again names the blend).
    ///
    /// # Cost
    /// The resolutions, the quadrature of the area of every face chosen where the motion moves something, and per
    /// solid the local operation, about the objects of the solid.
    pub fn regenerate(&self, ctx: &mut Regeneration<'_>) -> Result<(), FeatureError> {
        let valid = self.distance.is_finite()
            && compare_exact(
                self.distance,
                0.0,
                "a distance as the user gave it, checked against the rule of the parameter: it has no sign",
            ) != Ordering::Less;
        if !valid {
            return Err(FeatureError::Parameter(ParameterError::DistanceNegative {
                distance: self.distance,
            }));
        }
        self.motion.check().map_err(FeatureError::Parameter)?;
        let chosen = ctx.resolve_faces(0..self.faces.len())?;
        let solids = solids_of(ctx.input().world(), Vec::new(), &chosen)?;
        let motion = self.similarity(ctx.input().world(), &chosen)?;
        let distance = if self.flip { -self.distance } else { self.distance };
        let creator = ctx.creator().clone();
        let mut replaced: Vec<BodyId> = Vec::with_capacity(solids.len());
        for (body_name, solid) in solids {
            let world = ctx.input().world();
            let faces: Vec<FaceId> = chosen
                .iter()
                .copied()
                .filter(|&face| world.face(face).body().id() == solid)
                .collect();
            let name = |cell: SkinCell<'_>| match cell {
                SkinCell::Body => body_name.clone(),
                SkinCell::Face(_, source) => source.clone(),
                SkinCell::Step(_, source) => creator.created(Token::Side, source.into_iter().cloned().collect()),
            };
            let result = ctx
                .operation(OperationKind::OffsetSolid, |world| {
                    world.move_faces(solid, &faces, &motion, distance, name)
                })
                .map_err(|error| {
                    let world = ctx.state().world();
                    match error {
                        MoveFacesError::NoImage(face) => FeatureError::Operation(OperationFailure {
                            operation: OperationKind::OffsetSolid,
                            error: OperationError::Image(ImageError::Surface(face)),
                            objects: vec![world.face(face).name().clone()],
                            position: None,
                        }),
                        MoveFacesError::Offset(error) => local_failure(world, error, &faces),
                    }
                })?;
            match result {
                None => {}
                Some(made) if made.is_empty() => {
                    return Err(FeatureError::Parameter(ParameterError::NothingLeft { body: body_name }));
                }
                Some(_) => replaced.push(solid),
            }
        }
        let world = ctx.state_mut().world_mut();
        for solid in replaced {
            world.remove_body(solid);
        }
        Ok(())
    }

    /// Where the distance lies in `ctx`'s input ([`crate::Feature::parameter_locations`]): the distance as
    /// [`FeatureParameter::Distance`] on the line from the image under the motion of the inner point of the first face
    /// chosen (the first hit of the first reference, [`FaceAlgorithmsFaceRef::inner_point`]) along the image of the
    /// normal of that face out of the material, against it with `flip`: the value 0 lies on the moved face and the
    /// point at the distance is where that point of the face moves to. Without the motion (its numbers invalid, or
    /// its pivot not found) the line stands on the face as it is.
    ///
    /// # Errors
    /// Those of resolving the references, as for [`MoveFaceFeature::regenerate`].
    ///
    /// # Cost
    /// The resolution of the references, an inner point of the first face and, where the motion moves something, the
    /// quadrature of the area of every face chosen.
    pub fn parameter_locations(&self, ctx: &mut Regeneration<'_>) -> Result<Vec<ParameterLocation>, FeatureError> {
        let chosen = ctx.resolve_faces(0..self.faces.len())?;
        let world = ctx.input().world();
        let motion = match self.motion.check() {
            Ok(()) => self.similarity(world, &chosen).unwrap_or(Transform::IDENTITY),
            Err(_) => Transform::IDENTITY,
        };
        let face = world.face(chosen[0]);
        let uv = face.inner_point();
        let normal = motion.apply_direction(face.normal(uv));
        let direction = if self.flip { -normal } else { normal };
        Ok(vec![ParameterLocation {
            parameter: FeatureParameter::Distance,
            geometry: ParameterGeometry::linear(motion.apply_point(face.point(uv)), direction, 1.0),
        }])
    }

    /// Where a manipulator of the motion stands in `ctx`'s input ([`crate::Feature::manipulator`]): the frame of the
    /// motion ([`MoveFaceFeature::frame`]) with its origin at the pivot moved by the shift, c + t, which the turn and
    /// the scaling keep. A drag along an axis of it is a change of that component of the shift, a turn about one of
    /// its axes through its origin a change of the angle about that axis, a scaling about its origin a change of the
    /// factor.
    ///
    /// # Errors
    /// Those of resolving the references, as for [`MoveFaceFeature::regenerate`]; [`ParameterError::NoPivot`];
    /// [`ParameterError::MotionUndetermined`] for a shift that is not finite.
    ///
    /// # Cost
    /// The resolution of the references and the quadrature of the area of every face chosen.
    pub fn manipulator(&self, ctx: &mut Regeneration<'_>) -> Result<Frame, FeatureError> {
        if !self.motion.shift.is_finite() {
            return Err(FeatureError::Parameter(ParameterError::MotionUndetermined));
        }
        let chosen = ctx.resolve_faces(0..self.faces.len())?;
        let frame = self.frame(ctx.input().world(), &chosen)?;
        Ok(frame.transformed(&Transform::from_translation(self.motion.shift_in(&frame))))
    }
}
