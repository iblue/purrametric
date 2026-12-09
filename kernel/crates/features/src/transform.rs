//! The transform feature: bodies moved by one similarity, a translation, a rotation or a uniform scaling, in place or as
//! copies. A moved body keeps every name, so that later references find it where it went; a copy is named after its
//! original as the image of a mirror is ([`crate::copies::image`]). Sketches and construction planes stay where they
//! are.

use std::cmp::Ordering;

use pm_expression::NumberKind;
use pm_naming::{Name, Reference};
use pm_numerics::{Transform, Vec3, compare_exact};
use pm_topology::{BodyId, ImageError, World};

use crate::axis_choice::{AxisChoice, ChosenAxis};
use crate::copies::{CopyOf, copy_threads, image};
use crate::error::{FeatureError, OperationError, OperationFailure, OperationKind, ParameterError};
use crate::feature::FeatureHeader;
use crate::parameter::{Coordinate, FeatureParameter, NumberSlot};
use crate::plane_choice::PointChoice;
use crate::reference::Need;
use crate::regeneration::Regeneration;

/// How a transform moves its bodies: one similarity, given in one of the ways a user gives it.
///
/// Invariant: none beyond its fields; whether the numbers and the objects determine a motion is decided when it is
/// resolved ([`Motion::resolved`]).
///
/// # Cost
/// The largest variant holds two references, about 100 bytes.
#[derive(Clone, Debug, PartialEq)]
pub enum Motion {
    /// A translation by a vector in the coordinates of the world, in mm; the zero vector moves nothing.
    Translate(Vec3),
    /// A translation along a direction by a distance.
    Along {
        /// The direction: of a line its direction, of a plane or a planar face its normal ([`AxisChoice`]).
        direction: AxisChoice,
        /// How far, in mm, at least 0; it has no sign.
        distance: f64,
        /// Reverses the direction.
        flip: bool,
    },
    /// A translation from one point to another.
    Between {
        /// Where the translation starts.
        from: PointChoice,
        /// Where it ends.
        to: PointChoice,
    },
    /// A rotation about an axis, right-handed about its direction.
    Rotate {
        /// The axis: a line ([`ChosenAxis::Line`]).
        axis: AxisChoice,
        /// The angle, in rad, of any sign: a negative angle turns the other way.
        angle: f64,
        /// Reverses the sense of the turn.
        flip: bool,
    },
    /// A uniform scaling about a point: every length times the factor.
    Scale {
        /// The point that stays where it is.
        centre: PointChoice,
        /// The factor of every length, above 0; 1 moves nothing.
        factor: f64,
    },
}

impl Motion {
    /// The references of the motion, in their order: the object of the direction or of the axis if it is no base axis,
    /// or the points that are no origin; none for a vector.
    pub fn references(&self) -> Vec<&Reference> {
        match self {
            Motion::Translate(_) => Vec::new(),
            Motion::Along { direction: axis, .. } | Motion::Rotate { axis, .. } => {
                axis.reference().into_iter().collect()
            }
            Motion::Between { from, to } => from.reference().into_iter().chain(to.reference()).collect(),
            Motion::Scale { centre, .. } => centre.reference().into_iter().collect(),
        }
    }

    /// The references of the motion to write, in the order of [`Motion::references`].
    fn references_mut(&mut self) -> Vec<&mut Reference> {
        match self {
            Motion::Translate(_) => Vec::new(),
            Motion::Along { direction: axis, .. } | Motion::Rotate { axis, .. } => {
                axis.reference_mut().into_iter().collect()
            }
            Motion::Between { from, to } => from.reference_mut().into_iter().chain(to.reference_mut()).collect(),
            Motion::Scale { centre, .. } => centre.reference_mut().into_iter().collect(),
        }
    }

    /// The similarity in the input of `ctx`, its references from number `first` of the feature on, each resolved with
    /// [`Need::One`]:
    ///
    /// | Motion | Transform |
    /// |---|---|
    /// | [`Motion::Translate`] v | p ↦ p + v |
    /// | [`Motion::Along`] d, s | p ↦ p + s · d, d the direction ([`AxisChoice`]) reversed with `flip` |
    /// | [`Motion::Between`] a, b | p ↦ p + (b − a) |
    /// | [`Motion::Rotate`] about a line by θ | the rotation about the line by θ, by −θ with `flip` |
    /// | [`Motion::Scale`] about c by k | p ↦ c + k · (p − c) |
    ///
    /// # Errors
    /// [`ParameterError::MotionUndetermined`] for a component of the vector, a distance or an angle that is not a
    /// finite number; [`ParameterError::DistanceNegative`] for a distance below 0; [`FeatureError::Reference`] for an
    /// object that does not resolve; [`ParameterError::NoDirection`] for a direction from an object that gives none;
    /// [`ParameterError::NoAxisLine`] for an axis from an object that gives no line; those of [`AxisChoice`] for a
    /// dimension of a sketch; [`ParameterError::ScaleNotPositive`] for a factor that is not above 0 or not a number.
    ///
    /// # Cost
    /// The resolutions; O(1) for the motion.
    pub(crate) fn resolved(&self, ctx: &mut Regeneration<'_>, first: usize) -> Result<Transform, FeatureError> {
        let undetermined = || FeatureError::Parameter(ParameterError::MotionUndetermined);
        let named = |object: Option<Name>| object.expect("only an object, never a base axis, gives no line");
        match self {
            Motion::Translate(vector) => {
                if !vector.is_finite() {
                    return Err(undetermined());
                }
                Ok(Transform::from_translation(*vector))
            }
            Motion::Along {
                direction,
                distance,
                flip,
            } => {
                if !distance.is_finite() {
                    return Err(undetermined());
                }
                let negative = compare_exact(
                    *distance,
                    0.0,
                    "a distance as the user gave it, checked against the rule of the parameter: it has no sign",
                ) == Ordering::Less;
                if negative {
                    return Err(FeatureError::Parameter(ParameterError::DistanceNegative {
                        distance: *distance,
                    }));
                }
                let input = ctx.input();
                let (chosen, object) =
                    direction.chosen(input, |_| ctx.resolve_among(first, &AxisChoice::KINDS, Need::One))?;
                let Some(chosen) = chosen else {
                    return Err(FeatureError::Parameter(ParameterError::NoDirection {
                        object: named(object),
                    }));
                };
                let sense = if *flip { -1.0 } else { 1.0 };
                Ok(Transform::from_translation(chosen.direction() * (sense * distance)))
            }
            Motion::Between { from, to } => {
                let input = ctx.input();
                let a = from.chosen(input, |_| ctx.resolve_among(first, &PointChoice::KINDS, Need::One))?;
                let second = first + usize::from(from.reference().is_some());
                let b = to.chosen(input, |_| ctx.resolve_among(second, &PointChoice::KINDS, Need::One))?;
                Ok(Transform::from_translation(b - a))
            }
            Motion::Rotate { axis, angle, flip } => {
                if !angle.is_finite() {
                    return Err(undetermined());
                }
                let input = ctx.input();
                let (chosen, object) =
                    axis.chosen(input, |_| ctx.resolve_among(first, &AxisChoice::KINDS, Need::One))?;
                let Some(ChosenAxis::Line(line)) = chosen else {
                    return Err(FeatureError::Parameter(ParameterError::NoAxisLine {
                        object: named(object),
                    }));
                };
                let angle = if *flip { -angle } else { *angle };
                Ok(Transform::from_rotation_about(line.origin(), line.direction(), angle))
            }
            Motion::Scale { centre, factor } => {
                let positive = factor.is_finite()
                    && compare_exact(
                        *factor,
                        0.0,
                        "a factor as the user gave it, checked against the rule of the parameter: above 0",
                    ) == Ordering::Greater;
                if !positive {
                    return Err(FeatureError::Parameter(ParameterError::ScaleNotPositive {
                        factor: *factor,
                    }));
                }
                let input = ctx.input();
                let point = centre.chosen(input, |_| ctx.resolve_among(first, &PointChoice::KINDS, Need::One))?;
                Ok(Transform::from_scale_about(point, *factor))
            }
        }
    }
}

/// The failure of a transform whose body has no image ([`World::transform_body`]), naming the object whose geometry or
/// tolerance has none: the face, the edge (also for a lane on it), the vertex.
pub(crate) fn image_failure(world: &World, error: ImageError) -> FeatureError {
    let objects = match error {
        ImageError::Surface(face) => vec![world.face(face).name().clone()],
        ImageError::Curve(edge) | ImageError::EdgeTolerance(edge) => world.edge_name(edge).into_iter().collect(),
        ImageError::PCurve(lane) => world.edge_name(world.lane(lane).edge().id()).into_iter().collect(),
        ImageError::VertexTolerance(vertex) => world.vertex_name(vertex).into_iter().collect(),
    };
    FeatureError::Operation(OperationFailure {
        operation: OperationKind::Transform,
        error: OperationError::Image(error),
        objects,
        position: None,
    })
}

/// Bodies of the part moved by one similarity, in place or as copies.
///
/// Invariant: none beyond its fields; that there is a body to move and a motion to move it by is checked when it
/// regenerates.
///
/// # Cost
/// The header, the motion and a flag, about 150 bytes, plus 8 per body.
#[derive(Clone, Debug, PartialEq)]
pub struct TransformFeature {
    header: FeatureHeader,
    bodies: Vec<Reference>,
    motion: Motion,
    copy: bool,
}

impl TransformFeature {
    /// The feature named `name` (e.g. Transform 1, drawn with [`crate::Part::new_feature_name`]), not suppressed.
    ///
    /// # Parameters
    /// - `name`: the name of the feature.
    /// - `bodies`: the bodies to move, solids or sheets.
    /// - `motion`: how they move.
    /// - `copy`: each body stays and its image is a new body (Copy); otherwise each body itself moves.
    ///
    /// # Returns
    /// The feature; nothing is resolved or checked before it regenerates.
    ///
    /// # Examples
    /// ```
    /// use pm_features::{Motion, TransformFeature};
    /// use pm_naming::{Name, Token};
    /// use pm_numerics::Vec3;
    ///
    /// let name = Name::numbered(None, Token::Transform, 1);
    /// let feature = TransformFeature::new(name.clone(), Vec::new(), Motion::Translate(Vec3::X), true);
    /// assert_eq!(feature.header().name(), &name);
    /// assert!(feature.copy() && feature.references().is_empty());
    /// ```
    pub fn new(name: Name, bodies: Vec<Reference>, motion: Motion, copy: bool) -> TransformFeature {
        TransformFeature {
            header: FeatureHeader::new(name),
            bodies,
            motion,
            copy,
        }
    }

    /// The name and whether the feature is suppressed.
    pub fn header(&self) -> &FeatureHeader {
        &self.header
    }

    /// The writing access to the header.
    pub(crate) fn header_mut(&mut self) -> &mut FeatureHeader {
        &mut self.header
    }

    /// The references to the bodies to move, each resolved with [`Need::Many`] (the pieces of a body split later go
    /// together).
    pub fn bodies(&self) -> &[Reference] {
        &self.bodies
    }

    /// How the bodies move.
    pub fn motion(&self) -> &Motion {
        &self.motion
    }

    /// Whether the bodies stay and their images are copies.
    pub fn copy(&self) -> bool {
        self.copy
    }

    /// The references: the bodies, then those of the motion ([`Motion::references`]).
    pub fn references(&self) -> Vec<&Reference> {
        self.bodies.iter().chain(self.motion.references()).collect()
    }

    /// Replaces reference number `index` in the order of [`TransformFeature::references`], when it is refreshed.
    ///
    /// # Preconditions
    /// `index` is below the number of references.
    pub(crate) fn set_reference(&mut self, index: usize, reference: Reference) {
        let slot = self
            .bodies
            .iter_mut()
            .chain(self.motion.references_mut())
            .nth(index)
            .unwrap_or_else(|| panic!("the transform has no reference at {index}"));
        *slot = reference;
    }

    /// The numbers the transform has as it is, to read or write: the coordinates of the vector of a translation, the
    /// distance along a direction, the angle of a rotation, the factor of a scaling.
    pub(crate) fn numbers(&mut self) -> Vec<(FeatureParameter, NumberSlot<'_>)> {
        match &mut self.motion {
            Motion::Translate(vector) => vec![
                (
                    FeatureParameter::Vector(Coordinate::X),
                    NumberSlot::length(&mut vector.x),
                ),
                (
                    FeatureParameter::Vector(Coordinate::Y),
                    NumberSlot::length(&mut vector.y),
                ),
                (
                    FeatureParameter::Vector(Coordinate::Z),
                    NumberSlot::length(&mut vector.z),
                ),
            ],
            Motion::Along { distance, .. } => vec![(FeatureParameter::Distance, NumberSlot::length(distance))],
            Motion::Rotate { angle, .. } => vec![(FeatureParameter::Angle, NumberSlot::angle(angle))],
            Motion::Scale { factor, .. } => {
                vec![(FeatureParameter::Factor, NumberSlot::Real(NumberKind::Plain, factor))]
            }
            Motion::Between { .. } => Vec::new(),
        }
    }

    /// Takes the feature into a mirror image, for its copy under a reflection: a rotation turns the other way about the
    /// image of its axis. A translation stays: its direction or its points are resolved again, its vector is a number.
    pub(crate) fn reflect(&mut self) {
        if let Motion::Rotate { flip, .. } = &mut self.motion {
            *flip = !*flip;
        }
    }

    /// Regenerates the transform, by one rule for a rigid motion and a scaling ([`pm_topology::World::transform_body`]):
    ///
    /// 1. **Resolving** in the input: the bodies by the common rules ([`Regeneration::resolve_bodies`]), then the
    ///    motion ([`Motion::resolved`]). An object of the motion on a body that moves counts where it is before.
    /// 2. **Moving**, per body in the order of their names:
    ///    - without `copy` the body itself is moved ([`pm_topology::World::transform_body`]): it keeps its ID, its
    ///      place among the bodies and every name, so that later references find it where it went. The placement of a
    ///      cosmetic thread on a hole of the body moves with it ([`crate::ThreadEntry`]).
    ///    - with `copy` the body stays and its image is a new body after the others, named as the image of a mirror:
    ///      the body and every face `Copy` of its original ([`crate::copies::image`]). The copy takes the looks and the
    ///      cosmetic threads of its original.
    /// 3. **Naming** at the end of the feature, as for every feature: the edges and vertices of a copy get their names
    ///    from the faces around them.
    ///
    /// An image is never united with another body, also where it touches or overlaps one.
    ///
    /// # Errors
    /// [`ParameterError::TooFewBodies`] if the references name no body; [`FeatureError::Reference`] for a body that
    /// does not resolve; those of [`Motion::resolved`]; [`OperationError::Image`] for a body without an image under a
    /// scaling (e.g. with a blend), naming the object.
    ///
    /// # Cost
    /// The resolutions; per body its image, O(objects of the body) plus O(faces of the world) to find them, and a copy
    /// of it with `copy`; the threads per moved body ([`crate::ThreadEntry::holes`]).
    pub fn regenerate(&self, ctx: &mut Regeneration<'_>) -> Result<(), FeatureError> {
        let bodies: Vec<BodyId> = ctx
            .resolve_bodies(0..self.bodies.len())?
            .into_iter()
            .map(|(_, body)| body)
            .collect();
        if bodies.is_empty() {
            return Err(FeatureError::Parameter(ParameterError::TooFewBodies { count: 0 }));
        }
        let motion = self.motion.resolved(ctx, self.bodies.len())?;
        if self.copy {
            let copy = CopyOf {
                owner: ctx.feature().clone(),
                instance: None,
            };
            ctx.state_mut().propagate(copy.owner.clone());
            copy_threads(ctx.state_mut(), &bodies, &motion, &copy);
            for &body in &bodies {
                image(ctx, body, &motion, None).map_err(|e| image_failure(ctx.state().world(), e))?;
            }
        } else {
            let state = ctx.state_mut();
            for &body in &bodies {
                state
                    .world_mut()
                    .transform_body(body, &motion)
                    .map_err(|e| image_failure(state.world(), e))?;
            }
            state.move_threads(&bodies, &motion);
        }
        Ok(())
    }
}
