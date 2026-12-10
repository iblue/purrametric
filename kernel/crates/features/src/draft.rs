//! The draft feature: faces of solids tilted to a draft angle against a pull direction, about the curve in which they
//! cross a neutral plane, so that the part can leave a mould along the pull ([`OperationsWorld::draft_faces`]: each
//! face chosen carried onto its drafted surface, every other face at rest, the faces around them grown or cut back to
//! meet them). Every face keeps its name, a step face is named after the edge it stands on, and each result keeps the
//! name of its solid.

use pm_geometric_algorithms::Draft;
use pm_naming::{Name, Reference, Token};
use pm_operations::prelude::*;
use pm_operations::{DraftError, SkinCell};
use pm_oriented_geometry::prelude::*;
use pm_topology::{BodyId, FaceId};

use crate::error::{FeatureError, OperationKind, ParameterError};
use crate::feature::FeatureHeader;
use crate::local_face::{local_failure, solids_of};
use crate::parameter::{FeatureParameter, NumberSlot};
use crate::plane_choice::PlaneChoice;
use crate::reference::{Located, Need};
use crate::regeneration::Regeneration;

/// Faces of solids tilted to a draft angle about a neutral plane.
///
/// Invariant: at least one reference to a face. Established by [`DraftFeature::new`]. That the angle lies in (0, π/2)
/// is checked when it regenerates.
///
/// # Cost
/// The header, the plane, the angle, two flags and a pointer per face: about 120 bytes plus 8 per face.
#[derive(Clone, Debug, PartialEq)]
pub struct DraftFeature {
    header: FeatureHeader,
    neutral: PlaneChoice,
    faces: Vec<Reference>,
    angle: f64,
    flip: bool,
    propagate: bool,
}

impl DraftFeature {
    /// The feature named `name` (e.g. Draft 1, drawn with [`crate::Part::new_feature_name`]), not suppressed.
    ///
    /// # Parameters
    /// - `name`: the name of the feature.
    /// - `neutral`: the neutral plane: a base plane, a planar face or a construction plane.
    /// - `faces`: references to the faces to draft, of solids.
    /// - `angle`: the draft angle, in rad, in (0, π/2).
    /// - `flip`: whether the pull runs against its rule (see [`DraftFeature::regenerate`]).
    /// - `propagate`: whether the faces joined to those chosen along smooth edges are drafted as well.
    ///
    /// # Returns
    /// The feature; nothing is resolved or checked before it regenerates.
    ///
    /// # Preconditions
    /// At least one reference to a face.
    ///
    /// # Examples
    /// ```
    /// use pm_features::{BasePlane, DraftFeature, PlaneChoice};
    /// use pm_naming::{EntityKind, Name, Reference, Token};
    ///
    /// let name = Name::numbered(None, Token::Draft, 1);
    /// let side = Reference::restore(EntityKind::Face, Name::numbered(None, Token::Face, 1));
    /// let angle = 3f64.to_radians();
    /// let feature = DraftFeature::new(name.clone(), PlaneChoice::Base(BasePlane::Top), vec![side.clone()], angle, false, true);
    /// assert_eq!(feature.header().name(), &name);
    /// assert_eq!(feature.faces(), &[side][..]);
    /// assert_eq!((feature.angle(), feature.flip(), feature.propagate()), (angle, false, true));
    /// ```
    pub fn new(
        name: Name,
        neutral: PlaneChoice,
        faces: Vec<Reference>,
        angle: f64,
        flip: bool,
        propagate: bool,
    ) -> DraftFeature {
        assert!(!faces.is_empty(), "a draft feature drafts at least one face");
        DraftFeature {
            header: FeatureHeader::new(name),
            neutral,
            faces,
            angle,
            flip,
            propagate,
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

    /// The neutral plane.
    pub fn neutral(&self) -> &PlaneChoice {
        &self.neutral
    }

    /// The references to the faces to draft, each resolved with [`crate::Need::Many`].
    pub fn faces(&self) -> &[Reference] {
        &self.faces
    }

    /// The draft angle, in rad.
    pub fn angle(&self) -> f64 {
        self.angle
    }

    /// Whether the pull runs against its rule.
    pub fn flip(&self) -> bool {
        self.flip
    }

    /// Whether the faces joined to those chosen along smooth edges are drafted as well.
    pub fn propagate(&self) -> bool {
        self.propagate
    }

    /// The numbers the feature has, to read or write: the draft angle.
    pub(crate) fn numbers(&mut self) -> Vec<(FeatureParameter, NumberSlot<'_>)> {
        vec![(FeatureParameter::Draft, NumberSlot::angle(&mut self.angle))]
    }

    /// The references: the face or construction plane of the neutral plane ([`PlaneChoice::On`]), then the faces.
    pub fn references(&self) -> Vec<&Reference> {
        self.neutral.reference().into_iter().chain(&self.faces).collect()
    }

    /// Replaces reference number `index` in the order of [`DraftFeature::references`], when it is refreshed.
    ///
    /// # Preconditions
    /// `index` is below the number of references.
    pub(crate) fn set_reference(&mut self, index: usize, reference: Reference) {
        let face = match self.neutral.reference_mut() {
            Some(plane) if index == 0 => {
                *plane = reference;
                return;
            }
            Some(_) => index - 1,
            None => index,
        };
        *self
            .faces
            .get_mut(face)
            .unwrap_or_else(|| panic!("the draft feature has no reference at {index}")) = reference;
    }

    /// Regenerates the feature:
    ///
    /// 1. **Checking** the angle: in (0, π/2) ([`ParameterError::check_draft_angle`]).
    /// 2. **The plane and the pull:** the neutral plane chosen in the input ([`PlaneChoice`]: a base plane, a planar
    ///    face resolved with [`crate::Need::One`], or a construction plane); the pull is its normal, against it for a face
    ///    (whose normal points out of the material, so that the part narrows away from the face), and the other way
    ///    with `flip`.
    /// 3. **Resolving** every face with [`crate::Need::Many`], double hits removed; with `propagate` their smooth closure
    ///    ([`OrientedWorld::smooth_closure`]) joins them. The faces are grouped by their solids, in the order of the
    ///    names of the solids; each has to be a solid.
    /// 4. **The draft** of each solid ([`OperationsWorld::draft_faces`]): the faces of it drafted about the plane, every
    ///    other face at rest. Every face keeps its name, a step face is named `Side(edge)` after the edge it stands
    ///    on, and every solid of the result has the name of the solid.
    /// 5. **Replacing:** once every solid has its result, each replaces its solid. Several solids of one result keep
    ///    the one name, which the naming at the end of the feature tells apart as pieces.
    /// 6. **Naming** at the end of the feature, as for every feature: the new edges and vertices.
    ///
    /// # Errors
    /// [`ParameterError::DraftAngleOutOfRange`] for an angle outside (0, π/2) or not finite; [`FeatureError::Reference`]
    /// for the neutral plane or a face that does not resolve; [`ParameterError::NotPlanarFace`] for a neutral face that
    /// is not planar; [`ParameterError::NotSolid`] for a face of a sheet; [`ParameterError::NoNeutralCurve`] and
    /// [`ParameterError::NotDraftable`] with the face that has no drafted surface; [`ParameterError::NothingLeft`] for
    /// a solid of which nothing is left; [`FeatureError::Operation`] with the error of the local operation
    /// ([`OperationKind::OffsetSolid`]) and the face, the edge or the vertex it names (a boolean between pieces of the
    /// solid names none).
    ///
    /// # Cost
    /// The resolutions, with `propagate` the smooth closure, and per solid the draft, about the objects of the solid.
    pub fn regenerate(&self, ctx: &mut Regeneration<'_>) -> Result<(), FeatureError> {
        ParameterError::check_draft_angle(self.angle).map_err(FeatureError::Parameter)?;
        let first = usize::from(self.neutral.reference().is_some());
        let mut on_face = false;
        let plane = self.neutral.chosen(ctx.input(), |_| {
            let resolution = ctx.resolve_among(0, &PlaneChoice::KINDS, Need::One)?;
            on_face = matches!(resolution.hits[0], Located::Face(_));
            Ok(resolution)
        })?;
        let pull = if on_face != self.flip {
            -plane.normal
        } else {
            plane.normal
        };
        let mut chosen = ctx.resolve_faces(first..first + self.faces.len())?;
        let world = ctx.input().world();
        if self.propagate {
            chosen.extend(world.smooth_closure(&chosen).reachable);
        }
        let solids = solids_of(world, Vec::new(), &chosen)?;
        let draft = Draft::new(plane.origin, pull, self.angle);
        let creator = ctx.creator().clone();
        let mut replaced: Vec<BodyId> = Vec::with_capacity(solids.len());
        for (body_name, solid) in solids {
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
                    world.draft_faces(solid, &faces, &draft, name)
                })
                .map_err(|error| {
                    let world = ctx.state().world();
                    match error {
                        DraftError::NoNeutralCurve(face) => FeatureError::Parameter(ParameterError::NoNeutralCurve {
                            face: world.face(face).name().clone(),
                        }),
                        DraftError::NotDraftable(face) => FeatureError::Parameter(ParameterError::NotDraftable {
                            face: world.face(face).name().clone(),
                        }),
                        DraftError::Offset(error) => local_failure(world, error, &faces),
                    }
                })?;
            if result.is_empty() {
                return Err(FeatureError::Parameter(ParameterError::NothingLeft { body: body_name }));
            }
            replaced.push(solid);
        }
        let world = ctx.state_mut().world_mut();
        for solid in replaced {
            world.remove_body(solid);
        }
        Ok(())
    }
}
