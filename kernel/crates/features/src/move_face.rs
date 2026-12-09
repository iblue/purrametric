//! The move face feature: faces of solids moved along their normals by a distance, out of the material or into it, and
//! the faces around them grown or cut back to meet them ([`OperationsWorld::local_operation`] with the offset on the
//! faces chosen and the identity on every other face). A round beside a moved face follows it: it is taken out and
//! built again on the result with its cross section. Every face keeps its name, a step face at a tangent neighbour that
//! does not move is named after the edge it stands on, and each result keeps the name of its solid.

use pm_face_algorithms::prelude::*;
use pm_naming::{EntityKind, Name, Reference, Token};
use pm_operations::prelude::*;
use pm_operations::{FaceImage, LocalOperationError, RebuildError, SkinCell, SolidOffsetError};
use pm_oriented_geometry::prelude::*;
use pm_topology::{BodyId, BodyKind, FaceId, World};

use crate::error::{FeatureError, OperationError, OperationFailure, OperationKind, ParameterError};
use crate::feature::FeatureHeader;
use crate::offset_surface::skin_objects;
use crate::parameter::{FeatureParameter, NumberSlot, ParameterGeometry, ParameterLocation};
use crate::reference::{Located, Need};
use crate::regeneration::Regeneration;

/// Faces of solids moved along their normals by a distance.
///
/// Invariant: at least one reference. Established by [`MoveFaceFeature::new`]. That the distance is positive is checked
/// when it regenerates.
///
/// # Cost
/// The header, the distance, the flag and a pointer per reference: about 60 bytes plus 8 per reference.
#[derive(Clone, Debug, PartialEq)]
pub struct MoveFaceFeature {
    header: FeatureHeader,
    faces: Vec<Reference>,
    distance: f64,
    flip: bool,
}

impl MoveFaceFeature {
    /// The feature named `name` (e.g. MoveFace 1, drawn with [`crate::Part::new_feature_name`]), not suppressed.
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

    /// The numbers the feature has, to read or write: the distance the faces move.
    pub(crate) fn numbers(&mut self) -> Vec<(FeatureParameter, NumberSlot<'_>)> {
        vec![(FeatureParameter::Distance, NumberSlot::length(&mut self.distance))]
    }

    /// The references to the faces to move, each resolved with [`Need::Many`].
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

    /// Regenerates the feature:
    ///
    /// 1. **Checking** the distance: above 0 and finite.
    /// 2. **Resolving** every face with [`Need::Many`], double hits removed, and grouping the faces by their solids, in
    ///    the order of the names of the solids; each has to be a solid.
    /// 3. **The local operation** on each solid ([`OperationsWorld::local_operation`]): the faces chosen on it offset
    ///    by the distance along the normal they face (against it with `flip`), every other face at rest, and the rounds
    ///    beside what changes built again on the result. Every face keeps its name, a step face is named `Side(edge)`
    ///    after the edge it stands on, and every solid of the result has the name of the solid.
    /// 4. **Replacing:** once every solid has its result, each replaces its solid. Several solids of one result keep
    ///    the one name, which the naming at the end of the feature tells apart as pieces.
    /// 5. **Naming** at the end of the feature, as for every feature: the new edges and vertices.
    ///
    /// # Errors
    /// [`ParameterError::LengthNotPositive`] for a distance not above 0 or not finite; [`FeatureError::Reference`] for
    /// a face that does not resolve; [`ParameterError::NotSolid`] for a face of a sheet;
    /// [`ParameterError::NothingLeft`] for a solid of which nothing is left; [`ParameterError::OnlyBlends`] for a
    /// solid on which every face chosen is a round, a chamfer or a face of a corner of blends;
    /// [`FeatureError::Operation`] with the error of the operation ([`OperationKind::OffsetSolid`]) and the face, the
    /// edge or the vertex it names (a boolean between pieces of the solid names none, a blend that is not built again
    /// names the blend).
    ///
    /// # Cost
    /// The resolutions, and per solid the local operation, about the objects of the solid.
    pub fn regenerate(&self, ctx: &mut Regeneration<'_>) -> Result<(), FeatureError> {
        ParameterError::check_length(self.distance).map_err(FeatureError::Parameter)?;
        let mut chosen: Vec<FaceId> = Vec::new();
        for index in 0..self.faces.len() {
            for hit in ctx.resolve(index, EntityKind::Face, Need::Many)?.hits {
                let Located::Face(face) = hit else {
                    panic!("a reference to a face resolves to faces");
                };
                if !chosen.contains(&face) {
                    chosen.push(face);
                }
            }
        }
        let world = ctx.input().world();
        let mut solids: Vec<(Name, BodyId)> = Vec::new();
        for &face in &chosen {
            let body = world.face(face).body();
            if !solids.iter().any(|(_, b)| *b == body.id()) {
                solids.push((body.name().clone(), body.id()));
            }
        }
        solids.sort();
        if let Some((name, _)) = solids
            .iter()
            .find(|(_, body)| world.body(*body).kind() != BodyKind::Solid)
        {
            return Err(FeatureError::Parameter(ParameterError::NotSolid { body: name.clone() }));
        }
        let distance = if self.flip { -self.distance } else { self.distance };
        let creator = ctx.creator().clone();
        let mut replaced: Vec<BodyId> = Vec::with_capacity(solids.len());
        for (body_name, solid) in solids {
            let image = |face: FaceId| {
                if chosen.contains(&face) {
                    FaceImage::offset(distance)
                } else {
                    FaceImage::identity()
                }
            };
            let name = |cell: SkinCell<'_>| match cell {
                SkinCell::Body => body_name.clone(),
                SkinCell::Face(source) => source.clone(),
                SkinCell::Step(source) => creator.created(Token::Side, source.into_iter().cloned().collect()),
            };
            let result = ctx
                .operation(OperationKind::OffsetSolid, |world| {
                    world.local_operation(solid, image, name)
                })
                .map_err(|error| {
                    let world = ctx.state().world();
                    let (error, objects) = match error {
                        LocalOperationError::OnlyBlends => {
                            let faces = chosen
                                .iter()
                                .filter(|&&f| world.face(f).body().id() == solid)
                                .map(|&f| world.face(f).name().clone())
                                .collect();
                            return FeatureError::Parameter(ParameterError::OnlyBlends { faces });
                        }
                        LocalOperationError::Offset(SolidOffsetError::Skin(error)) => {
                            (OperationError::Skin(error), skin_objects(world, error))
                        }
                        // The boolean ran on pieces of the solid that are gone again: its objects have no names.
                        LocalOperationError::Offset(SolidOffsetError::Boolean(error)) => {
                            (OperationError::Boolean(Box::new(error)), Vec::new())
                        }
                        LocalOperationError::Rebuild(error) => {
                            let objects = rebuild_objects(world, &error);
                            (OperationError::Rebuild(error), objects)
                        }
                    };
                    FeatureError::Operation(OperationFailure {
                        operation: OperationKind::OffsetSolid,
                        error,
                        objects,
                        position: None,
                    })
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

    /// Where the distance lies in `ctx`'s input ([`crate::Feature::parameter_locations`]): the distance as
    /// [`FeatureParameter::Distance`] on the line from the inner point of the first face chosen (the first hit of the
    /// first reference, [`FaceAlgorithmsFaceRef::inner_point`]) along the normal of that face out of the material,
    /// against it with `flip`: the value 0 lies on the face and the point at the distance is where that point of the
    /// face moves to.
    ///
    /// # Errors
    /// Those of resolving the first reference, as for [`MoveFaceFeature::regenerate`].
    ///
    /// # Cost
    /// The resolution of the first reference and an inner point of its first face.
    pub fn parameter_locations(&self, ctx: &mut Regeneration<'_>) -> Result<Vec<ParameterLocation>, FeatureError> {
        let hits = ctx.resolve(0, EntityKind::Face, Need::Many)?.hits;
        let Some(&Located::Face(face)) = hits.first() else {
            panic!("a reference to a face resolves to at least one face");
        };
        let face = ctx.input().world().face(face);
        let uv = face.inner_point();
        let normal = face.normal(uv);
        let direction = if self.flip { -normal } else { normal };
        Ok(vec![ParameterLocation {
            parameter: FeatureParameter::Distance,
            geometry: ParameterGeometry::linear(face.point(uv), direction, 1.0),
        }])
    }
}

/// The names in `world`, the state before the feature, of the blends a failed rebuild names ([`RebuildError`]); those
/// without a name are left out.
fn rebuild_objects(world: &World, error: &RebuildError) -> Vec<Name> {
    match error {
        RebuildError::InTheWay(face) | RebuildError::Lost(face) => world.face_name(*face).into_iter().collect(),
        RebuildError::Fails(faces, _) => faces.iter().filter_map(|&face| world.face_name(face)).collect(),
    }
}
