//! The offset surface feature: faces of the part moved by a distance along their normals, as a new sheet per
//! connected piece of them ([`OperationsWorld::offset_faces`]). The faces chosen stay as they are; the sheets have their
//! topology on the offsets of their surfaces.

use pm_naming::{Name, Reference, Token};
use pm_operations::prelude::*;
use pm_operations::{OffsetFacesError, Skin, SkinCell, SkinError, SkinFace};
use pm_topology::{FaceId, World};

use crate::error::{FeatureError, OperationError, OperationFailure, OperationKind, ParameterError};
use crate::feature::FeatureHeader;
use crate::held_references::feature_accessors;
use crate::parameter::{FeatureParameter, NumberSlot};
use crate::regeneration::Regeneration;

/// Faces offset by a distance as new sheets, one per connected piece.
///
/// Invariant: at least one reference. Established by [`OffsetSurfaceFeature::new`]. That the distance is not below 0
/// is checked when it regenerates.
///
/// # Cost
/// The header, the distance, the side and a pointer per face: about 60 bytes plus 8 per face.
#[derive(Clone, Debug, PartialEq)]
pub struct OffsetSurfaceFeature {
    header: FeatureHeader,
    faces: Vec<Reference>,
    distance: f64,
    flip: bool,
}

feature_accessors!(
    /// The references: the faces.
    OffsetSurfaceFeature { faces }
);

impl OffsetSurfaceFeature {
    /// The feature named `name` (e.g. OffsetSurface 1, drawn with [`crate::Part::new_feature_name`]), not suppressed.
    ///
    /// # Parameters
    /// - `name`: the name of the feature.
    /// - `faces`: references to the faces to offset, of sheets or of solids.
    /// - `distance`: how far the new sheet lies from them, in mm; at 0 it is a copy of them.
    /// - `flip`: whether it lies behind the faces; otherwise on the side they face.
    ///
    /// # Returns
    /// The feature; nothing is resolved or checked before it regenerates.
    ///
    /// # Preconditions
    /// At least one reference.
    ///
    /// # Examples
    /// ```
    /// use pm_features::OffsetSurfaceFeature;
    /// use pm_naming::{EntityKind, Name, Reference, Token};
    ///
    /// let name = Name::numbered(None, Token::OffsetSurface, 1);
    /// let face = Reference::restore(EntityKind::Face, Name::numbered(None, Token::Face, 1));
    /// let offset = OffsetSurfaceFeature::new(name.clone(), vec![face.clone()], 3.0, false);
    /// assert_eq!(offset.header().name(), &name);
    /// assert_eq!((offset.faces(), offset.distance(), offset.flip()), (&[face][..], 3.0, false));
    /// ```
    pub fn new(name: Name, faces: Vec<Reference>, distance: f64, flip: bool) -> OffsetSurfaceFeature {
        assert!(!faces.is_empty(), "an offset surface feature offsets at least one face");
        OffsetSurfaceFeature {
            header: FeatureHeader::new(name),
            faces,
            distance,
            flip,
        }
    }

    /// The numbers the feature has, to read or write: the distance of the offset.
    pub(crate) fn numbers(&mut self) -> Vec<(FeatureParameter, NumberSlot<'_>)> {
        vec![(FeatureParameter::Distance, NumberSlot::length(&mut self.distance))]
    }

    /// The references to the faces to offset, each resolved with [`crate::Need::Many`].
    pub fn faces(&self) -> &[Reference] {
        &self.faces
    }

    /// How far the new sheet lies from the faces, in mm.
    pub fn distance(&self) -> f64 {
        self.distance
    }

    /// Whether the new sheet lies behind the faces instead of on the side they face.
    pub fn flip(&self) -> bool {
        self.flip
    }

    /// Regenerates the feature:
    ///
    /// 1. **Checking** the distance: not below 0 and finite.
    /// 2. **Resolving:** every reference with [`crate::Need::Many`] to faces, double hits removed.
    /// 3. **The skin** ([`sheets_beside`]) at the distance, on the side the faces face or, flipped,
    ///    behind them: a new sheet `Body()` per connected piece of the faces chosen, with a face `Face(source)` per
    ///    face that keeps a region there, on the offset of its surface; every edge where the offsets of its faces
    ///    meet, every vertex where its edges meet. A round no wider than the distance has no face in the new sheet. At
    ///    the distance 0 every image is the object itself: the sheets are a copy of the faces.
    /// 4. **Naming** at the end of the feature, as for every feature: the edges and the vertices of the new sheets, and
    ///    the sheets where there are several.
    ///
    /// # Errors
    /// [`ParameterError::DistanceNegative`] for a distance below 0 or not finite; [`FeatureError::Reference`] for a
    /// face that does not resolve; [`FeatureError::Operation`] with the error of the operation and the face, the edge
    /// or the vertex it names: a distance that leaves nothing of any face, a surface without an offset at the distance,
    /// an edge that keeps no length or is lost, a vertex whose edges no longer meet in one point.
    ///
    /// # Cost
    /// The resolutions, and the operation: per face an offset of its surface, per sharp edge an intersection.
    pub fn regenerate(&self, ctx: &mut Regeneration<'_>) -> Result<(), FeatureError> {
        ParameterError::check_distance(self.distance).map_err(FeatureError::Parameter)?;
        let faces = ctx.resolve_faces(0..self.faces.len())?;
        let distance = if self.flip { -self.distance } else { self.distance };
        sheets_beside(ctx, &faces, distance).map(|_| ())
    }
}

/// The offset of `faces` by `distance` along their normals ([`OperationsWorld::offset_faces`]) as new sheets of the
/// feature, one `Body()` per connected piece of them, each Face `Face(source)` after the Face it is the image of. At
/// the distance 0 they are a copy of the Faces.
///
/// # Preconditions
/// At least one Face, each named once; `distance` is finite.
///
/// # Errors
/// [`FeatureError::Operation`] with [`OperationKind::OffsetFaces`], the error of the operation and the face, the edge or
/// the vertex it names.
///
/// # Cost
/// That of the operation: per face an offset of its surface, per sharp edge an intersection; at the distance 0 a copy.
pub(crate) fn sheets_beside(
    ctx: &mut Regeneration<'_>,
    faces: &[FaceId],
    distance: f64,
) -> Result<Vec<Skin>, FeatureError> {
    let creator = ctx.creator().clone();
    let name = |cell: SkinCell<'_>| match cell {
        SkinCell::Body => creator.created(Token::Body, Vec::new()),
        SkinCell::Face(_, source) => creator.created(Token::Face, vec![source.clone()]),
        SkinCell::Step(_, source) => creator.created(Token::Side, source.into_iter().cloned().collect()),
    };
    ctx.operation(OperationKind::OffsetFaces, |world| {
        world.offset_faces(faces, distance, name)
    })
    .map_err(|error| {
        let world = ctx.state().world();
        let objects = match error {
            OffsetFacesError::NothingLeft { face, .. } => world.face_name(face).into_iter().collect(),
            OffsetFacesError::Skin(error) => skin_objects(world, error),
        };
        FeatureError::Operation(OperationFailure {
            operation: OperationKind::OffsetFaces,
            error: OperationError::OffsetFaces(error),
            objects,
            position: None,
        })
    })
}

/// The names of the objects a failed skin names ([`SkinError`]): the face whose surface has no offset, the edge that
/// collapses, is lost or steps, the vertex that splits or beside which the offsets overlap at the boundary, the two
/// faces whose images cut each other (a step face by its step edge); those without a name yet are left out.
pub(crate) fn skin_objects(world: &World, error: SkinError) -> Vec<Name> {
    let named = match error {
        SkinError::SurfaceEnds(face) | SkinError::LoopsPass(face) | SkinError::Unclosed(face) => {
            vec![world.face_name(face)]
        }
        SkinError::Collapses(edge) | SkinError::EdgeLost(edge) | SkinError::Steps(edge) => vec![world.edge_name(edge)],
        SkinError::VertexSplits(vertex) | SkinError::VertexEnds { vertex, .. } | SkinError::OverlapsAtRim(vertex) => {
            vec![world.vertex_name(vertex)]
        }
        SkinError::Crosses(a, b) if a == b => vec![skin_face_name(world, a)],
        SkinError::Crosses(a, b) => vec![skin_face_name(world, a), skin_face_name(world, b)],
    };
    named.into_iter().flatten().collect()
}

/// The name of what the face `of` of a skin comes from: the face it is the image of, the edge it stands over; none
/// where that has no name yet.
pub(crate) fn skin_face_name(world: &World, of: SkinFace) -> Option<Name> {
    match of {
        SkinFace::Image(face) => world.face_name(face),
        SkinFace::Step(edge) => world.edge_name(edge),
    }
}
