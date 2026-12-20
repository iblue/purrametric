//! The hollow feature (a shell): solids of the part turned into walls of a thickness, open at the faces chosen. The
//! walls are the difference of the solid and its offset ([`OperationsWorld::offset_solid`]): every face that stays
//! closed moves by the thickness, inwards or outwards, every face chosen to be open stays where it is; walls inside
//! are the solid minus its offset, walls outside the offset minus the solid: where the one lies in the other and their
//! boundaries meet at the open faces only, put together from their faces ([`OperationsWorld::subtract_nested`]),
//! otherwise by the boolean ([`OperationsWorld::boolean`]). The result keeps the name of the solid.

use pm_naming::{Name, Reference, Token};
use pm_operations::prelude::*;
use pm_operations::{BoolOp, FaceImage, SkinCell, SkinError, SolidOffsetError, ThickenCell};
use pm_topology::{BodyId, FaceId};

use crate::error::{FeatureError, OperationKind, ParameterError};
use crate::feature::FeatureHeader;
use crate::local_face::{offset_failure, solids_of};
use crate::parameter::{FeatureParameter, NumberSlot};
use crate::regeneration::Regeneration;

/// On which side of the faces of a solid a hollow feature lays its walls.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum HollowSide {
    /// Inside the solid: its faces stay the outside of the walls, and the solid keeps its size.
    Inside,
    /// Outside the solid: its faces become the inside of the walls, and the part grows by the thickness.
    Outside,
}

/// Solids of the part hollowed into walls of a thickness.
///
/// Invariant: at least one reference, faces to open or bodies to hollow closed. Established by
/// [`HollowFeature::new`]. That the thickness is positive is checked when it regenerates.
///
/// # Cost
/// The header, the thickness, the side and a pointer per reference: about 70 bytes plus 8 per reference.
#[derive(Clone, Debug, PartialEq)]
pub struct HollowFeature {
    header: FeatureHeader,
    faces: Vec<Reference>,
    bodies: Vec<Reference>,
    thickness: f64,
    side: HollowSide,
}

impl HollowFeature {
    /// The feature named `name` (e.g. Hollow 1, drawn with [`crate::Part::new_feature_name`]), not suppressed.
    ///
    /// # Parameters
    /// - `name`: the name of the feature.
    /// - `faces`: references to the faces to open; each solid they lie on is hollowed, open there.
    /// - `bodies`: references to solids to hollow; a solid none of the faces lies on stays closed, with a cavity.
    /// - `thickness`: the thickness of the walls, in mm.
    /// - `side`: on which side of the faces of the solids the walls lie.
    ///
    /// # Returns
    /// The feature; nothing is resolved or checked before it regenerates.
    ///
    /// # Preconditions
    /// At least one reference in `faces` or `bodies`.
    ///
    /// # Examples
    /// ```
    /// use pm_features::{HollowFeature, HollowSide};
    /// use pm_naming::{EntityKind, Name, Reference, Token};
    ///
    /// let name = Name::numbered(None, Token::Hollow, 1);
    /// let top = Reference::restore(EntityKind::Face, Name::numbered(None, Token::Face, 1));
    /// let hollow = HollowFeature::new(name.clone(), vec![top.clone()], Vec::new(), 2.0, HollowSide::Inside);
    /// assert_eq!(hollow.header().name(), &name);
    /// assert_eq!((hollow.faces(), hollow.bodies()), (&[top][..], &[][..]));
    /// assert_eq!((hollow.thickness(), hollow.side()), (2.0, HollowSide::Inside));
    /// ```
    pub fn new(
        name: Name,
        faces: Vec<Reference>,
        bodies: Vec<Reference>,
        thickness: f64,
        side: HollowSide,
    ) -> HollowFeature {
        assert!(
            !faces.is_empty() || !bodies.is_empty(),
            "a hollow feature opens at least one face or hollows at least one body"
        );
        HollowFeature {
            header: FeatureHeader::new(name),
            faces,
            bodies,
            thickness,
            side,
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

    /// The numbers the feature has, to read or write: the thickness of the walls.
    pub(crate) fn numbers(&mut self) -> Vec<(FeatureParameter, NumberSlot<'_>)> {
        vec![(FeatureParameter::Thickness, NumberSlot::length(&mut self.thickness))]
    }

    /// The references to the faces to open, each resolved with [`crate::Need::Many`].
    pub fn faces(&self) -> &[Reference] {
        &self.faces
    }

    /// The references to the solids to hollow, each resolved with [`crate::Need::Many`].
    pub fn bodies(&self) -> &[Reference] {
        &self.bodies
    }

    /// The thickness of the walls, in mm.
    pub fn thickness(&self) -> f64 {
        self.thickness
    }

    /// On which side of the faces the walls lie.
    pub fn side(&self) -> HollowSide {
        self.side
    }

    /// The references: the faces, then the bodies.
    pub fn references(&self) -> Vec<&Reference> {
        self.faces.iter().chain(&self.bodies).collect()
    }

    /// Replaces reference number `index` in the order of [`HollowFeature::references`], when it is refreshed.
    ///
    /// # Preconditions
    /// `index` is below the number of references.
    pub(crate) fn set_reference(&mut self, index: usize, reference: Reference) {
        let faces = self.faces.len();
        let slot = if index < faces {
            self.faces.get_mut(index)
        } else {
            self.bodies.get_mut(index - faces)
        };
        *slot.unwrap_or_else(|| panic!("the hollow feature has no reference at {index}")) = reference;
    }

    /// Regenerates the feature:
    ///
    /// 1. **Checking** the thickness: above 0 and finite.
    /// 2. **Resolving** every face with [`crate::Need::Many`] and every body to the solids to hollow: the solids of the faces
    ///    and the bodies, each once, in the order of their names; each has to be a solid.
    /// 3. **The offset** of each solid ([`OperationsWorld::offset_solid`]): the faces chosen on it by 0, every other
    ///    face by the thickness, against its normal for walls inside and along it for walls outside. Its faces are
    ///    named `Offset(source)` for a face that moved and `Side(source)` for one that stayed: where a face of it is
    ///    left in the result, it is the inner wall at the face `source` (the outer one for walls outside) or the rim
    ///    of the opening at `source`.
    /// 4. **The walls:** inside the solid minus its offset, outside the offset minus the solid
    ///    ([`OperationsWorld::subtract_nested`] where the one lies in the other, otherwise
    ///    [`OperationsWorld::boolean`]), with the faces that lie side by side on one surface merged. The open faces
    ///    lie on their offsets, so they leave the solid but where the walls end on them. The result has the name of
    ///    the solid. An offset of several solids loses the solid from each of them.
    /// 5. **Naming** at the end of the feature, as for every feature: the new edges and vertices.
    ///
    /// # Errors
    /// [`ParameterError::LengthNotPositive`] for a thickness not above 0; [`FeatureError::Reference`] for a face or a
    /// body that does not resolve; [`ParameterError::NotSolid`] for a sheet; [`ParameterError::EveryFaceOpen`] for a
    /// solid every face of which is chosen to be open; [`ParameterError::NoRoomForWalls`] for a solid whose offset
    /// inside has nothing left, so that the walls would fill it; [`FeatureError::Operation`] with the
    /// error of the offset ([`OperationKind::OffsetSolid`]) and the face, the edge or the vertex it names (a boolean
    /// between pieces of the offset names none), or that of the boolean.
    ///
    /// # Cost
    /// The resolutions, and per solid its offset and a boolean with it.
    pub fn regenerate(&self, ctx: &mut Regeneration<'_>) -> Result<(), FeatureError> {
        ParameterError::check_length(self.thickness).map_err(FeatureError::Parameter)?;
        let open = ctx.resolve_faces(0..self.faces.len())?;
        let first_body = self.faces.len();
        let bodies = ctx.resolve_bodies(first_body..first_body + self.bodies.len())?;
        let world = ctx.input().world();
        let solids = solids_of(world, bodies, &open)?;
        // A solid all of whose faces are open has no face left to become a wall.
        if let Some((name, _)) = solids
            .iter()
            .find(|(_, body)| world.body(*body).faces().all(|face| open.contains(&face.id())))
        {
            return Err(FeatureError::Parameter(ParameterError::EveryFaceOpen {
                body: name.clone(),
            }));
        }
        let moved = match self.side {
            HollowSide::Inside => -self.thickness,
            HollowSide::Outside => self.thickness,
        };
        let creator = ctx.creator().clone();
        let open_names: Vec<Name> = open.iter().map(|&f| world.face(f).name().clone()).collect();
        for (body_name, solid) in solids {
            let image = |face: FaceId| {
                if open.contains(&face) {
                    FaceImage::identity()
                } else {
                    FaceImage::offset(moved)
                }
            };
            let name = |cell: SkinCell<'_>| match cell {
                SkinCell::Body => body_name.clone(),
                SkinCell::Face(_, source) if open_names.contains(source) => {
                    creator.created(Token::Side, vec![source.clone()])
                }
                SkinCell::Face(_, source) => creator.created(Token::Offset, vec![source.clone()]),
                SkinCell::Step(_, source) => creator.created(Token::Side, source.into_iter().cloned().collect()),
            };
            let offset = ctx
                .operation(OperationKind::OffsetSolid, |world| {
                    let error = match world.offset_solid(solid, image, name) {
                        Err(error @ SolidOffsetError::Skin(SkinError::SurfaceEnds(_))) => error,
                        result => return result.map(Some),
                    };
                    // Across a smooth opening the steps sweep exactly the free boundary of the remaining
                    // sheet. Build them with the walls when an offset section shrinks to a Point.
                    let opening: Vec<_> = world
                        .body(solid)
                        .faces()
                        .map(|f| f.id())
                        .filter(|f| open.contains(f))
                        .collect();
                    if opening.is_empty()
                        || opening.iter().flat_map(|&f| world.face(f).lanes()).any(|lane| {
                            lane.partner().is_some_and(|p| !opening.contains(&p.face().id()))
                                && !lane.edge().is_smooth()
                        })
                    {
                        return Err(error);
                    }
                    let mut work = world.clone();
                    let [sheet] = work.delete_faces(&opening)[..] else {
                        return Err(error);
                    };
                    let (front, behind) = match self.side {
                        HollowSide::Inside => (0.0, self.thickness),
                        HollowSide::Outside => (self.thickness, 0.0),
                    };
                    let wall = work
                        .thicken(sheet, front, behind, |cell| match cell {
                            ThickenCell::Front(source) | ThickenCell::Behind(source) => {
                                creator.created(Token::Offset, vec![source.clone()])
                            }
                            ThickenCell::Side { name, .. } => {
                                creator.created(Token::Side, name.into_iter().cloned().collect())
                            }
                        })
                        .map_err(|_| error)?;
                    work.merge_faces_along(&wall.edges);
                    *world = work;
                    Ok(None)
                })
                .map_err(|error| offset_failure(ctx.state().world(), error))?;
            let Some(offset) = offset else { continue };
            match self.side {
                HollowSide::Inside if offset.is_empty() => {
                    return Err(FeatureError::Parameter(ParameterError::NoRoomForWalls {
                        body: body_name,
                    }));
                }
                HollowSide::Inside => walls_between(ctx, solid, &offset)?,
                HollowSide::Outside => {
                    // Every solid of the offset loses the solid; all but the last take a copy of it.
                    for (k, &outer) in offset.iter().enumerate() {
                        let inner = if k + 1 == offset.len() {
                            solid
                        } else {
                            ctx.state_mut().world_mut().copy_body(solid)
                        };
                        walls_between(ctx, outer, &[inner])?;
                    }
                }
            }
        }
        Ok(())
    }
}

/// The walls between `outer` and the solids `inner`, their difference, in the place of `outer`: built from the faces of
/// both where a single inner solid lies in the outer one ([`OperationsWorld::subtract_nested`]), otherwise the boolean.
///
/// # Errors
/// Those of the boolean ([`Regeneration::boolean`]).
fn walls_between(ctx: &mut Regeneration<'_>, outer: BodyId, inner: &[BodyId]) -> Result<(), FeatureError> {
    let built = match inner {
        [inner] => ctx.operation(OperationKind::Boolean, |world| world.subtract_nested(outer, *inner)),
        _ => false,
    };
    if !built {
        ctx.boolean(outer, inner, BoolOp::Subtract)?;
    }
    Ok(())
}
