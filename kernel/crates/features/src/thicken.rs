//! The thicken feature: sheets of the part made solids of a thickness ([`OperationsWorld::thicken`]): the solid between
//! the skin in front of a sheet and the one behind it, closed by a side face per boundary edge. The solid takes the
//! place of its sheet and has its name.

use std::cmp::Ordering;

use pm_naming::{Name, Reference, Token};
use pm_numerics::compare_exact;
use pm_operations::prelude::*;
use pm_operations::{ThickenCell, ThickenError};
use pm_topology::{BodyId, BodyKind};

use crate::error::{FeatureError, OperationError, OperationFailure, OperationKind, ParameterError};
use crate::feature::FeatureHeader;
use crate::offset_surface::skin_objects;
use crate::parameter::{FeatureParameter, NumberSlot};
use crate::regeneration::Regeneration;

/// On which side of a sheet a thicken feature adds its thickness.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum ThickenSide {
    /// In front of the sheet, on the side its faces face.
    Front,
    /// Behind the sheet.
    Behind,
    /// On both sides, the thickness on each.
    Both,
}

/// Sheets of the part thickened into solids.
///
/// Invariant: at least one reference. Established by [`ThickenFeature::new`]. That the thickness is positive is
/// checked when it regenerates.
///
/// # Cost
/// The header, the thickness, the side and a pointer per sheet: about 60 bytes plus 8 per sheet.
#[derive(Clone, Debug, PartialEq)]
pub struct ThickenFeature {
    header: FeatureHeader,
    sheets: Vec<Reference>,
    thickness: f64,
    side: ThickenSide,
}

impl ThickenFeature {
    /// The feature named `name` (e.g. Thicken 1, drawn with [`crate::Part::new_feature_name`]), not suppressed.
    ///
    /// # Parameters
    /// - `name`: the name of the feature.
    /// - `sheets`: references to the sheets to thicken.
    /// - `thickness`: the thickness on the side, or on each of both, in mm.
    /// - `side`: on which side of the sheets it lies.
    ///
    /// # Returns
    /// The feature; nothing is resolved or checked before it regenerates.
    ///
    /// # Preconditions
    /// At least one reference.
    ///
    /// # Examples
    /// ```
    /// use pm_features::{ThickenFeature, ThickenSide};
    /// use pm_naming::{EntityKind, Name, Reference, Token};
    ///
    /// let name = Name::numbered(None, Token::Thicken, 1);
    /// let sheet = Reference::restore(EntityKind::Body, Name::numbered(None, Token::Body, 1));
    /// let thicken = ThickenFeature::new(name.clone(), vec![sheet.clone()], 3.0, ThickenSide::Both);
    /// assert_eq!(thicken.header().name(), &name);
    /// assert_eq!(thicken.sheets(), &[sheet][..]);
    /// assert_eq!((thicken.thickness(), thicken.side()), (3.0, ThickenSide::Both));
    /// ```
    pub fn new(name: Name, sheets: Vec<Reference>, thickness: f64, side: ThickenSide) -> ThickenFeature {
        assert!(!sheets.is_empty(), "a thicken feature thickens at least one sheet");
        ThickenFeature {
            header: FeatureHeader::new(name),
            sheets,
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

    /// The numbers the feature has, to read or write: the thickness.
    pub(crate) fn numbers(&mut self) -> Vec<(FeatureParameter, NumberSlot<'_>)> {
        vec![(FeatureParameter::Thickness, NumberSlot::length(&mut self.thickness))]
    }

    /// The references to the sheets to thicken.
    pub fn sheets(&self) -> &[Reference] {
        &self.sheets
    }

    /// The thickness on the side, or on each of both, in mm.
    pub fn thickness(&self) -> f64 {
        self.thickness
    }

    /// On which side of the sheets the thickness lies.
    pub fn side(&self) -> ThickenSide {
        self.side
    }

    /// The references: the sheets.
    pub fn references(&self) -> Vec<&Reference> {
        self.sheets.iter().collect()
    }

    /// Replaces reference number `index` in the order of [`ThickenFeature::references`], when it is refreshed.
    ///
    /// # Preconditions
    /// `index` is below the number of references.
    pub(crate) fn set_reference(&mut self, index: usize, reference: Reference) {
        *self
            .sheets
            .get_mut(index)
            .unwrap_or_else(|| panic!("the thicken feature has no reference at {index}")) = reference;
    }

    /// Regenerates the feature:
    ///
    /// 1. **Checking** the thickness: above 0 and finite.
    /// 2. **Resolving** every reference to a body, double hits removed; each has to be a sheet.
    /// 3. **Thickening** each sheet ([`OperationsWorld::thicken`]) by the thickness in front, behind or on both sides:
    ///    the solid between its two skins, under the name of the sheet. The faces on a new skin are `Front(source)`
    ///    and `Back(source)`, the side faces `Side(boundary edge)`; where a skin is the sheet itself, its faces keep
    ///    their names. Then side faces that lie beside each other on one surface are merged
    ///    ([`OperationsWorld::merge_faces_along`]).
    /// 4. **Naming** at the end of the feature, as for every feature: the new edges and vertices.
    ///
    /// # Errors
    /// [`ParameterError::LengthNotPositive`] for a thickness not above 0; [`FeatureError::Reference`] for a body that
    /// does not resolve; [`ParameterError::NotSheet`] for a solid; [`FeatureError::Operation`] with the error of the
    /// operation and the face, the edge or the vertex it names: a skin that fails, sides that no straight edge
    /// closes, a side face that cannot be built.
    ///
    /// # Cost
    /// The resolutions, and per sheet the operation: two skins and a side face per boundary edge.
    pub fn regenerate(&self, ctx: &mut Regeneration<'_>) -> Result<(), FeatureError> {
        let positive =
            compare_exact(self.thickness, 0.0, "a thickness as given, checked against zero") == Ordering::Greater;
        if !positive || !self.thickness.is_finite() {
            return Err(FeatureError::Parameter(ParameterError::LengthNotPositive {
                length: self.thickness,
            }));
        }
        let mut sheets: Vec<(Name, BodyId)> = Vec::new();
        for hit in ctx.resolve_bodies(0..self.sheets.len())? {
            if !sheets.iter().any(|(_, body)| *body == hit.1) {
                sheets.push(hit);
            }
        }
        let world = ctx.input().world();
        if let Some((name, _)) = sheets
            .iter()
            .find(|(_, body)| world.body(*body).kind() != BodyKind::Sheet)
        {
            return Err(FeatureError::Parameter(ParameterError::NotSheet { body: name.clone() }));
        }
        let (front, behind) = match self.side {
            ThickenSide::Front => (self.thickness, 0.0),
            ThickenSide::Behind => (0.0, self.thickness),
            ThickenSide::Both => (self.thickness, self.thickness),
        };
        let creator = ctx.creator().clone();
        for (_, sheet) in sheets {
            let name = |cell: ThickenCell<'_>| match cell {
                ThickenCell::Front(source) => creator.created(Token::Front, vec![source.clone()]),
                ThickenCell::Behind(source) => creator.created(Token::Back, vec![source.clone()]),
                ThickenCell::Side { name, .. } => creator.created(Token::Side, name.into_iter().cloned().collect()),
            };
            let thickened = ctx.operation(OperationKind::Thicken, |world| {
                world.thicken(sheet, front, behind, name)
            });
            match thickened {
                Ok(done) => {
                    ctx.operation(OperationKind::MergeFaces, |world| world.merge_faces_along(&done.edges));
                }
                Err(error) => {
                    let world = ctx.state().world();
                    let objects = match error {
                        ThickenError::Skin(error) => skin_objects(world, error),
                        ThickenError::SideFails(edge) => world.edge_name(edge).into_iter().collect(),
                        ThickenError::SidesDoNotClose(vertex) => world.vertex_name(vertex).into_iter().collect(),
                    };
                    return Err(FeatureError::Operation(OperationFailure {
                        operation: OperationKind::Thicken,
                        error: OperationError::Thicken(error),
                        objects,
                        position: None,
                    }));
                }
            }
        }
        Ok(())
    }
}
