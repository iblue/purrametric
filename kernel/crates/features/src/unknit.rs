//! The unknit feature: Faces taken off their Bodies as sheets of their own ([`OperationsWorld::unknit`]), or copies of
//! them ([`sheets_beside`]), the inverse of a knit. No geometry changes and every Face keeps its name, so that a knit of
//! the sheets gives the Body back.

use std::collections::BTreeSet;

use pm_naming::{Name, Reference, Token};
use pm_operations::prelude::*;
use pm_topology::FaceId;

use crate::error::{FeatureError, OperationKind, ParameterError};
use crate::feature::FeatureHeader;
use crate::held_references::feature_accessors;
use crate::offset_surface::sheets_beside;
use crate::regeneration::Regeneration;

/// Faces taken off their Bodies, and Bodies taken apart into their Faces, as sheets.
///
/// Invariant: at least one reference in `faces` or `bodies`. Established by [`UnknitFeature::new`].
///
/// # Cost
/// The header, the two options and a pointer per reference: about 60 bytes plus 8 per reference.
#[derive(Clone, Debug, PartialEq)]
pub struct UnknitFeature {
    header: FeatureHeader,
    faces: Vec<Reference>,
    bodies: Vec<Reference>,
    together: bool,
    keep: bool,
}

feature_accessors!(
    /// The references: the Faces, then the Bodies.
    UnknitFeature { faces, bodies }
);

impl UnknitFeature {
    /// The feature named `name` (e.g. Unknit 1, drawn with [`crate::Part::new_feature_name`]), not suppressed.
    ///
    /// # Parameters
    /// - `name`: the name of the feature.
    /// - `faces`: references to the Faces to take off, of solids or sheets.
    /// - `bodies`: references to Bodies every Face of which comes apart.
    /// - `together`: whether Faces of `faces` that share an Edge stay one sheet; otherwise each is a sheet of its own.
    /// - `keep`: whether the Bodies stay as they are and the sheets are copies.
    ///
    /// # Returns
    /// The feature; nothing is resolved or checked before it regenerates.
    ///
    /// # Preconditions
    /// At least one reference in `faces` or `bodies`.
    ///
    /// # Examples
    /// ```
    /// use pm_features::UnknitFeature;
    /// use pm_naming::{EntityKind, Name, Reference, Token};
    ///
    /// let name = Name::numbered(None, Token::Unknit, 1);
    /// let top = Name::created(Name::numbered(None, Token::Extrude, 1), Token::End, Vec::new());
    /// let faces = vec![Reference::restore(EntityKind::Face, top)];
    /// let unknit = UnknitFeature::new(name.clone(), faces.clone(), Vec::new(), true, false);
    /// assert_eq!(unknit.header().name(), &name);
    /// assert_eq!((unknit.faces(), unknit.bodies()), (&faces[..], &[][..]));
    /// assert!(unknit.together() && !unknit.keep());
    /// ```
    pub fn new(name: Name, faces: Vec<Reference>, bodies: Vec<Reference>, together: bool, keep: bool) -> UnknitFeature {
        assert!(
            !faces.is_empty() || !bodies.is_empty(),
            "an unknit feature takes at least one face off or one body apart"
        );
        UnknitFeature {
            header: FeatureHeader::new(name),
            faces,
            bodies,
            together,
            keep,
        }
    }

    /// The references to the Faces to take off, each resolved with [`crate::Need::Many`].
    pub fn faces(&self) -> &[Reference] {
        &self.faces
    }

    /// The references to the Bodies to take apart, each resolved with [`crate::Need::Many`].
    pub fn bodies(&self) -> &[Reference] {
        &self.bodies
    }

    /// Whether chosen Faces that share an Edge stay one sheet.
    pub fn together(&self) -> bool {
        self.together
    }

    /// Whether the Bodies stay as they are and the sheets are copies.
    pub fn keep(&self) -> bool {
        self.keep
    }

    /// Regenerates the feature:
    ///
    /// 1. **Resolving:** the Faces and the Bodies, double hits removed. A Face of a chosen Body comes apart with it, and
    ///    choosing it as well changes nothing.
    /// 2. **Taking off** ([`OperationsWorld::unknit`]), without `keep`:
    ///
    ///    | Chosen | The sheets | The Body |
    ///    |---|---|---|
    ///    | Faces | `Body()` of the feature, one per connected piece where `together`, else one per Face | a sheet of the Faces left, with its name; gone where none is |
    ///    | a Body | one per Face, pieces of the Body with its name, so that a reference to the Body names all of them | taken apart |
    ///
    ///    A sheet from which nothing comes off stays as it is. **Copying** ([`sheets_beside`] at the distance 0), with
    ///    `keep`: the Bodies stay, and the sheets are `Body()` of the feature with a Face `Face(source)` per Face, taken
    ///    apart as above.
    /// 3. **Naming** at the end of the feature, as for every feature: the Faces keep their names; the two Edges an Edge
    ///    became, the Vertices and the sheets are told apart by the Faces they lie at.
    ///
    /// # Errors
    /// [`FeatureError::Reference`] for a reference that does not resolve; [`ParameterError::NothingToUnknit`] where every
    /// Face and Body chosen is a sheet of its own already; with `keep` those of [`sheets_beside`].
    ///
    /// # Cost
    /// The resolutions, and the operation: O(L log L) for the L Lanes of the Faces, and per Body O(Faces of the World);
    /// with `keep` a copy of every Face.
    pub fn regenerate(&self, ctx: &mut Regeneration<'_>) -> Result<(), FeatureError> {
        let chosen = ctx.resolve_faces(0..self.faces.len())?;
        let bodies = ctx.resolve_bodies(self.faces.len()..self.faces.len() + self.bodies.len())?;
        let input = ctx.input().world();
        let apart: Vec<FaceId> = bodies
            .iter()
            .flat_map(|&(_, body)| input.body(body).faces().map(|face| face.id()))
            .collect();
        let within: BTreeSet<FaceId> = apart.iter().copied().collect();
        let faces: Vec<FaceId> = chosen.iter().copied().filter(|face| !within.contains(face)).collect();
        if self.keep {
            let all: Vec<FaceId> = faces.iter().chain(&apart).copied().collect();
            let split: Vec<FaceId> = sheets_beside(ctx, &all, 0.0)?
                .iter()
                .flat_map(|sheet| sheet.faces.iter())
                .filter(|(source, _)| !self.together || within.contains(source))
                .map(|&(_, copy)| copy)
                .collect();
            ctx.operation(OperationKind::Unknit, |world| world.unknit(&split, false, Name::clone));
            return Ok(());
        }
        let creator = ctx.creator().clone();
        let sheets = ctx.operation(OperationKind::Unknit, |world| {
            let mut sheets = world.unknit(&apart, false, Name::clone);
            sheets.extend(world.unknit(&faces, self.together, |_| creator.created(Token::Body, Vec::new())));
            sheets
        });
        if sheets.is_empty() {
            let names = faces.iter().map(|&face| input.face(face).name().clone());
            return Err(FeatureError::Parameter(ParameterError::NothingToUnknit(
                names.chain(bodies.iter().map(|(name, _)| name.clone())).collect(),
            )));
        }
        Ok(())
    }
}
