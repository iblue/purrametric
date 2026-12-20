//! The Split Line feature: the Faces of a Surface Sketch, as they are when it regenerates, split along its curves as
//! the regions of the sketch split them; the new Edges are named after the entities lying on them.

use pm_naming::{EntityKind, Name, Reference, Token};

use crate::error::{FeatureError, OperationKind, ParameterError};
use crate::feature::FeatureHeader;
use crate::reference::{Located, Need, ReferenceError};
use crate::regeneration::Regeneration;
use crate::sketch_feature::faces_in_input;
use crate::surface_regions::PiecesUnderRegions;

/// The Faces of a Surface Sketch split along its curves.
///
/// Invariant: one reference; its kind is checked when the feature regenerates. Established by
/// [`SplitLineFeature::new`].
#[derive(Clone, Debug, PartialEq)]
pub struct SplitLineFeature {
    header: FeatureHeader,
    sketch: Reference,
}

impl SplitLineFeature {
    /// The feature named `name` (e.g. Split Line 1, drawn with [`crate::Part::new_feature_name`]), not suppressed.
    ///
    /// # Parameters
    /// - `name`: the name of the feature.
    /// - `sketch`: the reference to the Surface Sketch whose curves split its Faces.
    ///
    /// # Returns
    /// The feature; nothing is resolved or checked before it regenerates.
    ///
    /// # Examples
    /// ```
    /// use pm_features::SplitLineFeature;
    /// use pm_naming::{EntityKind, Name, Reference, Token};
    ///
    /// let name = Name::numbered(None, Token::SplitLine, 1);
    /// let sketch = Reference::restore(EntityKind::Sketch, Name::numbered(None, Token::SurfaceSketch, 1));
    /// let feature = SplitLineFeature::new(name.clone(), sketch.clone());
    /// assert_eq!((feature.header().name(), feature.sketch()), (&name, &sketch));
    /// ```
    pub fn new(name: Name, sketch: Reference) -> SplitLineFeature {
        SplitLineFeature {
            header: FeatureHeader::new(name),
            sketch,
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

    /// The reference to the Surface Sketch, resolved with [`Need::One`].
    pub fn sketch(&self) -> &Reference {
        &self.sketch
    }

    /// The references: the sketch.
    pub fn references(&self) -> Vec<&Reference> {
        vec![&self.sketch]
    }

    /// Replaces reference number `index` in the order of [`SplitLineFeature::references`], when it is refreshed.
    ///
    /// # Preconditions
    /// `index` is 0.
    pub(crate) fn set_reference(&mut self, index: usize, reference: Reference) {
        assert_eq!(index, 0, "the split line feature has one reference, the sketch");
        self.sketch = reference;
    }

    /// Regenerates the feature:
    ///
    /// 1. **Resolving** the sketch with [`Need::One`]; it is a Surface Sketch.
    /// 2. **The Faces** as they are in the input of this feature ([`faces_in_input`]), with the images the sketch drew
    ///    with its own flat; where nothing changed them since the sketch, the pieces under its regions are the regions.
    /// 3. **Splitting** ([`PiecesUnderRegions::split`]): the images between pieces under two different regions of the
    ///    sketch, or under a region and under none, are imprinted into the Faces, the boundary of the Faces of the
    ///    sketch included where a Face extends beyond it; a curve with an end inside the Faces, one on an Edge of the
    ///    Faces, and an Edge made since the sketch split nothing.
    /// 4. **Naming:** every new Edge is named, in the role [`Token::SplitLine`], after the entities lying on it, or, on
    ///    the boundary of the Faces of the sketch along a join, which no entity lies on, after the Edge of that join;
    ///    the pieces of the Faces and of their Edges, and the new Vertices, are named at the end of the feature, as for
    ///    every feature.
    ///
    /// # Errors
    /// [`FeatureError::Reference`] with index 0 for a reference that is not to a sketch or does not resolve, for a
    /// sketch that is no Surface Sketch ([`ReferenceError::WrongKind`]), and those of [`faces_in_input`]; those of
    /// [`PiecesUnderRegions::split`]; [`ParameterError::NothingSplit`] where no curve splits a Face, also where no
    /// Face of the sketch is left with its Surface.
    ///
    /// # Cost
    /// The resolutions of the sketch and its Faces, and [`PiecesUnderRegions::split`].
    pub fn regenerate(&self, ctx: &mut Regeneration<'_>) -> Result<(), FeatureError> {
        let resolution = ctx.resolve(0, EntityKind::Sketch, Need::One)?;
        let [Located::Sketch(index)] = resolution.hits[..] else {
            panic!("a reference to a sketch resolved with Need::One resolves to one sketch");
        };
        let input = ctx.input();
        let entry = input.sketch_at(index);
        let (Some(placement), Some(regions)) = (entry.faces(), entry.regions_on_faces()) else {
            return Err(FeatureError::Reference(0, ReferenceError::WrongKind));
        };
        let faces = faces_in_input(ctx, entry, 0)?;
        let creator = ctx.creator().clone();
        let split = ctx.operation(OperationKind::Imprint, |world| {
            let edges = PiecesUnderRegions::split(world, input.world(), &faces, placement, &entry.sketch, regions)?;
            for (edge, after) in &edges {
                world
                    .edge_mut(*edge)
                    .set_name(creator.created(Token::SplitLine, after.clone()));
            }
            Ok(edges.len())
        })?;
        if split == 0 {
            return Err(FeatureError::Parameter(ParameterError::NothingSplit {
                sketch: entry.name.clone(),
            }));
        }
        Ok(())
    }
}
