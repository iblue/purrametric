//! The Split Line feature: the Faces of a Surface Sketch split along its curves, as the regions of the sketch split
//! them; the new Edges are named after the entities lying on them.

use pm_naming::{EntityKind, Name, Reference, Token};

use crate::error::{FeatureError, OperationKind, ParameterError};
use crate::feature::{Feature, FeatureHeader};
use crate::reference::{Located, Need, ReferenceError};
use crate::regeneration::Regeneration;
use crate::surface_regions::SurfaceRegions;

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
    /// 2. **The Faces:** the references of the sketch's Faces resolve in the input of this feature, and the Faces are
    ///    laid flat again from the same origin ([`crate::SketchFeature::placed_on`]); the solved sketch is carried onto
    ///    them ([`pm_sketch::Sketch::laid_on`]). Where nothing changed the Faces between the sketch and this feature,
    ///    that is the sketch's own placement, and its regions are those of the sketch.
    /// 3. **Splitting** ([`SurfaceRegions::split`]): the curves between two different regions of the sketch are
    ///    imprinted into the Faces; a curve with an end inside the Faces, and one on an Edge of the Faces, splits
    ///    nothing.
    /// 4. **Naming:** every new Edge is named after the entities lying on it, in the role [`Token::SplitLine`]; the
    ///    pieces of the Faces and of their Edges, and the new Vertices, are named at the end of the feature, as for
    ///    every feature.
    ///
    /// # Errors
    /// [`FeatureError::Reference`] with index 0 for a reference that is not to a sketch or does not resolve, for a
    /// sketch that is no Surface Sketch ([`ReferenceError::WrongKind`]), or whose Faces do not resolve in the input of
    /// this feature (with the error of that Face); the errors of [`crate::SurfacePlacement::new`] where the Faces
    /// cannot be laid flat there; those of [`SurfaceRegions::split`]; [`ParameterError::NothingSplit`] where no curve
    /// splits a Face.
    ///
    /// # Cost
    /// The resolutions of the sketch and its Faces, [`crate::SurfacePlacement::new`], carrying the points of the
    /// sketch, and [`SurfaceRegions::split`].
    pub fn regenerate(&self, ctx: &mut Regeneration<'_>) -> Result<(), FeatureError> {
        let resolution = ctx.resolve(0, EntityKind::Sketch, Need::One)?;
        let [Located::Sketch(index)] = resolution.hits[..] else {
            panic!("a reference to a sketch resolved with Need::One resolves to one sketch");
        };
        let input = ctx.input();
        let entry = input.sketch_at(index);
        if entry.faces().is_none() {
            return Err(FeatureError::Reference(0, ReferenceError::WrongKind));
        }
        let feature = ctx
            .earlier()
            .iter()
            .find_map(|feature| match feature {
                Feature::Sketch(sketch) if sketch.header().name() == &entry.name => Some(sketch),
                _ => None,
            })
            .expect("a sketch of the input state was placed by an earlier sketch feature of its name");
        let (frame, placement) = feature.placed_on(input).map_err(|error| match error {
            FeatureError::Reference(_, error) => FeatureError::Reference(0, error),
            error => error,
        })?;
        let placement = placement.expect("a sketch on Faces is laid on them");
        let sketch = entry.sketch.laid_on(frame, placement.clone());
        let creator = ctx.creator().clone();
        let split = ctx.operation(OperationKind::Imprint, |world| {
            let edges = SurfaceRegions::split(world, input, &placement, &sketch)?;
            for (edge, entities) in &edges {
                world
                    .edge_mut(*edge)
                    .set_name(creator.created(Token::SplitLine, entities.clone()));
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
