//! The Split Line feature: Faces split along the curves of a sketch that lies on them; the new Edges are named after the
//! entities lying on them.
//!
//! | The sketch | The Faces it splits |
//! |---|---|
//! | a Surface Sketch, or a copy on Faces | its Faces, as they are when the feature regenerates, as its regions split them |
//! | a sketch in a plane | every planar Face of the Bodies that lies in its plane, whichever way it faces, along the curves that separate two sides of it |
//! | a spatial sketch | none: refused |

use pm_face_algorithms::prelude::*;
use pm_geometry::Plane;
use pm_naming::{EntityKind, Name, Reference, Token};
use pm_sketch::SketchSpace;
use pm_topology::FaceId;

use crate::error::{FeatureError, OperationKind, ParameterError};
use crate::feature::FeatureHeader;
use crate::held_references::feature_accessors;
use crate::reference::{Located, Need, ReferenceError};
use crate::regeneration::Regeneration;
use crate::sketch_feature::faces_in_input;
use crate::state::State;
use crate::surface_regions::{PiecesUnderRegions, split_in_plane};

/// Faces split along the curves of a sketch.
///
/// Invariant: one reference; its kind is checked when the feature regenerates. Established by
/// [`SplitLineFeature::new`].
#[derive(Clone, Debug, PartialEq)]
pub struct SplitLineFeature {
    header: FeatureHeader,
    sketch: Reference,
}

feature_accessors!(
    /// The references: the sketch.
    SplitLineFeature { sketch }
);

impl SplitLineFeature {
    /// The feature named `name` (e.g. Split Line 1, drawn with [`crate::Part::new_feature_name`]), not suppressed.
    ///
    /// # Parameters
    /// - `name`: the name of the feature.
    /// - `sketch`: the reference to the sketch whose curves split the Faces it lies on.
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

    /// The reference to the sketch, resolved with [`Need::One`].
    pub fn sketch(&self) -> &Reference {
        &self.sketch
    }

    /// Regenerates the feature:
    ///
    /// 1. **Resolving** the sketch with [`Need::One`]; it lies on Faces or in a plane.
    /// 2. **The Faces.** Of a Surface Sketch its Faces as they are in the input of this feature ([`faces_in_input`]),
    ///    with the images the sketch drew with its own flat; where nothing changed them since the sketch, the pieces
    ///    under its regions are the regions. Of a sketch in a plane every Face of the Bodies of the input that lies in
    ///    that plane ([`FaceAlgorithmsFaceRef::lies_in_plane`]).
    /// 3. **Splitting.** On the Faces of a Surface Sketch ([`PiecesUnderRegions::split`]) the images between pieces
    ///    under two different regions of the sketch, or under a region and under none, are imprinted into the Faces, the
    ///    boundary of the Faces of the sketch included where a Face extends beyond it. In a plane ([`split_in_plane`])
    ///    the curves that have two different pieces of a Face beside them are. A curve with an end inside the Faces, one
    ///    on an Edge of the Faces, and an Edge made since the sketch split nothing.
    /// 4. **Naming:** every new Edge is named, in the role [`Token::SplitLine`], after the entities lying on it, or, on
    ///    the boundary of the Faces of the sketch along a join, which no entity lies on, after the Edge of that join;
    ///    the pieces of the Faces and of their Edges, and the new Vertices, are named at the end of the feature, as for
    ///    every feature.
    ///
    /// # Errors
    /// [`FeatureError::Reference`] with index 0 for a reference that is not to a sketch or does not resolve, for a
    /// spatial sketch ([`ReferenceError::WrongKind`]), and those of [`faces_in_input`]; those of
    /// [`PiecesUnderRegions::split`] and [`split_in_plane`]; [`ParameterError::NothingSplit`] where no curve splits a
    /// Face, also where no Face of the sketch is left with its Surface and where no Face lies in its plane.
    ///
    /// # Cost
    /// The resolutions of the sketch and its Faces, and [`PiecesUnderRegions::split`]; for a sketch in a plane O(Faces
    /// of the Bodies) to find those in the plane, and [`split_in_plane`].
    pub fn regenerate(&self, ctx: &mut Regeneration<'_>) -> Result<(), FeatureError> {
        let resolution = ctx.resolve(0, EntityKind::Sketch, Need::One)?;
        let [Located::Sketch(index)] = resolution.hits[..] else {
            panic!("a reference to a sketch resolved with Need::One resolves to one sketch");
        };
        let input = ctx.input();
        let entry = input.sketch_at(index);
        let on_faces = entry.faces().zip(entry.regions_on_faces());
        let faces = match (on_faces, entry.sketch.space()) {
            (Some(_), _) => faces_in_input(ctx, entry, 0)?,
            (None, SketchSpace::Planar) => faces_in_plane(input, &Plane::new(*entry.sketch.frame())),
            (None, SketchSpace::Spatial) => return Err(FeatureError::Reference(0, ReferenceError::WrongKind)),
        };
        let creator = ctx.creator().clone();
        let split = ctx.operation(OperationKind::Imprint, |world| {
            let edges = match on_faces {
                Some((placement, regions)) => {
                    PiecesUnderRegions::split(world, input.world(), &faces, placement, &entry.sketch, regions)?
                }
                None => split_in_plane(world, input.world(), &faces, &entry.sketch)?,
            };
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

/// The Faces of the Bodies of `state` that lie in `plane`, whichever way they face, in the order of the Bodies.
///
/// # Cost
/// A decision per planar Face ([`FaceAlgorithmsFaceRef::lies_in_plane`]).
fn faces_in_plane(state: &State, plane: &Plane) -> Vec<FaceId> {
    state
        .bodies()
        .iter()
        .flat_map(|&body| state.world().body(body).faces())
        .filter(|face| face.lies_in_plane(plane).is_some())
        .map(|face| face.id())
        .collect()
}
