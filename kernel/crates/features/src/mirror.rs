//! The mirror feature: the mirror images of bodies in a plane, as bodies of their own or united with their originals,
//! or of features, regenerated again in the mirror image ([`crate::Seed`]). Every face of an image is named after the
//! face it is the image of.

use pm_naming::{Name, Reference};
use pm_numerics::Transform;
use pm_operations::BoolOp;
use pm_topology::BodyKind;

use crate::copies::CopyOf;
use crate::error::{FeatureError, FeatureWarning, ParameterError};
use crate::feature::FeatureHeader;
use crate::plane_choice::PlaneChoice;
use crate::reference::Need;
use crate::regeneration::Regeneration;
use crate::seed::{Copied, Seed, Seeds};

/// The mirror images of bodies of the part in a plane.
///
/// Invariant: none beyond its fields; that there is a body to mirror, and what `merge` asks of the bodies, is checked
/// when it regenerates.
///
/// # Cost
/// The header, the plane, a flag and a pointer per body: about 80 bytes plus 8 per body.
#[derive(Clone, Debug, PartialEq)]
pub struct MirrorFeature {
    header: FeatureHeader,
    plane: PlaneChoice,
    seed: Seed,
    merge: bool,
    propagate: bool,
}

impl MirrorFeature {
    /// The feature named `name` (e.g. Mirror 1, drawn with [`crate::Part::new_feature_name`]), not suppressed.
    ///
    /// # Parameters
    /// - `name`: the name of the feature.
    /// - `plane`: the mirror plane: a base plane, a planar face or a construction plane.
    /// - `seed`: what to mirror, bodies (solids or sheets) or features of the part before the mirror.
    /// - `merge`: unite every body of the seed with its image instead of leaving the image a body of its own. The
    ///   bodies then have to be solids that touch or overlap their images, e.g. mirrored in one of their planar faces.
    ///   Features have no images of bodies to unite: their images act by their own operations, and `merge` has no
    ///   effect on them.
    /// - `propagate`: the images take the looks and the cosmetic threads of their originals (Propagate visual
    ///   properties).
    ///
    /// # Returns
    /// The feature; nothing is resolved or checked before it regenerates.
    ///
    /// # Examples
    /// ```
    /// use pm_features::{BasePlane, MirrorFeature, PlaneChoice, Seed};
    /// use pm_naming::{Name, Token};
    ///
    /// let name = Name::numbered(None, Token::Mirror, 1);
    /// let seed = Seed::Bodies(Vec::new());
    /// let mirror = MirrorFeature::new(name.clone(), PlaneChoice::Base(BasePlane::Right), seed, true, false);
    /// assert_eq!(mirror.header().name(), &name);
    /// assert_eq!(mirror.plane(), &PlaneChoice::Base(BasePlane::Right));
    /// assert!(mirror.merge() && mirror.seed().references().is_empty());
    /// ```
    pub fn new(name: Name, plane: PlaneChoice, seed: Seed, merge: bool, propagate: bool) -> MirrorFeature {
        MirrorFeature {
            header: FeatureHeader::new(name),
            plane,
            seed,
            merge,
            propagate,
        }
    }

    /// Whether the images take the looks and the cosmetic threads of their originals.
    pub fn propagate(&self) -> bool {
        self.propagate
    }

    /// The name and whether the feature is suppressed.
    pub fn header(&self) -> &FeatureHeader {
        &self.header
    }

    /// The writing access to the header.
    pub(crate) fn header_mut(&mut self) -> &mut FeatureHeader {
        &mut self.header
    }

    /// The mirror plane.
    pub fn plane(&self) -> &PlaneChoice {
        &self.plane
    }

    /// What to mirror.
    pub fn seed(&self) -> &Seed {
        &self.seed
    }

    /// True if every body is united with its image.
    pub fn merge(&self) -> bool {
        self.merge
    }

    /// The references: the face or construction plane of [`PlaneChoice::On`], then the bodies of the seed.
    pub fn references(&self) -> Vec<&Reference> {
        self.plane
            .reference()
            .into_iter()
            .chain(self.seed.references())
            .collect()
    }

    /// Replaces reference number `index` in the order of [`MirrorFeature::references`], when it is refreshed.
    ///
    /// # Preconditions
    /// `index` is below the number of references.
    pub(crate) fn set_reference(&mut self, index: usize, reference: Reference) {
        let body = match self.plane.reference_mut() {
            Some(plane) if index == 0 => {
                *plane = reference;
                return;
            }
            Some(_) => index - 1,
            None => index,
        };
        *self
            .seed
            .references_mut()
            .get_mut(body)
            .unwrap_or_else(|| panic!("the mirror has no reference at {index}")) = reference;
    }

    /// Regenerates the mirror:
    ///
    /// 1. **Resolving:** the plane chosen in the input ([`PlaneChoice`]: a base plane, a planar face resolved with
    ///    [`Need::One`], or a construction plane), and the seed ([`Seed::resolve`]): the bodies by the common rules,
    ///    with `merge` every body a solid, or the seed features.
    /// 2. **Images:** per body, in the order of their names, a copy moved by the reflection in the plane
    ///    ([`Transform::from_reflection`], `copies::image`) and named after its original (below); or the seed features
    ///    regenerated again in the mirror image ([`crate::Seed`]: their sketches mirrored, each feature taken into the
    ///    mirror image, the objects they create named as images). An image in which a seed feature has no effect
    ///    (its tools reach no body of its scope) is not made, and the mirror warns
    ///    ([`FeatureWarning::CopyWithoutEffect`]).
    /// 3. **Uniting** with `merge` and bodies: every body united with its own image, by one boolean each, which also merges the
    ///    faces the two leave side by side on one surface ([`Regeneration::boolean`]): the body keeps its name and
    ///    grows by its image. A body that neither touches nor overlaps its image would leave the image a body of its
    ///    own, and the feature fails.
    /// 4. **Naming** at the end of the feature, as for every feature.
    ///
    /// **Names.** The image of a body is named `Copy(body)` of this feature, the image of a face `Copy(face)`: the
    /// name of the original with all its links is the one source, so two pieces of a split face have images with two
    /// names. An edge or a vertex whose name a feature prescribed (the boundary edge of a sheet, an imported edge) is
    /// named `Copy` of it likewise; every other edge and vertex has a name that follows from the faces around it
    /// ([`Name::is_implicit`]) and gets it from the names of the images of those faces at the end of the feature,
    /// like the edges of every new body.
    ///
    /// Two chosen bodies whose images reach into each other stay two bodies; nothing is united but a body with its own
    /// image. An image carries no cosmetic thread: a thread is found by the names of the faces of the feature that made
    /// it ([`crate::ThreadEntry`]), which the faces of an image do not have.
    ///
    /// # Errors
    /// [`FeatureError::Reference`] for the plane or a body; [`ParameterError::NotPlanarFace`] for a face on a curved
    /// surface; those of [`Seed::resolve`]; [`FeatureError::Instance`] (without an index) for a seed feature that fails
    /// in the image; with `merge`, [`ParameterError::NotSolid`] for a
    /// sheet, [`ParameterError::ImageApart`] for the bodies that do not meet their images, and
    /// [`FeatureError::Operation`] with the error of a boolean.
    ///
    /// # Cost
    /// The resolutions; per body a copy and its image, O(objects of the body) plus O(faces of the world) to find
    /// them; with `merge` a boolean per body; per seed feature its regeneration.
    pub fn regenerate(&self, ctx: &mut Regeneration<'_>) -> Result<(), FeatureError> {
        let first = usize::from(self.plane.reference().is_some());
        let plane = self
            .plane
            .chosen(ctx.input(), |_| ctx.resolve_among(0, &PlaneChoice::KINDS, Need::One))?;
        let seeds = self.seed.resolve(ctx, first)?;
        if let (true, Seeds::Bodies(bodies)) = (self.merge, &seeds) {
            let world = ctx.input().world();
            if let Some((name, _)) = bodies.iter().find(|(_, b)| world.body(*b).kind() != BodyKind::Solid) {
                return Err(FeatureError::Parameter(ParameterError::NotSolid { body: name.clone() }));
            }
        }
        let reflection = Transform::from_reflection(plane.origin, plane.normal);
        let copy = CopyOf {
            owner: ctx.feature().clone(),
            instance: None,
        };
        if self.propagate {
            ctx.state_mut().propagate(copy.owner.clone());
        }
        let copied = seeds
            .copy(ctx, &reflection, &copy, self.propagate, &[])
            .map_err(|(feature, error)| FeatureError::Instance {
                index: None,
                feature,
                error: Box::new(error),
            })?;
        let images = match copied {
            Copied::Made(images) => images,
            Copied::WithoutEffect(feature) => {
                ctx.warn(FeatureWarning::CopyWithoutEffect { index: None, feature });
                return Ok(());
            }
        };
        let Seeds::Bodies(bodies) = &seeds else {
            return Ok(());
        };
        if !self.merge {
            return Ok(());
        }
        let mut apart = Vec::new();
        for ((name, body), image) in bodies.iter().zip(images) {
            // A union never splits a body: two bodies afterwards are the two it began with.
            if ctx.boolean(*body, &[image], BoolOp::Unite)?.bodies.len() > 1 {
                apart.push(name.clone());
            }
        }
        if apart.is_empty() {
            Ok(())
        } else {
            Err(FeatureError::Parameter(ParameterError::ImageApart(apart)))
        }
    }
}
