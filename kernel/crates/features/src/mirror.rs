//! The mirror feature: the mirror images of bodies in a plane, as bodies of their own or as the tools of an operation
//! (e.g. united with their originals), or of features, regenerated again in the mirror image ([`crate::Seed`]). Every face of an image is named after the
//! face it is the image of.

use pm_naming::{Name, Reference};
use pm_numerics::Transform;

use crate::copies::CopyOf;
use crate::error::FeatureError;
use crate::feature::FeatureHeader;
use crate::plane_choice::PlaneChoice;
use crate::reference::Need;
use crate::regeneration::Regeneration;
use crate::seed::{InstanceCopy, Seed, Seeds};

/// The mirror images of bodies of the part in a plane.
///
/// Invariant: none beyond its fields; that there is a body to mirror, and what the operation of the images asks of the
/// bodies, is checked when it regenerates.
///
/// # Cost
/// The header, the plane, a flag and a pointer per body: about 80 bytes plus 8 per body, plus the scope of the
/// operation of the images.
#[derive(Clone, Debug, PartialEq)]
pub struct MirrorFeature {
    header: FeatureHeader,
    plane: PlaneChoice,
    seed: Seed,
    propagate: bool,
}

impl MirrorFeature {
    /// The feature named `name` (e.g. Mirror 1, drawn with [`crate::Part::new_feature_name`]), not suppressed.
    ///
    /// # Parameters
    /// - `name`: the name of the feature.
    /// - `plane`: the mirror plane: a base plane, a planar face or a construction plane.
    /// - `seed`: what to mirror, bodies (solids or sheets) with the operation of their images, or features of the part
    ///   before the mirror. Merge solids, every body united with its image, is the operation `Add` with the bodies as
    ///   the scope; the bodies then are solids that touch or overlap their images, e.g. mirrored in one of their planar
    ///   faces.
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
    /// let seed = Seed::bodies(Vec::new());
    /// let mirror = MirrorFeature::new(name.clone(), PlaneChoice::Base(BasePlane::Right), seed, false);
    /// assert_eq!(mirror.header().name(), &name);
    /// assert_eq!(mirror.plane(), &PlaneChoice::Base(BasePlane::Right));
    /// assert!(mirror.seed().references().is_empty());
    /// ```
    pub fn new(name: Name, plane: PlaneChoice, seed: Seed, propagate: bool) -> MirrorFeature {
        MirrorFeature {
            header: FeatureHeader::new(name),
            plane,
            seed,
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

    /// The references: the face or construction plane of [`PlaneChoice::On`], then those of the seed
    /// ([`Seed::references`]).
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
            .into_iter()
            .nth(body)
            .unwrap_or_else(|| panic!("the mirror has no reference at {index}")) = reference;
    }

    /// Regenerates the mirror:
    ///
    /// 1. **Resolving:** the plane chosen in the input ([`PlaneChoice`]: a base plane, a planar face resolved with
    ///    [`Need::One`], or a construction plane), and the seed ([`Seed::resolve`]): the bodies by the common rules
    ///    with the scope of the operation of their images, or the seed features.
    /// 2. **Images** ([`Seeds::copy`]): per body, in the order of their names, a copy moved by the reflection in the
    ///    plane ([`Transform::from_reflection`], `copies::image`) and named after its original (below); or the seed
    ///    features regenerated again in the mirror image ([`crate::Seed`]: their sketches mirrored, each feature taken
    ///    into the mirror image, the objects they create named as images); with Geometry pattern the tools the seed
    ///    features built reflected and applied, and the other seed features regenerated again on them
    ///    ([`crate::geometry_seed`]). An image in which a seed feature has no effect (its tools and the bodies of its
    ///    scope do not meet) is not made, and the mirror warns ([`crate::FeatureWarning::CopyWithoutEffect`]); not with Geometry
    ///    pattern, whose operations fail as a whole.
    /// 3. **Operation** of the images of bodies ([`crate::seed::Seeds::apply`]): as the tools of an extrude, each a
    ///    body of its own, or all united with, subtracted from or intersected with the bodies of the scope. Merge solids
    ///    (`Add` with the bodies as the scope) unites the bodies with their images in one boolean, which also merges the
    ///    faces they leave side by side on one surface ([`Regeneration::boolean`]); an image that neither touches nor
    ///    overlaps a body of the scope would stay a body of its own, and the feature fails.
    /// 4. **Naming** at the end of the feature, as for every feature.
    ///
    /// **Names.** The image of a body is named `Copy(body)` of this feature, the image of a face `Copy(face)`: the
    /// name of the original with all its links is the one source, so two pieces of a split face have images with two
    /// names. An edge or a vertex whose name a feature prescribed (the boundary edge of a sheet, an imported edge) is
    /// named `Copy` of it likewise; every other edge and vertex has a name that follows from the faces around it
    /// ([`Name::is_implicit`]) and gets it from the names of the images of those faces at the end of the feature,
    /// like the edges of every new body.
    ///
    /// Without an operation, two chosen bodies whose images reach into each other stay two bodies. An image carries no cosmetic thread: a thread is found by the names of the faces of the feature that made
    /// it ([`crate::ThreadEntry`]), which the faces of an image do not have.
    ///
    /// # Errors
    /// [`FeatureError::Reference`] for the plane or a body; [`crate::ParameterError::NotPlanarFace`] for a face on a curved
    /// surface; those of [`Seed::resolve`]; [`FeatureError::Instance`] (without an index) for a seed feature that fails
    /// in the image; those of the operation of the images ([`crate::seed::Seeds::apply`]), e.g.
    /// [`crate::ParameterError::NoContact`] for the images that would stay apart under `Add`; with Geometry pattern
    /// those of [`crate::geometry_seed::GeometrySeeds::copy`].
    ///
    /// # Cost
    /// The resolutions; per body a copy and its image, O(objects of the body) plus O(faces of the world) to find
    /// them; the booleans of the operation; per seed feature its regeneration.
    pub fn regenerate(&self, ctx: &mut Regeneration<'_>) -> Result<(), FeatureError> {
        let (seeds, copies) = self.copies(ctx)?;
        if self.propagate {
            let feature = ctx.feature().clone();
            ctx.state_mut().propagate(feature);
        }
        let images = seeds.copy(ctx, &copies, self.propagate)?;
        seeds.apply(ctx, &images)
    }

    /// Step 1 of [`MirrorFeature::regenerate`] in `ctx`, the input of the feature: the seed resolved, and its one copy,
    /// the image under the reflection in the plane, without an index.
    ///
    /// # Errors
    /// [`FeatureError::Reference`] for the plane; [`crate::ParameterError::NotPlanarFace`] for a face on a curved
    /// surface; those of [`Seed::resolve`].
    ///
    /// # Cost
    /// The resolutions.
    pub(crate) fn copies<'r>(
        &self,
        ctx: &mut Regeneration<'r>,
    ) -> Result<(Seeds<'r>, Vec<InstanceCopy>), FeatureError> {
        let first = usize::from(self.plane.reference().is_some());
        let plane = self
            .plane
            .chosen(ctx.input(), |_| ctx.resolve_among(0, &PlaneChoice::KINDS, Need::One))?;
        let seeds = self.seed.resolve(ctx, first)?;
        let image = InstanceCopy {
            index: None,
            copy: CopyOf {
                owner: ctx.feature().clone(),
                instance: None,
            },
            motion: Transform::from_reflection(plane.origin, plane.normal),
            values: Vec::new(),
        };
        Ok((seeds, vec![image]))
    }
}
