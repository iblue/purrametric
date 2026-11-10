//! The mirror feature: the mirror images of bodies in a plane, as bodies of their own or united with their originals.
//! It creates no new shapes, only copies: every face of an image is named after the face it is the image of.

use pm_naming::{Name, Reference, Token};
use pm_numerics::Transform;
use pm_operations::BoolOp;
use pm_topology::{BodyId, BodyKind, FaceId};

use crate::error::{FeatureError, ParameterError};
use crate::feature::FeatureHeader;
use crate::plane_choice::PlaneChoice;
use crate::reference::Need;
use crate::regeneration::Regeneration;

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
    bodies: Vec<Reference>,
    merge: bool,
}

impl MirrorFeature {
    /// The feature named `name` (e.g. Mirror 1, drawn with [`crate::Part::new_feature_name`]), not suppressed.
    ///
    /// # Parameters
    /// - `name`: the name of the feature.
    /// - `plane`: the mirror plane: a base plane, a planar face or a construction plane.
    /// - `bodies`: references to the bodies to mirror, solids or sheets.
    /// - `merge`: unite every body with its image instead of leaving the image a body of its own. The bodies then
    ///   have to be solids that touch or overlap their images, e.g. mirrored in one of their planar faces.
    ///
    /// # Returns
    /// The feature; nothing is resolved or checked before it regenerates.
    ///
    /// # Examples
    /// ```
    /// use pm_features::{BasePlane, MirrorFeature, PlaneChoice};
    /// use pm_naming::{Name, Token};
    ///
    /// let name = Name::numbered(None, Token::Mirror, 1);
    /// let mirror = MirrorFeature::new(name.clone(), PlaneChoice::Base(BasePlane::Right), Vec::new(), true);
    /// assert_eq!(mirror.header().name(), &name);
    /// assert_eq!(mirror.plane(), &PlaneChoice::Base(BasePlane::Right));
    /// assert!(mirror.merge() && mirror.bodies().is_empty());
    /// ```
    pub fn new(name: Name, plane: PlaneChoice, bodies: Vec<Reference>, merge: bool) -> MirrorFeature {
        MirrorFeature {
            header: FeatureHeader::new(name),
            plane,
            bodies,
            merge,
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

    /// The mirror plane.
    pub fn plane(&self) -> &PlaneChoice {
        &self.plane
    }

    /// The bodies to mirror.
    pub fn bodies(&self) -> &[Reference] {
        &self.bodies
    }

    /// True if every body is united with its image.
    pub fn merge(&self) -> bool {
        self.merge
    }

    /// The references: the face or construction plane of [`PlaneChoice::On`], then the bodies.
    pub fn references(&self) -> Vec<&Reference> {
        self.plane.reference().into_iter().chain(&self.bodies).collect()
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
            .bodies
            .get_mut(body)
            .unwrap_or_else(|| panic!("the mirror has no reference at {index}")) = reference;
    }

    /// Regenerates the mirror:
    ///
    /// 1. **Resolving:** the plane chosen in the input ([`PlaneChoice`]: a base plane, a planar face resolved with
    ///    [`Need::One`], or a construction plane), and the bodies by the common rules
    ///    ([`Regeneration::resolve_bodies`]); at least one body, and with `merge` every body a solid.
    /// 2. **Images:** per body, in the order of their names, a copy ([`pm_topology::World::copy_body`]) moved by the
    ///    reflection in the plane ([`Transform::from_reflection`], [`pm_topology::World::transform_body`]) and named
    ///    after its original (below).
    /// 3. **Uniting** with `merge`: every body united with its own image, by one boolean each, which also merges the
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
    /// Decision: with `merge` a body apart from its image fails the feature instead of leaving two bodies. How many
    /// bodies a feature leaves is what the user chose, and it must not follow from a dimension that moves the body
    /// off the plane: the features after it refer to those bodies. Rejected: uniting where the bodies meet and
    /// leaving the others, as the union of a boolean feature does among several bodies; here each body has exactly
    /// one partner.
    ///
    /// Decision: each body is united with its own image only. Two chosen bodies whose images reach into each other
    /// stay two bodies, as bodies of a part may overlap; nothing is united by itself.
    ///
    /// Decision: an image carries no cosmetic thread. A thread belongs to the feature that made it and is found by
    /// the names of that feature's faces ([`crate::ThreadEntry`]), which the faces of an image do not have.
    ///
    /// # Errors
    /// [`FeatureError::Reference`] for the plane or a body; [`ParameterError::NotPlanarFace`] for a face on a curved
    /// surface; [`ParameterError::TooFewBodies`] without a body; with `merge`, [`ParameterError::NotSolid`] for a
    /// sheet, [`ParameterError::ImageApart`] for the bodies that do not meet their images, and
    /// [`FeatureError::Operation`] with the error of a boolean.
    ///
    /// # Cost
    /// The resolutions; per body a copy and its image, O(objects of the body) plus O(faces of the world) to find
    /// them; with `merge` a boolean per body.
    pub fn regenerate(&self, ctx: &mut Regeneration<'_>) -> Result<(), FeatureError> {
        let first_body = usize::from(self.plane.reference().is_some());
        let plane = self
            .plane
            .chosen(ctx.input(), |_| ctx.resolve_among(0, &PlaneChoice::KINDS, Need::One))?;
        let bodies = ctx.resolve_bodies(first_body..first_body + self.bodies.len())?;
        if bodies.is_empty() {
            return Err(FeatureError::Parameter(ParameterError::TooFewBodies { count: 0 }));
        }
        if self.merge {
            let world = ctx.input().world();
            if let Some((name, _)) = bodies.iter().find(|(_, b)| world.body(*b).kind() != BodyKind::Solid) {
                return Err(FeatureError::Parameter(ParameterError::NotSolid { body: name.clone() }));
            }
        }
        let reflection = Transform::from_reflection(plane.origin, plane.normal);
        let images: Vec<BodyId> = bodies.iter().map(|(_, body)| image(ctx, *body, &reflection)).collect();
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

/// The image of `body` under `motion` as a new body of the state of `ctx`, named after its original by the rule of
/// [`MirrorFeature::regenerate`]: the body and every face `Copy` of its original, an edge or a vertex `Copy` of its
/// original if a feature prescribed that name and unnamed otherwise, for the naming at the end of the feature.
///
/// The copy takes over the names of its original ([`pm_topology::World::copy_body`]), so the name of the original of
/// every object is read at its copy; nothing has to match the objects of the two bodies.
///
/// # Cost
/// A copy of the body and an image of its geometry, O(objects of the body) plus O(faces of the world) to find them.
fn image(ctx: &mut Regeneration<'_>, body: BodyId, motion: &Transform) -> BodyId {
    let feature = ctx.feature().clone();
    let copy_of = |original: &Name| Name::created(feature.clone(), Token::Copy, vec![original.clone()]);
    let world = ctx.state_mut().world_mut();
    let copy = world.copy_body(body);
    world.transform_body(copy, motion);
    let name = copy_of(world.body(copy).name());
    world.body_mut(copy).set_name(name);
    let faces: Vec<FaceId> = world.body(copy).faces().map(|f| f.id()).collect();
    let (edges, vertices) = world.edges_and_vertices(&faces);
    for face in faces {
        let name = copy_of(world.face(face).name());
        world.face_mut(face).set_name(name);
    }
    // A name that follows from the faces around is formed again from their new names; a prescribed one is carried
    // over.
    let prescribed = |original: Option<&Name>| original.filter(|n| !n.is_implicit()).map(copy_of);
    for edge in edges {
        match prescribed(world.edge(edge).name()) {
            Some(name) => world.edge_mut(edge).set_name(name),
            None => world.edge_mut(edge).clear_name(),
        }
    }
    for vertex in vertices {
        match prescribed(world.vertex(vertex).name()) {
            Some(name) => world.vertex_mut(vertex).set_name(name),
            None => world.vertex_mut(vertex).clear_name(),
        }
    }
    copy
}
