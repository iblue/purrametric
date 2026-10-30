//! The plane feature: a construction plane, an object of its own with a name (e.g. Plane 1), made from planes of the
//! model. Sketches lie on it and further planes are offset from it as from a base plane or a planar face; it puts
//! the plane into the state and leaves the world unchanged.

use std::cmp::Ordering;

use pm_naming::{Name, Reference};
use pm_numerics::compare_exact;

use crate::error::{FeatureError, ParameterError};
use crate::feature::FeatureHeader;
use crate::parameter::{FeatureParameter, ParameterGeometry, ParameterLocation};
use crate::plane_choice::{ChosenPlane, PlaneChoice};
use crate::reference::Need;
use crate::regeneration::Regeneration;
use crate::state::PlaneEntry;

/// How a construction plane is made.
///
/// An enum with one variant, so that the place where further constructions join is visible: a plane through three
/// vertices, perpendicular to an edge, at an angle to a plane about an edge. Each brings its own references and
/// parameters. Rejected: the offset as fields of the feature, which a second construction would have to turn into an
/// enum later, and a feature per construction, which would make the same object (a plane with a name) several kinds
/// of features.
#[derive(Clone, Debug, PartialEq)]
pub enum PlaneDefinition {
    /// Parallel to a plane, moved along its normal.
    Offset {
        /// The plane it is parallel to.
        base: PlaneChoice,
        /// How far along the normal of `base`, in mm, at least 0.
        distance: f64,
        /// Move against the normal of `base` instead of along it. Like the direction of an extrusion: the distance
        /// has no sign, the switch turns the side, so that a plane on the material side of a face needs no flipped
        /// plane in between.
        reverse: bool,
    },
}

/// A construction plane.
///
/// Invariant: none beyond its fields; the distance is checked when the feature regenerates, so that a negative one is
/// a failure of the feature the user can repair.
///
/// # Cost
/// About 50 bytes: the header, the definition with a reference and a number, two flags.
#[derive(Clone, Debug, PartialEq)]
pub struct PlaneFeature {
    header: FeatureHeader,
    hidden: bool,
    definition: PlaneDefinition,
    flip: bool,
}

impl PlaneFeature {
    /// A plane feature named `name` (e.g. Plane 1, drawn with [`crate::Part::new_feature_name`]), not suppressed and
    /// shown. `flip` reverses the normal of the plane: sketches on it look at it from the other side, and planes offset
    /// from it go the other way.
    pub fn new(name: Name, definition: PlaneDefinition, flip: bool) -> PlaneFeature {
        PlaneFeature {
            header: FeatureHeader::new(name),
            hidden: false,
            definition,
            flip,
        }
    }

    /// The name and whether the feature is suppressed.
    pub fn header(&self) -> &FeatureHeader {
        &self.header
    }

    /// The header, to suppress the feature or bring it back.
    pub(crate) fn header_mut(&mut self) -> &mut FeatureHeader {
        &mut self.header
    }

    /// True if the plane is hidden: the views of the application do not show it. As for a sketch, hiding changes no
    /// state, so a hidden plane regenerates and sketches can lie on it as before.
    pub fn is_hidden(&self) -> bool {
        self.hidden
    }

    /// Hides the plane or shows it again.
    pub fn set_hidden(&mut self, hidden: bool) {
        self.hidden = hidden;
    }

    /// How the plane is made.
    pub fn definition(&self) -> &PlaneDefinition {
        &self.definition
    }

    /// True if the normal is reversed.
    pub fn flip(&self) -> bool {
        self.flip
    }

    /// The references: that of the plane of an offset if it is a face or a construction plane, none for a base plane.
    pub fn references(&self) -> Vec<&Reference> {
        let PlaneDefinition::Offset { base, .. } = &self.definition;
        base.reference().into_iter().collect()
    }

    /// Replaces reference number `index` in the order of [`PlaneFeature::references`], when it is refreshed.
    ///
    /// # Preconditions
    /// `index` is below the number of references.
    pub fn set_reference(&mut self, index: usize, reference: Reference) {
        let PlaneDefinition::Offset { base, .. } = &mut self.definition;
        match base.reference_mut() {
            Some(old) if index == 0 => *old = reference,
            _ => panic!("a plane feature has no reference {index}"),
        }
    }

    /// The plane of the source in the input, before the offset; resolves the reference through `ctx`.
    ///
    /// # Errors
    /// Those of [`PlaneChoice`]: [`FeatureError::Reference`] with index 0, [`ParameterError::NotPlanarFace`].
    fn source(&self, ctx: &mut Regeneration<'_>) -> Result<ChosenPlane, FeatureError> {
        let PlaneDefinition::Offset { base, .. } = &self.definition;
        let input = ctx.input();
        base.chosen(input, |_| ctx.resolve_among(0, &PlaneChoice::KINDS, Need::One))
    }

    /// Regenerates the plane:
    ///
    /// 1. **Distance:** below 0 or not a number is [`ParameterError::DistanceNegative`]; 0 is allowed and gives the
    ///    plane of the source.
    /// 2. **Source:** the plane of `base` in the input ([`PlaneChoice`]): a base plane, a planar face (resolved with
    ///    [`Need::One`]; a face whose surface is no plane is [`ParameterError::NotPlanarFace`]) or a construction
    ///    plane.
    /// 3. **Offset:** the plane of the source moved by the distance along its normal as the source has it, against
    ///    it with `reverse`; before `flip`, which turns only the result.
    /// 4. **Frame** by the rule of the frame of a sketch ([`ChosenPlane::frame`]): the origin the projection of the
    ///    origin of the world onto the moved plane, the normal reversed with `flip`, parallel to Z as decided for the
    ///    source. Fills a gap: the documentation knows planes from references only as an open question; the frame of
    ///    a construction plane is the one a sketch on it gets, so that a sketch on a plane at distance 0 lies exactly
    ///    as on its source.
    /// 5. **State:** the plane joins the planes of the state; the world does not change.
    ///
    /// # Errors
    /// [`ParameterError::DistanceNegative`]; [`FeatureError::Reference`] with index 0 for the source, with
    /// [`crate::ReferenceError::WrongKind`] if it is neither a face nor a construction plane;
    /// [`ParameterError::NotPlanarFace`].
    ///
    /// # Cost
    /// The resolution of the source and, for a face, a box of it, O(lanes of the face); O(1) otherwise.
    pub fn regenerate(&self, ctx: &mut Regeneration<'_>) -> Result<(), FeatureError> {
        let PlaneDefinition::Offset { distance, reverse, .. } = self.definition;
        let negative = distance.is_nan()
            || compare_exact(
                distance,
                0.0,
                "a distance as the user gave it, checked against the rule of the parameter: 0 lies on the source",
            ) == Ordering::Less;
        if negative {
            return Err(FeatureError::Parameter(ParameterError::DistanceNegative { distance }));
        }
        let plane = self.source(ctx)?.offset(if reverse { -distance } else { distance });
        ctx.state_mut().push_plane(PlaneEntry {
            name: self.header.name().clone(),
            frame: plane.frame(self.flip),
            parallel_to_z: plane.parallel_to_z,
        });
        Ok(())
    }

    /// Where the distance lies in `ctx`'s input ([`crate::Feature::parameter_locations`]): as
    /// [`FeatureParameter::Distance`] on the line from the origin of the source (the projection of the origin of the
    /// world onto it) along its normal, against it with `reverse`, so that the point at the distance is the origin of
    /// the plane.
    ///
    /// # Errors
    /// Those of resolving the source, as for [`PlaneFeature::regenerate`].
    ///
    /// # Cost
    /// That of resolving the source.
    pub fn parameter_locations(&self, ctx: &mut Regeneration<'_>) -> Result<Vec<ParameterLocation>, FeatureError> {
        let PlaneDefinition::Offset { reverse, .. } = self.definition;
        let source = self.source(ctx)?;
        let direction = if reverse { -source.normal } else { source.normal };
        Ok(vec![ParameterLocation {
            parameter: FeatureParameter::Distance,
            geometry: ParameterGeometry::linear(source.origin, direction, 1.0),
        }])
    }
}
