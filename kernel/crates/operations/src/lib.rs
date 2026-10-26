//! Operations: they create and change bodies in a world. They get everything as finished parameters and know neither
//! the history of features nor references. They are methods of the world (the extension [`OperationsWorld`]): they
//! take IDs, write into the world and return the IDs of the new objects. The world they run on is the working copy
//! of the feature; the input state stays unchanged.
//!
//! # Names
//!
//! Operations invent no names. Every new face and every new body gets its name from the feature: as a parameter where
//! the feature knows the object before the call, otherwise through a callback the operation calls for every new
//! object with what the object arises from. The operation does not know what a name means, and the feature not in
//! which order the operation creates.
//!
//! Present are the operations the feature Extrude needs: [`OperationsWorld::planar_sheet`] builds a planar sheet from
//! a profile, [`OperationsWorld::extrude`] sweeps it into a solid. Booleans, blends and imprinting join with their
//! features.

mod profile;
mod sweep;

pub use profile::{ProfileError, ProfileLoop, ProfileSegment};
pub use sweep::{SweepCell, SweepEnd, SweepError};

use pm_geometry::Plane;
use pm_naming::Name;
use pm_numerics::Vec3;
use pm_topology::{BodyId, World};

/// The operations of this layer as methods of the world.
pub trait OperationsWorld {
    /// A sheet body of one face on `plane` bounded by `loops`, with the names `face` and `body`; returns its ID.
    ///
    /// 1. Checks every corner: the ends of the segments that meet there (by their direction) lie within the linear
    ///    resolution of the corner. Otherwise [`ProfileError::GapAtCorner`], before anything is created.
    /// 2. One body (a sheet named `body`), one shell, one vertex per corner at the point of the corner.
    /// 3. One edge per segment with its curve, range and name; start and end are the vertices of its corners, swapped
    ///    for a segment run against its curve. A loop without corners gives a ring edge.
    /// 4. The face on `plane`, `Outward`, named `face`; every lane has the direction of its segment and the curve of
    ///    the segment in the parameter plane of `plane` (exact, because the map into a plane is affine). A plane has
    ///    no period, so the curves need no alignment.
    ///
    /// The corners are passed instead of computed from the curves: two segments that meet share a vertex because they
    /// follow each other in the loop, a stored equality, not a decision with a tolerance. Whether the loops intersect
    /// or nest correctly is not checked; the caller guarantees it (e.g. the boundary of a region of a sketch).
    ///
    /// # Preconditions
    /// Every loop has as many corners as segments, or one segment without corners on a curve closed over its range;
    /// every curve lies in `plane` within the linear resolution; t0 < t1 for every segment.
    ///
    /// # Errors
    /// [`ProfileError::GapAtCorner`].
    ///
    /// # Cost
    /// O(segments); a vertex, an edge and a lane per segment.
    fn planar_sheet(
        &mut self,
        plane: Plane,
        loops: &[ProfileLoop],
        face: Name,
        body: Name,
    ) -> Result<BodyId, ProfileError>;

    /// A new solid in the same world, named `body`: the profile swept along `vector`. The profile is a sheet of one
    /// face on a plane, e.g. from [`OperationsWorld::planar_sheet`], and stays unchanged; `name` gives the names of
    /// the other objects from the cell of the sweep they arise from (see [`SweepCell`]). For faces it must give a name;
    /// for edges and vertices an empty name means implicit (the feature layer names them from their faces).
    ///
    /// The sweep is a product: every object of the result is the product of an object of the profile with one of the
    /// path (a segment with two vertices and one edge). Every cell is created directly with the connections that
    /// follow from the product; nothing is searched, and only two things are decided geometrically: on which side of
    /// the profile `vector` lies, and per vertex whether its side edge is smooth.
    ///
    /// - **Orientation.** `up` is true if `vector` points to the side of the normal of the profile face. The cap at
    ///   `Start` is reversed if `up`, the cap at `End` if not: the material lies between the caps, so the normal of
    ///   the cap on the side `vector` points to points along `vector`. The copy at the bottom runs in the side face
    ///   along the lane of the profile if `up`, against it otherwise; the copy at the top against the bottom one; side
    ///   edges up (`Along`) at the end of the bottom copy and down (`Against`) at its start. So every edge has one lane
    ///   `Along` and one `Against`.
    /// - **Facing of a side face.** The profile lies left of its lanes, so lane direction × profile normal points away
    ///   from the profile; the normal of an extrusion is curve′ × vector; their product is ±(vector · profile normal),
    ///   plus where the lane runs along its curve. So the side face is `Outward` if (lane along its edge) = `up`,
    ///   switched if the swept surface has its normal reversed.
    /// - **Smooth side edges.** If the two edges of the profile at a vertex join tangentially, their side faces join
    ///   tangentially along the side edge, recorded as `smooth`. Tangential by the rule for directions of the
    ///   tolerance model: the angle between the tangents of the two edges at the vertex times the length of the
    ///   shorter one is at most the tolerance of the vertex. A sketch with a tangency solves to the sketch resolution,
    ///   so the product stays a tenth of the linear resolution however long the pieces are; pieces drawn only nearly
    ///   tangent by hand stay sharp.
    ///
    /// The bottom copy shares all geometry with the profile (points, curves, plane, curves in the parameter plane);
    /// the top copy uses the moved geometry, and because a translation does not change the parametrization of a
    /// plane, both caps use the curves of the profile. A side edge starts at the point of its vertex, the side face at
    /// curve(t); both lie within the tolerance of the vertex, so the side edge takes it over. A planar profile swept
    /// along a vector out of its plane does not intersect itself; the result is valid if the profile is.
    ///
    /// Deviations: the callback gets the world to read besides the cell, because the operation holds the world for
    /// writing while it asks, and the feature needs the names of the objects of the profile (e.g. the name of the edge
    /// of a side face). The names of all faces are asked before anything is created, so that a missing one fails
    /// without leaving a half-built body; the callback is asked once per cell, for vertices and edges in the order of
    /// creation.
    ///
    /// # Errors
    /// [`SweepError::NotPlanarSheet`] if the profile is not a sheet of one face on a plane; [`SweepError::TooShort`]
    /// if the height of `vector` over the plane lies below the minimum size; [`SweepError::Unnamed`] if the callback
    /// gives no name for a face.
    ///
    /// # Cost
    /// O(objects of the profile) plus O(faces of the world) for finding the face of the profile; per edge of the
    /// profile two edges, a side face of four lanes and a surface.
    fn extrude(
        &mut self,
        profile: BodyId,
        vector: Vec3,
        body: Name,
        name: impl FnMut(&World, SweepCell) -> Option<Name>,
    ) -> Result<BodyId, SweepError>;
}

impl OperationsWorld for World {
    fn planar_sheet(
        &mut self,
        plane: Plane,
        loops: &[ProfileLoop],
        face: Name,
        body: Name,
    ) -> Result<BodyId, ProfileError> {
        profile::planar_sheet(self, plane, loops, face, body)
    }

    fn extrude(
        &mut self,
        profile: BodyId,
        vector: Vec3,
        body: Name,
        name: impl FnMut(&World, SweepCell) -> Option<Name>,
    ) -> Result<BodyId, SweepError> {
        sweep::extrude(self, profile, vector, body, name)
    }
}

/// The extensions of this layer, to import with `use pm_operations::prelude::*`.
pub mod prelude {
    pub use crate::OperationsWorld;
}

#[cfg(test)]
mod tests;
