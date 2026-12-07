//! The check of the invariants of a cage.

use pm_numerics::Box3;

use crate::cage::Cage;
use crate::error::CageError;

impl Cage {
    /// Checks every invariant of the cage and names the first violation: the shape of faces and edges, manifoldness,
    /// orientation and valence (all established by building the dense index, which refuses a cage that violates one),
    /// then the positions, then the semi-sharp tags and last the symmetries (which build and check the expanded cage).
    ///
    /// The cage a [`CageBuilder`](crate::CageBuilder) returns may violate them; [`Cage::apply`] checks every cage an
    /// operation returns, and a cage read from a file is checked when it is read.
    ///
    /// # Returns
    /// Nothing if the cage is valid. A valid cage has its index built, so the next call of [`Cage::topology`] is free.
    ///
    /// # Errors
    /// The first violation found, with the element that violates the invariant: [`CageError::invariant`] says which
    /// one. The order of the search is fixed: the order of [`CageTopology::build`](crate::CageTopology::build), then the positions in the order of
    /// the vertices, then the tags in the order of the edges.
    ///
    /// # Cost
    /// O(elements log elements) the first time after a change of the topology, O(elements) afterwards.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::Vec3;
    /// use pm_subd::{Cage, CageBuilder, CageError};
    ///
    /// let mut builder = CageBuilder::new(&Cage::new());
    /// let a = builder.add_vertex(Vec3::ZERO);
    /// let b = builder.add_vertex(Vec3::X);
    /// let c = builder.add_vertex(Vec3::Y);
    /// let face = builder.add_face(&[a, b, c]);
    /// let cage = builder.finish().cage;
    /// assert_eq!(cage.check(), Ok(()));
    ///
    /// // The same vertices as a triangle twice, one run against the other: the edges then have two faces that run
    /// // through them in the same direction.
    /// let mut builder = CageBuilder::new(&cage);
    /// builder.add_face(&[a, b, c]);
    /// let doubled = builder.finish().cage;
    /// assert!(matches!(doubled.check(), Err(CageError::EdgeNotOriented(_))));
    /// # let _ = face;
    /// ```
    pub fn check(&self) -> Result<(), CageError> {
        self.try_topology()?;
        self.check_positions()?;
        for (id, edge) in self.edges() {
            if !edge.sharpness().is_valid() {
                return Err(CageError::SharpnessOutOfRange(id));
            }
        }
        self.check_symmetries()
    }

    /// Checks the invariant of the positions alone: every position is finite and inside the model space.
    ///
    /// The operations that only move vertices check the cage with this: the topology they keep was checked before.
    ///
    /// # Errors
    /// [`CageError::PositionNotFinite`] or [`CageError::PositionOutsideModel`] for the first vertex, in the order of
    /// the vertices, that violates it.
    ///
    /// # Cost
    /// O(vertices), no allocation.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::Vec3;
    /// use pm_subd::{Cage, CageBuilder, CageError};
    ///
    /// let mut builder = CageBuilder::new(&Cage::new());
    /// let a = builder.add_vertex(Vec3::ZERO);
    /// assert_eq!(builder.cage().check_positions(), Ok(()));
    /// builder.set_position(a, Vec3::new(f64::NAN, 0.0, 0.0));
    /// assert_eq!(builder.cage().check_positions(), Err(CageError::PositionNotFinite(a)));
    /// ```
    pub fn check_positions(&self) -> Result<(), CageError> {
        let space = Box3::model_space();
        for (id, vertex) in self.vertices() {
            if !vertex.position().is_finite() {
                return Err(CageError::PositionNotFinite(id));
            }
            if !space.contains(vertex.position()) {
                return Err(CageError::PositionOutsideModel(id));
            }
        }
        Ok(())
    }
}
