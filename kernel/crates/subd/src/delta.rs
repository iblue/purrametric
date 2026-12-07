//! What changed between two versions of a cage: the elements added, removed and changed, found by the persistent arenas
//! without a walk over the unchanged elements.

use pm_arena::ArenaChange;

use crate::cage::Cage;
use crate::ids::{CageEdgeId, CageFaceId, CageVertexId};

/// The difference between a cage and an older version of it.
///
/// Invariant: each list is in ascending order of the handles; an element is `Added` if the older version does not hold
/// its handle, `Removed` if only the older one does, `Changed` if both hold it and the records differ (a position, a
/// tag, the ends of an edge, the corners of a face). Established by [`Cage::changes_since`].
///
/// # Cost
/// 16 bytes per changed element.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct CageChanges {
    /// The changes of the vertices.
    pub vertices: Vec<ArenaChange<CageVertexId>>,
    /// The changes of the edges.
    pub edges: Vec<ArenaChange<CageEdgeId>>,
    /// The changes of the faces.
    pub faces: Vec<ArenaChange<CageFaceId>>,
}

impl CageChanges {
    /// True if nothing changed.
    pub fn is_empty(&self) -> bool {
        self.vertices.is_empty() && self.edges.is_empty() && self.faces.is_empty()
    }
}

impl Cage {
    /// What changed from `older` to this cage; empty if the two are not versions of one cage (they do not share the
    /// family of their handles: a cage read from a file, or built anew), in which case no difference is known.
    ///
    /// # Parameters
    /// - `older`: another version of the same cage.
    ///
    /// # Returns
    /// The elements added, removed and changed, by their handles.
    ///
    /// # Cost
    /// O(changed leaves of the arenas), independent of the size of the cage: the arenas skip the subtrees the two
    /// versions share.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::Vec3;
    /// use pm_subd::{Cage, CageBuilder};
    ///
    /// let mut builder = CageBuilder::new(&Cage::new());
    /// let corners = [Vec3::ZERO, Vec3::X, Vec3::Y].map(|p| builder.add_vertex(p));
    /// builder.add_face(&corners);
    /// let before = builder.finish().cage;
    /// let mut builder = CageBuilder::new(&before);
    /// builder.set_position(corners[0], Vec3::new(0.0, 0.0, 1.0));
    /// let after = builder.finish().cage;
    /// let changes = after.changes_since(&before).expect("versions of one cage");
    /// assert_eq!(changes.vertices.len(), 1);
    /// assert!(changes.edges.is_empty() && changes.faces.is_empty());
    /// // A cage of another family has no known difference.
    /// assert!(after.changes_since(&Cage::new()).is_none());
    /// ```
    pub fn changes_since(&self, older: &Cage) -> Option<CageChanges> {
        let one_family = self.vertices.same_family(&older.vertices)
            && self.edges.same_family(&older.edges)
            && self.faces.same_family(&older.faces);
        one_family.then(|| CageChanges {
            vertices: self.vertices.diff(&older.vertices),
            edges: self.edges.diff(&older.edges),
            faces: self.faces.diff(&older.faces),
        })
    }
}
