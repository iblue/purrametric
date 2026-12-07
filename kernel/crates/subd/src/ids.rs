//! The handles of the elements of a cage: typed ids into its arenas, and the dense indices of its half-edge index.
//!
//! An id is a handle inside a session: it names a slot of an arena and means nothing in another cage family. A dense
//! index is a position in the flat tables of a [`CageTopology`](crate::CageTopology): the rank of an element among the
//! elements its version of the cage holds, valid for that index only.

use pm_arena::{Arena, Id};

pm_arena::define_id! {
    /// A vertex of a cage: a slot of the vertex arena.
    pub struct CageVertexId;
}

pm_arena::define_id! {
    /// An edge of a cage: a slot of the edge arena.
    pub struct CageEdgeId;
}

pm_arena::define_id! {
    /// A face of a cage: a slot of the face arena.
    pub struct CageFaceId;
}

/// Defines a dense index: an [`Id`] with the conversions to and from a position in a table.
macro_rules! dense_index {
    ($(#[$meta:meta])* $name:ident) => {
        pm_arena::define_id! {
            $(#[$meta])*
            pub struct $name;
        }

        impl $name {
            /// The position of the element in the tables of its index.
            pub fn at(self) -> usize {
                <$name as Id>::index(self) as usize
            }

            /// The index of the element at position `at` of the tables.
            ///
            /// # Preconditions
            /// `at` < `u32::MAX`; a cage never comes close.
            pub fn from_at(at: usize) -> $name {
                match u32::try_from(at) {
                    Ok(index) => <$name as Id>::from_index(index),
                    Err(_) => panic!("a dense index is below u32::MAX, got {at}"),
                }
            }
        }
    };
}

dense_index! {
    /// The rank of a vertex among the vertices of one version of a cage.
    VertexIndex
}

dense_index! {
    /// The rank of an edge among the edges of one version of a cage.
    EdgeIndex
}

dense_index! {
    /// The rank of a face among the faces of one version of a cage.
    FaceIndex
}

dense_index! {
    /// A half-edge of a cage: a face together with one of its sides, numbered face by face in the order of the corners,
    /// so that the half-edges of the face with rank k lie together and the first of them leaves its first corner.
    HalfEdgeIndex
}

/// The two-way table between the ids of an arena and the dense indices of the elements it holds.
///
/// Invariant: `ids` lists the occupied ids of the arena in ascending order, the id at position k has the dense index
/// k, and `slots[id.index()]` is that dense index for every id of `ids` and empty for every other. Established by
/// [`IdTable::new`]; the table is never changed.
///
/// # Cost
/// 4 bytes per id of the family (the slots, which have gaps where ids were removed or taken by other versions) and 4
/// per element; no allocation per element.
#[derive(Clone, Debug)]
pub(crate) struct IdTable<I, D> {
    ids: Vec<I>,
    slots: Vec<Option<D>>,
}

impl<I: Id, D: Id> IdTable<I, D> {
    /// The table of the elements of `arena`.
    ///
    /// # Cost
    /// O(`Arena::id_count`), two allocations.
    pub(crate) fn new<T>(arena: &Arena<I, T>) -> IdTable<I, D> {
        let mut slots: Vec<Option<D>> = vec![None; arena.id_count() as usize];
        let mut ids = Vec::with_capacity(arena.live() as usize);
        for (id, _) in arena.iter() {
            slots[id.index() as usize] = Some(D::from_index(ids.len() as u32));
            ids.push(id);
        }
        IdTable { ids, slots }
    }

    /// The number of elements.
    pub(crate) fn len(&self) -> usize {
        self.ids.len()
    }

    /// The id of the element with the dense index `index`.
    ///
    /// # Preconditions
    /// `index` < [`IdTable::len`].
    pub(crate) fn id(&self, index: D) -> I {
        self.ids[index.index() as usize]
    }

    /// The dense index of the element with `id`; empty if the arena does not hold it.
    pub(crate) fn index(&self, id: I) -> Option<D> {
        self.slots.get(id.index() as usize).copied().flatten()
    }

    /// The ids in the order of their dense indices.
    pub(crate) fn ids(&self) -> &[I] {
        &self.ids
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_table_ranks_the_occupied_ids_in_ascending_order() {
        let mut arena: Arena<CageVertexId, u32> = Arena::new();
        let ids: Vec<CageVertexId> = (0..20).map(|k| arena.insert(k)).collect();
        arena.remove(ids[3]);
        arena.remove(ids[11]);
        let table: IdTable<CageVertexId, VertexIndex> = IdTable::new(&arena);
        assert_eq!(table.len(), 18);
        assert_eq!(table.index(ids[3]), None);
        assert_eq!(table.index(ids[4]).map(VertexIndex::at), Some(3));
        for (rank, &id) in table.ids().iter().enumerate() {
            assert_eq!(table.index(id).map(VertexIndex::at), Some(rank));
            assert_eq!(table.id(VertexIndex::from_at(rank)), id);
        }
        // An id of another version that this table never saw.
        assert_eq!(table.index(CageVertexId::from_index(10_000)), None);
    }

    #[test]
    fn dense_indices_convert_to_positions_and_back() {
        assert_eq!(FaceIndex::from_at(7).at(), 7);
        assert_eq!(std::mem::size_of::<Option<HalfEdgeIndex>>(), 4);
    }
}
