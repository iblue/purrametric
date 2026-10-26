//! The index of a state: every root of a name to the faces, edges and vertices of the world that carry it.
//!
//! All pieces of a face share the root and stand under the same entry; the edges between pieces of A and pieces of B
//! stand under Edge(A, B); a merged object also stands under the roots of its parts. Bodies are not in the index:
//! they are few and are walked.
//!
//! Why over faces, edges and vertices alike: a reference of every kind is resolved the same way, one lookup per root.
//! Finding edges only through their faces would be a fifth of the size, but two-staged and incomplete: after deleting
//! a face the boundary edge still carries Edge(A, B), but there is no face A to find it through.

use pm_arena::PersistentMap;
use pm_naming::{EntityKind, Name};
use pm_topology::{EdgeId, FaceId, VertexId};

use crate::reference::Located;

/// An object of the world in the index.
///
/// # Cost
/// 8 bytes, `Copy`.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum IndexEntry {
    /// A face.
    Face(FaceId),
    /// An edge.
    Edge(EdgeId),
    /// A vertex.
    Vertex(VertexId),
}

impl IndexEntry {
    /// The entry of a located face, edge or vertex: the inverse of [`IndexEntry::located`].
    ///
    /// # Preconditions
    /// `object` is a face, an edge or a vertex; nothing else is in the index.
    pub fn of(object: Located) -> IndexEntry {
        match object {
            Located::Face(f) => IndexEntry::Face(f),
            Located::Edge(e) => IndexEntry::Edge(e),
            Located::Vertex(v) => IndexEntry::Vertex(v),
            other => panic!("only faces, edges and vertices are in the index, got {other:?}"),
        }
    }

    /// The object as it is located in a state.
    pub fn located(self) -> Located {
        match self {
            IndexEntry::Face(f) => Located::Face(f),
            IndexEntry::Edge(e) => Located::Edge(e),
            IndexEntry::Vertex(v) => Located::Vertex(v),
        }
    }

    /// The kind of the object.
    pub fn kind(self) -> EntityKind {
        self.located().kind()
    }
}

/// Root of a name → the objects of the world with this root.
///
/// Invariant: every list is sorted and free of duplicates and not empty; an entry stands under exactly the roots of
/// the name of its object. Established by [`NameIndex::insert`] and [`NameIndex::remove`], called by the naming at
/// the end of every feature for exactly the objects it created, changed or removed.
///
/// # Cost
/// 16 bytes inline; clone O(1). Per object one entry of 8 bytes in the list of each of its roots (usually one), per
/// root a leaf of the map. A feature that creates or changes k objects copies O(k log n) nodes.
#[derive(Clone, Debug, Default)]
pub struct NameIndex {
    entries: PersistentMap<Name, Vec<IndexEntry>>,
}

impl NameIndex {
    /// An empty index.
    pub fn new() -> NameIndex {
        NameIndex::default()
    }

    /// The objects of the kind `kind` that carry one of the roots of `name`: one lookup per root, sorted by
    /// [`Located`], without duplicates.
    ///
    /// Deviation: takes no world, because the entries are the IDs themselves.
    ///
    /// # Cost
    /// One lookup per root of the name (usually one) plus the length of the lists.
    pub fn candidates(&self, name: &Name, kind: EntityKind) -> Vec<Located> {
        let mut found: Vec<Located> = Vec::new();
        for root in name.roots() {
            if let Some(list) = self.entries.get(&root) {
                found.extend(list.iter().filter(|e| e.kind() == kind).map(|e| e.located()));
            }
        }
        found.sort();
        found.dedup();
        found
    }

    /// The objects under exactly this root, of every kind; empty if there are none.
    pub fn under(&self, root: &Name) -> &[IndexEntry] {
        self.entries.get(root).map_or(&[], Vec::as_slice)
    }

    /// Enters `entry` under every root of `name`.
    ///
    /// # Cost
    /// Per root a lookup, an insertion into a short list and the copied path of the map.
    pub fn insert(&mut self, name: &Name, entry: IndexEntry) {
        for root in name.roots() {
            let mut list = self.entries.get(&root).cloned().unwrap_or_default();
            if let Err(at) = list.binary_search(&entry) {
                list.insert(at, entry);
                self.entries.set(root, list);
            }
        }
    }

    /// Removes `entry` under every root of `name`; a list that becomes empty goes.
    ///
    /// # Cost
    /// As [`NameIndex::insert`].
    pub fn remove(&mut self, name: &Name, entry: IndexEntry) {
        for root in name.roots() {
            let Some(list) = self.entries.get(&root) else {
                continue;
            };
            let Ok(at) = list.binary_search(&entry) else {
                continue;
            };
            let mut list = list.clone();
            list.remove(at);
            if list.is_empty() {
                self.entries.remove(&root);
            } else {
                self.entries.set(root, list);
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use pm_arena::Id;
    use pm_naming::Token;

    use super::*;

    #[test]
    fn entries_and_located_objects_convert_both_ways() {
        let entries = [
            IndexEntry::Face(FaceId::from_index(1)),
            IndexEntry::Edge(EdgeId::from_index(2)),
            IndexEntry::Vertex(VertexId::from_index(3)),
        ];
        for entry in entries {
            assert_eq!(IndexEntry::of(entry.located()), entry);
        }
    }

    #[test]
    #[should_panic(expected = "only faces, edges and vertices")]
    fn a_body_has_no_entry() {
        IndexEntry::of(Located::Body(pm_topology::BodyId::from_index(0)));
    }

    fn face(role: Token) -> Name {
        Name::created(Name::numbered(None, Token::Extrude, 1), role, vec![])
    }

    #[test]
    fn an_entry_is_found_under_its_root_and_only_by_its_kind() {
        let mut index = NameIndex::new();
        let side = face(Token::Side);
        index.insert(&side, IndexEntry::Face(FaceId::from_index(3)));
        assert_eq!(
            index.candidates(&side, EntityKind::Face),
            vec![Located::Face(FaceId::from_index(3))]
        );
        assert!(index.candidates(&side, EntityKind::Edge).is_empty());
        assert!(index.candidates(&face(Token::End), EntityKind::Face).is_empty());
    }

    #[test]
    fn edges_of_merged_faces_are_found_under_every_part() {
        let mut index = NameIndex::new();
        let (a, b, c) = (face(Token::Side), face(Token::Start), face(Token::End));
        let merged = Name::edge(vec![Name::merged(vec![a.clone(), b.clone()]), c.clone()]);
        index.insert(&merged, IndexEntry::Edge(EdgeId::from_index(1)));
        let expected = vec![Located::Edge(EdgeId::from_index(1))];
        assert_eq!(
            index.candidates(&Name::edge(vec![a, c.clone()]), EntityKind::Edge),
            expected
        );
        assert_eq!(index.candidates(&Name::edge(vec![b, c]), EntityKind::Edge), expected);
    }

    #[test]
    fn entries_are_sorted_without_duplicates_and_removed_lists_go() {
        let mut index = NameIndex::new();
        let side = face(Token::Side);
        for i in [5, 2, 5] {
            index.insert(&side, IndexEntry::Face(FaceId::from_index(i)));
        }
        assert_eq!(
            index.under(&side),
            &[
                IndexEntry::Face(FaceId::from_index(2)),
                IndexEntry::Face(FaceId::from_index(5))
            ]
        );
        let before = index.clone();
        index.remove(&side, IndexEntry::Face(FaceId::from_index(2)));
        index.remove(&side, IndexEntry::Face(FaceId::from_index(5)));
        assert!(index.under(&side).is_empty());
        assert_eq!(before.under(&side).len(), 2, "a clone keeps its version");
    }
}
