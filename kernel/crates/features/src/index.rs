//! The index of a state: every key of a name ([`Name::keys`]) to the faces, edges and vertices of the world whose
//! names have it.
//!
//! An object stands under each key of its name: a face usually under one (its creator and role above its source), a
//! merged face under those of all its parts, an edge under the keys of its faces with the step "edge" above them, a
//! vertex likewise. A reference asks the query of its name ([`Name::query`]): for each element it needs a partner for
//! (a source, a face, an object around) the objects under a key of that element, intersected over the elements, and
//! united over the parts of a merged name. The answer holds every object whose name the reference relates to (not
//! `Disjoint`), and [`Name::relate`] decides among them; an object found by its exact name is found the same way.
//! Bodies are not in the index: they are few and are walked.
//!
//! Faces, edges and vertices are indexed alike, so a reference of every kind is resolved the same way. An edge is
//! found also where a face it is named after is gone: after deleting a face A the boundary edge still carries
//! Edge(A, B) and stands under the keys of A and of B.

use pm_arena::PersistentMap;
use pm_naming::{EntityKind, Name, NameKey};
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

/// A change of the name of an object of the index: before (none for an object that is new) and after (none for one
/// that is gone).
#[derive(Clone, Debug)]
pub struct IndexChange {
    /// The object.
    pub entry: IndexEntry,
    /// Its name before the change; none if the object is new.
    pub before: Option<Name>,
    /// Its name after the change; none if the object is gone.
    pub after: Option<Name>,
}

/// Key of a name → the objects of the world whose names have it.
///
/// Invariant: every list is sorted and free of duplicates and not empty; an entry stands under exactly the keys of
/// the name of its object. Established by [`NameIndex::update`], called by the naming at the end of every feature for
/// exactly the objects it created, changed or removed.
///
/// # Cost
/// 16 bytes inline; clone O(1). Per object one entry of 8 bytes in the list of each of its keys: a face of one source
/// 1, an edge 2, a vertex of three faces 3, a merged face one per part and its edges and vertices accordingly; per key
/// a leaf of the map. A feature that changes k keys copies O(k log n) nodes and the lists under them once each.
#[derive(Clone, Debug, Default)]
pub struct NameIndex {
    entries: PersistentMap<NameKey, Vec<IndexEntry>>,
}

impl NameIndex {
    /// An empty index.
    pub fn new() -> NameIndex {
        NameIndex::default()
    }

    /// The objects of every kind the query of `name` admits ([`pm_naming::KeyQuery::answer`]): every object whose
    /// name `name` relates to (not `Disjoint`), and some it does not. Sorted, without duplicates.
    ///
    /// # Cost
    /// One lookup per key of the query and the merge of the lists: one list for a face of one source; for an edge
    /// between faces of m and n edges the two lists, O(min(m, n) · log max(m, n)); one allocation.
    pub fn offered(&self, name: &Name) -> Vec<IndexEntry> {
        let under = |key: NameKey| self.entries.get(&key).map_or(&[][..], Vec::as_slice);
        name.query().answer(&under).into_owned()
    }

    /// The objects of the kind `kind` among [`NameIndex::offered`], sorted by [`Located`].
    ///
    /// # Cost
    /// As [`NameIndex::offered`].
    pub fn candidates(&self, name: &Name, kind: EntityKind) -> Vec<Located> {
        self.offered(name)
            .into_iter()
            .filter(|e| e.kind() == kind)
            .map(IndexEntry::located)
            .collect()
    }

    /// Takes the changes of the names of objects: removes each object from the keys of its name before and enters it
    /// under the keys of its name after, the changes in their order.
    ///
    /// # Cost
    /// Per change the keys of both names (cached in their nodes); per key that changes one lookup, one copy of its
    /// list merged with what is added and removed, O(list + changes), and the copied path of the map. A face of m
    /// edges created by one feature costs O(m) for the list of the face, not O(m²).
    pub fn update(&mut self, changes: &[IndexChange]) {
        // Per key and object the last operation decides: a change removes before it adds.
        let mut operations: Vec<(NameKey, IndexEntry, usize, bool)> = Vec::new();
        for (at, change) in changes.iter().enumerate() {
            let sequence = 2 * at;
            if let Some(before) = &change.before {
                operations.extend(before.keys().into_iter().map(|k| (k, change.entry, sequence, false)));
            }
            if let Some(after) = &change.after {
                operations.extend(after.keys().into_iter().map(|k| (k, change.entry, sequence + 1, true)));
            }
        }
        operations.sort_unstable_by_key(|&(key, entry, sequence, _)| (key, entry, sequence));
        for under_key in operations.chunk_by(|a, b| a.0 == b.0) {
            let key = under_key[0].0;
            let (mut added, mut removed) = (Vec::new(), Vec::new());
            for of_entry in under_key.chunk_by(|a, b| a.1 == b.1) {
                let &(_, entry, _, adds) = of_entry.last().expect("a chunk is not empty");
                if adds {
                    added.push(entry);
                } else {
                    removed.push(entry);
                }
            }
            let old = self.entries.get(&key).map_or(&[][..], Vec::as_slice);
            let list = merged(old, &added, &removed);
            if list.is_empty() {
                self.entries.remove(&key);
            } else if list != old {
                self.entries.set(key, list);
            }
        }
    }

    /// Enters `entry` under every key of `name`: [`NameIndex::update`] with one new object.
    ///
    /// # Cost
    /// As [`NameIndex::update`].
    pub fn insert(&mut self, name: &Name, entry: IndexEntry) {
        self.update(&[IndexChange {
            entry,
            before: None,
            after: Some(name.clone()),
        }]);
    }

    /// Removes `entry` from every key of `name`; a list that becomes empty goes. [`NameIndex::update`] with one object
    /// that is gone.
    ///
    /// # Cost
    /// As [`NameIndex::update`].
    pub fn remove(&mut self, name: &Name, entry: IndexEntry) {
        self.update(&[IndexChange {
            entry,
            before: Some(name.clone()),
            after: None,
        }]);
    }
}

/// The sorted list `old` without `removed` and with `added`, sorted, without duplicates.
///
/// # Preconditions
/// `old`, `added` and `removed` are sorted and free of duplicates.
///
/// # Cost
/// O(old · log removed + added), one allocation.
fn merged(old: &[IndexEntry], added: &[IndexEntry], removed: &[IndexEntry]) -> Vec<IndexEntry> {
    let mut list = Vec::with_capacity(old.len() + added.len());
    let mut kept = old
        .iter()
        .copied()
        .filter(|e| removed.binary_search(e).is_err())
        .peekable();
    let mut new = added.iter().copied().peekable();
    loop {
        let next = match (kept.peek(), new.peek()) {
            (None, None) => break,
            (Some(&k), None) => {
                kept.next();
                k
            }
            (None, Some(&a)) => {
                new.next();
                a
            }
            (Some(&k), Some(&a)) => {
                if k <= a {
                    kept.next();
                }
                if a <= k {
                    new.next();
                }
                k.min(a)
            }
        };
        list.push(next);
    }
    list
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
    fn an_entry_is_found_by_its_name_and_only_by_its_kind() {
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
        let faces = [2, 5].map(|i| IndexEntry::Face(FaceId::from_index(i)));
        assert_eq!(index.offered(&side), faces);
        let before = index.clone();
        for entry in faces {
            index.remove(&side, entry);
        }
        assert!(index.offered(&side).is_empty());
        assert!(index.entries.is_empty(), "a list that becomes empty goes");
        assert_eq!(before.offered(&side).len(), 2, "a clone keeps its version");
    }

    fn side_of(k: u32) -> Name {
        let line = Name::numbered(Some(Name::numbered(None, Token::Sketch, 1)), Token::Line, k);
        Name::created(Name::numbered(None, Token::Extrude, 1), Token::Side, vec![line])
    }

    #[test]
    fn an_edge_between_faces_of_three_and_seven_parts_is_found_by_the_names_before_the_merges() {
        let mut index = NameIndex::new();
        let (first, second) = (
            Name::merged((1..=3).map(side_of).collect()),
            Name::merged((10..17).map(side_of).collect()),
        );
        let edge = IndexEntry::Edge(EdgeId::from_index(7));
        index.insert(&Name::edge(vec![first, second]), edge);
        for (a, b) in [(1, 10), (3, 16), (2, 13)] {
            assert_eq!(
                index.candidates(&Name::edge(vec![side_of(a), side_of(b)]), EntityKind::Edge),
                vec![edge.located()],
                "the edge of side {a} and side {b}"
            );
        }
        assert!(
            index
                .candidates(&Name::edge(vec![side_of(1), side_of(4)]), EntityKind::Edge)
                .is_empty()
        );
    }

    #[test]
    fn an_update_takes_every_change_at_once_and_a_change_removes_before_it_adds() {
        let mut index = NameIndex::new();
        let (a, b) = (side_of(1), side_of(2));
        let entry = |i| IndexEntry::Face(FaceId::from_index(i));
        let new = |i, name: &Name| IndexChange {
            entry: entry(i),
            before: None,
            after: Some(name.clone()),
        };
        index.update(&(0..100).map(|i| new(i, &a)).collect::<Vec<_>>());
        assert_eq!(index.offered(&a), (0..100).map(entry).collect::<Vec<_>>());
        // Renamed from a to b, renamed within a (a change to the same name), and gone: one update.
        index.update(&[
            IndexChange {
                entry: entry(3),
                before: Some(a.clone()),
                after: Some(b.clone()),
            },
            IndexChange {
                entry: entry(4),
                before: Some(a.clone()),
                after: Some(a.clone()),
            },
            IndexChange {
                entry: entry(5),
                before: Some(a.clone()),
                after: None,
            },
        ]);
        let left: Vec<IndexEntry> = (0..100).filter(|&i| i != 3 && i != 5).map(entry).collect();
        assert_eq!(index.offered(&a), left);
        assert_eq!(index.offered(&b), vec![entry(3)]);
        // The same as one change at a time.
        let mut single = NameIndex::new();
        for i in 0..100 {
            single.insert(&a, entry(i));
        }
        single.remove(&a, entry(3));
        single.insert(&b, entry(3));
        single.remove(&a, entry(5));
        assert_eq!(single.offered(&a), index.offered(&a));
        assert_eq!(single.offered(&b), index.offered(&b));
    }

    #[test]
    fn a_merged_list_drops_what_is_removed_and_adds_in_order() {
        let e = |i| IndexEntry::Edge(EdgeId::from_index(i));
        assert_eq!(
            merged(&[e(1), e(3), e(5)], &[e(2), e(3), e(6)], &[e(5)]),
            vec![e(1), e(2), e(3), e(6)]
        );
        assert!(merged(&[e(1)], &[], &[e(1)]).is_empty());
        assert_eq!(merged(&[], &[e(4)], &[]), vec![e(4)]);
    }
}
