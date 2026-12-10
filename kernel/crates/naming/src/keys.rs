//! The keys of a name and the query of a reference, by which an index of names offers the objects a reference can
//! relate to without relating it to every object.
//!
//! A key is a path from a name down to one of its leaves (a numbered name, or a creator and a role without a source)
//! with the steps it passes above the leaf: "created by c in the role r", "edge", "vertex"; a merged name adds no step
//! and has the keys of all its parts. Keys are taken of the root of a name (every link stripped). The query of a name
//! follows the same structure: an intersection over the elements [`Name::relate`] requires a partner for (the sources
//! of a created name, the faces of an edge, the objects around a vertex), a union over the parts of a merged name.
//!
//! Invariant, by induction over the cases of [`Name::relate`]: if `relate` does not find `b` `Disjoint` from `a`, the
//! query of `a` admits the keys of `b`; and the query of every name admits its own keys. An index that holds each
//! object under its keys and answers a query as [`KeyQuery::answer`] does therefore offers every object a reference
//! relates to, and `relate` decides among them.
//!
//! The number of keys of a name is the sum over its leaves, not the product over its elements: an edge between faces
//! merged from k and l parts has k + l keys.

use std::borrow::Cow;
use std::hash::Hasher;

use pm_numerics::StableHasher;

use crate::name::{Name, NameBody, NameKind};
use crate::token::Token;

/// A key of a name: a path from the name down to one of its leaves with the steps above the leaf, as its hash.
///
/// Two different paths may share a hash; an index then offers the objects of both under it, which only adds
/// candidates that [`Name::relate`] finds `Disjoint`.
///
/// # Cost
/// 8 bytes, `Copy`.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct NameKey(u64);

/// Which names a reference can relate to, as a question to the keys of a name: the names under a key, under any of
/// several questions, or under all of them.
///
/// Invariant: `Any` and `All` have at least two parts and no part of their own kind. Established by
/// [`Name::query`].
///
/// # Cost
/// A node per element of the name that has several (sources, faces, objects around, parts), a key per leaf.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum KeyQuery {
    /// The names that have this key.
    Key(NameKey),
    /// The names any of these admit: the parts of a merged name.
    Any(Vec<KeyQuery>),
    /// The names all of these admit: the elements of a name that each need a partner.
    All(Vec<KeyQuery>),
}

/// A step of a key above the key of an element of a name.
#[derive(Clone, Copy)]
enum Step<'a> {
    /// From a source to the name created from it by the creator in the role.
    Created(&'a Name, Token),
    /// From a face to an edge at it.
    Edge,
    /// From an object around a vertex to the vertex.
    Vertex,
}

impl Step<'_> {
    /// The key of the path that goes up this step from the path `key`.
    fn above(self, key: NameKey) -> NameKey {
        let mut h = StableHasher::new();
        match self {
            Step::Created(creator, role) => {
                h.add(u64::from(NameKind::Created.value()));
                h.add(creator.hash());
                h.add(u64::from(role.value()));
                h.add(u64::from(true));
            }
            Step::Edge => h.add(u64::from(NameKind::Edge.value())),
            Step::Vertex => h.add(u64::from(NameKind::Vertex.value())),
        }
        h.add(key.0);
        NameKey(h.finish())
    }
}

/// The key of a numbered name as a leaf.
fn numbered_leaf(name: &Name) -> NameKey {
    let mut h = StableHasher::new();
    h.add(u64::from(NameKind::Numbered.value()));
    h.add(name.hash());
    NameKey(h.finish())
}

/// The key of a name created by `creator` in the role `role` without a source, a leaf.
fn bare_leaf(creator: &Name, role: Token) -> NameKey {
    let mut h = StableHasher::new();
    h.add(u64::from(NameKind::Created.value()));
    h.add(creator.hash());
    h.add(u64::from(role.value()));
    h.add(u64::from(false));
    NameKey(h.finish())
}

/// The elements of a root that its keys and its query go through, with the step above them; `None` for a leaf. The
/// parts of a merged name have no step.
fn elements(root: &Name) -> Option<(&[Name], Option<Step<'_>>)> {
    match root.body() {
        NameBody::Numbered { .. } => None,
        NameBody::Created { sources, .. } if sources.is_empty() => None,
        NameBody::Created { creator, role, sources } => Some((sources, Some(Step::Created(creator, *role)))),
        NameBody::Edge { faces } => Some((faces, Some(Step::Edge))),
        NameBody::Vertex { around } => Some((around, Some(Step::Vertex))),
        NameBody::Merged { parts } => Some((parts, None)),
        NameBody::Linked { .. } => panic!("a root carries no link, got {}", root.to_text()),
    }
}

/// The key of a root that is a leaf.
///
/// # Preconditions
/// `root` is a numbered name or a created name without a source.
fn leaf(root: &Name) -> NameKey {
    match root.body() {
        NameBody::Numbered { .. } => numbered_leaf(root),
        NameBody::Created { creator, role, .. } => bare_leaf(creator, *role),
        _ => panic!("only a numbered name and a created name without a source are leaves"),
    }
}

/// The keys of `root`, sorted, each once: the cached keys of its elements with the step above them, or its leaf.
///
/// # Preconditions
/// `root` is its own root; so are its embedded names.
pub(crate) fn compute(root: &Name) -> Vec<NameKey> {
    let Some((elements, step)) = elements(root) else {
        return vec![leaf(root)];
    };
    let mut keys = Vec::new();
    for element in elements {
        let inner = element.own_keys();
        match step {
            Some(step) => keys.extend(inner.iter().map(|&k| step.above(k))),
            None => keys.extend_from_slice(inner),
        }
    }
    keys.sort_unstable();
    keys.dedup();
    keys
}

/// The query of `root`: its leaf, the intersection over the elements of their queries with the step above, or the
/// union over the parts of a merged name.
///
/// # Preconditions
/// `root` is its own root; so are its embedded names.
pub(crate) fn query(root: &Name) -> KeyQuery {
    let Some((elements, step)) = elements(root) else {
        return KeyQuery::Key(leaf(root));
    };
    let parts = elements.iter().map(|e| {
        let q = query(e);
        match step {
            Some(step) => q.above(step),
            None => q,
        }
    });
    KeyQuery::joined(parts, step.is_some())
}

impl KeyQuery {
    /// The parts joined into one query, an intersection if `all`, else a union: a single part alone, a part of the
    /// same kind taken apart into its parts, equal parts once.
    fn joined(parts: impl Iterator<Item = KeyQuery>, all: bool) -> KeyQuery {
        let mut unique: Vec<KeyQuery> = Vec::new();
        let mut add = |part: KeyQuery| {
            if !unique.contains(&part) {
                unique.push(part);
            }
        };
        for part in parts {
            match (part, all) {
                (KeyQuery::All(inner), true) | (KeyQuery::Any(inner), false) => inner.into_iter().for_each(&mut add),
                (part, _) => add(part),
            }
        }
        assert!(!unique.is_empty(), "a query joins at least one part");
        match (unique.len(), all) {
            (1, _) => unique.remove(0),
            (_, true) => KeyQuery::All(unique),
            (_, false) => KeyQuery::Any(unique),
        }
    }

    /// The query with `step` above every key.
    fn above(self, step: Step<'_>) -> KeyQuery {
        match self {
            KeyQuery::Key(k) => KeyQuery::Key(step.above(k)),
            KeyQuery::Any(parts) => KeyQuery::Any(parts.into_iter().map(|q| q.above(step)).collect()),
            KeyQuery::All(parts) => KeyQuery::All(parts.into_iter().map(|q| q.above(step)).collect()),
        }
    }

    /// True if a name with the keys `keys` is one this query asks for.
    ///
    /// # Preconditions
    /// `keys` is sorted, as [`Name::keys`] gives them.
    ///
    /// # Cost
    /// A binary search per key of the query.
    pub fn admits(&self, keys: &[NameKey]) -> bool {
        match self {
            KeyQuery::Key(k) => keys.binary_search(k).is_ok(),
            KeyQuery::Any(parts) => parts.iter().any(|q| q.admits(keys)),
            KeyQuery::All(parts) => parts.iter().all(|q| q.admits(keys)),
        }
    }

    /// True if the name `name` is one this query asks for: [`KeyQuery::admits`] with its keys, read from the cache of
    /// its root without a copy.
    ///
    /// # Cost
    /// As [`KeyQuery::admits`], and the keys of `name` on their first use.
    pub fn admits_name(&self, name: &Name) -> bool {
        self.admits(name.root().own_keys())
    }

    /// The answer of an index to this query: `under(key)` is the sorted list, without duplicates, of the objects that
    /// have the key; the answer is the objects the query admits by these lists, sorted, without duplicates. A single
    /// key gives its list without a copy.
    ///
    /// # Cost
    /// One call of `under` per key of the query; a union sorts what its parts give; an intersection searches each
    /// object of its shortest part in the others, O(s · p · log l) for the shortest part s, p parts and the longest
    /// part l; one allocation per union and intersection.
    ///
    /// # Examples
    /// ```
    /// use std::collections::BTreeMap;
    ///
    /// use pm_naming::{Name, NameKey, Token};
    ///
    /// let extrude = Name::numbered(None, Token::Extrude, 1);
    /// let side = |n| Name::created(extrude.clone(), Token::Side, vec![Name::numbered(None, Token::Line, n)]);
    /// let edges = [Name::edge(vec![side(1), side(2)]), Name::edge(vec![side(2), side(3)])];
    /// // An index of the two edges, each by its number, under each of its keys.
    /// let mut index: BTreeMap<NameKey, Vec<usize>> = BTreeMap::new();
    /// for (i, edge) in edges.iter().enumerate() {
    ///     for key in edge.keys() {
    ///         index.entry(key).or_default().push(i);
    ///     }
    /// }
    /// let under = |key| index.get(&key).map_or(&[][..], Vec::as_slice);
    /// // Of the edges at the side of line 2, the one also at the side of line 1.
    /// assert_eq!(edges[0].query().answer(&under).as_ref(), &[0]);
    /// ```
    pub fn answer<'a, T: Copy + Ord + 'a>(&self, under: &impl Fn(NameKey) -> &'a [T]) -> Cow<'a, [T]> {
        match self {
            KeyQuery::Key(k) => Cow::Borrowed(under(*k)),
            KeyQuery::Any(parts) => {
                let mut found: Vec<T> = Vec::new();
                for part in parts {
                    found.extend_from_slice(&part.answer(under));
                }
                found.sort_unstable();
                found.dedup();
                Cow::Owned(found)
            }
            KeyQuery::All(parts) => {
                let mut lists: Vec<Cow<'a, [T]>> = Vec::with_capacity(parts.len());
                for part in parts {
                    let list = part.answer(under);
                    if list.is_empty() {
                        return Cow::Owned(Vec::new());
                    }
                    lists.push(list);
                }
                lists.sort_by_key(|l| l.len());
                let (shortest, others) = lists.split_first().expect("an intersection has at least two parts");
                Cow::Owned(
                    shortest
                        .iter()
                        .copied()
                        .filter(|x| others.iter().all(|l| l.binary_search(x).is_ok()))
                        .collect(),
                )
            }
        }
    }
}

impl Name {
    /// The keys of the name: of its root, sorted, each once. Two names that [`Name::relate`] does not find `Disjoint`
    /// share one; an index holds an object under each of its keys.
    ///
    /// | Root | Keys |
    /// |---|---|
    /// | numbered | the name as a leaf |
    /// | created without a source | the creator and the role as a leaf |
    /// | created from sources | per source each of its keys with the step of the creator and the role above |
    /// | edge, vertex | per face (object around) each of its keys with the step "edge" ("vertex") above |
    /// | merged | the keys of its parts |
    ///
    /// # Cost
    /// A copy of the keys cached in the node of the root; the first call computes them from the cached keys of the
    /// embedded names, one hash per key.
    ///
    /// # Examples
    /// ```
    /// use pm_naming::{Name, Token};
    ///
    /// let extrude = Name::numbered(None, Token::Extrude, 1);
    /// let side = |n| Name::created(extrude.clone(), Token::Side, vec![Name::numbered(None, Token::Line, n)]);
    /// // A face merged from three sides has a key per side; the edge between it and another side one per face part.
    /// let merged = Name::merged(vec![side(1), side(2), side(3)]);
    /// assert_eq!(merged.keys().len(), 3);
    /// assert_eq!(Name::edge(vec![merged, side(4)]).keys().len(), 4);
    /// ```
    pub fn keys(&self) -> Vec<NameKey> {
        self.root().own_keys().to_vec()
    }

    /// The query of the name for an index: for its root, an intersection over the elements [`Name::relate`] requires a
    /// partner for (sources, faces, objects around), a union over the parts of a merged name, the steps of its keys
    /// above. It admits the keys of every name `relate` does not find `Disjoint` from this one.
    ///
    /// # Cost
    /// O(nodes of the root · depth): a node per element with several parts, a hash per key and step.
    ///
    /// # Examples
    /// ```
    /// use pm_naming::{Name, Token};
    ///
    /// let extrude = Name::numbered(None, Token::Extrude, 1);
    /// let side = |n| Name::created(extrude.clone(), Token::Side, vec![Name::numbered(None, Token::Line, n)]);
    /// let edge = Name::edge(vec![side(1), side(2)]);
    /// // The edge at a face that merged side 1 with side 3 still relates to it, and the query admits it.
    /// let later = Name::edge(vec![Name::merged(vec![side(1), side(3)]), side(2)]);
    /// assert!(edge.query().admits(&later.keys()));
    /// assert!(!edge.query().admits(&Name::edge(vec![side(1), side(4)]).keys()));
    /// ```
    pub fn query(&self) -> KeyQuery {
        query(&self.root())
    }
}

#[cfg(test)]
mod tests {
    use pm_numerics::Box3;

    use super::*;
    use crate::link::{Evidence, Key, Link, LinkKind};
    use crate::relation::{Locator, Relation};

    /// A state without objects: every location is unknown.
    struct Nowhere;

    impl Locator for Nowhere {
        fn bounding_box(&self, _: &Name, _: &Name) -> Option<Box3> {
            None
        }
    }

    fn feature(token: Token, k: u32) -> Name {
        Name::numbered(None, token, k)
    }

    fn line(k: u32) -> Name {
        Name::numbered(Some(feature(Token::Sketch, 1)), Token::Line, k)
    }

    /// The side of Extrude 1 swept from line `k`.
    fn side(k: u32) -> Name {
        Name::created(feature(Token::Extrude, 1), Token::Side, vec![line(k)])
    }

    /// A piece of `base` split by Extrude `by`, of rank `rank`.
    fn piece(base: &Name, by: u32, rank: u32) -> Name {
        let key = Key {
            evidence: Evidence::Stored(vec![rank]),
            rank,
            ambiguous: false,
        };
        Name::linked(
            base.clone(),
            Link::new(LinkKind::Piece, feature(Token::Extrude, by), key, None),
        )
    }

    fn merged(ks: impl IntoIterator<Item = u32>) -> Name {
        Name::merged(ks.into_iter().map(side).collect())
    }

    fn shares_a_key(a: &Name, b: &Name) -> bool {
        let theirs = b.keys();
        a.keys().iter().any(|k| theirs.binary_search(k).is_ok())
    }

    /// The pairs of the cases of `relate` that are not `Disjoint`, the reference first.
    fn related_pairs() -> Vec<(&'static str, Name, Name)> {
        let chamfer = feature(Token::Chamfer, 1);
        let blend = |faces: Vec<Name>| Name::created(chamfer.clone(), Token::Blend, vec![Name::edge(faces)]);
        let end = Name::created(feature(Token::Extrude, 1), Token::End, vec![]);
        vec![
            ("numbered / numbered", line(1), line(1)),
            ("created / created", side(1), piece(&side(1), 2, 1)),
            ("created without a source / its piece", end.clone(), piece(&end, 2, 2)),
            (
                "created from an edge / from a later edge at a merged face",
                blend(vec![side(1), side(9)]),
                blend(vec![merged([1, 2]), side(9)]),
            ),
            (
                "created from an edge at a merged face / from the edge before the merge",
                blend(vec![merged([1, 2]), side(9)]),
                blend(vec![side(1), side(9)]),
            ),
            (
                "edge / edge at a piece",
                Name::edge(vec![side(1), side(2)]),
                Name::edge(vec![piece(&side(1), 2, 1), side(2)]),
            ),
            (
                "edge / edge between faces of 3 and 7 parts",
                Name::edge(vec![side(1), side(10)]),
                Name::edge(vec![merged([1, 2, 3]), merged(10..17)]),
            ),
            (
                "vertex / vertex where two of its faces merged",
                Name::vertex(vec![side(1), side(2), side(3)]),
                Name::vertex(vec![merged([1, 2]), side(3)]),
            ),
            (
                "vertex at a piece of a merged face / vertex at one of its parts",
                Name::vertex(vec![piece(&merged([1, 4]), 2, 1), side(2), side(3)]),
                Name::vertex(vec![side(1), side(2), side(3)]),
            ),
            (
                "created from a merged source / from one of its parts",
                Name::created(feature(Token::Mirror, 1), Token::Copy, vec![merged([1, 2])]),
                Name::created(feature(Token::Mirror, 1), Token::Copy, vec![side(2)]),
            ),
            ("merged / merged", merged([1, 2]), merged([2, 3])),
            ("merged / other", merged([1, 2]), side(1)),
            ("other / merged", side(1), merged([1, 2])),
        ]
    }

    #[test]
    fn every_case_of_relate_that_is_not_disjoint_shares_a_key_and_its_query_admits_it() {
        for (case, a, b) in related_pairs() {
            assert_ne!(
                a.relate(&b, &Nowhere).relation,
                Relation::Disjoint,
                "{case}: the pair relates"
            );
            assert!(
                shares_a_key(&a, &b),
                "{case}: {} and {} share a key",
                a.to_text(),
                b.to_text()
            );
            assert!(
                a.query().admits(&b.keys()),
                "{case}: the query of {} admits {}",
                a.to_text(),
                b.to_text()
            );
            assert!(a.query().admits_name(&b), "{case}: admits_name agrees with admits");
        }
    }

    #[test]
    fn the_query_of_a_name_admits_the_name() {
        for (_, a, b) in related_pairs() {
            assert!(a.query().admits(&a.keys()), "{}", a.to_text());
            assert!(b.query().admits(&b.keys()), "{}", b.to_text());
        }
    }

    #[test]
    fn the_query_tells_apart_what_relate_finds_disjoint_in_the_usual_cases() {
        // Edges at one common face, sides of other lines, vertices with one face in common: an index offers none of
        // them for the first.
        let edge = Name::edge(vec![side(1), side(2)]);
        let other = Name::edge(vec![side(1), side(3)]);
        assert_eq!(edge.relate(&other, &Nowhere).relation, Relation::Disjoint);
        assert!(!edge.query().admits(&other.keys()));
        assert!(!side(1).query().admits(&side(2).keys()));
        let vertex = Name::vertex(vec![side(1), side(2), side(3)]);
        assert!(
            !vertex
                .query()
                .admits(&Name::vertex(vec![side(1), side(4), side(5)]).keys())
        );
        // An edge is no vertex of the same faces.
        assert!(!edge.query().admits(&Name::vertex(vec![side(1), side(2)]).keys()));
    }

    #[test]
    fn every_pair_of_a_pool_of_names_that_relate_relates_to_the_query() {
        // The special case against the general case: over every pair of a pool of names built by the constructors
        // from shared parts, relate not Disjoint implies that the query admits the keys.
        let mut pool: Vec<Name> = Vec::new();
        for (_, a, b) in related_pairs() {
            pool.push(a);
            pool.push(b);
        }
        let faces = [
            side(1),
            side(2),
            merged([1, 3]),
            piece(&side(2), 3, 1),
            piece(&merged([1, 3]), 3, 2),
        ];
        for f in &faces {
            for g in &faces {
                if f.root() != g.root() {
                    pool.push(Name::edge(vec![f.clone(), g.clone()]));
                    pool.push(Name::vertex(vec![f.clone(), g.clone(), side(7)]));
                    pool.push(Name::created(
                        feature(Token::Fillet, 1),
                        Token::Blend,
                        vec![f.clone(), g.clone()],
                    ));
                }
            }
            pool.push(Name::created(feature(Token::Mirror, 1), Token::Copy, vec![f.clone()]));
        }
        let mut related = 0;
        for a in &pool {
            for b in &pool {
                if a.relate(b, &Nowhere).relation != Relation::Disjoint {
                    related += 1;
                    assert!(
                        a.query().admits(&b.keys()),
                        "{} relates to {}",
                        a.to_text(),
                        b.to_text()
                    );
                }
            }
        }
        assert!(
            related > pool.len(),
            "the pool holds related pairs beyond those of a name with itself"
        );
    }

    #[test]
    fn the_keys_of_an_edge_between_merged_faces_are_a_sum_not_a_product() {
        let edge = Name::edge(vec![merged([1, 2, 3]), merged(10..17)]);
        assert_eq!(edge.keys().len(), 3 + 7);
        // A created name with a merged source has a key per part; one without a source a single one.
        let blend = Name::created(feature(Token::Chamfer, 1), Token::Blend, vec![edge]);
        assert_eq!(blend.keys().len(), 3 + 7);
        let end = Name::created(feature(Token::Extrude, 1), Token::End, vec![]);
        assert_eq!(end.keys().len(), 1);
        // Links do not count: a piece has the keys of its face.
        assert_eq!(piece(&side(1), 2, 1).keys(), side(1).keys());
    }

    #[test]
    fn an_answer_takes_one_list_as_it_is_and_unites_and_intersects_several() {
        let [a, b, c] = [1, 2, 3].map(|k| line(k).keys()[0]);
        let lists: Vec<(NameKey, Vec<u32>)> = vec![(a, vec![1, 2, 3, 5]), (b, vec![2, 5, 8]), (c, vec![5, 9])];
        let under = |k: NameKey| {
            lists
                .iter()
                .find(|(key, _)| *key == k)
                .map_or(&[][..], |(_, l)| l.as_slice())
        };
        let one = KeyQuery::Key(a);
        assert!(
            matches!(one.answer(&under), Cow::Borrowed(_)),
            "a single key is not copied"
        );
        let any = KeyQuery::Any(vec![KeyQuery::Key(b), KeyQuery::Key(c)]);
        assert_eq!(any.answer(&under).as_ref(), &[2, 5, 8, 9]);
        let all = KeyQuery::All(vec![one.clone(), any.clone()]);
        assert_eq!(all.answer(&under).as_ref(), &[2, 5]);
        let none = KeyQuery::All(vec![one, KeyQuery::Key(line(4).keys()[0])]);
        assert!(none.answer(&under).is_empty(), "a part without objects leaves none");
        // The answer agrees with admits over the objects by their keys.
        for object in [1, 2, 3, 5, 8, 9] {
            let mut keys: Vec<NameKey> = lists
                .iter()
                .filter(|(_, l)| l.contains(&object))
                .map(|(k, _)| *k)
                .collect();
            keys.sort();
            assert_eq!(
                all.admits(&keys),
                all.answer(&under).contains(&object),
                "object {object}"
            );
            assert_eq!(
                any.admits(&keys),
                any.answer(&under).contains(&object),
                "object {object}"
            );
        }
    }

    #[test]
    fn a_query_joins_parts_of_its_own_kind_and_keeps_equal_parts_once() {
        // The edge of a face with itself asks for it once; a merged part of a merged name is taken apart.
        let seam = Name::edge(vec![side(1), side(1)]);
        assert!(matches!(seam.query(), KeyQuery::Key(_)));
        let nested = Name::merged(vec![merged([1, 2]), side(3)]);
        let KeyQuery::Any(parts) = nested.query() else {
            panic!("a merged name asks for any of its parts");
        };
        assert_eq!(parts.len(), 3);
    }
}
