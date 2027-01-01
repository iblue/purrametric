//! Names: the identity of an object, derived from its creation.
//!
//! A name is a pointer to an immutable node. Nodes refer to other names and form a directed acyclic graph: a name
//! occurs in many others (a side face in every edge at it) and is still stored once. As a stream of bytes a name would
//! grow by the whole length of its embedded names with every stage of the history; as a graph every stage costs one
//! node.

use std::cmp::Ordering;
use std::collections::BTreeSet;
use std::fmt;
use std::hash::{Hash, Hasher};
use std::sync::Arc;

use pm_cache::Cache;
use pm_numerics::StableHasher;

use crate::NO_RANK;
use crate::keys::{self, NameKey};
use crate::link::{Evidence, Link};
use crate::order;
use crate::token::Token;

/// The identity of an object, a pointer to an immutable [`NameNode`].
///
/// Names never depend on dimensions, IDs or the order of an algorithm, and within a state they are unique. Equality
/// is structural ([`Name::cmp`] is `Equal`); the same node is equal at once and different hashes are unequal at once.
///
/// # Cost
/// 8 bytes, also as `Option<Name>`. A node costs its body plus a hash, two caches and the counters of the `Arc`.
#[derive(Clone)]
pub struct Name(Arc<NameNode>);

/// A node of a name.
///
/// Invariant: `hash` is the hash of `body` (over the variant, its numbers and tokens and the hashes of the embedded
/// names, in declaration order, without split groups), and every set in `body` is normalized as its constructor
/// states. Established by the constructors of [`Name`]; nodes are immutable.
pub struct NameNode {
    /// The hash of the node. 64 bits ([`StableHasher`]): among 10⁶ roots in an index, an expected 3·10⁻⁸ pairs share
    /// a hash, so that practically no comparison of structures is needless; more bits would cost memory in every node
    /// and bring nothing.
    hash: u64,
    /// The root if it is another node; empty if the name is its own root (storing itself would be a cycle).
    root: Cache<Option<Name>>,
    /// The keys of the name if it is its own root ([`Name::keys`]), sorted; empty until first asked.
    keys: Cache<Vec<NameKey>>,
    body: NameBody,
}

/// What a name consists of.
#[derive(Clone, Debug)]
pub enum NameBody {
    /// A feature (`owner` empty), e.g. Extrude 3, or an object of a sketch (`owner`: the sketch), e.g. Sketch 1 /
    /// Line 3.
    Numbered {
        /// The sketch for objects of a sketch; empty for a feature.
        owner: Option<Name>,
        /// The kind of feature or object.
        kind: Token,
        /// The number within the kind, from [`crate::FIRST_NUMBER`].
        number: u32,
    },
    /// An object `creator` created in the role `role` from `sources`, e.g. Extrude 1 · Side(Sketch 1 / Line 1).
    Created {
        /// The feature that created the object.
        creator: Name,
        /// The role of the object.
        role: Token,
        /// The sources, a set sorted by name order.
        sources: Vec<Name>,
    },
    /// An edge between faces: one face at the boundary of a sheet, otherwise two, the same twice if both lanes lie in
    /// the same face. Sorted.
    Edge {
        /// The faces, sorted.
        faces: Vec<Name>,
    },
    /// A vertex: the faces around it and, at the boundary of a sheet, the boundary edges. A set, sorted. Separate from
    /// `Edge`, so that a vertex at which only two faces meet is not named like the edge between them.
    Vertex {
        /// The faces and boundary edges around the vertex, a set.
        around: Vec<Name>,
    },
    /// A merged object: the parts, a set of at least two, none of them itself `Merged`.
    Merged {
        /// The parts.
        parts: Vec<Name>,
    },
    /// `base` with one more link.
    Linked {
        /// The name without this link.
        base: Name,
        /// The link.
        link: Link,
    },
}

/// The variant of a [`NameBody`] without its data, with its fixed value.
///
/// The value orders names of different variants ([`Name::cmp`]) and enters the hash of a node. Every stored set of
/// names is sorted by that order, so a value is never changed and never reused; a new variant takes the next value.
/// A test checks the values.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub(crate) enum NameKind {
    /// [`NameBody::Numbered`].
    Numbered = 1,
    /// [`NameBody::Created`].
    Created = 2,
    /// [`NameBody::Edge`].
    Edge = 3,
    /// [`NameBody::Vertex`].
    Vertex = 4,
    /// [`NameBody::Merged`].
    Merged = 5,
    /// [`NameBody::Linked`].
    Linked = 6,
}

impl NameKind {
    /// The fixed value.
    pub(crate) fn value(self) -> u8 {
        self as u8
    }
}

impl NameBody {
    /// The variant, with its fixed value.
    pub(crate) fn kind(&self) -> NameKind {
        match self {
            NameBody::Numbered { .. } => NameKind::Numbered,
            NameBody::Created { .. } => NameKind::Created,
            NameBody::Edge { .. } => NameKind::Edge,
            NameBody::Vertex { .. } => NameKind::Vertex,
            NameBody::Merged { .. } => NameKind::Merged,
            NameBody::Linked { .. } => NameKind::Linked,
        }
    }
}

/// Why names from outside (a file, a message) do not form a name of the kind asked for: the preconditions of the
/// asserting constructors of [`Name`], as values.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum NameError {
    /// An edge lies between one or two faces; this many were given.
    EdgeFaces(usize),
    /// A vertex has at least one object around it; none was given.
    EmptyVertex,
    /// A merged object has at least two distinct parts after flattening; this many remained.
    MergedParts(usize),
}

impl fmt::Display for NameError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            NameError::EdgeFaces(n) => write!(f, "an edge lies between one or two faces, got {n}"),
            NameError::EmptyVertex => write!(f, "a vertex has at least one object around it"),
            NameError::MergedParts(n) => write!(f, "a merged object has at least two distinct parts, got {n}"),
        }
    }
}

impl Name {
    fn from_body(body: NameBody) -> Name {
        let hash = hash_body(&body);
        Name(Arc::new(NameNode {
            hash,
            root: Cache::new(),
            keys: Cache::new(),
            body,
        }))
    }

    /// A feature (`owner` empty), e.g. Extrude 3, or an object of a sketch (`owner`: the sketch), e.g. Sketch 1 /
    /// Line 3.
    ///
    /// # Cost
    /// One node.
    pub fn numbered(owner: Option<Name>, kind: Token, number: u32) -> Name {
        Name::from_body(NameBody::Numbered { owner, kind, number })
    }

    /// The object `creator` creates in the role `role` from `sources`, e.g. Extrude 1 · Side(Sketch 1 / Line 1).
    /// `sources` is a set: sorted by name order, duplicates removed.
    ///
    /// # Cost
    /// One node; sorting O(s log s) comparisons.
    pub fn created(creator: Name, role: Token, mut sources: Vec<Name>) -> Name {
        sources.sort();
        sources.dedup();
        Name::from_body(NameBody::Created { creator, role, sources })
    }

    /// The chart naming a connected subdivision Face, or `None` for any other name.
    ///
    /// # Cost
    /// O(1), no allocation.
    pub fn subd_seed(&self) -> Option<&Name> {
        match self.body() {
            NameBody::Created {
                creator,
                role: Token::SubdFace,
                sources,
            } if sources.is_empty() => Some(creator),
            _ => None,
        }
    }

    /// The instance `index` of the pattern `pattern`, a feature or an object of a sketch: `<pattern> / Instance i /
    /// Instance j`, both counted from 1, the second 1 where there is one direction. What the pattern repeats there is
    /// named `Copy` of its original in this instance ([`Name::created`]).
    ///
    /// # Cost
    /// Two nodes.
    ///
    /// # Examples
    /// ```
    /// use pm_naming::{Name, Token};
    ///
    /// let pattern = Name::numbered(None, Token::CircularPattern, 1);
    /// let first = Name::numbered(Some(pattern.clone()), Token::Instance, 3);
    /// assert_eq!(Name::instance_of(&pattern, (3, 1)), Name::numbered(Some(first), Token::Instance, 1));
    /// ```
    pub fn instance_of(pattern: &Name, index: (u32, u32)) -> Name {
        let first = Name::numbered(Some(pattern.clone()), Token::Instance, index.0);
        Name::numbered(Some(first), Token::Instance, index.1)
    }

    /// The edge between `faces`: one face at the boundary of a sheet, otherwise two, the same twice if both lanes lie
    /// in the same face. Sorted by name order.
    ///
    /// # Preconditions
    /// One or two faces. A caller that cannot guarantee this (a reader of names from outside) uses
    /// [`Name::try_edge`].
    pub fn edge(faces: Vec<Name>) -> Name {
        Name::try_edge(faces).unwrap_or_else(|error| panic!("a precondition of Name::edge is violated: {error}"))
    }

    /// The edge between `faces` as [`Name::edge`], for faces from outside that may not form one.
    ///
    /// # Errors
    /// [`NameError::EdgeFaces`] unless there are one or two faces.
    ///
    /// # Cost
    /// One node.
    pub fn try_edge(mut faces: Vec<Name>) -> Result<Name, NameError> {
        if !(1..=2).contains(&faces.len()) {
            return Err(NameError::EdgeFaces(faces.len()));
        }
        faces.sort();
        Ok(Name::from_body(NameBody::Edge { faces }))
    }

    /// The vertex with these faces and, at the boundary of a sheet, boundary edges around it. A set: sorted by name
    /// order, duplicates removed.
    ///
    /// # Preconditions
    /// `around` is not empty. A caller that cannot guarantee this uses [`Name::try_vertex`].
    pub fn vertex(around: Vec<Name>) -> Name {
        Name::try_vertex(around).unwrap_or_else(|error| panic!("a precondition of Name::vertex is violated: {error}"))
    }

    /// The vertex as [`Name::vertex`], for names from outside that may not form one.
    ///
    /// # Errors
    /// [`NameError::EmptyVertex`] if `around` is empty.
    ///
    /// # Cost
    /// One node; sorting O(a log a) comparisons.
    pub fn try_vertex(mut around: Vec<Name>) -> Result<Name, NameError> {
        if around.is_empty() {
            return Err(NameError::EmptyVertex);
        }
        around.sort();
        around.dedup();
        Ok(Name::from_body(NameBody::Vertex { around }))
    }

    /// The merged object of `parts`. A part that is itself merged contributes its parts. Sorted by name order,
    /// duplicates removed.
    ///
    /// # Preconditions
    /// At least two distinct parts after that. A caller that cannot guarantee this uses [`Name::try_merged`].
    pub fn merged(parts: Vec<Name>) -> Name {
        Name::try_merged(parts).unwrap_or_else(|error| panic!("a precondition of Name::merged is violated: {error}"))
    }

    /// The merged object as [`Name::merged`], for parts from outside that may not form one. Parts that are themselves
    /// merged are flattened here as well: establishing the normal form is the constructor's task, so a reader accepts
    /// them as it accepts unsorted sets.
    ///
    /// # Errors
    /// [`NameError::MergedParts`] if fewer than two distinct parts remain after flattening.
    ///
    /// # Cost
    /// One node; sorting O(p log p) comparisons of the flattened parts.
    pub fn try_merged(parts: Vec<Name>) -> Result<Name, NameError> {
        let flat = distinct_parts(&parts);
        if flat.len() < 2 {
            return Err(NameError::MergedParts(flat.len()));
        }
        Ok(Name::from_body(NameBody::Merged { parts: flat }))
    }

    /// The name of an object merged from objects named `parts`: [`Name::merged`] of the distinct parts, or the one
    /// part that is left, e.g. when pieces of one face that a feature split are merged back before they are told
    /// apart. The world merges whatever two faces or edges an operation asks for, and only some of those
    /// merges join different names.
    ///
    /// # Preconditions
    /// `parts` is not empty.
    ///
    /// # Cost
    /// One node, none for a single distinct part; sorting O(p log p) comparisons.
    pub fn merged_or_single(parts: Vec<Name>) -> Name {
        let mut flat = distinct_parts(&parts);
        assert!(!flat.is_empty(), "an object is merged from at least one part");
        if flat.len() == 1 {
            flat.remove(0)
        } else {
            Name::from_body(NameBody::Merged { parts: flat })
        }
    }

    /// The names of the objects this object was merged from, sorted, each once and none of them merged itself; the name
    /// itself if it is not merged. Whether a face is a piece of the face named N, or holds one, after faces side by
    /// side on one surface were merged ([`Name::merged_or_single`]): N is among its parts.
    ///
    /// # Examples
    /// ```
    /// use pm_naming::{Name, Token};
    ///
    /// let (a, b) = (Name::numbered(None, Token::Face, 1), Name::numbered(None, Token::Face, 2));
    /// assert_eq!(a.parts(), &[a.clone()][..]);
    /// assert_eq!(Name::merged(vec![b.clone(), a.clone()]).parts(), &[a, b][..]);
    /// ```
    ///
    /// # Cost
    /// O(1).
    pub fn parts(&self) -> &[Name] {
        match &self.0.body {
            NameBody::Merged { parts } => parts,
            _ => std::slice::from_ref(self),
        }
    }

    /// Whether this name holds `other`: every part of `other` ([`Name::parts`]) is a part of this name. A name holds
    /// itself, and the name of an object merged from objects holds the name of each of them and of every merge of
    /// some of them: a face merged with a face beside it is still found by the name it had.
    ///
    /// # Examples
    /// ```
    /// use pm_naming::{Name, Token};
    ///
    /// let [a, b, c] = [1, 2, 3].map(|k| Name::numbered(None, Token::Face, k));
    /// let merged = Name::merged(vec![a.clone(), b.clone()]);
    /// assert!(a.holds(&a) && merged.holds(&a) && merged.holds(&b) && merged.holds(&merged));
    /// assert!(!a.holds(&merged) && !merged.holds(&c) && !a.holds(&b));
    /// ```
    ///
    /// # Cost
    /// O(p log q) comparisons for the p parts of `other` and the q parts of this name, which are sorted.
    pub fn holds(&self, other: &Name) -> bool {
        let own = self.parts();
        other.parts().iter().all(|part| own.binary_search(part).is_ok())
    }

    /// Whether this names an edge of the face that a blend made from `edge`: one of its faces was created in the role
    /// [`Token::Blend`] with `edge` among its sources. The blend runs along `edge` as far as it reaches; where it
    /// takes `edge` whole, that edge no longer exists, and the edges of its face lie beside where it was.
    ///
    /// # Examples
    /// ```
    /// use pm_naming::{Name, Token};
    ///
    /// let [fillet, wall, floor, edge] = [1, 2, 3, 4].map(|k| Name::numbered(None, Token::Face, k));
    /// let round = Name::created(fillet, Token::Blend, vec![edge.clone()]);
    /// let contact = Name::edge(vec![round.clone(), wall.clone()]);
    /// assert!(contact.borders_blend_of(&edge));
    /// assert!(!contact.borders_blend_of(&wall));
    /// assert!(!Name::edge(vec![wall, floor]).borders_blend_of(&edge));
    /// assert!(!round.borders_blend_of(&edge), "a face is no edge");
    /// ```
    ///
    /// # Cost
    /// Two faces per part of the name, and a comparison per source of theirs.
    pub fn borders_blend_of(&self, edge: &Name) -> bool {
        let is_its_blend = |face: &Name| match face.stem().body() {
            NameBody::Created { role, sources, .. } => *role == Token::Blend && sources.contains(edge),
            _ => false,
        };
        self.parts().iter().any(|part| match part.stem().body() {
            NameBody::Edge { faces } => faces.iter().any(is_its_blend),
            _ => false,
        })
    }

    /// Every choice of one name from each of `places`, the names of a choice in the order of the places, the choices in
    /// the order of the names of the places with the last place varying fastest. Where a place lies on several
    /// objects at once (a stretch several entities share is a piece of each), whatever is named after one name per
    /// place is named after each choice, e.g. the side face of a piece on the entities a and b swept along a segment q
    /// after (a, q) and (b, q).
    ///
    /// # Examples
    /// ```
    /// use pm_naming::{Name, Token};
    ///
    /// let [a, b, q] = [1, 2, 3].map(|k| Name::numbered(None, Token::Line, k));
    /// let choices = Name::one_of_each(&[&[a.clone(), b.clone()], &[q.clone()]]);
    /// assert_eq!(choices, vec![vec![a, q.clone()], vec![b, q]]);
    /// ```
    ///
    /// # Cost
    /// One list per choice: the product of the numbers of names of the places, one where every place has one name;
    /// none where a place has none, and one empty choice for no places.
    pub fn one_of_each(places: &[&[Name]]) -> Vec<Vec<Name>> {
        let mut all: Vec<Vec<Name>> = vec![Vec::with_capacity(places.len())];
        for place in places {
            all = all
                .iter()
                .flat_map(|sofar| {
                    place.iter().map(move |name| {
                        let mut next = sofar.clone();
                        next.push(name.clone());
                        next
                    })
                })
                .collect();
        }
        all
    }

    /// Every choice of one name from each of `places` as a set, where a name stands for the set it is one of (the
    /// sources of a face that is named after every curve of its contour): each choice sorted with each name once, and
    /// each set once, sorted. [`Name::one_of_each`] where the order and repetitions of a choice do not count.
    ///
    /// # Examples
    /// ```
    /// use pm_naming::{Name, Token};
    ///
    /// let [a, b, c] = [1, 2, 3].map(|k| Name::numbered(None, Token::Line, k));
    /// let choices = Name::one_of_each_as_sets(&[&[c.clone()], &[a.clone(), b.clone()], &[a.clone()]]);
    /// assert_eq!(choices, vec![vec![a.clone(), b, c.clone()], vec![a, c]]);
    /// ```
    ///
    /// # Cost
    /// As [`Name::one_of_each`], and a sort of each choice and of the choices.
    pub fn one_of_each_as_sets(places: &[&[Name]]) -> Vec<Vec<Name>> {
        let mut all: Vec<Vec<Name>> = Name::one_of_each(places)
            .into_iter()
            .map(|mut choice| {
                choice.sort();
                choice.dedup();
                choice
            })
            .collect();
        all.sort();
        all.dedup();
        all
    }

    /// `base` with one more link.
    pub fn linked(base: Name, link: Link) -> Name {
        Name::from_body(NameBody::Linked { base, link })
    }

    /// What the name consists of.
    pub fn body(&self) -> &NameBody {
        &self.0.body
    }

    /// The hash of the node. Only for equality and hashed containers; it decides no result.
    pub fn hash(&self) -> u64 {
        self.0.hash
    }

    /// True if both are the same node, which implies equality.
    pub fn same_node(&self, other: &Name) -> bool {
        Arc::ptr_eq(&self.0, &other.0)
    }

    /// The address of the node, to remember visited nodes during one traversal. Never used for order.
    ///
    /// # Returns
    /// A number no other node has as long as this name or a clone of it lives.
    ///
    /// # Examples
    /// ```
    /// use pm_naming::{Name, Token};
    ///
    /// let sketch = Name::numbered(None, Token::Sketch, 1);
    /// assert_eq!(sketch.address(), sketch.clone().address());
    /// // An equal name made anew is another node.
    /// assert_ne!(sketch.address(), Name::numbered(None, Token::Sketch, 1).address());
    /// ```
    pub fn address(&self) -> usize {
        Arc::as_ptr(&self.0) as usize
    }

    /// The name without its outer links.
    pub fn stem(&self) -> Name {
        let mut name = self;
        while let NameBody::Linked { base, .. } = &name.0.body {
            name = base;
        }
        name.clone()
    }

    /// The outer links, the oldest first.
    pub fn links(&self) -> Vec<&Link> {
        let mut links = Vec::new();
        let mut name = self;
        while let NameBody::Linked { base, link } = &name.0.body {
            links.push(link);
            name = base;
        }
        links.reverse();
        links
    }

    /// The name without any link, also without the links of embedded names. All pieces of a face have the root of
    /// the face, all edges between pieces of A and pieces of B the root of Edge(A, B). Cached in the node.
    ///
    /// # Cost
    /// O(1) when cached; the first call builds a node per embedded name that carries links.
    pub fn root(&self) -> Name {
        match self.0.root.get_or_build(|| compute_root(self)) {
            Some(root) => root.clone(),
            None => self.clone(),
        }
    }

    /// The keys of a name that is its own root, cached in its node.
    ///
    /// # Preconditions
    /// The name is its own root ([`Name::root`]).
    pub(crate) fn own_keys(&self) -> &[NameKey] {
        self.0.keys.get_or_build(|| keys::compute(self))
    }

    /// The name with sub-names replaced: from the outside in, every sub-name for which `replace` gives a name is replaced
    /// by it (and not looked into further), every other node is rebuilt from its replaced parts. Nodes in which nothing
    /// is replaced are shared, not rebuilt. A sub-name that occurs several times is replaced at every occurrence.
    ///
    /// The structure stays: an edge stays the edge between the replaced faces, a link stays on its replaced base, so
    /// that, e.g., the edge between two faces of a feature is mapped by mapping the faces. The name of an object of
    /// another component ([`Name::of_component`]) is replaced as a whole or stays: what it is made of are names of
    /// another part.
    ///
    /// # Preconditions
    /// A replacement of a face, edge or vertex name is again such a name, and replacing keeps the faces of an edge (or
    /// the parts of a merge) distinct, as the constructors of [`Name::edge`] and [`Name::merged_or_single`] require.
    ///
    /// # Cost
    /// O(nodes of the name) calls of `replace`, one node per rebuilt node.
    ///
    /// # Examples
    /// ```
    /// use pm_naming::{Name, Token};
    ///
    /// let extrude = Name::numbered(None, Token::Extrude, 1);
    /// let side = Name::created(extrude.clone(), Token::Side, vec![]);
    /// let cap = Name::created(extrude.clone(), Token::End, vec![]);
    /// let other = Name::created(Name::numbered(None, Token::Extrude, 2), Token::End, vec![]);
    /// // Every object of Extrude 1 is wrapped; the edge between them follows.
    /// let wrapped = |n: &Name| {
    ///     (n.owning_feature().as_ref() == Some(&extrude)).then(|| Name::created(n.clone(), Token::Copy, vec![]))
    /// };
    /// let edge = Name::edge(vec![side.clone(), cap.clone()]);
    /// let copied = edge.substituted(&mut |n| wrapped(n));
    /// assert_eq!(copied, Name::edge(vec![wrapped(&side).unwrap(), wrapped(&cap).unwrap()]));
    /// // Without a replacement the name stays itself.
    /// assert!(other.substituted(&mut |n| wrapped(n)).same_node(&other));
    /// ```
    pub fn substituted(&self, replace: &mut impl FnMut(&Name) -> Option<Name>) -> Name {
        if let Some(replaced) = replace(self) {
            return replaced;
        }
        if self.is_component_object() {
            return self.clone();
        }
        let rebuilt = match &self.0.body {
            NameBody::Numbered { owner: None, .. } => None,
            NameBody::Numbered {
                owner: Some(owner),
                kind,
                number,
            } => {
                let new = owner.substituted(replace);
                (!new.same_node(owner)).then(|| Name::numbered(Some(new), *kind, *number))
            }
            NameBody::Created { creator, role, sources } => {
                let new_creator = creator.substituted(replace);
                let new_sources = substituted_all(sources, replace);
                (new_sources.is_some() || !new_creator.same_node(creator))
                    .then(|| Name::created(new_creator, *role, new_sources.unwrap_or_else(|| sources.clone())))
            }
            NameBody::Edge { faces } => substituted_all(faces, replace).map(Name::edge),
            NameBody::Vertex { around } => substituted_all(around, replace).map(Name::vertex),
            NameBody::Merged { parts } => substituted_all(parts, replace).map(Name::merged_or_single),
            NameBody::Linked { base, link } => {
                let new = base.substituted(replace);
                (!new.same_node(base)).then(|| Name::linked(new, link.clone()))
            }
        };
        rebuilt.unwrap_or_else(|| self.clone())
    }

    /// The name with the feature or sketch `from` named `to` wherever it occurs: as the name itself, as an owner, a
    /// creator, a source or a part, and in a link as its feature and among the names of its key. A copy of a sketch
    /// names its objects so: as the source names them, under its own name. Unlike [`Name::substituted`], which replaces
    /// objects and leaves the links as they are, the links are renamed too: a piece of a split or a ranked object of a
    /// derivation is linked to the sketch it arose in.
    ///
    /// A link whose key changes loses its group, which holds the keys of the members as they were named; a link whose
    /// key stays keeps it.
    ///
    /// # Parameters
    /// - `from`: the name to replace, e.g. Sketch 1.
    /// - `to`: the name it becomes, e.g. Sketch 7.
    ///
    /// # Returns
    /// The renamed name; the same node where `from` occurs nowhere in it.
    ///
    /// # Cost
    /// O(nodes of the name, links included) comparisons with `from`, one node per rebuilt node.
    ///
    /// # Examples
    /// ```
    /// use pm_naming::{Evidence, Key, Link, LinkKind, Name, NO_RANK, Token};
    ///
    /// let sketch = Name::numbered(None, Token::Sketch, 1);
    /// let copy = Name::numbered(None, Token::Sketch, 7);
    /// let line = Name::numbered(Some(sketch.clone()), Token::Line, 4);
    /// // A piece of the line after a split, linked to the sketch it was split in.
    /// let key = Key { evidence: Evidence::Stored(vec![2]), rank: NO_RANK, ambiguous: false };
    /// let piece = Name::linked(line.clone(), Link::new(LinkKind::Piece, sketch.clone(), key.clone(), None));
    ///
    /// let renamed = piece.renamed(&sketch, &copy);
    /// let copied_line = Name::numbered(Some(copy.clone()), Token::Line, 4);
    /// assert_eq!(renamed, Name::linked(copied_line, Link::new(LinkKind::Piece, copy, key, None)));
    /// // A name without the sketch stays the same node.
    /// let other = Name::numbered(None, Token::Extrude, 1);
    /// assert!(other.renamed(&sketch, &Name::numbered(None, Token::Sketch, 8)).same_node(&other));
    /// ```
    pub fn renamed(&self, from: &Name, to: &Name) -> Name {
        self.substituted(&mut |name| {
            if name == from {
                return Some(to.clone());
            }
            // A link is taken here, base and link together; every other node is rebuilt by the traversal.
            let NameBody::Linked { base, link } = name.body() else {
                return None;
            };
            let new_base = base.renamed(from, to);
            let new_link = link.renamed(from, to);
            Some(match (new_base.same_node(base), new_link) {
                (true, None) => name.clone(),
                (_, new_link) => Name::linked(new_base, new_link.unwrap_or_else(|| link.clone())),
            })
        })
    }

    /// True if a key somewhere in the name, also in embedded names, is ambiguous; one in the name of an object of
    /// another component ([`Name::of_component`]) does not count.
    ///
    /// # Cost
    /// O(nodes of the name).
    pub fn is_ambiguous(&self) -> bool {
        let mut ambiguous = false;
        self.walk(|n| {
            if let NameBody::Linked { link, .. } = &n.0.body {
                ambiguous |= link.key().ambiguous;
            }
        });
        ambiguous
    }

    /// Whether this name and `other`, two names of one object at different times, carry the same links: the same
    /// features split or doubled the object and the objects it is named after, whatever the keys of the links say. Then
    /// `other` knows as much as this name and may take its place where the object is referred to. A name with a link
    /// may also be found as an object without one, a piece as the whole after the split went, one of several twins as
    /// the only one left; the name without the link could not tell it from the others when they come back.
    ///
    /// # Parameters
    /// - `other`: the name the object has at another time.
    ///
    /// # Returns
    /// True if both names hold links of the same kinds from the same features equally often, outside and in the names
    /// they are made of. The names a key compares its member by do not count.
    ///
    /// # Cost
    /// O(nodes of both names), two short sorted lists.
    ///
    /// # Examples
    /// ```
    /// use pm_naming::{Evidence, Key, Link, LinkKind, NO_RANK, Name, Token};
    ///
    /// let extrude = Name::numbered(None, Token::Extrude, 1);
    /// let (side, cap) = (
    ///     Name::created(extrude.clone(), Token::Side, vec![]),
    ///     Name::created(extrude, Token::End, vec![]),
    /// );
    /// // One of two pieces Extrude 2 cut the side face into, told apart by a number.
    /// let piece = |number: u32| {
    ///     let key = Key { evidence: Evidence::Stored(vec![number]), rank: NO_RANK, ambiguous: false };
    ///     let cut = Name::numbered(None, Token::Extrude, 2);
    ///     Name::linked(side.clone(), Link::new(LinkKind::Piece, cut, key, None))
    /// };
    /// let edge = |face: Name| Name::edge(vec![face, cap.clone()]);
    /// assert!(edge(piece(1)).has_links_of(&edge(piece(2))));
    /// assert!(!edge(piece(1)).has_links_of(&edge(side.clone())));
    /// ```
    pub fn has_links_of(&self, other: &Name) -> bool {
        let told = |name: &Name| {
            let mut links: Vec<_> = name
                .links_within()
                .into_iter()
                .map(|link| (link.kind(), link.feature().clone()))
                .collect();
            links.sort();
            links
        };
        self.same_node(other) || told(self) == told(other)
    }

    /// Whether the name tells the same as `other`: it is equal to it, and its links, with those of the names it is made
    /// of, hold the same evidence of their groups ([`Link::group`]), which `==` leaves out. An equal name that does not
    /// was made in another state of the model, where the members of the groups lay elsewhere, and may be related to a
    /// third name otherwise ([`Name::relate`]).
    ///
    /// # Parameters
    /// - `other`: the name compared.
    ///
    /// # Returns
    /// True if either may take the place of the other in every use.
    ///
    /// # Cost
    /// O(nodes of both names + members of the groups) comparisons; at once for the same node.
    ///
    /// # Examples
    /// ```
    /// use std::sync::Arc;
    ///
    /// use pm_naming::{Evidence, Link, LinkKind, Name, SplitGroup, Token};
    /// use pm_numerics::{Box3, Vec3};
    ///
    /// let extrude = Name::numbered(None, Token::Extrude, 1);
    /// let end = Name::created(extrude.clone(), Token::End, vec![]);
    /// // The first of two alike, which lie `from` along x.
    /// let first = |from: f64| {
    ///     let at = |x: f64| Box3::new(Vec3::new(from + x, 0.0, 0.0), Vec3::new(from + x + 1.0, 1.0, 1.0));
    ///     let group = SplitGroup::ranked(vec![Evidence::Around(vec![]); 2], vec![at(0.0), at(5.0)]);
    ///     let key = group.keys()[0].clone();
    ///     Name::linked(end.clone(), Link::new(LinkKind::Twin, extrude.clone(), key, Some(Arc::new(group))))
    /// };
    /// assert!(first(0.0).tells_the_same_as(&first(0.0)));
    /// // Equal, but made where both lay elsewhere.
    /// assert_eq!(first(0.0), first(20.0));
    /// assert!(!first(0.0).tells_the_same_as(&first(20.0)));
    /// ```
    pub fn tells_the_same_as(&self, other: &Name) -> bool {
        self.same_node(other) || (self.hash() == other.hash() && order::tell_the_same(self, other))
    }

    /// Every link of the name and of the names it is made of, at any depth, in the order of a walk from the outside in;
    /// [`Name::links`] gives only the outer ones.
    ///
    /// # Returns
    /// The links; one that occurs several times in the name occurs as often here.
    ///
    /// # Cost
    /// O(nodes of the name).
    ///
    /// # Examples
    /// ```
    /// use pm_naming::{Evidence, Key, Link, LinkKind, NO_RANK, Name, Token};
    ///
    /// let side = Name::created(Name::numbered(None, Token::Extrude, 1), Token::Side, vec![]);
    /// let key = Key { evidence: Evidence::Stored(vec![1]), rank: NO_RANK, ambiguous: false };
    /// let link = Link::new(LinkKind::Piece, Name::numbered(None, Token::SplitLine, 1), key, None);
    /// let piece = Name::linked(side, link.clone());
    /// // The image of the piece is made of it: the link lies within, not outside.
    /// let image = Name::created(Name::numbered(None, Token::Thicken, 1), Token::Back, vec![piece]);
    /// assert!(image.links().is_empty());
    /// assert_eq!(image.links_within(), [&link]);
    /// ```
    pub fn links_within(&self) -> Vec<&Link> {
        let mut links = Vec::new();
        let mut stack = vec![self];
        while let Some(name) = stack.pop() {
            match name.body() {
                NameBody::Numbered { .. } => {}
                NameBody::Created { creator, sources, .. } => {
                    stack.push(creator);
                    stack.extend(sources);
                }
                NameBody::Edge { faces: names }
                | NameBody::Vertex { around: names }
                | NameBody::Merged { parts: names } => stack.extend(names),
                NameBody::Linked { base, link } => {
                    links.push(link);
                    stack.push(base);
                }
            }
        }
        links
    }

    /// Every name of a feature (numbered without owner) that occurs in the name, sorted by name order, e.g. to check a
    /// reordering of features. The features in the name of an object of another component ([`Name::of_component`]) are
    /// those of another part and do not count.
    ///
    /// # Cost
    /// O(nodes of the name), one allocation per traversal.
    pub fn features(&self) -> Vec<Name> {
        let mut features = Vec::new();
        self.walk(|n| {
            if let NameBody::Numbered { owner: None, .. } = &n.0.body {
                features.push(n.clone());
            }
        });
        features.sort();
        features.dedup();
        features
    }

    /// The feature the object of this name belongs to: the feature at the end of the chain of the owners of numbered
    /// names, the creators of created names and the bases of linked names. For a region, an entity or a point of a
    /// sketch that is the sketch, also for the pieces of a trimmed entity and the entities of a derivation; for the
    /// side face of an extrusion the extrusion; for the name of a feature the feature itself. The sources of a created
    /// name do not count: they say what the object was made from, not whom it belongs to.
    ///
    /// # Returns
    /// The name of the feature; none for an edge, a vertex or a merge, whose object lies between the objects of
    /// several features, and for a name in whose chain such a name occurs.
    ///
    /// # Cost
    /// O(length of the chain), no allocation.
    ///
    /// # Examples
    /// ```
    /// use pm_naming::{Name, Token};
    ///
    /// let sketch = Name::numbered(None, Token::Sketch, 1);
    /// let line = Name::numbered(Some(sketch.clone()), Token::Line, 4);
    /// let region = Name::created(sketch.clone(), Token::Region, vec![]);
    /// // Line 4 and the region are objects of Sketch 1, a feature belongs to itself.
    /// assert_eq!(line.owning_feature(), Some(sketch.clone()));
    /// assert_eq!(region.owning_feature(), Some(sketch.clone()));
    /// assert_eq!(sketch.owning_feature(), Some(sketch.clone()));
    /// // An edge lies between faces, which can belong to different features.
    /// let extrude = Name::numbered(None, Token::Extrude, 1);
    /// let side = Name::created(extrude.clone(), Token::Side, vec![line]);
    /// let cap = Name::created(extrude, Token::End, vec![]);
    /// assert_eq!(Name::edge(vec![side, cap]).owning_feature(), None);
    /// ```
    pub fn owning_feature(&self) -> Option<Name> {
        let mut name = self;
        loop {
            name = match &name.0.body {
                NameBody::Numbered { owner: None, .. } => return Some(name.clone()),
                NameBody::Numbered { owner: Some(owner), .. } => owner,
                NameBody::Created { creator, .. } => creator,
                NameBody::Linked { base, .. } => base,
                NameBody::Edge { .. } | NameBody::Vertex { .. } | NameBody::Merged { .. } => return None,
            };
        }
    }

    /// Among all sketches that occur in the name, the smallest by name order, i.e. the lowest number. Its frame is the
    /// coordinate system in which same-named objects are ordered by location: which sketches occur in a name does not
    /// change when pieces get new links.
    pub fn smallest_sketch(&self) -> Option<Name> {
        self.features().into_iter().find(|f| {
            matches!(
                f.0.body,
                NameBody::Numbered {
                    kind: Token::Sketch,
                    ..
                }
            )
        })
    }

    /// True if the name follows from the names around its object and from nothing else: the name of an edge from its
    /// faces ([`Name::edge`]), the name of a vertex from the faces and boundary edges around it ([`Name::vertex`]), or
    /// a merge of such names; with any links. False for a name a feature prescribes, e.g. that of a face, of the
    /// boundary edge of a sheet or of an imported edge.
    ///
    /// Whoever gives the surroundings of an object new names (a copy whose faces are named after their originals)
    /// leaves an implicit name to be formed again from them, and carries a prescribed one over himself.
    ///
    /// # Returns
    /// Whether the feature layer forms this name from the names around the object.
    ///
    /// # Cost
    /// O(links) down to the stem, plus O(parts) for a merged name.
    ///
    /// # Examples
    /// ```
    /// use pm_naming::{Name, Token};
    ///
    /// let extrude = Name::numbered(None, Token::Extrude, 1);
    /// let side = Name::created(extrude.clone(), Token::Side, vec![]);
    /// let cap = Name::created(extrude.clone(), Token::End, vec![]);
    /// // The edge between two faces is named after them; a boundary edge of a sheet by its feature.
    /// assert!(Name::edge(vec![side.clone(), cap.clone()]).is_implicit());
    /// assert!(Name::vertex(vec![side.clone(), cap]).is_implicit());
    /// assert!(!side.is_implicit());
    /// assert!(!Name::created(extrude, Token::StartEdge, vec![]).is_implicit());
    /// ```
    pub fn is_implicit(&self) -> bool {
        match self.body() {
            NameBody::Edge { .. } | NameBody::Vertex { .. } => true,
            NameBody::Merged { parts } => parts.iter().all(Name::is_implicit),
            NameBody::Linked { base, .. } => base.is_implicit(),
            NameBody::Numbered { .. } | NameBody::Created { .. } => false,
        }
    }

    /// Visits every name in this name once, this one included, through bodies, links and evidence (not split groups);
    /// an object of another component is not looked into and not visited.
    fn walk(&self, mut visit: impl FnMut(&Name)) {
        self.walk_objects(|name| {
            if !name.is_component_object() {
                visit(name);
            }
        });
    }

    /// Visits every name in this name once, as [`Name::walk`], and the objects of other components as well, which are
    /// not looked into.
    pub(crate) fn walk_objects(&self, mut visit: impl FnMut(&Name)) {
        let mut seen = BTreeSet::new();
        let mut stack = vec![self.clone()];
        while let Some(name) = stack.pop() {
            if !seen.insert(name.address()) {
                continue;
            }
            visit(&name);
            if name.is_component_object() {
                continue;
            }
            match &name.0.body {
                NameBody::Numbered { owner, .. } => stack.extend(owner.iter().cloned()),
                NameBody::Created { creator, sources, .. } => {
                    stack.push(creator.clone());
                    stack.extend(sources.iter().cloned());
                }
                NameBody::Edge { faces: names }
                | NameBody::Vertex { around: names }
                | NameBody::Merged { parts: names } => stack.extend(names.iter().cloned()),
                NameBody::Linked { base, link } => {
                    stack.push(base.clone());
                    stack.push(link.feature().clone());
                    match &link.key().evidence {
                        Evidence::Stored(_) => {}
                        Evidence::Bounded(bounds) => stack.extend(bounds.iter().map(|b| b.entity.clone())),
                        Evidence::Around(names) => stack.extend(names.iter().cloned()),
                    }
                }
            }
        }
    }

    /// The readable form for developers (logs, traces), never for users, e.g. `"Edge(Extrude 1 · Side(Sketch 1 /
    /// Circle 1), Extrude 1 · End()) ‹Extrude 2: Piece, Rank 1›"`. Tokens appear as their identifiers. An empty
    /// `Around` and [`NO_RANK`] are left out, an ambiguous key ends with `Ambiguous`.
    ///
    /// # Cost
    /// Grows with the paths through the graph, not with its nodes; for developers only.
    pub fn to_text(&self) -> String {
        let list = |names: &[Name]| names.iter().map(Name::to_text).collect::<Vec<_>>().join(", ");
        match &self.0.body {
            NameBody::Numbered {
                owner: None,
                kind,
                number,
            } => format!("{} {number}", kind.name()),
            NameBody::Numbered {
                owner: Some(owner),
                kind,
                number,
            } => {
                format!("{} / {} {number}", owner.to_text(), kind.name())
            }
            NameBody::Created { creator, role, sources } => {
                format!("{} · {}({})", creator.to_text(), role.name(), list(sources))
            }
            NameBody::Edge { faces } => format!("Edge({})", list(faces)),
            NameBody::Vertex { around } => format!("Vertex({})", list(around)),
            NameBody::Merged { parts } => format!("Merged({})", list(parts)),
            NameBody::Linked { base, link } => {
                let mut parts = vec![format!("{:?}", link.kind())];
                match &link.key().evidence {
                    Evidence::Stored(numbers) => {
                        let numbers: Vec<String> = numbers.iter().map(u32::to_string).collect();
                        parts.push(format!("Stored {}", numbers.join(", ")));
                    }
                    Evidence::Bounded(bounds) => {
                        let bounds: Vec<String> = bounds
                            .iter()
                            .map(|b| format!("{} {:?}", b.entity.to_text(), b.side))
                            .collect();
                        parts.push(format!("Bounded({})", bounds.join(", ")));
                    }
                    Evidence::Around(names) if names.is_empty() => {}
                    Evidence::Around(names) => parts.push(format!("Around({})", list(names))),
                }
                if link.key().rank != NO_RANK {
                    parts.push(format!("Rank {}", link.key().rank));
                }
                if link.key().ambiguous {
                    parts.push("Ambiguous".to_string());
                }
                format!(
                    "{} ‹{}: {}›",
                    base.to_text(),
                    link.feature().to_text(),
                    parts.join(", ")
                )
            }
        }
    }
}

/// The root of `name`, empty if it is `name` itself.
/// `names` each substituted ([`Name::substituted`]); none if every one stays the same node.
fn substituted_all(names: &[Name], replace: &mut impl FnMut(&Name) -> Option<Name>) -> Option<Vec<Name>> {
    let new: Vec<Name> = names.iter().map(|n| n.substituted(replace)).collect();
    (!new.iter().zip(names).all(|(a, b)| a.same_node(b))).then_some(new)
}

fn compute_root(name: &Name) -> Option<Name> {
    let roots = |names: &[Name]| -> (Vec<Name>, bool) {
        let roots: Vec<Name> = names.iter().map(Name::root).collect();
        let same = roots.iter().zip(names).all(|(r, n)| r.same_node(n));
        (roots, same)
    };
    match &name.0.body {
        NameBody::Linked { base, .. } => Some(base.root()),
        NameBody::Numbered { owner: None, .. } => None,
        NameBody::Numbered {
            owner: Some(owner),
            kind,
            number,
        } => {
            let root = owner.root();
            (!root.same_node(owner)).then(|| Name::numbered(Some(root), *kind, *number))
        }
        NameBody::Created { creator, role, sources } => {
            let creator_root = creator.root();
            let (sources, same) = roots(sources);
            (!(same && creator_root.same_node(creator))).then(|| Name::created(creator_root, *role, sources))
        }
        NameBody::Edge { faces } => {
            let (faces, same) = roots(faces);
            (!same).then(|| Name::edge(faces))
        }
        NameBody::Vertex { around } => {
            let (around, same) = roots(around);
            (!same).then(|| Name::vertex(around))
        }
        NameBody::Merged { parts } => {
            let (parts, same) = roots(parts);
            (!same).then(|| Name::merged_or_single(parts))
        }
    }
}

/// The names with every `Merged` replaced by its parts, in their order: the objects a merged object consists of.
pub(crate) fn flatten_merged(names: &[Name]) -> Vec<Name> {
    let mut flat = Vec::with_capacity(names.len());
    for n in names {
        match &n.0.body {
            NameBody::Merged { parts } => flat.extend(parts.iter().cloned()),
            _ => flat.push(n.clone()),
        }
    }
    flat
}

/// The parts of a merged object from `parts`: every `Merged` replaced by its parts, sorted by name order, without
/// duplicates.
fn distinct_parts(parts: &[Name]) -> Vec<Name> {
    let mut flat = flatten_merged(parts);
    flat.sort();
    flat.dedup();
    flat
}

/// The hash of a node with this body ([`StableHasher`]): the variant, then the attributes in the order of their
/// declaration, embedded names by their hashes, sets by their length first; the split group of a link does not count.
///
/// # Cost
/// O(attributes), from the hashes of the embedded names already computed.
fn hash_body(body: &NameBody) -> u64 {
    let mut h = StableHasher::new();
    h.add(u64::from(body.kind().value()));
    let names = |h: &mut StableHasher, names: &[Name]| {
        h.add(names.len() as u64);
        for n in names {
            h.add(n.hash());
        }
    };
    match body {
        NameBody::Numbered { owner, kind, number } => {
            match owner {
                None => h.add(0),
                Some(owner) => {
                    h.add(1);
                    h.add(owner.hash());
                }
            }
            h.add(u64::from(kind.value()));
            h.add(u64::from(*number));
        }
        NameBody::Created { creator, role, sources } => {
            h.add(creator.hash());
            h.add(u64::from(role.value()));
            names(&mut h, sources);
        }
        NameBody::Edge { faces: list } | NameBody::Vertex { around: list } | NameBody::Merged { parts: list } => {
            names(&mut h, list)
        }
        NameBody::Linked { base, link } => {
            h.add(base.hash());
            h.add(link.kind() as u64);
            h.add(link.feature().hash());
            h.add(u64::from(link.key().evidence.kind().value()));
            match &link.key().evidence {
                Evidence::Stored(numbers) => {
                    h.add(numbers.len() as u64);
                    for &n in numbers {
                        h.add(u64::from(n));
                    }
                }
                Evidence::Bounded(bounds) => {
                    h.add(bounds.len() as u64);
                    for b in bounds {
                        h.add(b.entity.hash());
                        h.add(b.side as u64);
                    }
                }
                Evidence::Around(list) => names(&mut h, list),
            }
            h.add(u64::from(link.key().rank));
            h.add(u64::from(link.key().ambiguous));
        }
    }
    h.finish()
}

impl PartialEq for Name {
    /// The same identity: [`Name::cmp`] is `Equal`. The same node is equal at once, different hashes are unequal at
    /// once. Split groups do not belong to the identity.
    fn eq(&self, other: &Name) -> bool {
        self.same_node(other) || (self.hash() == other.hash() && order::compare(self, other) == Ordering::Equal)
    }
}

impl Eq for Name {}

impl Ord for Name {
    /// The structural order: lexicographic over the variant, then its attributes in declaration order (numbers and
    /// tokens by value, `false` before `true`, an empty `Name?` before a present one, embedded names recursively,
    /// arrays element by element with the shorter first on an equal start), links by kind, feature and key. Depends
    /// only on the structure, never on hashes, pointers or IDs.
    ///
    /// # Cost
    /// O(nodes of both names): pairs found equal are remembered, so every pair is compared at most once.
    fn cmp(&self, other: &Name) -> Ordering {
        order::compare(self, other)
    }
}

impl PartialOrd for Name {
    fn partial_cmp(&self, other: &Name) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

impl Hash for Name {
    /// Writes the hash of the node, consistent with `==`: equal names have equal hashes.
    fn hash<H: Hasher>(&self, state: &mut H) {
        state.write_u64(self.0.hash);
    }
}

impl fmt::Debug for Name {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(&self.to_text())
    }
}

#[cfg(test)]
mod tests {
    use std::sync::Arc;

    use pm_numerics::Box3;

    use super::*;
    use crate::FIRST_NUMBER;
    use crate::group::SplitGroup;
    use crate::link::{Bound, Key, LinkKind, RegionSide};

    fn feature(kind: Token, k: u32) -> Name {
        Name::numbered(None, kind, k)
    }

    fn entity(sketch: u32, kind: Token, k: u32) -> Name {
        Name::numbered(Some(feature(Token::Sketch, sketch)), kind, k)
    }

    fn side(entity: Name) -> Name {
        Name::created(feature(Token::Extrude, 1), Token::Side, vec![entity])
    }

    fn piece(base: &Name, by: Name, rank: u32, ambiguous: bool) -> Name {
        let key = Key {
            evidence: Evidence::Around(vec![]),
            rank,
            ambiguous,
        };
        let group = Arc::new(SplitGroup::new(vec![key.clone()], vec![Box3::empty()]));
        Name::linked(base.clone(), Link::new(LinkKind::Piece, by, key, Some(group)))
    }

    #[test]
    fn a_name_is_implicit_if_it_follows_from_the_names_around_its_object() {
        let (a, b) = (side(entity(1, Token::Line, 1)), side(entity(1, Token::Line, 2)));
        let rim = Name::created(
            feature(Token::Extrude, 1),
            Token::StartEdge,
            vec![entity(1, Token::Line, 1)],
        );
        let edge = Name::edge(vec![a.clone(), b.clone()]);
        let vertex = Name::vertex(vec![a.clone(), b.clone(), rim.clone()]);
        assert!(edge.is_implicit() && vertex.is_implicit());
        assert!(!a.is_implicit() && !rim.is_implicit() && !feature(Token::Extrude, 1).is_implicit());
        // Links do not change what the stem is.
        let split = feature(Token::Extrude, 2);
        assert!(piece(&edge, split.clone(), 1, false).is_implicit());
        assert!(!piece(&rim, split.clone(), 1, false).is_implicit());
        // A merge is implicit only if every part is.
        let other = Name::edge(vec![a.clone()]);
        assert!(Name::merged(vec![edge.clone(), piece(&other, split, 2, false)]).is_implicit());
        assert!(!Name::merged(vec![edge, rim]).is_implicit());
    }

    #[test]
    fn names_have_the_same_links_wherever_in_them_the_links_are() {
        let (a, b) = (side(entity(1, Token::Line, 1)), side(entity(1, Token::Line, 2)));
        let (first, second) = (feature(Token::Extrude, 2), feature(Token::Extrude, 3));
        let whole = Name::edge(vec![a.clone(), b.clone()]);
        // The keys do not count, nor on which of the faces the link is, only the features and the kinds.
        let of_a = |rank: u32| Name::edge(vec![piece(&a, first.clone(), rank, false), b.clone()]);
        let of_b = Name::edge(vec![a.clone(), piece(&b, first.clone(), 1, false)]);
        assert!(of_a(1).has_links_of(&of_a(2)) && of_a(1).has_links_of(&of_b));
        assert!(whole.has_links_of(&whole) && whole.has_links_of(&Name::edge(vec![b.clone(), a.clone()])));
        for other in [
            whole.clone(),
            Name::edge(vec![piece(&a, second.clone(), 1, false), b.clone()]),
            piece(&of_a(1), second, 1, false),
        ] {
            assert!(
                !of_a(1).has_links_of(&other) && !other.has_links_of(&of_a(1)),
                "{other:?}"
            );
        }
        // Around a vertex and in a merge as well.
        let vertex = |n: Name| Name::vertex(vec![n, b.clone()]);
        assert!(!vertex(a.clone()).has_links_of(&vertex(piece(&a, first.clone(), 1, false))));
        let merged = |n: Name| Name::merged(vec![n, b.clone()]);
        assert!(!merged(a.clone()).has_links_of(&merged(piece(&a, first, 1, false))));
    }

    #[test]
    fn the_values_of_the_variants_are_never_changed() {
        let sketch = feature(Token::Sketch, 1);
        let line = entity(1, Token::Line, 1);
        let stored = [
            (sketch.clone(), 1),
            (side(line.clone()), 2),
            (Name::edge(vec![side(line.clone())]), 3),
            (Name::vertex(vec![side(line.clone())]), 4),
            (Name::merged(vec![sketch.clone(), side(line.clone())]), 5),
            (piece(&side(line), sketch, NO_RANK, false), 6),
        ];
        for (name, value) in stored {
            assert_eq!(name.body().kind().value(), value, "{}", name.to_text());
        }
    }

    #[test]
    fn the_fallible_constructors_refuse_what_the_asserting_ones_assert_and_agree_with_them_otherwise() {
        let a = side(entity(1, Token::Line, 1));
        let b = side(entity(1, Token::Line, 2));
        let c = side(entity(1, Token::Arc, 3));
        assert_eq!(Name::try_edge(vec![]).err(), Some(NameError::EdgeFaces(0)));
        let three = vec![a.clone(), b.clone(), c.clone()];
        assert_eq!(Name::try_edge(three).err(), Some(NameError::EdgeFaces(3)));
        for faces in [vec![a.clone()], vec![b.clone(), a.clone()], vec![a.clone(), a.clone()]] {
            assert_eq!(Name::try_edge(faces.clone()), Ok(Name::edge(faces)));
        }
        assert_eq!(Name::try_vertex(vec![]).err(), Some(NameError::EmptyVertex));
        let around = vec![b.clone(), a.clone(), b.clone()];
        assert_eq!(Name::try_vertex(around), Ok(Name::vertex(vec![a.clone(), b.clone()])));
        assert_eq!(Name::try_merged(vec![]).err(), Some(NameError::MergedParts(0)));
        assert_eq!(
            Name::try_merged(vec![a.clone(), a.clone()]).err(),
            Some(NameError::MergedParts(1))
        );
        let ab = Name::merged(vec![b.clone(), a.clone()]);
        assert_eq!(Name::try_merged(vec![a.clone(), b.clone()]), Ok(ab.clone()));
        assert_eq!(Name::try_merged(vec![ab.clone(), a.clone()]), Ok(ab.clone()));
        assert_eq!(Name::try_merged(vec![ab, c.clone()]), Ok(Name::merged(vec![a, b, c])));
    }

    #[test]
    fn equal_structure_is_equal_with_equal_hash() {
        let a = side(entity(1, Token::Line, 1));
        let b = side(entity(1, Token::Line, 1));
        assert!(!a.same_node(&b));
        assert_eq!(a, b);
        assert_eq!(a.hash(), b.hash());
        assert_ne!(a, side(entity(1, Token::Line, 2)));
    }

    #[test]
    fn sets_are_sorted_and_deduplicated() {
        let (l1, l2) = (entity(1, Token::Line, 1), entity(1, Token::Line, 2));
        let a = Name::created(
            feature(Token::Extrude, 1),
            Token::Start,
            vec![l2.clone(), l1.clone(), l2.clone()],
        );
        let b = Name::created(feature(Token::Extrude, 1), Token::Start, vec![l1.clone(), l2.clone()]);
        assert_eq!(a, b);
        let edge = Name::edge(vec![l2.clone(), l2.clone()]);
        let NameBody::Edge { faces } = edge.body() else {
            panic!("edge")
        };
        assert_eq!(faces.len(), 2, "an edge keeps a face twice");
        assert_eq!(
            Name::vertex(vec![l2.clone(), l1.clone(), l1.clone()]),
            Name::vertex(vec![l1, l2])
        );
    }

    #[test]
    fn merged_flattens_its_parts() {
        let a = side(entity(1, Token::Line, 1));
        let b = side(entity(1, Token::Line, 2));
        let c = side(entity(1, Token::Arc, 1));
        let ab = Name::merged(vec![a.clone(), b.clone()]);
        assert_eq!(Name::merged(vec![ab, c.clone()]), Name::merged(vec![a, b, c]));
    }

    #[test]
    fn the_parts_of_a_merged_name_are_flat_and_a_name_not_merged_is_its_own_part() {
        let a = side(entity(1, Token::Line, 1));
        let b = side(entity(1, Token::Line, 2));
        let c = side(entity(1, Token::Arc, 1));
        let ab = Name::merged(vec![b.clone(), a.clone()]);
        assert_eq!(ab.parts(), &[a.clone(), b.clone()][..], "the general case");
        let nested = Name::merged(vec![ab, c.clone()]);
        let mut flat = [a.clone(), b, c];
        flat.sort();
        assert_eq!(nested.parts(), &flat[..], "merged twice");
        assert_eq!(a.parts(), &[a.clone()][..], "not merged");
    }

    #[test]
    fn one_of_each_takes_every_choice_in_the_order_of_the_places() {
        let [a, b, c, d] = [1, 2, 3, 4].map(|k| feature(Token::Extrude, k));
        // Two places of two names each: four choices, the last place varying fastest.
        assert_eq!(
            Name::one_of_each(&[&[a.clone(), b.clone()], &[c.clone(), d.clone()]]),
            vec![
                vec![a.clone(), c.clone()],
                vec![a.clone(), d.clone()],
                vec![b.clone(), c.clone()],
                vec![b.clone(), d.clone()]
            ]
        );
        // One name per place, the general case of a place on one object: the one choice in the order of the places.
        assert_eq!(
            Name::one_of_each(&[std::slice::from_ref(&d), std::slice::from_ref(&a)]),
            vec![vec![d.clone(), a.clone()]]
        );
        // The same name at two places is kept at both.
        assert_eq!(
            Name::one_of_each(&[std::slice::from_ref(&a), std::slice::from_ref(&a)]),
            vec![vec![a.clone(), a.clone()]]
        );
        // No places: one empty choice; a place without names: no choice.
        assert_eq!(Name::one_of_each(&[]), vec![Vec::<Name>::new()]);
        assert!(Name::one_of_each(&[&[a], &[]]).is_empty());
    }

    #[test]
    fn one_of_each_as_sets_counts_a_name_once_and_a_set_once() {
        let [a, b, c] = [1, 2, 3].map(|k| feature(Token::Extrude, k));
        // The general case: distinct names at places in sorted order are the choices of one_of_each.
        let places: [&[Name]; 2] = [&[a.clone(), b.clone()], std::slice::from_ref(&c)];
        assert_eq!(Name::one_of_each_as_sets(&places), Name::one_of_each(&places));
        // A choice is sorted, a name chosen twice counts once.
        assert_eq!(
            Name::one_of_each_as_sets(&[
                std::slice::from_ref(&c),
                std::slice::from_ref(&a),
                std::slice::from_ref(&a)
            ]),
            vec![vec![a.clone(), c]]
        );
        // Two choices that are the same set are one.
        assert_eq!(
            Name::one_of_each_as_sets(&[&[a.clone(), b.clone()], &[b.clone(), a.clone()]]).len(),
            3
        );
        assert_eq!(Name::one_of_each_as_sets(&[]), vec![Vec::<Name>::new()]);
        assert!(Name::one_of_each_as_sets(&[&[a], &[]]).is_empty());
    }

    #[test]
    fn a_merged_name_holds_its_parts_and_every_merge_of_some_of_them() {
        let [a, b, c, d] = [1, 2, 3, 4].map(|k| side(entity(1, Token::Line, k)));
        let abc = Name::merged(vec![c.clone(), a.clone(), b.clone()]);
        // The general case: a name of one part holds itself and no other.
        assert!(a.holds(&a) && !a.holds(&b));
        // A merge holds each part, every merge of some of them and itself, in any order of the parts given.
        for held in [&a, &b, &c] {
            assert!(abc.holds(held), "{held:?}");
        }
        assert!(abc.holds(&Name::merged(vec![b.clone(), a.clone()])));
        assert!(abc.holds(&Name::merged(vec![a.clone(), b.clone(), c.clone()])));
        // Not a name with a part it lacks, and a part does not hold the merge.
        assert!(!abc.holds(&d) && !abc.holds(&Name::merged(vec![a.clone(), d.clone()])));
        assert!(!a.holds(&abc));
        // A merge of merges holds what each of them holds.
        let abcd = Name::merged(vec![abc.clone(), d.clone()]);
        assert!(abcd.holds(&abc) && abcd.holds(&d) && abcd.holds(&b));
    }

    #[test]
    fn merged_or_single_is_merged_for_distinct_parts_and_the_part_for_one() {
        let a = side(entity(1, Token::Line, 1));
        let b = side(entity(1, Token::Line, 2));
        let c = side(entity(1, Token::Arc, 1));
        assert_eq!(
            Name::merged_or_single(vec![b.clone(), a.clone()]),
            Name::merged(vec![a.clone(), b.clone()]),
            "the general case"
        );
        assert_eq!(
            Name::merged_or_single(vec![a.clone(), a.clone()]),
            a,
            "pieces of one object"
        );
        assert_eq!(Name::merged_or_single(vec![a.clone()]), a);
        let ab = Name::merged(vec![a.clone(), b.clone()]);
        assert_eq!(
            Name::merged_or_single(vec![ab.clone(), a.clone()]),
            ab,
            "a part already merged in"
        );
        assert_eq!(
            Name::merged_or_single(vec![ab, c.clone()]),
            Name::merged(vec![a, b, c]),
            "a merged part contributes its parts"
        );
    }

    #[test]
    #[should_panic(expected = "at least one part")]
    fn merging_no_part_is_a_bug() {
        Name::merged_or_single(Vec::new());
    }

    #[test]
    #[should_panic(expected = "two distinct parts")]
    fn merging_one_part_is_a_bug() {
        let a = side(entity(1, Token::Line, 1));
        Name::merged(vec![a.clone(), a]);
    }

    #[test]
    #[should_panic(expected = "one or two faces")]
    fn an_edge_of_three_faces_is_a_bug() {
        let a = side(entity(1, Token::Line, 1));
        Name::edge(vec![a.clone(), a.clone(), a]);
    }

    #[test]
    fn edges_and_vertices_of_the_same_faces_differ() {
        let (a, b) = (side(entity(1, Token::Line, 1)), side(entity(1, Token::Line, 2)));
        assert_ne!(Name::edge(vec![a.clone(), b.clone()]), Name::vertex(vec![a, b]));
    }

    #[test]
    fn order_is_structural() {
        assert!(feature(Token::Extrude, 1) < feature(Token::Extrude, 2));
        assert!(
            feature(Token::Sketch, 9) < feature(Token::Extrude, 1),
            "by the value of the token first"
        );
        assert!(
            feature(Token::Sketch, 1) < entity(1, Token::Line, 1),
            "an empty owner first"
        );
        assert!(
            feature(Token::Sketch, 1) < side(entity(1, Token::Line, 1)),
            "by the variant first"
        );
        let (a, b) = (side(entity(1, Token::Line, 1)), side(entity(1, Token::Line, 2)));
        assert!(
            Name::edge(vec![a.clone()]) < Name::edge(vec![a.clone(), b.clone()]),
            "the shorter list first"
        );
        let by = feature(Token::Extrude, 2);
        assert!(piece(&a, by.clone(), 1, false) < piece(&a, by.clone(), 2, false));
        assert!(piece(&a, by.clone(), 1, false) < piece(&a, by, 1, true));
        assert_eq!(a.cmp(&a.clone()), Ordering::Equal);
    }

    #[test]
    fn order_of_a_deep_shared_history_is_fast() {
        // Every level uses the level below twice; without remembering equal pairs this would compare 2⁶⁰ paths.
        let build = || {
            let mut n = side(entity(1, Token::Line, 1));
            for _ in 0..60 {
                n = Name::edge(vec![n.clone(), n]);
            }
            n
        };
        assert_eq!(build(), build());
    }

    #[test]
    fn stem_and_links() {
        let base = side(entity(1, Token::Circle, 1));
        let once = piece(&base, feature(Token::Extrude, 2), 1, false);
        let twice = piece(&once, feature(Token::Extrude, 3), 2, false);
        assert!(twice.stem().same_node(&base));
        let features: Vec<Name> = twice.links().iter().map(|l| l.feature().clone()).collect();
        assert_eq!(features, vec![feature(Token::Extrude, 2), feature(Token::Extrude, 3)]);
        assert!(base.links().is_empty());
    }

    #[test]
    fn the_owning_feature_follows_owners_creators_and_bases() {
        let sketch = feature(Token::Sketch, 2);
        let line = entity(2, Token::Line, 3);
        // A piece of a trimmed line, linked by the sketch itself, and a piece split by a later feature.
        let trimmed = piece(&line, sketch.clone(), 1, false);
        let split = piece(&line, feature(Token::Extrude, 4), 2, false);
        assert_eq!(line.owning_feature(), Some(sketch.clone()));
        assert_eq!(trimmed.owning_feature(), Some(sketch.clone()));
        assert_eq!(
            split.owning_feature(),
            Some(sketch.clone()),
            "a link does not change the owner"
        );
        // An entity of a derivation of Sketch 2 that is the image of an entity of Sketch 1 belongs to Sketch 2.
        let derivation = Name::numbered(Some(sketch.clone()), Token::Convert, 1);
        let image = Name::created(derivation, Token::Side, vec![entity(1, Token::Line, 1)]);
        assert_eq!(image.owning_feature(), Some(sketch.clone()));
        let region = Name::created(sketch.clone(), Token::Region, vec![]);
        assert_eq!(
            piece(&region, feature(Token::Sketch, 2), 3, false).owning_feature(),
            Some(sketch)
        );
    }

    #[test]
    fn edges_vertices_and_merges_have_no_owning_feature() {
        let (a, b) = (side(entity(1, Token::Line, 1)), side(entity(1, Token::Line, 2)));
        assert_eq!(a.owning_feature(), Some(feature(Token::Extrude, 1)));
        assert_eq!(Name::edge(vec![a.clone(), b.clone()]).owning_feature(), None);
        assert_eq!(Name::vertex(vec![a.clone(), b.clone()]).owning_feature(), None);
        assert_eq!(Name::merged(vec![a, b]).owning_feature(), None);
    }

    #[test]
    fn root_removes_every_link_and_is_cached() {
        let (a, b) = (side(entity(1, Token::Line, 1)), side(entity(1, Token::Line, 2)));
        let edge = Name::edge(vec![piece(&a, feature(Token::Extrude, 2), 1, false), b.clone()]);
        assert_eq!(edge.root(), Name::edge(vec![a.clone(), b.clone()]));
        assert!(edge.root().same_node(&edge.root()));
        let plain = Name::edge(vec![a, b]);
        assert!(plain.root().same_node(&plain), "a name without links is its own root");
    }

    #[test]
    fn root_of_merged_pieces_of_one_face_is_the_face() {
        let a = side(entity(1, Token::Line, 1));
        let by = feature(Token::Extrude, 2);
        let merged = Name::merged(vec![piece(&a, by.clone(), 1, false), piece(&a, by, 2, false)]);
        assert_eq!(merged.root(), a);
    }

    #[test]
    fn features_and_the_smallest_sketch() {
        let line = entity(2, Token::Line, 1);
        let region = Name::created(feature(Token::Sketch, 5), Token::Region, vec![]);
        let side = Name::created(feature(Token::Extrude, 3), Token::Side, vec![line, region]);
        let name = piece(&side, feature(Token::Extrude, 4), 1, false);
        let expected = vec![
            feature(Token::Sketch, 2),
            feature(Token::Sketch, 5),
            feature(Token::Extrude, 3),
            feature(Token::Extrude, 4),
        ];
        assert_eq!(name.features(), expected);
        assert_eq!(name.smallest_sketch(), Some(feature(Token::Sketch, 2)));
        assert_eq!(feature(Token::Extrude, 1).smallest_sketch(), None);
    }

    #[test]
    fn ambiguity_is_found_anywhere() {
        let a = side(entity(1, Token::Line, 1));
        assert!(!a.is_ambiguous());
        let ambiguous = piece(&a, feature(Token::Extrude, 2), FIRST_NUMBER, true);
        assert!(ambiguous.is_ambiguous());
        assert!(Name::edge(vec![ambiguous, side(entity(1, Token::Line, 2))]).is_ambiguous());
    }

    #[test]
    fn text_for_developers() {
        let circle = entity(1, Token::Circle, 1);
        let m = side(circle.clone());
        assert_eq!(m.to_text(), "Extrude 1 · Side(Sketch 1 / Circle 1)");
        let piece = piece(&m, feature(Token::Extrude, 2), FIRST_NUMBER, false);
        assert_eq!(
            piece.to_text(),
            "Extrude 1 · Side(Sketch 1 / Circle 1) ‹Extrude 2: Piece, Rank 1›"
        );
        let key = Key {
            evidence: Evidence::bounded(vec![Bound {
                entity: circle,
                side: RegionSide::Left,
            }]),
            rank: NO_RANK,
            ambiguous: true,
        };
        let link = Link::new(LinkKind::Twin, feature(Token::Sketch, 1), key, None);
        let region = Name::linked(Name::created(feature(Token::Sketch, 1), Token::Region, vec![]), link);
        let text = "Sketch 1 · Region() ‹Sketch 1: Twin, Bounded(Sketch 1 / Circle 1 Left), Ambiguous›";
        assert_eq!(region.to_text(), text);
        assert_eq!(format!("{:?}", feature(Token::Fillet, 2)), "Fillet 2");
    }

    #[test]
    fn substituting_reaches_sources_owners_links_and_vertices_and_shares_what_stays() {
        let extrude = feature(Token::Extrude, 1);
        let copy = |n: &Name| Name::created(feature(Token::LinearPattern, 1), Token::Copy, vec![n.clone()]);
        let mut of_extrude = |n: &Name| (n.owning_feature().as_ref() == Some(&extrude)).then(|| copy(n));
        let (a, b) = (side(entity(1, Token::Line, 1)), side(entity(1, Token::Line, 2)));
        // A face made from a face of the extrusion: the source is replaced, the creator stays.
        let blend = Name::created(
            feature(Token::Fillet, 1),
            Token::Blend,
            vec![Name::edge(vec![a.clone(), b.clone()])],
        );
        assert_eq!(
            blend.substituted(&mut of_extrude),
            Name::created(
                feature(Token::Fillet, 1),
                Token::Blend,
                vec![Name::edge(vec![copy(&a), copy(&b)])]
            )
        );
        // A piece of a face of the extrusion is a name of the extrusion and replaced whole, links and all.
        let split = piece(&a, feature(Token::Fillet, 2), FIRST_NUMBER, false);
        assert_eq!(split.substituted(&mut of_extrude), copy(&split));
        // A piece of another feature's face keeps its link on the replaced base.
        let other = Name::edge(vec![
            a.clone(),
            Name::created(feature(Token::Extrude, 2), Token::End, vec![]),
        ]);
        let linked = piece(&other, feature(Token::Fillet, 2), FIRST_NUMBER, false);
        let NameBody::Linked { link, .. } = &linked.0.body else {
            panic!("a linked name")
        };
        let expected = Name::linked(
            Name::edge(vec![
                copy(&a),
                Name::created(feature(Token::Extrude, 2), Token::End, vec![]),
            ]),
            link.clone(),
        );
        assert_eq!(linked.substituted(&mut of_extrude), expected);
        let corner = Name::vertex(vec![a.clone(), b.clone()]);
        assert_eq!(
            corner.substituted(&mut of_extrude),
            Name::vertex(vec![copy(&a), copy(&b)])
        );
        // Nothing to replace: the very node comes back.
        let line = entity(1, Token::Line, 1);
        assert!(line.substituted(&mut of_extrude).same_node(&line));
    }

    #[test]
    fn renaming_a_sketch_reaches_owners_creators_sources_and_the_features_of_links() {
        let (one, seven) = (feature(Token::Sketch, 1), feature(Token::Sketch, 7));
        let line = entity(1, Token::Line, 4);
        let copied_line = entity(7, Token::Line, 4);
        // The name itself and an owner.
        assert_eq!(one.renamed(&one, &seven), seven);
        assert_eq!(line.renamed(&one, &seven), copied_line);
        // A creator and a source: what a derivation of the sketch yields from an object of another sketch.
        let convert = Name::numbered(Some(one.clone()), Token::Convert, 1);
        let source = entity(2, Token::Line, 1);
        let yielded = Name::created(convert, Token::Projected, vec![source.clone(), line.clone()]);
        let copied_convert = Name::numbered(Some(seven.clone()), Token::Convert, 1);
        assert_eq!(
            yielded.renamed(&one, &seven),
            Name::created(
                copied_convert,
                Token::Projected,
                vec![source.clone(), copied_line.clone()]
            )
        );
        // The parts of edges, vertices and merged objects.
        let edge = Name::edge(vec![side(line.clone()), side(source.clone())]);
        assert_eq!(
            edge.renamed(&one, &seven),
            Name::edge(vec![side(copied_line.clone()), side(source.clone())])
        );
        let merged = Name::merged(vec![line.clone(), source.clone()]);
        assert_eq!(
            merged.renamed(&one, &seven),
            Name::merged(vec![copied_line.clone(), source.clone()])
        );
        // A piece linked to the sketch it was split in: the feature of the link follows; its stored key stays.
        let stored = Key {
            evidence: Evidence::Stored(vec![3]),
            rank: NO_RANK,
            ambiguous: false,
        };
        let split = Name::linked(
            line.clone(),
            Link::new(LinkKind::Piece, one.clone(), stored.clone(), None),
        );
        let renamed = split.renamed(&one, &seven);
        assert_eq!(
            renamed,
            Name::linked(
                copied_line.clone(),
                Link::new(LinkKind::Piece, seven.clone(), stored, None)
            )
        );
        // A name without the sketch is the same node.
        assert!(source.renamed(&one, &seven).same_node(&source));
    }

    #[test]
    fn renaming_the_names_of_a_key_drops_the_group_and_renaming_only_the_feature_keeps_it() {
        let (one, seven) = (feature(Token::Sketch, 1), feature(Token::Sketch, 7));
        let line = entity(1, Token::Line, 4);
        // A region of the sketch: its key bounded by entities of the sketch, its link a twin in the sketch.
        let bounded = Key {
            evidence: Evidence::bounded(vec![Bound {
                entity: line.clone(),
                side: RegionSide::Left,
            }]),
            rank: NO_RANK,
            ambiguous: false,
        };
        let group = Arc::new(SplitGroup::new(vec![bounded.clone()], vec![Box3::empty()]));
        let region_stem = Name::created(one.clone(), Token::Region, vec![]);
        let region = Name::linked(
            region_stem.clone(),
            Link::new(LinkKind::Twin, one.clone(), bounded, Some(group)),
        );
        let renamed = region.renamed(&one, &seven);
        let NameBody::Linked { base, link } = renamed.body() else {
            panic!("a renamed region keeps its link");
        };
        assert_eq!(*base, Name::created(seven.clone(), Token::Region, vec![]));
        assert_eq!(*link.feature(), seven);
        let Evidence::Bounded(bounds) = &link.key().evidence else {
            panic!("the key keeps its kind of evidence");
        };
        assert_eq!(bounds[0].entity, entity(7, Token::Line, 4));
        assert!(link.group().is_none(), "the group holds the keys as they were named");
        // A piece split by another feature whose neighbourhood names none of the sketch keeps its group.
        let kept = piece(&line, one.clone(), FIRST_NUMBER, false);
        let renamed = kept.renamed(&one, &seven);
        let NameBody::Linked { link, .. } = renamed.body() else {
            panic!("a renamed piece keeps its link");
        };
        assert_eq!(*link.feature(), seven);
        assert!(link.group().is_some(), "a key that stays keeps its group");
        // Renaming in a neighbourhood sorts it again.
        let around = Evidence::around(vec![entity(1, Token::Line, 1), entity(5, Token::Line, 1)]);
        let Some(Evidence::Around(names)) = around.renamed(&one, &feature(Token::Sketch, 9)) else {
            panic!("a neighbourhood that names the sketch is renamed");
        };
        assert_eq!(names, vec![entity(5, Token::Line, 1), entity(9, Token::Line, 1)]);
        assert!(around.renamed(&feature(Token::Sketch, 3), &seven).is_none());
    }
}
