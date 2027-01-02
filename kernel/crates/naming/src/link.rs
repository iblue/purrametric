//! Links: the part of a name that says which of several objects with the same stem an object is.

use std::sync::Arc;

use crate::group::SplitGroup;
use crate::name::Name;
use crate::{NAME_AROUND_LIMIT, NAME_MATCH_MARGIN_PARTS, NO_RANK};

/// A link of a name: in which feature a group of same-named objects arose, of which kind, and the key that tells this
/// member from the others.
///
/// Identity and order consist of kind, feature and key; the [`SplitGroup`] does not belong to the identity. It holds
/// boxes that change with every dimension; if it belonged to the identity, every dimension would rename every piece.
///
/// Invariant: if the link has a group, its key is the key of a member of that group, and the key is not
/// [`Evidence::Stored`] (stored numbers decide alone, without matching, so a link with them carries no group).
/// Established by [`Link::new`] and [`Link::try_new`]; the fields are private, so nothing else builds a link.
#[derive(Clone, Debug)]
pub struct Link {
    /// Piece of a former whole, or one of several twins.
    kind: LinkKind,
    /// The feature (or sketch) in which the group arose. Needed to pair links when one of two splits in successive
    /// features disappears later: links pair by feature, not by position in the name.
    feature: Name,
    /// What tells this member from the others of the group.
    key: Key,
    /// Evidence for matching. Not part of the identity. Empty for [`Evidence::Stored`].
    group: Option<Arc<SplitGroup>>,
}

impl Link {
    /// The link of the member with `key` of a group of same-named objects that arose in `feature`, with the
    /// evidence of the whole group for matching (`group`), or without it, e.g. for stored numbers or a link read back
    /// from its text.
    ///
    /// # Preconditions
    /// If `group` is given, `key` is the key of one of its members and not [`Evidence::Stored`].
    ///
    /// # Cost
    /// Without a group O(1); with one O(log members) comparisons of keys, after the index of the group is built on
    /// its first use (O(Σ |evidence| · log) once per group).
    pub fn new(kind: LinkKind, feature: Name, key: Key, group: Option<Arc<SplitGroup>>) -> Link {
        assert!(
            fits(&key, group.as_deref()),
            "the key {key:?} of a link with a group is a member of the group and not stored numbers"
        );
        Link {
            kind,
            feature,
            key,
            group,
        }
    }

    /// As [`Link::new`], for data that may violate its precondition, e.g. read from a file: empty if `group` is given
    /// and `key` is not the key of one of its members or is [`Evidence::Stored`].
    ///
    /// # Cost
    /// As [`Link::new`].
    pub fn try_new(kind: LinkKind, feature: Name, key: Key, group: Option<Arc<SplitGroup>>) -> Option<Link> {
        fits(&key, group.as_deref()).then(|| Link {
            kind,
            feature,
            key,
            group,
        })
    }

    /// Piece of a former whole, or one of several twins.
    pub fn kind(&self) -> LinkKind {
        self.kind
    }

    /// The feature (or sketch) in which the group arose.
    pub fn feature(&self) -> &Name {
        &self.feature
    }

    /// What tells this member from the others of the group.
    pub fn key(&self) -> &Key {
        &self.key
    }

    /// The evidence of the whole group for matching; empty for stored numbers and for links without it.
    pub fn group(&self) -> Option<&Arc<SplitGroup>> {
        self.group.as_ref()
    }

    /// The group of the link with the index of its member in it; empty without a group.
    ///
    /// # Cost
    /// O(log members) comparisons of keys once the index of the group is built.
    pub fn member(&self) -> Option<(&SplitGroup, u32)> {
        let group = self.group.as_deref()?;
        Some((group, group.member(&self.key)))
    }

    /// The link with `from` named `to` in its feature and in the names of its key ([`Name::renamed`]); none if neither
    /// mentions `from`. A link whose key changes loses its group, which holds the keys of the members as they were
    /// named; one whose key stays keeps it.
    ///
    /// # Cost
    /// O(nodes of the feature and of the names of the key) comparisons with `from`.
    pub(crate) fn renamed(&self, from: &Name, to: &Name) -> Option<Link> {
        let feature = self.feature.renamed(from, to);
        let evidence = self.key.evidence.renamed(from, to);
        if feature.same_node(&self.feature) && evidence.is_none() {
            return None;
        }
        Some(match evidence {
            None => Link {
                feature,
                ..self.clone()
            },
            Some(evidence) => Link {
                kind: self.kind,
                feature,
                key: Key {
                    evidence,
                    ..self.key.clone()
                },
                group: None,
            },
        })
    }
}

/// True if a link may carry `key` with `group`: without a group any key; with one only the key of one of its members,
/// and never stored numbers.
fn fits(key: &Key, group: Option<&SplitGroup>) -> bool {
    match group {
        None => true,
        Some(group) => !matches!(key.evidence, Evidence::Stored(_)) && group.find(key).is_some(),
    }
}

impl PartialEq for Link {
    /// Kind, feature and key; the group does not count.
    fn eq(&self, other: &Link) -> bool {
        self.kind == other.kind && self.feature == other.feature && self.key == other.key
    }
}

impl Eq for Link {}

/// The kind of a link. What a missing link means differs: without a `Piece` link a name is the undivided whole, which
/// contains every piece; for `Twin` there never was a whole, and a single survivor may be any of the former twins, or all
/// of them in one where they were joined.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
#[repr(u8)]
pub enum LinkKind {
    /// A piece of an object that had the name of the stem before the feature.
    Piece = 1,
    /// One of several objects that arose in the feature with the name of the stem.
    Twin = 2,
}

impl LinkKind {
    /// Every kind, in declaration order.
    pub const ALL: [LinkKind; 2] = [LinkKind::Piece, LinkKind::Twin];

    /// The identifier of the kind, as in the source, e.g. `"Piece"`: for developers and as the code the UI translates.
    ///
    /// # Cost
    /// O(1), no allocation.
    pub fn name(self) -> &'static str {
        match self {
            LinkKind::Piece => "Piece",
            LinkKind::Twin => "Twin",
        }
    }

    /// The kind with this identifier (see [`LinkKind::name`]); empty for any other text.
    ///
    /// # Cost
    /// O(kinds), comparing their identifiers.
    pub fn named(name: &str) -> Option<LinkKind> {
        LinkKind::ALL.into_iter().find(|k| k.name() == name)
    }
}

/// What tells a member of a group from the others. Ordered by evidence, rank and ambiguity, for finding the members
/// of equal evidence; hashed for the index of a group.
#[derive(Clone, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct Key {
    /// The evidence: neighbourhood, bounds or stored numbers.
    pub evidence: Evidence,
    /// [`NO_RANK`] if the evidence distinguishes the group; otherwise the rank by location, from
    /// [`crate::FIRST_NUMBER`].
    pub rank: u32,
    /// Not even the location distinguishes this member. References to it are not allowed.
    pub ambiguous: bool,
}

impl Key {
    /// True if the rank is [`NO_RANK`]: equal keys then mean the same piece, without matching.
    pub fn is_trusted(&self) -> bool {
        self.rank == NO_RANK
    }

    /// The Jaccard similarity |A ∩ B| / |A ∪ B| of the elements of the evidence. Two elements are equal if their roots
    /// are equal (`Around`: the names; `Bounded`: entity and side; `Stored`: the numbers as a whole). 0 if both are
    /// empty or the kinds of evidence differ.
    ///
    /// # Cost
    /// O((|A| + |B|) · log) comparisons of roots, sorted once per side ([`Key::elements`]): a region with thousands of
    /// holes has as many bounds, and comparing every pair would take seconds. One list per side.
    pub fn similarity(&self, other: &Key) -> f64 {
        match (&self.evidence, &other.evidence) {
            (Evidence::Stored(a), Evidence::Stored(b)) => {
                if a == b {
                    1.0
                } else {
                    0.0
                }
            }
            (a, b) if std::mem::discriminant(a) != std::mem::discriminant(b) => 0.0,
            _ => jaccard(&self.elements(), &other.elements()),
        }
    }

    /// The elements of the evidence as [`Key::similarity`] compares them, sorted and without duplicates: the roots of
    /// the names of `Around`, the roots of the entities with their sides of `Bounded`; none for `Stored`, which
    /// compares as a whole.
    ///
    /// # Cost
    /// O(|evidence| · log) comparisons, almost all of hashes; one list.
    pub(crate) fn elements(&self) -> Vec<Element> {
        let mut out: Vec<Element> = match &self.evidence {
            Evidence::Stored(_) => Vec::new(),
            Evidence::Around(names) => names.iter().map(|n| element(n.root(), None)).collect(),
            Evidence::Bounded(bounds) => bounds.iter().map(|b| element(b.entity.root(), Some(b.side))).collect(),
        };
        out.sort();
        out.dedup();
        out
    }
}

/// An element of the evidence of a key as similarity compares it: the root of a name, with the side for a bound; first
/// a hash of both, by which lists of elements are sorted (on equal hashes by the structural order of the names), so
/// that sorting and merging them compares numbers almost always. The order of the elements decides nothing: only
/// which are common.
pub(crate) type Element = (u64, Name, Option<RegionSide>);

/// The element of a root and a side.
fn element(root: Name, side: Option<RegionSide>) -> Element {
    (root.hash() ^ side.map_or(0, |s| s as u64), root, side)
}

/// |A ∩ B| / |A ∪ B| of two lists of elements, each sorted and without duplicates; 0 if both are empty.
///
/// # Preconditions
/// Both lists are sorted and free of duplicates ([`Key::elements`]).
///
/// # Cost
/// O(|A| + |B|) comparisons, no allocation.
pub(crate) fn jaccard(a: &[Element], b: &[Element]) -> f64 {
    jaccard_counts(a, b).value()
}

/// The Jaccard similarity as the fraction of counts it is, [`jaccard`] without its rounding.
///
/// # Cost
/// O(|A| + |B|) comparisons, no allocation.
pub(crate) fn jaccard_counts(a: &[Element], b: &[Element]) -> Similarity {
    let (mut i, mut j, mut common) = (0, 0, 0);
    while i < a.len() && j < b.len() {
        match a[i].cmp(&b[j]) {
            std::cmp::Ordering::Less => i += 1,
            std::cmp::Ordering::Greater => j += 1,
            std::cmp::Ordering::Equal => {
                common += 1;
                i += 1;
                j += 1;
            }
        }
    }
    Similarity {
        common,
        union: a.len() + b.len() - common,
    }
}

/// A Jaccard similarity: the elements two sets share over the elements of both. Compared by cross multiplication, so
/// that a tie is a tie and a similarity at a margin below another one is at it, whatever the rounding of the ratios.
///
/// Invariant: `common` ≤ `union`; 0 of 0 is the similarity of two empty sets, 0. Established by [`jaccard_counts`] and
/// [`Similarity::NONE`].
///
/// # Cost
/// Two `usize`, `Copy`.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Similarity {
    common: usize,
    union: usize,
}

impl Similarity {
    /// Nothing shared.
    pub(crate) const NONE: Similarity = Similarity { common: 0, union: 1 };

    /// The similarity as a number.
    pub(crate) fn value(self) -> f64 {
        if self.union == 0 {
            0.0
        } else {
            self.common as f64 / self.union as f64
        }
    }

    /// The numerator and denominator of the fraction, 0 of 1 for two empty sets.
    fn fraction(self) -> (u128, u128) {
        (self.common as u128, self.union.max(1) as u128)
    }

    /// The larger of two similarities; a tie changes nothing.
    pub(crate) fn larger(self, other: Similarity) -> Similarity {
        let ((a, b), (c, d)) = (self.fraction(), other.fraction());
        if c * b > a * d { other } else { self }
    }

    /// True if something is shared.
    pub(crate) fn is_positive(self) -> bool {
        self.common > 0
    }

    /// True if the similarity lies above the margin 1/[`NAME_MATCH_MARGIN_PARTS`].
    pub(crate) fn above_margin(self) -> bool {
        let (a, b) = self.fraction();
        a * NAME_MATCH_MARGIN_PARTS as u128 > b
    }

    /// True if the similarity is at most the margin 1/[`NAME_MATCH_MARGIN_PARTS`] below `best`: a/b ≥ c/d − 1/m as
    /// m·a·d + b·d ≥ m·c·b, in integers.
    pub(crate) fn ties(self, best: Similarity) -> bool {
        let ((a, b), (c, d)) = (self.fraction(), best.fraction());
        let m = NAME_MATCH_MARGIN_PARTS as u128;
        m * a * d + b * d >= m * c * b
    }
}

/// The evidence of a key. Ordered by variant, then contents, for the index of a group.
///
/// Invariant: `Bounded` is sorted by entity (name order) then side, without duplicates; `Around` is sorted by name
/// order, without duplicates, at most [`NAME_AROUND_LIMIT`] names. Established by [`Evidence::bounded`] and
/// [`Evidence::around`]; whoever builds a variant directly keeps it.
#[derive(Clone, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum Evidence {
    /// Stored numbers: a piece in a sketch, an instance of a pattern, an index in a file.
    Stored(Vec<u32>),
    /// A region: the bounding entities with the side the region lies on; a piece of a sheet that others cut: the faces
    /// that cut it, with the side of them it lies on.
    Bounded(Vec<Bound>),
    /// The neighbourhood without what the group has in common, the smallest names.
    Around(Vec<Name>),
}

impl Evidence {
    /// Bounds of a region, sorted by entity then side, duplicates removed.
    pub fn bounded(mut bounds: Vec<Bound>) -> Evidence {
        bounds.sort_by(|a, b| a.entity.cmp(&b.entity).then(a.side.cmp(&b.side)));
        bounds.dedup();
        Evidence::Bounded(bounds)
    }

    /// A neighbourhood: sorted by name order, duplicates removed, the [`NAME_AROUND_LIMIT`] smallest kept. Names that
    /// are in both of two neighbourhoods and among the smallest of both are in both keys, so old and new keys stay
    /// comparable.
    pub fn around(mut names: Vec<Name>) -> Evidence {
        names.sort();
        names.dedup();
        names.truncate(NAME_AROUND_LIMIT);
        Evidence::Around(names)
    }

    /// The evidence with `from` named `to` in each of its names ([`Name::renamed`]), sorted again as its constructor
    /// sorts it; none if no name of it mentions `from`. Stored numbers have no names.
    ///
    /// # Cost
    /// O(nodes of its names) comparisons with `from`; sorting where something changed.
    pub(crate) fn renamed(&self, from: &Name, to: &Name) -> Option<Evidence> {
        match self {
            Evidence::Stored(_) => None,
            Evidence::Bounded(bounds) => {
                let renamed: Vec<Bound> = bounds
                    .iter()
                    .map(|b| Bound {
                        entity: b.entity.renamed(from, to),
                        side: b.side,
                    })
                    .collect();
                let same = renamed.iter().zip(bounds).all(|(a, b)| a.entity.same_node(&b.entity));
                (!same).then(|| Evidence::bounded(renamed))
            }
            Evidence::Around(names) => {
                let renamed: Vec<Name> = names.iter().map(|n| n.renamed(from, to)).collect();
                let same = renamed.iter().zip(names).all(|(a, b)| a.same_node(b));
                (!same).then(|| Evidence::around(renamed))
            }
        }
    }

    /// The variant, with its fixed value.
    pub(crate) fn kind(&self) -> EvidenceKind {
        match self {
            Evidence::Stored(_) => EvidenceKind::Stored,
            Evidence::Bounded(_) => EvidenceKind::Bounded,
            Evidence::Around(_) => EvidenceKind::Around,
        }
    }
}

/// The variant of an [`Evidence`] without its data, with its fixed value.
///
/// The value orders keys of different evidence, and with them names, and enters the hash of a node. Every stored set of
/// names is sorted by that order, so a value is never changed and never reused; a new variant takes the next value.
/// A test checks the values.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub(crate) enum EvidenceKind {
    /// [`Evidence::Stored`].
    Stored = 1,
    /// [`Evidence::Bounded`].
    Bounded = 2,
    /// [`Evidence::Around`].
    Around = 3,
}

impl EvidenceKind {
    /// The fixed value.
    pub(crate) fn value(self) -> u8 {
        self as u8
    }
}

/// A bounding entity of a region, or a face that bounds a piece of a sheet, with the side the region or the piece lies
/// on. Ordered by entity, then side.
#[derive(Clone, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct Bound {
    /// The entity of the sketch, or the face.
    pub entity: Name,
    /// The side of it the region or the piece lies on.
    pub side: RegionSide,
}

/// The side of an entity, seen in its direction; for circles counterclockwise, so the inside lies to the left. Of a
/// face, left is in front of it, where its normal points, and right behind it.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
#[repr(u8)]
pub enum RegionSide {
    /// To the left of the entity; in front of the face.
    Left = 1,
    /// To the right of the entity; behind the face.
    Right = 2,
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::token::Token;

    fn n(k: u32) -> Name {
        Name::numbered(None, Token::Extrude, k)
    }

    #[test]
    fn a_kind_of_link_is_found_by_its_name_which_is_its_identifier() {
        for kind in LinkKind::ALL {
            assert_eq!(kind.name(), format!("{kind:?}"));
            assert_eq!(LinkKind::named(kind.name()), Some(kind));
        }
        assert_eq!(LinkKind::named("piece"), None);
        assert_eq!(LinkKind::named(""), None);
    }

    fn around(names: Vec<Name>, rank: u32) -> Key {
        Key {
            evidence: Evidence::Around(names),
            rank,
            ambiguous: false,
        }
    }

    #[test]
    fn a_similarity_at_the_margin_below_the_best_ties_whatever_rounding_says() {
        let of = |common, union| Similarity { common, union };
        // 7/10 − 1/4 = 9/20: exactly at the margin, where 0.7 − 0.25 rounds to just above 0.45.
        assert!(of(9, 20).ties(of(7, 10)));
        assert!(!of(8, 20).ties(of(7, 10)));
        assert!(of(1, 2).larger(of(2, 4)).is_positive());
        assert_eq!(of(1, 3).larger(of(2, 3)).value(), of(2, 3).value());
        assert!(of(1, 3).above_margin());
        assert!(!of(1, 4).above_margin());
        assert!(!of(0, 0).is_positive());
        assert_eq!(of(0, 0).value(), 0.0);
    }

    #[test]
    fn similarity_is_jaccard() {
        let a = around(vec![n(1), n(2), n(3)], NO_RANK);
        let b = around(vec![n(2), n(3), n(4)], NO_RANK);
        assert_eq!(a.similarity(&b), 0.5);
        assert_eq!(a.similarity(&a), 1.0);
        assert_eq!(around(vec![], NO_RANK).similarity(&around(vec![], NO_RANK)), 0.0);
    }

    #[test]
    fn similarity_of_different_kinds_is_zero() {
        let a = around(vec![n(1)], NO_RANK);
        let b = Key {
            evidence: Evidence::Stored(vec![1]),
            rank: NO_RANK,
            ambiguous: false,
        };
        assert_eq!(a.similarity(&b), 0.0);
        assert_eq!(b.similarity(&b), 1.0);
    }

    #[test]
    fn similarity_compares_roots() {
        let piece = Name::linked(n(1), Link::new(LinkKind::Piece, n(9), around(vec![], 1), None));
        assert_eq!(
            around(vec![piece], NO_RANK).similarity(&around(vec![n(1)], NO_RANK)),
            1.0
        );
    }

    #[test]
    fn similarity_of_bounds_needs_the_same_side() {
        let left = Evidence::bounded(vec![Bound {
            entity: n(1),
            side: RegionSide::Left,
        }]);
        let right = Evidence::bounded(vec![Bound {
            entity: n(1),
            side: RegionSide::Right,
        }]);
        let key = |e: Evidence| Key {
            evidence: e,
            rank: NO_RANK,
            ambiguous: false,
        };
        assert_eq!(key(left.clone()).similarity(&key(left.clone())), 1.0);
        assert_eq!(key(left).similarity(&key(right)), 0.0);
    }

    #[test]
    fn around_sorts_dedups_and_limits() {
        let names: Vec<Name> = (1..=12).rev().chain([3, 3]).map(n).collect();
        let Evidence::Around(kept) = Evidence::around(names) else {
            panic!("around")
        };
        assert_eq!(kept, (1..=NAME_AROUND_LIMIT as u32).map(n).collect::<Vec<_>>());
    }

    #[test]
    fn bounded_sorts_by_entity_then_side() {
        let e = Evidence::bounded(vec![
            Bound {
                entity: n(2),
                side: RegionSide::Left,
            },
            Bound {
                entity: n(1),
                side: RegionSide::Right,
            },
            Bound {
                entity: n(1),
                side: RegionSide::Left,
            },
        ]);
        let Evidence::Bounded(b) = e else { panic!("bounded") };
        assert_eq!(
            (b[0].side, b[1].side, b[2].entity.clone()),
            (RegionSide::Left, RegionSide::Right, n(2))
        );
    }

    fn group_of(keys: Vec<Key>) -> Arc<SplitGroup> {
        let boxes = vec![pm_numerics::Box3::empty(); keys.len()];
        Arc::new(SplitGroup::new(keys, boxes))
    }

    #[test]
    fn the_values_of_the_evidence_are_never_changed() {
        let stored = [
            (Evidence::Stored(vec![1]), 1),
            (Evidence::Bounded(Vec::new()), 2),
            (Evidence::Around(Vec::new()), 3),
        ];
        for (evidence, value) in stored {
            assert_eq!(evidence.kind().value(), value, "{evidence:?}");
        }
    }

    #[test]
    fn link_identity_ignores_the_group() {
        let key = around(vec![], 1);
        let group = group_of(vec![key.clone()]);
        let a = Link::new(LinkKind::Twin, n(1), key.clone(), Some(group));
        let b = Link::new(LinkKind::Twin, n(1), key, None);
        assert_eq!(a, b);
        assert!(a.group().is_some() && b.group().is_none());
        assert_eq!((a.kind(), a.feature(), a.key()), (b.kind(), b.feature(), b.key()));
    }

    #[test]
    fn a_link_finds_its_member_in_its_group() {
        let keys = vec![around(vec![n(1)], NO_RANK), around(vec![n(2)], NO_RANK)];
        let group = group_of(keys.clone());
        let link = Link::new(LinkKind::Piece, n(9), keys[1].clone(), Some(group.clone()));
        let (found, member) = link.member().expect("a group");
        assert!(std::ptr::eq(found, &*group));
        assert_eq!(member, 1);
        assert!(
            Link::new(LinkKind::Piece, n(9), keys[1].clone(), None)
                .member()
                .is_none()
        );
    }

    #[test]
    fn try_new_refuses_a_key_outside_the_group_and_stored_numbers_with_a_group() {
        let member = around(vec![n(1)], NO_RANK);
        let group = group_of(vec![member.clone()]);
        let stranger = around(vec![n(2)], NO_RANK);
        let stored = Key {
            evidence: Evidence::Stored(vec![1]),
            rank: NO_RANK,
            ambiguous: false,
        };
        let numbers = group_of(vec![stored.clone()]);
        assert!(Link::try_new(LinkKind::Piece, n(9), member.clone(), Some(group.clone())).is_some());
        assert!(Link::try_new(LinkKind::Piece, n(9), stranger.clone(), Some(group)).is_none());
        assert!(Link::try_new(LinkKind::Twin, n(9), stored.clone(), Some(numbers)).is_none());
        // Without a group every key fits, as for Link::new.
        assert_eq!(
            Link::try_new(LinkKind::Twin, n(9), stored.clone(), None),
            Some(Link::new(LinkKind::Twin, n(9), stored, None))
        );
        assert!(Link::try_new(LinkKind::Piece, n(9), stranger, None).is_some());
    }

    #[test]
    #[should_panic(expected = "member of the group")]
    fn a_link_with_a_key_outside_its_group_is_a_bug() {
        let group = group_of(vec![around(vec![n(1)], NO_RANK)]);
        let _ = Link::new(LinkKind::Piece, n(9), around(vec![n(2)], NO_RANK), Some(group));
    }
}
