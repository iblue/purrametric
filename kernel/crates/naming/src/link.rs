//! Links: the part of a name that says which of several objects with the same stem an object is.

use std::sync::Arc;

use crate::group::SplitGroup;
use crate::name::Name;
use crate::{NAME_AROUND_LIMIT, NO_RANK};

/// A link of a name: in which feature a group of same-named objects arose, of which kind, and the key that tells this
/// member from the others.
///
/// Identity and order consist of kind, feature and key; the [`SplitGroup`] does not belong to the identity. It holds
/// boxes that change with every dimension; if it belonged to the identity, every dimension would rename every piece.
#[derive(Clone, Debug)]
pub struct Link {
    /// Piece of a former whole, or one of several twins.
    pub kind: LinkKind,
    /// The feature (or sketch) in which the group arose. Needed to pair links when one of two splits in successive
    /// features disappears later: links pair by feature, not by position in the name.
    pub feature: Name,
    /// What tells this member from the others of the group.
    pub key: Key,
    /// Evidence for matching. Not part of the identity. Empty for [`Evidence::Stored`].
    pub group: Option<Arc<SplitGroup>>,
}

impl PartialEq for Link {
    /// Kind, feature and key; the group does not count.
    fn eq(&self, other: &Link) -> bool {
        self.kind == other.kind && self.feature == other.feature && self.key == other.key
    }
}

impl Eq for Link {}

/// The kind of a link. What a missing link means differs: without a `Piece` link a name is the undivided whole, which
/// contains every piece; for `Twin` there never was a whole, and a single survivor may be any of the former twins.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
#[repr(u8)]
pub enum LinkKind {
    /// A piece of an object that had the name of the stem before the feature.
    Piece = 1,
    /// One of several objects that arose in the feature with the name of the stem.
    Twin = 2,
}

/// What tells a member of a group from the others.
#[derive(Clone, Debug, PartialEq, Eq)]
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
    /// O(|A| · |B|) comparisons of roots, no allocation beyond the cached roots.
    pub fn similarity(&self, other: &Key) -> f64 {
        match (&self.evidence, &other.evidence) {
            (Evidence::Stored(a), Evidence::Stored(b)) => {
                if a == b {
                    1.0
                } else {
                    0.0
                }
            }
            (Evidence::Around(a), Evidence::Around(b)) => jaccard(a, b, |x, y| x.root() == y.root()),
            (Evidence::Bounded(a), Evidence::Bounded(b)) => {
                jaccard(a, b, |x, y| x.side == y.side && x.entity.root() == y.entity.root())
            }
            _ => 0.0,
        }
    }
}

/// |A ∩ B| / |A ∪ B| with elements equal under `same`; each side is taken as a set (duplicates count once).
fn jaccard<T>(a: &[T], b: &[T], same: impl Fn(&T, &T) -> bool) -> f64 {
    let distinct = |s: &[T]| (0..s.len()).filter(|&i| !(0..i).any(|j| same(&s[j], &s[i]))).count();
    let (na, nb) = (distinct(a), distinct(b));
    let common = (0..a.len())
        .filter(|&i| !(0..i).any(|j| same(&a[j], &a[i])))
        .filter(|&i| b.iter().any(|y| same(&a[i], y)))
        .count();
    let union = na + nb - common;
    if union == 0 { 0.0 } else { common as f64 / union as f64 }
}

/// The evidence of a key.
///
/// Invariant: `Bounded` is sorted by entity (name order) then side, without duplicates; `Around` is sorted by name
/// order, without duplicates, at most [`NAME_AROUND_LIMIT`] names. Established by [`Evidence::bounded`] and
/// [`Evidence::around`]; whoever builds a variant directly keeps it.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Evidence {
    /// Stored numbers: a piece in a sketch, an instance of a pattern, an index in a file.
    Stored(Vec<u32>),
    /// A region: the bounding entities with the side the region lies on.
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

    /// The fixed value of the variant, for the order and the file.
    pub(crate) fn tag(&self) -> u8 {
        match self {
            Evidence::Stored(_) => 1,
            Evidence::Bounded(_) => 2,
            Evidence::Around(_) => 3,
        }
    }
}

/// A bounding entity of a region with the side the region lies on.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Bound {
    /// The entity of the sketch.
    pub entity: Name,
    /// The side of the entity the region lies on.
    pub side: RegionSide,
}

/// The side of an entity, seen in its direction; for circles counterclockwise, so the inside lies to the left.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
#[repr(u8)]
pub enum RegionSide {
    /// The region lies to the left of the entity.
    Left = 1,
    /// The region lies to the right of the entity.
    Right = 2,
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::token::Token;

    fn n(k: u32) -> Name {
        Name::numbered(None, Token::Extrude, k)
    }

    fn around(names: Vec<Name>, rank: u32) -> Key {
        Key {
            evidence: Evidence::Around(names),
            rank,
            ambiguous: false,
        }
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
        let piece = Name::linked(
            n(1),
            Link {
                kind: LinkKind::Piece,
                feature: n(9),
                key: around(vec![], 1),
                group: None,
            },
        );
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

    #[test]
    fn link_identity_ignores_the_group() {
        let key = around(vec![], 1);
        let group = Arc::new(SplitGroup::single(pm_numerics::Box3::empty()));
        let a = Link {
            kind: LinkKind::Twin,
            feature: n(1),
            key: key.clone(),
            group: Some(group),
        };
        let b = Link {
            kind: LinkKind::Twin,
            feature: n(1),
            key,
            group: None,
        };
        assert_eq!(a, b);
    }
}
