//! Split groups and matching: which member of a group from back then (in the name of a reference) a member of the
//! group of today (in the name in a state) corresponds to, when their keys are not equal and trusted.
//!
//! Matching uses only the data of both groups and knows neither topology nor geometry:
//!
//! - **Neighbourhood before location.** A piece whose neighbourhood can be assigned clearly to one member of back then
//!   is that member, wherever it lies.
//! - **Several members of today may correspond to the same member of back then**, e.g. when a piece of back then is
//!   split further in the same feature today.
//! - **The location is normalized** to the bounding box of each group, so that a group that moves or grows as a whole
//!   is matched the same way.
//! - **Safety margins:** a piece that lies almost as close to two pieces of back then is unclear, and the feature
//!   fails. A visible error is better than a silent swap.

use pm_numerics::{Box3, LINEAR_RESOLUTION, Vec3};

use crate::link::{Evidence, Key};
use crate::{FIRST_NUMBER, NAME_ANCHOR_MAX, NAME_ANCHOR_RATIO, NAME_MATCH_MARGIN, NO_RANK};

/// The evidence of all members of a group of same-named objects: their keys and their bounding boxes in the
/// coordinate system of their location.
///
/// Invariant: `keys` and `boxes` have the same length, and the keys are distinct. Established by whoever builds the
/// group (the naming at the end of a feature, the regions of a sketch).
#[derive(Clone, Debug)]
pub struct SplitGroup {
    /// The key of every member.
    pub keys: Vec<Key>,
    /// The bounding box of every member.
    pub boxes: Vec<Box3>,
}

/// Which member of a group from back then a member of today is.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Choice {
    /// Clearly this member.
    Member(u32),
    /// Not clear among these candidates.
    Unclear(Vec<u32>),
    /// None: for stored numbers, no equal number.
    None,
}

/// Whether a member of today corresponds to a given member of back then.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Correspondence {
    /// It does.
    Yes,
    /// It does not.
    No,
    /// It cannot be decided reliably.
    Unclear,
}

impl SplitGroup {
    /// The group of members told apart by their `evidence`, located by their `boxes`, with one key per member: a
    /// member whose evidence no other shares is trusted ([`NO_RANK`]); members with equal evidence are ranked by their
    /// boxes ([`Box3::total_cmp`], equal boxes in the order of the members) from [`FIRST_NUMBER`], and a member is
    /// ambiguous if the box of another member of equal evidence agrees with its own within [`LINEAR_RESOLUTION`] in all
    /// six numbers: then nothing tells them apart reliably.
    ///
    /// # Preconditions
    /// One box per evidence.
    ///
    /// # Cost
    /// O(members²) comparisons of evidence, members · log members comparisons of boxes; the keys and one list per
    /// member.
    pub fn ranked(evidence: Vec<Evidence>, boxes: Vec<Box3>) -> SplitGroup {
        assert_eq!(evidence.len(), boxes.len(), "a split group has one box per member");
        let coincide = |a: &Box3, b: &Box3| {
            (a.min - b.min).max_norm() <= LINEAR_RESOLUTION && (a.max - b.max).max_norm() <= LINEAR_RESOLUTION
        };
        let keys = (0..evidence.len())
            .map(|i| {
                let mut same: Vec<usize> = (0..evidence.len()).filter(|&j| evidence[j] == evidence[i]).collect();
                if same.len() == 1 {
                    return Key {
                        evidence: evidence[i].clone(),
                        rank: NO_RANK,
                        ambiguous: false,
                    };
                }
                same.sort_by(|&a, &b| boxes[a].total_cmp(&boxes[b]).then(a.cmp(&b)));
                let position = same.iter().position(|&j| j == i).expect("a member is in its own group");
                Key {
                    evidence: evidence[i].clone(),
                    rank: FIRST_NUMBER + index(position),
                    ambiguous: same.iter().any(|&j| j != i && coincide(&boxes[i], &boxes[j])),
                }
            })
            .collect();
        SplitGroup { keys, boxes }
    }

    /// A group of one member without key (an empty `Around`) and with this box, for an object without a link when a
    /// reference with a `Twin` link is resolved.
    pub fn single(bounds: Box3) -> SplitGroup {
        SplitGroup {
            keys: vec![Key {
                evidence: Evidence::Around(Vec::new()),
                rank: NO_RANK,
                ambiguous: false,
            }],
            boxes: vec![bounds],
        }
    }

    /// The index of the member with this key.
    ///
    /// # Preconditions
    /// The key belongs to the group (keys are unique within a group).
    pub fn member(&self, key: &Key) -> u32 {
        let index = self
            .keys
            .iter()
            .position(|k| k == key)
            .unwrap_or_else(|| panic!("the key {key:?} is not in the group"));
        u32::try_from(index).unwrap_or_else(|_| panic!("a group has at most u32::MAX members"))
    }

    /// True if the keys of member `i` of `self` and member `j` of `now` are equal and trusted: then they are the same
    /// piece without matching.
    pub fn same_trusted_key(&self, i: u32, now: &SplitGroup, j: u32) -> bool {
        let key = &self.keys[i as usize];
        key.is_trusted() && *key == now.keys[j as usize]
    }

    /// `self` is the group from the reference, `now` the one from the state: which member of `self` does member `j`
    /// of `now` correspond to?
    ///
    /// 1. **Stored numbers** decide alone: the member with the equal key, or none.
    /// 2. **Neighbourhood:** the members with the best Jaccard similarity of the evidence, within
    ///    [`NAME_MATCH_MARGIN`] of the best; if the best is above 0 and only one member is that close, it is the one.
    ///    If the best is 0, every member stays a candidate.
    /// 3. **Location**, among the remaining candidates: the nearest by normalized box distance, if it is at most
    ///    [`NAME_ANCHOR_MAX`] away and at most [`NAME_ANCHOR_RATIO`] times as far as the second nearest. Otherwise
    ///    unclear among the candidates.
    ///
    /// # Preconditions
    /// `j` is a member of `now`.
    ///
    /// # Cost
    /// O(members · evidence²), no allocation beyond the candidates.
    pub fn choose(&self, now: &SplitGroup, j: u32) -> Choice {
        let key = &now.keys[j as usize];
        if let Evidence::Stored(_) = key.evidence {
            return match self.keys.iter().position(|k| k == key) {
                Some(i) => Choice::Member(index(i)),
                None => Choice::None,
            };
        }
        let similarity: Vec<f64> = self.keys.iter().map(|k| k.similarity(key)).collect();
        let best = similarity.iter().fold(0.0, |m: f64, &s| m.max(s));
        let mut tied: Vec<u32> = (0..self.keys.len())
            .filter(|&i| similarity[i] >= best - NAME_MATCH_MARGIN)
            .map(index)
            .collect();
        if best > 0.0 && tied.len() == 1 {
            return Choice::Member(tied[0]);
        }
        if best == 0.0 {
            tied = (0..self.keys.len()).map(index).collect();
        }
        let mut nearest: Option<(u32, f64)> = None;
        let mut second = f64::INFINITY;
        for &i in &tied {
            let d = self.distance(i, now, j);
            match nearest {
                Some((_, d1)) if d >= d1 => second = second.min(d),
                _ => {
                    if let Some((_, d1)) = nearest {
                        second = second.min(d1);
                    }
                    nearest = Some((i, d));
                }
            }
        }
        match nearest {
            Some((i, d)) if d <= NAME_ANCHOR_MAX && d <= NAME_ANCHOR_RATIO * second => Choice::Member(i),
            _ => Choice::Unclear(tied),
        }
    }

    /// Does member `j` of `now` correspond to member `i` of `self`? Yes if their keys are equal and trusted;
    /// otherwise by [`SplitGroup::choose`]: `Member(i)` → yes, another member → no, unclear with `i` among the
    /// candidates → unclear, otherwise no.
    ///
    /// # Preconditions
    /// `i` is a member of `self`, `j` of `now`.
    pub fn correspond(&self, i: u32, now: &SplitGroup, j: u32) -> Correspondence {
        if self.same_trusted_key(i, now, j) {
            return Correspondence::Yes;
        }
        match self.choose(now, j) {
            Choice::Member(m) if m == i => Correspondence::Yes,
            Choice::Unclear(candidates) if candidates.contains(&i) => Correspondence::Unclear,
            _ => Correspondence::No,
        }
    }

    /// The largest difference of the six numbers of the boxes of member `i` of `self` and member `j` of `now`, each
    /// group normalized to the bounding box of its members (origin at its minimum, divided by its diagonal, at least
    /// the linear resolution). If `now` has a single member, both are normalized to the box of `self`.
    fn distance(&self, i: u32, now: &SplitGroup, j: u32) -> f64 {
        let frame = |group: &SplitGroup| {
            let hull = group.boxes.iter().fold(Box3::empty(), |h, b| h.union(b));
            (hull.min, hull.diagonal().max(LINEAR_RESOLUTION))
        };
        let own = frame(self);
        let other = if now.boxes.len() == 1 { own } else { frame(now) };
        let normalize = |p: Vec3, (origin, scale): (Vec3, f64)| (p - origin) * (1.0 / scale);
        let (a, b) = (&self.boxes[i as usize], &now.boxes[j as usize]);
        let pairs = [
            (normalize(a.min, own), normalize(b.min, other)),
            (normalize(a.max, own), normalize(b.max, other)),
        ];
        pairs.iter().fold(0.0, |m: f64, (p, q)| m.max((*p - *q).max_norm()))
    }
}

/// An index of a member as `u32`; groups have far fewer members.
fn index(i: usize) -> u32 {
    u32::try_from(i).unwrap_or_else(|_| panic!("a group has at most u32::MAX members"))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::name::Name;
    use crate::token::Token;

    fn n(k: u32) -> Name {
        Name::numbered(None, Token::Extrude, k)
    }

    #[test]
    fn ranked_groups_rank_equal_evidence_by_box() {
        let at = |x: f64| Box3::new(Vec3::new(x, 0.0, 0.0), Vec3::new(x + 1.0, 1.0, 1.0));
        let evidence = vec![
            Evidence::Around(vec![n(1)]),
            Evidence::Around(vec![n(2)]),
            Evidence::Around(vec![n(1)]),
            Evidence::Around(vec![n(1)]),
        ];
        let boxes = vec![at(5.0), at(0.0), at(-3.0), at(-3.0 + 0.5 * LINEAR_RESOLUTION)];
        let group = SplitGroup::ranked(evidence.clone(), boxes.clone());
        assert_eq!(group.boxes, boxes);
        let ranks: Vec<u32> = group.keys.iter().map(|k| k.rank).collect();
        assert_eq!(ranks, vec![FIRST_NUMBER + 2, NO_RANK, FIRST_NUMBER, FIRST_NUMBER + 1]);
        let ambiguous: Vec<bool> = group.keys.iter().map(|k| k.ambiguous).collect();
        assert_eq!(ambiguous, vec![false, false, true, true]);
        assert!(group.keys.iter().zip(&evidence).all(|(k, e)| k.evidence == *e));
        let equal = SplitGroup::ranked(vec![Evidence::Around(Vec::new()); 2], vec![at(0.0); 2]);
        assert_eq!(
            equal.keys[0].rank, FIRST_NUMBER,
            "equal boxes rank in the order of the members"
        );
        assert_eq!(equal.keys[1].rank, FIRST_NUMBER + 1);
    }

    fn key(around: Vec<Name>, rank: u32) -> Key {
        Key {
            evidence: Evidence::Around(around),
            rank,
            ambiguous: false,
        }
    }

    fn cube(x: f64) -> Box3 {
        Box3::new(Vec3::new(x, 0.0, 0.0), Vec3::new(x + 1.0, 1.0, 1.0))
    }

    #[test]
    fn neighbourhood_decides_before_location() {
        let then = SplitGroup {
            keys: vec![key(vec![n(1)], NO_RANK), key(vec![n(2)], NO_RANK)],
            boxes: vec![cube(0.0), cube(5.0)],
        };
        // Today the piece next to n(2) lies where the other one was: still member 1.
        let now = SplitGroup {
            keys: vec![key(vec![n(2), n(3)], NO_RANK)],
            boxes: vec![cube(0.0)],
        };
        assert_eq!(then.choose(&now, 0), Choice::Member(1));
    }

    #[test]
    fn location_decides_among_equal_neighbourhoods() {
        let then = SplitGroup {
            keys: vec![key(vec![], FIRST_NUMBER), key(vec![], FIRST_NUMBER + 1)],
            boxes: vec![cube(0.0), cube(10.0)],
        };
        let now = SplitGroup {
            keys: vec![key(vec![], FIRST_NUMBER), key(vec![], FIRST_NUMBER + 1)],
            boxes: vec![cube(0.5), cube(10.5)],
        };
        assert_eq!(then.choose(&now, 0), Choice::Member(0));
        assert_eq!(then.choose(&now, 1), Choice::Member(1));
        assert_eq!(then.correspond(1, &now, 1), Correspondence::Yes);
        assert_eq!(then.correspond(0, &now, 1), Correspondence::No);
    }

    #[test]
    fn a_group_that_moves_as_a_whole_matches_the_same() {
        let then = SplitGroup {
            keys: vec![key(vec![], 1), key(vec![], 2)],
            boxes: vec![cube(0.0), cube(3.0)],
        };
        let now = SplitGroup {
            keys: vec![key(vec![], 1), key(vec![], 2)],
            boxes: vec![cube(100.0), cube(103.0)],
        };
        assert_eq!(then.choose(&now, 1), Choice::Member(1));
    }

    #[test]
    fn halfway_between_is_unclear() {
        let then = SplitGroup {
            keys: vec![key(vec![], 1), key(vec![], 2)],
            boxes: vec![cube(0.0), cube(2.0)],
        };
        let now = SplitGroup::single(cube(1.0));
        assert_eq!(then.choose(&now, 0), Choice::Unclear(vec![0, 1]));
        assert_eq!(then.correspond(0, &now, 0), Correspondence::Unclear);
    }

    #[test]
    fn stored_numbers_decide_alone() {
        let stored = |v: u32| Key {
            evidence: Evidence::Stored(vec![v]),
            rank: NO_RANK,
            ambiguous: false,
        };
        let then = SplitGroup {
            keys: vec![stored(1), stored(2)],
            boxes: vec![cube(0.0), cube(1.0)],
        };
        let now = SplitGroup {
            keys: vec![stored(2), stored(7)],
            boxes: vec![cube(0.0), cube(1.0)],
        };
        assert_eq!(then.choose(&now, 0), Choice::Member(1));
        assert_eq!(then.choose(&now, 1), Choice::None);
    }

    #[test]
    fn equal_trusted_keys_correspond_without_matching() {
        let then = SplitGroup {
            keys: vec![key(vec![n(1)], NO_RANK)],
            boxes: vec![cube(0.0)],
        };
        let now = SplitGroup {
            keys: vec![key(vec![n(1)], NO_RANK)],
            boxes: vec![cube(1000.0)],
        };
        assert!(then.same_trusted_key(0, &now, 0));
        assert_eq!(then.correspond(0, &now, 0), Correspondence::Yes);
        assert_eq!(then.member(&key(vec![n(1)], NO_RANK)), 0);
    }

    #[test]
    #[should_panic(expected = "not in the group")]
    fn member_of_an_unknown_key_is_a_bug() {
        SplitGroup::single(cube(0.0)).member(&key(vec![n(5)], NO_RANK));
    }
}
