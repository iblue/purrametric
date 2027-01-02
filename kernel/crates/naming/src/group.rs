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
//! - **Members that were joined** since then, e.g. two edges along one curve that are one edge today, all lie in the
//!   member of today that reaches over exactly all of them.
//! - **Safety margins:** a piece that lies almost as close to two pieces of back then is unclear, and the feature
//!   fails. A visible error is better than a silent swap.

use std::cmp::Ordering;
use std::collections::BTreeMap;

use pm_cache::Cache;
use pm_numerics::{
    Box3, Comparison, LINEAR_RESOLUTION, StableHasher, Vec3, classify, compare_exact, compare_with_tolerance,
    floored_tolerance, larger_exact, largest_exact, smaller_exact,
};

use crate::link::{Element, Evidence, Key, Similarity, jaccard_counts};
use crate::{FIRST_NUMBER, NAME_ANCHOR_MAX, NAME_ANCHOR_RATIO, NAME_RANK_BOX_SLACK, NO_RANK};

/// The numbers of a box: the three of its minimum and the three of its maximum.
const BOX_NUMBERS: usize = 6;

/// The evidence of all members of a group of same-named objects: their keys and their bounding boxes in the
/// coordinate system of their location.
///
/// Invariant: `keys` and `boxes` have the same length, and the keys are distinct. Established by whoever builds the
/// group (the naming at the end of a feature, the regions of a sketch) through [`SplitGroup::new`] or
/// [`SplitGroup::ranked`]; the index only follows from them.
#[derive(Clone, Debug)]
pub struct SplitGroup {
    /// The key of every member.
    keys: Vec<Key>,
    /// The bounding box of every member.
    boxes: Vec<Box3>,
    /// What matching looks up, built on first use.
    index: Cache<GroupIndex>,
}

/// What matching looks up in a group, so that matching every member of a group of thousands (the regions of a sketch
/// with as many holes) costs about linear time instead of quadratic.
#[derive(Clone, Debug)]
struct GroupIndex {
    /// Per member: the elements of its evidence ([`Key::elements`]).
    elements: Vec<Vec<Element>>,
    /// Per hash of an element (its first part): the members whose evidence holds an element with it, ascending. A
    /// hash shared by different elements only adds candidates, whose similarity is computed exactly.
    by_element: BTreeMap<u64, Vec<u32>>,
    /// The members by the hash of their keys ([`StableHasher`]); equal hashes are told apart by `==`, which is fast for
    /// names, unlike their structural order.
    by_key: BTreeMap<u64, Vec<u32>>,
    /// The origin and the scale that normalize the boxes: the minimum of their hull and its diagonal, at least the
    /// linear resolution.
    frame: (Vec3, f64),
}

/// Which member of a group from back then a member of today is.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Choice {
    /// Clearly this member.
    Member(u32),
    /// All of these in one, at least two of them: it reaches over exactly all of them, and none of them alone does.
    Joined(Vec<u32>),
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
    /// It is that member joined with others of its group.
    Joined,
    /// It does not.
    No,
    /// It cannot be decided reliably.
    Unclear,
}

impl SplitGroup {
    /// The group of the members with these keys and boxes.
    ///
    /// # Preconditions
    /// One box per key; the keys are distinct.
    ///
    /// # Cost
    /// O(n · log n) comparisons of keys to check that they are distinct; one list.
    pub fn new(keys: Vec<Key>, boxes: Vec<Box3>) -> SplitGroup {
        assert_eq!(keys.len(), boxes.len(), "a split group has one box per member");
        assert!(distinct(&keys), "the keys of a split group are distinct");
        SplitGroup {
            keys,
            boxes,
            index: Cache::new(),
        }
    }

    /// As [`SplitGroup::new`], for data that may violate its preconditions, e.g. read from a file: empty unless there
    /// is one box per key and the keys are distinct.
    ///
    /// # Cost
    /// As [`SplitGroup::new`].
    pub fn try_new(keys: Vec<Key>, boxes: Vec<Box3>) -> Option<SplitGroup> {
        (keys.len() == boxes.len() && distinct(&keys)).then(|| SplitGroup {
            keys,
            boxes,
            index: Cache::new(),
        })
    }

    /// The key of every member.
    pub fn keys(&self) -> &[Key] {
        &self.keys
    }

    /// The bounding box of every member.
    pub fn boxes(&self) -> &[Box3] {
        &self.boxes
    }

    /// The group of members told apart by their `evidence`, located by their `boxes`, with one key per member: a
    /// member whose evidence no other shares is trusted ([`NO_RANK`]); members with equal evidence are ranked by their
    /// boxes ([`location_order`]) from [`FIRST_NUMBER`], and a member is ambiguous if the box of another member of equal
    /// evidence agrees with its own within [`LINEAR_RESOLUTION`] in all six numbers: then nothing tells them apart
    /// reliably.
    ///
    /// # Preconditions
    /// One box per evidence.
    ///
    /// # Cost
    /// O(members · log members) comparisons of evidence to find the members of equal evidence, then per such set
    /// O(n · log n) comparisons of boxes and O(n²) of their coincidence; the keys and two lists.
    pub fn ranked(evidence: Vec<Evidence>, boxes: Vec<Box3>) -> SplitGroup {
        assert_eq!(evidence.len(), boxes.len(), "a split group has one box per member");
        // Corners of boxes are points, compared number by number: a corner whose largest difference lies within the
        // resolution is the same corner. The difference is not negative, so `Less` does not occur. Not
        // `Vec3::coincides`, which measures the Euclidean distance and would find fewer corners equal than the rule of
        // the six numbers.
        let corner_coincides = |p: Vec3, q: Vec3| classify((p - q).max_norm(), LINEAR_RESOLUTION) == Comparison::Within;
        let coincide = |a: &Box3, b: &Box3| corner_coincides(a.min, b.min) && corner_coincides(a.max, b.max);
        let mut order: Vec<usize> = (0..evidence.len()).collect();
        order.sort_by(|&a, &b| evidence[a].cmp(&evidence[b]).then(a.cmp(&b)));
        let mut keys: Vec<Option<Key>> = vec![None; evidence.len()];
        let mut start = 0;
        while start < order.len() {
            let mut end = start + 1;
            while end < order.len() && evidence[order[end]] == evidence[order[start]] {
                end += 1;
            }
            let same: Vec<usize> = order[start..end].to_vec();
            if same.len() == 1 {
                let i = same[0];
                keys[i] = Some(Key {
                    evidence: evidence[i].clone(),
                    rank: NO_RANK,
                    ambiguous: false,
                });
            } else {
                let located = location_order(&same.iter().map(|&i| boxes[i]).collect::<Vec<Box3>>());
                for (position, i) in located.into_iter().map(|at| same[at]).enumerate() {
                    keys[i] = Some(Key {
                        evidence: evidence[i].clone(),
                        rank: FIRST_NUMBER + index(position),
                        ambiguous: same.iter().any(|&j| j != i && coincide(&boxes[i], &boxes[j])),
                    });
                }
            }
            start = end;
        }
        let keys = keys
            .into_iter()
            .map(|k| k.expect("every member is in one set of equal evidence"))
            .collect();
        SplitGroup::new(keys, boxes)
    }

    /// A group of one member without key (an empty `Around`) and with this box, for an object without a link when a
    /// reference with a `Twin` link is resolved.
    pub fn single(bounds: Box3) -> SplitGroup {
        SplitGroup::new(
            vec![Key {
                evidence: Evidence::Around(Vec::new()),
                rank: NO_RANK,
                ambiguous: false,
            }],
            vec![bounds],
        )
    }

    /// The index of the group, built on first use.
    ///
    /// # Cost
    /// On the first call O(Σ |evidence| · log) for the elements and the maps; afterwards one atomic load.
    fn index(&self) -> &GroupIndex {
        self.index.get_or_build(|| {
            let elements: Vec<Vec<Element>> = self.keys.iter().map(Key::elements).collect();
            let mut by_element: BTreeMap<u64, Vec<u32>> = BTreeMap::new();
            for (i, list) in elements.iter().enumerate() {
                for e in list {
                    let members = by_element.entry(e.0).or_default();
                    if members.last() != Some(&index(i)) {
                        members.push(index(i));
                    }
                }
            }
            let mut by_key: BTreeMap<u64, Vec<u32>> = BTreeMap::new();
            for (i, k) in self.keys.iter().enumerate() {
                by_key.entry(StableHasher::hash_one(k)).or_default().push(index(i));
            }
            let hull = self.boxes.iter().fold(Box3::empty(), |h, b| h.union(b));
            GroupIndex {
                elements,
                by_element,
                by_key,
                frame: (
                    hull.min,
                    larger_exact(
                        hull.diagonal(),
                        LINEAR_RESOLUTION,
                        "a floor of the scale of the normalization: at the floor, either value is the scale",
                    ),
                ),
            }
        })
    }

    /// The index of the member with this key.
    ///
    /// # Preconditions
    /// The key belongs to the group (keys are unique within a group).
    ///
    /// # Cost
    /// O(log members) comparisons of keys once the index is built.
    pub fn member(&self, key: &Key) -> u32 {
        self.find(key)
            .unwrap_or_else(|| panic!("the key {key:?} is not in the group"))
    }

    /// The index of the member with this key, if one has it.
    ///
    /// # Cost
    /// O(log members) comparisons of keys once the index is built.
    pub fn find(&self, key: &Key) -> Option<u32> {
        let bucket = self.index().by_key.get(&StableHasher::hash_one(key))?;
        bucket.iter().copied().find(|&i| self.keys[i as usize] == *key)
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
    ///    1/[`crate::NAME_MATCH_MARGIN_PARTS`] of the best; if the best is above 0 and only one member is that close, it is the one.
    ///    If the best is 0, every member stays a candidate.
    /// 3. **Joined:** where the box of the member is the hull of the boxes of all the remaining candidates and that of
    ///    none of them alone, it is all of them in one ([`SplitGroup::is_hull_of`]). Where one candidate reaches around
    ///    all the others, e.g. of two circles about one centre, the member may be that one alone, and its location
    ///    decides.
    /// 4. **Location**, among the remaining candidates: the nearest by normalized box distance, if it is at most
    ///    [`NAME_ANCHOR_MAX`] away and at most [`NAME_ANCHOR_RATIO`] times as far as the second nearest. Otherwise
    ///    unclear among the candidates.
    ///
    /// # Preconditions
    /// `j` is a member of `now`.
    ///
    /// # Cost
    /// With the indices of both groups built: O(evidence · log) to find the members that share an element of the
    /// evidence and O(evidence) per such member for its similarity; O(members) only where none is clearly similar and
    /// every member is a candidate. Lists of the candidates.
    pub fn choose(&self, now: &SplitGroup, j: u32) -> Choice {
        let key = &now.keys[j as usize];
        if let Evidence::Stored(_) = key.evidence {
            return match self.find(key) {
                Some(i) => Choice::Member(i),
                None => Choice::None,
            };
        }
        // Only the members that share an element with the key can be similar; every other one has similarity 0.
        let own = self.index();
        let theirs = &now.index().elements[j as usize];
        let mut sharing: Vec<u32> = theirs
            .iter()
            .filter_map(|e| own.by_element.get(&e.0))
            .flatten()
            .copied()
            .collect();
        sharing.sort_unstable();
        sharing.dedup();
        let similar: Vec<(u32, Similarity)> = sharing
            .into_iter()
            .map(|i| {
                let k = &self.keys[i as usize];
                let s = if std::mem::discriminant(&k.evidence) == std::mem::discriminant(&key.evidence) {
                    jaccard_counts(&own.elements[i as usize], theirs)
                } else {
                    Similarity::NONE
                };
                (i, s)
            })
            .collect();
        let best = similar.iter().fold(Similarity::NONE, |best, &(_, s)| best.larger(s));
        // Within the margin of a best above it only similar members can tie; otherwise every member does, as the
        // members without a shared element have similarity 0.
        let tied: Vec<u32> = if best.above_margin() {
            similar
                .iter()
                .filter(|&&(_, s)| s.ties(best))
                .map(|&(i, _)| i)
                .collect()
        } else {
            (0..self.keys.len()).map(index).collect()
        };
        let shares = best.is_positive();
        if shares && tied.len() == 1 {
            return Choice::Member(tied[0]);
        }
        if self.is_hull_of(&tied, now, j) && !tied.iter().any(|&i| self.is_hull_of(&[i], now, j)) {
            return Choice::Joined(tied);
        }
        let mut nearest: Option<(u32, f64)> = None;
        let mut second = f64::INFINITY;
        for &i in &tied {
            let d = self.distance(i, now, j);
            match nearest {
                Some((_, d1))
                    if compare_exact(
                        d,
                        d1,
                        "the nearer of candidates: on a tie the first stays the nearest and the other is as near",
                    ) != Ordering::Less =>
                {
                    second = smaller_exact(
                        second,
                        d,
                        "the nearest of the others is the second; a tie changes nothing",
                    )
                }
                _ => {
                    if let Some((_, d1)) = nearest {
                        second = smaller_exact(
                            second,
                            d1,
                            "the nearest of the others is the second; a tie changes nothing",
                        );
                    }
                    nearest = Some((i, d));
                }
            }
        }
        let Some((i, d)) = nearest else {
            return Choice::Unclear(tied);
        };
        // The distances are measured: each within the resolution of the normalized coordinates, the scaled second
        // within that much times the ratio. Where the measurement does not tell the nearest from a threshold, it is
        // not clearly near enough, and the choice is unclear like one beyond it.
        let resolution = self.distance_resolution(now);
        let near = compare_with_tolerance(d, NAME_ANCHOR_MAX, resolution);
        let lead = compare_with_tolerance(
            d,
            NAME_ANCHOR_RATIO * second,
            resolution + NAME_ANCHOR_RATIO * resolution,
        );
        match (near, lead) {
            (Comparison::Less, Comparison::Less) => Choice::Member(i),
            (Comparison::Less, Comparison::Within | Comparison::Greater)
            | (Comparison::Within | Comparison::Greater, Comparison::Less | Comparison::Within | Comparison::Greater) => {
                Choice::Unclear(tied)
            }
        }
    }

    /// Does member `j` of `now` correspond to member `i` of `self`? Yes if their keys are equal and trusted;
    /// otherwise by [`SplitGroup::choose`]: `Member(i)` → yes, another member → no, joined with `i` among the members →
    /// joined, unclear with `i` among the candidates → unclear, otherwise no.
    ///
    /// # Examples
    /// ```
    /// use pm_naming::{Correspondence, Evidence, SplitGroup};
    /// use pm_numerics::{Box3, Vec3};
    ///
    /// let along_x = |from: f64, to: f64| Box3::new(Vec3::new(from, 0.0, 0.0), Vec3::new(to, 1.0, 1.0));
    /// let none = || Evidence::Around(Vec::new());
    /// let halves = SplitGroup::ranked(vec![none(), none()], vec![along_x(0.0, 2.0), along_x(2.0, 5.0)]);
    /// // One edge over both halves, and the second half alone.
    /// let whole = SplitGroup::single(along_x(0.0, 5.0));
    /// assert_eq!(halves.correspond(1, &whole, 0), Correspondence::Joined);
    /// let second = SplitGroup::single(along_x(2.0, 5.0));
    /// assert_eq!(halves.correspond(1, &second, 0), Correspondence::Yes);
    /// assert_eq!(halves.correspond(0, &second, 0), Correspondence::No);
    /// ```
    ///
    /// # Preconditions
    /// `i` is a member of `self`, `j` of `now`.
    pub fn correspond(&self, i: u32, now: &SplitGroup, j: u32) -> Correspondence {
        if self.same_trusted_key(i, now, j) {
            return Correspondence::Yes;
        }
        match self.choose(now, j) {
            Choice::Member(m) if m == i => Correspondence::Yes,
            Choice::Joined(members) if members.contains(&i) => Correspondence::Joined,
            Choice::Unclear(candidates) if candidates.contains(&i) => Correspondence::Unclear,
            _ => Correspondence::No,
        }
    }

    /// The largest difference of the six numbers of the boxes of member `i` of `self` and member `j` of `now`, each
    /// group normalized to the bounding box of its members (origin at its minimum, divided by its diagonal, at least
    /// the linear resolution). If `now` has a single member, both are normalized to the box of `self`.
    fn distance(&self, i: u32, now: &SplitGroup, j: u32) -> f64 {
        self.apart(&self.boxes[i as usize], now, j)
    }

    /// [`SplitGroup::distance`] with the box `a` in the place of that of a member of `self`.
    fn apart(&self, a: &Box3, now: &SplitGroup, j: u32) -> f64 {
        let (own, other) = self.frames(now);
        let normalize = |p: Vec3, (origin, scale): (Vec3, f64)| (p - origin) * (1.0 / scale);
        let b = &now.boxes[j as usize];
        let pairs = [
            (normalize(a.min, own), normalize(b.min, other)),
            (normalize(a.max, own), normalize(b.max, other)),
        ];
        largest_exact(
            pairs.iter().map(|(p, q)| (*p - *q).max_norm()),
            0.0,
            "the largest of the differences bounds all; a tie changes nothing",
        )
    }

    /// Whether the box of member `j` of `now` is the hull of the boxes of `members` of `self`, both normalized as
    /// [`SplitGroup::distance`] does: each of its six numbers within [`NAME_RANK_BOX_SLACK`] of the diagonal of the
    /// hull, by which the boxes of curves differ that lie alike, and the resolution of a distance.
    ///
    /// # Cost
    /// O(members).
    fn is_hull_of(&self, members: &[u32], now: &SplitGroup, j: u32) -> bool {
        let hull = members
            .iter()
            .fold(Box3::empty(), |hull, &i| hull.union(&self.boxes[i as usize]));
        let ((_, scale), _) = self.frames(now);
        let slack = NAME_RANK_BOX_SLACK * hull.diagonal() / scale + self.distance_resolution(now);
        match classify(self.apart(&hull, now, j), slack) {
            Comparison::Less | Comparison::Within => true,
            Comparison::Greater => false,
        }
    }

    /// The frames [`SplitGroup::distance`] normalizes the boxes of `self` and of `now` to: each that of its own group,
    /// both that of `self` if `now` has a single member.
    fn frames(&self, now: &SplitGroup) -> ((Vec3, f64), (Vec3, f64)) {
        let own = self.index().frame;
        let other = if now.boxes.len() == 1 { own } else { now.index().frame };
        (own, other)
    }

    /// The resolution of a distance of [`SplitGroup::distance`] between members of `self` and `now`: the linear
    /// resolution in the normalized coordinates of each frame, summed for the two boxes, as for two objects with
    /// tolerances of their own.
    fn distance_resolution(&self, now: &SplitGroup) -> f64 {
        let ((_, own), (_, other)) = self.frames(now);
        LINEAR_RESOLUTION / own + LINEAR_RESOLUTION / other
    }
}

/// True if no two of `keys` are equal.
///
/// # Cost
/// O(n · log n) comparisons of keys; one list.
fn distinct(keys: &[Key]) -> bool {
    let mut sorted: Vec<&Key> = keys.iter().collect();
    sorted.sort();
    sorted.windows(2).all(|w| w[0] != w[1])
}

/// An index of a member as `u32`; groups have far fewer members.
fn index(i: usize) -> u32 {
    u32::try_from(i).unwrap_or_else(|_| panic!("a group has at most u32::MAX members"))
}

/// The positions of `boxes` in the order of their location: lexicographically by min and max, a number counting as
/// equal to one within [`NAME_RANK_BOX_SLACK`] of the size of all the boxes, and exactly equal places in the order of
/// exact numbers ([`Box3::total_cmp`]) and then of the list.
///
/// The places come from chains of neighbours per number, so that the relation is transitive and the sort has a total
/// order. A chain of neighbours can link numbers further apart than the slack; they then count as one place and the
/// next number decides, which is the same for every member.
///
/// # Cost
/// O(n · log n) comparisons per number of the box, and a list per number.
fn location_order(boxes: &[Box3]) -> Vec<usize> {
    let slack = floored_tolerance(NAME_RANK_BOX_SLACK * boxes.iter().fold(Box3::empty(), |h, b| h.union(b)).diagonal());
    let number = |b: &Box3, n: usize| {
        if n < 3 {
            b.min.component(n)
        } else {
            b.max.component(n - 3)
        }
    };
    let places: Vec<Vec<usize>> = (0..BOX_NUMBERS)
        .map(|n| {
            let mut along: Vec<usize> = (0..boxes.len()).collect();
            along.sort_by(|&a, &b| {
                compare_exact(
                    number(&boxes[a], n),
                    number(&boxes[b], n),
                    "numbers of boxes in a row, of which only the gaps count; a tie keeps the order of the list",
                )
            });
            let mut place = vec![0; boxes.len()];
            for pair in along.windows(2) {
                let gap = number(&boxes[pair[1]], n) - number(&boxes[pair[0]], n);
                let apart = match classify(gap, slack) {
                    Comparison::Greater => 1,
                    Comparison::Within | Comparison::Less => 0,
                };
                place[pair[1]] = place[pair[0]] + apart;
            }
            place
        })
        .collect();
    let mut order: Vec<usize> = (0..boxes.len()).collect();
    order.sort_by(|&a, &b| {
        places
            .iter()
            .map(|place| place[a].cmp(&place[b]))
            .find(|o| o.is_ne())
            .unwrap_or(Ordering::Equal)
            .then(boxes[a].total_cmp(&boxes[b]))
            .then(a.cmp(&b))
    });
    order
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

    #[test]
    fn a_box_loose_in_its_first_number_does_not_rank_members_that_differ_in_a_later_one() {
        // Mirror images in z: the same extent in x, up to how far the box of each exceeds it.
        let wedge = |slack: f64, z: f64| Box3::new(Vec3::new(-12.0 - slack, -6.0, z), Vec3::new(12.0, 6.0, z + 20.0));
        let ranks = |upper: f64, lower: f64| {
            let group = SplitGroup::ranked(
                vec![Evidence::Around(Vec::new()); 2],
                vec![wedge(upper, 0.0), wedge(lower, -20.0)],
            );
            (group.keys[0].rank, group.keys[1].rank)
        };
        let lower_first = (FIRST_NUMBER + 1, FIRST_NUMBER);
        assert_eq!(ranks(2.9e-4, 4.7e-4), lower_first);
        assert_eq!(ranks(4.7e-4, 2.9e-4), lower_first, "the other way round the same");
    }

    #[test]
    fn places_of_a_location_order_lie_apart_beyond_the_slack_and_chain_within_it() {
        let at = |x: f64, y: f64| Box3::new(Vec3::new(x, y, 0.0), Vec3::new(x + 100.0, y + 100.0, 100.0));
        // The first number apart by far more than the slack of about 0.4: it decides against the second.
        assert_eq!(location_order(&[at(50.0, 0.0), at(0.0, 10.0)]), vec![1, 0]);
        // Within the slack, the second number decides against the first.
        assert_eq!(location_order(&[at(0.1, 0.0), at(0.0, 10.0)]), vec![0, 1]);
        // Neighbours in a chain are one place, however far the chain reaches.
        let chain = [at(0.6, 0.0), at(0.3, 10.0), at(0.0, 20.0)];
        assert_eq!(location_order(&chain), vec![0, 1, 2]);
        // The same box twice keeps the order of the list; boxes equal up to the slack, the order of exact numbers.
        assert_eq!(location_order(&[at(1.0, 0.0), at(1.0, 0.0)]), vec![0, 1]);
        assert_eq!(location_order(&[at(1.0, 0.0), at(0.9, 0.0)]), vec![1, 0]);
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
    fn find_gives_the_member_with_a_key() {
        let keys = vec![
            key(vec![n(1)], NO_RANK),
            key(vec![n(2)], NO_RANK),
            key(vec![], FIRST_NUMBER),
        ];
        let group = SplitGroup::new(keys.clone(), vec![cube(0.0), cube(1.0), cube(2.0)]);
        for (i, k) in keys.iter().enumerate() {
            assert_eq!(group.find(k), Some(i as u32));
            assert_eq!(group.member(k), i as u32);
        }
        assert_eq!(group.find(&key(vec![n(3)], NO_RANK)), None);
    }

    #[test]
    fn try_new_refuses_what_new_rules_out() {
        let (a, b) = (key(vec![n(1)], NO_RANK), key(vec![n(2)], NO_RANK));
        let group = SplitGroup::try_new(vec![a.clone(), b.clone()], vec![cube(0.0), cube(1.0)]).expect("valid");
        assert_eq!(
            group.keys(),
            SplitGroup::new(vec![a.clone(), b], vec![cube(0.0), cube(1.0)]).keys()
        );
        assert!(SplitGroup::try_new(vec![a.clone(), a.clone()], vec![cube(0.0), cube(1.0)]).is_none());
        assert!(SplitGroup::try_new(vec![a], vec![]).is_none());
    }

    #[test]
    #[should_panic(expected = "distinct")]
    fn a_group_with_two_equal_keys_is_a_bug() {
        let a = key(vec![n(1)], NO_RANK);
        let _ = SplitGroup::new(vec![a.clone(), a], vec![cube(0.0), cube(1.0)]);
    }

    #[test]
    fn neighbourhood_decides_before_location() {
        let then = SplitGroup::new(
            vec![key(vec![n(1)], NO_RANK), key(vec![n(2)], NO_RANK)],
            vec![cube(0.0), cube(5.0)],
        );
        // Today the piece next to n(2) lies where the other one was: still member 1.
        let now = SplitGroup::new(vec![key(vec![n(2), n(3)], NO_RANK)], vec![cube(0.0)]);
        assert_eq!(then.choose(&now, 0), Choice::Member(1));
    }

    #[test]
    fn location_decides_among_equal_neighbourhoods() {
        let then = SplitGroup::new(
            vec![key(vec![], FIRST_NUMBER), key(vec![], FIRST_NUMBER + 1)],
            vec![cube(0.0), cube(10.0)],
        );
        let now = SplitGroup::new(
            vec![key(vec![], FIRST_NUMBER), key(vec![], FIRST_NUMBER + 1)],
            vec![cube(0.5), cube(10.5)],
        );
        assert_eq!(then.choose(&now, 0), Choice::Member(0));
        assert_eq!(then.choose(&now, 1), Choice::Member(1));
        assert_eq!(then.correspond(1, &now, 1), Correspondence::Yes);
        assert_eq!(then.correspond(0, &now, 1), Correspondence::No);
    }

    #[test]
    fn a_group_that_moves_as_a_whole_matches_the_same() {
        let then = SplitGroup::new(vec![key(vec![], 1), key(vec![], 2)], vec![cube(0.0), cube(3.0)]);
        let now = SplitGroup::new(vec![key(vec![], 1), key(vec![], 2)], vec![cube(100.0), cube(103.0)]);
        assert_eq!(then.choose(&now, 1), Choice::Member(1));
    }

    #[test]
    fn halfway_between_is_unclear() {
        let then = SplitGroup::new(vec![key(vec![], 1), key(vec![], 2)], vec![cube(0.0), cube(2.0)]);
        let now = SplitGroup::single(cube(1.0));
        assert_eq!(then.choose(&now, 0), Choice::Unclear(vec![0, 1]));
        assert_eq!(then.correspond(0, &now, 0), Correspondence::Unclear);
    }

    #[test]
    fn members_are_joined_in_the_one_over_exactly_all_of_them() {
        let then = SplitGroup::new(vec![key(vec![], 1), key(vec![], 2)], vec![cube(0.0), cube(3.0)]);
        let hull = cube(0.0).union(&cube(3.0));
        let joined = |whole: Box3| then.choose(&SplitGroup::single(whole), 0);
        assert_eq!(joined(hull), Choice::Joined(vec![0, 1]));
        // Within the slack of a box, and beyond it.
        let grown = |by: f64| hull.expanded(by * NAME_RANK_BOX_SLACK * hull.diagonal());
        assert_eq!(joined(grown(0.5)), Choice::Joined(vec![0, 1]));
        assert_eq!(joined(grown(2.0)), Choice::Unclear(vec![0, 1]));
        assert_eq!(joined(cube(3.0)), Choice::Member(1), "a member alone");
        // A member around all the others has the box of the whole itself.
        let around = SplitGroup::new(vec![key(vec![], 1), key(vec![], 2)], vec![hull, cube(1.0)]);
        assert_eq!(around.choose(&SplitGroup::single(hull), 0), Choice::Member(0));
    }

    #[test]
    fn of_members_with_different_neighbourhoods_only_the_similar_ones_are_joined() {
        // Two pieces beside one face and a third elsewhere; today the two are one piece, moved with the group.
        let then = SplitGroup::new(
            vec![key(vec![n(1), n(2)], 0), key(vec![n(1), n(3)], 0), key(vec![n(4)], 0)],
            vec![cube(0.0), cube(1.0), cube(5.0)],
        );
        let now = SplitGroup::new(
            vec![key(vec![n(1)], 0), key(vec![n(4)], 0)],
            vec![cube(100.0).union(&cube(101.0)), cube(105.0)],
        );
        assert_eq!(then.choose(&now, 0), Choice::Joined(vec![0, 1]));
        assert_eq!(then.correspond(1, &now, 0), Correspondence::Joined);
        assert_eq!(then.correspond(2, &now, 0), Correspondence::No);
        assert_eq!(then.choose(&now, 1), Choice::Member(2));
    }

    #[test]
    fn stored_numbers_decide_alone() {
        let stored = |v: u32| Key {
            evidence: Evidence::Stored(vec![v]),
            rank: NO_RANK,
            ambiguous: false,
        };
        let then = SplitGroup::new(vec![stored(1), stored(2)], vec![cube(0.0), cube(1.0)]);
        let now = SplitGroup::new(vec![stored(2), stored(7)], vec![cube(0.0), cube(1.0)]);
        assert_eq!(then.choose(&now, 0), Choice::Member(1));
        assert_eq!(then.choose(&now, 1), Choice::None);
    }

    #[test]
    fn equal_trusted_keys_correspond_without_matching() {
        let then = SplitGroup::new(vec![key(vec![n(1)], NO_RANK)], vec![cube(0.0)]);
        let now = SplitGroup::new(vec![key(vec![n(1)], NO_RANK)], vec![cube(1000.0)]);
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
