//! How the object a reference names relates to an object of a state: [`Name::relate`].
//!
//! The stems are compared recursively by their structure, embedded names again with `relate`, links included:
//!
//! - `Numbered` / `Numbered`: `Same` if owner, kind and number are equal, else `Disjoint`.
//! - `Created` / `Created`: `Disjoint` if creator or role differ, else the sets of sources compared as below.
//! - `Edge` / `Edge`, `Vertex` / `Vertex`: the sets of parts compared as below; for `Vertex` every `Merged` replaced
//!   by its parts.
//! - `Merged` / `Merged`: the sets of parts, parts without a partner allowed: parts missing in other give `Inside`,
//!   extra parts in other `Contains`.
//! - `Merged` / other: `Inside` combined with the best relation of a part to other, `Disjoint` if no part fits.
//! - other / `Merged`: `Contains` combined with the best relation of self to a part.
//! - Otherwise `Disjoint`.
//!
//! **Comparing two sets** S (from self) and T (from other): every element of S looks for the partner in T with the
//! best relation (in the order `Same`, `Inside`, `Contains`, `Overlaps`, `Unclear`), and every element of T for one in
//! S. If an element has no partner that is not `Disjoint`, the result is `Disjoint`, except for `Merged`. Otherwise all
//! relations found are combined. The sets are small (edges 2, vertices mostly 3, sources mostly 1), so comparing every
//! element with every other is cheap.

use std::collections::BTreeMap;

use pm_numerics::Box3;

use crate::group::{Correspondence, SplitGroup};
use crate::link::{Link, LinkKind};
use crate::name::{Name, NameBody, flatten_merged};

/// How an object of a state relates to the object a reference names.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Relation {
    /// The same object.
    Same,
    /// The object is a piece of the referenced one.
    Inside,
    /// The object contains the referenced one.
    Contains,
    /// A piece at one place of the name, a whole at another.
    Overlaps,
    /// Cannot be assigned reliably.
    Unclear,
    /// Another object.
    Disjoint,
}

impl Relation {
    /// `Disjoint` if either is `Disjoint`, else `Unclear` if either is `Unclear`. `Same` with x gives x. `Inside` with
    /// `Inside` gives `Inside`, `Contains` with `Contains` gives `Contains`; `Inside` with `Contains` and anything with
    /// `Overlaps` gives `Overlaps`. Commutative and associative.
    pub fn combine(self, other: Relation) -> Relation {
        use Relation::*;
        match (self, other) {
            (Disjoint, _) | (_, Disjoint) => Disjoint,
            (Unclear, _) | (_, Unclear) => Unclear,
            (Same, x) | (x, Same) => x,
            (Inside, Inside) => Inside,
            (Contains, Contains) => Contains,
            _ => Overlaps,
        }
    }

    /// The one of two relations that is preferred where an object relates to another in several ways, e.g. under
    /// several names: `Same` before `Inside`, `Contains`, `Overlaps` and `Unclear`, and `Disjoint` last.
    ///
    /// # Parameters
    /// - `other`: the relation to choose from besides this one.
    ///
    /// # Examples
    /// ```
    /// use pm_naming::Relation;
    ///
    /// assert_eq!(Relation::Overlaps.better(Relation::Inside), Relation::Inside);
    /// assert_eq!(Relation::Disjoint.better(Relation::Unclear), Relation::Unclear);
    /// ```
    pub fn better(self, other: Relation) -> Relation {
        if other.preference() < self.preference() {
            other
        } else {
            self
        }
    }

    /// The position in the order of preference when looking for the best partner: `Same` first, `Disjoint` last.
    fn preference(self) -> u8 {
        match self {
            Relation::Same => 0,
            Relation::Inside => 1,
            Relation::Contains => 2,
            Relation::Overlaps => 3,
            Relation::Unclear => 4,
            Relation::Disjoint => 5,
        }
    }

    fn from_correspondence(c: Correspondence) -> Relation {
        match c {
            Correspondence::Yes => Relation::Same,
            Correspondence::Joined => Relation::Contains,
            Correspondence::No => Relation::Disjoint,
            Correspondence::Unclear => Relation::Unclear,
        }
    }
}

/// The result of [`Name::relate`]: the relation and whether matching was needed for it.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct Related {
    /// How the object relates to the referenced one.
    pub relation: Relation,
    /// At least one link was assigned by matching (neighbourhood or location), not by equal trusted keys. An
    /// application can show that.
    pub matched: bool,
}

/// Where same-named objects of a state lie, for matching a `Twin` link against an object without a link.
pub trait Locator {
    /// The bounding box of the living object with exactly the name `name`, in the coordinate system of the location
    /// of `base` (the frame of its smallest sketch); empty if there is none. Implemented by the state.
    fn bounding_box(&self, name: &Name, base: &Name) -> Option<Box3>;
}

impl Name {
    /// How the object named `other` relates to the one `self` names. `self` comes from a reference, `other` from the
    /// state. Besides the relation, the result says whether matching was used, which the resolution of a reference
    /// reports.
    ///
    /// # Cost
    /// O(nodes of both names · set sizes); pairs already related are remembered, so every pair of nodes is related at
    /// most once.
    pub fn relate(&self, other: &Name, locator: &impl Locator) -> Related {
        let mut relater = Relater {
            locator,
            memo: BTreeMap::new(),
            matched: false,
        };
        let relation = relater.relate(self, other);
        Related {
            relation,
            matched: relater.matched,
        }
    }
}

/// The state of one call of [`Name::relate`].
struct Relater<'a, L> {
    locator: &'a L,
    memo: BTreeMap<(usize, usize), Relation>,
    matched: bool,
}

impl<L: Locator> Relater<'_, L> {
    fn relate(&mut self, a: &Name, b: &Name) -> Relation {
        if a.same_node(b) {
            return Relation::Same;
        }
        let pair = (a.address(), b.address());
        if let Some(&r) = self.memo.get(&pair) {
            return r;
        }
        let mut r = self.stems(&a.stem(), &b.stem());
        if r != Relation::Disjoint && r != Relation::Unclear {
            r = r.combine(self.links(&a.links(), b));
        }
        self.memo.insert(pair, r);
        r
    }

    fn stems(&mut self, a: &Name, b: &Name) -> Relation {
        use NameBody::*;
        match (a.body(), b.body()) {
            (
                Numbered {
                    owner: oa,
                    kind: ka,
                    number: na,
                },
                Numbered {
                    owner: ob,
                    kind: kb,
                    number: nb,
                },
            ) => {
                if oa == ob && ka == kb && na == nb {
                    Relation::Same
                } else {
                    Relation::Disjoint
                }
            }
            (
                Created {
                    creator: ca,
                    role: ra,
                    sources: sa,
                },
                Created {
                    creator: cb,
                    role: rb,
                    sources: sb,
                },
            ) => {
                if ca == cb && ra == rb {
                    self.sets(sa, sb)
                } else {
                    Relation::Disjoint
                }
            }
            (Edge { faces: fa }, Edge { faces: fb }) => self.sets(fa, fb),
            (Vertex { around: va }, Vertex { around: vb }) => self.sets(&flatten_merged(va), &flatten_merged(vb)),
            (Merged { parts: pa }, Merged { parts: pb }) => self.partial_sets(pa, pb),
            (Merged { parts }, _) => {
                let best = parts.iter().map(|p| self.relate(p, b)).min_by_key(|r| r.preference());
                match best {
                    Some(r) if r != Relation::Disjoint => Relation::Inside.combine(r),
                    _ => Relation::Disjoint,
                }
            }
            (_, Merged { parts }) => {
                let best = parts.iter().map(|q| self.relate(a, q)).min_by_key(|r| r.preference());
                Relation::Contains.combine(best.unwrap_or(Relation::Disjoint))
            }
            _ => Relation::Disjoint,
        }
    }

    /// The best relation of `x` to an element of `others`, comparing `x` from self's side if `x_is_self`.
    fn best(&mut self, x: &Name, others: &[Name], x_is_self: bool) -> Relation {
        others
            .iter()
            .map(|y| {
                if x_is_self {
                    self.relate(x, y)
                } else {
                    self.relate(y, x)
                }
            })
            .min_by_key(|r| r.preference())
            .unwrap_or(Relation::Disjoint)
    }

    fn sets(&mut self, s: &[Name], t: &[Name]) -> Relation {
        let mut r = Relation::Same;
        for x in s {
            let best = self.best(x, t, true);
            if best == Relation::Disjoint {
                return Relation::Disjoint;
            }
            r = r.combine(best);
        }
        for y in t {
            let best = self.best(y, s, false);
            if best == Relation::Disjoint {
                return Relation::Disjoint;
            }
            r = r.combine(best);
        }
        r
    }

    fn partial_sets(&mut self, s: &[Name], t: &[Name]) -> Relation {
        let mut r = Relation::Same;
        let (mut paired, mut missing, mut extra) = (false, false, false);
        for x in s {
            match self.best(x, t, true) {
                Relation::Disjoint => missing = true,
                best => {
                    paired = true;
                    r = r.combine(best);
                }
            }
        }
        for y in t {
            match self.best(y, s, false) {
                Relation::Disjoint => extra = true,
                best => {
                    paired = true;
                    r = r.combine(best);
                }
            }
        }
        if !paired {
            return Relation::Disjoint;
        }
        if missing {
            r = r.combine(Relation::Inside);
        }
        if extra {
            r = r.combine(Relation::Contains);
        }
        r
    }

    /// The links `a` of self compared with the links of `other`, paired by feature, in order within a feature.
    fn links(&mut self, a: &[&Link], other: &Name) -> Relation {
        let b = other.links();
        let mut features: Vec<&Name> = Vec::new();
        for link in a.iter().chain(&b) {
            if !features.iter().any(|f| *f == link.feature()) {
                features.push(link.feature());
            }
        }
        let mut r = Relation::Same;
        for feature in features {
            let la: Vec<&Link> = a.iter().copied().filter(|l| l.feature() == feature).collect();
            let lb: Vec<&Link> = b.iter().copied().filter(|l| l.feature() == feature).collect();
            for k in 0..la.len().max(lb.len()) {
                let next = match (la.get(k), lb.get(k)) {
                    (Some(x), Some(y)) => self.link_pair(x, y),
                    (Some(x), None) if x.kind() == LinkKind::Piece => Relation::Contains,
                    (Some(x), None) => match x.member() {
                        None => Relation::Disjoint,
                        Some((group, i)) => match self.locator.bounding_box(other, &other.stem()) {
                            None => Relation::Unclear,
                            Some(bounds) => self.correspond(group, i, &SplitGroup::single(bounds), 0),
                        },
                    },
                    (None, _) => Relation::Inside,
                };
                r = r.combine(next);
            }
        }
        r
    }

    fn link_pair(&mut self, a: &Link, b: &Link) -> Relation {
        match (a.member(), b.member()) {
            (Some((ga, i)), Some((gb, j))) => self.correspond(ga, i, gb, j),
            _ => {
                if a.key() == b.key() {
                    Relation::Same
                } else {
                    Relation::Disjoint
                }
            }
        }
    }

    /// [`SplitGroup::correspond`] as a relation, noting whether matching decided it.
    fn correspond(&mut self, then: &SplitGroup, i: u32, now: &SplitGroup, j: u32) -> Relation {
        let c = then.correspond(i, now, j);
        if matches!(c, Correspondence::Yes | Correspondence::Joined) && !then.same_trusted_key(i, now, j) {
            self.matched = true;
        }
        Relation::from_correspondence(c)
    }
}

#[cfg(test)]
mod tests {
    use std::sync::Arc;

    use pm_numerics::Vec3;

    use super::*;
    use crate::link::{Evidence, Key};
    use crate::token::Token;
    use crate::{FIRST_NUMBER, NO_RANK};

    /// A state without objects: every location is unknown.
    struct Nowhere;

    impl Locator for Nowhere {
        fn bounding_box(&self, _: &Name, _: &Name) -> Option<Box3> {
            None
        }
    }

    /// A state in which every object lies in the unit cube at x.
    struct At(f64);

    impl Locator for At {
        fn bounding_box(&self, _: &Name, _: &Name) -> Option<Box3> {
            Some(Box3::new(
                Vec3::new(self.0, 0.0, 0.0),
                Vec3::new(self.0 + 1.0, 1.0, 1.0),
            ))
        }
    }

    fn feature(k: u32) -> Name {
        Name::numbered(None, Token::Extrude, k)
    }

    fn face(role: Token) -> Name {
        Name::created(feature(1), role, vec![])
    }

    fn group(n: usize) -> Arc<SplitGroup> {
        let keys = (0..n).map(|i| Key {
            evidence: Evidence::Around(vec![]),
            rank: FIRST_NUMBER + i as u32,
            ambiguous: false,
        });
        let boxes = (0..n).map(|i| {
            Box3::new(
                Vec3::new(10.0 * i as f64, 0.0, 0.0),
                Vec3::new(10.0 * i as f64 + 1.0, 1.0, 1.0),
            )
        });
        Arc::new(SplitGroup::new(keys.collect(), boxes.collect()))
    }

    fn piece(base: &Name, by: u32, rank: u32, group: &Arc<SplitGroup>) -> Name {
        let key = Key {
            evidence: Evidence::Around(vec![]),
            rank,
            ambiguous: false,
        };
        Name::linked(
            base.clone(),
            Link::new(LinkKind::Piece, feature(by), key, Some(group.clone())),
        )
    }

    fn twin(base: &Name, by: u32, rank: u32, group: &Arc<SplitGroup>) -> Name {
        let key = Key {
            evidence: Evidence::Around(vec![]),
            rank,
            ambiguous: false,
        };
        Name::linked(
            base.clone(),
            Link::new(LinkKind::Twin, feature(by), key, Some(group.clone())),
        )
    }

    fn rel(a: &Name, b: &Name) -> Relation {
        a.relate(b, &Nowhere).relation
    }

    #[test]
    fn combine_follows_the_table() {
        use Relation::*;
        assert_eq!(Same.combine(Inside), Inside);
        assert_eq!(Inside.combine(Inside), Inside);
        assert_eq!(Inside.combine(Contains), Overlaps);
        assert_eq!(Contains.combine(Overlaps), Overlaps);
        assert_eq!(Overlaps.combine(Unclear), Unclear);
        assert_eq!(Unclear.combine(Disjoint), Disjoint);
        let all = [Same, Inside, Contains, Overlaps, Unclear, Disjoint];
        for a in all {
            for b in all {
                assert_eq!(a.combine(b), b.combine(a));
                for c in all {
                    assert_eq!(a.combine(b).combine(c), a.combine(b.combine(c)));
                }
            }
        }
    }

    #[test]
    fn pieces_and_wholes() {
        let d = face(Token::End);
        let g = group(2);
        let piece1 = piece(&d, 2, FIRST_NUMBER, &g);
        assert_eq!(rel(&d, &piece1), Relation::Inside);
        assert_eq!(rel(&piece1, &d), Relation::Contains);
        assert_eq!(rel(&d, &d.clone()), Relation::Same);
    }

    #[test]
    fn pieces_with_different_neighbourhoods_are_disjoint() {
        let a = face(Token::Side);
        let b = face(Token::End);
        let x = Name::numbered(None, Token::Sketch, 7);
        let y = Name::numbered(None, Token::Sketch, 8);
        let around = |n: &Name| Key {
            evidence: Evidence::Around(vec![n.clone()]),
            rank: NO_RANK,
            ambiguous: false,
        };
        let g = Arc::new(SplitGroup::new(
            vec![around(&x), around(&y)],
            vec![Box3::from_point(Vec3::ZERO); 2],
        ));
        let link = |n: &Name| Link::new(LinkKind::Piece, feature(5), around(n), Some(g.clone()));
        let ax = Name::linked(a.clone(), link(&x));
        let ay = Name::linked(a.clone(), link(&y));
        assert_eq!(
            rel(
                &Name::edge(vec![ax.clone(), b.clone()]),
                &Name::edge(vec![ay, b.clone()])
            ),
            Relation::Disjoint
        );
        let r = Name::edge(vec![ax.clone(), b.clone()]).relate(&Name::edge(vec![ax, b]), &Nowhere);
        assert_eq!(
            r,
            Related {
                relation: Relation::Same,
                matched: false
            }
        );
    }

    #[test]
    fn edges_of_pieces_are_inside_and_overlaps() {
        let (a, b) = (face(Token::Side), face(Token::End));
        let g = group(2);
        let a1 = piece(&a, 5, FIRST_NUMBER, &g);
        let b1 = piece(&b, 6, FIRST_NUMBER, &g);
        assert_eq!(
            rel(
                &Name::edge(vec![a.clone(), b.clone()]),
                &Name::edge(vec![a1.clone(), b1.clone()])
            ),
            Relation::Inside
        );
        assert_eq!(
            rel(&Name::edge(vec![a1, b.clone()]), &Name::edge(vec![a, b1])),
            Relation::Overlaps
        );
    }

    #[test]
    fn merged_objects() {
        let (a, c) = (face(Token::Side), face(Token::Start));
        let merged = Name::merged(vec![a.clone(), c.clone()]);
        assert_eq!(rel(&a, &merged), Relation::Contains);
        assert_eq!(rel(&merged, &a), Relation::Inside);
        let e = face(Token::End);
        assert_eq!(
            rel(&merged, &Name::merged(vec![a.clone(), c.clone(), e.clone()])),
            Relation::Contains
        );
        assert_eq!(
            rel(&Name::merged(vec![a.clone(), c.clone(), e]), &merged),
            Relation::Inside
        );
        assert_eq!(rel(&merged, &face(Token::Back)), Relation::Disjoint);
    }

    #[test]
    fn vertices_compare_merged_objects_by_their_parts() {
        let (a, b, c) = (face(Token::Side), face(Token::Start), face(Token::End));
        let merged = Name::vertex(vec![Name::merged(vec![a.clone(), b.clone()]), c.clone()]);
        assert_eq!(rel(&Name::vertex(vec![a, b, c]), &merged), Relation::Same);
    }

    #[test]
    fn different_creators_or_numbers_are_disjoint() {
        assert_eq!(rel(&feature(1), &feature(2)), Relation::Disjoint);
        let other = Name::created(feature(2), Token::End, vec![]);
        assert_eq!(rel(&face(Token::End), &other), Relation::Disjoint);
        assert_eq!(
            rel(&face(Token::End), &Name::edge(vec![face(Token::End)])),
            Relation::Disjoint
        );
    }

    #[test]
    fn a_twin_without_its_link_is_matched_by_location() {
        let base = face(Token::Blend);
        let g = group(2);
        let second = twin(&base, 3, FIRST_NUMBER + 1, &g);
        // The single survivor lies where the second twin was.
        let r = second.relate(&base, &At(10.0));
        assert_eq!(
            r,
            Related {
                relation: Relation::Same,
                matched: true
            }
        );
        assert_eq!(second.relate(&base, &At(0.0)).relation, Relation::Disjoint);
        assert_eq!(second.relate(&base, &Nowhere).relation, Relation::Unclear);
    }

    #[test]
    fn a_twin_lies_in_the_object_its_group_became() {
        /// A state whose object reaches over both boxes of `group(2)`.
        struct Joined;
        impl Locator for Joined {
            fn bounding_box(&self, _: &Name, _: &Name) -> Option<Box3> {
                Some(Box3::new(Vec3::ZERO, Vec3::new(11.0, 1.0, 1.0)))
            }
        }
        let base = face(Token::Blend);
        let g = group(2);
        for member in 0..2 {
            let r = twin(&base, 3, FIRST_NUMBER + member, &g).relate(&base, &Joined);
            assert_eq!(
                r,
                Related {
                    relation: Relation::Contains,
                    matched: true
                }
            );
        }
    }

    #[test]
    fn twins_with_moved_boxes_are_matched() {
        let base = face(Token::Blend);
        let then = group(2);
        let moved = Arc::new(SplitGroup::new(
            then.keys().to_vec(),
            then.boxes()
                .iter()
                .map(|b| Box3::new(b.min + Vec3::X, b.max + Vec3::X))
                .collect(),
        ));
        let r = twin(&base, 3, FIRST_NUMBER, &then).relate(&twin(&base, 3, FIRST_NUMBER, &moved), &Nowhere);
        assert_eq!(
            r,
            Related {
                relation: Relation::Same,
                matched: true
            }
        );
        let r = twin(&base, 3, FIRST_NUMBER, &then).relate(&twin(&base, 3, FIRST_NUMBER + 1, &moved), &Nowhere);
        assert_eq!(r.relation, Relation::Disjoint);
    }

    #[test]
    fn stored_numbers_without_link_are_disjoint() {
        let base = face(Token::Copy);
        let key = Key {
            evidence: Evidence::Stored(vec![2, 3]),
            rank: NO_RANK,
            ambiguous: false,
        };
        let instance = Name::linked(base.clone(), Link::new(LinkKind::Twin, feature(4), key, None));
        assert_eq!(rel(&instance, &base), Relation::Disjoint);
        assert_eq!(rel(&instance, &instance.clone()), Relation::Same);
        assert_eq!(rel(&base, &instance), Relation::Inside);
    }

    #[test]
    fn links_pair_by_feature() {
        // Split by feature 5 and then by feature 6; when the split of feature 5 disappears, the link of feature 6
        // still pairs with feature 6.
        let base = face(Token::Side);
        let g = group(2);
        let twice = piece(&piece(&base, 5, FIRST_NUMBER, &g), 6, FIRST_NUMBER + 1, &g);
        let once = piece(&base, 6, FIRST_NUMBER + 1, &g);
        assert_eq!(rel(&twice, &once), Relation::Contains);
        assert_eq!(rel(&once, &twice), Relation::Inside);
    }
}
