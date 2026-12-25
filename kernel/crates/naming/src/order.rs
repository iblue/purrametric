//! The structural order of names.
//!
//! Lexicographic, stopping at the first difference: the same node is `Equal`; then the fixed value of the variant;
//! then the attributes in declaration order. Names are a DAG, and the same subname occurs along many paths (a side
//! face in every edge at it, the edge in every blend). A comparison therefore remembers the pairs of nodes it has
//! found equal; without that memory every path would be compared anew and the cost would grow exponentially with the
//! depth of the history. Pairs that differ end the comparison, so only equal pairs need remembering.
//!
//! The order follows the structure, not the hash: two different names may have the same hash, and the order of names
//! does not depend on the hash procedure.

use std::cmp::Ordering;
use std::collections::BTreeSet;
use std::sync::Arc;

use crate::group::SplitGroup;
use crate::link::{Bound, Evidence, Key, Link};
use crate::name::{Name, NameBody};

/// The order of two names.
pub(crate) fn compare(a: &Name, b: &Name) -> Ordering {
    Memo::default().names(a, b)
}

/// Whether two names are equal and every link of the one holds the group of the same link of the other, with the same
/// members in the same boxes.
pub(crate) fn tell_the_same(a: &Name, b: &Name) -> bool {
    let mut memo = Memo {
        with_groups: true,
        ..Memo::default()
    };
    memo.names(a, b) == Ordering::Equal
}

/// The pairs of nodes found equal during one comparison.
#[derive(Default)]
struct Memo {
    equal: BTreeSet<(usize, usize)>,
    /// Whether the groups of the links are compared after their keys.
    with_groups: bool,
}

impl Memo {
    fn names(&mut self, a: &Name, b: &Name) -> Ordering {
        if a.same_node(b) {
            return Ordering::Equal;
        }
        let pair = (a.address(), b.address());
        if self.equal.contains(&pair) {
            return Ordering::Equal;
        }
        let order = self.bodies(a.body(), b.body());
        if order == Ordering::Equal {
            self.equal.insert(pair);
        }
        order
    }

    fn bodies(&mut self, a: &NameBody, b: &NameBody) -> Ordering {
        use NameBody::*;
        match (a, b) {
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
            ) => self
                .optional(oa.as_ref(), ob.as_ref())
                .then(ka.value().cmp(&kb.value()))
                .then(na.cmp(nb)),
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
                let order = self.names(ca, cb).then(ra.value().cmp(&rb.value()));
                if order != Ordering::Equal {
                    return order;
                }
                self.lists(sa, sb)
            }
            (Edge { faces: a }, Edge { faces: b })
            | (Vertex { around: a }, Vertex { around: b })
            | (Merged { parts: a }, Merged { parts: b }) => self.lists(a, b),
            (Linked { base: ba, link: la }, Linked { base: bb, link: lb }) => {
                let order = self.names(ba, bb);
                if order != Ordering::Equal {
                    return order;
                }
                self.links(la, lb)
            }
            _ => a.kind().value().cmp(&b.kind().value()),
        }
    }

    fn optional(&mut self, a: Option<&Name>, b: Option<&Name>) -> Ordering {
        match (a, b) {
            (None, None) => Ordering::Equal,
            (None, Some(_)) => Ordering::Less,
            (Some(_), None) => Ordering::Greater,
            (Some(a), Some(b)) => self.names(a, b),
        }
    }

    fn lists(&mut self, a: &[Name], b: &[Name]) -> Ordering {
        for (x, y) in a.iter().zip(b) {
            let order = self.names(x, y);
            if order != Ordering::Equal {
                return order;
            }
        }
        a.len().cmp(&b.len())
    }

    fn links(&mut self, a: &Link, b: &Link) -> Ordering {
        let order = (a.kind() as u8).cmp(&(b.kind() as u8));
        if order != Ordering::Equal {
            return order;
        }
        let order = self.names(a.feature(), b.feature());
        if order != Ordering::Equal {
            return order;
        }
        let order = self.keys(a.key(), b.key());
        if order != Ordering::Equal || !self.with_groups {
            return order;
        }
        match (a.group(), b.group()) {
            (Some(a), Some(b)) if !Arc::ptr_eq(a, b) => self.groups(a, b),
            (a, b) => a.is_some().cmp(&b.is_some()),
        }
    }

    fn groups(&mut self, a: &SplitGroup, b: &SplitGroup) -> Ordering {
        let order = a.keys().len().cmp(&b.keys().len());
        if order != Ordering::Equal {
            return order;
        }
        for (x, y) in a.keys().iter().zip(b.keys()) {
            let order = self.keys(x, y);
            if order != Ordering::Equal {
                return order;
            }
        }
        let boxes = a.boxes().iter().zip(b.boxes());
        boxes.fold(Ordering::Equal, |order, (x, y)| order.then_with(|| x.total_cmp(y)))
    }

    fn keys(&mut self, a: &Key, b: &Key) -> Ordering {
        self.evidence(&a.evidence, &b.evidence)
            .then(a.rank.cmp(&b.rank))
            .then(a.ambiguous.cmp(&b.ambiguous))
    }

    fn evidence(&mut self, a: &Evidence, b: &Evidence) -> Ordering {
        match (a, b) {
            (Evidence::Stored(a), Evidence::Stored(b)) => a.cmp(b),
            (Evidence::Bounded(a), Evidence::Bounded(b)) => self.bounds(a, b),
            (Evidence::Around(a), Evidence::Around(b)) => self.lists(a, b),
            _ => a.kind().value().cmp(&b.kind().value()),
        }
    }

    fn bounds(&mut self, a: &[Bound], b: &[Bound]) -> Ordering {
        for (x, y) in a.iter().zip(b) {
            let order = self
                .names(&x.entity, &y.entity)
                .then((x.side as u8).cmp(&(y.side as u8)));
            if order != Ordering::Equal {
                return order;
            }
        }
        a.len().cmp(&b.len())
    }
}
