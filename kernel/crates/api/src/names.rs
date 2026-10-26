//! The names of the session on the wire: the one place where a name of the kernel becomes a [`NameId`] and a
//! [`NameNode`], and where a `NameId` of a request becomes a name again.
//!
//! A name gets its number the first time a reply refers to it, and its node travels in that reply; the numbers of its
//! embedded names are given first, so a node only refers to numbers the UI has, or receives in the same reply. A
//! number is never given twice, so "numbered" and "sent" are the same: the table numbers a name only while it builds
//! a reply.

use pm_arena::PersistentMap;
use pm_naming::{Evidence, LinkKind, Name, NameBody as KernelBody, RegionSide};
use pm_protocol::name::{EvidenceView, LinkView, NameBody};
use pm_protocol::{NameId, NameNode};

/// The first number of a name. 0 stays free, so that a number read from memory filled with zeros names nothing.
pub const FIRST_NAME_ID: u32 = 1;

/// The names of a session and their numbers.
///
/// Invariants: `ids` and `names` are inverse to each other; every number is below `next`; the node of every number
/// was sent in a reply, or is in `fresh` and goes with the reply being built. Established by [`NameTable::new`] and
/// kept by [`NameTable::id`].
///
/// # Cost
/// Two maps of O(1) clone (they share their unchanged nodes, so a session can work on a clone per request); per name
/// two entries of a hash trie, about 100 bytes. Looking up a name costs its hash and one comparison.
#[derive(Clone, Debug)]
pub struct NameTable {
    ids: PersistentMap<Name, NameId>,
    names: PersistentMap<NameId, Name>,
    next: u32,
    fresh: Vec<NameNode>,
}

impl Default for NameTable {
    fn default() -> NameTable {
        NameTable::new()
    }
}

impl NameTable {
    /// An empty table.
    pub fn new() -> NameTable {
        NameTable {
            ids: PersistentMap::new(),
            names: PersistentMap::new(),
            next: FIRST_NAME_ID,
            fresh: Vec::new(),
        }
    }

    /// The number of a name; a name without one gets the next number, and its node (after those of its embedded
    /// names) goes with the reply being built.
    ///
    /// # Preconditions
    /// Fewer than `u32::MAX` names were numbered; a session never comes close.
    ///
    /// # Cost
    /// One lookup; for a new name one node per embedded name that is new as well.
    pub fn id(&mut self, name: &Name) -> NameId {
        if let Some(&id) = self.ids.get(name) {
            return id;
        }
        let body = self.body(name);
        let id = NameId(self.next);
        self.next = self
            .next
            .checked_add(1)
            .expect("a session numbers fewer than u32::MAX names");
        self.ids.set(name.clone(), id);
        self.names.set(id, name.clone());
        self.fresh.push(NameNode { id, body });
        id
    }

    /// The numbers of several names, in their order.
    pub fn ids(&mut self, names: &[Name]) -> Vec<NameId> {
        names.iter().map(|n| self.id(n)).collect()
    }

    /// The name with this number, if the session gave it.
    ///
    /// # Cost
    /// One lookup.
    pub fn name(&self, id: NameId) -> Option<&Name> {
        self.names.get(&id)
    }

    /// The nodes numbered since the last call, in the order they were numbered: for the reply being built.
    pub fn take_fresh(&mut self) -> Vec<NameNode> {
        std::mem::take(&mut self.fresh)
    }

    /// The wire form of the node of `name`, numbering its embedded names.
    fn body(&mut self, name: &Name) -> NameBody {
        match name.body() {
            KernelBody::Numbered { owner, kind, number } => NameBody::Numbered {
                owner: owner.as_ref().map(|o| self.id(o)),
                kind: kind.name().to_string(),
                number: *number,
            },
            KernelBody::Created { creator, role, sources } => NameBody::Created {
                creator: self.id(creator),
                role: role.name().to_string(),
                sources: self.ids(sources),
            },
            KernelBody::Edge { faces } => NameBody::Edge { faces: self.ids(faces) },
            KernelBody::Vertex { around } => NameBody::Vertex {
                around: self.ids(around),
            },
            KernelBody::Merged { parts } => NameBody::Merged { parts: self.ids(parts) },
            KernelBody::Linked { base, link } => {
                let base = self.id(base);
                let feature = self.id(&link.feature);
                let mut evidence = self.evidence(&link.key.evidence);
                if !link.key.is_trusted() {
                    evidence.numbers.push(f64::from(link.key.rank));
                }
                NameBody::Linked {
                    base,
                    link: LinkView {
                        kind: link_kind(link.kind).to_string(),
                        feature,
                        evidence,
                        ambiguous: link.key.ambiguous,
                    },
                }
            }
        }
    }

    /// The wire form of evidence: `Stored` its numbers; `Bounded` the entities and, per entity in the same order,
    /// the side of the region as the stored value of [`RegionSide`] (left 1, right 2); `Around` the names.
    fn evidence(&mut self, evidence: &Evidence) -> EvidenceView {
        match evidence {
            Evidence::Stored(numbers) => EvidenceView {
                kind: "Stored".to_string(),
                names: Vec::new(),
                numbers: numbers.iter().map(|&n| f64::from(n)).collect(),
            },
            Evidence::Bounded(bounds) => EvidenceView {
                kind: "Bounded".to_string(),
                names: bounds.iter().map(|b| self.id(&b.entity)).collect(),
                numbers: bounds.iter().map(|b| f64::from(side_value(b.side))).collect(),
            },
            Evidence::Around(names) => EvidenceView {
                kind: "Around".to_string(),
                names: self.ids(names),
                numbers: Vec::new(),
            },
        }
    }
}

/// The identifier of a kind of link, which the UI translates.
fn link_kind(kind: LinkKind) -> &'static str {
    match kind {
        LinkKind::Piece => "Piece",
        LinkKind::Twin => "Twin",
    }
}

/// The stored value of a side.
fn side_value(side: RegionSide) -> u8 {
    side as u8
}

#[cfg(test)]
mod tests {
    use pm_naming::{Bound, Key, Link, Token};

    use super::*;

    fn sketch() -> Name {
        Name::numbered(None, Token::Sketch, 1)
    }

    fn line(n: u32) -> Name {
        Name::numbered(Some(sketch()), Token::Line, n)
    }

    #[test]
    fn a_name_is_numbered_once_after_its_embedded_names() {
        let mut table = NameTable::new();
        let id = table.id(&line(4));
        let nodes = table.take_fresh();
        assert_eq!(nodes.len(), 2);
        assert_eq!(
            nodes[0].body,
            NameBody::Numbered {
                owner: None,
                kind: "Sketch".to_string(),
                number: 1
            }
        );
        assert_eq!(nodes[1].id, id);
        assert_eq!(
            nodes[1].body,
            NameBody::Numbered {
                owner: Some(nodes[0].id),
                kind: "Line".to_string(),
                number: 4
            }
        );
        assert_eq!(table.id(&line(4)), id);
        assert!(table.take_fresh().is_empty());
        assert_eq!(table.name(id), Some(&line(4)));
        assert_eq!(table.name(NameId(0)), None);
        assert_eq!(nodes[0].id, NameId(FIRST_NAME_ID));
    }

    #[test]
    fn a_link_carries_its_evidence_and_rank() {
        let mut table = NameTable::new();
        let region = Name::linked(
            Name::created(sketch(), Token::Region, Vec::new()),
            Link {
                kind: LinkKind::Twin,
                feature: sketch(),
                key: Key {
                    evidence: Evidence::bounded(vec![
                        Bound {
                            entity: line(2),
                            side: RegionSide::Right,
                        },
                        Bound {
                            entity: line(1),
                            side: RegionSide::Left,
                        },
                    ]),
                    rank: 3,
                    ambiguous: true,
                },
                group: None,
            },
        );
        let id = table.id(&region);
        let nodes = table.take_fresh();
        let node = nodes.iter().find(|n| n.id == id).expect("the region's node");
        let NameBody::Linked { link, .. } = &node.body else {
            panic!("a linked name")
        };
        assert_eq!(link.kind, "Twin");
        assert!(link.ambiguous);
        assert_eq!(link.evidence.kind, "Bounded");
        let lines: Vec<NameId> = [line(1), line(2)].iter().map(|l| table.id(l)).collect();
        assert_eq!(link.evidence.names, lines);
        assert_eq!(link.evidence.numbers, vec![1.0, 2.0, 3.0]);
    }
}
