//! The names of the session on the wire: the one place where a name of the kernel becomes a [`NameId`] and a
//! [`NameNode`], where a `NameId` of a request becomes a name again, and where names in their wire form, held by a UI
//! across the end of a session, get the numbers of the new session (see [`NameTable::resync`]).
//!
//! A name gets its number the first time a reply refers to it, and its node travels in that reply; the numbers of its
//! embedded names are given first, so a node only refers to numbers the UI has, or receives in the same reply. A
//! number is never given twice, so "numbered" and "sent" are the same: the table numbers a name only while it builds
//! a reply.

use std::cmp::Ordering;
use std::collections::{BTreeMap, BTreeSet};

use pm_arena::PersistentMap;
use pm_naming::{Bound, Evidence, Key, Link, LinkKind, NO_RANK, Name, NameBody as KernelBody, RegionSide, Token};
use pm_numerics::compare_exact;
use pm_protocol::name::{EvidenceView, LinkView, NameBody};
use pm_protocol::{NameId, NameNode};

use crate::errors::Refusal;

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

    /// The numbers in this session of names in their wire form, e.g. those a UI held in a session that ended: `nodes`
    /// hold every name of `names` and every name they embed, by the numbers of the session that sent them, in any
    /// order. A name this session has not numbered gets the next number, and its node goes with the reply, as for
    /// [`NameTable::id`]; equality decides as everywhere in the kernel (split groups do not count).
    ///
    /// # Errors
    /// [`Refusal::BadRequest`] if the nodes are no names (see the reading of a node), and nothing is numbered then.
    ///
    /// # Cost
    /// O(nodes) to read them, each once; one lookup per name.
    pub fn resync(&mut self, nodes: &[NameNode], names: &[NameId]) -> Result<Vec<NameId>, Refusal> {
        let mut wire = WireNames {
            bodies: nodes.iter().map(|n| (n.id, &n.body)).collect(),
            read: BTreeMap::new(),
            open: BTreeSet::new(),
        };
        let read = wire.names(names)?;
        Ok(read.iter().map(|name| self.id(name)).collect())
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
                let feature = self.id(link.feature());
                let evidence = self.evidence(&link.key().evidence);
                NameBody::Linked {
                    base,
                    link: LinkView {
                        kind: link.kind().name().to_string(),
                        feature,
                        evidence,
                        rank: (!link.key().is_trusted()).then_some(link.key().rank),
                        ambiguous: link.key().ambiguous,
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

/// The stored value of a side.
fn side_value(side: RegionSide) -> u8 {
    side as u8
}

/// The side with this stored value (see [`side_value`]).
fn side_of_value(value: f64) -> Option<RegionSide> {
    [RegionSide::Left, RegionSide::Right].into_iter().find(|&s| {
        compare_exact(
            f64::from(side_value(s)),
            value,
            "stored values of the wire are small integers, exact in f64; a side is its value or none",
        ) == Ordering::Equal
    })
}

/// The names of the wire form of names, by their numbers in the session that sent them; reads each once.
struct WireNames<'a> {
    bodies: BTreeMap<NameId, &'a NameBody>,
    read: BTreeMap<NameId, Name>,
    /// The names being read, to refuse a cycle instead of recursing for ever.
    open: BTreeSet<NameId>,
}

impl WireNames<'_> {
    /// The name `id`, read from its node and those it embeds.
    ///
    /// # Errors
    /// [`Refusal::BadRequest`] if a node is missing, the nodes refer in a cycle, or a node holds an unknown token,
    /// kind of link or evidence, a side or number out of range, or a set of the wrong size.
    fn name(&mut self, id: NameId) -> Result<Name, Refusal> {
        if let Some(name) = self.read.get(&id) {
            return Ok(name.clone());
        }
        let body = *self
            .bodies
            .get(&id)
            .ok_or_else(|| Refusal::BadRequest(format!("the name {id:?} has no node")))?;
        if !self.open.insert(id) {
            return Err(Refusal::BadRequest(format!("the name {id:?} embeds itself")));
        }
        let name = self.body(body)?;
        self.open.remove(&id);
        self.read.insert(id, name.clone());
        Ok(name)
    }

    /// The names of several numbers, in their order.
    fn names(&mut self, ids: &[NameId]) -> Result<Vec<Name>, Refusal> {
        ids.iter().map(|&id| self.name(id)).collect()
    }

    /// The name of a node: the reverse of [`NameTable::id`]'s wire form.
    fn body(&mut self, body: &NameBody) -> Result<Name, Refusal> {
        let token =
            |name: &str| Token::named(name).ok_or_else(|| Refusal::BadRequest(format!("no token is named {name}")));
        Ok(match body {
            NameBody::Numbered { owner, kind, number } => {
                let owner = owner.map(|o| self.name(o)).transpose()?;
                Name::numbered(owner, token(kind)?, *number)
            }
            NameBody::Created { creator, role, sources } => {
                Name::created(self.name(*creator)?, token(role)?, self.names(sources)?)
            }
            NameBody::Edge { faces } => Name::try_edge(self.names(faces)?)?,
            NameBody::Vertex { around } => Name::try_vertex(self.names(around)?)?,
            NameBody::Merged { parts } => Name::try_merged(self.names(parts)?)?,
            NameBody::Linked { base, link } => {
                let kind = LinkKind::named(&link.kind)
                    .ok_or_else(|| Refusal::BadRequest(format!("no link is a {}", link.kind)))?;
                let evidence = self.evidence(&link.evidence)?;
                Name::linked(
                    self.name(*base)?,
                    Link::new(
                        kind,
                        self.name(link.feature)?,
                        Key {
                            evidence,
                            rank: link.rank.unwrap_or(NO_RANK),
                            ambiguous: link.ambiguous,
                        },
                        None,
                    ),
                )
            }
        })
    }

    /// The evidence of its wire form: the reverse of [`NameTable::evidence`].
    fn evidence(&mut self, view: &EvidenceView) -> Result<Evidence, Refusal> {
        match view.kind.as_str() {
            "Stored" => view
                .numbers
                .iter()
                .map(|&n| u32_of(n).ok_or_else(|| Refusal::BadRequest(format!("{n} is no stored number"))))
                .collect::<Result<Vec<u32>, Refusal>>()
                .map(Evidence::Stored),
            "Bounded" => {
                if view.names.len() != view.numbers.len() {
                    return Err(Refusal::BadRequest("bounds without a side each".to_string()));
                }
                let entities = self.names(&view.names)?;
                let bounds = entities
                    .into_iter()
                    .zip(&view.numbers)
                    .map(|(entity, &side)| {
                        let side =
                            side_of_value(side).ok_or_else(|| Refusal::BadRequest(format!("{side} is no side")))?;
                        Ok(Bound { entity, side })
                    })
                    .collect::<Result<Vec<Bound>, Refusal>>()?;
                Ok(Evidence::bounded(bounds))
            }
            "Around" => Ok(Evidence::around(self.names(&view.names)?)),
            other => Err(Refusal::BadRequest(format!("no evidence is {other}"))),
        }
    }
}

/// A number of a wire form as `u32`, if it is one: the conversion saturates at the ends of `u32` and drops a
/// fraction, so it gives the number back exactly where the number is a `u32`.
fn u32_of(value: f64) -> Option<u32> {
    let whole = value as u32;
    (compare_exact(
        f64::from(whole),
        value,
        "a number of the wire against the integer it converts to, which is exact in f64: equal exactly where the \
         number is that integer",
    ) == Ordering::Equal)
        .then_some(whole)
}

#[cfg(test)]
mod tests {
    use pm_naming::{Bound, Key, Link, NAME_AROUND_LIMIT, Token};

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
            Link::new(
                LinkKind::Twin,
                sketch(),
                Key {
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
                None,
            ),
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
        assert_eq!(link.evidence.numbers, vec![1.0, 2.0], "the sides, the rank apart");
        assert_eq!(link.rank, Some(3));
    }

    /// A region of the sketch bounded by lines 1 and 2, ranked `rank`, and a stored piece: names of every kind of
    /// link and evidence.
    fn linked(rank: u32) -> Vec<Name> {
        let region = Name::linked(
            Name::created(sketch(), Token::Region, Vec::new()),
            Link::new(
                LinkKind::Twin,
                sketch(),
                Key {
                    evidence: Evidence::bounded(vec![
                        Bound {
                            entity: line(1),
                            side: RegionSide::Left,
                        },
                        Bound {
                            entity: line(2),
                            side: RegionSide::Right,
                        },
                    ]),
                    rank,
                    ambiguous: false,
                },
                None,
            ),
        );
        let extrude = Name::numbered(None, Token::Extrude, 1);
        let side = Name::created(extrude.clone(), Token::Side, vec![line(1)]);
        let piece = Name::linked(
            side.clone(),
            Link::new(
                LinkKind::Piece,
                extrude.clone(),
                Key {
                    evidence: Evidence::Stored(vec![2, 7]),
                    rank: NO_RANK,
                    ambiguous: false,
                },
                None,
            ),
        );
        let top = Name::created(extrude, Token::End, vec![region.clone()]);
        let edge = Name::edge(vec![side, top.clone()]);
        let vertex = Name::vertex(vec![edge.clone(), Name::merged(vec![top.clone(), piece.clone()])]);
        vec![region, piece, edge, vertex]
    }

    #[test]
    fn names_held_by_another_session_get_the_numbers_of_this_one() {
        let mut before = NameTable::new();
        let names = linked(2);
        let old: Vec<NameId> = names.iter().map(|n| before.id(n)).collect();
        let nodes = before.take_fresh();
        // A session that numbered other names first: the same names get other numbers.
        let mut after = NameTable::new();
        after.id(&line(9));
        let new = after.resync(&nodes, &old).expect("the nodes are names");
        assert_eq!(new.len(), names.len());
        for (name, id) in names.iter().zip(&new) {
            assert_eq!(after.name(*id), Some(name), "{}", name.to_text());
        }
        assert_ne!(new, old);
        // The rank is part of the identity: the region ranked otherwise is another name.
        let mut ranked = NameTable::new();
        let other = ranked.id(&linked(3)[0]);
        let same = ranked.resync(&nodes, &old[..1]).expect("the nodes are names");
        assert_ne!(same[0], other);
    }

    #[test]
    fn nodes_that_are_no_names_are_refused() {
        let mut table = NameTable::new();
        let id = |n: u32| NameId(n);
        let node = |n: u32, body: NameBody| NameNode { id: id(n), body };
        let numbered = |kind: &str| NameBody::Numbered {
            owner: None,
            kind: kind.to_string(),
            number: 1,
        };
        let refused = |table: &mut NameTable, nodes: &[NameNode], names: &[NameId]| {
            matches!(table.resync(nodes, names), Err(Refusal::BadRequest(_)))
        };
        assert!(refused(&mut table, &[], &[id(1)]), "a missing node");
        assert!(
            refused(&mut table, &[node(1, numbered("NoToken"))], &[id(1)]),
            "an unknown token"
        );
        let cycle = node(1, NameBody::Edge { faces: vec![id(1)] });
        assert!(refused(&mut table, &[cycle], &[id(1)]), "a name that embeds itself");
        let three = node(
            2,
            NameBody::Edge {
                faces: vec![id(1), id(1), id(1)],
            },
        );
        assert!(
            refused(&mut table, &[node(1, numbered("Extrude")), three], &[id(2)]),
            "an edge of three faces"
        );
        let merged = node(
            2,
            NameBody::Merged {
                parts: vec![id(1), id(1)],
            },
        );
        assert!(
            refused(&mut table, &[node(1, numbered("Extrude")), merged], &[id(2)]),
            "one part merged"
        );
        let empty = node(2, NameBody::Vertex { around: vec![] });
        assert!(
            refused(&mut table, &[node(1, numbered("Extrude")), empty], &[id(2)]),
            "a vertex with nothing around it"
        );
        assert!(table.take_fresh().is_empty(), "nothing is numbered on a refusal");
    }

    #[test]
    fn a_merged_part_that_is_merged_itself_contributes_its_parts() {
        let mut table = NameTable::new();
        let id = |n: u32| NameId(n);
        let numbered = |n: u32| NameNode {
            id: id(n),
            body: NameBody::Numbered {
                owner: None,
                kind: "Extrude".to_string(),
                number: n,
            },
        };
        let merged = |n: u32, parts: Vec<NameId>| NameNode {
            id: id(n),
            body: NameBody::Merged { parts },
        };
        let nodes = [
            numbered(1),
            numbered(2),
            numbered(3),
            merged(4, vec![id(1), id(2)]),
            merged(5, vec![id(4), id(3)]),
        ];
        let read = table.resync(&nodes, &[id(5)]).expect("the nodes are names");
        let extrude = |n: u32| Name::numbered(None, Token::Extrude, n);
        let flat = Name::merged(vec![extrude(1), extrude(2), extrude(3)]);
        assert_eq!(table.name(read[0]), Some(&flat));
    }

    #[test]
    fn a_neighbourhood_from_the_wire_is_normalised_as_everywhere() {
        let mut table = NameTable::new();
        let extrude = |n: u32| Name::numbered(None, Token::Extrude, n);
        let count = u32::try_from(NAME_AROUND_LIMIT).expect("the limit is small") + 2;
        let mut nodes: Vec<NameNode> = (1..=count)
            .map(|n| NameNode {
                id: NameId(n),
                body: NameBody::Numbered {
                    owner: None,
                    kind: "Extrude".to_string(),
                    number: n,
                },
            })
            .collect();
        let feature = NameId(count + 1);
        nodes.push(NameNode {
            id: feature,
            body: NameBody::Numbered {
                owner: None,
                kind: "Sketch".to_string(),
                number: 1,
            },
        });
        // Descending, with the first name twice and more names than the limit allows.
        let mut around: Vec<NameId> = (1..=count).rev().map(NameId).collect();
        around.push(NameId(1));
        let linked = NameId(count + 2);
        nodes.push(NameNode {
            id: linked,
            body: NameBody::Linked {
                base: NameId(1),
                link: LinkView {
                    kind: "Twin".to_string(),
                    feature,
                    evidence: EvidenceView {
                        kind: "Around".to_string(),
                        names: around,
                        numbers: Vec::new(),
                    },
                    rank: None,
                    ambiguous: false,
                },
            },
        });
        let read = table.resync(&nodes, &[linked]).expect("the nodes are names");
        let expected = Name::linked(
            extrude(1),
            Link::new(
                LinkKind::Twin,
                sketch(),
                Key {
                    evidence: Evidence::around((1..=count).map(extrude).collect()),
                    rank: NO_RANK,
                    ambiguous: false,
                },
                None,
            ),
        );
        assert_eq!(table.name(read[0]), Some(&expected));
    }
}
