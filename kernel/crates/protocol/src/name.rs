//! Names of the model on the wire.
//!
//! A name in the kernel is a pointer to an immutable node; nodes refer to other names and form a directed acyclic
//! graph. On the wire, the session numbers every node it sends with a [`NameId`] and sends each node once, as a
//! [`NameNode`] in the reply in which it first occurs. The UI keeps the nodes in a table: two objects have the same
//! name exactly when they have the same `NameId`, and the text of a name is built from its nodes with the UI's
//! translations of the tokens.
//!
//! A `NameId` is valid for the lifetime of the kernel's session. After the kernel restarts, the UI drops its table
//! and receives the names again.

use serde::{Deserialize, Serialize};
use ts_rs::TS;

/// The number of a name in the session.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize, TS)]
#[serde(transparent)]
#[ts(export)]
pub struct NameId(pub u32);

/// A node of a name, sent once per session.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct NameNode {
    /// The name this node is.
    pub id: NameId,
    /// What the node consists of.
    pub body: NameBody,
}

/// The kinds of name nodes, as in the kernel's naming. Tokens are the identifiers of the kernel's `Token` enum (for
/// example `"Extrude"`, `"Side"`), which the UI translates.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(tag = "type", rename_all = "camelCase", rename_all_fields = "camelCase")]
#[ts(export)]
pub enum NameBody {
    /// A numbered object, e.g. a feature (`Extrude 1`) or an entity of a sketch (`Sketch 1 / Line 4`).
    Numbered {
        /// The name the number is counted within, e.g. the sketch of an entity; none for a feature.
        owner: Option<NameId>,
        /// The kind of object.
        kind: String,
        /// The number within the kind.
        number: u32,
    },
    /// An object created by a feature in a role, from sources, e.g. `Extrude 1 · Side(Sketch 1 / Line 4)`.
    Created {
        /// The feature that created it.
        creator: NameId,
        /// The role of the object in the feature.
        role: String,
        /// The objects it was created from, as a set.
        sources: Vec<NameId>,
    },
    /// An edge named by the faces it lies between.
    Edge {
        /// The faces.
        faces: Vec<NameId>,
    },
    /// A vertex named by the objects around it.
    Vertex {
        /// The objects around it.
        around: Vec<NameId>,
    },
    /// An object merged from several.
    Merged {
        /// The merged objects.
        parts: Vec<NameId>,
    },
    /// A name extended by a link that tells apart objects of the same base name.
    Linked {
        /// The name that is extended.
        base: NameId,
        /// The link.
        link: LinkView,
    },
}

/// A link of a name: why two objects of the same base name differ.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct LinkView {
    /// The kind of the link, an identifier of the kernel's link kinds.
    pub kind: String,
    /// The feature that added the link.
    pub feature: NameId,
    /// The evidence that tells the object apart.
    pub evidence: EvidenceView,
    /// The rank by location among the members with equal evidence, from 1; none if the evidence tells the member
    /// apart.
    pub rank: Option<u32>,
    /// The evidence does not tell the object apart reliably; a reference to it could not be resolved again.
    pub ambiguous: bool,
}

/// The evidence of a link, as data the UI can show: a kind and the names and numbers it consists of.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct EvidenceView {
    /// The kind of evidence, an identifier of the kernel's evidence kinds.
    pub kind: String,
    /// The names the evidence refers to, in the kernel's order.
    pub names: Vec<NameId>,
    /// The numbers of the evidence, in the kernel's order.
    pub numbers: Vec<f64>,
}
