//! Names: the identity of bodies, faces, edges, vertices, sketches, sketch objects and regions, derived from how they
//! were created, and the algorithms that work only on names (order, relation, matching).
//!
//! A name consists of a **stem** and **links**. The stem says what the object is: who created it, in which role, from
//! what. A link says which of several: when several objects with the same name arise in a feature (e.g. because a
//! face is split), each gets a link with the feature and a key that tells it from the others.
//!
//! ```text
//! Extrude 1 · End(R)                               the cap of Extrude 1, R the region of Sketch 1 it was extruded from
//! Extrude 1 · End(R) ‹Extrude 2: Piece, Rank 1›    one of the two pieces after Extrude 2 split the cap
//! ```
//!
//! Resolving a reference compares its name with the names of the objects that have the same root (the name without
//! any link) and yields a [`Relation`] per object. Where the keys differ because something changed further up in the
//! model, matching compares the group of back then with the group of today, by neighbourhood first, then by location,
//! each with safety margins; whatever cannot be assigned clearly is `Unclear`.
//!
//! References ([`Reference`]) are data here: the kind and the name of an object; resolving them belongs to the
//! features.
//!
//! This crate lies below topology, sketch and features, which all use it, and knows none of them. Its order
//! ([`Name::cmp`]) is std's [`Ordering`], re-exported here.

mod group;
mod hash;
mod link;
mod name;
mod order;
mod reference;
mod relation;
mod token;

pub use std::cmp::Ordering;

pub use group::{Choice, Correspondence, SplitGroup};
pub use link::{Bound, Evidence, Key, Link, LinkKind, RegionSide};
pub use name::{Name, NameBody, NameError, NameNode};
pub use reference::{EntityKind, Reference};
pub use relation::{Locator, Related, Relation};
pub use token::{NameCounters, TOKEN_INVALID, TOKEN_SLOTS, Token};

/// First number of features, entities, pieces in a sketch and ranks. Matches what a user sees (Line 1) and leaves 0
/// free for [`NO_RANK`].
pub const FIRST_NUMBER: u32 = 1;

/// `Key::rank` when the neighbourhood distinguishes the group. Smaller than every rank.
pub const NO_RANK: u32 = 0;

/// Width of the hash of a name node. With 10⁶ roots in an index, 64 bits give an expected 10¹² / 2⁶⁵ ≈ 3·10⁻⁸ pairs
/// with equal hashes, so practically no needless structural comparisons; 32 bits would give about a hundred. More
/// than 64 bits bring nothing and cost memory in every node.
pub const NAME_HASH_BITS: u32 = u64::BITS;

/// Most names in an `Evidence::Around`. A face borders about 5 others on average (5 edges per face), so most keys are
/// complete; the limit bounds keys of faces with many holes and of bodies. Depends on the typical number of
/// neighbours.
pub const NAME_AROUND_LIMIT: usize = 8;

/// Most roots of a name. Typical merges have 2 to 3 parts, so an edge between two merged faces has up to 9 roots with
/// the unchanged one. Bounds the index for faces of very many parts.
pub const NAME_ROOT_LIMIT: usize = 16;

/// Margin of the Jaccard similarity within which members count as equally good in matching. With four names in a
/// neighbourhood, one name more or less changes the similarity by about a quarter; smaller differences do not decide,
/// the location does. Depends on [`NAME_AROUND_LIMIT`]. Provisional, to be checked on real models.
pub const NAME_MATCH_MARGIN: f64 = 0.25;

/// Largest normalized distance of boxes at which a piece still counts as the same: a quarter of the extent of the
/// group. A piece that moved farther is not one a user still sees as the same. Provisional.
pub const NAME_ANCHOR_MAX: f64 = 0.25;

/// Largest ratio of the smallest to the second smallest distance in matching: the nearest piece must be at least
/// twice as close as the second nearest, otherwise a coincidence of dimensions decides. Provisional.
pub const NAME_ANCHOR_RATIO: f64 = 0.5;
