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

#![cfg_attr(dylint_lib = "float_comparison", deny(float_comparison))]

mod group;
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

/// Most names in an `Evidence::Around`. A face borders about 5 others on average (5 edges per face), so most keys are
/// complete; the limit bounds keys of faces with many holes and of bodies. Depends on the typical number of
/// neighbours.
pub const NAME_AROUND_LIMIT: usize = 8;

/// Most roots of a name. Typical merges have 2 to 3 parts, so an edge between two merged faces has up to 9 roots with
/// the unchanged one. Bounds the index for faces of very many parts.
pub const NAME_ROOT_LIMIT: usize = 16;

/// Margin of the Jaccard similarity within which members count as equally good in matching, as a fraction 1/n of n
/// = this number: similarities are fractions of counts and are compared as such, without rounding.
///
/// A face borders about four to five others, so a neighbourhood holds about four names that are not common to the whole
/// group; one name more or less in such a neighbourhood, e.g. a neighbour that was split or merged since, changes the
/// similarity by about a quarter. A difference of up to one such name does not tell which member is meant, and the
/// location decides; a difference of more than one name does. Depends on the typical size of a neighbourhood, at most
/// [`NAME_AROUND_LIMIT`]: smaller neighbourhoods would need a larger margin.
pub const NAME_MATCH_MARGIN_PARTS: usize = 4;

/// Largest distance of the boxes of two members, normalized to the extent of their groups, at which a piece still
/// counts as the same: a quarter of the extent of the group.
///
/// A dimension that moves a piece by more than a quarter of the extent of its group changes the arrangement of the
/// pieces a user sees; then the location no longer says which piece was meant, and matching fails visibly instead of
/// guessing. Depends on nothing else: the distance is normalized, so the value holds for
/// groups of every size.
pub const NAME_ANCHOR_MAX: f64 = 0.25;

/// Largest ratio of the smallest to the second smallest normalized distance in matching: the nearest piece must be at
/// least twice as close as the second nearest.
///
/// With a smaller lead, two pieces lie almost equally close, and a small change of a dimension could swap which of
/// them is nearer; such a coincidence must not decide a reference silently, so matching fails visibly. A factor of
/// two keeps the decision stable while a change moves each distance by less than a quarter of the second smallest.
/// Depends only on the normalized distances, not on the size of the group.
pub const NAME_ANCHOR_RATIO: f64 = 0.5;
