//! Persistent containers with versions that share their unchanged parts: the [`Arena`], which stores every object of
//! one kind under an ID, and the [`PersistentMap`]; the [`History`] of an edited value, whose states share; and the
//! [`SmallList`], a short list that lives inside the object that owns it.
//!
//! Requirements they meet:
//!
//! - **The input of a feature is never changed.** Every feature works on a clone of the world, so every feature starts
//!   with a clone, and cloning is O(1).
//! - **The kernel keeps the history**: a version per feature. With 300 features and 20,000 faces full copies would be
//!   6.4 GB; shared versions cost 88 MB.
//! - **An ID is never assigned twice**, not even in different versions of the same family, so that an ID of one
//!   version never silently points at a wrong object in another.
//! - **Versions are shared between threads without locks**, and what only a discarded version used is freed when it is
//!   dropped, without a garbage collector or an explicit call.
//! - **Iterating all objects is almost as fast as over an array.**

#![cfg_attr(dylint_lib = "float_comparison", deny(float_comparison))]

mod arena;
mod cow;
mod history;
mod id;
mod map;
mod small;

pub use arena::{Arena, ArenaChange, BRANCH_BITS, BRANCH_WIDTH, ID_REBUILD_THRESHOLD, LEAF_BITS, LEAF_WIDTH};
pub use history::{HISTORY_DEPTH, History};
pub use id::Id;
pub use map::{MAP_BITS, PersistentMap};
pub use small::SmallList;

#[cfg(test)]
mod arena_tests;
