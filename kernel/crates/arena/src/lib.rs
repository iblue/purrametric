//! Persistent containers with versions that share their unchanged parts: the [`Arena`], which stores every object of
//! one kind under an ID, and the [`PersistentMap`].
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
//!
//! Rejected: a full copy per version (60 times the memory of the history); an `Arc` per object (a version copies n
//! pointers and objects scatter in memory); flat blocks (a version copies n / block size pointers); a pool with
//! indices (needs its own mark-and-sweep and synchronized appending); changing in place with an undo log (faster and
//! smaller, but a world would no longer be a value: the input of a feature would change, versions could not be shared
//! without locks, and a bug could not be reproduced on an unchanged input); a counter per version (two versions of the
//! same base would assign the same ID); `u64` IDs against exhaustion (11 % more memory of the topology, for good).

#![cfg_attr(dylint_lib = "float_comparison", deny(float_comparison))]

mod arena;
mod cow;
mod id;
mod map;

pub use arena::{Arena, ArenaChange, BRANCH_BITS, BRANCH_WIDTH, ID_REBUILD_THRESHOLD, LEAF_BITS, LEAF_WIDTH};
pub use id::Id;
pub use map::{MAP_BITS, PersistentMap};

#[cfg(test)]
mod arena_tests;
