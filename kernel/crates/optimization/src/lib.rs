//! Minimum-compliance design of a single solid under one static load case.
//!
//! The grid and its material groups are shared by the structural solve, shape restrictions,
//! the boundary cage and the fields on its surface. Dimensions are mm, N and kg.
#![cfg_attr(dylint_lib = "float_comparison", deny(float_comparison))]

mod density;
mod element;
mod elements;
pub use elements::{Elements, Section, Side};
mod grid;
mod guides;
mod printing;
pub use guides::{Guides, Mark};
mod design;
mod domain;
mod field;
mod interfaces;
mod masks;
mod shared;
mod solve;
mod structure;
mod surface;
pub use field::{Fields, Sample};
pub use solve::{Job, Progress, Report, Solution, Stage};
mod model;

pub use model::*;

#[cfg(test)]
mod tests;
