//! Exchange: reading the files of other systems into the kernel and writing the kernel's solids for them. It lies above
//! the operations, whose import builds the bodies, and below the features: a file gives bodies, not a history.
//!
//! Present are the reading of the solids of a STEP file ([`read_step`]): the exchange structure ([`Part21`]), its
//! entities mapped onto the geometry of the kernel and a boundary description, built by
//! `OperationsWorld::import_bodies`; the writing of solids of a world as a STEP file ([`write_step`]), exact where
//! the file has a form for the geometry and fitted where it has none, which the reader takes back; and the writing of
//! solids as an STL file of triangles ([`write_stl`]), closed and within a stated deviation, and the reading of such a
//! file ([`read_stl`]).
#![cfg_attr(dylint_lib = "float_comparison", deny(float_comparison))]

mod kinks;
mod part21;
mod step;
mod step_write;
#[cfg(test)]
mod step_write_tests;
mod stl;
#[cfg(test)]
mod stl_tests;

pub use part21::{Instance, Parameter, Part21, SyntaxError};
pub use pm_operations::ImportCell;
pub use step::{StepError, read_step};
pub use step_write::{STEP_SCHEMA, StepHeader, StepWriteError, WrittenStep, write_step};
pub use stl::{
    ASCII_FACET_MAX_BYTES, STL_HEADER, StlAccuracy, StlDeviation, StlFormat, StlOptions, StlReadError, StlSolid,
    StlWriteError, WrittenStl, read_stl, write_stl,
};

use pm_topology::BodyId;

/// The name of the system that writes the files, as a literal for the texts built from it at compile time.
macro_rules! originating_system {
    () => {
        "purrametric"
    };
}
pub(crate) use originating_system;

/// The system that writes the files, as their headers name it.
pub(crate) const ORIGINATING_SYSTEM: &str = originating_system!();

/// A body to write, with the name the file gives it.
#[derive(Clone, Copy, Debug)]
pub struct ExchangeBody<'n> {
    /// The body.
    pub body: BodyId,
    /// The name, e.g. as the user sees the body.
    pub name: &'n str,
}
