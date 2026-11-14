//! Exchange: reading the files of other systems into the kernel and writing the kernel's solids for them. It lies above
//! the operations, whose import builds the bodies, and below the features: a file gives bodies, not a history.
//!
//! Present are the reading of the solids of a STEP file ([`read_step`]): the exchange structure ([`Part21`]), its
//! entities mapped onto the geometry of the kernel and a boundary description, built by
//! `OperationsWorld::import_solids`; and the writing of solids of a world as a STEP file ([`write_step`]), exact where
//! the file has a form for the geometry and fitted where it has none, which the reader takes back.
#![cfg_attr(dylint_lib = "float_comparison", deny(float_comparison))]

mod kinks;
mod part21;
mod step;
mod step_write;
#[cfg(test)]
mod step_write_tests;

pub use part21::{Instance, Parameter, Part21, SyntaxError};
pub use pm_operations::ImportCell;
pub use step::{StepError, read_step};
pub use step_write::{STEP_SCHEMA, StepBody, StepHeader, StepWriteError, WrittenStep, write_step};
