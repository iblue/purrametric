//! Exchange: reading the files of other systems into the kernel. It lies above the operations, whose import builds
//! the bodies, and below the features: a file gives bodies, not a history.
//!
//! Present is the reading of the solids of a STEP file ([`read_step`]): the exchange structure ([`Part21`]), its
//! entities mapped onto the geometry of the kernel and a boundary description, built by
//! `OperationsWorld::import_solids`. Writing files joins with its first use.
#![cfg_attr(dylint_lib = "float_comparison", deny(float_comparison))]

mod kinks;
mod part21;
mod step;

pub use part21::{Instance, Parameter, Part21, SyntaxError};
pub use pm_operations::ImportCell;
pub use step::{StepError, read_step};
