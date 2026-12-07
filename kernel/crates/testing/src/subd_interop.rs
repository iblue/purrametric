//! Parts in which a Body made from a cage meets the other features of the kernel: the cages of the tests
//! ([`pebble_cage`], [`saddle_cage`], [`barrel_cage`]) and the part file of each case.
//!
//! A case is a part: a Subd feature with one of the cages, the features of the row of the table that is tested, and
//! the one feature the case asks something of, which stays the last one of the file whether it succeeds or fails. A
//! case builds its part the way the application does: the features are inserted into a part and regenerated one after
//! the other, and the references of a feature are made from the state the feature before it left.

mod cages;
mod cases;
mod placement_cases;
mod scene;
mod sheet_cases;
mod sketch_cases;

pub use cages::{barrel_cage, pebble_cage, saddle_cage};

/// The names of the cases of the interoperation tests, in the order of the table of the cases.
pub fn interop_cases() -> Vec<&'static str> {
    cases::all().into_iter().map(|(name, _)| name).collect()
}

/// The part file of the interoperation case `name`; none for a name that is no case. Besides the cases of the part tests
/// it writes those that have none: the cases of Thicken, whose side Faces the check of a part test for folds does not
/// finish on, and the cases the kernel gets wrong.
///
/// # Parameters
/// - `name`: the name of a case, `interop/<feature>/<what is done>`.
///
/// # Returns
/// The file of the part, as the kernel saves it.
///
/// # Cost
/// The regeneration of the features of the case.
///
/// # Examples
/// ```
/// use pm_testing::interop_part_file;
///
/// assert!(interop_part_file("interop/no-such-case").is_none());
/// ```
pub fn interop_part_file(name: &str) -> Option<String> {
    cases::all()
        .into_iter()
        .chain(sheet_cases::THICKEN.iter().copied())
        .chain(cases::KERNEL_BUGS.iter().copied())
        .find(|(case, _)| *case == name)
        .map(|(_, build)| build().file())
}
