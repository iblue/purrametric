//! Cosmetic threads: data for drawings, export and manufacturing, not geometry. A thread is a concept of its own and
//! not part of a hole, so that every feature that makes threaded faces (today the hole) reports them the same way
//! ([`crate::Feature::threads`]), and an application asks the part for its threads without knowing which feature made
//! them.
//!
//! Decision: the faces of a thread follow from the names of the faces, not from an attribute of the topology. An
//! attribute would have to be carried by every later operation, and the topology would get a concept of manufacturing;
//! the names survive a later feature that splits or merges the face.

use std::cmp::Ordering;

use pm_numerics::compare_exact;
use pm_topology::FaceId;

use crate::error::{HoleMeasure, ParameterError};

/// A cosmetic thread on cylindrical faces.
///
/// Invariant: none beyond its fields; [`Thread::check`] says whether they are valid, and the feature that holds the
/// thread asks when it regenerates.
#[derive(Clone, Debug, PartialEq)]
pub struct Thread {
    /// The major diameter, in mm: the outer diameter of the thread, above the bore of a tapped hole.
    pub major_diameter: f64,
    /// The pitch, in mm: the distance between two turns.
    pub pitch: f64,
    /// How far the thread runs.
    pub extent: ThreadExtent,
    /// Which standard thread it is, if it was chosen from a table.
    pub designation: Option<ThreadDesignation>,
}

/// How far a thread runs along its faces.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum ThreadExtent {
    /// Over the whole length of its faces.
    Full,
    /// This far from the start of the hole, in mm.
    Depth(f64),
}

/// Which standard thread a thread is: codes of the tables, never text for a user.
#[derive(Clone, Debug, PartialEq)]
pub struct ThreadDesignation {
    /// The standard of the table.
    pub standard: ThreadStandard,
    /// The size as its standard writes it, e.g. `M4` (ISO) or `#8`, `1/4` (ANSI): a code of the table, which an
    /// application shows as it is, as a drawing writes it.
    pub size: String,
    /// The share of the depth of the thread that a screw engages, e.g. 0.75; none if the table names none.
    pub engagement: Option<f64>,
}

/// The standards of thread tables.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum ThreadStandard {
    /// ISO metric threads.
    Iso,
    /// ANSI unified inch threads.
    Ansi,
}

/// A thread and the faces of a state that carry it ([`crate::Feature::threads`]).
#[derive(Clone, Debug, PartialEq)]
pub struct ThreadedFaces {
    /// The thread.
    pub thread: Thread,
    /// The faces, ascending by ID.
    pub faces: Vec<FaceId>,
}

impl Thread {
    /// Whether the numbers of the thread are valid for itself, whatever hole holds it: the major diameter, the pitch
    /// and a depth above 0.
    ///
    /// # Errors
    /// [`ParameterError::HoleMeasureNotPositive`] with [`HoleMeasure::ThreadDiameter`], [`HoleMeasure::ThreadPitch`]
    /// or [`HoleMeasure::ThreadDepth`], for the first of them that is not above 0 or not a number.
    ///
    /// # Examples
    /// ```
    /// use pm_features::{Thread, ThreadExtent};
    ///
    /// let m4 = Thread { major_diameter: 4.0, pitch: 0.7, extent: ThreadExtent::Full, designation: None };
    /// assert_eq!(m4.check(), Ok(()));
    /// let flat = Thread { pitch: 0.0, ..m4 };
    /// assert!(flat.check().is_err());
    /// ```
    pub fn check(&self) -> Result<(), ParameterError> {
        positive(HoleMeasure::ThreadDiameter, self.major_diameter)?;
        positive(HoleMeasure::ThreadPitch, self.pitch)?;
        match self.extent {
            ThreadExtent::Full => Ok(()),
            ThreadExtent::Depth(depth) => positive(HoleMeasure::ThreadDepth, depth),
        }
    }
}

/// `Ok` if `value` of the measure is above 0, otherwise [`ParameterError::HoleMeasureNotPositive`] (also for NaN).
pub(crate) fn positive(measure: HoleMeasure, value: f64) -> Result<(), ParameterError> {
    let above = !value.is_nan()
        && compare_exact(
            value,
            0.0,
            "a measure as the user gave it, checked against the rule of the parameter: a measure of 0 makes nothing",
        ) == Ordering::Greater;
    if above {
        Ok(())
    } else {
        Err(ParameterError::HoleMeasureNotPositive { measure, value })
    }
}
