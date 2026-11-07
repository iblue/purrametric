//! Cosmetic threads: data for drawings, export and manufacturing, not geometry. A thread is a concept of its own and
//! not part of a hole, so that every feature that makes threaded faces (today the hole) reports them the same way
//! ([`State::threads`]), and an application asks the state for its threads without knowing which feature made them.
//!
//! The feature that makes a thread leaves a [`ThreadEntry`] in its state, as a construction plane leaves its entry,
//! and the states after it carry the entry on: the thread, the role of the faces it lies on and, per hole, where it
//! starts on the axis. A suppressed feature or one behind the rollback marker leaves none.
//!
//! Decision: the faces of a thread follow from the names of the faces, not from an attribute of the topology. An
//! attribute would have to be carried by every later operation, and the topology would get a concept of manufacturing;
//! the names survive a later feature that splits or merges the face. Only the axis and the start, which no face holds,
//! are kept with the entry.

use std::cmp::Ordering;

use pm_geometry::{Circle, Frame, Line, Surface};
use pm_naming::{Name, NameBody, Token};
use pm_numerics::{
    Comparison, LINEAR_RESOLUTION, Vec3, compare_exact, compare_with_tolerance, larger_exact, smaller_exact,
};
use pm_topology::{FaceId, FaceRef};

use crate::error::{HoleMeasure, ParameterError};
use crate::state::State;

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

/// A thread a feature made, as the states after it carry it ([`State::threads`]).
///
/// Invariant: `placements` is not empty, and every placement names the sources of faces the feature created in the
/// role `role`. Established by the feature that pushes the entry (the hole, one placement per instance it bored).
///
/// # Cost
/// The thread, two names and per placement its sources, an axis and a direction: about 100 bytes plus 50 per hole,
/// shared by the states after the feature.
#[derive(Clone, Debug, PartialEq)]
pub struct ThreadEntry {
    /// The feature that made the thread, e.g. Hole 1.
    pub feature: Name,
    /// The role in which the feature created the faces that carry the thread, e.g. `Bore`.
    pub role: Token,
    /// The thread.
    pub thread: Thread,
    /// Where the thread lies, one placement per hole.
    pub placements: Vec<ThreadPlacement>,
}

/// Where a thread lies on one hole: its axis and the faces of that hole.
///
/// Invariant: `axis` has a unit direction and `radial` is a unit vector perpendicular to it, within
/// [`pm_numerics::ANGULAR_RESOLUTION`]. Established by the feature that makes the thread.
#[derive(Clone, Debug, PartialEq)]
pub struct ThreadPlacement {
    /// The sources of the names of the faces of this hole that carry the thread, e.g. the points of the sketch it
    /// stands on.
    pub sources: Vec<Name>,
    /// The axis of the hole, from its start into the hole: a [`ThreadExtent::Depth`] is measured from its origin.
    pub axis: Line,
    /// A direction perpendicular to the axis, where the outlines of the thread begin.
    pub radial: Vec3,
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

impl ThreadEntry {
    /// The faces of `state` that carry the thread: every face whose name, or one of its parts if it was merged, the
    /// feature created in the role of the entry, so that the pieces of a face a later feature split and a face merged
    /// with another keep the thread. Ascending by ID; empty if a later feature removed all of them.
    ///
    /// # Cost
    /// O(faces of the bodies × roots of their names).
    pub fn faces(&self, state: &State) -> Vec<FaceId> {
        let mut faces: Vec<FaceId> = state
            .bodies()
            .iter()
            .flat_map(|&b| state.world().body(b).faces())
            .filter(|f| f.name().roots().iter().any(|root| self.made(root, None)))
            .map(|f| f.id())
            .collect();
        faces.sort_unstable();
        faces.dedup();
        faces
    }

    /// The outlines of the thread in `state`, as a drawing shows a cosmetic thread: per hole a circle of the major
    /// diameter around the axis where the thread begins on the faces of the hole and one where it ends. The thread
    /// runs along the faces of its hole that lie on a cylinder about the axis, from the nearest of them to the start
    /// to the farthest, or with [`ThreadExtent::Depth`] at most that far from the start. A hole whose faces are gone,
    /// or whose thread is shorter than [`LINEAR_RESOLUTION`] on them, has none. Circles in the order of the
    /// placements, the beginning before the end.
    ///
    /// Decision: the span comes from the faces in `state`, not from the hole as it was made, so that a later
    /// feature that cuts the bore shortens the outlines with it, and a hole through all ends them where the bore
    /// leaves the material, not at the far end of its tool.
    ///
    /// # Cost
    /// O(faces of the bodies × roots of their names) per placement, and O(lanes) per face of the hole.
    pub fn outlines(&self, state: &State) -> Vec<Circle> {
        let world = state.world();
        let mut circles = Vec::new();
        for placement in &self.placements {
            let along = state
                .bodies()
                .iter()
                .flat_map(|&b| world.body(b).faces())
                .filter(|f| {
                    f.name()
                        .roots()
                        .iter()
                        .any(|root| self.made(root, Some(&placement.sources)))
                })
                .filter_map(|f| axial_extent(f, &placement.axis));
            let Some((begin, end)) = along.reduce(|(a0, a1), (b0, b1)| {
                (
                    smaller_exact(
                        a0,
                        b0,
                        "the nearest end of faces along one axis: of two equal within noise either serves",
                    ),
                    larger_exact(
                        a1,
                        b1,
                        "the farthest end of faces along one axis: of two equal within noise either serves",
                    ),
                )
            }) else {
                continue;
            };
            let end = match self.thread.extent {
                ThreadExtent::Full => end,
                ThreadExtent::Depth(depth) => smaller_exact(
                    end,
                    depth,
                    "the end of the faces or the depth of the thread along the axis: of two equal within noise either serves",
                ),
            };
            match compare_with_tolerance(end, begin, LINEAR_RESOLUTION) {
                Comparison::Greater => {}
                Comparison::Within | Comparison::Less => continue,
            }
            let direction = placement.axis.direction();
            let radius = self.thread.major_diameter / 2.0;
            for t in [begin, end] {
                let frame = Frame::from_axes(
                    placement.axis.origin() + direction * t,
                    placement.radial,
                    direction.cross(placement.radial),
                    direction,
                );
                circles.push(Circle::new(frame, radius));
            }
        }
        circles
    }

    /// Whether `root`, a root of the name of a face, is a face the feature created in the role of the entry, from
    /// `sources` if given.
    fn made(&self, root: &Name, sources: Option<&[Name]>) -> bool {
        match root.body() {
            NameBody::Created {
                creator,
                role,
                sources: of,
            } => *creator == self.feature && *role == self.role && sources.is_none_or(|s| s == of.as_slice()),
            _ => false,
        }
    }
}

/// From where to where `face` reaches along `axis`, as parameters of the axis, if it lies on a cylinder: the range of
/// its lanes along the axis of the cylinder, carried over to `axis`. None on another surface.
///
/// # Preconditions
/// The cylinder is about `axis`, whose direction is a unit vector (a face the thread lies on).
fn axial_extent(face: FaceRef<'_>, axis: &Line) -> Option<(f64, f64)> {
    let Surface::Cylinder(cylinder) = face.surface() else {
        return None;
    };
    let frame = cylinder.frame();
    let box2 = face.lanes().map(|lane| lane.uv_box()).reduce(|a, b| a.union(&b))?;
    let offset = (frame.origin() - axis.origin()).dot(axis.direction());
    let rate = frame.z().dot(axis.direction());
    let (a, b) = (offset + rate * box2.min.y, offset + rate * box2.max.y);
    Some((
        smaller_exact(
            a,
            b,
            "the two ends of one face along the axis, ordered: equal within noise only on a face of no length",
        ),
        larger_exact(
            a,
            b,
            "the two ends of one face along the axis, ordered: equal within noise only on a face of no length",
        ),
    ))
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
