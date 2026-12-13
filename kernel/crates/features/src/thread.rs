//! Cosmetic threads: data for drawings, export and manufacturing, not geometry. A thread is a concept of its own and
//! not part of a hole, so that every feature that makes threaded faces (today the hole) reports them the same way
//! ([`State::threads`]), and an application asks the state for its threads without knowing which feature made them.
//!
//! The feature that makes a thread leaves a [`ThreadEntry`] in its state, as a construction plane leaves its entry,
//! and the states after it carry the entry on: the thread, the role of the faces it lies on and, per hole, where it
//! starts on the axis. A suppressed feature or one behind the rollback marker leaves none.
//!
//! The faces of a thread follow from the names of the faces, not from an attribute of the topology, so they survive a
//! later feature that splits or merges a face. Only the axis and the start, which no face holds, are kept with the
//! entry.

use std::cmp::Ordering;

use pm_geometry::Line;
use pm_naming::{Name, Relation, Token};
use pm_numerics::{Transform, Vec3, compare_exact};
use pm_topology::{BodyId, FaceId};

use crate::copies::Creator;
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
/// Invariant: `placements` is not empty, and every placement names the sources of faces `creator` named in the role
/// `role`. Established by the feature that pushes the entry (the hole, one placement per instance it bored; a copy of
/// the hole made by a pattern or a mirror names its faces as the copy).
///
/// # Cost
/// The thread, two names and per placement its sources, an axis and a direction: about 100 bytes plus 80 per hole,
/// shared by the states after the feature.
#[derive(Clone, Debug, PartialEq)]
pub struct ThreadEntry {
    /// How the feature that made the thread named its faces: e.g. Hole 1, or Hole 1 as a copy made by a pattern; its
    /// owner is the feature the thread belongs to ([`Creator::owner`]).
    pub creator: Creator,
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
    /// A direction perpendicular to the axis: the x axis of the sketch of the hole, where its turns are counted from.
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

impl ThreadPlacement {
    /// The placement moved by `motion`, a similarity (a rigid motion, a reflection, a scaling): its axis and its
    /// radial direction, the directions turned by its orthogonal part ([`Transform::apply_direction`]), the same
    /// sources (the copy of the hole is named after them by the creator of its entry).
    pub fn moved(&self, motion: &Transform) -> ThreadPlacement {
        ThreadPlacement {
            sources: self.sources.clone(),
            axis: Line::new(
                motion.apply_point(self.axis.origin()),
                motion.apply_direction(self.axis.direction()),
            ),
            radial: motion.apply_direction(self.radial),
        }
    }
}

impl ThreadEntry {
    /// The faces of `state` that carry the thread: every face whose root, or one of its parts if it was merged, the
    /// feature created in the role of the entry, so that the pieces of a face a later feature split and a face merged
    /// with another keep the thread. Ascending by ID; empty if a later feature removed all of them.
    ///
    /// # Cost
    /// O(faces of the bodies × parts of their roots).
    pub fn faces(&self, state: &State) -> Vec<FaceId> {
        let mut faces: Vec<FaceId> = state
            .bodies()
            .iter()
            .flat_map(|&b| state.world().body(b).faces())
            .filter(|f| f.name().root().parts().iter().any(|part| self.made(part)))
            .map(|f| f.id())
            .collect();
        faces.sort_unstable();
        faces.dedup();
        faces
    }

    /// The holes of the thread in `state`: per placement the faces of its hole that carry the thread, ascending by ID,
    /// in the order of the placements; a hole whose faces a later feature removed has none. A face belongs to the hole
    /// if the name the feature gives the faces of that hole, its role from the sources of the placement, relates to the
    /// name of the face ([`Name::relate`] not `Disjoint`): a piece of such a face, a face merged with one, and one
    /// whose sources were merged since (e.g. a point projected from an edge between merged faces) belong to it.
    ///
    /// # Cost
    /// Per placement and face of the bodies the query of the name of the hole against the keys of the face
    /// ([`pm_naming::KeyQuery::admits_name`]); a relation for each face it admits.
    pub fn holes<'e>(&'e self, state: &State) -> Vec<(&'e ThreadPlacement, Vec<FaceId>)> {
        let world = state.world();
        self.placements
            .iter()
            .map(|placement| {
                let bore = self.creator.created(self.role, placement.sources.clone());
                let query = bore.query();
                let mut faces: Vec<FaceId> = state
                    .bodies()
                    .iter()
                    .flat_map(|&b| world.body(b).faces())
                    .filter(|f| {
                        let name = f.name();
                        query.admits_name(name) && bore.relate(name, state).relation != Relation::Disjoint
                    })
                    .map(|f| f.id())
                    .collect();
                faces.sort_unstable();
                faces.dedup();
                (placement, faces)
            })
            .collect()
    }

    /// This thread after the bodies `bodies` of `state` moved by `motion` (a rigid motion or a reflection) with their
    /// names: the placement of every hole whose faces ([`ThreadEntry::holes`]) all lie on those bodies moved
    /// ([`ThreadPlacement::moved`]), every other placement as it is. A hole with faces also on a body that stays keeps
    /// its placement: a thread has one axis per hole. None if no placement moves.
    ///
    /// # Cost
    /// That of [`ThreadEntry::holes`], plus O(bodies) per face.
    pub(crate) fn moved_with(&self, state: &State, bodies: &[BodyId], motion: &Transform) -> Option<ThreadEntry> {
        let world = state.world();
        let mut moved = false;
        let placements = self
            .holes(state)
            .into_iter()
            .map(|(placement, faces)| {
                let on_bodies = !faces.is_empty() && faces.iter().all(|&f| bodies.contains(&world.face(f).body().id()));
                moved |= on_bodies;
                if on_bodies {
                    placement.moved(motion)
                } else {
                    placement.clone()
                }
            })
            .collect();
        moved.then(|| ThreadEntry {
            placements,
            ..self.clone()
        })
    }

    /// This thread on a copy of its holes moved by `motion` (a rigid motion or a reflection): named by `creator`, the
    /// creator of the entry as the copy names it ([`Creator::copied`]), every placement moved
    /// ([`ThreadPlacement::moved`]).
    ///
    /// # Cost
    /// A clone of the thread and a placement per hole.
    pub(crate) fn copied(&self, creator: Creator, motion: &Transform) -> ThreadEntry {
        ThreadEntry {
            creator,
            role: self.role,
            thread: self.thread.clone(),
            placements: self.placements.iter().map(|p| p.moved(motion)).collect(),
        }
    }

    /// Whether `root`, a root of the name of a face, is a face the feature created in the role of the entry.
    fn made(&self, root: &Name) -> bool {
        self.creator.made(root, self.role)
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
