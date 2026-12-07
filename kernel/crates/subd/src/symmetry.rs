//! The symmetry of a component of a cage: it is stored as its fundamental domain and its group, and the whole component
//! is the union of the images of the domain.
//!
//! Establishing the symmetry and keeping it after every operation are one construction, the fold: the component is cut
//! at the bounding planes of the domain, what lies outside is deleted, and what lies on a bounding plane is put exactly
//! onto it. The reverse is the expansion: the domain and its images under every element of the group, welded where they
//! share a vertex on a bounding plane.
//!
//! **What an operation moves, it moves in the domain, and the images follow from the fold.** Every operation has a
//! [`SymmetryClass`]. An operation that only moves vertices runs on the domain alone. One that builds and then moves
//! what it built by geometry given as a parameter (a fixed direction and a distance, a motion) runs its building part on
//! the expanded cage with nothing moved, and its moving part on the domain, as a move of what the building part left
//! selected. Every other operation runs on the expanded cage: the elements it names (by their sources in the domain and
//! the image the caller means) are carried into the frame of the first of them and, where they form a set, closed under
//! the group, and the geometric parameters are carried with them; it moves nothing by a parameter, so no image can
//! enter the domain. The result is folded.
//!
//! **The two copies of a vertex on the half-planes of a radial symmetry are one vertex of the whole cage.** Both stay on
//! their half-planes when moved, the copy on the first half-plane decides where both lie (a move of the second alone
//! places the first at its turn back), and they have the same tags.
//!
//! # How a symmetric component is named
//!
//! A [`Symmetry`] names its component by the number of its face with the smallest number (its anchor). Numbers are
//! never reused, so the anchor names the component for as long as the face exists; the fold gives every component it
//! returns the anchor of its own smallest face, so that deleting the anchor face, splitting the component or joining
//! two components leaves every symmetric component named.
//!
//! # How an element of the expanded cage is addressed
//!
//! An element of the expanded cage is a source element of the domain (its handle in the cage that holds the symmetry)
//! and the number of the group element that maps the source to it, its image: [`Expansion::source`] and
//! [`Expansion::image`] convert. An operation names source handles, and the caller says in a list parallel to
//! [`CageOp::elements`](crate::CageOp::elements) which image of each it means ([`Cage::apply_images`]). The first image
//! of every element is 0, the source itself; a cage without symmetry has no other.

pub(crate) mod expand;
pub(crate) mod fold;
mod group;
pub(crate) mod manage;
mod run;
mod transport;

pub use expand::Expansion;
pub(crate) use group::signed_distance;
pub use group::{Group, PLANE_ROUNDING_UNITS, Site, SymmetryKind};
pub use manage::{ClearSymmetryParameters, MirrorSymmetryParameters, RadialSymmetryParameters};
pub use transport::SymmetryClass;

use crate::cage::Cage;
use crate::error::CageError;

/// The most planes of a mirror symmetry: three mutually perpendicular planes divide space into eight domains, and a
/// fourth plane cannot be perpendicular to all of them.
pub const MIRROR_PLANES_MAX: usize = 3;

/// The fewest sectors of a radial symmetry: a turn by 2π / 1 is the identity and symmetrizes nothing.
pub const RADIAL_COUNT_MIN: u32 = 2;

/// The most sectors of a radial symmetry. The expanded cage has as many copies of the domain as there are sectors, so
/// the bound keeps a request from expanding a cage without limit; 64 sectors cover the finest rotational patterns a
/// cage models (gears, fans, turbine wheels) and a cage of 10⁴ faces expanded 64 times is 6.4 · 10⁵ faces.
pub const RADIAL_COUNT_MAX: u32 = 64;

/// The symmetry of one component of a cage.
///
/// Invariant: `kind` is valid ([`SymmetryKind`]). Whether `component` is the number of a face of the cage, the
/// domain lies inside its fundamental domain and the expanded cage is valid is an invariant of the cage
/// ([`Cage::check`](crate::Cage::check)); it is established by the fold ([`Cage::apply`](crate::Cage::apply)) and by
/// the tools Mirror Symmetry and Radial Symmetry.
///
/// # Cost
/// A few hundred bytes.
#[derive(Clone, Debug, PartialEq)]
pub struct Symmetry {
    component: u32,
    kind: SymmetryKind,
}

impl Symmetry {
    /// The symmetry of the component that has the face with this number.
    ///
    /// # Parameters
    /// - `component`: the number of the anchor face: the face of the component with the smallest number.
    /// - `kind`: the group and the domain.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::Frame;
    /// use pm_subd::{Symmetry, SymmetryKind};
    ///
    /// let kind = SymmetryKind::radial(Frame::WORLD, 3).expect("three sectors");
    /// assert_eq!(Symmetry::new(1, kind).component(), 1);
    /// ```
    pub fn new(component: u32, kind: SymmetryKind) -> Symmetry {
        Symmetry { component, kind }
    }

    /// The number of the anchor face of the component.
    pub fn component(&self) -> u32 {
        self.component
    }

    /// The group and the domain.
    pub fn kind(&self) -> &SymmetryKind {
        &self.kind
    }
}

impl Cage {
    /// The symmetries of the cage, in ascending order of the numbers of their anchor faces.
    ///
    /// # Examples
    /// ```
    /// use pm_subd::Cage;
    ///
    /// assert!(Cage::new().symmetries().is_empty());
    /// ```
    pub fn symmetries(&self) -> &[Symmetry] {
        &self.symmetries
    }

    /// The cage with these symmetries instead of its own. Used by the fold, which computes them.
    pub(crate) fn with_symmetries(mut self, symmetries: Vec<Symmetry>) -> Cage {
        self.symmetries = symmetries;
        self
    }

    /// Checks the symmetry invariant of every symmetric component: the anchor face exists and no two symmetries share a
    /// component, every vertex lies inside its fundamental domain, those within the linear resolution of a bounding
    /// plane or of the axis lie exactly on it, no face lies in a bounding plane, a vertex on the second half-plane of a
    /// radial symmetry is the exact turn of its partner, and the expanded cage is a valid cage.
    ///
    /// # Errors
    /// The first violation, in the order of the symmetries and, within one, of the checks above; the variants named
    /// by [`Invariant::Symmetry`](crate::Invariant::Symmetry).
    ///
    /// # Preconditions
    /// The cage meets the other invariants ([`Cage::check`](crate::Cage::check) calls this last).
    ///
    /// # Cost
    /// O(elements of the symmetric components · size of their groups): the expanded cage is built and checked.
    pub(crate) fn check_symmetries(&self) -> Result<(), CageError> {
        if self.symmetries.is_empty() {
            return Ok(());
        }
        self.expansion().map(|_| ())
    }
}
