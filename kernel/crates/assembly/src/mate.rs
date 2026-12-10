//! The mates of an assembly: relations between elements of two occurrences that the solve of the assembly keeps, each
//! a kind with its references and parameters, the alignment of the directions it relates, the side of a signed
//! distance or a tangency, limits on its measure, and the checks of its parameters.

use pm_features::{BaseAxis, BasePlane};
use pm_naming::{Name, NameBody, Token};
use std::cmp::Ordering;
use std::f64::consts::PI;

use pm_numerics::compare_exact;

use crate::occurrence::{OccurrencePath, OccurrenceReference};
use crate::pose::Pose;

/// A base object of a definition or of the assembly: a base plane, a base axis or the origin.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BaseGeometry {
    /// A base plane.
    Plane(BasePlane),
    /// A base axis.
    Axis(BaseAxis),
    /// The origin.
    Origin,
}

/// What a mate refers to.
///
/// Invariant: an object in an occurrence (`On`) has a reference unless the mate is a lock, which relates the
/// occurrences as a whole. Established by [`Mate::check`].
#[derive(Clone, Debug, PartialEq)]
pub enum MateReference {
    /// A base object of the assembly the mate belongs to.
    Assembly(BaseGeometry),
    /// A base object of the definition of an occurrence.
    Base {
        /// The occurrence, from the assembly the mate belongs to.
        path: OccurrencePath,
        /// The base object.
        base: BaseGeometry,
    },
    /// An object of an occurrence, or the occurrence as a whole.
    On(OccurrenceReference),
}

impl MateReference {
    /// The occurrence the reference lies in; none for a base object of the assembly.
    pub fn path(&self) -> Option<&OccurrencePath> {
        match self {
            MateReference::Assembly(_) => None,
            MateReference::Base { path, .. } => Some(path),
            MateReference::On(on) => Some(&on.path),
        }
    }
}

/// Whether two directions a mate relates point the same way or opposite ways.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Alignment {
    /// The same way.
    Aligned,
    /// Opposite ways.
    AntiAligned,
}

impl Alignment {
    /// +1 aligned, −1 anti-aligned: the factor of the second direction.
    pub fn sign(self) -> f64 {
        match self {
            Alignment::Aligned => 1.0,
            Alignment::AntiAligned => -1.0,
        }
    }

    /// The other alignment.
    pub fn flipped(self) -> Alignment {
        match self {
            Alignment::Aligned => Alignment::AntiAligned,
            Alignment::AntiAligned => Alignment::Aligned,
        }
    }
}

/// The side of a mate: the sign of a signed distance from a plane or a surface, by its normal; for a tangency of two
/// round elements, outside (`Positive`: their cores lie at the sum of their radii) or inside (at the difference).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Side {
    /// The positive side, outside.
    Positive,
    /// The negative side, inside.
    Negative,
}

impl Side {
    /// +1 positive, −1 negative.
    pub fn sign(self) -> f64 {
        match self {
            Side::Positive => 1.0,
            Side::Negative => -1.0,
        }
    }

    /// The other side.
    pub fn flipped(self) -> Side {
        match self {
            Side::Positive => Side::Negative,
            Side::Negative => Side::Positive,
        }
    }
}

/// The kind of a mate with its references, its parameters and what it holds from its creation.
#[derive(Clone, Debug, PartialEq)]
pub enum MateKind {
    /// The lower-dimensional element lies in the other; elements of the same dimension coincide.
    Coincident {
        /// The first reference.
        a: MateReference,
        /// The second reference.
        b: MateReference,
    },
    /// The centres coincide: axes, or centre points, or a centre point on an axis.
    Concentric {
        /// The first reference.
        a: MateReference,
        /// The second reference.
        b: MateReference,
    },
    /// The directions are parallel; a line lies parallel to a plane.
    Parallel {
        /// The first reference.
        a: MateReference,
        /// The second reference.
        b: MateReference,
    },
    /// The directions are perpendicular; a line lies along the normal of a plane.
    Perpendicular {
        /// The first reference.
        a: MateReference,
        /// The second reference.
        b: MateReference,
    },
    /// The surfaces touch.
    Tangent {
        /// The first reference.
        a: MateReference,
        /// The second reference.
        b: MateReference,
    },
    /// The elements (their cores) lie at a distance.
    Distance {
        /// The first reference.
        a: MateReference,
        /// The second reference.
        b: MateReference,
        /// The distance, ≥ 0, in mm.
        distance: f64,
    },
    /// The directions enclose an angle.
    Angle {
        /// The first reference.
        a: MateReference,
        /// The second reference.
        b: MateReference,
        /// The angle, in [0, π] rad.
        angle: f64,
    },
    /// The relative pose of the two occurrences stays the one stored when the mate was created.
    Lock {
        /// The first occurrence, or an object in it.
        a: MateReference,
        /// The second occurrence, or an object in it.
        b: MateReference,
        /// The pose of the first occurrence in the coordinates of the second's definition, P_b⁻¹ ∘ P_a.
        relative: Pose,
    },
}

impl MateKind {
    /// The references in their order.
    pub fn references(&self) -> [&MateReference; 2] {
        match self {
            MateKind::Coincident { a, b }
            | MateKind::Concentric { a, b }
            | MateKind::Parallel { a, b }
            | MateKind::Perpendicular { a, b }
            | MateKind::Tangent { a, b }
            | MateKind::Distance { a, b, .. }
            | MateKind::Angle { a, b, .. }
            | MateKind::Lock { a, b, .. } => [a, b],
        }
    }

    /// The references, to change.
    pub fn references_mut(&mut self) -> [&mut MateReference; 2] {
        match self {
            MateKind::Coincident { a, b }
            | MateKind::Concentric { a, b }
            | MateKind::Parallel { a, b }
            | MateKind::Perpendicular { a, b }
            | MateKind::Tangent { a, b }
            | MateKind::Distance { a, b, .. }
            | MateKind::Angle { a, b, .. }
            | MateKind::Lock { a, b, .. } => [a, b],
        }
    }

    /// The alignment of the kind where the directions at creation favour neither: anti-aligned for two planar faces
    /// (`faces`) of a coincident, distance or tangent mate, which then touch face to face; aligned otherwise.
    pub fn default_alignment(&self, faces: bool) -> Alignment {
        match self {
            MateKind::Coincident { .. } | MateKind::Distance { .. } | MateKind::Tangent { .. } if faces => {
                Alignment::AntiAligned
            }
            _ => Alignment::Aligned,
        }
    }

    /// The name of the kind, without its data: what an error names.
    pub fn code(&self) -> MateCode {
        match self {
            MateKind::Coincident { .. } => MateCode::Coincident,
            MateKind::Concentric { .. } => MateCode::Concentric,
            MateKind::Parallel { .. } => MateCode::Parallel,
            MateKind::Perpendicular { .. } => MateCode::Perpendicular,
            MateKind::Tangent { .. } => MateCode::Tangent,
            MateKind::Distance { .. } => MateCode::Distance,
            MateKind::Angle { .. } => MateCode::Angle,
            MateKind::Lock { .. } => MateCode::Lock,
        }
    }
}

/// The kind of a mate without its data.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum MateCode {
    /// [`MateKind::Coincident`].
    Coincident,
    /// [`MateKind::Concentric`].
    Concentric,
    /// [`MateKind::Parallel`].
    Parallel,
    /// [`MateKind::Perpendicular`].
    Perpendicular,
    /// [`MateKind::Tangent`].
    Tangent,
    /// [`MateKind::Distance`].
    Distance,
    /// [`MateKind::Angle`].
    Angle,
    /// [`MateKind::Lock`].
    Lock,
}

impl MateCode {
    /// Every kind, in the order of the enum.
    pub const ALL: [MateCode; 8] = [
        MateCode::Coincident,
        MateCode::Concentric,
        MateCode::Parallel,
        MateCode::Perpendicular,
        MateCode::Tangent,
        MateCode::Distance,
        MateCode::Angle,
        MateCode::Lock,
    ];

    /// The kinds a new mate takes first where its pair supports them, in this order: the mates that put the two
    /// elements onto each other as far as their forms allow.
    pub const FIRST_CHOICES: [MateCode; 3] = [MateCode::Coincident, MateCode::Concentric, MateCode::Tangent];

    /// The kind of this code between `a` and `b`: a distance and an angle at 0, a lock's relative pose the identity
    /// (completed when the mate is added). Whether a pair of elements has equations for a kind does not depend on
    /// these values.
    pub fn kind(self, a: MateReference, b: MateReference) -> MateKind {
        match self {
            MateCode::Coincident => MateKind::Coincident { a, b },
            MateCode::Concentric => MateKind::Concentric { a, b },
            MateCode::Parallel => MateKind::Parallel { a, b },
            MateCode::Perpendicular => MateKind::Perpendicular { a, b },
            MateCode::Tangent => MateKind::Tangent { a, b },
            MateCode::Distance => MateKind::Distance { a, b, distance: 0.0 },
            MateCode::Angle => MateKind::Angle { a, b, angle: 0.0 },
            MateCode::Lock => MateKind::Lock {
                a,
                b,
                relative: Pose::IDENTITY,
            },
        }
    }
}

/// The kinds of mates a pair of references supports.
///
/// Invariant: `kinds` is not empty, in the order of [`MateCode::ALL`], and holds `first`. Established by
/// [`crate::AssemblyDocument::mate_kinds`].
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct MateKinds {
    /// The kinds whose case tables have equations for the pair.
    pub kinds: Vec<MateCode>,
    /// The kind a new mate of the pair takes: the first of [`MateCode::FIRST_CHOICES`] among `kinds`, else the first
    /// of `kinds`.
    pub first: MateCode,
}

/// Why the parameters of a mate are refused on add or edit.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum MateParameterError {
    /// A distance below 0 or not a finite number.
    DistanceNegative {
        /// The distance.
        value: f64,
    },
    /// An angle outside [0, π] or not a finite number.
    AngleOutOfRange {
        /// The angle.
        value: f64,
    },
    /// Limits whose minimum lies above their maximum, outside the range of the measure, or not finite.
    LimitsReversed {
        /// The minimum.
        min: f64,
        /// The maximum.
        max: f64,
    },
    /// A reference to an occurrence as a whole for a kind that relates objects, or the name of the mate is no name
    /// of a mate.
    Malformed,
}

/// A mate of an assembly.
///
/// Invariant: the name is `Mate n` without an owner; the parameters lie in their ranges; `alignment` is set where the
/// kind relates directions of its pair of elements, `side` where it has a signed distance or a tangency of two sides;
/// `limits` only on a distance or an angle, within the range of the measure, min ≤ max. Established by
/// [`Mate::check`], which the assembly calls on every mate it takes; alignment and side are completed for the pair
/// of elements when the mate is created ([`crate::AssemblyDocument::add_mate`]).
#[derive(Clone, Debug, PartialEq)]
pub struct Mate {
    /// `Mate n`: one token for every kind.
    pub name: Name,
    /// The kind with its references and parameters.
    pub kind: MateKind,
    /// Whether the directions it relates point the same way; none where it relates no two directions.
    pub alignment: Option<Alignment>,
    /// The side of a signed distance or a tangency; none where it has none.
    pub side: Option<Side>,
    /// The range its measure is kept in instead of its value: a distance in mm, an angle in rad.
    pub limits: Option<(f64, f64)>,
    /// Suppressed: not solved.
    pub suppressed: bool,
}

impl Mate {
    /// Checks the invariant that does not depend on the elements: the name, the parameters and the limits, and that
    /// only a lock refers to an occurrence as a whole.
    ///
    /// # Errors
    /// [`MateParameterError::DistanceNegative`], [`MateParameterError::AngleOutOfRange`],
    /// [`MateParameterError::LimitsReversed`] (limits on a kind that has none: with the values given),
    /// [`MateParameterError::Malformed`].
    ///
    /// # Examples
    /// ```
    /// use pm_assembly::{BaseGeometry, Mate, MateKind, MateParameterError, MateReference};
    /// use pm_features::BasePlane;
    /// use pm_naming::{Name, Token};
    ///
    /// let top = MateReference::Assembly(BaseGeometry::Plane(BasePlane::Top));
    /// let mut mate = Mate {
    ///     name: Name::numbered(None, Token::Mate, 1),
    ///     kind: MateKind::Distance { a: top.clone(), b: top, distance: -1.0 },
    ///     alignment: None,
    ///     side: None,
    ///     limits: None,
    ///     suppressed: false,
    /// };
    /// assert_eq!(mate.check(), Err(MateParameterError::DistanceNegative { value: -1.0 }));
    /// ```
    pub fn check(&self) -> Result<(), MateParameterError> {
        let NameBody::Numbered { owner, kind, .. } = self.name.body() else {
            return Err(MateParameterError::Malformed);
        };
        if owner.is_some() || *kind != Token::Mate {
            return Err(MateParameterError::Malformed);
        }
        let whole = |r: &MateReference| matches!(r, MateReference::On(on) if on.reference.is_none());
        if !matches!(self.kind, MateKind::Lock { .. }) && self.kind.references().into_iter().any(whole) {
            return Err(MateParameterError::Malformed);
        }
        let range = match self.kind {
            MateKind::Distance { distance, .. } => {
                if !within(distance, 0.0, f64::INFINITY) {
                    return Err(MateParameterError::DistanceNegative { value: distance });
                }
                Some((0.0, f64::INFINITY))
            }
            MateKind::Angle { angle, .. } => {
                if !within(angle, 0.0, PI) {
                    return Err(MateParameterError::AngleOutOfRange { value: angle });
                }
                Some((0.0, PI))
            }
            _ => None,
        };
        if let Some((min, max)) = self.limits {
            let fits = range.is_some_and(|(low, high)| {
                within(min, low, high)
                    && within(max, low, high)
                    && compare_exact(min, max, "the bounds of a limit as the user gave them") != Ordering::Greater
            });
            if !fits {
                return Err(MateParameterError::LimitsReversed { min, max });
            }
        }
        Ok(())
    }
}

/// True if `value` is a finite number in [`low`, `high`], as given.
fn within(value: f64, low: f64, high: f64) -> bool {
    value.is_finite()
        && compare_exact(
            value,
            low,
            "a parameter as the user gave it against the end of its range",
        ) != Ordering::Less
        && compare_exact(
            value,
            high,
            "a parameter as the user gave it against the end of its range",
        ) != Ordering::Greater
}
