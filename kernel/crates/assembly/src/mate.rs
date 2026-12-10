//! The mates of an assembly: relations between elements of occurrences that the solve of the assembly keeps, each
//! a kind with its references and parameters, the alignment of the directions it relates, the side of a signed
//! distance or a tangency, limits on its measure, and the checks of its parameters.

use pm_features::{BaseAxis, BasePlane};
use pm_naming::{Name, NameBody, Token};
use std::cmp::Ordering;
use std::f64::consts::PI;

use pm_numerics::{Comparison, NORMAL_ROUNDING, Vec3, compare_exact, compare_with_tolerance};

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
    /// B coincides with the mirror image of A in the plane.
    Symmetric {
        /// The first reference.
        a: MateReference,
        /// The second reference.
        b: MateReference,
        /// The plane of symmetry: a plane or a planar face of any occurrence, or a base plane.
        plane: MateReference,
    },
    /// The tab of A (one cylindrical face, or two planar faces A and A2) is centred in the groove between the planar
    /// faces B and B2.
    Width {
        /// The tab, or its first face.
        a: MateReference,
        /// The second face of a tab of two faces, in the occurrence of `a`.
        a2: Option<MateReference>,
        /// The first face of the groove.
        b: MateReference,
        /// The second face of the groove, in the occurrence of `b`.
        b2: MateReference,
    },
    /// The centre of A's profile lies on the normal through the centre of B's profile at the offset, the planes of
    /// the profiles parallel.
    ProfileCentre {
        /// The first profile: a planar face or a circular edge.
        a: MateReference,
        /// The second profile.
        b: MateReference,
        /// The offset along B's normal, in mm, of any sign.
        offset: f64,
    },
    /// A point of A lies on the path of B: a chain of edges or curves of one occurrence.
    Path {
        /// The point: a vertex, a point of a sketch or the centre of a circle.
        a: MateReference,
        /// The first piece of the path.
        b: MateReference,
        /// The further pieces of the path, in the occurrence of `b`.
        further: Vec<MateReference>,
        /// Where along the path the point is.
        along: Along,
    },
    /// The travels of A and B along their directions, each relative to its reference occurrence, relate by the
    /// ratio: Δs_B = ratio · Δs_A from the poses a solve starts from.
    LinearCoupler {
        /// The first direction: a line, an axis, the normal of a plane.
        a: MateReference,
        /// The second direction.
        b: MateReference,
        /// The occurrence A's travel is measured in (any reference in it); the assembly where none.
        a_reference: Option<MateReference>,
        /// The occurrence B's travel is measured in; the assembly where none.
        b_reference: Option<MateReference>,
        /// The ratio, not 0.
        ratio: f64,
    },
    /// A turns about B's axis, the axes concentric, and the planes A2 and B2 coincide; with limits, the angle between
    /// the stops A3 and B3 stays within them.
    Hinge {
        /// The axis of the first occurrence.
        a: MateReference,
        /// The axis of the second.
        b: MateReference,
        /// The plane of the first occurrence across the axis, in the occurrence of `a`.
        a2: MateReference,
        /// The plane of the second, in the occurrence of `b`.
        b2: MateReference,
        /// The planar faces or planes across the axis whose angle the limits hold, A3 in the occurrence of `a` and B3
        /// in that of `b`; none without limits.
        stops: Option<[MateReference; 2]>,
        /// The alignment of the planes; the mate's alignment is the axes'. Completed when the mate is created.
        planes: Option<Alignment>,
    },
    /// The pin A (an axis, a line or a point) stays in the slot between the axes of the end faces B and B2 of the
    /// slot, cylinders of equal radius with parallel axes in one occurrence.
    Slot {
        /// The pin.
        a: MateReference,
        /// The first end face of the slot.
        b: MateReference,
        /// The second end face, in the occurrence of `b`.
        b2: MateReference,
        /// Where along the slot the pin is, from B's axis.
        along: Along,
    },
    /// The follower A (a point, a sphere or a cylinder) touches the cam B: a chain of faces of one occurrence.
    Cam {
        /// The follower.
        a: MateReference,
        /// The first face of the cam.
        b: MateReference,
        /// The further faces of the cam, in the occurrence of `b`.
        further: Vec<MateReference>,
    },
    /// A turns `ratio` times as far as B about its axis, in the opposite sense about aligned axes, in the same with
    /// `reverse`: Δτ_A = ∓ratio · Δτ_B from the poses a solve starts from.
    Gear {
        /// The axis of the first wheel.
        a: MateReference,
        /// The axis of the second.
        b: MateReference,
        /// How many times A turns per turn of B, > 0.
        ratio: f64,
        /// Both turn the same way.
        reverse: bool,
    },
    /// The rack B travels along its direction by `per_revolution` per turn of the pinion A about its axis by the right
    /// hand, the other way with `reverse`.
    RackPinion {
        /// The axis of the pinion.
        a: MateReference,
        /// The direction of the rack: a line or an axis.
        b: MateReference,
        /// The travel of the rack per revolution of the pinion, in mm, > 0: the circumference of its pitch circle.
        per_revolution: f64,
        /// The rack travels the other way.
        reverse: bool,
    },
    /// A travels along B's axis relative to B by `pitch` per turn about it by the right hand (a right-hand thread),
    /// the other way with `reverse` (a left-hand thread).
    Screw {
        /// The axis of the screw.
        a: MateReference,
        /// The axis of the nut.
        b: MateReference,
        /// The travel per revolution, in mm, > 0.
        pitch: f64,
        /// A left-hand thread.
        reverse: bool,
    },
    /// The pins of a cross, one fixed across each shaft, stay perpendicular: a universal joint.
    UniversalJoint {
        /// The first shaft: an axis.
        a: MateReference,
        /// The second shaft.
        b: MateReference,
        /// The pins of the cross, unit vectors: across A's shaft in the coordinates of A's occurrence's definition,
        /// across B's in B's. Completed when the mate is created.
        pins: [Vec3; 2],
    },
}

/// Where along its path or slot the point of a path or a slot mate is.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Along {
    /// Anywhere: the point slides along the path or the slot, between the ends of an open path and of the slot.
    Free,
    /// At this length from the start of the path or from the first end of the slot, in mm, ≥ 0.
    Distance(f64),
    /// At this share of the length of the path or the slot from its start, in [0, 1]: ½ centres a pin in its slot.
    Share(f64),
}

impl MateKind {
    /// The references in the order of the roles of the kind: a, b, then the kind's further roles (the plane of a
    /// symmetric mate; the second faces of a width; the further pieces of a path; the reference occurrences of a
    /// linear coupler; the planes and the stops of a hinge; the second end of a slot; the further faces of a cam).
    ///
    /// # Cost
    /// One allocation.
    pub fn references(&self) -> Vec<&MateReference> {
        match self {
            MateKind::Coincident { a, b }
            | MateKind::Concentric { a, b }
            | MateKind::Parallel { a, b }
            | MateKind::Perpendicular { a, b }
            | MateKind::Tangent { a, b }
            | MateKind::Distance { a, b, .. }
            | MateKind::Angle { a, b, .. }
            | MateKind::Lock { a, b, .. }
            | MateKind::ProfileCentre { a, b, .. }
            | MateKind::Gear { a, b, .. }
            | MateKind::RackPinion { a, b, .. }
            | MateKind::Screw { a, b, .. }
            | MateKind::UniversalJoint { a, b, .. } => vec![a, b],
            MateKind::Hinge {
                a, b, a2, b2, stops, ..
            } => [a, b, a2, b2].into_iter().chain(stops.iter().flatten()).collect(),
            MateKind::Slot { a, b, b2, .. } => vec![a, b, b2],
            MateKind::Cam { a, b, further } => [a, b].into_iter().chain(further).collect(),
            MateKind::Symmetric { a, b, plane } => vec![a, b, plane],
            MateKind::Width { a, a2, b, b2 } => [Some(a), a2.as_ref(), Some(b), Some(b2)]
                .into_iter()
                .flatten()
                .collect(),
            MateKind::Path { a, b, further, .. } => [a, b].into_iter().chain(further).collect(),
            MateKind::LinearCoupler {
                a,
                b,
                a_reference,
                b_reference,
                ..
            } => [Some(a), Some(b), a_reference.as_ref(), b_reference.as_ref()]
                .into_iter()
                .flatten()
                .collect(),
        }
    }

    /// The first two references, which every kind has.
    pub fn pair(&self) -> [&MateReference; 2] {
        match self {
            MateKind::Coincident { a, b }
            | MateKind::Concentric { a, b }
            | MateKind::Parallel { a, b }
            | MateKind::Perpendicular { a, b }
            | MateKind::Tangent { a, b }
            | MateKind::Distance { a, b, .. }
            | MateKind::Angle { a, b, .. }
            | MateKind::Lock { a, b, .. }
            | MateKind::Symmetric { a, b, .. }
            | MateKind::Width { a, b, .. }
            | MateKind::ProfileCentre { a, b, .. }
            | MateKind::Path { a, b, .. }
            | MateKind::LinearCoupler { a, b, .. }
            | MateKind::Hinge { a, b, .. }
            | MateKind::Slot { a, b, .. }
            | MateKind::Cam { a, b, .. }
            | MateKind::Gear { a, b, .. }
            | MateKind::RackPinion { a, b, .. }
            | MateKind::Screw { a, b, .. }
            | MateKind::UniversalJoint { a, b, .. } => [a, b],
        }
    }

    /// The alignment of the kind where the directions at creation favour neither: anti-aligned for two planar faces
    /// (`faces`) of a coincident, distance or tangent mate, which then touch face to face, and for the profiles of a
    /// profile centre mate, which face each other; aligned otherwise.
    pub fn default_alignment(&self, faces: bool) -> Alignment {
        match self {
            MateKind::Coincident { .. } | MateKind::Distance { .. } | MateKind::Tangent { .. } if faces => {
                Alignment::AntiAligned
            }
            MateKind::ProfileCentre { .. } => Alignment::AntiAligned,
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
            MateKind::Symmetric { .. } => MateCode::Symmetric,
            MateKind::Width { .. } => MateCode::Width,
            MateKind::ProfileCentre { .. } => MateCode::ProfileCentre,
            MateKind::Path { .. } => MateCode::Path,
            MateKind::LinearCoupler { .. } => MateCode::LinearCoupler,
            MateKind::Hinge { .. } => MateCode::Hinge,
            MateKind::Slot { .. } => MateCode::Slot,
            MateKind::Cam { .. } => MateCode::Cam,
            MateKind::Gear { .. } => MateCode::Gear,
            MateKind::RackPinion { .. } => MateCode::RackPinion,
            MateKind::Screw { .. } => MateCode::Screw,
            MateKind::UniversalJoint { .. } => MateCode::UniversalJoint,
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
    /// [`MateKind::Symmetric`].
    Symmetric,
    /// [`MateKind::Width`].
    Width,
    /// [`MateKind::ProfileCentre`].
    ProfileCentre,
    /// [`MateKind::Path`].
    Path,
    /// [`MateKind::LinearCoupler`].
    LinearCoupler,
    /// [`MateKind::Hinge`].
    Hinge,
    /// [`MateKind::Slot`].
    Slot,
    /// [`MateKind::Cam`].
    Cam,
    /// [`MateKind::Gear`].
    Gear,
    /// [`MateKind::RackPinion`].
    RackPinion,
    /// [`MateKind::Screw`].
    Screw,
    /// [`MateKind::UniversalJoint`].
    UniversalJoint,
}

impl MateCode {
    /// Every kind, in the order of the enum.
    pub const ALL: [MateCode; 20] = [
        MateCode::Coincident,
        MateCode::Concentric,
        MateCode::Parallel,
        MateCode::Perpendicular,
        MateCode::Tangent,
        MateCode::Distance,
        MateCode::Angle,
        MateCode::Lock,
        MateCode::Symmetric,
        MateCode::Width,
        MateCode::ProfileCentre,
        MateCode::Path,
        MateCode::LinearCoupler,
        MateCode::Hinge,
        MateCode::Slot,
        MateCode::Cam,
        MateCode::Gear,
        MateCode::RackPinion,
        MateCode::Screw,
        MateCode::UniversalJoint,
    ];

    /// The kinds a new mate takes first where its pair supports them, in this order: the mates that put the two
    /// elements onto each other as far as their forms allow.
    pub const FIRST_CHOICES: [MateCode; 3] = [MateCode::Coincident, MateCode::Concentric, MateCode::Tangent];

    /// The kind of this code between `a` and `b` with its further roles empty: a distance, an angle and an offset at
    /// 0, a lock's relative pose the identity and a universal joint's pins the axes x and y (completed when the mate is
    /// added), a path free, a linear coupler and a gear of ratio 1 in the assembly, a cam of one face, a rack and a
    /// screw of [`QUERY_PITCH`]. Whether a pair of elements has equations for a kind does not depend on these values.
    /// None for a kind with a role the pair does not fill (the plane of a symmetric mate, the second face of a
    /// groove, the planes of a hinge, the second end of a slot).
    pub fn kind(self, a: MateReference, b: MateReference) -> Option<MateKind> {
        Some(match self {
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
            MateCode::ProfileCentre => MateKind::ProfileCentre { a, b, offset: 0.0 },
            MateCode::Path => MateKind::Path {
                a,
                b,
                further: Vec::new(),
                along: Along::Free,
            },
            MateCode::LinearCoupler => MateKind::LinearCoupler {
                a,
                b,
                a_reference: None,
                b_reference: None,
                ratio: 1.0,
            },
            MateCode::Cam => MateKind::Cam {
                a,
                b,
                further: Vec::new(),
            },
            MateCode::Gear => MateKind::Gear {
                a,
                b,
                ratio: 1.0,
                reverse: false,
            },
            MateCode::RackPinion => MateKind::RackPinion {
                a,
                b,
                per_revolution: QUERY_PITCH,
                reverse: false,
            },
            MateCode::Screw => MateKind::Screw {
                a,
                b,
                pitch: QUERY_PITCH,
                reverse: false,
            },
            MateCode::UniversalJoint => MateKind::UniversalJoint {
                a,
                b,
                pins: [Vec3::X, Vec3::Y],
            },
            MateCode::Symmetric | MateCode::Width | MateCode::Hinge | MateCode::Slot => return None,
        })
    }
}

/// The pitch of a screw and the travel per revolution of a rack of the kinds a pair supports ([`MateCode::kind`]), in
/// mm: any positive value, as their equations exist for every one.
const QUERY_PITCH: f64 = 1.0;

/// The kinds of mates a pair of references supports.
///
/// Invariant: `kinds` is not empty, in the order of [`MateCode::ALL`], and holds `first`. Established by
/// [`crate::AssemblyDocument::mate_kinds`].
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct MateKinds {
    /// The kinds of two references whose case tables have equations for the pair; the kinds with a further role
    /// ([`MateCode::kind`] none) are not asked.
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
    /// A share of a path's length outside [0, 1] or not a finite number.
    ShareOutOfRange {
        /// The share.
        value: f64,
    },
    /// The ratio of a linear coupler is 0 or not a finite number: it would hold B's travel without relating it to A's.
    CouplerRatioZero {
        /// The ratio.
        value: f64,
    },
    /// The ratio of a gear is not a positive finite number.
    RatioNotPositive {
        /// The ratio.
        value: f64,
    },
    /// The pitch of a screw or the travel per revolution of a rack is not a positive finite number.
    PitchNotPositive {
        /// The pitch or the travel.
        value: f64,
    },
    /// A reference to an occurrence as a whole for a kind that relates objects, an offset that is not a finite
    /// number, limits on a hinge without stops, pins of a universal joint that are not unit vectors, or the name of
    /// the mate is no name of a mate.
    Malformed,
}

/// A mate of an assembly.
///
/// Invariant: the name is `Mate n` without an owner; the parameters lie in their ranges; `alignment` is set where the
/// kind relates directions of its pair of elements, `side` where it has a signed distance or a tangency of two sides;
/// `limits` only on a distance, an angle or a hinge with stops, within the range of the measure, min ≤ max. Established by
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
    /// only the sides of a lock and the reference occurrences of a linear coupler refer to an occurrence as a whole.
    ///
    /// # Errors
    /// [`MateParameterError::DistanceNegative`] (also a distance along a path), [`MateParameterError::AngleOutOfRange`],
    /// [`MateParameterError::ShareOutOfRange`], [`MateParameterError::CouplerRatioZero`],
    /// [`MateParameterError::RatioNotPositive`], [`MateParameterError::PitchNotPositive`],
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
        // The references that relate objects, which an occurrence as a whole is not.
        let objects: Vec<&MateReference> = match &self.kind {
            MateKind::Lock { .. } => Vec::new(),
            MateKind::LinearCoupler { a, b, .. } => vec![a, b],
            kind => kind.references(),
        };
        if objects.into_iter().any(whole) {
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
            MateKind::ProfileCentre { offset, .. } => {
                if !offset.is_finite() {
                    return Err(MateParameterError::Malformed);
                }
                None
            }
            MateKind::Path { along, .. } | MateKind::Slot { along, .. } => {
                match along {
                    Along::Free => {}
                    Along::Distance(value) if !within(value, 0.0, f64::INFINITY) => {
                        return Err(MateParameterError::DistanceNegative { value });
                    }
                    Along::Share(value) if !within(value, 0.0, 1.0) => {
                        return Err(MateParameterError::ShareOutOfRange { value });
                    }
                    Along::Distance(_) | Along::Share(_) => {}
                }
                None
            }
            MateKind::Hinge { ref stops, .. } => {
                if self.limits.is_some() && stops.is_none() {
                    return Err(MateParameterError::Malformed);
                }
                Some((0.0, PI))
            }
            MateKind::Gear { ratio, .. } => {
                if !positive(ratio) {
                    return Err(MateParameterError::RatioNotPositive { value: ratio });
                }
                None
            }
            MateKind::RackPinion {
                per_revolution: value, ..
            }
            | MateKind::Screw { pitch: value, .. } => {
                if !positive(value) {
                    return Err(MateParameterError::PitchNotPositive { value });
                }
                None
            }
            MateKind::UniversalJoint { pins, .. } => {
                if !pins.iter().all(|pin| is_unit(*pin)) {
                    return Err(MateParameterError::Malformed);
                }
                None
            }
            MateKind::LinearCoupler { ratio, .. } => {
                let zero =
                    compare_exact(ratio, 0.0, "a ratio as the user gave it: only 0 relates nothing") == Ordering::Equal;
                if zero || !ratio.is_finite() {
                    return Err(MateParameterError::CouplerRatioZero { value: ratio });
                }
                None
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

/// True if `value` is a finite number above 0, as given.
fn positive(value: f64) -> bool {
    value.is_finite() && compare_exact(value, 0.0, "a parameter as the user gave it against 0") == Ordering::Greater
}

/// True if `v` is a finite unit vector within the rounding of a computed unit vector ([`NORMAL_ROUNDING`]).
fn is_unit(v: Vec3) -> bool {
    [v.x, v.y, v.z].iter().all(|c| c.is_finite())
        && compare_with_tolerance(v.length(), 1.0, NORMAL_ROUNDING) == Comparison::Within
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
