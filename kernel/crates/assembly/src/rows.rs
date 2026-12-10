//! The equations of mates: per kind of mate and its elements the rows of the case tables, built from a few measures
//! between two elements, each with its residual and its analytic gradient by the motions of both elements.
//!
//! A mate has a side per occurrence it reads, each an element. It is compiled once per solve into terms ([`compile`]):
//! which measure between which two operands (a side, or a side mirrored in the plane of another side), and what the
//! measure is held at (a target, or a range for a limit); a coupling adds a second measure times a factor. A measure
//! evaluates its rows from the elements where they lie ([`evaluate`]): per row the residual, in mm (a distance
//! directly, an angle times the lever of the mate), and covectors by the twists of the two elements ([`Covector`]).
//!
//! Where an equation is a norm (the distance of two points, of a point from an axis), its level set at 0 has more rows
//! than the norm: a distance of 0 within the linear resolution compiles to the offsets whose norm it is, and so does
//! an angle of 0 or π within the angular resolution to the turn of one direction onto the other. Where a measure has
//! no gradient (a point on the axis it is measured from, two directions exactly opposed that are to agree), the
//! gradient is the one-sided limit towards the first direction across of the second element, fixed in it.

use std::cmp::Ordering;
use std::f64::consts::{FRAC_PI_2, PI, TAU};

use pm_geometry::{CurveChain, unroll};
use pm_numerics::{
    ANGULAR_RESOLUTION, Comparison, LINEAR_RESOLUTION, Mat3, Vec2, Vec3, atan2, classify, compare_exact,
    compare_with_tolerance,
};

use crate::element::{ElementForm, ElementKind, MateElement};
use crate::foot::{ChainFoot, Feet, Follower, Follows};
use crate::mate::{Alignment, Along, MateCode, MateKind, Side};
use crate::motion::Covector;

/// The offsets of a point from the point of another element along directions of its frame.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Offsets {
    /// Along both directions across and the axis: the points coincide (3 rows).
    Full,
    /// Along both directions across the axis: the point lies on the axis (2 rows).
    Across,
    /// Along the axis: the signed distance from the plane across it (1 row).
    Along,
    /// Along the first direction across (1 row).
    First,
    /// Along the second direction across (1 row).
    Second,
}

/// The direction a turn is measured from: the kind's reference, decided at the start of a solve and kept through it
/// ([`Measure::started`]).
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) enum Reference {
    /// The line of centres of two axes: the common normal where they are not parallel, their offset where they are;
    /// decided at the start into [`Reference::Normal`] or [`Reference::Offset`].
    Centres,
    /// The common normal a × b of the axes of the first and the second element.
    Normal,
    /// The offset of the second point from the first.
    Offset,
    /// The axis of the second element.
    Axis,
    /// The first direction across of the second element.
    Across,
    /// A direction fixed in the coordinates the elements lie in: the first direction across of the turning element
    /// where it lay at the start, where the kind's reference has no direction across the axis there.
    Fixed(Vec3),
}

/// A measure between a first element and a second, from their points (origins) and directions (axes).
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) enum Measure {
    /// The offsets of the first point from the second along directions of the second frame.
    Offset(Offsets),
    /// The distance of the first point from the second axis (1 row).
    Radial,
    /// The distance of the first point from the second (1 row).
    Distance,
    /// The turn of the first axis onto `sign` times the second: its rotation vector across the second (2 rows, angles).
    Turn {
        /// +1 or −1.
        sign: f64,
    },
    /// The angle between the first axis and `sign` times the second (1 row, an angle); with `complement` its
    /// complement π/2 − angle, the elevation of a line above a plane.
    Angle {
        /// +1 or −1.
        sign: f64,
        /// The complement instead of the angle.
        complement: bool,
    },
    /// The signed distance of the first point from the cone of the second, positive outside (1 row).
    Cone {
        /// The half opening angle of the cone.
        half_angle: f64,
    },
    /// The distance of the first point from the spine circle of the second torus (1 row).
    Spine {
        /// The major radius.
        major: f64,
    },
    /// The signed distance of the first element's core (its point, or its axis at the common normal) from the second
    /// chain of faces along the normal at its foot (1 row).
    Surface {
        /// The slot of the foot among the feet of the solve.
        foot: usize,
        /// Whether the point or the axis of the first element follows the faces.
        follows: Follows,
    },
    /// The turn of the frame of the first onto that of the second: the rotation vector of F₂ᵀ·F₁ (3 rows, angles).
    Frames,
    /// The offsets of the first point from the second chain of curves (a path, a free curve) across its tangent at the
    /// foot (2 rows).
    Path {
        /// The slot of the foot among the feet on paths of the solve.
        foot: usize,
    },
    /// The length of the second path from its start to the foot of the first point (1 row); on a closed path the
    /// difference from the value taken on the nearer turn.
    PathLength {
        /// The slot of the foot.
        foot: usize,
        /// The value is a share of the length of the path (0 to 1) instead of a length in mm.
        share: bool,
    },
    /// The turn of the first element about `sign` times its axis, from the direction `reference` to its first direction
    /// across, less the turn `from` at the start of the solve, wrapped into (−π, π]: the change of the turn on the
    /// branch nearest the start (1 row, an angle).
    Spin {
        /// +1 or −1.
        sign: f64,
        /// What the turn is measured from.
        reference: Reference,
        /// The turn at the start of the solve, in rad; 0 until the solve starts the measure.
        from: f64,
    },
    /// The offset of the first point from the second along the second axis, less the offset `from` at the start of
    /// the solve: the change of a travel (1 row).
    Travel {
        /// The offset at the start of the solve, in mm; 0 until the solve starts the measure.
        from: f64,
    },
    /// The depth of the first point in the second, open path (1 row): the length of the path from its nearer end to
    /// the place of the point, that place extended beyond an end along the tangent there, so that it is negative
    /// beyond an end.
    PathDepth {
        /// The slot of the foot.
        foot: usize,
    },
}

impl Measure {
    /// The number of rows.
    pub fn rows(&self) -> usize {
        match self {
            Measure::Offset(Offsets::Full) | Measure::Frames => 3,
            Measure::Offset(Offsets::Across) | Measure::Turn { .. } | Measure::Path { .. } => 2,
            Measure::Offset(Offsets::Along | Offsets::First | Offsets::Second)
            | Measure::Spin { .. }
            | Measure::Travel { .. }
            | Measure::Radial
            | Measure::Distance
            | Measure::Angle { .. }
            | Measure::Cone { .. }
            | Measure::Spine { .. }
            | Measure::Surface { .. }
            | Measure::PathLength { .. }
            | Measure::PathDepth { .. } => 1,
        }
    }

    /// True for a measure of angles, whose residuals are angles times the lever.
    pub fn is_angular(&self) -> bool {
        matches!(
            self,
            Measure::Turn { .. } | Measure::Angle { .. } | Measure::Frames | Measure::Spin { .. }
        )
    }

    /// The measure as a solve starts it between `first` and `second` where they lie at the start: a turn's reference
    /// decided (the line of centres into the common normal of axes that are not parallel within the linear resolution
    /// over `lever`, else their offset; any reference without a direction across the turning axis beyond the linear
    /// resolution, over `lever` for a direction, into the turning element's first direction across held fixed), and
    /// the turn or the travel there as its start. Every other measure as it is.
    ///
    /// # Preconditions
    /// `lever` > 0.
    pub fn started(self, first: &MateElement, second: &MateElement, lever: f64) -> Measure {
        match self {
            Measure::Spin { sign, reference, .. } => {
                let reference = match reference {
                    Reference::Centres => match first.axis.is_parallel_within(second.axis, lever, LINEAR_RESOLUTION) {
                        true => Reference::Offset,
                        false => Reference::Normal,
                    },
                    other => other,
                };
                let r = reference_of(reference, first, second);
                let size = match reference {
                    Reference::Offset => 1.0,
                    _ => lever,
                };
                let across = (r - first.axis * r.dot(first.axis)).length() * size;
                let reference = match classify(across, LINEAR_RESOLUTION) {
                    Comparison::Greater => reference,
                    Comparison::Within | Comparison::Less => Reference::Fixed(first.across[0]),
                };
                let mut from = 0.0;
                spin(first, second, sign, reference, 0.0, lever, 0.0, &mut |r, _, _| {
                    from = r / lever
                });
                Measure::Spin { sign, reference, from }
            }
            Measure::Travel { .. } => Measure::Travel {
                from: (first.origin - second.origin).dot(second.axis),
            },
            other => other,
        }
    }
}

/// What a term holds its measure at.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) enum Hold {
    /// The measure equals the value (every row of a measure of several rows equals 0).
    At(f64),
    /// The measure lies in [min, max]: an inequality, active at one bound or inactive.
    Within(f64, f64),
}

/// An operand of a measure: a side of the mate, or its mirror image in the plane of another side.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct Operand {
    /// The side, by its index among the sides of the mate.
    pub side: usize,
    /// The side whose plane the operand is mirrored in; none for the side itself.
    pub mirror: Option<usize>,
}

impl Operand {
    /// The side `side` itself.
    pub const fn side(side: usize) -> Operand {
        Operand { side, mirror: None }
    }
}

/// A measure between two operands.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Part {
    /// The measure.
    pub measure: Measure,
    /// The first element of the measure.
    pub first: Operand,
    /// The second element of the measure.
    pub second: Operand,
}

/// A term of a mate: a measure between two operands, or a coupling of two measures of one row each (the first plus
/// the factor times the second), and what it is held at.
///
/// Invariant: a coupled term's measures have one row each and are not limits. Established by [`compile`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Term {
    /// The measure.
    pub part: Part,
    /// The second measure of a coupling with its factor.
    pub coupled: Option<(f64, Part)>,
    /// The value or the range.
    pub hold: Hold,
}

impl Term {
    /// The number of rows.
    pub fn rows(&self) -> usize {
        self.part.measure.rows()
    }

    /// True for a term of angles, whose residuals are angles times the lever.
    pub fn is_angular(&self) -> bool {
        self.part.measure.is_angular()
    }
}

/// The rows of a mate: its terms, and the lever of its angular residuals.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct Compiled {
    /// The terms in the order of their rows.
    pub terms: Vec<Term>,
    /// The lever: the largest lever of the occurrences of the mate, in mm.
    pub lever: f64,
}

/// A term of a mate of two sides, as the case tables give it: its measure, whether the first side is the first
/// element of the measure, and what it is held at.
#[derive(Clone, Copy, Debug, PartialEq)]
struct PairTerm {
    measure: Measure,
    a_first: bool,
    hold: Hold,
}

/// Why a mate has no rows.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) enum CompileError {
    /// The pair of elements is outside the case tables of the kind.
    Unsupported(ElementKind, ElementKind),
    /// Round elements to coincide whose radii (or half-angles) differ beyond their tolerances.
    RadiiDiffer(f64, f64),
    /// An angle outside the range its pair allows (above π/2 between a line and a plane).
    AngleOutOfRange(f64),
}

/// The kind of direction an element gives to the mates of directions.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Direction {
    /// A normal.
    Plane,
    /// A line or an axis.
    Line,
}

/// The kind an element takes in a mate with an element of kind `other`: a circle is its plane with a plane, its axis
/// with a line, a cylinder or a cone, its centre with a point or a sphere; every other element is itself.
fn as_seen_by(kind: ElementKind, other: ElementKind) -> ElementKind {
    match (kind, other) {
        (ElementKind::Circle, ElementKind::Plane) => ElementKind::Plane,
        (ElementKind::Circle, ElementKind::Line | ElementKind::Cylinder | ElementKind::Cone) => ElementKind::Line,
        (ElementKind::Circle, ElementKind::Point | ElementKind::Sphere) => ElementKind::Point,
        (kind, _) => kind,
    }
}

/// The core of an element for a distance: the axis of a cylinder, the centre of a sphere, every other element itself.
fn core(kind: ElementKind) -> ElementKind {
    match kind {
        ElementKind::Cylinder => ElementKind::Line,
        ElementKind::Sphere => ElementKind::Point,
        kind => kind,
    }
}

/// The direction an element of kind `kind` gives, none for one without.
fn direction(kind: ElementKind) -> Option<Direction> {
    match kind {
        ElementKind::Plane => Some(Direction::Plane),
        ElementKind::Line | ElementKind::Cylinder | ElementKind::Cone | ElementKind::Torus | ElementKind::Circle => {
            Some(Direction::Line)
        }
        ElementKind::Point
        | ElementKind::Sphere
        | ElementKind::Surface
        | ElementKind::Curve
        | ElementKind::Path
        | ElementKind::Slot
        | ElementKind::Occurrence
        | ElementKind::Other => None,
    }
}

/// The kinds of centre an element has for a concentric mate.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Centre {
    /// A centre point only: a point, a sphere.
    Point,
    /// An axis only: a line, a cylinder, a cone.
    Axis,
    /// An axis and a centre point on it: a circle, a torus.
    Both,
}

/// The centre of an element of kind `kind`, none for one without.
fn centre(kind: ElementKind) -> Option<Centre> {
    match kind {
        ElementKind::Point | ElementKind::Sphere => Some(Centre::Point),
        ElementKind::Line | ElementKind::Cylinder | ElementKind::Cone => Some(Centre::Axis),
        ElementKind::Circle | ElementKind::Torus => Some(Centre::Both),
        ElementKind::Plane
        | ElementKind::Surface
        | ElementKind::Curve
        | ElementKind::Path
        | ElementKind::Slot
        | ElementKind::Occurrence
        | ElementKind::Other => None,
    }
}

/// The radius of a round element, 0 for any other.
fn radius(element: &MateElement) -> f64 {
    match element.form {
        ElementForm::Circle { radius } | ElementForm::Cylinder { radius } | ElementForm::Sphere { radius } => radius,
        ElementForm::Torus { minor, .. } => minor,
        _ => 0.0,
    }
}

/// True if a distance `d` is 0 within the linear resolution: the level set of the norm is the coincidence.
fn is_zero_distance(d: f64) -> bool {
    match compare_with_tolerance(d, 0.0, LINEAR_RESOLUTION) {
        Comparison::Within => true,
        Comparison::Less | Comparison::Greater => false,
    }
}

/// Compiles a mate of `kind` between the elements of its sides `sides` (in any coordinates; only their forms and
/// measures are read) into its terms, by the case tables. The sides are those the solve reduces the references of the
/// kind to: the elements of a and b for a kind of two references; a, b and the plane of a symmetric mate; the tab and
/// the groove of a width (a mid-plane, or the axis of a cylindrical tab); the profiles of a profile centre mate (a
/// plane through the centre of a face, a circle); the point and the path of a path mate; a and b and, of each, its
/// element as it lay in its reference occurrence when the solve started, for a linear coupler.
///
/// # Parameters
/// - `alignment`: the alignment of the directions, aligned where none is set.
/// - `side`: the side of a signed distance or a tangency, positive where none is set.
/// - `limits`: the range of the measure of a distance or an angle instead of its value.
/// - `sides`: the elements of the sides, as many as the kind has.
/// - `lever`: the largest lever of the occurrences, > 0.
///
/// # Errors
/// [`CompileError::Unsupported`] for elements outside the tables of the kind; [`CompileError::RadiiDiffer`] for round
/// elements to coincide whose radii differ beyond the sum of their tolerances (half-angles: over the lever);
/// [`CompileError::AngleOutOfRange`] for an angle between a line and a plane above π/2.
///
/// # Preconditions
/// `sides` has the number of sides of the kind.
///
/// # Cost
/// O(1), one allocation.
pub(crate) fn compile(
    kind: &MateKind,
    alignment: Option<Alignment>,
    side: Option<Side>,
    limits: Option<(f64, f64)>,
    sides: &[MateElement],
    lever: f64,
) -> Result<Compiled, CompileError> {
    let plain = |terms: Vec<PairTerm>| -> Vec<Term> {
        terms
            .into_iter()
            .map(|t| {
                let (first, second) = if t.a_first { (0, 1) } else { (1, 0) };
                Term {
                    part: Part {
                        measure: t.measure,
                        first: Operand::side(first),
                        second: Operand::side(second),
                    },
                    coupled: None,
                    hold: t.hold,
                }
            })
            .collect()
    };
    let pair =
        |code: MateCode, value: f64| pair_terms(code, value, alignment, side, limits, &sides[0], &sides[1], lever);
    let at0 = Hold::At(0.0);
    let terms = match kind {
        MateKind::Coincident { .. } => plain(pair(MateCode::Coincident, 0.0)?),
        MateKind::Concentric { .. } => plain(pair(MateCode::Concentric, 0.0)?),
        MateKind::Parallel { .. } => plain(pair(MateCode::Parallel, 0.0)?),
        MateKind::Perpendicular { .. } => plain(pair(MateCode::Perpendicular, 0.0)?),
        MateKind::Tangent { .. } => plain(pair(MateCode::Tangent, 0.0)?),
        MateKind::Distance { distance, .. } => plain(pair(MateCode::Distance, *distance)?),
        MateKind::Angle { angle, .. } => plain(pair(MateCode::Angle, *angle)?),
        MateKind::Lock { .. } => plain(pair(MateCode::Lock, 0.0)?),
        MateKind::Width { .. } => plain(pair(MateCode::Coincident, 0.0)?),
        MateKind::Symmetric { .. } => {
            if sides[2].kind() != ElementKind::Plane {
                return Err(CompileError::Unsupported(sides[2].kind(), ElementKind::Plane));
            }
            // The first element of each term is mirrored: the lower kind of each pair of the coincident table, never
            // a free surface or curve, which only a point meets there.
            plain(pair(MateCode::Coincident, 0.0)?)
                .into_iter()
                .map(|mut term| {
                    term.part.first.mirror = Some(2);
                    term
                })
                .collect()
        }
        MateKind::ProfileCentre { offset, .. } => {
            let profile = |e: &MateElement| matches!(e.kind(), ElementKind::Plane | ElementKind::Circle);
            if !profile(&sides[0]) || !profile(&sides[1]) {
                return Err(CompileError::Unsupported(sides[0].kind(), sides[1].kind()));
            }
            let s = alignment.map_or(1.0, Alignment::sign);
            let between = |measure: Measure, hold: Hold| Term {
                part: Part {
                    measure,
                    first: Operand::side(0),
                    second: Operand::side(1),
                },
                coupled: None,
                hold,
            };
            vec![
                between(Measure::Turn { sign: s }, at0),
                between(Measure::Offset(Offsets::Across), at0),
                between(Measure::Offset(Offsets::Along), Hold::At(*offset)),
            ]
        }
        MateKind::Path { along, .. } => {
            let (ElementKind::Point | ElementKind::Circle, ElementForm::Path { chain }) =
                (sides[0].kind(), &sides[1].form)
            else {
                return Err(CompileError::Unsupported(sides[0].kind(), sides[1].kind()));
            };
            let on = |measure: Measure, hold: Hold| Term {
                part: Part {
                    measure,
                    first: Operand::side(0),
                    second: Operand::side(1),
                },
                coupled: None,
                hold,
            };
            let mut terms = vec![on(Measure::Path { foot: 0 }, at0)];
            match along {
                Along::Free => {}
                Along::Distance(d) => terms.push(on(Measure::PathLength { foot: 0, share: false }, Hold::At(*d))),
                Along::Share(s) => terms.push(on(Measure::PathLength { foot: 0, share: true }, Hold::At(*s))),
            }
            if !chain.is_closed() {
                // The ends of an open path: the point stays in it, as a limit inactive inside.
                terms.push(on(Measure::PathDepth { foot: 0 }, Hold::Within(0.0, f64::INFINITY)));
            }
            terms
        }
        MateKind::LinearCoupler { ratio, .. } => {
            if direction(sides[0].kind()).is_none() || direction(sides[1].kind()).is_none() {
                return Err(CompileError::Unsupported(sides[0].kind(), sides[1].kind()));
            }
            // The travel of each along its direction from where it lay in its reference occurrence at the start.
            let travel = |side: usize, start: usize| Part {
                measure: Measure::Offset(Offsets::Along),
                first: Operand::side(side),
                second: Operand::side(start),
            };
            vec![Term {
                part: travel(1, 3),
                coupled: Some((-ratio, travel(0, 2))),
                hold: at0,
            }]
        }
        MateKind::Hinge { planes, .. } => {
            let between = |i: usize, terms: Vec<PairTerm>| sided(terms, i, i + 1);
            let mut terms = between(
                0,
                pair_terms(
                    MateCode::Concentric,
                    0.0,
                    alignment,
                    None,
                    None,
                    &sides[0],
                    &sides[1],
                    lever,
                )?,
            );
            terms.extend(between(
                2,
                pair_terms(
                    MateCode::Coincident,
                    0.0,
                    *planes,
                    None,
                    None,
                    &sides[2],
                    &sides[3],
                    lever,
                )?,
            ));
            if let (Some(range), [.., a3, b3]) = (limits, &sides[4..]) {
                terms.extend(between(
                    4,
                    pair_terms(MateCode::Angle, 0.0, None, None, Some(range), a3, b3, lever)?,
                ));
            }
            terms
        }
        MateKind::Slot { along, .. } => {
            let ElementForm::Slot { length } = sides[1].form else {
                unreachable!("the second side of a slot is the frame of the slot")
            };
            let in_slot = |measure: Measure, hold: Hold| Term {
                part: Part {
                    measure,
                    first: Operand::side(0),
                    second: Operand::side(1),
                },
                coupled: None,
                hold,
            };
            let s = alignment.map_or(1.0, Alignment::sign);
            let mut terms = match sides[0].kind() {
                ElementKind::Line | ElementKind::Cylinder | ElementKind::Circle => vec![
                    in_slot(Measure::Turn { sign: s }, at0),
                    in_slot(Measure::Offset(Offsets::Second), at0),
                ],
                ElementKind::Point | ElementKind::Sphere => vec![in_slot(Measure::Offset(Offsets::Second), at0)],
                other => return Err(CompileError::Unsupported(other, ElementKind::Slot)),
            };
            let position = Measure::Offset(Offsets::First);
            terms.push(match along {
                Along::Free => in_slot(position, Hold::Within(0.0, length)),
                Along::Distance(d) => in_slot(position, Hold::At(*d)),
                Along::Share(share) => in_slot(position, Hold::At(share * length)),
            });
            terms
        }
        MateKind::Cam { .. } => {
            let follower = matches!(
                sides[0].kind(),
                ElementKind::Point | ElementKind::Sphere | ElementKind::Cylinder
            );
            if !follower || sides[1].kind() != ElementKind::Surface {
                return Err(CompileError::Unsupported(sides[0].kind(), sides[1].kind()));
            }
            plain(pair(MateCode::Tangent, 0.0)?)
        }
        MateKind::Gear { ratio, reverse, .. } => {
            axes(sides)?;
            let s = alignment.map_or(1.0, Alignment::sign);
            vec![coupling(
                spin_of(0, 1, 1.0, Reference::Centres),
                sense(*reverse) * ratio,
                spin_of(1, 0, s, Reference::Centres),
            )]
        }
        MateKind::RackPinion {
            per_revolution,
            reverse,
            ..
        } => {
            axes(sides)?;
            // The rack's travel from the pinion's axis along its direction is −Travel(pinion, rack): Δs = L · Δτ / 2π.
            vec![coupling(
                spin_of(0, 1, 1.0, Reference::Axis),
                sense(*reverse) * TAU * lever / per_revolution,
                travel_of(0, 1),
            )]
        }
        MateKind::Screw { pitch, reverse, .. } => {
            axes(sides)?;
            // B's turn from A's direction across is −τ, A's turn relative to B about B's axis: Δs = p · Δτ / 2π.
            vec![coupling(
                travel_of(0, 1),
                sense(*reverse) * pitch / (TAU * lever),
                spin_of(1, 0, 1.0, Reference::Across),
            )]
        }
        MateKind::UniversalJoint { .. } => {
            if sides[0].kind() != ElementKind::Line || sides[1].kind() != ElementKind::Line {
                return Err(CompileError::Unsupported(sides[0].kind(), sides[1].kind()));
            }
            vec![Term {
                part: Part {
                    measure: Measure::Angle {
                        sign: 1.0,
                        complement: false,
                    },
                    first: Operand::side(0),
                    second: Operand::side(1),
                },
                coupled: None,
                hold: Hold::At(FRAC_PI_2),
            }]
        }
    };
    Ok(Compiled { terms, lever })
}

/// The terms `terms` of the case tables of two references between the sides `first` and `second`.
fn sided(terms: Vec<PairTerm>, first: usize, second: usize) -> Vec<Term> {
    terms
        .into_iter()
        .map(|t| {
            let (one, other) = if t.a_first { (first, second) } else { (second, first) };
            Term {
                part: Part {
                    measure: t.measure,
                    first: Operand::side(one),
                    second: Operand::side(other),
                },
                coupled: None,
                hold: t.hold,
            }
        })
        .collect()
}

/// The coupling of `part` plus `factor` times `coupled`, held at 0.
fn coupling(part: Part, factor: f64, coupled: Part) -> Term {
    Term {
        part,
        coupled: Some((factor, coupled)),
        hold: Hold::At(0.0),
    }
}

/// The turn of the side `turning` about `sign` times its axis, measured from `reference` toward the side `other`.
fn spin_of(turning: usize, other: usize, sign: f64, reference: Reference) -> Part {
    Part {
        measure: Measure::Spin {
            sign,
            reference,
            from: 0.0,
        },
        first: Operand::side(turning),
        second: Operand::side(other),
    }
}

/// The travel of the side `moving` along the axis of the side `along`, from its point.
fn travel_of(moving: usize, along: usize) -> Part {
    Part {
        measure: Measure::Travel { from: 0.0 },
        first: Operand::side(moving),
        second: Operand::side(along),
    }
}

/// The sign of a coupling: +1, −1 with `reverse`.
fn sense(reverse: bool) -> f64 {
    if reverse { -1.0 } else { 1.0 }
}

/// Ok where the first two sides each have an axis (a line, an axis of a surface of revolution or a circle).
///
/// # Errors
/// [`CompileError::Unsupported`] for a side without an axis.
fn axes(sides: &[MateElement]) -> Result<(), CompileError> {
    match has_axis(sides[0].kind()) && has_axis(sides[1].kind()) {
        true => Ok(()),
        false => Err(CompileError::Unsupported(sides[0].kind(), sides[1].kind())),
    }
}

/// True for a kind of element with an axis: a line, a circle, a cylinder, a cone, a torus.
pub(crate) fn has_axis(kind: ElementKind) -> bool {
    direction(kind) == Some(Direction::Line)
}

/// The terms of a mate of the kind `code` between the two elements `a` and `b`, by the case tables of two references.
///
/// # Parameters
/// - `value`: the distance of a distance mate, the angle of an angle mate; else unused.
/// - The others as for [`compile`].
///
/// # Errors
/// As for [`compile`].
///
/// # Cost
/// O(1), one allocation.
#[allow(clippy::too_many_arguments)]
fn pair_terms(
    code: MateCode,
    value: f64,
    alignment: Option<Alignment>,
    side: Option<Side>,
    limits: Option<(f64, f64)>,
    a: &MateElement,
    b: &MateElement,
    lever: f64,
) -> Result<Vec<PairTerm>, CompileError> {
    let s = alignment.map_or(1.0, Alignment::sign);
    let sd = side.map_or(1.0, Side::sign);
    let (ka, kb) = (a.kind(), b.kind());
    let unsupported = Err(CompileError::Unsupported(ka, kb));
    let mut terms = Vec::new();
    let term = |measure: Measure, a_first: bool, hold: Hold| PairTerm { measure, a_first, hold };
    match code {
        MateCode::Coincident => {
            let (ea, eb) = (as_seen_by(ka, kb), as_seen_by(kb, ka));
            let Some((first_a, pair)) = ordered(ea, eb) else {
                return unsupported;
            };
            let (first, second) = if first_a { (a, b) } else { (b, a) };
            let at0 = Hold::At(0.0);
            match pair {
                (ElementKind::Point, ElementKind::Point) => {
                    terms.push(term(Measure::Offset(Offsets::Full), first_a, at0))
                }
                (ElementKind::Point, ElementKind::Line) => {
                    terms.push(term(Measure::Offset(Offsets::Across), first_a, at0));
                }
                (ElementKind::Point, ElementKind::Plane) => {
                    terms.push(term(Measure::Offset(Offsets::Along), first_a, at0));
                }
                (ElementKind::Point, ElementKind::Cylinder) => {
                    terms.push(term(Measure::Radial, first_a, Hold::At(radius(second))));
                }
                (ElementKind::Point, ElementKind::Sphere) => {
                    terms.push(term(Measure::Distance, first_a, Hold::At(radius(second))));
                }
                (ElementKind::Point, ElementKind::Cone) => {
                    let ElementForm::Cone { half_angle } = second.form else {
                        unreachable!("an element of kind cone has the form of a cone")
                    };
                    terms.push(term(Measure::Cone { half_angle }, first_a, at0));
                }
                (ElementKind::Point, ElementKind::Torus) => {
                    let ElementForm::Torus { major, minor } = second.form else {
                        unreachable!("an element of kind torus has the form of a torus")
                    };
                    terms.push(term(Measure::Spine { major }, first_a, Hold::At(minor)));
                }
                (ElementKind::Point, ElementKind::Surface) => {
                    terms.push(term(
                        Measure::Surface {
                            foot: 0,
                            follows: Follows::Point,
                        },
                        first_a,
                        at0,
                    ));
                }
                (ElementKind::Point, ElementKind::Curve) => {
                    terms.push(term(Measure::Path { foot: 0 }, first_a, at0));
                }
                (ElementKind::Line, ElementKind::Line) => {
                    terms.push(term(Measure::Turn { sign: s }, true, at0));
                    terms.push(term(Measure::Offset(Offsets::Across), true, at0));
                }
                (ElementKind::Line, ElementKind::Plane) => {
                    terms.push(term(
                        Measure::Angle {
                            sign: 1.0,
                            complement: false,
                        },
                        first_a,
                        Hold::At(FRAC_PI_2),
                    ));
                    terms.push(term(Measure::Offset(Offsets::Along), first_a, at0));
                }
                (ElementKind::Line, ElementKind::Cylinder) => {
                    terms.push(term(Measure::Turn { sign: s }, first_a, at0));
                    terms.push(term(Measure::Radial, first_a, Hold::At(radius(second))));
                }
                (ElementKind::Line, ElementKind::Cone) => {
                    let ElementForm::Cone { half_angle } = second.form else {
                        unreachable!("an element of kind cone has the form of a cone")
                    };
                    terms.push(term(Measure::Offset(Offsets::Across), !first_a, at0));
                    terms.push(term(
                        Measure::Angle {
                            sign: s,
                            complement: false,
                        },
                        first_a,
                        Hold::At(half_angle),
                    ));
                }
                (ElementKind::Plane, ElementKind::Plane) => {
                    terms.push(term(Measure::Turn { sign: s }, true, at0));
                    terms.push(term(Measure::Offset(Offsets::Along), true, at0));
                }
                (ElementKind::Circle, ElementKind::Circle) => {
                    terms.push(term(Measure::Turn { sign: s }, true, at0));
                    terms.push(term(Measure::Offset(Offsets::Full), true, at0));
                }
                (ElementKind::Cylinder, ElementKind::Cylinder) => {
                    equal_radii(radius(first), radius(second), first.tolerance + second.tolerance)?;
                    terms.push(term(Measure::Turn { sign: s }, true, at0));
                    terms.push(term(Measure::Offset(Offsets::Across), true, at0));
                }
                (ElementKind::Sphere, ElementKind::Sphere) => {
                    equal_radii(radius(first), radius(second), first.tolerance + second.tolerance)?;
                    terms.push(term(Measure::Offset(Offsets::Full), true, at0));
                }
                (ElementKind::Cone, ElementKind::Cone) => {
                    let (ElementForm::Cone { half_angle: alpha }, ElementForm::Cone { half_angle: beta }) =
                        (&first.form, &second.form)
                    else {
                        unreachable!("elements of kind cone have the form of a cone")
                    };
                    equal_radii(*alpha, *beta, (first.tolerance + second.tolerance) / lever)?;
                    terms.push(term(Measure::Turn { sign: s }, true, at0));
                    terms.push(term(Measure::Offset(Offsets::Full), true, at0));
                }
                _ => return unsupported,
            }
        }
        MateCode::Concentric => {
            let (Some(ca), Some(cb)) = (centre(ka), centre(kb)) else {
                return unsupported;
            };
            let at0 = Hold::At(0.0);
            match (ca, cb) {
                (Centre::Axis | Centre::Both, Centre::Axis | Centre::Both) => {
                    terms.push(term(Measure::Turn { sign: s }, true, at0));
                    terms.push(term(Measure::Offset(Offsets::Across), true, at0));
                }
                (Centre::Point, Centre::Point | Centre::Both) | (Centre::Both, Centre::Point) => {
                    terms.push(term(Measure::Offset(Offsets::Full), true, at0));
                }
                (Centre::Point, Centre::Axis) => terms.push(term(Measure::Offset(Offsets::Across), true, at0)),
                (Centre::Axis, Centre::Point) => terms.push(term(Measure::Offset(Offsets::Across), false, at0)),
            }
        }
        MateCode::Parallel | MateCode::Perpendicular | MateCode::Angle => {
            let (Some(da), Some(db)) = (direction(as_seen_by(ka, kb)), direction(as_seen_by(kb, ka))) else {
                return unsupported;
            };
            // The line first where a line meets a plane.
            let a_first = !(da == Direction::Plane && db == Direction::Line);
            let mixed = da != db;
            let at0 = Hold::At(0.0);
            match (code, mixed) {
                (MateCode::Parallel, false) | (MateCode::Perpendicular, true) => {
                    terms.push(term(Measure::Turn { sign: s }, a_first, at0));
                }
                (MateCode::Parallel, true) | (MateCode::Perpendicular, false) => {
                    terms.push(term(
                        Measure::Angle {
                            sign: 1.0,
                            complement: false,
                        },
                        a_first,
                        Hold::At(FRAC_PI_2),
                    ));
                }
                (MateCode::Angle, _) => {
                    terms.push(angle_term(value, limits, mixed, s, a_first)?);
                }
                _ => unreachable!("the kinds of directions are matched above"),
            }
        }
        MateCode::Distance => {
            let (ca, cb) = (core(ka), core(kb));
            let (ea, eb) = (as_seen_by(ca, cb), as_seen_by(cb, ca));
            let Some((first_a, pair)) = ordered(ea, eb) else {
                return unsupported;
            };
            let (value, ranged) = match limits {
                Some((min, max)) => (min, Some((min, max))),
                None => (value, None),
            };
            let norm = ranged.is_none() && is_zero_distance(value);
            let held_norm = match ranged {
                Some((min, max)) => Hold::Within(min, max),
                None => Hold::At(value),
            };
            let at0 = Hold::At(0.0);
            match pair {
                (ElementKind::Point, ElementKind::Point) if norm => {
                    terms.push(term(Measure::Offset(Offsets::Full), first_a, at0));
                }
                (ElementKind::Point, ElementKind::Point) => terms.push(term(Measure::Distance, first_a, held_norm)),
                (ElementKind::Point, ElementKind::Line) if norm => {
                    terms.push(term(Measure::Offset(Offsets::Across), first_a, at0));
                }
                (ElementKind::Point, ElementKind::Line) => terms.push(term(Measure::Radial, first_a, held_norm)),
                (ElementKind::Point, ElementKind::Plane) => {
                    terms.push(term(
                        Measure::Offset(Offsets::Along),
                        first_a,
                        signed_hold(side, ranged, value),
                    ));
                }
                (ElementKind::Line, ElementKind::Line) => {
                    terms.push(term(Measure::Turn { sign: s }, true, at0));
                    if norm {
                        terms.push(term(Measure::Offset(Offsets::Across), true, at0));
                    } else {
                        terms.push(term(Measure::Radial, true, held_norm));
                    }
                }
                (ElementKind::Line, ElementKind::Plane) => {
                    terms.push(term(
                        Measure::Angle {
                            sign: 1.0,
                            complement: false,
                        },
                        first_a,
                        Hold::At(FRAC_PI_2),
                    ));
                    terms.push(term(
                        Measure::Offset(Offsets::Along),
                        first_a,
                        signed_hold(side, ranged, value),
                    ));
                }
                (ElementKind::Plane, ElementKind::Plane) => {
                    terms.push(term(Measure::Turn { sign: s }, true, at0));
                    terms.push(term(
                        Measure::Offset(Offsets::Along),
                        true,
                        signed_hold(side, ranged, value),
                    ));
                }
                _ => return unsupported,
            }
        }
        MateCode::Tangent => {
            let Some((first_a, pair)) = ordered(ka, kb) else {
                return unsupported;
            };
            let (first, second) = if first_a { (a, b) } else { (b, a) };
            let at0 = Hold::At(0.0);
            // The distance of the cores of two round elements: the sum of the radii outside, the difference inside.
            let cores = |ra: f64, rb: f64| match side {
                Some(Side::Negative) => (ra - rb).abs(),
                Some(Side::Positive) | None => ra + rb,
            };
            // The plane is the second element of a pair with a plane, and the surface of a pair with a surface.
            match pair {
                (ElementKind::Plane, ElementKind::Cylinder) => {
                    terms.push(term(
                        Measure::Angle {
                            sign: 1.0,
                            complement: false,
                        },
                        !first_a,
                        Hold::At(FRAC_PI_2),
                    ));
                    terms.push(term(
                        Measure::Offset(Offsets::Along),
                        !first_a,
                        Hold::At(sd * radius(second)),
                    ));
                }
                (ElementKind::Plane, ElementKind::Sphere) => {
                    terms.push(term(
                        Measure::Offset(Offsets::Along),
                        !first_a,
                        Hold::At(sd * radius(second)),
                    ));
                }
                (ElementKind::Plane, ElementKind::Cone) => {
                    let ElementForm::Cone { half_angle } = second.form else {
                        unreachable!("an element of kind cone has the form of a cone")
                    };
                    let tilt = FRAC_PI_2 - sd * half_angle;
                    terms.push(term(
                        Measure::Angle {
                            sign: 1.0,
                            complement: false,
                        },
                        !first_a,
                        Hold::At(tilt),
                    ));
                    terms.push(term(Measure::Offset(Offsets::Along), !first_a, at0));
                }
                (ElementKind::Plane, ElementKind::Torus) => {
                    terms.push(term(Measure::Turn { sign: s }, !first_a, at0));
                    terms.push(term(
                        Measure::Offset(Offsets::Along),
                        !first_a,
                        Hold::At(sd * radius(second)),
                    ));
                }
                (ElementKind::Cylinder, ElementKind::Cylinder) => {
                    let d = cores(radius(first), radius(second));
                    terms.push(term(Measure::Turn { sign: s }, true, at0));
                    if is_zero_distance(d) {
                        terms.push(term(Measure::Offset(Offsets::Across), true, at0));
                    } else {
                        terms.push(term(Measure::Radial, true, Hold::At(d)));
                    }
                }
                (ElementKind::Cylinder, ElementKind::Sphere) => {
                    let d = cores(radius(first), radius(second));
                    if is_zero_distance(d) {
                        terms.push(term(Measure::Offset(Offsets::Across), !first_a, at0));
                    } else {
                        terms.push(term(Measure::Radial, !first_a, Hold::At(d)));
                    }
                }
                (ElementKind::Sphere, ElementKind::Sphere) => {
                    let d = cores(radius(first), radius(second));
                    if is_zero_distance(d) {
                        terms.push(term(Measure::Offset(Offsets::Full), true, at0));
                    } else {
                        terms.push(term(Measure::Distance, true, Hold::At(d)));
                    }
                }
                (ElementKind::Line, ElementKind::Cylinder) => {
                    terms.push(term(Measure::Turn { sign: s }, first_a, at0));
                    terms.push(term(Measure::Radial, first_a, Hold::At(radius(second))));
                }
                (ElementKind::Point, ElementKind::Surface) => {
                    terms.push(term(
                        Measure::Surface {
                            foot: 0,
                            follows: Follows::Point,
                        },
                        first_a,
                        at0,
                    ));
                }
                (ElementKind::Sphere | ElementKind::Cylinder, ElementKind::Surface) => {
                    let follows = match first.kind() {
                        ElementKind::Cylinder => Follows::Line,
                        _ => Follows::Point,
                    };
                    terms.push(term(
                        Measure::Surface { foot: 0, follows },
                        first_a,
                        Hold::At(sd * radius(first)),
                    ));
                }
                _ => return unsupported,
            }
        }
        MateCode::Lock => {
            let at0 = Hold::At(0.0);
            terms.push(term(Measure::Frames, true, at0));
            terms.push(term(Measure::Offset(Offsets::Full), true, at0));
        }
        MateCode::Symmetric
        | MateCode::Width
        | MateCode::ProfileCentre
        | MateCode::Path
        | MateCode::LinearCoupler
        | MateCode::Hinge
        | MateCode::Slot
        | MateCode::Cam
        | MateCode::Gear
        | MateCode::RackPinion
        | MateCode::Screw
        | MateCode::UniversalJoint => {
            unreachable!("the kinds of more than the tables of two references are compiled by their own rows")
        }
    }
    Ok(terms)
}

/// The hold of a signed distance from a plane: the value on the side `side`, or the range (the bounds negated and
/// swapped on the negative side).
fn signed_hold(side: Option<Side>, ranged: Option<(f64, f64)>, value: f64) -> Hold {
    match (side, ranged) {
        (Some(Side::Positive) | None, Some((min, max))) => Hold::Within(min, max),
        (Some(Side::Negative), Some((min, max))) => Hold::Within(-max, -min),
        (side, None) => Hold::At(side.map_or(1.0, Side::sign) * value),
    }
}

/// The term of an angle mate of `angle` (or of `limits`) between two directions, `mixed` for a line (the first) and
/// a plane: the angle between same kinds, the elevation of the line above the plane; the turn onto the other
/// direction at 0 or π within the angular resolution, where the angle has no gradient.
fn angle_term(
    angle: f64,
    limits: Option<(f64, f64)>,
    mixed: bool,
    s: f64,
    a_first: bool,
) -> Result<PairTerm, CompileError> {
    if mixed {
        for value in [Some(angle), limits.map(|l| l.0), limits.map(|l| l.1)]
            .into_iter()
            .flatten()
        {
            if compare_exact(
                value,
                FRAC_PI_2,
                "an angle as the user gave it against the elevation's range",
            ) == Ordering::Greater
            {
                return Err(CompileError::AngleOutOfRange(value));
            }
        }
    }
    let measure = Measure::Angle {
        sign: s,
        complement: mixed,
    };
    if let Some((min, max)) = limits {
        return Ok(PairTerm {
            measure,
            a_first,
            hold: Hold::Within(min, max),
        });
    }
    // The angle between the two directions themselves, where the measure has no gradient.
    let between = if mixed { FRAC_PI_2 - angle } else { angle };
    let turn = |sign: f64| PairTerm {
        measure: Measure::Turn { sign },
        a_first,
        hold: Hold::At(0.0),
    };
    let at_zero = compare_with_tolerance(between, 0.0, ANGULAR_RESOLUTION);
    let at_pi = compare_with_tolerance(between, PI, ANGULAR_RESOLUTION);
    Ok(match (at_zero, at_pi) {
        (Comparison::Within, _) => turn(s),
        (_, Comparison::Within) => turn(-s),
        _ => PairTerm {
            measure,
            a_first,
            hold: Hold::At(angle),
        },
    })
}

/// Checks that two radii (or half-angles) are equal within `tolerance`.
fn equal_radii(ra: f64, rb: f64, tolerance: f64) -> Result<(), CompileError> {
    match compare_with_tolerance(ra, rb, tolerance) {
        Comparison::Within => Ok(()),
        Comparison::Less | Comparison::Greater => Err(CompileError::RadiiDiffer(ra, rb)),
    }
}

/// The pair of kinds in the order of the case tables, the order of [`ElementKind`], and whether the mate's first
/// element comes first; none for an occurrence or an object without an element, which no table has.
fn ordered(a: ElementKind, b: ElementKind) -> Option<(bool, (ElementKind, ElementKind))> {
    if [a, b]
        .iter()
        .any(|k| matches!(k, ElementKind::Occurrence | ElementKind::Other))
    {
        return None;
    }
    Some(if a <= b { (true, (a, b)) } else { (false, (b, a)) })
}

/// The rows of a term between two placed elements: per row the residual and the covectors by the twists of the first
/// and the second element, handed to `out`.
///
/// # Parameters
/// - `first`, `second`: the elements where they lie.
/// - `lever`: the lever of angular residuals.
/// - `value`: what the measure is held at (the target, or the active bound of a limit).
/// - `feet`: the feet and curves of the solve; a foot on a surface is updated to where it is found.
///
/// # Cost
/// O(1); a foot on a free surface or curve its search. No allocation.
pub(crate) fn evaluate(
    measure: Measure,
    first: &MateElement,
    second: &MateElement,
    lever: f64,
    value: f64,
    feet: &mut Feet,
    out: &mut impl FnMut(f64, Covector, Covector),
) {
    let (p, q) = (first.origin, second.origin);
    match measure {
        Measure::Offset(which) => {
            let directions: &[Vec3] = match which {
                Offsets::Full => &[second.across[0], second.across[1], second.axis],
                Offsets::Across => &second.across,
                Offsets::Along => std::slice::from_ref(&second.axis),
                Offsets::First => std::slice::from_ref(&second.across[0]),
                Offsets::Second => std::slice::from_ref(&second.across[1]),
            };
            for &e in directions {
                let (mut cf, mut cs) = (Covector::default(), Covector::default());
                cf.add_point(p, e);
                cs.add_point(q, -e);
                cs.add_direction(e, p - q);
                out((p - q).dot(e) - value, cf, cs);
            }
        }
        Measure::Radial => {
            let d = second.axis;
            let offset = p - q;
            let along = offset.dot(d);
            let across = offset - d * along;
            let rho = across.length();
            let m = unit_or(across, rho, second.across[0]);
            let (mut cf, mut cs) = (Covector::default(), Covector::default());
            cf.add_point(p, m);
            cs.add_point(q, -m);
            cs.add_direction(d, m * -along);
            out(rho - value, cf, cs);
        }
        Measure::Distance => {
            let offset = p - q;
            let rho = offset.length();
            let m = unit_or(offset, rho, second.axis);
            let (mut cf, mut cs) = (Covector::default(), Covector::default());
            cf.add_point(p, m);
            cs.add_point(q, -m);
            out(rho - value, cf, cs);
        }
        Measure::Turn { sign } => turn(first.axis, second, sign, lever, out),
        Measure::Angle { sign, complement } => {
            let (theta, nu) = angle(first.axis, second.axis * sign, second.across[0]);
            let (m, g) = if complement {
                (FRAC_PI_2 - theta, -nu)
            } else {
                (theta, nu)
            };
            let (mut cf, mut cs) = (Covector::default(), Covector::default());
            cf.add_turn(g * lever);
            cs.add_turn(g * -lever);
            out(lever * (m - value), cf, cs);
        }
        Measure::Cone { half_angle } => {
            let (sin, cos) = pm_numerics::sin_cos(half_angle);
            let d = second.axis;
            let offset = p - q;
            let h = offset.dot(d);
            let across = offset - d * h;
            let rho = across.length();
            let m = unit_or(across, rho, second.across[0]);
            let g = m * cos - d * sin;
            let (mut cf, mut cs) = (Covector::default(), Covector::default());
            cf.add_point(p, g);
            cs.add_point(q, -g);
            cs.add_direction(d, m * (-h * cos) - offset * sin);
            out(rho * cos - h * sin - value, cf, cs);
        }
        Measure::Spine { major } => {
            let d = second.axis;
            let offset = p - q;
            let h = offset.dot(d);
            let across = offset - d * h;
            let rho = across.length();
            let m = unit_or(across, rho, second.across[0]);
            let from_spine = m * (rho - major) + d * h;
            let delta = from_spine.length();
            let u = unit_or(from_spine, delta, m);
            // The nearest point of the spine moves with the torus; along the spine the distance is stationary.
            let (mut cf, mut cs) = (Covector::default(), Covector::default());
            cf.add_point(p, u);
            cs.add_point(q + m * major, -u);
            out(delta - value, cf, cs);
        }
        Measure::Surface { foot, follows } => {
            let ElementForm::Surface { faces } = &second.form else {
                unreachable!("a measure of a surface is compiled for an element of faces")
            };
            let origin = second.to_frame(p);
            let follower = match follows {
                Follows::Point => Follower::Point(origin),
                Follows::Line => Follower::Line {
                    origin,
                    direction: second.direction_to_frame(first.axis),
                },
            };
            let contact = feet.on_faces(foot).follow(faces, follower, lever);
            let (q, s) = (second.from_frame(contact.point), second.from_frame(contact.at));
            let n = second.direction_from_frame(contact.normal);
            // The foot is stationary in the parameters of the faces and of the line: it moves the residual in the
            // second order only.
            let (mut cf, mut cs) = (Covector::default(), Covector::default());
            cf.add_point(q, n);
            cs.add_point(s, -n);
            cs.add_direction(n, q - s);
            out((q - s).dot(n) - value, cf, cs);
        }
        Measure::Path { foot } => {
            let chain = path_of(second);
            let (at, tangent) = feet.on_curves(foot).follow(chain, second.to_frame(p));
            across_tangent(p, second, at.at, tangent, value, out);
        }
        Measure::PathLength { foot, share } => {
            let (place, total, along) = path_place(p, second, feet.on_curves(foot));
            let target = if share { value * total } else { value };
            let residual = match path_of(second).is_closed() {
                true => unroll(place - target, 0.0, total),
                false => place - target,
            };
            out(residual, along_covector(p, along, 1.0), along_covector(p, along, -1.0));
        }
        Measure::PathDepth { foot } => {
            let (place, total, along) = path_place(p, second, feet.on_curves(foot));
            // From the start in the first half, from the end in the second; at the middle both are the same depth.
            let (depth, sign) = match compare_exact(
                place,
                total - place,
                "the lengths to both ends, either of which gives the depth where they are equal",
            ) {
                Ordering::Less | Ordering::Equal => (place, 1.0),
                Ordering::Greater => (total - place, -1.0),
            };
            out(
                depth - value,
                along_covector(p, along, sign),
                along_covector(p, along, -sign),
            );
        }
        Measure::Frames => frames(first, second, lever, out),
        Measure::Spin { sign, reference, from } => spin(first, second, sign, reference, from, lever, value, out),
        Measure::Travel { from } => {
            let e = second.axis;
            let (mut cf, mut cs) = (Covector::default(), Covector::default());
            cf.add_point(p, e);
            cs.add_point(q, -e);
            cs.add_direction(e, p - q);
            out((p - q).dot(e) - from - value, cf, cs);
        }
    }
}

/// The vector a turn of `first` is measured from, for its reference `reference` and the second element `second`:
/// not projected across the turning axis.
fn reference_of(reference: Reference, first: &MateElement, second: &MateElement) -> Vec3 {
    match reference {
        Reference::Centres => unreachable!("the line of centres is decided when the solve starts the measure"),
        Reference::Normal => first.axis.cross(second.axis),
        Reference::Offset => second.origin - first.origin,
        Reference::Axis => second.axis,
        Reference::Across => second.across[0],
        Reference::Fixed(direction) => direction,
    }
}

/// The row of [`Measure::Spin`]: the turn τ = atan2(r · (f × u), r · f) of the first direction across f of `first`
/// about u = `sign` · its axis from the reference r, which f ⊥ u lets stay unprojected; less `from`, wrapped into
/// (−π, π], less `value`, times `lever`. Its gradient dτ = w · dr + ω₁ · (w × r) with w = (x · (f × u) − y · f) / ρ²,
/// x = r · f, y = r · (f × u), ρ² = x² + y², and dr by the reference: fixed in the second (its axis, its direction
/// across), the offset of the points, the common normal of both axes, or nothing for a fixed direction. Where ρ² is
/// 0 (a reference along the axis) the row has no gradient.
#[allow(clippy::too_many_arguments)]
fn spin(
    first: &MateElement,
    second: &MateElement,
    sign: f64,
    reference: Reference,
    from: f64,
    lever: f64,
    value: f64,
    out: &mut impl FnMut(f64, Covector, Covector),
) {
    let (u, f) = (first.axis * sign, first.across[0]);
    let r = reference_of(reference, first, second);
    let fu = f.cross(u);
    let (x, y) = (r.dot(f), r.dot(fu));
    let rho2 = x * x + y * y;
    let (mut cf, mut cs) = (Covector::default(), Covector::default());
    match compare_exact(
        rho2,
        0.0,
        "a sum of squares, 0 only where the reference lies along the axis",
    ) {
        Ordering::Greater => {
            let w = (fu * x - f * y) * (lever / rho2);
            cf.add_turn(w.cross(r));
            match reference {
                Reference::Axis | Reference::Across => cs.add_turn(r.cross(w)),
                Reference::Offset => {
                    cs.add_point(second.origin, w);
                    cf.add_point(first.origin, -w);
                }
                Reference::Normal => {
                    let (a, b) = (first.axis, second.axis);
                    cf.add_turn(a.cross(b.cross(w)));
                    cs.add_turn(b.cross(w.cross(a)));
                }
                Reference::Fixed(_) => {}
                Reference::Centres => unreachable!("the line of centres is decided when the solve starts the measure"),
            }
        }
        Ordering::Equal | Ordering::Less => {}
    }
    out(lever * (unroll(atan2(y, x) - from, 0.0, TAU) - value), cf, cs);
}

/// The place of the point `p` on the path `second` at its foot `found`, followed to it: the length of the path from its
/// start to the foot, plus the offset of the point from the foot along the tangent there, which is 0 inside the path
/// and the overshoot beyond an end, where the foot stays; with the whole length and the tangent in the direction of
/// travel. A length that does not converge marks the foot lost and counts as the length up to its piece.
fn path_place(p: Vec3, second: &MateElement, found: &mut ChainFoot) -> (f64, f64, Vec3) {
    let chain = path_of(second);
    let (at, tangent) = found.follow(chain, second.to_frame(p));
    let length = found.length(chain).unwrap_or_else(|_| {
        found.lost = true;
        found.length_to_piece()
    });
    let (at, along) = (second.from_frame(at.at), second.direction_from_frame(tangent));
    (length + (p - at).dot(along), found.total(), along)
}

/// The covector of a place along a path by the twist of one element: the place grows at the speed 1 with the motion
/// of the point along `along` relative to the path, times `sign` (the first element +1, the path −1, each times the
/// sign of the measure). The motion of the foot along a curved piece is left out, as the rows of a curve leave it.
fn along_covector(p: Vec3, along: Vec3, sign: f64) -> Covector {
    let mut covector = Covector::default();
    covector.add_point(p, along * sign);
    covector
}

/// The chain of curves of the element of a path or a free curve.
fn path_of(element: &MateElement) -> &CurveChain {
    element
        .chain()
        .expect("a measure of a chain of curves is compiled for the element of a path or a free curve")
}

/// The two rows of the offsets of the point `p` from the point `at` of a curve of `second` (in its frame's
/// coordinates) across the curve's tangent `tangent` there, less `value`: the directions across chosen in the frame of
/// the element so that they turn with it.
fn across_tangent(
    p: Vec3,
    second: &MateElement,
    at: Vec3,
    tangent: Vec3,
    value: f64,
    out: &mut impl FnMut(f64, Covector, Covector),
) {
    let at = second.from_frame(at);
    let tangent = unit_or(tangent, tangent.length(), Vec3::Z);
    let normal = tangent.any_perpendicular();
    for local in [normal, tangent.cross(normal)] {
        let e = second.direction_from_frame(local);
        let (mut cf, mut cs) = (Covector::default(), Covector::default());
        cf.add_point(p, e);
        cs.add_point(at, -e);
        cs.add_direction(e, p - at);
        out((p - at).dot(e) - value, cf, cs);
    }
}

/// `v` / `length`, `fallback` for the zero vector, which has no direction (the one-sided limit fixed in the second
/// element).
fn unit_or(v: Vec3, length: f64, fallback: Vec3) -> Vec3 {
    match compare_exact(
        length,
        0.0,
        "a length is 0 only for the zero vector; any other has a direction",
    ) {
        Ordering::Greater => v * (1.0 / length),
        Ordering::Equal | Ordering::Less => fallback,
    }
}

/// The angle between the unit directions `a` and `b`, in [0, π], and its gradient by a turn of `a` (by a turn of `b`
/// it is the negative): the unit axis b × a / |b × a|; within the angular resolution of 0 and π, where it has none, its
/// limit as `a` tilts towards `across` (a unit direction across `b`), b × across.
fn angle(a: Vec3, b: Vec3, across: Vec3) -> (f64, Vec3) {
    let cross = b.cross(a);
    let sin = cross.length();
    let theta = atan2(sin, a.dot(b));
    let nu = match classify(sin, ANGULAR_RESOLUTION) {
        Comparison::Greater => cross * (1.0 / sin),
        Comparison::Within | Comparison::Less => b.cross(across),
    };
    (theta, nu)
}

/// The two rows of the turn of the unit direction `a` (of the first element) onto `sign` times the axis of `second`:
/// the rotation vector ρ = θ·ν that turns s·b into a, by its components along the two directions across `second`,
/// times `lever`.
///
/// With a = cos θ·b + sin θ·m, ν = b × m, the gradient of ρ by a turn w of `a` is ν·νᵀ + θ·m·(cot θ·mᵀ − bᵀ); by a
/// turn of `second` its negative. At θ = 0 it is the projection across b. At θ = π (the directions opposed, which a
/// turn about any axis across undoes) the transverse part grows without bound; there the rows turn about the axis
/// across from the first direction across of `second`, the one-sided limit without the transverse part.
fn turn(a: Vec3, second: &MateElement, sign: f64, lever: f64, out: &mut impl FnMut(f64, Covector, Covector)) {
    let b = second.axis * sign;
    let across = second.across;
    let (x, y) = (a.dot(across[0]), a.dot(across[1]));
    let cos = a.dot(b);
    let sin = Vec2::new(x, y).length();
    let theta = atan2(sin, cos);
    let emit = |out: &mut dyn FnMut(f64, Covector, Covector), residual: f64, gradient: Vec3| {
        let mut cf = Covector::default();
        cf.add_turn(gradient * lever);
        out(residual * lever, cf, cf.negated());
    };
    let opposed = compare_exact(
        cos,
        0.0,
        "within the angular resolution of 0 or π the cosine is ±1 to rounding",
    );
    match (classify(sin, ANGULAR_RESOLUTION), opposed) {
        (Comparison::Greater, _) => {
            let m = (across[0] * x + across[1] * y) * (1.0 / sin);
            let nu = b.cross(m);
            let k = theta * cos / sin;
            for e in across {
                let gradient = nu * nu.dot(e) + (m * k - b * theta) * m.dot(e);
                emit(out, theta * nu.dot(e), gradient);
            }
        }
        (Comparison::Within | Comparison::Less, Ordering::Greater | Ordering::Equal) => {
            // The angle is below the angular resolution: ρ = b × a to its first order, the gradient the projection.
            let rho = b.cross(a);
            for e in across {
                emit(out, rho.dot(e), e);
            }
        }
        (Comparison::Within | Comparison::Less, Ordering::Less) => {
            let nu = b.cross(across[0]);
            for e in across {
                emit(out, theta * nu.dot(e), nu * nu.dot(e));
            }
        }
    }
}

/// The three rows of the turn of the frame of `first` onto that of `second`: the rotation vector ρ of F₂ᵀ·F₁ (the
/// frames as matrices of their directions across and their axis), times `lever`. By a turn w of the first,
/// dρ = J(ρ)⁻¹·F₂ᵀ·w; by a turn of the second its negative.
fn frames(first: &MateElement, second: &MateElement, lever: f64, out: &mut impl FnMut(f64, Covector, Covector)) {
    let f1 = Mat3::from_columns(first.across[0], first.across[1], first.axis);
    let f2 = Mat3::from_columns(second.across[0], second.across[1], second.axis);
    let rho = (f2.transposed() * f1).rotation_vector();
    let map = Mat3::rotation_jacobian_inverse(rho) * f2.transposed();
    for k in 0..3 {
        let mut cf = Covector::default();
        cf.add_turn(map.row(k) * lever);
        out(rho[k] * lever, cf, cf.negated());
    }
}
