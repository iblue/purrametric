//! The equations of mates: per kind of mate and pair of elements the rows of the case tables, built from a few
//! measures between two elements, each with its residual and its analytic gradient by the motions of both elements.
//!
//! A mate is compiled once per solve into terms ([`compile`]): which measure, which of its two elements is the first,
//! and what the measure is held at (a target, or a range for a limit). A term evaluates its rows from the elements
//! where they lie ([`evaluate`]): per row the residual, in mm (a distance directly, an angle times the lever of
//! the mate), and covectors by the twists of the two elements ([`Covector`]).
//!
//! Where an equation is a norm (the distance of two points, of a point from an axis), its level set at 0 has more rows
//! than the norm: a distance of 0 within the linear resolution compiles to the offsets whose norm it is, and so does
//! an angle of 0 or π within the angular resolution to the turn of one direction onto the other. Where a measure has
//! no gradient (a point on the axis it is measured from, two directions exactly opposed that are to agree), the
//! gradient is the one-sided limit towards the first direction across of the second element, fixed in it.

use std::cmp::Ordering;
use std::f64::consts::{FRAC_PI_2, PI};

use pm_geometric_algorithms::PreparedCurve;
use pm_geometry::{CurveEval, SurfaceEval};
use pm_numerics::{
    ANGULAR_RESOLUTION, Comparison, LINEAR_RESOLUTION, Mat3, Minimum, Vec2, Vec3, atan2, classify, compare_exact,
    compare_with_tolerance,
};

use crate::element::{ElementForm, ElementKind, MateElement};
use crate::mate::{Alignment, MateKind, Side};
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
    /// The signed distance of the first point from the second free surface along its normal at the foot (1 row).
    Surface {
        /// The slot of the foot among the feet of the solve.
        foot: usize,
    },
    /// The offsets of the first point from the second free curve across its tangent at the foot (2 rows).
    Curve {
        /// The slot of the prepared curve among those of the solve.
        curve: usize,
    },
    /// The turn of the frame of the first onto that of the second: the rotation vector of F₂ᵀ·F₁ (3 rows, angles).
    Frames,
}

impl Measure {
    /// The number of rows.
    pub fn rows(&self) -> usize {
        match self {
            Measure::Offset(Offsets::Full) | Measure::Frames => 3,
            Measure::Offset(Offsets::Across) | Measure::Turn { .. } | Measure::Curve { .. } => 2,
            Measure::Offset(Offsets::Along)
            | Measure::Radial
            | Measure::Distance
            | Measure::Angle { .. }
            | Measure::Cone { .. }
            | Measure::Spine { .. }
            | Measure::Surface { .. } => 1,
        }
    }

    /// True for a measure of angles, whose residuals are angles times the lever.
    pub fn is_angular(&self) -> bool {
        matches!(self, Measure::Turn { .. } | Measure::Angle { .. } | Measure::Frames)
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

/// A term of a mate: a measure between its two elements and what it is held at.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Term {
    /// The measure.
    pub measure: Measure,
    /// The first element of the measure is the mate's first reference (else its second).
    pub a_first: bool,
    /// The value or the range.
    pub hold: Hold,
}

/// The rows of a mate: its terms, and the lever of its angular residuals.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct Compiled {
    /// The terms in the order of their rows.
    pub terms: Vec<Term>,
    /// The lever: the larger lever of the two occurrences, in mm.
    pub lever: f64,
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

/// The scratch of the evaluation of a solve: the feet on free surfaces, and the prepared free curves.
pub(crate) struct Feet {
    /// The (u, v) of each foot on a surface: the start of the next search.
    pub surface: Vec<Vec2>,
    /// The prepared curves.
    pub curves: Vec<PreparedCurve>,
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

/// Compiles a mate of `kind` between the elements `a` and `b` (in any coordinates; only their forms and measures are
/// read) into its terms, by the case tables.
///
/// # Parameters
/// - `alignment`: the alignment of the directions, aligned where none is set.
/// - `side`: the side of a signed distance or a tangency, positive where none is set.
/// - `limits`: the range of the measure of a distance or an angle instead of its value.
/// - `lever`: the larger lever of the two occurrences, > 0.
///
/// # Errors
/// [`CompileError::Unsupported`] for a pair outside the tables of the kind; [`CompileError::RadiiDiffer`] for round
/// elements to coincide whose radii differ beyond the sum of their tolerances (half-angles: over the lever);
/// [`CompileError::AngleOutOfRange`] for an angle between a line and a plane above π/2.
///
/// # Cost
/// O(1), one allocation.
pub(crate) fn compile(
    kind: &MateKind,
    alignment: Option<Alignment>,
    side: Option<Side>,
    limits: Option<(f64, f64)>,
    a: &MateElement,
    b: &MateElement,
    lever: f64,
) -> Result<Compiled, CompileError> {
    let s = alignment.map_or(1.0, Alignment::sign);
    let sd = side.map_or(1.0, Side::sign);
    let (ka, kb) = (a.kind(), b.kind());
    let unsupported = Err(CompileError::Unsupported(ka, kb));
    let mut terms = Vec::new();
    // A term with `first` the element of kind `first_kind` among the two.
    let term = |measure: Measure, a_first: bool, hold: Hold| Term { measure, a_first, hold };
    match kind {
        MateKind::Coincident { .. } => {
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
                    terms.push(term(Measure::Surface { foot: 0 }, first_a, at0));
                }
                (ElementKind::Point, ElementKind::Curve) => {
                    terms.push(term(Measure::Curve { curve: 0 }, first_a, at0));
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
        MateKind::Concentric { .. } => {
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
        MateKind::Parallel { .. } | MateKind::Perpendicular { .. } | MateKind::Angle { .. } => {
            let (Some(da), Some(db)) = (direction(as_seen_by(ka, kb)), direction(as_seen_by(kb, ka))) else {
                return unsupported;
            };
            // The line first where a line meets a plane.
            let a_first = !(da == Direction::Plane && db == Direction::Line);
            let mixed = da != db;
            let at0 = Hold::At(0.0);
            match (kind, mixed) {
                (MateKind::Parallel { .. }, false) | (MateKind::Perpendicular { .. }, true) => {
                    terms.push(term(Measure::Turn { sign: s }, a_first, at0));
                }
                (MateKind::Parallel { .. }, true) | (MateKind::Perpendicular { .. }, false) => {
                    terms.push(term(
                        Measure::Angle {
                            sign: 1.0,
                            complement: false,
                        },
                        a_first,
                        Hold::At(FRAC_PI_2),
                    ));
                }
                (&MateKind::Angle { angle, .. }, _) => {
                    terms.push(angle_term(angle, limits, mixed, s, a_first)?);
                }
                _ => unreachable!("the kinds of directions are matched above"),
            }
        }
        MateKind::Distance { distance, .. } => {
            let (ca, cb) = (core(ka), core(kb));
            let (ea, eb) = (as_seen_by(ca, cb), as_seen_by(cb, ca));
            let Some((first_a, pair)) = ordered(ea, eb) else {
                return unsupported;
            };
            let (value, ranged) = match limits {
                Some((min, max)) => (min, Some((min, max))),
                None => (*distance, None),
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
        MateKind::Tangent { .. } => {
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
                    terms.push(term(Measure::Surface { foot: 0 }, first_a, at0));
                }
                (ElementKind::Sphere, ElementKind::Surface) => {
                    terms.push(term(
                        Measure::Surface { foot: 0 },
                        first_a,
                        Hold::At(sd * radius(first)),
                    ));
                }
                _ => return unsupported,
            }
        }
        MateKind::Lock { .. } => {
            let at0 = Hold::At(0.0);
            terms.push(term(Measure::Frames, true, at0));
            terms.push(term(Measure::Offset(Offsets::Full), true, at0));
        }
    }
    Ok(Compiled { terms, lever })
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
) -> Result<Term, CompileError> {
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
        return Ok(Term {
            measure,
            a_first,
            hold: Hold::Within(min, max),
        });
    }
    // The angle between the two directions themselves, where the measure has no gradient.
    let between = if mixed { FRAC_PI_2 - angle } else { angle };
    let turn = |sign: f64| Term {
        measure: Measure::Turn { sign },
        a_first,
        hold: Hold::At(0.0),
    };
    let at_zero = compare_with_tolerance(between, 0.0, ANGULAR_RESOLUTION);
    let at_pi = compare_with_tolerance(between, PI, ANGULAR_RESOLUTION);
    Ok(match (at_zero, at_pi) {
        (Comparison::Within, _) => turn(s),
        (_, Comparison::Within) => turn(-s),
        _ => Term {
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
        Measure::Surface { foot } => {
            let ElementForm::Surface {
                surface,
                region,
                facing,
            } = &second.form
            else {
                unreachable!("a measure of a surface is compiled for an element of a free surface")
            };
            let local = second.to_frame(p);
            let start = feet.surface[foot];
            // Where the search fails, the foot stays where it was: the distance along the normal there.
            let uv = match surface.foot_within(local, start, *region, LINEAR_RESOLUTION) {
                Ok(Minimum::Stationary(uv) | Minimum::OnBounds(uv)) => uv,
                Err(_) => start,
            };
            feet.surface[foot] = uv;
            let s = second.from_frame(surface.eval(uv.x, uv.y));
            let n = second.direction_from_frame(surface.normal(uv.x, uv.y) * *facing);
            let (mut cf, mut cs) = (Covector::default(), Covector::default());
            cf.add_point(p, n);
            cs.add_point(s, -n);
            cs.add_direction(n, p - s);
            out((p - s).dot(n) - value, cf, cs);
        }
        Measure::Curve { curve } => {
            let ElementForm::Curve { curve: c, .. } = &second.form else {
                unreachable!("a measure of a curve is compiled for an element of a free curve")
            };
            let local = second.to_frame(p);
            let (t, _) = feet.curves[curve].project(local);
            let at = second.from_frame(c.eval(t));
            // The directions across the tangent, chosen in the frame of the element so that they turn with it.
            let tangent = c.derivative(t);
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
        Measure::Frames => frames(first, second, lever, out),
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
