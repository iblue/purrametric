//! The pattern features: copies of the seed (bodies or features, [`crate::Seed`]) at the instances of a linear pattern
//! (along one or two directions) or of a circular pattern (about an axis, in one or two arms). The seed, the instance
//! (1, 1), is the original; every other instance is a copy of it moved by the rigid motion of the instance: a body of
//! its own per body, the seed features regenerated again there, or with Geometry pattern what the seed features built.
//!
//! **Instances.** An instance has an index (i, j), each counted from 1 at the seed along a direction, and a rigid
//! motion. The name of an instance depends only on its index, never on the counts or on the instances skipped, so that
//! references to the faces of an instance survive a change of the counts.

use std::cmp::Ordering;
use std::f64::consts::TAU;

use pm_naming::{EntityKind, Name, Reference, Token};
use pm_numerics::{
    ANGULAR_RESOLUTION, Box3, Comparison, LINEAR_RESOLUTION, Transform, Vec3, classify, compare_exact,
    compare_with_tolerance, total_order_key,
};

use crate::axis_choice::{AxisChoice, ChosenAxis};
use crate::copies::CopyOf;
use crate::error::{FeatureError, ParameterError};
use crate::feature::Feature;
use crate::feature::FeatureHeader;
use crate::parameter::{FeatureParameter, NumberSlot, OfTwo};
use crate::plane_choice::{PLANE_EXTENT, PlaneChoice, PointChoice};
use crate::reference::{Located, Need};
use crate::regeneration::Regeneration;
use crate::seed::{InstanceCopy, Seed, SeedValue, Seeds, VariedNumber, seed_value};
use crate::state::State;

/// The index of the seed: the first instance along both directions.
pub const SEED: (u32, u32) = (1, 1);

/// An instance of a pattern: its index (along the first direction, along the second) and its rigid motion.
type Instance = ((u32, u32), Transform);

/// A linear direction as its instances are placed along it: its unit vector, its spacing and its increment.
type Step = (Vec3, f64, f64);

/// A number of the seed that changes from instance to instance: in the instance (i, j) its value in the seed plus
/// (i − 1) times the first increment plus (j − 1) times the second.
#[derive(Clone, Debug, PartialEq)]
pub struct Variation {
    /// The seed feature, or for a dimension the sketch it belongs to.
    pub feature: Name,
    /// The number ([`VariedNumber`]).
    pub number: VariedNumber,
    /// The increments per instance along the first and along the second direction or arm.
    pub increments: (f64, f64),
}

/// The numbers and the place one instance has instead of those its variations and its spacing give it.
#[derive(Clone, Debug, PartialEq)]
pub struct ModifiedInstance {
    /// The index of the instance.
    pub index: (u32, u32),
    /// The seed feature or sketch, its number and the value in this instance.
    pub values: Vec<(Name, VariedNumber, f64)>,
    /// Its place along the first and the second direction or arm, from the seed, in mm or rad, where it has one of its
    /// own instead of the one of [`position`]; for an instance of one arm of a circular pattern the place along its
    /// arm.
    pub place: (Option<f64>, Option<f64>),
}

/// Instances to vary: numbers of seed features that change from instance to instance, and instances with numbers or a
/// place of their own. Numbers only for features as the seed; a place for every seed.
///
/// Invariant: none beyond its fields; that every feature is a seed feature with that parameter is checked when the
/// pattern regenerates.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Vary {
    /// The numbers that change, each with its increments.
    pub variations: Vec<Variation>,
    /// The instances with numbers of their own.
    pub modified: Vec<ModifiedInstance>,
}

impl Vary {
    /// Whether nothing varies.
    pub fn is_empty(&self) -> bool {
        self.variations.is_empty() && self.modified.is_empty()
    }

    /// The place of the instance `index` along direction or arm `along` (0 the first, 1 the second): its own, if a
    /// modified instance gives one, else the place of its index there ([`position`]) with `spacing` and `increment`.
    fn place(&self, index: (u32, u32), along: usize, spacing: f64, increment: f64) -> f64 {
        let own = self
            .modified
            .iter()
            .find(|m| m.index == index)
            .and_then(|m| if along == 0 { m.place.0 } else { m.place.1 });
        let at = if along == 0 { index.0 } else { index.1 };
        own.unwrap_or_else(|| position(at, spacing, increment))
    }

    /// The numbers of the seed in the instance `index`: per variation its value in the seed (of `features` in
    /// `state`, [`seed_value`]) plus the increments times the index less 1, then the values of a modified instance in
    /// their place.
    ///
    /// # Errors
    /// Those of [`seed_value`].
    fn values(
        &self,
        features: &[&Feature],
        state: &State,
        index: (u32, u32),
    ) -> Result<Vec<SeedValue>, ParameterError> {
        let mut values = Vec::new();
        for v in &self.variations {
            let value = seed_value(features, state, &v.feature, &v.number)?
                + f64::from(index.0 - 1) * v.increments.0
                + f64::from(index.1 - 1) * v.increments.1;
            values.push((v.feature.clone(), v.number.clone(), value));
        }
        for modified in &self.modified {
            for (feature, number, value) in &modified.values {
                seed_value(features, state, feature, number)?;
                if modified.index == index {
                    values.retain(|(f, n, _)| !(f == feature && n == number));
                    values.push((feature.clone(), number.clone(), *value));
                }
            }
        }
        Ok(values)
    }
}

/// Where an application shows an instance of a pattern, for the user to pick it as one to skip.
///
/// Invariant: `index` is an instance of the layout other than the seed. Established by [`PatternFeature::markers`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct InstanceMarker {
    /// The index of the instance: along the first direction, along the second.
    pub index: (u32, u32),
    /// The image of the centre of the box of the bodies under the motion of the instance.
    pub point: Vec3,
}

/// What the instances of a pattern are placed by: the seed, its box ([`Seeds::bounds`]), and every instance of the
/// layout in the order of their indices, the seed first.
struct Placed<'f> {
    seeds: Seeds<'f>,
    bounds: Box3,
    instances: Vec<Instance>,
    /// Per linear direction its unit vector, spacing and increment; none for a circular pattern.
    steps: Vec<Step>,
}

/// One direction of a linear pattern: where it runs, how far apart its instances lie and how many there are.
///
/// Invariant: none beyond its fields; a spacing above 0 and a count of at least 1 are checked when the pattern
/// regenerates, so that a wrong value is a failure the user can repair.
#[derive(Clone, Debug, PartialEq)]
pub struct LinearDirection {
    /// The direction: of a line its direction, of a plane or a planar face its normal (`AxisChoice::chosen`).
    pub direction: AxisChoice,
    /// Reverses the direction.
    pub flip: bool,
    /// The distance between neighbouring instances, in mm; up to a reference only if it is the number given.
    pub spacing: f64,
    /// The number of instances along the direction, the seed included; up to a reference only if it is the number
    /// given.
    pub count: u32,
    /// Up to a reference: the last instance lies at the reference, less an offset, and the number not given follows
    /// from it; none for spacing and instances as given.
    pub up_to: Option<UpTo>,
    /// The increment of the spacing from one pair of neighbours to the next, in mm, 0 for none ([`position`]); only
    /// with spacing and instances.
    pub increment: f64,
    /// Vary sketch: the direction is a dimension of a sketch the seed features use ([`AxisChoice::Dimension`]), and
    /// an instance does not move that sketch along it but solves it again with the dimension larger by the distance the
    /// instance lies along the direction, so that what the sketch holds to (fixed or derived geometry) shapes each
    /// instance.
    pub vary_sketch: bool,
}

impl LinearDirection {
    /// The references of the direction, in their order: the object of the direction if it is no base axis, then
    /// the reference it reaches up to and the point of the seed it is measured from, where given.
    fn references(&self) -> Vec<&Reference> {
        let up_to = self
            .up_to
            .iter()
            .flat_map(|u| std::iter::once(&u.reference).chain(&u.from));
        self.direction.reference().into_iter().chain(up_to).collect()
    }

    /// The references of the direction to write, in the order of [`LinearDirection::references`].
    fn references_mut(&mut self) -> Vec<&mut Reference> {
        let up_to = self
            .up_to
            .iter_mut()
            .flat_map(|u| std::iter::once(&mut u.reference).chain(u.from.as_mut()));
        self.direction.reference_mut().into_iter().chain(up_to).collect()
    }
}

/// Which number of a direction up to a reference the user gives; the other follows from the reference.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum UpToGiven {
    /// The spacing: as many instances as fit up to the reference.
    Spacing,
    /// The count: the instances spread from the seed to the reference.
    Count,
}

/// Where the last instance of a linear direction lies: at a reference, less an offset.
///
/// The length L is the distance from the point of the seed p along the direction d up to the reference: to a point q,
/// L = (q − p) · d; to a plane through q with the normal m, L = ((q − p) · m) / (d · m). The last instance lies at
/// L − offset (L + offset with `reverse_offset`). With the spacing s given, the count is ⌊(L − offset) / s⌋ + 1, an
/// instance exactly at the end (within the linear resolution) included; with the count n given, the spacing is
/// (L − offset) / (n − 1).
///
/// Invariant: none beyond its fields; checked when the pattern regenerates.
#[derive(Clone, Debug, PartialEq)]
pub struct UpTo {
    /// The reference: a vertex or a point of a sketch, a planar face or a construction plane, resolved with
    /// [`Need::One`].
    pub reference: Reference,
    /// The distance of the last instance from the reference, in mm, 0 or above.
    pub offset: f64,
    /// Takes the offset beyond the reference instead of before it.
    pub reverse_offset: bool,
    /// Which number is given.
    pub given: UpToGiven,
    /// The point of the seed the length is measured from: a vertex or a point of a sketch ([`PointChoice::KINDS`]);
    /// none for the centre of the box of the seed.
    pub from: Option<Reference>,
}

impl UpTo {
    /// The kinds of objects a reference takes: a point (vertex, point of a sketch) or a plane (face, construction
    /// plane).
    pub const KINDS: [EntityKind; 4] = [
        EntityKind::Vertex,
        EntityKind::SketchPoint,
        EntityKind::Face,
        EntityKind::Plane,
    ];
}

/// The reference of an [`UpTo`] resolved: a point, or a plane by a point on it and its unit normal; and the point of
/// the seed, if one is chosen. Made by the pattern feature when it resolves its references; a layout without a
/// direction up to a reference ([`PatternLayout::instances`]) takes none.
#[derive(Clone, Copy, Debug)]
pub struct Reach {
    target: Target,
    from: Option<Vec3>,
}

/// What a direction reaches up to.
#[derive(Clone, Copy, Debug)]
enum Target {
    Point(Vec3),
    Plane { point: Vec3, normal: Vec3 },
}

/// How the instances of an arm of a circular pattern are spaced.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum AngularSpacing {
    /// The angle between neighbouring instances, in rad.
    Instance(f64),
    /// The total angle the instances are spread over evenly, in rad, the last at its end; a full turn is closed, so
    /// that its end is the seed and the instances divide it into equal parts.
    Equal(f64),
}

/// One arm of a circular pattern: how its instances are spaced and how many there are.
///
/// Invariant: none beyond its fields; checked when the pattern regenerates, as for [`LinearDirection`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CircularDirection {
    /// The spacing of the instances.
    pub spacing: AngularSpacing,
    /// The number of instances in the arm, the seed included.
    pub count: u32,
    /// The increment of the angle from one pair of neighbours to the next, in rad, 0 for none ([`position`]); only
    /// with instance spacing.
    pub increment: f64,
}

/// The second arm of a circular pattern, which turns the other way.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum CircularSecond {
    /// The same spacing and count as the first arm: a pattern symmetric about the seed.
    Symmetric,
    /// A spacing and count of its own.
    Own(CircularDirection),
}

/// Where the instances of a pattern lie.
///
/// | Layout | Instances | Motion of (i, j) |
/// |---|---|---|
/// | linear, one direction | (i, 1) | translation by (i − 1) · s₁ · d₁ |
/// | linear, two directions | every (i, j) | translation by (i − 1) · s₁ · d₁ + (j − 1) · s₂ · d₂ |
/// | linear, two directions, seed only | (i, 1) and (1, j) | as above |
/// | circular, one arm | (i, 1) | rotation about the axis by (i − 1) · Δ₁ |
/// | circular, two arms | (i, 1) and (1, j) | (1, j): rotation by −(j − 1) · Δ₂ |
#[derive(Clone, Debug, PartialEq)]
pub enum PatternLayout {
    /// Along one or two directions.
    Linear {
        /// The first direction.
        first: LinearDirection,
        /// The second direction, if any.
        second: Option<LinearDirection>,
        /// With a second direction: copy only the seed along it, not the instances of the first direction.
        seed_only: bool,
    },
    /// About an axis.
    Circular {
        /// The axis: a line ([`ChosenAxis::Line`]); the turn is right-handed about its direction.
        axis: AxisChoice,
        /// Reverses the sense of the turn.
        flip: bool,
        /// The first arm.
        first: CircularDirection,
        /// The second arm, turning the other way, if any.
        second: Option<CircularSecond>,
    },
}

impl PatternLayout {
    /// The kind of the feature: [`Token::LinearPattern`] or [`Token::CircularPattern`].
    pub fn kind(&self) -> Token {
        match self {
            PatternLayout::Linear { .. } => Token::LinearPattern,
            PatternLayout::Circular { .. } => Token::CircularPattern,
        }
    }

    /// The references of the layout, in their order: per linear direction those of [`LinearDirection::references`],
    /// or the object of the axis if it is no base axis.
    fn references(&self) -> Vec<&Reference> {
        match self {
            PatternLayout::Linear { first, second, .. } => std::iter::once(first)
                .chain(second)
                .flat_map(LinearDirection::references)
                .collect(),
            PatternLayout::Circular { axis, .. } => axis.reference().into_iter().collect(),
        }
    }

    /// The references of the layout to write, in the order of [`PatternLayout::references`].
    fn references_mut(&mut self) -> Vec<&mut Reference> {
        match self {
            PatternLayout::Linear { first, second, .. } => std::iter::once(first)
                .chain(second.as_mut())
                .flat_map(LinearDirection::references_mut)
                .collect(),
            PatternLayout::Circular { axis, .. } => axis.reference_mut().into_iter().collect(),
        }
    }

    /// Every instance of the layout with its rigid motion, in the order of their indices (the seed first), skipped
    /// ones included: which take part in the copies and in the check for coinciding instances is the caller's to
    /// decide. The one computation of the motions of a pattern, for the pattern feature and for every other pattern
    /// of copies (the components of an assembly), which resolve the directions or the axis each in their own way.
    ///
    /// | Layout | Motion of (i, j) |
    /// |---|---|
    /// | linear | translation by the place of i along the first direction plus that of j along the second |
    /// | circular | rotation about the axis by the place of i along the first arm, or of j against the second |
    ///
    /// The place of an index is that of a modified instance of `vary` where it gives one, else the spacing times the
    /// index less 1 plus the increments ([`Vary`]).
    ///
    /// # Parameters
    /// - `axes`: per direction of a linear layout, or the axis of a circular one, what it resolved to
    ///   ([`AxisChoice`]: a line, a normal, or nothing) and the name of its object for an error, none for a base
    ///   axis; in the order of the directions.
    /// - `seed`: the box of what the instances copy, in the coordinates of the motions: what a direction up to a
    ///   reference measures from, and the size against which two directions count as parallel.
    /// - `reaches`: per direction its reference up to which it reaches, resolved, in the order of the directions;
    ///   none where the direction has no [`UpTo`], and a missing entry counts as none.
    /// - `vary`: the instances with places of their own.
    ///
    /// # Returns
    /// The instances with their motions, and per linear direction its unit vector, spacing and increment (none for a
    /// circular layout).
    ///
    /// # Preconditions
    /// `axes` has an entry per direction of the layout; the numbers of the layout passed their check
    /// ([`ParameterError`] of a count, a spacing or an angle) before.
    ///
    /// # Errors
    /// [`ParameterError::NoDirection`], [`ParameterError::NoAxisLine`], [`ParameterError::DirectionsParallel`]; those
    /// of a direction up to a reference.
    ///
    /// # Cost
    /// O(instances log instances).
    pub fn instances(
        &self,
        axes: &[(Option<ChosenAxis>, Option<Name>)],
        seed: &Box3,
        reaches: &[Option<Reach>],
        vary: &Vary,
    ) -> Result<(Vec<Instance>, Vec<Step>), FeatureError> {
        let named = |object: Option<Name>| object.expect("only an object, never a base axis, gives no line");
        let mut instances = Vec::new();
        let mut steps = Vec::new();
        match self {
            PatternLayout::Linear {
                first,
                second,
                seed_only,
            } => {
                // Per direction its unit vector, spacing and count.
                let directions: Vec<(Vec3, f64, u32, f64)> = std::iter::once(first)
                    .chain(second)
                    .zip(axes)
                    .enumerate()
                    .map(|(k, (direction, (chosen, object)))| {
                        let reach = reaches.get(k).copied().flatten();
                        let d = match chosen {
                            Some(axis) if direction.flip => -axis.direction(),
                            Some(axis) => axis.direction(),
                            None => {
                                return Err(FeatureError::Parameter(ParameterError::NoDirection {
                                    object: named(object.clone()),
                                }));
                            }
                        };
                        let (spacing, count) =
                            numbers(direction, d, seed, reach.as_ref()).map_err(FeatureError::Parameter)?;
                        Ok((d, spacing, count, direction.increment))
                    })
                    .collect::<Result<_, _>>()?;
                steps = directions
                    .iter()
                    .map(|&(d, s, _, increment)| (d, s, increment))
                    .collect();
                let (d1, s1, n1, increment1) = directions[0];
                // Without a second direction, the instances along it are the one at its start.
                let (d2, s2, n2, increment2) = match directions.get(1) {
                    Some(&(d2, s2, n2, increment2)) => {
                        if d1.is_parallel_within(d2, seed.diagonal(), LINEAR_RESOLUTION) {
                            return Err(FeatureError::Parameter(ParameterError::DirectionsParallel));
                        }
                        (d2, s2, n2, increment2)
                    }
                    None => (Vec3::ZERO, 0.0, 1, 0.0),
                };
                for i in 1..=n1 {
                    for j in 1..=n2 {
                        if *seed_only && i > 1 && j > 1 {
                            continue;
                        }
                        let offset =
                            d1 * vary.place((i, j), 0, s1, increment1) + d2 * vary.place((i, j), 1, s2, increment2);
                        instances.push(((i, j), Transform::from_translation(offset)));
                    }
                }
            }
            PatternLayout::Circular {
                flip, first, second, ..
            } => {
                let (chosen, object) = axes[0].clone();
                let Some(line) = chosen.and_then(|axis| axis.line()) else {
                    return Err(FeatureError::Parameter(ParameterError::NoAxisLine {
                        object: named(object),
                    }));
                };
                let axis = if *flip { -line.direction() } else { line.direction() };
                let turn = |angle: f64| Transform::from_rotation_about(line.origin(), axis, angle);
                let step1 = step(first).map_err(FeatureError::Parameter)?;
                for i in 1..=first.count {
                    instances.push(((i, 1), turn(vary.place((i, 1), 0, step1, first.increment))));
                }
                let other = match second {
                    Some(CircularSecond::Symmetric) => Some(*first),
                    Some(CircularSecond::Own(direction)) => Some(*direction),
                    None => None,
                };
                if let Some(other) = other {
                    let step2 = step(&other).map_err(FeatureError::Parameter)?;
                    for j in 2..=other.count {
                        instances.push(((1, j), turn(-vary.place((1, j), 1, step2, other.increment))));
                    }
                }
            }
        }
        instances.sort_by_key(|(index, _)| *index);
        Ok((instances, steps))
    }

    /// Checks the numbers of the layout, as the user gave them: what every pattern of this layout checks before it
    /// computes its instances ([`PatternLayout::instances`]).
    ///
    /// # Errors
    /// [`ParameterError::InstanceCountZero`]; [`ParameterError::LengthNotPositive`] for a spacing,
    /// [`ParameterError::AngleNotPositive`] for an angle not above 0 (or not a finite number);
    /// [`ParameterError::AngleAboveFullTurn`] for a total angle above a full turn by more than the angular resolution.
    pub fn check(&self) -> Result<(), ParameterError> {
        match self {
            PatternLayout::Linear { first, second, .. } => {
                for direction in std::iter::once(first).chain(second) {
                    let given = direction.up_to.as_ref().map(|u| u.given);
                    if direction.count == 0 && given != Some(UpToGiven::Spacing) {
                        return Err(ParameterError::InstanceCountZero);
                    }
                    if !given_positive(direction.spacing) && given != Some(UpToGiven::Count) {
                        return Err(ParameterError::LengthNotPositive {
                            length: direction.spacing,
                        });
                    }
                    if direction.vary_sketch && direction.direction.dimension().is_none() {
                        return Err(ParameterError::VarySketchWithoutDimension);
                    }
                    if direction.up_to.is_some() && given_increment(direction.increment) {
                        return Err(ParameterError::IncrementNotApplicable);
                    }
                    if direction.up_to.is_none() {
                        let last = last_gap(direction.spacing, direction.increment, direction.count);
                        if !given_positive(last) {
                            return Err(ParameterError::LengthNotPositive { length: last });
                        }
                    }
                    if let Some(up_to) = &direction.up_to {
                        let below = !up_to.offset.is_finite()
                            || compare_exact(up_to.offset, 0.0, "an offset as the user gave it, 0 or above")
                                == Ordering::Less;
                        if below {
                            return Err(ParameterError::DistanceNegative { distance: up_to.offset });
                        }
                    }
                }
                Ok(())
            }
            PatternLayout::Circular { first, second, .. } => {
                let own = match second {
                    Some(CircularSecond::Own(direction)) => Some(direction),
                    Some(CircularSecond::Symmetric) | None => None,
                };
                for direction in std::iter::once(first).chain(own) {
                    if direction.count == 0 {
                        return Err(ParameterError::InstanceCountZero);
                    }
                    let step = step(direction)?;
                    if given_increment(direction.increment) {
                        if matches!(direction.spacing, AngularSpacing::Equal(_)) {
                            return Err(ParameterError::IncrementNotApplicable);
                        }
                        let last = last_gap(step, direction.increment, direction.count);
                        if !given_positive(last) {
                            return Err(ParameterError::AngleNotPositive { angle: last });
                        }
                    }
                }
                Ok(())
            }
        }
    }
}

/// The spacing and the count of `direction`, running along the unit vector `d` from the seed with the box `seed`: as
/// given, or up to the reference `reach` ([`UpTo`]), measured from its point of the seed or the centre of the box.
///
/// # Errors
/// [`ParameterError::ReferenceParallel`] for a plane the direction runs along (|d · m| times [`PLANE_EXTENT`] at most
/// the linear resolution); [`ParameterError::ReferenceBehind`] if the reference less the offset lies at most the linear
/// resolution ahead of the seed; [`ParameterError::TooManyInstances`] if the spacing gives more than a count holds.
fn numbers(
    direction: &LinearDirection,
    d: Vec3,
    seed: &Box3,
    reach: Option<&Reach>,
) -> Result<(f64, u32), ParameterError> {
    let (Some(up_to), Some(reach)) = (&direction.up_to, reach) else {
        return Ok((direction.spacing, direction.count));
    };
    let from = reach.from.unwrap_or_else(|| seed.center());
    let length = match reach.target {
        Target::Point(q) => (q - from).dot(d),
        Target::Plane { point, normal } => {
            if d.is_perpendicular_within(normal, PLANE_EXTENT, LINEAR_RESOLUTION) {
                return Err(ParameterError::ReferenceParallel);
            }
            (point - from).dot(normal) / d.dot(normal)
        }
    };
    let end = if up_to.reverse_offset {
        length + up_to.offset
    } else {
        length - up_to.offset
    };
    match classify(end, LINEAR_RESOLUTION) {
        Comparison::Less | Comparison::Within => return Err(ParameterError::ReferenceBehind { distance: end }),
        Comparison::Greater => {}
    }
    match up_to.given {
        UpToGiven::Spacing => {
            // An instance exactly at the end counts: the end is measured, the spacing given.
            let steps = ((end + LINEAR_RESOLUTION) / direction.spacing).floor();
            let fits = compare_exact(
                steps,
                f64::from(u32::MAX - 1),
                "a whole number of steps against the largest a count holds with the seed",
            ) != Ordering::Greater;
            if !fits {
                return Err(ParameterError::TooManyInstances);
            }
            // `steps` is a whole number from 0 up to u32::MAX − 1, checked above.
            let count = steps as u32 + 1;
            Ok((direction.spacing, count))
        }
        UpToGiven::Count if direction.count > 1 => Ok((end / f64::from(direction.count - 1), direction.count)),
        UpToGiven::Count => Ok((0.0, 1)),
    }
}

/// The place of instance `index` (counted from 1 at the seed) along a direction or an arm whose first neighbours lie
/// `spacing` apart, every further gap `increment` larger than the one before: the sum of the gaps s, s + δ, …, that is
/// (i − 1) · s + δ · (i − 1)(i − 2) / 2. Without an increment, (i − 1) · s.
///
/// # Preconditions
/// `index` is at least 1.
///
/// # Examples
/// ```text
/// spacing 1.5, increment 0.3: the instances at 0, 1.5, 3.3, 5.4, … (gaps 1.5, 1.8, 2.1, …)
/// ```
fn position(index: u32, spacing: f64, increment: f64) -> f64 {
    assert!(index >= 1, "instances are counted from 1, got {index}");
    let gaps = f64::from(index - 1);
    gaps * spacing + increment * gaps * (gaps - 1.0) / 2.0
}

/// The gap between the last two of `count` instances whose first gap is `spacing`, each further one `increment` larger:
/// s + (n − 2) · δ, the smallest gap if the increment is below 0 (the first, s, is checked by itself); `spacing` for
/// fewer than three instances.
fn last_gap(spacing: f64, increment: f64, count: u32) -> f64 {
    spacing + f64::from(count.saturating_sub(2)) * increment
}

/// True if `value`, as the user gave it, is an increment: a number other than 0, which means none.
fn given_increment(value: f64) -> bool {
    value.is_nan() || compare_exact(value, 0.0, "an increment as the user gave it, 0 meaning none") != Ordering::Equal
}

/// True if `value`, as the user gave it, is a finite number above 0.
fn given_positive(value: f64) -> bool {
    value.is_finite()
        && compare_exact(
            value,
            0.0,
            "a spacing or an angle as the user gave it, checked against the rule of the parameter: 0 places every \
             instance on the seed",
        ) == Ordering::Greater
}

/// The angle between neighbouring instances of an arm (see [`AngularSpacing`]): the angle itself; for equal spacing
/// the total angle divided by the count on a full turn, which is closed, and by the count less 1 otherwise. An arm of
/// one instance has no neighbours, and its angle is 0.
///
/// A total angle within the angular resolution of a full turn is a full turn, exactly 2π, as for a revolution.
///
/// # Errors
/// [`ParameterError::AngleNotPositive`]; [`ParameterError::AngleAboveFullTurn`].
fn step(direction: &CircularDirection) -> Result<f64, ParameterError> {
    let angle = match direction.spacing {
        AngularSpacing::Instance(angle) | AngularSpacing::Equal(angle) => angle,
    };
    if !given_positive(angle) {
        return Err(ParameterError::AngleNotPositive { angle });
    }
    let AngularSpacing::Equal(total) = direction.spacing else {
        return Ok(angle);
    };
    let parts = match compare_with_tolerance(total, TAU, ANGULAR_RESOLUTION) {
        Comparison::Less => direction.count - 1,
        Comparison::Within => return Ok(TAU / f64::from(direction.count)),
        Comparison::Greater => return Err(ParameterError::AngleAboveFullTurn { angle: total }),
    };
    Ok(if parts == 0 { 0.0 } else { total / f64::from(parts) })
}

/// Copies of bodies of the part at the instances of a linear or a circular pattern.
///
/// Invariant: none beyond its fields; the layout, the instances to skip and that there is something to copy are
/// checked when it regenerates.
///
/// # Cost
/// The header, the layout with up to two references and a pointer per body or seed feature and per instance to skip:
/// about 200 bytes plus 8 per body or feature and per skipped instance.
#[derive(Clone, Debug, PartialEq)]
pub struct PatternFeature {
    header: FeatureHeader,
    layout: PatternLayout,
    seed: Seed,
    skip: Vec<(u32, u32)>,
    propagate: bool,
    vary: Vary,
}

impl PatternFeature {
    /// The feature named `name` (e.g. LinearPattern 1, drawn with [`crate::Part::new_feature_name`] for the kind of
    /// `layout`), not suppressed.
    ///
    /// # Parameters
    /// - `name`: the name of the feature.
    /// - `layout`: where the instances lie.
    /// - `seed`: what to copy, bodies (solids or sheets) or features of the part before the pattern.
    /// - `skip`: indices of instances not to make, each counted from 1 at the seed along a direction; an index that is
    ///   no instance of the layout is ignored, so that it takes effect again when a count grows.
    /// - `propagate`: the copies take the looks and the cosmetic threads of their originals (Propagate visual
    ///   properties).
    ///
    /// # Returns
    /// The feature; nothing is resolved or checked before it regenerates.
    ///
    /// # Examples
    /// ```
    /// use pm_features::{AxisChoice, BaseAxis, LinearDirection, PatternFeature, PatternLayout, Seed};
    /// use pm_naming::{Name, Token};
    ///
    /// let direction = AxisChoice::Base(BaseAxis::X);
    /// let (spacing, count) = (20.0, 4);
    /// let first =
    ///     LinearDirection { direction, flip: false, spacing, count, up_to: None, increment: 0.0, vary_sketch: false };
    /// let layout = PatternLayout::Linear { first, second: None, seed_only: false };
    /// let name = Name::numbered(None, layout.kind(), 1);
    /// let pattern = PatternFeature::new(name.clone(), layout, Seed::bodies(Vec::new()), vec![(3, 1)], false);
    /// assert_eq!(pattern.header().name(), &name);
    /// assert_eq!(pattern.layout().kind(), Token::LinearPattern);
    /// assert_eq!(pattern.skip(), &[(3, 1)]);
    /// assert!(pattern.seed().references().is_empty() && pattern.references().is_empty());
    /// ```
    pub fn new(
        name: Name,
        layout: PatternLayout,
        seed: Seed,
        skip: Vec<(u32, u32)>,
        propagate: bool,
    ) -> PatternFeature {
        PatternFeature {
            header: FeatureHeader::new(name),
            layout,
            seed,
            skip,
            propagate,
            vary: Vary::default(),
        }
    }

    /// The names the pattern holds besides its references: the seed features, the dimensions of its directions or its
    /// axis, and the features, sketches and dimensions it varies.
    pub fn named(&self) -> Vec<Name> {
        let dimensions = match &self.layout {
            PatternLayout::Linear { first, second, .. } => std::iter::once(first)
                .chain(second)
                .filter_map(|d| d.direction.dimension())
                .cloned()
                .collect(),
            PatternLayout::Circular { axis, .. } => axis.dimension().into_iter().cloned().collect::<Vec<_>>(),
        };
        let numbers = |feature: &Name, number: &VariedNumber| {
            let dimension = match number {
                VariedNumber::Dimension(dimension) => Some(dimension.clone()),
                VariedNumber::Parameter(_) => None,
            };
            std::iter::once(feature.clone()).chain(dimension)
        };
        let varied = self
            .vary
            .variations
            .iter()
            .flat_map(|v| numbers(&v.feature, &v.number).collect::<Vec<_>>())
            .chain(
                self.vary
                    .modified
                    .iter()
                    .flat_map(|m| m.values.iter().flat_map(|(f, n, _)| numbers(f, n)).collect::<Vec<_>>()),
            );
        self.seed
            .features()
            .iter()
            .cloned()
            .chain(dimensions)
            .chain(varied)
            .collect()
    }

    /// The pattern with the instances to vary `vary`.
    pub fn with_vary(self, vary: Vary) -> PatternFeature {
        PatternFeature { vary, ..self }
    }

    /// The instances to vary.
    pub fn vary(&self) -> &Vary {
        &self.vary
    }

    /// Whether the copies take the looks and the cosmetic threads of their originals.
    pub fn propagate(&self) -> bool {
        self.propagate
    }

    /// The name and whether the feature is suppressed.
    pub fn header(&self) -> &FeatureHeader {
        &self.header
    }

    /// The writing access to the header.
    pub(crate) fn header_mut(&mut self) -> &mut FeatureHeader {
        &mut self.header
    }

    /// The numbers the pattern has as it is, to read or write, per direction of a linear pattern or arm of a circular
    /// one with an own spacing: its spacing (a length or an angle), its count, its increment and the offset of an end
    /// up to a reference; then the own places of the modified instances of Instances to Vary by their index. The
    /// numbers of the seed features that Instances to Vary changes are numbers of those features, not of the pattern.
    pub(crate) fn numbers(&mut self) -> Vec<(FeatureParameter, NumberSlot<'_>)> {
        let mut numbers = Vec::new();
        let place: fn(&mut f64) -> NumberSlot<'_> = match &mut self.layout {
            PatternLayout::Linear { first, second, .. } => {
                let directions =
                    std::iter::once((OfTwo::First, first)).chain(second.as_mut().map(|s| (OfTwo::Second, s)));
                for (which, direction) in directions {
                    numbers.push((
                        FeatureParameter::Spacing(which),
                        NumberSlot::length(&mut direction.spacing),
                    ));
                    numbers.push((FeatureParameter::Count(which), NumberSlot::Count(&mut direction.count)));
                    numbers.push((
                        FeatureParameter::Increment(which),
                        NumberSlot::length(&mut direction.increment),
                    ));
                    if let Some(up_to) = &mut direction.up_to {
                        numbers.push((
                            FeatureParameter::UpToOffset(which),
                            NumberSlot::length(&mut up_to.offset),
                        ));
                    }
                }
                NumberSlot::length
            }
            PatternLayout::Circular { first, second, .. } => {
                let own = match second {
                    Some(CircularSecond::Own(direction)) => Some((OfTwo::Second, direction)),
                    Some(CircularSecond::Symmetric) | None => None,
                };
                for (which, direction) in std::iter::once((OfTwo::First, first)).chain(own) {
                    let (AngularSpacing::Instance(angle) | AngularSpacing::Equal(angle)) = &mut direction.spacing;
                    numbers.push((FeatureParameter::Spacing(which), NumberSlot::angle(angle)));
                    numbers.push((FeatureParameter::Count(which), NumberSlot::Count(&mut direction.count)));
                    numbers.push((
                        FeatureParameter::Increment(which),
                        NumberSlot::angle(&mut direction.increment),
                    ));
                }
                NumberSlot::angle
            }
        };
        for (entry, modified) in self.vary.modified.iter_mut().enumerate() {
            if let Some(first) = &mut modified.place.0 {
                numbers.push((FeatureParameter::ModifiedPlace(entry, OfTwo::First), place(first)));
            }
            if let Some(second) = &mut modified.place.1 {
                numbers.push((FeatureParameter::ModifiedPlace(entry, OfTwo::Second), place(second)));
            }
        }
        numbers
    }

    /// Where the instances lie.
    pub fn layout(&self) -> &PatternLayout {
        &self.layout
    }

    /// What to copy.
    pub fn seed(&self) -> &Seed {
        &self.seed
    }

    /// The indices of the instances not to make.
    pub fn skip(&self) -> &[(u32, u32)] {
        &self.skip
    }

    /// The references: the objects of the directions or the axis that are no base axes, in the order of the layout,
    /// then the bodies of the seed.
    pub fn references(&self) -> Vec<&Reference> {
        self.layout
            .references()
            .into_iter()
            .chain(self.seed.references())
            .collect()
    }

    /// Replaces reference number `index` in the order of [`PatternFeature::references`], when it is refreshed.
    ///
    /// # Preconditions
    /// `index` is below the number of references.
    pub(crate) fn set_reference(&mut self, index: usize, reference: Reference) {
        let slot = self
            .layout
            .references_mut()
            .into_iter()
            .chain(self.seed.references_mut())
            .nth(index)
            .unwrap_or_else(|| panic!("the pattern has no reference at {index}"));
        *slot = reference;
    }

    /// The name of the instance `index` of this feature: `<feature> / Instance i / Instance j`.
    ///
    /// # Examples
    /// ```
    /// use pm_features::PatternFeature;
    /// use pm_naming::{Name, Token};
    ///
    /// let feature = Name::numbered(None, Token::CircularPattern, 1);
    /// let instance = PatternFeature::instance_name(&feature, (3, 1));
    /// let first = Name::numbered(Some(feature), Token::Instance, 3);
    /// assert_eq!(instance, Name::numbered(Some(first), Token::Instance, 1));
    /// ```
    pub fn instance_name(feature: &Name, index: (u32, u32)) -> Name {
        let first = Name::numbered(Some(feature.clone()), Token::Instance, index.0);
        Name::numbered(Some(first), Token::Instance, index.1)
    }

    /// Regenerates the pattern:
    ///
    /// 1. **Numbers:** every count at least 1, every spacing and angle above 0, a total angle at most a full turn;
    ///    the seed not among the instances to skip; with Geometry pattern no number of the seed varied.
    /// 2. **Resolving:** the directions or the axis (`AxisChoice::chosen`: an object gives a line, a normal or
    ///    nothing), each reversed with its flag; a linear direction takes the direction of a line or a normal, the
    ///    axis of a circular pattern needs a line. Then the seed ([`Seed::resolve`]): the bodies by the common rules
    ///    with the scope of the operation of their copies, or the seed features.
    /// 3. **Instances:** the indices of the layout ([`PatternLayout`]) in their order, each with its motion; for two
    ///    linear directions first the check that they are not parallel: |d₁ × d₂| times the diagonal of the box of the
    ///    seed at most the linear resolution. The box of the seed is that of the bodies or of the faces the seed
    ///    features created.
    /// 4. **Coincidence:** two instances, the seed among them, coincide if their motions move every corner of the
    ///    box of the seed to the same point within the linear resolution. The images of the centre of the box are
    ///    sorted along x, and only instances whose centres lie within the linear resolution along x are compared. Of
    ///    coinciding instances only the one of the smallest index is made: they are united, the seed always kept.
    /// 5. **Copies** ([`Seeds::copy`]): per instance that is not skipped, in the order of the indices, per body in the
    ///    order of their names, a copy moved by the motion of the instance and named after its original with the name
    ///    of the instance (`copies::image`, [`PatternFeature::instance_name`]); or the seed features regenerated again
    ///    where the motion puts them ([`crate::Seed`]), each on the state the one before left, the objects they create
    ///    named as copies with the name of the instance; with Geometry pattern the tools the seed features built copied
    ///    and applied, all instances in one operation per feature, and the other seed features regenerated again on
    ///    them ([`crate::geometry_seed`]). An instance in which a seed feature has no effect (its tools and the bodies of
    ///    its scope do not meet) is not made, and the pattern warns ([`crate::FeatureWarning::CopyWithoutEffect`]); not with Geometry
    ///    pattern, whose operations fail as a whole.
    /// 6. **Operation** of the copies of bodies, all instances together ([`crate::seed::Seeds::apply`]): as the tools
    ///    of an extrude, each a body of its own, or all united with, subtracted from or intersected with the bodies of
    ///    the scope.
    /// 7. **Naming** at the end of the feature, as for every feature.
    ///
    /// A pattern whose instances are all skipped, or whose counts are all 1, copies nothing and leaves the part as it
    /// is. A copy carries no cosmetic thread, as an image of a mirror carries none.
    ///
    /// # Errors
    /// [`ParameterError::InstanceCountZero`], [`ParameterError::LengthNotPositive`],
    /// [`ParameterError::AngleNotPositive`], [`ParameterError::AngleAboveFullTurn`] and [`ParameterError::SkipSeed`]
    /// for the numbers; [`FeatureError::Reference`] for a direction, the axis or a body;
    /// [`ParameterError::NoDirection`], [`ParameterError::NoAxisLine`]; those of [`Seed::resolve`];
    /// [`ParameterError::DirectionsParallel`]; [`ParameterError::GeometryVaried`]; [`FeatureError::Instance`] with
    /// the index for a seed feature that fails in an instance; those of the operation of the copies
    /// ([`crate::seed::Seeds::apply`]); with Geometry pattern those of
    /// [`crate::geometry_seed::GeometrySeeds::copy`].
    ///
    /// # Cost
    /// The resolutions; the box of the seed; O(N log N) for N instances to sort them plus the pairs compared; per
    /// instance and body a copy, O(objects of the body) plus O(faces of the world) to find them; the booleans of the
    /// operation of the copies; per instance and seed feature its regeneration.
    pub fn regenerate(&self, ctx: &mut Regeneration<'_>) -> Result<(), FeatureError> {
        let (seeds, copies) = self.copies(ctx)?;
        if self.propagate {
            let feature = ctx.feature().clone();
            ctx.state_mut().propagate(feature);
        }
        let made = seeds.copy(ctx, &copies, self.propagate)?;
        seeds.apply(ctx, &made)
    }

    /// Steps 1 to 4 of [`PatternFeature::regenerate`] in `ctx`, the input of the feature: the seed resolved, and per
    /// instance it makes but the seed, in the order of the indices, its copy with its motion and the numbers of its
    /// seed ([`PatternFeature::varied_sketches`]).
    ///
    /// # Errors
    /// Those of steps 1 to 4 of [`PatternFeature::regenerate`]: [`ParameterError::GeometryVaried`] for a Geometry
    /// pattern that varies numbers of its seed ([`PatternFeature::varies_numbers`]).
    ///
    /// # Cost
    /// The resolutions; the box of the seed; O(N log N) for N instances to sort them plus the pairs compared.
    pub(crate) fn copies<'r>(
        &self,
        ctx: &mut Regeneration<'r>,
    ) -> Result<(Seeds<'r>, Vec<InstanceCopy>), FeatureError> {
        self.layout.check().map_err(FeatureError::Parameter)?;
        if self.skip.contains(&SEED) {
            return Err(FeatureError::Parameter(ParameterError::SkipSeed));
        }
        if matches!(self.seed, Seed::Geometry(_)) && self.varies_numbers() {
            return Err(FeatureError::Parameter(ParameterError::GeometryVaried));
        }
        let Placed {
            seeds,
            bounds,
            mut instances,
            steps,
        } = self.placed(ctx)?;
        instances.retain(|(index, _)| *index == SEED || !self.skip.contains(index));
        let left_out = coinciding(&instances, &bounds);
        instances.retain(|(index, _)| !left_out.contains(index));
        let feature = ctx.feature().clone();
        let features = match &seeds {
            Seeds::Features(features) => features.clone(),
            Seeds::Bodies { .. } | Seeds::Geometry(_) | Seeds::Planes(_) => Vec::new(),
        };
        let mut copies = Vec::with_capacity(instances.len());
        for (index, motion) in instances.iter().filter(|(index, _)| *index != SEED) {
            let (motion, values) = self
                .varied_sketches(&features, ctx.input(), &steps, *index, motion)
                .map_err(FeatureError::Parameter)?;
            copies.push(InstanceCopy {
                index: Some(*index),
                copy: CopyOf {
                    owner: feature.clone(),
                    instance: Some(PatternFeature::instance_name(&feature, *index)),
                },
                motion,
                values,
            });
        }
        Ok((seeds, copies))
    }

    /// Whether the pattern varies numbers of its seed from instance to instance, which a Geometry pattern cannot, since
    /// it solves nothing of its seed features again: an increment of a number ([`Vary::variations`]), a value of a
    /// modified instance ([`ModifiedInstance::values`]), or Vary sketch along a direction.
    fn varies_numbers(&self) -> bool {
        let vary_sketch = match &self.layout {
            PatternLayout::Linear { first, second, .. } => std::iter::once(first)
                .chain(second)
                .any(|direction| direction.vary_sketch),
            PatternLayout::Circular { .. } => false,
        };
        vary_sketch || !self.vary.variations.is_empty() || self.vary.modified.iter().any(|m| !m.values.is_empty())
    }

    /// The motion of the copy of the instance `index` and the numbers of its seed ([`Vary`]): per direction with Vary
    /// sketch the distance `motion` moves the instance along it taken back, and the dimension of the direction
    /// larger by that distance in place of any other value of it.
    ///
    /// # Errors
    /// Those of [`Vary`] and of [`seed_value`] for the dimension.
    fn varied_sketches(
        &self,
        features: &[&Feature],
        state: &State,
        steps: &[Step],
        index: (u32, u32),
        motion: &Transform,
    ) -> Result<(Transform, Vec<SeedValue>), ParameterError> {
        let mut values = self.vary.values(features, state, index)?;
        let mut offset = motion.translation();
        if let PatternLayout::Linear { first, second, .. } = &self.layout {
            for (along_index, (direction, &(d, spacing, increment))) in
                std::iter::once(first).chain(second).zip(steps).enumerate()
            {
                let Some(dimension) = direction.direction.dimension().filter(|_| direction.vary_sketch) else {
                    continue;
                };
                let sketch = dimension.owning_feature().expect("a dimension belongs to its sketch");
                let number = VariedNumber::Dimension(dimension.clone());
                let along = self.vary.place(index, along_index, spacing, increment);
                let value = seed_value(features, state, &sketch, &number)? + along;
                values.retain(|(f, n, _)| !(*f == sketch && *n == number));
                values.push((sketch, number, value));
                offset = offset - d * along;
            }
        }
        let motion = match &self.layout {
            PatternLayout::Linear { .. } => Transform::from_translation(offset),
            PatternLayout::Circular { .. } => *motion,
        };
        Ok((motion, values))
    }

    /// The markers of the instances in the state of `ctx`, the input of the feature, so that an application can show
    /// them and let the user pick the instances to skip: per instance except the seed, in the order of the indices,
    /// skipped ones included, the image of the centre of the box of the seed under its motion, the point the check
    /// for coinciding instances moves. An instance united with one it coincides with has its marker too.
    ///
    /// # Errors
    /// Those of steps 1 to 3 of [`PatternFeature::regenerate`] except [`ParameterError::SkipSeed`].
    ///
    /// # Cost
    /// The resolutions, the box of the bodies and O(N log N) for N instances.
    pub fn markers(&self, ctx: &mut Regeneration<'_>) -> Result<Vec<InstanceMarker>, FeatureError> {
        self.layout.check().map_err(FeatureError::Parameter)?;
        let Placed { bounds, instances, .. } = self.placed(ctx)?;
        if bounds.is_empty() {
            return Ok(Vec::new());
        }
        let centre = bounds.center();
        Ok(instances
            .iter()
            .filter(|(index, _)| *index != SEED)
            .map(|(index, motion)| InstanceMarker {
                index: *index,
                point: motion.apply_point(centre),
            })
            .collect())
    }

    /// Steps 2 and 3 of [`PatternFeature::regenerate`]: the seed resolved, its box, and every instance with its motion
    /// ([`PatternFeature::instances`]).
    ///
    /// # Errors
    /// [`FeatureError::Reference`] for a direction, the axis or a body; [`ParameterError::NoDirection`],
    /// [`ParameterError::NoAxisLine`], [`ParameterError::DirectionsParallel`]; those of [`Seed::resolve`].
    fn placed<'r>(&self, ctx: &mut Regeneration<'r>) -> Result<Placed<'r>, FeatureError> {
        // The directions or the axis, each up to its reference where it has one, in the order of the references.
        let mut axes = Vec::new();
        let mut reaches = Vec::new();
        let mut index = 0;
        let mut next = |present: bool| {
            let at = index;
            index += usize::from(present);
            at
        };
        let directions: Vec<(&AxisChoice, Option<&UpTo>)> = match &self.layout {
            PatternLayout::Linear { first, second, .. } => std::iter::once(first)
                .chain(second)
                .map(|d| (&d.direction, d.up_to.as_ref()))
                .collect(),
            PatternLayout::Circular { axis, .. } => vec![(axis, None)],
        };
        for (choice, up_to) in directions {
            let at = next(choice.reference().is_some());
            let input = ctx.input();
            axes.push(choice.chosen(input, |_| ctx.resolve_among(at, &AxisChoice::KINDS, Need::One))?);
            reaches.push(up_to.map(|u| (next(true), u.from.as_ref().map(|_| next(true)))));
        }
        let seeds = self.seed.resolve(ctx, index)?;
        let bounds = seeds.bounds(ctx.input());
        let mut resolved = Vec::new();
        for (reach, up_to) in reaches.into_iter().zip(self.up_tos()) {
            resolved.push(match (reach, up_to) {
                (Some((target, from)), Some(up_to)) => Some(self.reach(ctx, up_to, target, from)?),
                _ => None,
            });
        }
        let (instances, steps) = self.layout.instances(&axes, &bounds, &resolved, &self.vary)?;
        Ok(Placed {
            seeds,
            bounds,
            instances,
            steps,
        })
    }

    /// The reference of each direction up to which it reaches, in the order of the directions; none for a direction
    /// with spacing and instances and for the axis of a circular pattern.
    fn up_tos(&self) -> Vec<Option<&UpTo>> {
        match &self.layout {
            PatternLayout::Linear { first, second, .. } => {
                std::iter::once(first).chain(second).map(|d| d.up_to.as_ref()).collect()
            }
            PatternLayout::Circular { .. } => vec![None],
        }
    }

    /// The reference of `up_to`, reference number `target` of the feature, and the point of the seed, number `from`,
    /// resolved in the input of `ctx`: a vertex or a point of a sketch gives a point, a face or a construction plane a
    /// plane ([`PlaneChoice::chosen`]).
    ///
    /// # Errors
    /// [`FeatureError::Reference`]; [`ParameterError::NotPlanarFace`] for a face on a curved surface;
    /// [`FeatureError::Sketch`] with [`pm_sketch::SketchError::LeavesFaces`] for a point of a Surface Sketch beyond its
    /// Faces.
    fn reach(
        &self,
        ctx: &mut Regeneration<'_>,
        up_to: &UpTo,
        target: usize,
        from: Option<usize>,
    ) -> Result<Reach, FeatureError> {
        let resolution = ctx.resolve_among(target, &UpTo::KINDS, Need::One)?;
        let target = match resolution.hits[0] {
            hit @ (Located::Vertex(_) | Located::SketchPoint(..)) => Target::Point(
                ctx.input()
                    .point_of(hit)?
                    .expect("a vertex or a point of a sketch has a point"),
            ),
            _ => {
                let plane = PlaneChoice::On(up_to.reference.clone()).chosen(ctx.input(), |_| Ok(resolution))?;
                Target::Plane {
                    point: plane.origin,
                    normal: plane.normal,
                }
            }
        };
        let from = match (from, &up_to.from) {
            (Some(at), Some(point)) => {
                let input = ctx.input();
                Some(
                    PointChoice::On(point.clone())
                        .chosen(input, |_| ctx.resolve_among(at, &PointChoice::KINDS, Need::One))?,
                )
            }
            _ => None,
        };
        Ok(Reach { target, from })
    }
}

/// The instances of `instances` that coincide with one of a smaller index: their motions move every corner of `seed`
/// to the same point within the linear resolution. Such an instance is the instance it coincides with, and its copy
/// would add nothing: the pattern unites them by making the one of the smaller index only, the seed always. A seed
/// without a box (seed features that left no face) has nothing to coincide.
///
/// The images of the centre of `seed` are sorted along x; two instances whose corners all coincide have centres within
/// the linear resolution, so only those whose centres lie that close along x are compared.
///
/// # Returns
/// The indices of the instances to leave out, sorted, each once.
///
/// # Cost
/// O(N log N) for N instances to sort, plus 8 points per pair of instances compared.
fn coinciding(instances: &[Instance], seed: &Box3) -> Vec<(u32, u32)> {
    if seed.is_empty() {
        return Vec::new();
    }
    let centre = seed.center();
    let mut order: Vec<(Vec3, usize)> = instances
        .iter()
        .enumerate()
        .map(|(k, (_, motion))| (motion.apply_point(centre), k))
        .collect();
    order.sort_by_key(|(point, k)| (total_order_key(point.x), *k));
    let corners = seed.corners();
    let same = |a: &Transform, b: &Transform| {
        corners
            .iter()
            .all(|&p| a.apply_point(p).coincides(b.apply_point(p), LINEAR_RESOLUTION))
    };
    let mut left_out = Vec::new();
    for (n, (point, k)) in order.iter().enumerate() {
        for (other, l) in &order[n + 1..] {
            match compare_with_tolerance(other.x, point.x, LINEAR_RESOLUTION) {
                Comparison::Greater => break,
                Comparison::Less | Comparison::Within => {}
            }
            if same(&instances[*k].1, &instances[*l].1) {
                left_out.push(instances[*k].0.max(instances[*l].0));
            }
        }
    }
    left_out.sort_unstable();
    left_out.dedup();
    left_out
}

#[cfg(test)]
mod tests {
    use super::*;

    fn arm(spacing: AngularSpacing, count: u32) -> CircularDirection {
        CircularDirection {
            spacing,
            count,
            increment: 0.0,
        }
    }

    #[test]
    fn equal_spacing_divides_a_full_turn_by_the_count_and_an_open_arc_by_the_gaps() {
        assert_eq!(step(&arm(AngularSpacing::Equal(TAU), 4)), Ok(TAU / 4.0));
        assert_eq!(
            step(&arm(AngularSpacing::Equal(TAU - ANGULAR_RESOLUTION / 2.0), 4)),
            Ok(TAU / 4.0)
        );
        assert_eq!(step(&arm(AngularSpacing::Equal(TAU / 2.0), 3)), Ok(TAU / 4.0));
        assert_eq!(step(&arm(AngularSpacing::Equal(1.0), 1)), Ok(0.0));
        assert_eq!(step(&arm(AngularSpacing::Instance(0.5), 7)), Ok(0.5));
    }

    #[test]
    fn angles_not_above_zero_or_beyond_a_full_turn_fail() {
        for angle in [0.0, -1.0, f64::NAN, f64::INFINITY] {
            for spacing in [AngularSpacing::Instance(angle), AngularSpacing::Equal(angle)] {
                assert!(matches!(
                    step(&arm(spacing, 3)),
                    Err(ParameterError::AngleNotPositive { .. })
                ));
            }
        }
        assert_eq!(
            step(&arm(AngularSpacing::Equal(7.0), 3)),
            Err(ParameterError::AngleAboveFullTurn { angle: 7.0 })
        );
    }

    #[test]
    fn of_coinciding_motions_the_one_of_the_larger_index_is_left_out() {
        let seed = Box3::new(Vec3::new(1.0, 0.0, 0.0), Vec3::new(2.0, 1.0, 1.0));
        let turn = |angle: f64| Transform::from_rotation_about(Vec3::ZERO, Vec3::Z, angle);
        let full = [
            ((1, 1), turn(0.0)),
            ((2, 1), turn(TAU / 2.0)),
            ((3, 1), turn(TAU)),
            ((4, 1), turn(3.0 * TAU / 2.0)),
        ];
        assert_eq!(
            coinciding(&full, &seed),
            vec![(3, 1), (4, 1)],
            "(3, 1) is the seed, (4, 1) is (2, 1)"
        );
        let distinct = [
            ((1, 1), turn(0.0)),
            ((2, 1), turn(TAU / 3.0)),
            ((3, 1), turn(2.0 * TAU / 3.0)),
        ];
        assert!(coinciding(&distinct, &seed).is_empty());
        let shift = |x: f64| Transform::from_translation(Vec3::new(x, 0.0, 0.0));
        let close = [((1, 1), shift(0.0)), ((2, 1), shift(LINEAR_RESOLUTION / 2.0))];
        assert_eq!(coinciding(&close, &seed), vec![(2, 1)]);
        assert!(
            coinciding(&close, &Box3::empty()).is_empty(),
            "a seed without a box coincides with nothing"
        );
    }
}
