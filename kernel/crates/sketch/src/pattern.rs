//! Patterns: entities of a sketch repeated along one or two directions, about an axis, or along a curve.
//!
//! **A pattern is its seeds, its step and its number** ([`SketchPattern`]). It is an object of the sketch and owns its
//! instances: every instance that is not skipped has, per seed, one entity of the kind of the seed on the images of its
//! points. The seed itself is the instance (1, 1). The instances are entities and points of the sketch like any other,
//! to snap to, to dimension, to bound regions and to build on, and they keep their names whatever else changes
//! ([`Sketch::instance_name`]).
//!
//! **The step is geometry the user sees:** a construction line from a point of the seed to where that point lies in the
//! next instance (or in the last one), or a construction arc about the axis. What drives it are ordinary relations: a
//! dimension of its length or its opening, and its direction. A circular pattern without a step divides the full turn.
//! Along a curve the user sees the curve itself: there is no step, and the pattern keeps the distance as a number.
//!
//! | Layout | Where the instance (i, j) has the point S |
//! |---|---|
//! | linear | S + (i − 1) · u₁ + (j − 1) · u₂, u = B − A for a step from A to B, or (B − A) / (n − 1) over the whole row |
//! | circular | S turned about the axis by (i − 1) times the opening of the step, or its (n − 1)-th part |
//! | circular, full turn | S turned about the axis by (i − 1) · 2π / n |
//! | along a curve | S carried along the curve from its start, by (i − 1) times a distance or by (i − 1) / (n − 1) of
//! its length, around a closed one by (i − 1) / n (`pattern/along.rs`) |
//!
//! The steps of a linear pattern go any way in a spatial sketch. A circular pattern of the plane lies about a point,
//! the centre of the arc of its step, and one of a spatial sketch about a line ([`PatternAxis`]). The arc of its step
//! lies across that line, with its centre, a point of its own, on it: the pattern holds it there without a relation the
//! user could delete ([`crate::system`]).
//!
//! **An instance follows; it costs nothing until something holds it.** A point of an instance that only instances use
//! has no unknown: it is placed from the solved seed and step ([`Sketch::place_images`]). One that something else
//! names (a relation or a dimension, an entity of the user on it, a drag) enters the system of equations with its own
//! unknowns, held at the motion of its original, so that it moves the seed and the step ([`Sketch::follower_points`]).
//!
//! **The image of an image is an image.** A point of a seed may itself be a point of an instance: the end Q of a tooth
//! that lies where its start P lies in the next instance. Its image in the instance i is the image of P in the instance
//! i + 1, and the teeth are one chain that shares its points; in a full turn the last one ends on P. A point of an
//! instance is therefore known by its original and its steps from it ([`InstanceOf`]), which may lead one beyond the
//! number. The end of a step that spans one instance is the image of its start, and no other point is made there. Along
//! a curve the motions do not add up, two of one step are not one of two: a seed does not end on an instance of itself
//! there ([`PatternLayout::adds_up`]).
//!
//! **A number of instances may follow an expression** of the variables of the part, as a dimension may
//! (`pattern/count.rs`). Other values of the variables change the number alone; the instances are brought up to date
//! with it when the sketch is solved next.
//!
//! **Edits** go through the pattern (`pattern/rule.rs`): an edit of a seed reaches every instance, one that changes the
//! extent of an instance makes an entity of the user in its place, and deleting an entity of an instance skips the
//! instance. After every batch the instances are brought up to date (`pattern/settle.rs`).

mod along;
mod dissolve;
mod make;
mod motion;
mod numbers;
mod restore;
mod rule;
mod settle;

use std::collections::{BTreeMap, BTreeSet};
use std::convert::Infallible;
use std::sync::Arc;

use pm_naming::{Name, Token};
use pm_numerics::{
    ANGULAR_RESOLUTION, CONSTRAINT_RESOLUTION, Comparison, LINEAR_RESOLUTION, Transform, Vec3, classify,
    compare_with_tolerance, equal_exact, sin_cos,
};

use crate::constraint::{Constraint, ValueConstraint};
use crate::curve::beyond_resolution;
use crate::entity::EntityGeometry;
use crate::error::SketchError;
use crate::id::{ConstraintId, EntityId, PatternId, SketchObject, SketchPointId};
use crate::own_offset::OffsetSource;
use crate::sketch::Sketch;

use along::{Along, Reach};
pub(crate) use along::{PlacedPath, PlacedPaths};
pub use make::{AngularStep, LinearStep, PatternAngle, PatternDirection, PatternSpec, StepSpec};
use motion::StepShift;
pub(crate) use motion::{Axis, InstanceMotion, Lead, TurnAxis};
pub use numbers::{PatternExpressions, PatternNumbers};

/// The most instances of one pattern, the seed and the skipped ones included. A regeneration, the regions and the
/// picture grow with their number; a typing error of a few digits must not stop the application. A hundred by ten holes
/// are more than any plate of a drawing has.
pub const MAX_PATTERN_INSTANCES: u32 = 1000;

/// The index of the seed along each direction: instances are counted from 1.
const FIRST_INDEX: u32 = 1;

/// The weight of the points of a step about a line that its start leads ([`Sketch::points_behind_start`]) in a solve,
/// which seeks the solution closest to where everything is; every other unknown has the weight 1. They follow from the
/// seed and the line alone and lie as far from the line as the seed does: where the line turns, they move by that
/// lever, and as heavy as the rest they would shift the line and the seed instead of letting it turn. At a
/// millionth a line that is a hundredth of its distance from the seed long still turns, and shifts by a hundredth of
/// that; far less would cost the system digits it needs, as [`pm_numerics::DRAG_WEIGHT`] does on the other side of 1.
pub(crate) const LED_WEIGHT: f64 = 1e-6;

/// What the length or the opening of a step spans.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Spacing {
    /// From one instance to the next.
    Step,
    /// From the first instance to the last: the whole row, divided equally.
    Whole,
}

/// The steps from the seed of a pattern to an instance along its two directions, or from the original of a point to an
/// image of it: (0, 0) for the seed. The index of an instance, which counts from 1, is one more in each direction.
///
/// # Cost
/// 8 bytes, `Copy`.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct Steps {
    /// Along the first direction, or about the axis.
    pub first: u32,
    /// Along the second direction; 0 without one.
    pub second: u32,
}

impl Steps {
    /// The seed: no step.
    pub const SEED: Steps = Steps { first: 0, second: 0 };

    /// The steps to the instance with this index.
    ///
    /// # Preconditions
    /// Both indices count from 1.
    ///
    /// # Examples
    /// ```
    /// use pm_sketch::Steps;
    ///
    /// assert_eq!(Steps::to((1, 1)), Steps::SEED);
    /// assert_eq!(Steps::to((4, 2)).index(), (4, 2));
    /// ```
    pub fn to(index: (u32, u32)) -> Steps {
        assert!(
            index.0 >= FIRST_INDEX && index.1 >= FIRST_INDEX,
            "the instances of a pattern are counted from 1, got {index:?}"
        );
        Steps {
            first: index.0 - FIRST_INDEX,
            second: index.1 - FIRST_INDEX,
        }
    }

    /// The index of the instance these steps lead to, from 1 along each direction.
    pub fn index(self) -> (u32, u32) {
        (self.first + FIRST_INDEX, self.second + FIRST_INDEX)
    }

    /// Whether they lead nowhere, to the seed itself.
    pub fn is_seed(self) -> bool {
        self == Steps::SEED
    }

    /// Checks the numbers of a pattern along both directions and what it skips.
    ///
    /// # Errors
    /// [`SketchError::InstanceCount`] for a number of 0 or more than [`MAX_PATTERN_INSTANCES`] instances in all;
    /// [`SketchError::SkipSeed`] if the seed is to be skipped.
    fn check((first, second): (u32, u32), skipped: &BTreeSet<Steps>) -> Result<(), SketchError> {
        let count = u64::from(first) * u64::from(second);
        if count == 0 || count > u64::from(MAX_PATTERN_INSTANCES) {
            return Err(SketchError::InstanceCount {
                count,
                limit: MAX_PATTERN_INSTANCES,
            });
        }
        if skipped.contains(&Steps::SEED) {
            return Err(SketchError::SkipSeed);
        }
        Ok(())
    }

    /// These steps and then `more`: the motions of one pattern commute, and the image of an image is an image.
    fn and(self, more: Steps) -> Steps {
        Steps {
            first: self.first + more.first,
            second: self.second + more.second,
        }
    }
}

/// What a point or an entity of an instance repeats.
///
/// # Cost
/// 16 bytes, `Copy`.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct InstanceOf<T> {
    /// The pattern the instance belongs to.
    pub pattern: PatternId,
    /// The original: a point or an entity that belongs to no instance of this pattern.
    pub of: T,
    /// The steps from the original: never none.
    pub steps: Steps,
}

/// One direction of a linear pattern: its step, a construction line, and how many instances lie along it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LinearDirection<E> {
    /// The line whose start and end are one step, or the whole row, apart.
    pub step: E,
    /// What the line spans.
    pub spacing: Spacing,
    /// The number of instances along the direction, the seed included: at least 1.
    pub count: u32,
}

/// The step of a circular pattern that is no full turn: a construction arc about the axis.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AngularDirection<E> {
    /// The arc whose start and end are one step, or the whole range, apart; the instances follow its sense.
    pub step: E,
    /// What the arc spans.
    pub spacing: Spacing,
}

/// What the instances of a circular pattern lie about. `P` refers to a point and `E` to an entity.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PatternAxis<P, E> {
    /// The straight line across the plane through this point, counterclockwise in the plane; of a planar sketch.
    Center(P),
    /// This line, right-handed about the direction from its start to its end; of a spatial sketch.
    Line(E),
}

impl<P, E> PatternAxis<P, E> {
    /// The same axis with its point translated by `point` or its line by `entity`, or the error of that.
    ///
    /// # Errors
    /// Those of `point` and `entity`.
    ///
    /// # Examples
    /// ```
    /// use pm_sketch::PatternAxis;
    ///
    /// let axis: PatternAxis<u32, &str> = PatternAxis::Line("7");
    /// let read = axis.try_map(|&p| Ok(p), |line| line.parse::<u32>());
    /// assert_eq!(read, Ok(PatternAxis::Line(7)));
    /// ```
    pub fn try_map<Q, F, X>(
        &self,
        point: impl FnOnce(&P) -> Result<Q, X>,
        entity: impl FnOnce(&E) -> Result<F, X>,
    ) -> Result<PatternAxis<Q, F>, X> {
        Ok(match self {
            PatternAxis::Center(center) => PatternAxis::Center(point(center)?),
            PatternAxis::Line(line) => PatternAxis::Line(entity(line)?),
        })
    }
}

/// How far apart the instances along a curve lie.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum CurveSpacing {
    /// Evenly over the whole curve: the first instance where the pattern begins and the last at the other end, around a
    /// closed curve as far from the last to the first as between any two.
    Even,
    /// This length along the curve from one instance to the next. Beyond the end of an open curve they go on straight
    /// along its tangent, around a closed one they go on around.
    Distance(f64),
}

/// How the instances of a pattern lie along a curve: what lies where the pattern begins on it is carried along it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CurveDirection<E> {
    /// The curve: a line, an arc, a spline or a curve of the model.
    pub path: E,
    /// The number of instances, the seed included: at least 1.
    pub count: u32,
    /// How far apart they lie.
    pub spacing: CurveSpacing,
    /// From the end of the curve towards its start.
    pub reverse: bool,
    /// The instances turn with the tangent of the curve; else they are shifted.
    pub turned: bool,
}

impl<E> CurveDirection<E> {
    /// The same along what `entity` makes of the curve, or the error of that.
    ///
    /// # Errors
    /// Those of `entity`.
    pub(crate) fn try_map<F, X>(&self, entity: impl FnOnce(&E) -> Result<F, X>) -> Result<CurveDirection<F>, X> {
        Ok(CurveDirection {
            path: entity(&self.path)?,
            count: self.count,
            spacing: self.spacing,
            reverse: self.reverse,
            turned: self.turned,
        })
    }
}

/// Where the instances of a pattern lie. `P` refers to a point and `E` to an entity, as in [`Constraint`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum PatternLayout<P, E> {
    /// Along one direction, or in a grid of two.
    Linear {
        /// The first direction.
        first: LinearDirection<E>,
        /// The second direction, if there is one.
        second: Option<LinearDirection<E>>,
    },
    /// About an axis.
    Circular {
        /// What the instances lie about.
        axis: PatternAxis<P, E>,
        /// The number of instances, the seed included: at least 1.
        count: u32,
        /// The step; none divides the full turn.
        turn: Option<AngularDirection<E>>,
    },
    /// Along a curve.
    Along(CurveDirection<E>),
}

impl<P, E> PatternLayout<P, E> {
    /// The number of instances along both directions, 1 along one that does not exist.
    pub fn counts(&self) -> (u32, u32) {
        match self {
            PatternLayout::Linear { first, second } => (first.count, second.as_ref().map_or(FIRST_INDEX, |s| s.count)),
            PatternLayout::Circular { count, .. } | PatternLayout::Along(CurveDirection { count, .. }) => {
                (*count, FIRST_INDEX)
            }
        }
    }

    /// The same layout with other numbers.
    ///
    /// # Preconditions
    /// The second number of instances is 1 without a second direction, and there is a distance where the layout has
    /// one.
    fn with_numbers(self, numbers: PatternNumbers) -> PatternLayout<P, E> {
        let (first_count, second_count) = numbers.counts;
        assert!(
            numbers.distance.is_some() == self.distance().is_some(),
            "a distance for a layout that has one, and none for another"
        );
        match self {
            PatternLayout::Linear {
                first,
                second: Some(second),
            } => PatternLayout::Linear {
                first: LinearDirection {
                    count: first_count,
                    ..first
                },
                second: Some(LinearDirection {
                    count: second_count,
                    ..second
                }),
            },
            PatternLayout::Linear { first, second: None } => {
                assert!(second_count == FIRST_INDEX, "one direction has one number");
                PatternLayout::Linear {
                    first: LinearDirection {
                        count: first_count,
                        ..first
                    },
                    second: None,
                }
            }
            PatternLayout::Circular { axis, turn, .. } => {
                assert!(second_count == FIRST_INDEX, "a circular pattern has one number");
                PatternLayout::Circular {
                    axis,
                    count: first_count,
                    turn,
                }
            }
            PatternLayout::Along(along) => {
                assert!(second_count == FIRST_INDEX, "a pattern along a curve has one number");
                PatternLayout::Along(CurveDirection {
                    count: first_count,
                    spacing: numbers.distance.map_or(CurveSpacing::Even, CurveSpacing::Distance),
                    ..along
                })
            }
        }
    }

    /// The length along a curve from one instance to the next, of a pattern that has one.
    pub fn distance(&self) -> Option<f64> {
        match self {
            PatternLayout::Along(along) => match along.spacing {
                CurveSpacing::Distance(distance) => Some(distance),
                CurveSpacing::Even => None,
            },
            PatternLayout::Linear { .. } | PatternLayout::Circular { .. } => None,
        }
    }

    /// Whether there is a second direction, with a number of its own.
    fn has_second(&self) -> bool {
        matches!(self, PatternLayout::Linear { second: Some(_), .. })
    }

    /// The steps, in the order of the directions.
    pub fn steps(&self) -> impl Iterator<Item = &E> {
        let (first, second) = match self {
            PatternLayout::Linear { first, second } => (Some(&first.step), second.as_ref().map(|s| &s.step)),
            PatternLayout::Circular { turn, .. } => (turn.as_ref().map(|t| &t.step), None),
            PatternLayout::Along(_) => (None, None),
        };
        first.into_iter().chain(second)
    }

    /// What the instances of a circular pattern lie about; none of another one.
    pub fn axis(&self) -> Option<&PatternAxis<P, E>> {
        match self {
            PatternLayout::Linear { .. } | PatternLayout::Along(_) => None,
            PatternLayout::Circular { axis, .. } => Some(axis),
        }
    }

    /// The entity of the user that the instances follow, which is no step: the line a circular pattern lies about, the
    /// curve a pattern goes along. Without it the pattern goes.
    pub fn guide(&self) -> Option<&E> {
        match self {
            PatternLayout::Circular {
                axis: PatternAxis::Line(line),
                ..
            } => Some(line),
            PatternLayout::Along(along) => Some(&along.path),
            PatternLayout::Circular {
                axis: PatternAxis::Center(_),
                ..
            }
            | PatternLayout::Linear { .. } => None,
        }
    }

    /// Whether the motion of so many steps and then of more is that of all of them. Along a curve it is not: how a step
    /// goes depends on where on the curve it begins.
    pub(crate) fn adds_up(&self) -> bool {
        match self {
            PatternLayout::Linear { .. } | PatternLayout::Circular { .. } => true,
            PatternLayout::Along(_) => false,
        }
    }

    /// The kind of the pattern, which names it.
    pub fn token(&self) -> Token {
        match self {
            PatternLayout::Linear { .. } => Token::LinearPattern,
            PatternLayout::Circular { .. } => Token::CircularPattern,
            PatternLayout::Along(_) => Token::CurvePattern,
        }
    }

    /// The same layout with every point translated by `point` and every entity by `entity`.
    pub fn map<Q, F>(&self, mut point: impl FnMut(&P) -> Q, mut entity: impl FnMut(&E) -> F) -> PatternLayout<Q, F> {
        match self.try_map(|p| Ok::<Q, Infallible>(point(p)), |e| Ok::<F, Infallible>(entity(e))) {
            Ok(mapped) => mapped,
            Err(never) => match never {},
        }
    }

    /// The same layout with every point translated by `point` and every entity by `entity`, or the first error.
    ///
    /// # Errors
    /// Those of `point` and `entity`.
    pub fn try_map<Q, F, X>(
        &self,
        mut point: impl FnMut(&P) -> Result<Q, X>,
        mut entity: impl FnMut(&E) -> Result<F, X>,
    ) -> Result<PatternLayout<Q, F>, X> {
        let direction = |d: &LinearDirection<E>, entity: &mut dyn FnMut(&E) -> Result<F, X>| {
            Ok(LinearDirection {
                step: entity(&d.step)?,
                spacing: d.spacing,
                count: d.count,
            })
        };
        Ok(match self {
            PatternLayout::Linear { first, second } => PatternLayout::Linear {
                first: direction(first, &mut entity)?,
                second: second.as_ref().map(|d| direction(d, &mut entity)).transpose()?,
            },
            PatternLayout::Circular { axis, count, turn } => PatternLayout::Circular {
                axis: axis.try_map(&mut point, &mut entity)?,
                count: *count,
                turn: match turn {
                    Some(t) => Some(AngularDirection {
                        step: entity(&t.step)?,
                        spacing: t.spacing,
                    }),
                    None => None,
                },
            },
            PatternLayout::Along(along) => PatternLayout::Along(along.try_map(entity)?),
        })
    }
}

/// A pattern of a sketch: which entities it repeats, where, and what it leaves out (see the module).
///
/// Invariants: there is at least one seed, each once; seeds, steps and axis exist, are no instances of this or a
/// later pattern, and lie on none of its instances' points that follow from themselves; the axis is a point in a planar
/// sketch and a line in a spatial one; the steps are lines, or an arc about the axis, its centre the point that the
/// axis is or a point held on the line; the curve a pattern goes along is a line, an arc, a spline or a curve of the
/// model, no seed ends on a point of an instance there, and a distance is longer than the linear resolution; every
/// number is at least 1 and there are at most [`MAX_PATTERN_INSTANCES`] instances; the seed is not skipped; only a
/// number there is follows an expression. Established by the edits that make and change a pattern and by the settling
/// after every batch. A number that follows an expression holds its value under the variables of the part, which the
/// part establishes.
///
/// # Cost
/// 120 bytes; on the heap 4 per seed, and in trees 8 per skipped instance and 12 per entity taken over.
#[derive(Clone, Debug, PartialEq)]
pub struct SketchPattern {
    /// Sketch 1 / LinearPattern 1, given when the pattern is made.
    pub name: Name,
    /// The entities it repeats, in the order given.
    pub seeds: Vec<EntityId>,
    /// Where the instances lie.
    pub layout: PatternLayout<SketchPointId, EntityId>,
    /// The expressions that the numbers of the layout follow.
    pub expressions: PatternExpressions,
    /// The instances that are not made. One beyond the number stays here and acts again when the number grows.
    pub skipped: BTreeSet<Steps>,
    /// The entities of instances that an edit made entities of the user, by their seeds: the pattern makes none there.
    pub taken: BTreeSet<(EntityId, Steps)>,
}

impl SketchPattern {
    /// Whether the pattern divides the full turn about its axis, so that the instance after the last is the seed.
    pub fn is_full_turn(&self) -> bool {
        matches!(self.layout, PatternLayout::Circular { turn: None, .. })
    }

    /// Every instance within the number but the seed, the skipped ones included, along the second direction for each
    /// place along the first.
    pub fn places(&self) -> impl Iterator<Item = Steps> + use<> {
        let (first, second) = self.layout.counts();
        (0..first)
            .flat_map(move |i| (0..second).map(move |j| Steps { first: i, second: j }))
            .filter(|steps| !steps.is_seed())
    }

    /// Every instance that is made, in the order of [`SketchPattern::places`].
    pub(crate) fn made(&self) -> impl Iterator<Item = Steps> + '_ {
        self.places().filter(|steps| !self.skipped.contains(steps))
    }

    /// The same place within one turn: in a full turn the steps beyond the last instance start at the seed again.
    fn within_turn(&self, steps: Steps) -> Steps {
        if self.is_full_turn() {
            Steps {
                first: steps.first % self.layout.counts().0,
                second: steps.second,
            }
        } else {
            steps
        }
    }
}

/// An instance of a pattern as the application shows it: its index, where it lies and whether it is left out.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PatternPlace {
    /// The index along both directions, from 1.
    pub index: (u32, u32),
    /// Where the anchor of the pattern lies in it, in the coordinates of the sketch.
    pub position: Vec3,
    /// Whether it is skipped.
    pub skipped: bool,
}

/// How many times the step the instance `steps` away lies: a whole row is divided by its gaps.
fn times(steps: u32, spacing: Spacing, count: u32) -> f64 {
    match spacing {
        Spacing::Step => f64::from(steps),
        // A row of one has no gap, and no instance to place.
        Spacing::Whole => f64::from(steps) / f64::from((count - FIRST_INDEX).max(1)),
    }
}

impl Sketch {
    /// Every pattern, ascending by ID (the order of creation).
    pub fn patterns(&self) -> impl Iterator<Item = (PatternId, &SketchPattern)> + '_ {
        self.patterns_arena().iter()
    }

    /// The pattern with this ID.
    ///
    /// # Preconditions
    /// The pattern exists in this sketch.
    pub fn pattern(&self, id: PatternId) -> &SketchPattern {
        self.patterns_arena().get(id)
    }

    /// The pattern a name denotes.
    ///
    /// # Errors
    /// [`SketchError::Unknown`] for a name of no object; [`SketchError::WrongEntityKind`] for one of another class.
    pub(crate) fn pattern_id(&self, name: &Name) -> Result<PatternId, SketchError> {
        match self.object(name)? {
            SketchObject::Pattern(id) => Ok(id),
            SketchObject::Point(_)
            | SketchObject::Entity(_)
            | SketchObject::Constraint(_)
            | SketchObject::Derivation(_) => Err(SketchError::WrongEntityKind(name.clone())),
        }
    }

    /// The name of what repeats `original` in an instance of the pattern named `pattern`: `Copy` of the original in the
    /// instance ([`Name::instance_of`]), e.g. Sketch 1 / LinearPattern 1 · Copy(Sketch 1 / Line 4, … / Instance 3 /
    /// Instance 1). It depends on the seed and the index alone, neither on the number of instances nor on which are
    /// skipped, so an instance that comes back is the same one.
    ///
    /// # Examples
    /// ```
    /// use pm_naming::{Name, Token};
    /// use pm_sketch::Sketch;
    ///
    /// let sketch = Name::numbered(None, Token::Sketch, 1);
    /// let line = Name::numbered(Some(sketch.clone()), Token::Line, 4);
    /// let pattern = Name::numbered(Some(sketch), Token::LinearPattern, 1);
    /// let third = Name::instance_of(&pattern, (3, 1));
    /// let copy = Name::created(pattern.clone(), Token::Copy, vec![line.clone(), third]);
    /// assert_eq!(Sketch::instance_name(&pattern, &line, (3, 1)), copy);
    /// ```
    pub fn instance_name(pattern: &Name, original: &Name, index: (u32, u32)) -> Name {
        let instance = Name::instance_of(pattern, index);
        Name::created(pattern.clone(), Token::Copy, vec![original.clone(), instance])
    }

    /// Whether the entity is the step of a pattern.
    ///
    /// # Cost
    /// O(patterns).
    pub fn is_step(&self, entity: EntityId) -> bool {
        self.patterns_of_step(entity).next().is_some()
    }

    /// The patterns whose step the entity is.
    pub(crate) fn patterns_of_step(&self, entity: EntityId) -> impl Iterator<Item = PatternId> + '_ {
        self.patterns()
            .filter(move |(_, p)| p.layout.steps().any(|&step| step == entity))
            .map(|(id, _)| id)
    }

    /// Whether a pattern repeats the entity.
    ///
    /// # Cost
    /// O(seeds of the patterns).
    pub(crate) fn is_seed(&self, entity: EntityId) -> bool {
        self.patterns().any(|(_, p)| p.seeds.contains(&entity))
    }

    /// Whether a pattern repeats the entity or follows it, or an offset is taken from it: without it the pattern or the
    /// offset would lose a part or go.
    ///
    /// # Cost
    /// O(seeds of the patterns and sources of the offsets).
    pub(crate) fn is_followed(&self, entity: EntityId) -> bool {
        let is_source = |own: &[OffsetSource<EntityId>]| own.iter().any(|source| source.entity == entity);
        self.is_seed(entity)
            || self.is_guide_of_pattern(entity)
            || self.derivations().any(|(_, offset)| is_source(&offset.own))
    }

    /// Whether an instance of a pattern has an image of the point.
    ///
    /// # Cost
    /// O(points).
    pub(crate) fn is_repeated_point(&self, point: SketchPointId) -> bool {
        self.points().any(|(_, p)| p.instance.is_some_and(|i| i.of == point))
    }

    /// Lets every pattern that repeats `seed` repeat `pieces` as well, those it does not repeat yet, right after it: a
    /// curve of the model that came into pieces stays as the whole next to them, and so it does in every instance.
    ///
    /// # Cost
    /// O(seeds of the patterns · pieces).
    pub(crate) fn repeat_pieces(&mut self, seed: EntityId, pieces: &[EntityId]) {
        let of_seed = self.patterns().filter(|(_, p)| p.seeds.contains(&seed));
        let ids: Vec<PatternId> = of_seed.map(|(id, _)| id).collect();
        for id in ids {
            let seeds = &mut self.patterns_arena_mut().get_mut(id).seeds;
            let new: Vec<EntityId> = pieces.iter().copied().filter(|p| !seeds.contains(p)).collect();
            let after = seeds.iter().position(|&s| s == seed).expect("the pattern repeats it") + 1;
            seeds.splice(after..after, new);
        }
    }

    /// The names the instances of `renamed` have after it, those of the instances of these included: an instance is
    /// named after what it repeats ([`Sketch::instance_name`]).
    ///
    /// # Parameters
    /// - `renamed`: points and entities with the names they get.
    ///
    /// # Cost
    /// O(points + entities) per pattern that repeats an instance of another one; nothing in a sketch without patterns.
    pub(crate) fn names_of_instances(&self, renamed: &[(SketchObject, Name)]) -> Vec<(SketchObject, Name)> {
        let mut all = Vec::new();
        if self.patterns().next().is_none() {
            return all;
        }
        let mut originals: BTreeMap<SketchObject, Name> = renamed.iter().cloned().collect();
        while !originals.is_empty() {
            let named = |pattern: PatternId, of: SketchObject, steps: Steps| {
                let original = originals.get(&of)?;
                Some(Sketch::instance_name(
                    &self.pattern(pattern).name,
                    original,
                    steps.index(),
                ))
            };
            let points = self.points().filter_map(|(id, p)| {
                let i = p.instance?;
                Some((
                    SketchObject::Point(id),
                    named(i.pattern, SketchObject::Point(i.of), i.steps)?,
                ))
            });
            let entities = self.entities().filter_map(|(id, e)| {
                let i = e.instance?;
                Some((
                    SketchObject::Entity(id),
                    named(i.pattern, SketchObject::Entity(i.of), i.steps)?,
                ))
            });
            let instances: BTreeMap<SketchObject, Name> = points.chain(entities).collect();
            all.extend(instances.clone());
            originals = instances;
        }
        all
    }

    /// Whether a circular pattern lies about the point.
    ///
    /// # Cost
    /// O(patterns).
    pub(crate) fn is_center_of_pattern(&self, point: SketchPointId) -> bool {
        self.patterns()
            .any(|(_, p)| p.layout.axis() == Some(&PatternAxis::Center(point)))
    }

    /// Whether a circular pattern lies about the entity or a pattern goes along it ([`PatternLayout::guide`]).
    ///
    /// # Cost
    /// O(patterns).
    pub(crate) fn is_guide_of_pattern(&self, entity: EntityId) -> bool {
        self.patterns().any(|(_, p)| p.layout.guide() == Some(&entity))
    }

    /// The axis with the points it follows from.
    ///
    /// # Preconditions
    /// The axis is one of this sketch: a point, or a line.
    pub(crate) fn turn_axis(&self, axis: &PatternAxis<SketchPointId, EntityId>) -> TurnAxis<SketchPointId> {
        match *axis {
            PatternAxis::Center(center) => TurnAxis::Center(center),
            PatternAxis::Line(line) => {
                let line = self.entity(line).geometry.line();
                TurnAxis::Line {
                    from: line.start,
                    to: line.end,
                }
            }
        }
    }

    /// The points of what the instances of `layout` follow besides its steps: of the axis or of the curve they go
    /// along.
    ///
    /// # Preconditions
    /// The layout is one of this sketch, and what it follows exists.
    pub(crate) fn points_of_guide(&self, layout: &PatternLayout<SketchPointId, EntityId>) -> Vec<SketchPointId> {
        match (layout.axis(), layout.guide()) {
            (Some(axis), _) => self.turn_axis(axis).points().collect(),
            (None, Some(&path)) => self.entity(path).geometry.points(),
            (None, None) => Vec::new(),
        }
    }

    /// The axis as it lies here.
    ///
    /// # Preconditions
    /// Those of [`Sketch::turn_axis`].
    pub(super) fn placed_axis(&self, axis: &PatternAxis<SketchPointId, EntityId>) -> Axis {
        self.turn_axis(axis).placed(|p| self.point(p).position)
    }

    /// What the arc of the step `step` lies about; none for an entity that is the step of no circular pattern.
    ///
    /// # Cost
    /// O(patterns).
    pub(crate) fn axis_of_step(&self, step: EntityId) -> Option<PatternAxis<SketchPointId, EntityId>> {
        self.patterns_of_step(step)
            .find_map(|id| self.pattern(id).layout.axis().copied())
    }

    /// The line the arc `arc` lies across as the step of a pattern of a spatial sketch, with its centre on it; none for
    /// every other arc.
    ///
    /// # Cost
    /// O(patterns).
    pub(crate) fn line_across_step(&self, arc: EntityId) -> Option<EntityId> {
        match self.axis_of_step(arc)? {
            PatternAxis::Line(line) => Some(line),
            PatternAxis::Center(_) => None,
        }
    }

    /// The points of a step that its start and what drives it put where they are: the end, the middle of an arc, and
    /// the centre of one about a line, which lies on that across from the start.
    pub(crate) fn points_behind_start(&self, step: EntityId) -> impl Iterator<Item = SketchPointId> + use<> {
        let geometry = &self.entity(step).geometry;
        let center = self.line_across_step(step).and(geometry.center().copied());
        let end = geometry.ends().map(|(_, end)| end);
        [end, geometry.mid().copied(), center].into_iter().flatten()
    }

    /// The dimension that holds a step: the distance of the ends of a line, the opening of an arc; the first of
    /// several, none if the user removed it. The distance of the ends of an arc, its chord, is no measure of the step.
    ///
    /// # Cost
    /// O(constraints).
    pub fn step_dimension(&self, step: EntityId) -> Option<ConstraintId> {
        self.constraints()
            .find(|(_, c)| self.measures_step(&c.constraint, step))
            .map(|(id, _)| id)
    }

    /// Whether the constraint is a dimension of the step: the distance of the ends of a line, the opening of an arc.
    fn measures_step(&self, constraint: &Constraint<SketchPointId, EntityId>, step: EntityId) -> bool {
        match (constraint, &self.entity(step).geometry) {
            (&Constraint::Value(ValueConstraint::PointPointDistance { a, b, .. }), EntityGeometry::Line(line)) => {
                [(a, b), (b, a)].contains(&(line.start, line.end))
            }
            (&Constraint::Value(ValueConstraint::ArcAngle { arc, .. }), _) => arc == step,
            _ => false,
        }
    }

    /// Lays the steps out anew that hang on something else now than in `before`, the sketch before a change: those
    /// whose start or axis lies elsewhere, and those that do not measure in `before` what their dimension says now. A
    /// step keeps its direction from its start, an arc its sense about its axis, and it is as long, or opens as far, as
    /// its dimension says, without one as before; its end goes there, the middle of an arc and the centre of one about
    /// a line. Nothing for a step that is new since, and for a point that is held ([`Sketch::is_held`]).
    ///
    /// The dimension is asked against the places and not against its value in `before`: a variable of the part may have
    /// set the value there already, while everything lies where the last solve left it ([`Sketch::with_values`]).
    ///
    /// A solve moves everything as little as it can from where it is. From here the instances go along with a seed that
    /// the model moves, however far, where the end left behind would let them turn over to its other side; and a new
    /// spacing moves the instances and leaves the seeds, as far as nothing else holds the end.
    ///
    /// # Returns
    /// True if a point moved.
    ///
    /// # Cost
    /// O(constraints) per step.
    pub(crate) fn lay_out_steps(&mut self, before: &Sketch) -> bool {
        let mut has_moved = false;
        for (point, place) in self.steps_laid_out(before) {
            let stays = equal_exact(
                &self.point(point).position,
                &place,
                "a position against the place just computed for it: only a changed one is written",
            );
            if !stays && !self.is_held(point) {
                self.set_position(point, place);
                has_moved = true;
            }
        }
        has_moved
    }

    /// The points of the steps of the patterns that nothing holds ([`Sketch::is_held`]) and that
    /// [`Sketch::lay_out_steps`] puts where the start of the step leads them.
    ///
    /// # Cost
    /// O(log points + patterns) per step.
    pub(crate) fn led_by_steps(&self) -> BTreeSet<SketchPointId> {
        let steps = self.patterns().flat_map(|(_, pattern)| pattern.layout.steps());
        let led = steps.flat_map(|&step| self.points_behind_start(step));
        led.filter(|&point| !self.is_held(point)).collect()
    }

    /// The points of the arcs of steps about lines that weigh little in a solve ([`LED_WEIGHT`]).
    ///
    /// # Cost
    /// O(patterns²).
    pub(crate) fn led_about_lines(&self) -> impl Iterator<Item = SketchPointId> + '_ {
        let steps = self.patterns().flat_map(|(_, pattern)| pattern.layout.steps());
        steps
            .filter(|&&step| self.line_across_step(step).is_some())
            .flat_map(|&step| self.points_behind_start(step))
    }

    /// The points of the steps that [`Sketch::lay_out_steps`] puts elsewhere, with where they go; held ones are among
    /// them.
    ///
    /// # Cost
    /// O(constraints) per step.
    pub(crate) fn steps_laid_out(&self, before: &Sketch) -> Vec<(SketchPointId, Vec3)> {
        let mut laid = Vec::new();
        let steps: BTreeSet<EntityId> = self
            .patterns()
            .flat_map(|(_, pattern)| pattern.layout.steps().copied())
            .filter(|&step| before.has_entity(step) && self.has_entity(step))
            .collect();
        for step in steps {
            let (was, is) = (&before.entity(step).geometry, &self.entity(step).geometry);
            let at = |p: SketchPointId| before.point(p).position;
            let now = |p: SketchPointId| self.point(p).position;
            let value = self
                .step_dimension(step)
                .and_then(|dimension| self.constraint(dimension).constraint.value());
            // The size of the step in `before`, and the lever by which it moves the end.
            let stands = |from: &[SketchPointId], to: &[SketchPointId], size: f64, lever: f64| {
                let same = |(&p, &q)| {
                    equal_exact(
                        &at(p),
                        &now(q),
                        "a position against the one before the change: moved or not",
                    )
                };
                let is_as_dimensioned = value.is_none_or(|value| {
                    match compare_with_tolerance(size * lever, value * lever, CONSTRAINT_RESOLUTION) {
                        Comparison::Within => true,
                        Comparison::Less | Comparison::Greater => false,
                    }
                });
                is_as_dimensioned && from.iter().zip(to).all(same)
            };
            let places = match (was, is) {
                (EntityGeometry::Line(l), EntityGeometry::Line(m)) => {
                    let way = at(l.end) - at(l.start);
                    if stands(&[l.start], &[m.start], way.length(), 1.0) || !beyond_resolution(way.length()) {
                        continue;
                    }
                    let length = value.unwrap_or(way.length());
                    vec![(m.end, now(m.start) + way * (length / way.length()))]
                }
                (EntityGeometry::Arc(a), EntityGeometry::Arc(b)) => {
                    // The axis of a step that was made for another pattern than the one it had is new.
                    let (Some(had), Some(has)) = (before.axis_of_step(step), self.axis_of_step(step)) else {
                        continue;
                    };
                    let (turned_about, turns_about) = (before.turn_axis(&had), self.turn_axis(&has));
                    let (old, new) = (turned_about.placed(at), turns_about.placed(now));
                    let sense = old.sense(at(a.start), at(a.mid), at(a.end));
                    let opens = old.opening(at(a.start), at(a.end), sense);
                    let lever = old.lever(at(a.start)).length();
                    let from: Vec<SketchPointId> = turned_about.points().chain([a.start]).collect();
                    let to: Vec<SketchPointId> = turns_about.points().chain([b.start]).collect();
                    if stands(&from, &to, opens, lever) {
                        continue;
                    }
                    let angle = value.unwrap_or(opens);
                    let foot = new.foot(now(b.start));
                    let out = new.lever(now(b.start));
                    let along = |share: f64| {
                        let (sin, cos) = sin_cos(sense * angle * share);
                        foot + out * cos + new.direction.cross(out) * sin
                    };
                    let center = match has {
                        PatternAxis::Center(_) => None,
                        PatternAxis::Line(_) => Some((b.center, foot)),
                    };
                    let turned = [(b.end, 1.0), (b.mid, 0.5)].map(|(p, share)| (p, along(share)));
                    turned.into_iter().chain(center).collect()
                }
                _ => continue,
            };
            laid.extend(places);
        }
        laid
    }

    /// Every instance of a pattern within its number, the seed first, with where the anchor lies in it: the start of
    /// the first step, in a full turn the point a step would start at ([`Sketch::anchor`]). The places of the markers
    /// that skip an instance and bring it back.
    ///
    /// # Preconditions
    /// The pattern exists in this sketch.
    ///
    /// # Cost
    /// O(instances).
    pub fn pattern_places(&self, id: PatternId) -> Vec<PatternPlace> {
        let pattern = self.pattern(id);
        let anchor = match pattern.layout.steps().next() {
            Some(&step) => self.entity(step).geometry.ends().expect("a step has two ends").0,
            // Where every seed lies on the axis, so does every instance.
            None => self
                .anchor(&pattern.seeds, pattern.layout.axis())
                .or_else(|| self.anchor(&pattern.seeds, None))
                .expect("every entity a pattern repeats has a point"),
        };
        let at = self.point(anchor).position;
        let mut paths = PlacedPaths::default();
        std::iter::once(Steps::SEED)
            .chain(pattern.places())
            .map(|steps| PatternPlace {
                index: steps.index(),
                position: self.motion_to(id, steps, self, &mut paths).apply_point(at),
                skipped: pattern.skipped.contains(&steps),
            })
            .collect()
    }

    /// The point a step starts at: the centre of the first seed that has one, else its first point; about `axis` the
    /// first such, then the first point of a seed, that does not lie on it. None if every point of the seeds does.
    fn anchor(&self, seeds: &[EntityId], axis: Option<&PatternAxis<SketchPointId, EntityId>>) -> Option<SketchPointId> {
        let axis = axis.map(|axis| self.placed_axis(axis));
        let candidates = seeds.iter().flat_map(|&seed| {
            let geometry = &self.entity(seed).geometry;
            geometry.center().copied().into_iter().chain(geometry.points())
        });
        let mut away = candidates.filter(|&p| match axis {
            Some(axis) => !axis
                .lever(self.point(p).position)
                .coincides(Vec3::ZERO, LINEAR_RESOLUTION),
            None => true,
        });
        away.next()
    }

    /// The motion from the seed of a pattern to the instance `steps` away, by the points it follows from.
    ///
    /// # Parameters
    /// - `signs`: the sketch that says in which sense the arc of a step runs, and where the points of a curve lie that
    ///   its own nodes belong to: in a change that of [`Sketch::signs_since`], as the points of the step may be moved
    ///   one after the other, and the sense they have between is none of the step; this sketch itself where nothing
    ///   changes.
    ///
    /// # Preconditions
    /// `signs` has the points of the step and of the curve.
    pub(crate) fn instance_motion(
        &self,
        pattern: &SketchPattern,
        steps: Steps,
        signs: &Sketch,
    ) -> InstanceMotion<SketchPointId> {
        let shift = |d: &LinearDirection<EntityId>, steps: u32| {
            let line = self.entity(d.step).geometry.line();
            StepShift {
                from: line.start,
                to: line.end,
                times: times(steps, d.spacing, d.count),
            }
        };
        match &pattern.layout {
            PatternLayout::Linear { first, second } => InstanceMotion::Shift {
                first: shift(first, steps.first),
                second: second.as_ref().map(|d| shift(d, steps.second)),
            },
            PatternLayout::Circular {
                axis,
                count,
                turn: Some(turn),
            } => {
                let arc = self.entity(turn.step).geometry.arc();
                InstanceMotion::Turn {
                    axis: self.turn_axis(axis),
                    start: arc.start,
                    end: arc.end,
                    times: times(steps.first, turn.spacing, *count),
                    sense: signs.sense_of_step(turn.step, self.turn_axis(axis)),
                }
            }
            PatternLayout::Circular {
                axis,
                count,
                turn: None,
            } => InstanceMotion::Share {
                axis: self.turn_axis(axis),
                angle: std::f64::consts::TAU * (f64::from(steps.first) / f64::from(*count)),
            },
            PatternLayout::Along(along) => {
                let (geometry, laid) = self.path_with_nodes(along.path, signs);
                let gaps = match geometry.ends() {
                    Some((start, end)) if start != end => along.count - FIRST_INDEX,
                    // Around a curve that comes back to its start there is one more, from the last instance to the
                    // first.
                    Some(_) | None => along.count,
                };
                InstanceMotion::Along(Along {
                    path: Arc::new(geometry),
                    laid: laid.map(Arc::new),
                    reach: match along.spacing {
                        CurveSpacing::Distance(distance) => Reach::Length(f64::from(steps.first) * distance),
                        CurveSpacing::Even => Reach::Share(f64::from(steps.first) / f64::from(gaps.max(1))),
                    },
                    reverse: along.reverse,
                    turned: along.turned,
                })
            }
        }
    }

    /// The sense in which the arc of the step runs about `axis` as its points lie here ([`Axis::sense`]).
    ///
    /// # Preconditions
    /// The sketch has the step, an arc, and its points and those of the axis.
    fn sense_of_step(&self, step: EntityId, axis: TurnAxis<SketchPointId>) -> f64 {
        let at = |p: SketchPointId| self.point(p).position;
        let arc = self.entity(step).geometry.arc();
        axis.placed(at).sense(at(arc.start), at(arc.mid), at(arc.end))
    }

    /// Whether the arc of the step runs about its axis against the sense it has in `signs`. One that opens by nothing
    /// runs in neither.
    ///
    /// # Preconditions
    /// The entity is the step of a circular pattern; `signs` has the points of the step and of its axis.
    ///
    /// # Cost
    /// O(patterns).
    pub(crate) fn runs_back(&self, step: EntityId, signs: &Sketch) -> bool {
        let axis = self.axis_of_step(step).expect("the step of a circular pattern");
        let axis = self.turn_axis(&axis);
        let at = |p: SketchPointId| self.point(p).position;
        let arc = self.entity(step).geometry.arc();
        let turned = axis.placed(at).turn_through(at(arc.start), at(arc.mid), at(arc.end));
        match classify(turned * signs.sense_of_step(step, axis), ANGULAR_RESOLUTION) {
            Comparison::Less => true,
            Comparison::Greater | Comparison::Within => false,
        }
    }

    /// This sketch, as it goes into the solve of a change, with the points of the steps about an axis, and those of the
    /// axis, where `before` has them: the places the sense of a step is taken from, the same the equations take their
    /// signs from ([`crate::system`]). A point `before` does not have, e.g. the new end of an arc whose old one was
    /// removed, is where the solve starts with it. A spline that a pattern goes along has the nodes that go with where
    /// its points lie in it.
    ///
    /// # Cost
    /// O(patterns), and a copy of the sketch, which shares what does not change.
    pub(crate) fn signs_since(&self, before: &Sketch) -> Sketch {
        let mut signs = self.clone();
        for (_, pattern) in self.patterns() {
            let PatternLayout::Circular {
                axis, turn: Some(turn), ..
            } = &pattern.layout
            else {
                continue;
            };
            let of_step = self.entity(turn.step).geometry.points();
            for point in of_step.into_iter().chain(self.turn_axis(axis).points()) {
                if let Some(was) = before.try_point(point) {
                    signs.set_position(point, was.position);
                }
            }
        }
        let paths = self.patterns().filter_map(|(_, pattern)| match pattern.layout {
            PatternLayout::Along(along) => Some(along.path),
            PatternLayout::Linear { .. } | PatternLayout::Circular { .. } => None,
        });
        for path in paths {
            signs.carry_nodes_of(path, before, self);
        }
        signs
    }

    /// The motion that holds a point of an instance at its original; none for every other point.
    ///
    /// # Parameters
    /// - `signs`: where the sense of a step is taken from ([`Sketch::instance_motion`]).
    pub(crate) fn motion_of_instance(
        &self,
        point: SketchPointId,
        signs: &Sketch,
    ) -> Option<InstanceMotion<SketchPointId>> {
        let instance = self.point(point).instance?;
        Some(self.instance_motion(self.pattern(instance.pattern), instance.steps, signs))
    }

    /// The motion from the seed to the instance `steps` away where the points it follows from lie now.
    ///
    /// # Parameters
    /// - `signs`: as for [`Sketch::instance_motion`].
    /// - `paths`: the curves the patterns of this sketch go along, kept from one call to the next.
    ///
    /// # Cost
    /// O(1); along a curve that of [`Along::motion_kept`].
    pub(crate) fn motion_to(
        &self,
        pattern: PatternId,
        steps: Steps,
        signs: &Sketch,
        paths: &mut PlacedPaths,
    ) -> Transform {
        let at = |p: SketchPointId| self.point(p).position;
        match self.instance_motion(self.pattern(pattern), steps, signs) {
            InstanceMotion::Along(along) => {
                let motion = along.motion_kept((pattern, steps), at, paths);
                motion.unwrap_or(Transform::IDENTITY)
            }
            motion => motion.motion(at),
        }
    }

    /// The points of instances, and of offsets of entities of the sketch, that need no unknown of their own: those that
    /// nothing but these uses and that are not `pulled`. Every other one is named by a relation (itself or through an
    /// entity), ends an entity of the user, has a copy on another turn of a Surface Sketch, is what a pattern follows
    /// from (an original, an end of a step or a point of an axis), or is what such a point of an offset follows from
    /// ([`Sketch::place_in_offset`]).
    ///
    /// # Cost
    /// O(points + entities + constraints); nothing in a sketch without patterns and such offsets.
    pub(crate) fn follower_points(&self, pulled: &[SketchPointId]) -> BTreeSet<SketchPointId> {
        if self.patterns().next().is_none() && self.own_offsets().is_empty() {
            return BTreeSet::new();
        }
        let mut followers: BTreeSet<SketchPointId> = self
            .points()
            .filter(|(_, p)| p.instance.is_some() || p.follows)
            .map(|(id, _)| id)
            .collect();
        for p in pulled {
            followers.remove(p);
        }
        for (_, p) in self.points() {
            for of in [p.copy.map(|c| c.of), p.instance.map(|i| i.of)].into_iter().flatten() {
                followers.remove(&of);
            }
        }
        for (_, e) in self.entities().filter(|(_, e)| e.instance.is_none() && !e.follows) {
            for p in e.geometry.points() {
                followers.remove(&p);
            }
        }
        for (_, c) in self.constraints() {
            for p in c.constraint.points() {
                followers.remove(&p);
            }
            for e in c.constraint.entities() {
                for p in self.entity(e).geometry.points() {
                    followers.remove(&p);
                }
            }
        }
        for (_, pattern) in self.patterns() {
            for p in self.points_of_guide(&pattern.layout) {
                followers.remove(&p);
            }
        }
        self.hold_what_offsets_need(&mut followers);
        followers
    }
}
