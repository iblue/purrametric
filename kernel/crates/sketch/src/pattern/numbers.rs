//! The numbers of a pattern as numbers of the part, those of its instances and how far apart they lie along a curve:
//! the expressions of its variables they follow, and how a sketch takes other numbers.
//!
//! Other values of the variables set numbers and nothing else ([`Sketch::with_pattern_numbers`]), as they do for a
//! dimension ([`Sketch::with_values`]). The instances stay as they were made: one beyond a smaller number is there with
//! everything on it, one that a greater number adds is not there yet. The next solve that starts from the stored
//! sketch, at the latest when its feature regenerates, brings them up to date ([`Sketch::with_derived`]). So a sketch
//! is a function of what was edited last and of the numbers now, and not of the numbers in between: where a number
//! shrinks and grows again, the dimension of the user on the last instance is there again.

use pm_expression::Expression;
use pm_naming::Name;

use crate::constraint::ValueRange;
use crate::error::SketchError;
use crate::sketch::Sketch;

use super::make::is_distance;
use super::{PatternLayout, Steps};

/// The numbers of the layout of a pattern: those of instances and, along a curve, how far apart they lie.
///
/// # Cost
/// 24 bytes, `Copy`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PatternNumbers {
    /// The numbers of instances along the two directions, the seed included; 1 along one that does not exist.
    pub counts: (u32, u32),
    /// How far apart the instances lie along a curve, in mm; none of a layout that gives none.
    pub distance: Option<f64>,
}

/// The expressions of variables of the part that the numbers of a pattern follow
/// ([`crate::SketchPattern::expressions`]): each number holds the value of its expression.
///
/// # Cost
/// 24 bytes; a clone counts three references.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct PatternExpressions {
    /// That of the number along the first direction, or about the axis; none where it follows none.
    pub first: Option<Expression>,
    /// That of the number along the second direction; none where it follows none, and without a second direction.
    pub second: Option<Expression>,
    /// That of how far apart the instances lie along a curve; none where it follows none, and of a layout without.
    pub distance: Option<Expression>,
}

impl PatternExpressions {
    /// The expressions there are, those of the numbers of instances in the order of the directions first.
    ///
    /// # Examples
    /// ```
    /// use pm_expression::Expression;
    /// use pm_sketch::PatternExpressions;
    ///
    /// let teeth = Expression::parse("=z").expect("an expression");
    /// let follows = PatternExpressions { first: Some(teeth.clone()), ..Default::default() };
    /// assert_eq!(follows.iter().collect::<Vec<_>>(), [&teeth]);
    /// assert_eq!(PatternExpressions::default().iter().count(), 0);
    /// ```
    pub fn iter(&self) -> impl Iterator<Item = &Expression> {
        self.first.iter().chain(&self.second).chain(&self.distance)
    }

    /// The same with `change` applied to each expression there is, e.g. a variable renamed in it.
    ///
    /// # Examples
    /// ```
    /// use pm_expression::Expression;
    /// use pm_sketch::PatternExpressions;
    ///
    /// let of = |text| Expression::parse(text).expect("an expression");
    /// let follows = PatternExpressions { first: Some(of("=z")), ..Default::default() };
    /// let renamed = follows.map(|e| e.renamed(&[("z", "teeth")]));
    /// assert_eq!(renamed, PatternExpressions { first: Some(of("=teeth")), ..Default::default() });
    /// ```
    pub fn map(&self, change: impl Fn(&Expression) -> Expression) -> PatternExpressions {
        PatternExpressions {
            first: self.first.as_ref().map(&change),
            second: self.second.as_ref().map(&change),
            distance: self.distance.as_ref().map(&change),
        }
    }
}

impl<P, E> PatternLayout<P, E> {
    /// Its numbers.
    ///
    /// # Examples
    /// ```
    /// use pm_sketch::{PatternAxis, PatternLayout, PatternNumbers};
    ///
    /// let ring = PatternLayout::<u32, u32>::Circular { axis: PatternAxis::Center(0), count: 6, turn: None };
    /// assert_eq!(ring.numbers(), PatternNumbers { counts: (6, 1), distance: None });
    /// ```
    pub fn numbers(&self) -> PatternNumbers {
        PatternNumbers {
            counts: self.counts(),
            distance: self.distance(),
        }
    }

    /// Whether it has every number that one of `expressions` gives.
    pub(super) fn has_numbers_for(&self, expressions: &PatternExpressions) -> bool {
        (expressions.second.is_none() || self.has_second())
            && (expressions.distance.is_none() || self.distance().is_some())
    }
}

impl Sketch {
    /// The sketch with other numbers of its patterns and nothing else changed: no instance is made or goes, no point
    /// moves, nothing is solved. Fills a gap: the variables of the part change, and the numbers that follow them change
    /// with them; the sketch is brought up to date where it is solved next (module doc).
    ///
    /// # Parameters
    /// - `numbers`: patterns by name, each with its numbers.
    ///
    /// # Returns
    /// The sketch with the new numbers. Until it is brought up to date it may hold instances beyond them and lack some
    /// within them, and instances along a curve may lie as far apart as before.
    ///
    /// # Preconditions
    /// The second number of a pattern without a second direction is 1, and a pattern has a distance where its layout
    /// has one ([`PatternLayout::numbers`]).
    ///
    /// # Errors
    /// [`SketchError::Unknown`] for a name of no object; [`SketchError::WrongEntityKind`] for one that is no pattern;
    /// [`SketchError::InstanceCount`] for a number of 0 or more than [`crate::MAX_PATTERN_INSTANCES`] instances in all;
    /// [`SketchError::OutOfRange`] for a distance that is not above the linear resolution. The sketch is left as it
    /// was.
    ///
    /// # Cost
    /// O(log n) per name to find it, and a copy of each changed pattern.
    pub fn with_pattern_numbers(&self, numbers: &[(Name, PatternNumbers)]) -> Result<Sketch, SketchError> {
        let mut sketch = self.clone();
        for (name, numbers) in numbers {
            let id = sketch.pattern_id(name)?;
            Steps::check(numbers.counts, &sketch.pattern(id).skipped)?;
            if numbers.distance.is_some_and(|distance| !is_distance(distance)) {
                return Err(SketchError::OutOfRange(ValueRange::Positive));
            }
            let pattern = sketch.patterns_arena_mut().get_mut(id);
            pattern.layout = pattern.layout.with_numbers(*numbers);
        }
        Ok(sketch)
    }

    /// The sketch with the numbers of its patterns following other expressions and nothing else changed, no number
    /// either. Fills a gap: a variable of the part is renamed, which rewrites the expressions that name it and changes
    /// no value ([`Sketch::with_expressions`] for dimensions).
    ///
    /// # Parameters
    /// - `expressions`: patterns by name, each with what its numbers follow from now on.
    ///
    /// # Returns
    /// The sketch with the new expressions.
    ///
    /// # Errors
    /// [`SketchError::Unknown`] for a name of no object; [`SketchError::WrongEntityKind`] for one that is no pattern,
    /// and with a pattern whose layout lacks a number for the expression of that. The sketch is left as it was.
    ///
    /// # Cost
    /// O(log n) per name to find it, and a copy of each changed pattern.
    pub fn with_pattern_expressions(&self, expressions: &[(Name, PatternExpressions)]) -> Result<Sketch, SketchError> {
        let mut sketch = self.clone();
        for (name, expressions) in expressions {
            let id = sketch.pattern_id(name)?;
            let pattern = sketch.patterns_arena_mut().get_mut(id);
            if !pattern.layout.has_numbers_for(expressions) {
                return Err(SketchError::WrongEntityKind(name.clone()));
            }
            pattern.expressions = expressions.clone();
        }
        Ok(sketch)
    }

    /// The sketch with the instances its patterns have with their numbers now, not solved: what the application opens
    /// of a sketch whose numbers changed since it was solved and that does not solve with them, so that the user
    /// repairs it as it is meant to be. Itself where its instances cannot be brought up to date, e.g. as a seed became
    /// a curve that no pattern repeats: the first edit says so.
    ///
    /// # Cost
    /// A clone of the sketch and one look at every object per pattern; nothing without patterns.
    pub fn with_instances_up_to_date(&self) -> Sketch {
        let mut sketch = self.clone();
        match sketch.settle_patterns() {
            Ok(true) => {
                sketch.release_relations();
                sketch
            }
            Ok(false) | Err(_) => self.clone(),
        }
    }

    /// Whether a number of a pattern follows an expression.
    ///
    /// # Cost
    /// O(patterns).
    pub(crate) fn has_driven_pattern(&self) -> bool {
        self.patterns()
            .any(|(_, pattern)| pattern.expressions.iter().next().is_some())
    }
}
