//! The numbers of instances of a pattern as numbers of the part: the expressions of its variables they follow, and how
//! a sketch takes other numbers.
//!
//! Other values of the variables set numbers and nothing else ([`Sketch::with_counts`]), as they do for a dimension
//! ([`Sketch::with_values`]). The instances stay as they were made: one beyond a smaller number is there with everything
//! on it, one that a greater number adds is not there yet. The next solve that starts from the stored sketch, at the
//! latest when its feature regenerates, brings them up to date ([`Sketch::with_derived`]). So a sketch is a function of
//! what was edited last and of the numbers now, and not of the numbers in between: where a number shrinks and grows
//! again, the dimension of the user on the last instance is there again.

use pm_expression::Expression;
use pm_naming::Name;

use crate::error::SketchError;
use crate::sketch::Sketch;

use super::Steps;

/// The expressions of variables of the part that the numbers of instances of a pattern follow
/// ([`crate::SketchPattern::expressions`]): each number holds the value of its expression.
///
/// # Cost
/// 16 bytes; a clone counts two references.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct CountExpressions {
    /// That of the number along the first direction, or about the axis; none where it follows none.
    pub first: Option<Expression>,
    /// That of the number along the second direction; none where it follows none, and without a second direction.
    pub second: Option<Expression>,
}

impl CountExpressions {
    /// The expressions there are, in the order of the directions.
    ///
    /// # Examples
    /// ```
    /// use pm_expression::Expression;
    /// use pm_sketch::CountExpressions;
    ///
    /// let teeth = Expression::parse("=z").expect("an expression");
    /// let follows = CountExpressions { first: Some(teeth.clone()), second: None };
    /// assert_eq!(follows.iter().collect::<Vec<_>>(), [&teeth]);
    /// assert_eq!(CountExpressions::default().iter().count(), 0);
    /// ```
    pub fn iter(&self) -> impl Iterator<Item = &Expression> {
        self.first.iter().chain(&self.second)
    }

    /// The same with `change` applied to each expression there is, e.g. a variable renamed in it.
    ///
    /// # Examples
    /// ```
    /// use pm_expression::Expression;
    /// use pm_sketch::CountExpressions;
    ///
    /// let of = |text| Expression::parse(text).expect("an expression");
    /// let follows = CountExpressions { first: Some(of("=z")), second: None };
    /// let renamed = follows.map(|e| e.renamed(&[("z", "teeth")]));
    /// assert_eq!(renamed, CountExpressions { first: Some(of("=teeth")), second: None });
    /// ```
    pub fn map(&self, change: impl Fn(&Expression) -> Expression) -> CountExpressions {
        CountExpressions {
            first: self.first.as_ref().map(&change),
            second: self.second.as_ref().map(&change),
        }
    }
}

impl Sketch {
    /// The sketch with other numbers of instances of its patterns and nothing else changed: no instance is made or
    /// goes, no point moves, nothing is solved. Fills a gap: the variables of the part change, and the numbers that
    /// follow them change with them; the sketch is brought up to date where it is solved next (module doc).
    ///
    /// # Parameters
    /// - `counts`: patterns by name, each with its numbers along its two directions, the seed included; 1 along one that
    ///   does not exist.
    ///
    /// # Returns
    /// The sketch with the new numbers. Until it is brought up to date it may hold instances beyond them and lack some
    /// within them.
    ///
    /// # Preconditions
    /// The second number of a pattern without a second direction is 1.
    ///
    /// # Errors
    /// [`SketchError::Unknown`] for a name of no object; [`SketchError::WrongEntityKind`] for one that is no pattern;
    /// [`SketchError::InstanceCount`] for a number of 0 or more than [`crate::MAX_PATTERN_INSTANCES`] instances in all.
    /// The sketch is left as it was.
    ///
    /// # Cost
    /// O(log n) per name to find it, and a copy of each changed pattern.
    pub fn with_counts(&self, counts: &[(Name, (u32, u32))]) -> Result<Sketch, SketchError> {
        let mut sketch = self.clone();
        for (name, counts) in counts {
            let id = sketch.pattern_id(name)?;
            Steps::check(*counts, &sketch.pattern(id).skipped)?;
            let pattern = sketch.patterns_arena_mut().get_mut(id);
            pattern.layout = pattern.layout.with_counts(*counts);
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
    /// [`SketchError::Unknown`] for a name of no object; [`SketchError::WrongEntityKind`] for one that is no pattern, and
    /// with a pattern without a second direction for an expression of the number along it. The sketch is left as it was.
    ///
    /// # Cost
    /// O(log n) per name to find it, and a copy of each changed pattern.
    pub fn with_count_expressions(&self, expressions: &[(Name, CountExpressions)]) -> Result<Sketch, SketchError> {
        let mut sketch = self.clone();
        for (name, expressions) in expressions {
            let id = sketch.pattern_id(name)?;
            let pattern = sketch.patterns_arena_mut().get_mut(id);
            if expressions.second.is_some() && !pattern.layout.has_second() {
                return Err(SketchError::WrongEntityKind(name.clone()));
            }
            pattern.expressions = expressions.clone();
        }
        Ok(sketch)
    }

    /// The sketch with the instances its patterns have with their numbers now, not solved: what the application opens of
    /// a sketch whose numbers changed since it was solved and that does not solve with them, so that the user repairs it
    /// as it is meant to be. Itself where its instances cannot be brought up to date, e.g. as a seed became a curve that
    /// no pattern repeats: the first edit says so.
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

    /// Whether the number of a pattern follows an expression.
    ///
    /// # Cost
    /// O(patterns).
    pub(crate) fn has_driven_count(&self) -> bool {
        self.patterns()
            .any(|(_, pattern)| pattern.expressions.iter().next().is_some())
    }
}
