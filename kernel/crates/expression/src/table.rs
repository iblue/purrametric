//! The variable table of a part: named expressions in the order the user gives them, and their evaluation.

use std::cmp::Reverse;
use std::collections::BinaryHeap;

use crate::error::ExpressionError;
use crate::expression::Expression;
use crate::parse::reserved_words;
use crate::quantity::Value;

/// A row of the variable table: a name and the text of its expression.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Variable {
    /// The name, case-sensitive.
    pub name: String,
    /// The expression as entered.
    pub expression: String,
}

/// The variables of a part, in the order the user gives them. The value of a variable does not depend on the order;
/// it serves the user and the order in which errors are reported.
///
/// Invariant: none; [`VariableTable::evaluate`] says whether the table is valid.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct VariableTable {
    rows: Vec<Variable>,
}

/// Why a row of the variable table has no value. Every error names its row, counted from 0.
#[derive(Clone, Debug, PartialEq)]
pub enum VariableError {
    /// The name is no variable name ([`is_variable_name`]).
    BadName {
        /// The row.
        row: usize,
    },
    /// The name is reserved ([`is_reserved`]): `pi`, a function or a unit, in any case.
    Reserved {
        /// The row.
        row: usize,
    },
    /// An earlier row has the same name.
    Duplicate {
        /// The row.
        row: usize,
    },
    /// The expression of the row does not parse or has no value; a name that is no variable of the table is
    /// [`ExpressionError::UnknownName`].
    Expression {
        /// The row.
        row: usize,
        /// The error, with places in the expression of the row as entered.
        error: ExpressionError,
    },
    /// The row lies on a cycle of references.
    Cycle {
        /// The row.
        row: usize,
    },
    /// The expression names a variable that has an error.
    Upstream {
        /// The row.
        row: usize,
        /// The row of the variable with the error, the first in the order of the table.
        on: usize,
    },
}

impl VariableError {
    /// The row the error belongs to.
    ///
    /// # Examples
    /// ```
    /// use pm_expression::{Variable, VariableTable};
    ///
    /// let row = |name: &str, expression: &str| Variable { name: name.into(), expression: expression.into() };
    /// let errors = VariableTable::new(vec![row("a", "1"), row("a", "2")]).evaluate().expect_err("a duplicate");
    /// // The second row repeats the name of the first.
    /// assert_eq!(errors[0].row(), 1);
    /// ```
    pub fn row(&self) -> usize {
        match *self {
            VariableError::BadName { row }
            | VariableError::Reserved { row }
            | VariableError::Duplicate { row }
            | VariableError::Expression { row, .. }
            | VariableError::Cycle { row }
            | VariableError::Upstream { row, .. } => row,
        }
    }
}

/// The values of the variables of a valid table, sorted by name for a binary search.
///
/// Invariant: one value per row of a valid table, sorted by name, each name once. Established by
/// [`VariableTable::evaluate`]; the default holds no variable.
///
/// # Cost
/// One name and one value per variable.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct VariableValues {
    values: Vec<(String, Value)>,
}

impl VariableValues {
    /// The value of the variable `name`; none if the table has none of that name.
    ///
    /// # Parameters
    /// - `name`: the name, case-sensitive.
    ///
    /// # Returns
    /// The value of the variable.
    ///
    /// # Cost
    /// O(log n) comparisons of names.
    ///
    /// # Examples
    /// ```
    /// use pm_expression::{Variable, VariableTable, VariableValues};
    ///
    /// let table = VariableTable::new(vec![Variable { name: "w".into(), expression: "40".into() }]);
    /// let values = table.evaluate().expect("a valid table");
    /// assert_eq!(values.get("w").map(|v| v.value), Some(40.0));
    /// assert_eq!(values.get("W"), None);
    /// assert_eq!(VariableValues::default().get("w"), None);
    /// ```
    pub fn get(&self, name: &str) -> Option<Value> {
        self.values
            .binary_search_by(|(n, _)| n.as_str().cmp(name))
            .ok()
            .map(|i| self.values[i].1)
    }
}

impl VariableTable {
    /// The table of `rows`, in their order; whether it is valid is found by [`VariableTable::evaluate`].
    ///
    /// # Parameters
    /// - `rows`: the variables, in the order the user gives them.
    ///
    /// # Examples
    /// ```
    /// use pm_expression::{Variable, VariableTable};
    ///
    /// let table = VariableTable::new(vec![Variable { name: "w".into(), expression: "40".into() }]);
    /// assert_eq!(table.rows()[0].name, "w");
    /// ```
    pub fn new(rows: Vec<Variable>) -> VariableTable {
        VariableTable { rows }
    }

    /// The rows, in their order.
    ///
    /// # Examples
    /// ```
    /// use pm_expression::{Variable, VariableTable};
    ///
    /// let table = VariableTable::new(vec![Variable { name: "w".into(), expression: "40".into() }]);
    /// assert_eq!(table.rows().len(), 1);
    /// ```
    pub fn rows(&self) -> &[Variable] {
        &self.rows
    }

    /// True if the table has no row.
    ///
    /// # Examples
    /// ```
    /// use pm_expression::VariableTable;
    ///
    /// assert!(VariableTable::default().is_empty());
    /// ```
    pub fn is_empty(&self) -> bool {
        self.rows.is_empty()
    }

    /// The values of the variables, evaluated in the order of their references (Kahn's algorithm, ties by the row),
    /// so that the values do not depend on the order of the rows ([`VariableTable::evaluate_rows`]).
    ///
    /// # Returns
    /// The value of every row, if every row is valid.
    ///
    /// # Errors
    /// Every error of the table, one per row, sorted by row, as [`VariableTable::evaluate_rows`] gives them.
    ///
    /// # Cost
    /// That of [`VariableTable::evaluate_rows`], and the sort of the names.
    ///
    /// # Examples
    /// ```
    /// use pm_expression::{Variable, VariableError, VariableTable};
    ///
    /// let row = |name: &str, expression: &str| Variable { name: name.into(), expression: expression.into() };
    /// // A variable may name one of a later row.
    /// let table = VariableTable::new(vec![row("a2", "m2*(zp2+zg2)/2"), row("m2", "1.25"), row("zp2", "12"),
    ///     row("zg2", "36")]);
    /// assert_eq!(table.evaluate().expect("a valid table").get("a2").map(|v| v.value), Some(30.0));
    /// let cycle = VariableTable::new(vec![row("a", "b"), row("b", "a+1")]);
    /// let cycles = vec![VariableError::Cycle { row: 0 }, VariableError::Cycle { row: 1 }];
    /// assert_eq!(cycle.evaluate().err(), Some(cycles));
    /// ```
    pub fn evaluate(&self) -> Result<VariableValues, Vec<VariableError>> {
        let rows = self.evaluate_rows();
        let errors: Vec<VariableError> = rows.iter().filter_map(|row| row.as_ref().err().cloned()).collect();
        if !errors.is_empty() {
            return Err(errors);
        }
        // Every name is valid and unique once every row is.
        let mut values: Vec<(String, Value)> = self
            .rows
            .iter()
            .zip(rows)
            .map(|(variable, row)| {
                (
                    variable.name.clone(),
                    row.expect("a row without an error has its value"),
                )
            })
            .collect();
        values.sort_by(|a, b| a.0.cmp(&b.0));
        Ok(VariableValues { values })
    }

    /// Per row its value or its error, evaluated in the order of the references (Kahn's algorithm, ties by the row),
    /// so that the values do not depend on the order of the rows; for the live view of a table being edited, which
    /// shows the values of the valid rows beside the errors of the others.
    ///
    /// A row is valid if its name is a variable name that is not reserved and no earlier row has, its expression
    /// parses, names only variables of the table (a name means its first row) and has a value, and no variable it
    /// names, directly or not, has an error or names it back.
    ///
    /// # Returns
    /// Per row, in the order of the rows, its value, or its error: [`VariableError::BadName`],
    /// [`VariableError::Reserved`] and [`VariableError::Duplicate`] for the name; [`VariableError::Expression`] for an
    /// expression that does not parse, names no variable of the table or has no value; [`VariableError::Cycle`] for a
    /// row on a cycle of references; [`VariableError::Upstream`] for a row that names one with an error.
    ///
    /// # Cost
    /// O(n log n + t) for n rows and t tokens; on a cycle O(n · (n + r)) more for r references, to tell the rows on a
    /// cycle from those behind one.
    ///
    /// # Examples
    /// ```
    /// use pm_expression::{Variable, VariableError, VariableTable};
    ///
    /// let row = |name: &str, expression: &str| Variable { name: name.into(), expression: expression.into() };
    /// let table = VariableTable::new(vec![row("w", "40"), row("h", "w/0")]);
    /// let rows = table.evaluate_rows();
    /// // The valid row has its value beside the error of the other.
    /// assert_eq!(rows[0].as_ref().map(|v| v.value), Ok(40.0));
    /// assert!(matches!(rows[1], Err(VariableError::Expression { row: 1, .. })));
    /// ```
    pub fn evaluate_rows(&self) -> Vec<Result<Value, VariableError>> {
        let n = self.rows.len();
        let mut errors: Vec<Option<VariableError>> = vec![None; n];
        // The rows of each valid name, sorted by name; a name means its first row.
        let mut names: Vec<(&str, usize)> = Vec::with_capacity(n);
        for (row, variable) in self.rows.iter().enumerate() {
            let name = variable.name.as_str();
            if !is_variable_name(name) {
                errors[row] = Some(VariableError::BadName { row });
            } else if is_reserved(name) {
                errors[row] = Some(VariableError::Reserved { row });
            } else {
                names.push((name, row));
            }
        }
        names.sort_by(|a, b| a.0.cmp(b.0).then(a.1.cmp(&b.1)));
        for pair in names.windows(2) {
            if pair[0].0 == pair[1].0 {
                let row = pair[1].1;
                errors[row] = Some(VariableError::Duplicate { row });
            }
        }
        names.dedup_by(|later, earlier| later.0 == earlier.0);
        let row_of = |name: &str| names.binary_search_by(|(n, _)| n.cmp(&name)).ok().map(|i| names[i].1);
        // The expression of every row with a valid name, and the rows it names.
        let mut expressions: Vec<Option<Expression>> = vec![None; n];
        let mut references: Vec<Vec<usize>> = vec![Vec::new(); n];
        for (row, variable) in self.rows.iter().enumerate() {
            if errors[row].is_some() {
                continue;
            }
            let expression = match Expression::parse(&variable.expression) {
                Ok(expression) => expression,
                Err(error) => {
                    errors[row] = Some(VariableError::Expression { row, error });
                    continue;
                }
            };
            let unknown = expression
                .names()
                .iter()
                .filter(|name| row_of(name).is_none())
                .filter_map(|name| expression.place_of(name))
                .min();
            if let Some((at, len)) = unknown {
                errors[row] = Some(VariableError::Expression {
                    row,
                    error: ExpressionError::UnknownName { at, len },
                });
                continue;
            }
            references[row] = expression.names().iter().filter_map(|name| row_of(name)).collect();
            expressions[row] = Some(expression);
        }
        // Kahn's algorithm: a row is ready once every row it names is done, with a value or an error.
        let mut dependents: Vec<Vec<usize>> = vec![Vec::new(); n];
        let mut waiting: Vec<usize> = vec![0; n];
        for (row, named) in references.iter().enumerate() {
            for &on in named {
                dependents[on].push(row);
            }
            waiting[row] = named.len();
        }
        let mut kahn = Kahn {
            dependents,
            waiting,
            done: vec![false; n],
            ready: BinaryHeap::new(),
        };
        for (row, error) in errors.iter().enumerate() {
            if error.is_some() {
                kahn.finish(row);
            }
        }
        for row in 0..n {
            if !kahn.done[row] && kahn.waiting[row] == 0 {
                kahn.ready.push(Reverse(row));
            }
        }
        let mut values: Vec<Option<Value>> = vec![None; n];
        while let Some(Reverse(row)) = kahn.ready.pop() {
            if kahn.done[row] {
                continue;
            }
            let failed = references[row].iter().copied().filter(|&on| errors[on].is_some()).min();
            if let Some(on) = failed {
                errors[row] = Some(VariableError::Upstream { row, on });
            } else {
                let expression = expressions[row]
                    .as_ref()
                    .expect("a row without an error has its expression");
                let lookup = |name: &str| row_of(name).and_then(|r| values[r]);
                match expression.evaluate_with(lookup) {
                    Ok(value) => values[row] = Some(value),
                    Err(error) => errors[row] = Some(VariableError::Expression { row, error }),
                }
            }
            kahn.finish(row);
        }
        let done = kahn.done;
        // What is left lies on a cycle of references or behind one.
        let left: Vec<usize> = (0..n).filter(|&row| !done[row]).collect();
        for &row in &left {
            errors[row] = Some(if on_cycle(row, &references, &done) {
                VariableError::Cycle { row }
            } else {
                let on = references[row]
                    .iter()
                    .copied()
                    .filter(|&on| !done[on])
                    .min()
                    .expect("a row left behind names a row left behind");
                VariableError::Upstream { row, on }
            });
        }
        errors
            .into_iter()
            .zip(values)
            .map(|(error, value)| match error {
                Some(error) => Err(error),
                None => Ok(value.expect("a row without an error has its value")),
            })
            .collect()
    }

    /// The table, whose rows carry their new names already, with its expressions rewritten for variables renamed at
    /// once: every expression that names the first name of a pair names its second instead ([`Expression::renamed`]).
    /// A pair is applied only where the rewritten expressions then name the renamed variable and no other: its new
    /// name is a variable name, not reserved, and the name of exactly one row. An expression that does not parse stays
    /// as it is.
    ///
    /// # Parameters
    /// - `renames`: pairs (old name, new name).
    ///
    /// # Returns
    /// The table with the rewritten expressions; the rows keep their names and their order.
    ///
    /// # Cost
    /// O(rows · pairs) to check the new names, a parse per row.
    ///
    /// # Examples
    /// ```
    /// use pm_expression::{Variable, VariableTable};
    ///
    /// let row = |name: &str, expression: &str| Variable { name: name.into(), expression: expression.into() };
    /// // The first row was w and is named width now.
    /// let table = VariableTable::new(vec![row("width", "40"), row("h", "w/2")]);
    /// let renamed = table.renamed(&[("w", "width")]);
    /// assert_eq!(renamed.rows(), [row("width", "40"), row("h", "width/2")]);
    /// ```
    pub fn renamed(&self, renames: &[(&str, &str)]) -> VariableTable {
        let applied: Vec<(&str, &str)> = renames
            .iter()
            .filter(|(_, new)| {
                is_variable_name(new) && !is_reserved(new) && self.rows.iter().filter(|v| v.name == *new).count() == 1
            })
            .copied()
            .collect();
        let rows = self
            .rows
            .iter()
            .map(|variable| {
                let expression = match Expression::parse(&variable.expression) {
                    Ok(e) if e.names().iter().any(|n| applied.iter().any(|(old, _)| old == n)) => {
                        e.renamed(&applied).text().to_string()
                    }
                    Ok(_) | Err(_) => variable.expression.clone(),
                };
                Variable {
                    name: variable.name.clone(),
                    expression,
                }
            })
            .collect();
        VariableTable { rows }
    }
}

/// The state of Kahn's algorithm over the references of the rows.
struct Kahn {
    /// Per row the rows that name it.
    dependents: Vec<Vec<usize>>,
    /// Per row the rows it names that are not done.
    waiting: Vec<usize>,
    /// Per row whether it has its value or its error.
    done: Vec<bool>,
    /// The rows whose references are done, the lowest first.
    ready: BinaryHeap<Reverse<usize>>,
}

impl Kahn {
    /// Marks `row` done and makes ready the rows that waited for it last.
    fn finish(&mut self, row: usize) {
        self.done[row] = true;
        for &d in &self.dependents[row] {
            self.waiting[d] -= 1;
            if self.waiting[d] == 0 && !self.done[d] {
                self.ready.push(Reverse(d));
            }
        }
    }
}

/// True if `row` can reach itself along the references among the rows that are not done.
fn on_cycle(row: usize, references: &[Vec<usize>], done: &[bool]) -> bool {
    let mut seen = vec![false; references.len()];
    let mut stack: Vec<usize> = references[row].iter().copied().filter(|&r| !done[r]).collect();
    while let Some(r) = stack.pop() {
        if r == row {
            return true;
        }
        if seen[r] {
            continue;
        }
        seen[r] = true;
        stack.extend(references[r].iter().copied().filter(|&next| !done[next]));
    }
    false
}

/// True if `name` is a variable name of the language: ASCII, a letter or `_` first, then letters, digits and `_`.
/// Whether it is reserved is [`is_reserved`].
///
/// # Parameters
/// - `name`: the name to check.
///
/// # Returns
/// Whether the name has the form of a variable.
///
/// # Examples
/// ```
/// use pm_expression::is_variable_name;
///
/// assert!(is_variable_name("zg2") && is_variable_name("_w"));
/// assert!(!is_variable_name("2w") && !is_variable_name("a-b") && !is_variable_name("ä") && !is_variable_name(""));
/// ```
pub fn is_variable_name(name: &str) -> bool {
    let mut chars = name.chars();
    chars
        .next()
        .is_some_and(|first| first.is_ascii_alphabetic() || first == '_')
        && chars.all(|c| c.is_ascii_alphanumeric() || c == '_')
}

/// True if `name` is a word of the language, in any case: `pi`, a function or a unit. A variable may not be named
/// so.
///
/// # Parameters
/// - `name`: the name to check.
///
/// # Returns
/// Whether the name is reserved.
///
/// # Examples
/// ```
/// use pm_expression::is_reserved;
///
/// assert!(is_reserved("PI") && is_reserved("Sin") && is_reserved("mm") && is_reserved("In"));
/// assert!(!is_reserved("mm2") && !is_reserved("width"));
/// ```
pub fn is_reserved(name: &str) -> bool {
    reserved_words().any(|word| word.eq_ignore_ascii_case(name))
}
