//! An expression: its text, its postfix program and its evaluation under the values of the variables.

use std::cmp::Ordering;
use std::fmt;
use std::sync::Arc;

use pm_numerics::{compare_exact, pow, sin_cos_degrees, sqrt, tan_degrees};

use crate::error::{ExpressionError, Operation};
use crate::parse::{Binary, Function, Instruction, Occurrence, parse};
use crate::quantity::{Quantity, Value};
use crate::table::VariableValues;

/// The text of an expression parsed: the way a user entered a number. Cloning it clones a pointer; a driver of a
/// number and the expression of a sketch dimension share it.
///
/// Two expressions are equal if their kept texts are.
///
/// Invariants: the program is the parse of the kept text, and the names are the variables of the program, sorted and
/// unique. Established by [`Expression::parse`], the only constructor.
///
/// # Cost
/// A pointer; behind it the text, about 16 bytes per token of the program and one string per name.
#[derive(Clone)]
pub struct Expression(Arc<Inner>);

/// What an [`Expression`] points to.
#[derive(Debug)]
struct Inner {
    /// The text as entered, without the leading `=` and outer whitespace.
    text: String,
    /// The characters before the kept text in the text as entered: the leading `=` and whitespace.
    lead: usize,
    /// The postfix program.
    program: Vec<Instruction>,
    /// The occurrences of variable names, in the order of the text.
    occurrences: Vec<Occurrence>,
    /// The variables, sorted and unique.
    names: Vec<String>,
}

impl Expression {
    /// Parses `text` by the language (see the crate) into its program. The text is kept without its leading `=` and
    /// outer whitespace.
    ///
    /// # Parameters
    /// - `text`: the text as entered, e.g. `=m2*(zp2+zg2)/2`, `2 in` or `1,5`.
    ///
    /// # Returns
    /// The expression; it names the variables of the text, which the parse does not look up.
    ///
    /// # Errors
    /// - [`ExpressionError::Syntax`] where the text is no expression of the language, e.g. at the `pi` of `2pi`, at
    ///   the end of `2+`, or where parentheses, signs and function calls nest deeper than [`crate::MAX_NESTING`].
    /// - [`ExpressionError::NoValue`] with [`Operation::Overflow`] at a literal beyond the range of `f64`, e.g.
    ///   `1e400`.
    ///
    /// Places count characters of `text`.
    ///
    /// # Cost
    /// O(length of the text), one vector of its characters.
    ///
    /// # Examples
    /// ```
    /// use pm_expression::{Expression, ExpressionError};
    ///
    /// let e = Expression::parse("= a2 + b/2 ")?;
    /// assert_eq!(e.text(), "a2 + b/2");
    /// assert_eq!(e.names(), ["a2", "b"]);
    /// // Implicit multiplication is not in the language: the error lies at the name after the number.
    /// assert_eq!(Expression::parse("2pi").err(), Some(ExpressionError::Syntax { at: 1 }));
    /// # Ok::<(), ExpressionError>(())
    /// ```
    pub fn parse(text: &str) -> Result<Expression, ExpressionError> {
        let leading = text.chars().take_while(|c| c.is_whitespace()).count();
        let after = &text[text.len() - text.trim_start().len()..];
        let (lead, kept) = match after.strip_prefix('=') {
            Some(rest) => (
                leading + 1 + rest.chars().take_while(|c| c.is_whitespace()).count(),
                rest.trim(),
            ),
            None => (leading, after.trim_end()),
        };
        let chars: Vec<char> = kept.chars().collect();
        let parsed = parse(&chars).map_err(|error| shifted(error, lead))?;
        let mut names: Vec<String> = parsed.occurrences.iter().map(|o| o.name.clone()).collect();
        names.sort_unstable();
        names.dedup();
        Ok(Expression(Arc::new(Inner {
            text: kept.to_string(),
            lead,
            program: parsed.program,
            occurrences: parsed.occurrences,
            names,
        })))
    }

    /// The text as entered, without the leading `=` and outer whitespace.
    ///
    /// # Examples
    /// ```
    /// use pm_expression::Expression;
    ///
    /// let e = Expression::parse(" = a2 / 2 ")?;
    /// assert_eq!(e.text(), "a2 / 2");
    /// # Ok::<(), pm_expression::ExpressionError>(())
    /// ```
    pub fn text(&self) -> &str {
        &self.0.text
    }

    /// The variables the expression names, sorted and unique.
    ///
    /// # Returns
    /// The names, case-sensitive as written.
    ///
    /// # Examples
    /// ```
    /// use pm_expression::{Expression, ExpressionError};
    ///
    /// assert_eq!(Expression::parse("b*a + a")?.names(), ["a", "b"]);
    /// # Ok::<(), ExpressionError>(())
    /// ```
    pub fn names(&self) -> &[String] {
        &self.0.names
    }

    /// True if the expression names no variable: its value is the same under every table, so a number entered with
    /// it keeps only the value.
    ///
    /// # Returns
    /// Whether no variable occurs.
    ///
    /// # Examples
    /// ```
    /// use pm_expression::{Expression, ExpressionError};
    ///
    /// assert!(Expression::parse("2 in + sqrt(2)")?.is_constant());
    /// assert!(!Expression::parse("=w/2")?.is_constant());
    /// # Ok::<(), ExpressionError>(())
    /// ```
    pub fn is_constant(&self) -> bool {
        self.0.names.is_empty()
    }

    /// The place of the first occurrence of `name` in the text as entered, in characters, and its length; none if
    /// the expression does not name it.
    pub(crate) fn place_of(&self, name: &str) -> Option<(usize, usize)> {
        self.0
            .occurrences
            .iter()
            .find(|o| o.name == name)
            .map(|o| (o.at + self.0.lead, o.len))
    }

    /// The expression with the variables renamed at once: every occurrence of the first name of a pair is replaced by
    /// its second, so that pairs may swap names. The rest of the text stays as it is.
    ///
    /// # Parameters
    /// - `renames`: pairs (old name, new name); an old name the expression does not name changes nothing.
    ///
    /// # Returns
    /// The renamed expression, with the places of the new text; the same expression where no name changes.
    ///
    /// # Preconditions
    /// Every new name is a variable name ([`crate::is_variable_name`]) and not reserved ([`crate::is_reserved`]), so
    /// that the new text parses as the old one does.
    ///
    /// # Cost
    /// O(length of the text) and a parse of the new text, where a name changes.
    ///
    /// # Examples
    /// ```
    /// use pm_expression::{Expression, ExpressionError};
    ///
    /// let e = Expression::parse("a + b*a")?;
    /// assert_eq!(e.renamed(&[("a", "width")]).text(), "width + b*width");
    /// assert_eq!(e.renamed(&[("a", "b"), ("b", "a")]).text(), "b + a*b");
    /// # Ok::<(), ExpressionError>(())
    /// ```
    pub fn renamed(&self, renames: &[(&str, &str)]) -> Expression {
        let new_name = |name: &str| renames.iter().find(|(old, _)| *old == name).map(|(_, new)| *new);
        if !self.0.names.iter().any(|name| new_name(name).is_some()) {
            return self.clone();
        }
        let chars: Vec<char> = self.0.text.chars().collect();
        let mut text = String::with_capacity(self.0.text.len());
        let mut from = 0;
        for occurrence in &self.0.occurrences {
            if let Some(new) = new_name(&occurrence.name) {
                text.extend(&chars[from..occurrence.at]);
                text.push_str(new);
                from = occurrence.at + occurrence.len;
            }
        }
        text.extend(&chars[from..]);
        Expression::parse(&text).expect("a variable renamed to a variable name that is not reserved parses as before")
    }

    /// The value of the expression under `values`, the arithmetic of IEEE 754 in the order of the program, which is
    /// the order of the text; square roots, powers and trigonometry from `pm_numerics`. Trigonometry takes degrees.
    ///
    /// # Parameters
    /// - `values`: the values of the variables of the part ([`crate::VariableTable::evaluate`]).
    ///
    /// # Returns
    /// The value and its quantity: a length in millimetres, an angle in degrees, or plain.
    ///
    /// # Errors
    /// - [`ExpressionError::UnknownName`] at the first occurrence of a name that `values` lacks.
    /// - [`ExpressionError::Quantities`] at an operator or a function whose operands it does not combine (see
    ///   [`Quantity`]).
    /// - [`ExpressionError::NoValue`] at an operation whose result is not a finite number: a division by zero, a power
    ///   without a real value or beyond the range of `f64`, the root of a negative number, the tangent of an odd
    ///   number of quarter turns, a sum, product or quotient beyond the range of `f64`.
    ///
    /// Places count characters of the text as entered.
    ///
    /// # Cost
    /// O(length of the program), a binary search per variable, one allocation for the stack.
    ///
    /// # Examples
    /// ```
    /// use pm_expression::{Expression, ExpressionError, Quantity, Value, VariableValues};
    ///
    /// let e = Expression::parse("2 in + 0.6 mm")?;
    /// assert_eq!(e.evaluate(&VariableValues::default())?, Value { value: 51.4, quantity: Quantity::Length });
    /// // A sign binds looser than a power.
    /// assert_eq!(Expression::parse("-2^2")?.evaluate(&VariableValues::default())?.value, -4.0);
    /// # Ok::<(), ExpressionError>(())
    /// ```
    pub fn evaluate(&self, values: &VariableValues) -> Result<Value, ExpressionError> {
        self.evaluate_with(|name| values.get(name))
    }

    /// The value of the expression with the variables `lookup` gives, as [`Expression::evaluate`] computes it.
    pub(crate) fn evaluate_with(&self, lookup: impl Fn(&str) -> Option<Value>) -> Result<Value, ExpressionError> {
        let lead = self.0.lead;
        let at = |place: u32| place as usize + lead;
        let mut stack: Vec<Value> = Vec::with_capacity(self.0.program.len());
        for instruction in &self.0.program {
            let value = match *instruction {
                Instruction::Literal { value, quantity } => Value { value, quantity },
                Instruction::Variable { occurrence } => {
                    let o = &self.0.occurrences[occurrence as usize];
                    lookup(&o.name).ok_or(ExpressionError::UnknownName {
                        at: o.at + lead,
                        len: o.len,
                    })?
                }
                Instruction::Negate => {
                    let a = pop(&mut stack);
                    Value {
                        value: -a.value,
                        quantity: a.quantity,
                    }
                }
                Instruction::Binary { operator, at: place } => {
                    let b = pop(&mut stack);
                    let a = pop(&mut stack);
                    binary(operator, a, b, at(place))?
                }
                Instruction::Function { function, at: place } => {
                    let a = pop(&mut stack);
                    apply(function, a, at(place))?
                }
            };
            stack.push(value);
        }
        Ok(pop(&mut stack))
    }
}

/// The top value of the stack of a program.
fn pop(stack: &mut Vec<Value>) -> Value {
    stack
        .pop()
        .expect("a parsed program pushes every operand before its operator")
}

/// `result` of `operation` at `at` as a value of `quantity`, if it is finite.
fn finite(result: f64, quantity: Quantity, operation: Operation, at: usize) -> Result<Value, ExpressionError> {
    if result.is_finite() {
        Ok(Value {
            value: result,
            quantity,
        })
    } else {
        Err(ExpressionError::NoValue { operation, at })
    }
}

/// `a operator b` at `at`.
fn binary(operator: Binary, a: Value, b: Value, at: usize) -> Result<Value, ExpressionError> {
    match operator {
        Binary::Add => finite(
            a.value + b.value,
            a.quantity.sum(b.quantity, at)?,
            Operation::Overflow,
            at,
        ),
        Binary::Subtract => finite(
            a.value - b.value,
            a.quantity.sum(b.quantity, at)?,
            Operation::Overflow,
            at,
        ),
        Binary::Multiply => finite(
            a.value * b.value,
            a.quantity.product(b.quantity, at)?,
            Operation::Overflow,
            at,
        ),
        Binary::Divide => {
            let quantity = a.quantity.quotient(b.quantity, at)?;
            if compare_exact(b.value, 0.0, "a divisor of exactly zero has no quotient") == Ordering::Equal {
                return Err(ExpressionError::NoValue {
                    operation: Operation::Divide,
                    at,
                });
            }
            finite(a.value / b.value, quantity, Operation::Overflow, at)
        }
        Binary::Power => {
            a.quantity.plain(at)?;
            b.quantity.plain(at)?;
            finite(pow(a.value, b.value), Quantity::Plain, Operation::Power, at)
        }
    }
}

/// `function(a)` at `at`.
fn apply(function: Function, a: Value, at: usize) -> Result<Value, ExpressionError> {
    match function {
        Function::Sqrt => {
            a.quantity.plain(at)?;
            if compare_exact(
                a.value,
                0.0,
                "the sign of a radicand decides whether it has a real root",
            ) == Ordering::Less
            {
                return Err(ExpressionError::NoValue {
                    operation: Operation::Root,
                    at,
                });
            }
            Ok(Value::plain(sqrt(a.value)))
        }
        Function::Sin | Function::Cos => {
            a.quantity.angle(at)?;
            let (s, c) = sin_cos_degrees(a.value);
            Ok(Value::plain(if function == Function::Sin { s } else { c }))
        }
        Function::Tan => {
            a.quantity.angle(at)?;
            let tangent = tan_degrees(a.value).ok_or(ExpressionError::NoValue {
                operation: Operation::Tangent,
                at,
            })?;
            Ok(Value::plain(tangent))
        }
        Function::Abs => Ok(Value {
            value: a.value.abs(),
            quantity: a.quantity,
        }),
    }
}

/// `error` with its places moved by `lead` characters, from the kept text to the text as entered.
fn shifted(error: ExpressionError, lead: usize) -> ExpressionError {
    match error {
        ExpressionError::Syntax { at } => ExpressionError::Syntax { at: at + lead },
        ExpressionError::UnknownName { at, len } => ExpressionError::UnknownName { at: at + lead, len },
        ExpressionError::Quantities { at } => ExpressionError::Quantities { at: at + lead },
        ExpressionError::NoValue { operation, at } => ExpressionError::NoValue {
            operation,
            at: at + lead,
        },
        ExpressionError::WrongQuantity { .. } | ExpressionError::NotACount { .. } => error,
    }
}

impl PartialEq for Expression {
    fn eq(&self, other: &Expression) -> bool {
        self.0.text == other.0.text
    }
}

impl fmt::Debug for Expression {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "Expression({:?})", self.0.text)
    }
}
