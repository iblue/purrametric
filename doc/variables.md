Status: draft, not signed off.

# Variables and expressions

This document specifies the variables of a part and the expressions that drive its numbers. It covers the variable table, the language of expressions, when values are applied and what regenerates, how a sketch dimension takes the value of an expression, how the part file and the protocol carry all of this, and the equations dialog of the UI. It also specifies how the variables and expressions of files of the earlier application (`.fwpart`) are translated. The radius difference, the other sketch dimension the earlier application has and this kernel lacks, is in [sketch-radius-difference.md](sketch-radius-difference.md). How the code is documented is in [writing-docs.md](writing-docs.md).

## Goal

A user names numbers of the part, e.g. `m2 = 1.25` or `a2 = m2*(zp2+zg2)/2`. Any number of a feature and any sketch dimension can follow an expression of these names, e.g. `=a2` or `=dh/2-db/2+flat+1`. When a variable changes, every number that follows it changes, and the part regenerates from the first feature that changed. Every number field accepts an expression. An expression that names a variable is kept. An expression that names none is evaluated and stored as a plain value.

The earlier application has all of this, and its files use it. The corpus of the earlier application has 639 parts:

- 6 of them have variables, 62 variables in all, and every variable is a plain number without a unit.
- 168 sketch dimensions follow an expression: 79 vertical distances, 76 horizontal distances, 9 diameters, 2 aligned distances and 2 angles.
- 22 feature numbers follow an expression: `plane.offset` 7, `cpattern.count` 6, `surfaceExtrude.depth` 4, `extrude.depth` 3, `hole.depth` 1 and `freeform.edits[].dz` 1.
- 15 more are inside an `insertPart`.
- The expressions use the functions `abs`, `sin` and `cos`. They use no `sqrt`, no `tan`, no units and no decimal comma.

This kernel has none of it. Every number is a value. The UI has its own evaluator for typed entries (`app/packages/ui/src/features/expression.ts`), and it forgets the expression once it has evaluated it.

## Principle

**An expression is a way of entering a number, not a kind of number.** Every number of the part keeps its value, as now. A *driven* number also has an expression in the part's variables, and its value is the value of that expression. Three rules follow from this.

1. **Expressions name only variables.** They do not name dimensions, features or geometry. So the value of every driven number is a function of the variable table alone.
2. **Values are applied when the table or an expression changes, not when the part regenerates.** The change sets the new values into the features, as typing them would. The part then regenerates from the first feature whose value changed. Regeneration, preview, rollback, patterns and the file read numbers as they do now.
3. **A change is refused exactly where typing the same value by hand would be refused.** Three things refuse the change: a count that is not a whole number, a sketch dimension outside its range, and a sketch that does not solve with the new value. A value the feature cannot build with is accepted, and the feature fails at regeneration, as it would if the value were typed.

Rule 2 answers the question of evaluating "once per regeneration": the table is evaluated once per change. That is never more often than once per regeneration, and it gives the same values, because they depend on the table alone.

**A number keeps its expression where the number lives.**

- A feature keeps the drivers of its numbers in its header.
- A sketch dimension keeps its expression on its constraint, beside its label.

Both go with their object when it is copied, deleted or undone. No table outside a feature points into it.

Rejected alternatives:

- **A table of drivers at the part, keyed by feature and number.** It would point into features. These can be deleted, renamed or edited in an open sketch with its own history, so its entries would dangle.
- **A type "number or expression" in every field of every feature.** It would change every feature, the protocol, the file and the tests. Yet every reader of a number needs only its value.

## Table of cases

| # | Situation | Result |
|---|---|---|
| 1 | A field gets an expression without a variable, e.g. `10+5` or `2 in` | The value is stored, without a driver, as in the earlier application. |
| 2 | A field gets an expression that names a variable | The driver is stored, and the value is its evaluation. |
| 3 | The text is no expression | `Expression.Syntax { at }`. The field is marked and nothing changes. |
| 4 | A name is no variable | `Expression.UnknownName { at, len }` |
| 5 | The result is of a quantity the field does not take, e.g. `10 mm` for an angle | `Expression.WrongQuantity.<found>` |
| 6 | An operation gets quantities it does not combine, e.g. `10 mm + 30 deg` or `sqrt(4 mm)` | `Expression.Quantities { at }` |
| 7 | A result is not a finite number: division by zero, the root of a negative number, the tangent of 90°, an overflow | `Expression.NoValue.<operation> { at }` |
| 8 | A count is not a whole number, or lies outside 0 to 2³² − 1 | `Expression.NotACount { value }` |
| 9 | A variable name is no identifier, is reserved, or appears twice | `Variable.BadName`, `Variable.Reserved` or `Variable.Duplicate`, with the row |
| 10 | Variables refer to each other in a cycle | `Variable.Cycle` on every variable of the cycle |
| 11 | A variable names a variable that has an error | `Variable.Upstream { on }` |
| 12 | The table has any error | The dialog shows each error at its row, and its OK is refused. |
| 13 | A variable changes, but no driven value changes | No feature is replaced and nothing regenerates. |
| 14 | A variable changes, and the values of features k … m change | Those features are replaced, and the part regenerates from k. |
| 15 | A driven dimension of a sketch changes, and the sketch solves | The sketch is replaced by the one the open sketch would give with `SetValue`. |
| 16 | A driven dimension leaves its range | The change is refused with `Sketch.OutOfRange`, naming the sketch. |
| 17 | The sketch does not solve with the new values | The change is refused with `Sketch.NotConverged` or `Sketch.Overconstrained`, naming the sketch. |
| 18 | A driven value lets the feature fail, e.g. a length of 0 or a Boolean that fails | The change is accepted, and the feature fails at regeneration with its own error. |
| 19 | A variable that an expression uses is deleted | Refused with `Variable.InUse`, naming the features that use it. |
| 20 | A variable is renamed | Every expression that names it is rewritten, no value changes and nothing regenerates. |
| 21 | A feature is deleted | Its drivers go with it. |
| 22 | A dimension is deleted in the open sketch | Its expression goes with it. |
| 23 | A plain value is typed into a driven field | The driver is removed and the value is stored. |
| 24 | The user drags the handle of a driven number | The handle does not drag. A dragged sketch point is solved with the driven dimension held, as with any dimension. |
| 25 | A feature is suppressed or after the rollback marker | Its drivers are applied all the same. |
| 26 | A pattern varies a driven number | The variation applies to the copies, and the seed keeps the driven value. |
| 27 | A file is opened whose stored values differ from the evaluation | The variables are applied as in rows 13 and 14. |
| 28 | A file has an expression that does not parse, a table with an error, or a driver on a number the feature lacks | The file is refused with `BadRequest`. |
| 29 | A field is outside the part (analysis tools, density) or is the number of a sketch tool (sides of a polygon) | It is evaluated once with the current table, and no driver is kept. |
| 30 | A sketch or a cage is open | `SetVariables` is refused with `WrongState`, like every other edit of the part. |
| 31 | Undo or redo | A change of the table is one step of the history. |

## Definition

### The language

The language is the language of the earlier application, made strict where that application silently accepted nonsense. The grammar, with whitespace allowed between any two tokens:

```text
input     = [ "=" ] sum
sum       = product { ( "+" | "-" ) product }
product   = power { ( "*" | "/" ) power }
power     = primary [ "^" power ]                 right-associative: 2^3^2 = 2^9
primary   = "(" sum ")"
          | "-" power | "+" power                 a sign binds looser than ^: -2^2 = -4, 2^-2 = 0.25
          | function "(" sum ")"                  sin(30)^2 = (sin 30)^2
          | "pi"
          | variable
          | number [ unit ]
number    = ( digits [ point [ digits ] ] | point digits ) [ exponent ]
point     = "." | ","                             a comma is a decimal point
exponent  = ( "e" | "E" ) [ "+" | "-" ] digits    only if digits follow; else the "e" is no part of the number
unit      = "mm" | "cm" | "m" | "in" | "deg" | "°"   not followed by a letter
function  = "sqrt" | "sin" | "cos" | "tan" | "abs"
variable  = ( letter | "_" ) { letter | digit | "_" }
```

- **Case.** Units, functions and `pi` ignore case. Variable names are case-sensitive.
- **Reserved names.** `pi`, the functions and the units are reserved, ignoring case.
- **Variable names.** A variable has an ASCII name that matches `variable` and is not reserved.
- **Not in the language.** Implicit multiplication (`2pi`) and a unit after anything but a number (`(2+3) mm`) are syntax errors. Functions with several arguments do not exist; the comma is taken as a decimal point.
- **Nesting.** Parentheses, signs and function calls nest at most `MAX_NESTING` deep. `MAX_NESTING` = 256 lies far beyond any expression a person writes and bounds the depth of the recursive parse. Deeper nesting is a syntax error at the position where the limit is reached.

### Quantities

Every value carries a quantity: plain, length or angle.

- **Numbers.** A number without a unit is plain. `mm`, `cm`, `m` and `in` make a length in millimetres, by the factors 1, 10, 1000 and 25.4. `deg` and `°` make an angle in degrees.
- **Variables and `pi`.** A variable has the quantity of its expression. `pi` is plain.
- **Combining quantities.** A plain operand takes the quantity of the other operand. The rules per operation:

| Operation | Allowed | Result |
|---|---|---|
| `a + b`, `a - b` | the same quantity, or one of them plain | that quantity |
| `a * b` | at most one of them not plain | that quantity |
| `a / b` | `b` plain; or both of the same quantity | the quantity of `a`; plain for two of the same quantity |
| `a ^ b`, `sqrt(a)` | plain only | plain |
| `abs(a)`, a sign | any quantity | the quantity of `a` |
| `sin`, `cos`, `tan` | plain (taken as degrees) or angle | plain |

Anything else is `Quantities { at }`, with `at` at the operator or the function. Examples are an area, the reciprocal of a length, and a length added to an angle. The earlier application took units as plain factors and so accepted `10 cm + 5 deg = 105`. This language refuses that, and so does the current evaluator of the UI.

### The kinds of numbers

The kind of a number says what it accepts and how its value is stored. It is a property of the number, not of the expression.

| Kind | Accepts | Stored value |
|---|---|---|
| Length | length, or plain as millimetres | millimetres |
| Angle | angle, or plain as degrees | radians: the conversion of an entered angle takes place here and only here |
| Percent | plain, as percent | the share, value / 100 |
| Plain | plain | the value |
| Count | plain, and whole within the relative resolution | the whole number as `u32` |

A count is whole if `compare_with_tolerance(v, round(v), parameter_resolution_at(v))` is `Within`. That tolerance is the relative resolution of a number computed in double precision. `Less` and `Greater` give `NotACount`. The rounded number must then lie in 0 to `u32::MAX`, a comparison of whole numbers by `compare_exact`. A count of 0 passes here, and the feature refuses it at regeneration (`InstanceCountZero`), as it does when 0 is typed. The earlier application rounded counts and raised them to at least 1. Both are dropped here; see "Translation of old files".

### Trigonometry in degrees

`sin`, `cos` and `tan` take degrees. The argument is reduced in degrees, exactly, in two steps:

1. Take the remainder modulo 360. The remainder of a floating-point division is exact.
2. Subtract the nearest multiple of 90. That multiple is a small whole number, so the difference is exact as well.

The result lies within half a quarter turn. It is converted to radians, and the result is chosen by the quadrant. So whole quarter turns are exact: `sin(180) = 0` and `cos(90) = 0`. The tangent of an odd number of quarter turns has no value (`NoValue.Tangent`). The earlier application converted first and then reduced in radians, so `cos(90)` was 6·10⁻¹⁷ there.

### The variable table

The variable table is a list of rows `(name, expression)` in the order the user gives them. It is valid if:

- every name is a valid variable name and appears once, case-sensitively, as in the earlier application;
- every name an expression uses is a variable of the table;
- the references have no cycle;
- every expression has a value.

The value of a variable does not depend on the order of the rows. The order exists only for the user and for the order in which errors are reported.

A part holds only valid tables. The value of every variable is part of the table's evaluation (`VariableValues`), kept with it.

### Drivers

- **Feature numbers.** A driver of a feature is a pair `(FeatureParameter, Expression)`. The feature keeps its drivers in its `FeatureHeader`, sorted by the number, at most one per number. Each names a number the feature has, of a kind its expression's quantity fits.
- **Sketch dimensions.** A sketch dimension keeps `expression: Option<Expression>` in its `SketchConstraint`, beside `label`. Only a value constraint has one. The solver ignores it, as it ignores the label.
- **Part invariant.** The `Part` holds the invariant: every driven number holds the value of its expression under the part's table, identical to the last bit. It is established by `Part::set_variables`, by the edits that set a driver, and by `Part::restore`. It holds because the evaluation is deterministic.
- **Copies.** Drivers are applied to the features of the part only. A copy that a pattern or a mirror makes during regeneration keeps the header of its seed, but it lives only in the state and is never applied.

**Which numbers can be driven.** Every number a feature takes by value can be driven. These numbers are its `FeatureParameter`s, which today are only a few, and which this design extends to all of them:

| Feature | Numbers (existing in bold) |
|---|---|
| Extrude | **Extent**, **First**, **Second**, EndOffset (per end), StartOffset, Draft, SecondDraft |
| Revolve | **Extent**, **First**, **Second** (angles) |
| Sweep | **Twist** |
| Fillet | **Radius(set)**, ConicShape (percent) |
| Chamfer | **ChamferFirst(set)**, **ChamferSecond(set)**, **ChamferAngle(set)** |
| Plane | **Distance**, **Angle** |
| Hole | **HoleDiameter**, **HoleDepth**, **HeadDiameter**, **HeadDepth**, HeadAngle, TipAngle, ThreadDiameter, ThreadPitch, ThreadDepth, Engagement |
| Helix | Pitch, Height, Revolutions (plain), Taper, StartAngle |
| Linear and Circular Pattern | Spacing(direction), Count(direction), UpToOffset(direction), ArmAngle; per Instances to Vary entry VaryIncrement(entry, direction), ModifiedValue(entry, instance), ModifiedPlace(entry, direction) |
| Extend Surface, Offset Surface | Distance |
| Thicken, Hollow | Thickness |
| meowNURBS | Strength (percent) |
| Transform | **Distance**, **Angle**, Vector(axis), Factor (plain) |
| Construction point | Share (percent) |

`Feature::parameters()` gives the kind of each number instead of today's flag "is an angle". The accessors are extended where they live:

- `Feature::number(p) -> Option<Number>` and `Feature::with_number(p, Number) -> Feature`, where `Number` is a real value (`Real(f64)`) or a count (`Count(u32)`), in `pm-features` `parameter.rs`.
- They replace `parameter` and `parameter_mut`, which reach only real numbers.

Not drivable for now are the places a user picks rather than types: the connection places of a Loft and the origin of a Surface Sketch (see "Open points").

**Dimensions.** Every value constraint can be driven. Its kind follows from what it measures:

- a distance, a radius, a diameter and a radius difference are a length;
- an angle and the opening angle of an arc are an angle;
- a ratio of distances and a place along a curve are plain.

## Algorithm

### Crate

A new crate, `pm-expression` (`kernel/crates/expression`), sits in `kernel/layers.toml` directly above `numerics`: `expression = ["numerics"]`. It is added to the dependencies of `sketch`, `features`, `api` and `testing`. `protocol` stays without dependencies and carries texts.

| Item | What it does |
|---|---|
| `Expression::parse(text) -> Result<Expression, ExpressionError>` | Parses by recursive descent into a postfix program of tokens. It keeps the text as entered, without the leading `=` and outer whitespace, and the spans of the variable names in it. |
| `Expression::names()` | The variables it uses, sorted and unique. |
| `Expression::is_constant()` | True if it names no variable. |
| `Expression::renamed(old, new) -> Expression` | Replaces the spans of `old` by `new` and parses the result again. |
| `Expression::evaluate(&VariableValues) -> Result<Quantity value, ExpressionError>` | Runs the postfix program on a stack. |
| `NumberKind::accept(value) -> Result<Number, ExpressionError>` | The one conversion from an evaluated value to the stored number (see "The kinds of numbers"). |
| `VariableTable::evaluate() -> Result<VariableValues, Vec<VariableError>>` | Kahn's algorithm over the references, ties by row index. It reports every error, sorted by row. |
| `VariableTable::renamed(old, new)` | The rename of a row and of every expression of the table. |

Trigonometry in degrees is new in `pm-numerics`, beside `sin_cos` and `tan` in `math/trigonometric.rs`, because it computes only with `f64`:

- `sin_cos_degrees(d) -> (f64, f64)`;
- `tan_degrees(d) -> Option<f64>`, none at an odd number of quarter turns.

### Applying the variables

`Part::set_variables(table, renames)` in `pm-features` `part.rs`:

1. **Rename.** Apply `renames`, as pairs (old name, new name) of the previous table, to every driver and every dimension's expression. A rename changes no value. A feature whose drivers change but whose numbers do not keeps its states, because the states depend on values only.
2. **Check the table.** Evaluate the table. If there is any error, refuse with the errors.
3. **Check deletions.** If a variable that any driver or dimension still names is missing from the table, refuse with `InUse`.
4. **Collect the changes.** For every feature in order, evaluate its drivers. Compare each value with the stored number by `compare_exact`. The reason is that both come from the same deterministic evaluation, so a difference is a different table. Unchanged features are left alone. For a non-sketch feature, the changed values give `with_number`, after `NumberKind::accept`. A `NotACount` refuses the change.
5. **Sketches.** The changed dimensions of a sketch feature are set as the open sketch would set them. The sketch is taken as `OpenSketch` takes it: the sketch the state solved, with its derivations up to date with the model, or else the feature's own. On it, `Sketch::edit` runs with one `SketchEdit::SetValue` per changed dimension, in one batch, which means one solve. The state needed is the one after the features before it, which are already replaced; the part computes it, or has it cached. An error refuses the change with the sketch's error and the name of the sketch. That error is `OutOfRange` from `check_value`, `NotConverged` or `Overconstrained`.
6. **Replace and regenerate.** Replace the changed features and regenerate from the first one. The states computed in step 5 are the states of this regeneration up to the last sketch, so they are not computed twice.

Rows 13 to 18 of the table of cases follow from steps 4 to 6.

Entering an expression into a field goes through the same functions:

- `FeatureEdit::Insert` and `FeatureEdit::Replace` carry the drivers of the spec. The session parses them, and checks them against the numbers of the feature with `NumberKind::accept`. The value of each driver replaces the value in the spec.
- In the open sketch, `SketchOp::SetExpression` evaluates once against the part's table and applies `[SetExpression, SetValue]` in one batch.
- A plain `SetValue` on a driven dimension applies `[SetExpression(None), SetValue]`.

The new `SketchEdit::SetExpression { constraint, expression: Option<Expression> }` changes only the expression. Like every edit, it is part of a batch that solves once.

### Reading a file

`read_part` does three things:

- it parses every expression and evaluates the table, refusing a file with any error with `BadRequest`;
- it checks every driver with `NumberKind::accept`;
- it passes the table to `Part::restore`.

`Part::restore` applies the variables as `set_variables` does. For a file the kernel wrote, the values are equal and nothing changes.

### Tolerances and determinism

- **Values against values.** `compare_exact` decides whether a driven value changed. The reason is that the evaluation is deterministic and the stored value came from it. A value from a file written by another version of the kernel differs at most in the last bit. It is then applied again, which is correct.
- **Counts.** The wholeness of a count is a measured quantity, with the relative resolution `parameter_resolution_at`. `Within` means whole. `Less` and `Greater` are the failure `NotACount`, never a side of the noise.
- **Order of evaluation.** The arithmetic is IEEE in the order of the postfix program, which is the order of the text. `sqrt`, `pow` and trigonometry come from `pm-numerics`, with no `mul_add`.
- **Lookups.** Variable values are looked up in a vector sorted by name, by binary search. Nothing iterates a `HashMap`.

## Contracts

`pm-expression`:

- `ExpressionError` has these variants: `Syntax { at }`, `UnknownName { at, len }`, `Quantities { at }`, `WrongQuantity { found: Quantity }`, `NoValue { operation: Operation, at }` and `NotACount { value }`.
- `Operation` is one of `Divide`, `Power`, `Root`, `Tangent` and `Overflow`:
  - `Divide` is a division by zero;
  - `Power` is a power without a real value or beyond the range of `f64`;
  - `Root` is the root of a negative number;
  - `Tangent` is the tangent at an odd number of quarter turns;
  - `Overflow` is a literal, a sum or a product beyond the range of `f64`.
- `at` and `len` count characters of the text as entered.
- `VariableError` has these variants: `BadName { row }`, `Reserved { row }`, `Duplicate { row }`, `Expression { row, error: ExpressionError }`, `Cycle { row }`, `Upstream { row, on: row }` and `InUse { row, users: Vec<Name> }`.
- The invariants of `Expression` are that its program is the parse of its text, and that its names are the spans of variables in it. Only `Expression::parse` establishes them.
- The invariant of `VariableValues` is one value per row of a valid table. Only `VariableTable::evaluate` establishes it.

`pm-features`:

- `Part::set_variables` returns a `Result` with a `VariableRefusal`. It is one of: the table's errors, `InUse`, a feature's `NotACount` with the feature, or a sketch's `SketchError` with the sketch.
- The preconditions of `Part::set_variables` are that the renames name rows of the current table and target rows of the new one. A violation is a bug of the session.

On the wire, every error is an `ErrorView`:

- the codes are `Expression.Syntax`, `Expression.UnknownName`, `Expression.Quantities`, `Expression.WrongQuantity.Length`, `Expression.WrongQuantity.Angle`, `Expression.NoValue.<Operation>`, `Expression.NotACount`, `Variable.<variant>`, and `Variable.Expression.<…>` for the error of a row's expression;
- the numbers are `at`, `len` and `row` in the order of the fields;
- the objects are the features of `InUse`, or the sketch of a sketch error.

The UI takes the name for `UnknownName` from the text it sent. The kernel delivers no text for the user.

## Costs

- **Size.** A table of n variables with expressions of t tokens in all takes:
  - about 64 bytes per variable;
  - 16 bytes per token of the program;
  - the text.

  The 15 variables of `gb-output-gear-z36-m125` take about 2 KB. A driver takes 24 bytes plus its expression. A part holds the table and its values in an `Arc`, so a step of the history clones it in O(1).
- **Evaluation.** Parsing costs O(length of the text). Evaluating costs O(t), with one stack allocation per evaluation. The table costs O(n + t + n log n) for the topological order and the sorted lookups.
- **Applying.** O(drivers) evaluations, one solve per changed sketch, and the regeneration from the first changed feature, which the edit costs anyway. A rename costs O(drivers + dimensions with an expression) and regenerates nothing.
- **Evaluating in the UI.** A request `Evaluate` costs O(length of the text) in the kernel. Its cost is the round trip of the queue (see "Open points").

## Protocol

The changes to the protocol raise `PROTOCOL_VERSION` from 74 to 75.

- `FeatureEdit::Insert` and `FeatureEdit::Replace` get `drivers: Vec<DriverView { number: FeatureParameter, expression: String }>`. `FeatureView` reports them.
- `FeatureEdit::SetVariables { variables: Vec<VariableView { name, expression }>, renames: Vec<[String; 2]> }`.
- `PartView` gets `variables: Vec<VariableValueView { name, expression, value, quantity }>`. The value is in millimetres for a length, in degrees for an angle, and as it is for a plain number, as the dialog shows it.
- `SketchOp::SetExpression { constraint, expression: String }`. The constraint view gets `expression: Option<String>` beside `label`.
- `RequestBody::Evaluate { text, kind: NumberKindView }`, where the view is the protocol's copy of `NumberKind`, is answered by `ReplyBody::Evaluated { result: value or ErrorView, names_variable: bool }`. The value is the stored number (radians, a share, a count). The current table of the part is used.
- `RequestBody::EvaluateVariables { variables }` is answered by `ReplyBody::VariablesEvaluated { rows: Vec<value or ErrorView> }`. It is the live view of the dialog before OK.

## File

`FILE_VERSION` stays 1. The new fields are optional, as `label` and `hidden` were. A kernel before them refuses a file that has them (`deny_unknown_fields`) rather than dropping them silently.

- The part gets `variables: [{name, expression}]`, absent when the table is empty.
- Every variant of `FeatureFile` gets `drivers: [{number: ParameterFile, expression}]`, beside `suppressed`, absent when empty. `ParameterFile` grows with `FeatureParameter`.
- `ConstraintFile` gets `expression`, beside `label`, absent when the dimension is not driven.
- The stored numbers stay. They are caches of the evaluation, and the reader applies the variables again (see "Reading a file").

## UI

**Number fields.** Every field of a number accepts an expression. A field asks the kernel with `Evaluate` and marks an error at its place.

- When the text names a variable, the field contributes a driver to the edit: `drivers` in the spec, or `SetExpression` in the sketch.
- Otherwise it contributes the value.
- A driven field shows its value with the mark Σ, and its expression as a tooltip.
- On focus, a driven field shows `=` and the expression for editing.
- A driven number's handle in the view is shown but does not drag.

The evaluator of the UI (`evaluateExpression`, `enteredWireValue` and its entry conversions) is removed. The kernel's evaluator is the only one. The display conversions (`displayValue`) stay, because the wire carries radians and shares.

**Dimension editor.** The sketch's dimension editor (`components/DimensionEditor.tsx`) works like a field. A driven dimension's label shows its value with Σ.

**Equations dialog.** The command `equations` in the panel Tools opens a dialog that lists the variables in their order.

- **Columns.** Each row has a name, an expression, and the value or the error. The value is shown with its unit: mm, °, or none.
- **Editing.** Rows are added, with `D1`, `D2` … as the first free name, removed, and moved. Renaming a row is a rename, not a delete and an add.
- **Live view.** While the user edits, the dialog asks `EvaluateVariables` and shows every row's value or error.
- **OK.** OK sends `SetVariables`. It is disabled while any row has an error. A refusal (`InUse`, or a sketch that does not solve) is shown and keeps the dialog open.
- **Cancel.** Cancel changes nothing.

i18n keys, English and German:

- `command.equations`, `tip.equations`;
- `equations.title`, `equations.name`, `equations.expression`, `equations.value`, `equations.add`, `equations.remove`, `equations.note` (explains Σ and `=`), `field.driven` (the tooltip "= {expression}");
- `error.Expression.Syntax`, `error.Expression.UnknownName`, `error.Expression.Quantities`, `error.Expression.WrongQuantity.Length`, `error.Expression.WrongQuantity.Angle`, `error.Expression.NoValue.Divide`, `error.Expression.NoValue.Power`, `error.Expression.NoValue.Root`, `error.Expression.NoValue.Tangent`, `error.Expression.NoValue.Overflow`, `error.Expression.NotACount`;
- `error.Variable.BadName`, `error.Variable.Reserved`, `error.Variable.Duplicate`, `error.Variable.Cycle`, `error.Variable.Upstream`, `error.Variable.InUse`.

## Translation of old files

The translator `kernel/crates/testing/src/fwpart.rs` works as follows.

- **The table.** The old `variables` become the table, in file order. Old names and expressions are taken as they are, because the grammar is the old one. A variable the old application could not evaluate (`badName`, `badExpression`, `cyclicVariables`) is left out, with a note in the translation.
- **Feature numbers.** A feature field `"=expr"` becomes a driver of the number the translator puts the field into:

  | Old field | Number |
  |---|---|
  | `plane.offset` | Distance |
  | `extrude.depth`, `surfaceExtrude.depth` | Extent for one side or symmetric; First or Second for two sides |
  | `hole.depth` | HoleDepth |
  | `cpattern.count` | Count(First) |

  The translation from degrees to radians is the language's own, so the text is kept. Where the translator computes the new number from the old one in another way, it composes the expression as text: `-(expr)` for a reversed side, `(expr)/2` for a half. A field it cannot compose is `Unsupported`.
- **Failed features.** An old feature whose expression failed had failed in the old part too. It is suppressed, like other features that failed there (`after` of the located file).
- **Sketch dimensions.** A sketch constraint's `expr` becomes the expression of the dimension. The distances of the old application are unsigned, `|x_b − x_a| − v`. So are this kernel's, which keep their side from the state. So the text is kept. **This depends on the translation of sketch constraints, which does not exist yet.** Sketches are translated as solved positions without constraints, so the 168 dimension expressions of the corpus cannot be carried over until it does.
- **Behaviour that changes.** Four things the earlier application accepted are refused or changed here:
  - a unit that mixes quantities (none in the corpus) is `Unsupported`;
  - a count that is not whole, which the old application rounded, is `Unsupported` (none in the corpus);
  - a count below 1, which it raised to 1, fails as typed (none in the corpus);
  - `cos(90)` and the like are now exact, so driven values change in the last bits, and the translated part regenerates with the new values.
- **No counterpart.** `insertPart` (with its own equations) and `freeform.edits[].dz` have no counterpart in this kernel and remain `Unsupported`.

## Tests

`pm-expression`:

- The grammar, case by case: `-2^2 = -4`, `2^-2 = 0.25`, `2^3^2 = 512`, `sin(30)^2`, `1,5 = 1.5`, `.5`, `5.`, `2e3`, `2e` as a syntax error, `2 MM`, `2 inch` as a syntax error, `2m2` as a syntax error, `(2+3) mm` as a syntax error, `2pi` as a syntax error, a leading `=`, and nesting at `MAX_NESTING` and one beyond it.
- Every rule of the quantities table, each with an allowed and a refused case.
- Every `NoValue` operation.
- Trigonometry in degrees: exact at every quarter turn from −720 to 720, against `sin_cos` of the converted angle elsewhere within the resolution, and `tan(90)`.
- The kinds: a plain value as millimetres, as degrees giving radians, as percent giving a share, and counts at 3, 3 + 10⁻¹⁵, 3.5, −1 and 2³².
- The table: order independence (every permutation of a 5-row table gives the same values), a cycle of one and of three, an upstream error, a duplicate, a reserved name in any case, and a rename.
- Every corpus expression, against the value the old file stores, within the resolution.

`pm-features`:

- `set_variables` changes nothing when no value changes (no state dropped).
- It regenerates from the first changed feature, by the index the states were dropped from.
- A count that is not whole is refused.
- A sketch dimension out of range is refused, and a sketch that does not solve is refused.
- A driven Boolean that fails is accepted, with the feature failed.
- A rename keeps the states.
- Deleting a used variable is refused.
- After `restore`, the values are equal to those of a part built by edits.

`pm-api`:

- The file round trip of a table, of drivers and of dimension expressions.
- A file with a bad expression is refused.
- `Evaluate` and `EvaluateVariables` give the values and errors of the kernel.

Translation:

- The two gear parts and `classa-loft-y-pipe` keep their variables and the feature drivers.
- The regenerated volumes are those of the untranslated values.

UI (Vitest):

- A field with a variable sends a driver, and a field with a constant sends a value.
- A driven field shows Σ.
- The dialog shows errors at their rows and refuses OK.

## Open points

1. **References to other dimensions in an expression** (`=D1@Sketch1`). The earlier application did not have them. Recommendation: no. A variable does the same and keeps rule 1, so values depend on the table alone.
2. **More functions and units:** `asin`, `acos`, `atan`, `round`, `floor`, `ceil`, `min`, `max`, `rad`, `%`. Recommendation: not now. None is in the corpus. Functions with several arguments would need a separator other than the comma, which is a decimal point.
3. **A constant expression typed with `=`** (`=10+5`). Recommendation: store its value, as the earlier application did. A user who wants it kept makes a variable.
4. **Deleting a used variable.** Recommendation: refuse, as specified. Later, the dialog may offer to replace each use by the value.
5. **Units of a part** (inches as the unit of plain lengths). Recommendation: later. Plain means millimetres throughout.
6. **Drivable picks:** the connection places of a Loft and the origin of a Surface Sketch. Recommendation: not now. They are positions picked in the view, not typed numbers.
7. **Addressing Instances to Vary entries** by index, which shifts when an entry is removed. Recommendation: by index, with the pattern's own edit of its entries renumbering the drivers, as it renumbers its entries.
8. **Varying a count in a pattern** now that counts are `FeatureParameter`s. Recommendation: `Vary` takes real numbers only. That belongs to [pattern.md](pattern.md).
9. **Latency of `Evaluate`** with the server transport, because entry becomes asynchronous. Recommendation: evaluate on a short debounce and on commit, with the field marked as pending until the answer arrives. The alternative, a synchronous evaluator exported by the WASM module, would load the kernel module also for the server transport.
10. **`insertPart`** with its own equations, and the free-form edit. Recommendation: they belong to the designs of those features.
11. **Header fields in every variant of `FeatureFile`.** `drivers` joins `name`, `suppressed` and `hidden` in each variant. Recommendation: accept it now. A header struct shared by the variants would need `serde(flatten)`, which does not work with `deny_unknown_fields`.

## Links to add

The two new documents already link to each other. Links to add in existing files:

- From [pattern.md](pattern.md), at `VariedNumber` and `FeatureParameter`: the numbers of a feature are extended to all its numbers in [variables.md](variables.md).
- From `README.md`, a bullet in the list of features: "Variables and expressions: a table of named numbers per part; every number of a feature and every sketch dimension can follow an expression of them. Principle and cases: [doc/variables.md](doc/variables.md)."
