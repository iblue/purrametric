Status: signed off, built.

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

**An expression is a way of entering a number, not a kind of number.** Every number of the part keeps its value, as now. A *driven* number also has an expression in the part's variables, and its value is the value of that expression. Four rules follow from this.

1. **Expressions name only variables.** They do not name dimensions, features or geometry. So the value of every driven number is a function of the variable table alone.
2. **Values are applied when the table or an expression changes, not when the part regenerates.** The change sets the new values into the features, as typing them would. The part then regenerates from the first feature whose value changed. Regeneration, preview, rollback, patterns and the file read numbers as they do now.
3. **Applying a table sets numbers and nothing else.** It is a function of the features and the table: it computes no geometry, solves no sketch and needs no state of the part. So it does the same to a feature that is computed, suppressed, behind the rollback marker or behind a failed feature, and to a part just read from a file, of which nothing is computed yet. For a sketch this rests on what a sketch feature stores: a description, its constraints with their values and the positions its next solve starts from. The stored positions need not satisfy the stored dimensions; the solve of the regeneration makes them meet, in the model the sketch then lies in.
4. **A change is refused only where the value is no value of its number,** which the number alone decides: an expression that has no value under the new table (it divides by zero, or its quantity no longer fits its number), a count that is not whole, a sketch dimension outside its range, a number of instances of a sketch pattern that is 0 or too large. The refusal names the feature, and for a sketch the dimension or the pattern, and leaves the part as it was. Whatever depends on the geometry is the matter of regeneration: a value a feature cannot build with, and a sketch that does not solve with its new dimensions, are accepted, and the feature fails when it regenerates, with its own error, as it does after any edit before it that it cannot follow.

Rule 2 answers the question of evaluating "once per regeneration": the table is evaluated once per change. That is never more often than once per regeneration, and it gives the same values, because they depend on the table alone.

Rule 3 has a consequence worth naming: **the part is a function of its features and its table, not of the way the table reached its values.** A sketch solves from the state its feature stores, the one of its last edit, whatever values the table had in between; changing a variable from 1 to 5 gives the same part as changing it to 3 first.

**A number keeps its expression where the number lives.**

- A feature keeps the drivers of its numbers in its header.
- A sketch dimension keeps its expression on its constraint, beside its label.
- A number of instances of a pattern of a sketch keeps its expression on the pattern, beside the number ([sketch-mirror-pattern.md](sketch-mirror-pattern.md)).

All go with their object when it is copied, deleted or undone. No table outside a feature points into it. Whoever keeps an expression for a number keeps it under the address the number has where it lives: a client that edits a feature sends the expressions of the numbers its spec has, under their indices in that spec, and the kernel refuses an expression of a number the spec lacks as a bad request.

Rejected alternatives:

- **A table of drivers at the part, keyed by feature and number.** It would point into features. These can be deleted, renamed or edited in an open sketch with its own history, so its entries would dangle.
- **A type "number or expression" in every field of every feature.** It would change every feature, the protocol, the file and the tests. Yet every reader of a number needs only its value.
- **Refusing a change of the table with which a sketch does not solve,** as the open sketch refuses a value it cannot solve with. Whether a sketch solves depends on the model before it: its derivations follow the features before it, which the same change may alter. So the check needs the part regenerated up to every driven sketch inside the edit. Where that state does not exist (the sketch is suppressed, behind the rollback marker or behind a failed feature, or the part was just read from a file) the check would have to run against the stale stored sketch and would refuse changes that are fine and accept ones that are not. And the sketch can stop solving later all the same, when a feature before it is repaired, the marker moves or a feature is unsuppressed. A driven sketch that fails at regeneration is therefore the general case, which the kernel already has for a sketch whose model changed (the user opens the failed sketch and repairs it); a refusal would be a second, incomplete answer to the same situation. The open sketch is different: there the value is entered into the solved sketch the user is looking at, and every edit of it solves.
- **Solving the stored sketch of the feature with its new values, on its own, and refusing the change if it does not solve.** That needs no state, and it keeps every stored sketch solved in itself, which today's reader of a file relies on. But the stored sketch holds the geometry it derives from the model as it was at its last edit, and the same change of the table moves that model. A point held on a derived line at x = W/2 and at a distance L from the origin solves only while L ≥ W/2; shrinking W from 100 to 20 and L from 80 to 15 is refused against the stored line at 50, although the part with the new values is fine. A change that is right would be refused, and the user could do nothing about it.
- **Storing the solved sketch back into the feature after a change of the table,** so that the next solve starts near the last solution. The result of a part would then depend on the order of the changes of its table, and applying a table would need a solve and with it a state. A sketch feature does not store what its regeneration solved either when the model before it changes; a change of the table is the same kind of change from outside. What costs a far start costs it there too, and the remedy is the same: the user opens the sketch, which shows the solved state, and an edit of it makes that state the stored one.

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
| 15 | A driven dimension of a sketch changes | The value is set into the dimension of the sketch feature. The sketch solves when it regenerates, from its stored state, as it does when the model before it changed. |
| 16 | A driven dimension leaves its range | The change is refused with `Sketch.OutOfRange`, naming the sketch and the dimension. |
| 17 | The sketch does not solve with the new values | The change is accepted, and the sketch feature fails at regeneration with `Sketch.NotConverged` or `Sketch.Overconstrained`. The user undoes the change, or opens the sketch and repairs it. |
| 18 | A driven value lets the feature fail, e.g. a length of 0 or a Boolean that fails | The change is accepted, and the feature fails at regeneration with its own error. A length that has to be above 0 (the thickness of Hollow and Thicken, of the wall of a thin Extrude, Revolve or Sweep and of a Rib, the distance of Offset Surface, Extend Surface and Move Face) fails with `LengthNotPositive` from `ParameterError::check_length`, as a typed one does; a draft angle outside (0°, 90°) (of a Draft or of the draft of an extrusion) with `DraftAngleOutOfRange` from `ParameterError::check_draft_angle`. |
| 19 | A variable that an expression uses is deleted | Refused with `Variable.InUse`, naming the first such variable by its row in the table before and the features that use it. |
| 20 | A variable is renamed | Every expression that names it is rewritten, also in the solved sketches of the computed states, no value changes and nothing regenerates. Renames apply together, so two variables can swap names. |
| 21 | A feature is deleted | Its drivers go with it. |
| 22 | A dimension is deleted in the open sketch | Its expression goes with it. |
| 23 | A plain value is typed into a driven field | The driver is removed and the value is stored. In the open sketch `SetValue` removes the expression of the dimension in the same edit. |
| 24 | The user drags the handle of a driven number | The handle does not drag. A dragged sketch point is solved with the driven dimension held, as with any dimension. |
| 25 | A feature is suppressed, behind the rollback marker or behind a failed feature | Its drivers are applied all the same (rule 3); a sketch among them solves when it next regenerates. |
| 26 | A pattern varies a driven number | The variation applies to the copies, and the seed keeps the driven value. |
| 27 | A file is opened whose stored values differ from the evaluation | The variables are applied as in rows 13 to 15, before anything is computed. |
| 28 | A file has an expression that does not parse, a table with an error, or a driver on a number the feature lacks | The file is refused with `BadRequest`. |
| 29 | A field is outside the part (analysis tools, density) or is the number of a sketch tool (sides of a polygon, the distance of an offset) | It is evaluated once with the current table, and no driver is kept. |
| 30 | A sketch or a cage is open | `SetVariables` is refused with `WrongState`, like every other edit of the part. |
| 31 | Undo or redo | A change of the table is one step of the history. |
| 32 | A change of the table leaves a driven number without a value of its number: its expression divides by zero, its quantity no longer fits, a count is no longer whole, a dimension leaves its range, a sketch pattern would have no instance or too many | Refused (rule 4) with the error of the expression, naming the feature and, for a sketch, the dimension or the pattern; the part is unchanged. Rows 8 and 16 are cases of it. |
| 33 | A number of Instances to Vary whose kind is that of a number of the seed: the increment of a varied number, the value of a modified instance | Not drivable: evaluated once like row 29 (Open points). |
| 34 | A driven number of instances of a sketch pattern changes | The number is set into the pattern of the sketch feature and nothing else. The instances are made, or go, when the sketch regenerates, from its stored state. So where the number shrinks and grows again, a dimension of the user on the last instance is there again (rule 3). |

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
- **Names of other things.** An expression names no dimension, no feature and no geometry (`=D1@Sketch1`): that is rule 1, and the earlier application had none either. Whoever wants two numbers to follow each other gives both the same variable.
- **What the language leaves room for.** Further functions of one argument (`asin`, `acos`, `atan`, `round`, `floor`, `ceil`) and further units (`rad`, `%`) are new entries in the lists of functions and units, which stay reserved names from then on. Functions of several arguments (`min`, `max`) need a separator that is not the comma; the semicolon is free. None of them is in the corpus, and none is part of this design.
- **Plain lengths are millimetres.** A part has no unit of its own: a plain number in a length is a millimetre, in the kernel and in every file.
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
- **Numbers of a sketch pattern.** `SketchPattern` keeps `expressions: PatternExpressions { first, second, distance }`, one per number of its layout: the numbers of instances, the second only where there is a second direction, which are counts as those of the pattern features, and the distance between the instances along a curve, a length.
- **Part invariant.** The `Part` holds the invariant: every driven number holds the value of its expression under the part's table, identical to the last bit. It is established by `Part::set_variables`, by the edits that set a driver, and by `Part::restore`. It holds because the evaluation is deterministic.
- **Copies.** Drivers are applied to the features of the part only. A copy that a pattern or a mirror makes during regeneration keeps the header of its seed, but it lives only in the state and is never applied.

**Which numbers can be driven.** Every number a feature takes by value can be driven. These numbers are its `FeatureParameter`s, which today are only a few, and which this design extends to all of them:

| Feature | Numbers (existing in bold) |
|---|---|
| Extrude | **Extent**, **First**, **Second**, EndOffset (per end), StartOffset, Draft, SecondDraft; of a wall Thickness, and SecondThickness for two sides ([thin-features.md](thin-features.md)) |
| Revolve | **Extent**, **First**, **Second** (angles); of a wall Thickness, and SecondThickness for two sides (lengths) |
| Sweep | **Twist**; of a wall Thickness, and SecondThickness for two sides |
| Fillet | **Size(set)** (its radius or its chord width, [fillet-profiles.md](fillet-profiles.md)), ConicShape (percent), CurvatureShape (percent, the shape of the curvature-continuous section); per control of a set ([fillet-variable.md](fillet-variable.md)) its size ControlSize(set, control) and on a conic its rho ControlRho(set, control) (percent), where the control has them, and the place of one inside an Edge ControlFraction(set, control) (percent) |
| Chamfer | **ChamferFirst(set)**, **ChamferSecond(set)**, **ChamferAngle(set)** |
| Plane | **Distance**, **Angle** |
| Hole | **HoleDiameter**, **HoleDepth**, **HeadDiameter**, **HeadDepth**, HeadAngle, TipAngle, ThreadDiameter, ThreadPitch, ThreadDepth, Engagement |
| Helix | Pitch, Height, Revolutions (plain), Taper, StartAngle |
| Project Curve | Degree (a count) and Tolerance, while its curve is rebuilt |
| Edit Curve | Degree (a count); ControlPoints (a count) or Tolerance, by the method of the rebuild; per move MoveOffset(move, axis), the three components of its offset, and MoveWeight(move) (plain) where it sets a weight |
| Freeform | per entry MoveOffset(entry, axis), the three components of its offset, and MoveRadius(entry) (plain), its falloff in control points ([freeform.md](freeform.md)); its degrees and spans are not driven yet |
| Linear and Circular Pattern | Spacing(direction): a length in a linear pattern, an angle in a circular one (between neighbours, or the total angle of equal spacing); Count(direction); Increment(direction), the increment of the spacing; UpToOffset(direction) of a linear pattern; per entry of Instances to Vary ModifiedPlace(entry, direction), a length or an angle by the layout. A second arm of a circular pattern has numbers of its own only if it is not symmetric. |
| Extend Surface, Offset Surface, Move Face | Distance |
| Draft | Draft (the angle) |
| Thicken, Hollow | Thickness |
| Lip/Groove | Height (of the lip, the depth of the groove), Width |
| Rib | of its wall Thickness, and SecondThickness for two sides ([rib.md](rib.md)) |
| meowNURBS | Strength (percent) |
| Transform | **Distance**, **Angle**, Vector(axis), Factor (plain) |
| Construction point | Share (percent) |

`Feature::parameters()` gives the kind of each number instead of today's flag "is an angle". The accessors are extended where they live:

- `Feature::number(p) -> Option<Number>` and `Feature::with_number(p, Number) -> Feature`, where `Number` is a real value (`Real(f64)`) or a count (`Count(u32)`), in `pm-features` `parameter.rs`.
- They replace `parameter` and `parameter_mut`, which reach only real numbers.

Not drivable are the places a user picks in the view rather than types: the connection places of a Loft and the origin of a Surface Sketch. They are positions on an object, not numbers of the feature, and no field shows them.

Not drivable either, for now, are the increments and the values of Instances to Vary (the increment of a varied number per direction, the value of a number in a modified instance). Their kind is the kind of the varied number of the seed feature, not one the pattern has by its own parameters, so the pattern cannot list them with their kinds as `Feature::parameters` requires. Their fields are evaluated once (row 33); see "Open points".

A number set from outside an edit (`FilletFeature::with_size`, with which the part tests sweep the size of a fillet) loses its driver, because the number no longer holds the value of its expression.

**Numbers addressed by an index.** The size of a set of a Fillet, the measures of a set of a Chamfer and the entries of Instances to Vary are addressed by their index in the feature, as `Size(set)` is; the numbers of a control of a Fillet by the index of its set and its index in the set. The drivers of a feature are replaced as a whole with its parameters (`FeatureEdit::Replace` carries all of them), so an edit that removes a set, a control or an entry sends the drivers of the ones that remain under their new indices, and nothing is renumbered in the kernel.

**Counts and Instances to Vary.** A count is a number of the feature and can be driven, but it cannot be varied from instance to instance: an increment of a count has no meaning the pattern could build. `seed_numbers` lists the real numbers of the seed features only, and `Vary` refuses a count with the error it has for a number the seed lacks.

**Dimensions.** Every value constraint can be driven. Its kind (`Constraint::number_kind`, which replaces the flag "is an angle"; a seed number of Instances to Vary carries it as `SeedNumber.kind`) follows from what it measures:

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
| `Expression::renamed(&[(old, new)]) -> Expression` | Replaces the spans of every `old` by its `new`, all pairs at once, so that names can swap, and parses the result again. |
| `Expression::evaluate(&VariableValues) -> Result<Quantity value, ExpressionError>` | Runs the postfix program on a stack. |
| `NumberKind::accept(value) -> Result<Number, ExpressionError>` | The one conversion from an evaluated value to the stored number (see "The kinds of numbers"). |
| `VariableTable::evaluate_rows() -> Vec<Result<Value, VariableError>>` | Kahn's algorithm over the references, ties by row index: per row its value or its error, the live view of the dialog. |
| `VariableTable::evaluate() -> Result<VariableValues, Vec<VariableError>>` | The values of a valid table, or every error sorted by row; derived from `evaluate_rows`. |
| `VariableTable::renamed(&[(old, new)])` | The expressions of the table with the renames applied. The rows carry their new names already; a pair applies only where its new name is the valid, unreserved name of exactly one row. |

Trigonometry in degrees is new in `pm-numerics`, beside `sin_cos` and `tan` in `math/trigonometric.rs`, because it computes only with `f64`:

- `sin_cos_degrees(d) -> (f64, f64)`;
- `tan_degrees(d) -> Option<f64>`, none at an odd number of quarter turns.

### Applying the variables

`Part::set_variables(table, renames)` in `pm-features` `part.rs`:

1. **Rename.** Apply `renames`, as pairs (name in the previous table, name in the new table), all at once, to every driver and every dimension's expression (`Sketch::with_expressions`, which solves nothing), in the features and in the solved sketches of the computed states (`State::rename_variables`): a sketch opens, and is copied, as its state has it. The new table is given in the new names with its expressions renamed already (the dialog takes them from `EvaluateVariables`), so the renames rewrite the features only. A rename changes no value. A feature whose drivers change but whose numbers do not keeps its states, because the states depend on values only.
2. **Check the table.** Evaluate the table. If there is any error, refuse with the errors.
3. **Check deletions.** If a variable that any driver or dimension still names is missing from the table, refuse with `InUse`: the first such variable by its row in the previous table, and the features that name it.
4. **Collect the changes.** For every feature in order, suppressed or not and on either side of the rollback marker, evaluate its drivers and the expressions of its dimensions and of the numbers of its patterns. Compare each value with the stored number by `compare_exact`. The reason is that both come from the same deterministic evaluation, so a difference is a different table. Unchanged features are left alone.
5. **Set the numbers.** For a feature that is no sketch, the changed values give `with_number`, after `NumberKind::accept`. For a sketch feature, the changed values give `Sketch::with_values`, which sets them into the dimensions and checks each against its range (`Constraint::check_value`), and `Sketch::with_counts`, which sets them into the patterns and checks how many instances they give. Any error of step 4 or 5 refuses the change (rule 4, row 32) as a `DriverRefusal` of the feature: a driver of a number the feature lacks (`Missing`, which only content the kernel did not write has), an expression without a value of its number (`Number`), the same for a dimension (`Dimension`) and for a number of a pattern (`Count`), a value outside the range of its dimension (`OutOfRange`), and a number that gives a pattern no instance or too many (`InstanceCount`). Nothing is solved: the points of the sketch stay where they are, as the start of the solve of the next regeneration, and its patterns keep the instances they have until then.
6. **Replace.** If nothing was refused, replace the changed features (`Part::replace`, which drops the cache from the first of them). A refusal leaves the part as it was. Regenerating is the caller's next step, as after every edit.

Rows 13 to 18 and 25 of the table of cases follow from steps 4 to 6: `set_variables` reads no state, so it does not matter which states exist.

`Sketch::with_values(values: &[(Name, f64)]) -> Result<Sketch, SketchError>` is new in `pm-sketch`, beside `Sketch::set_value`: it sets the value of each named dimension and solves nothing. Its errors are `Unknown` for a name that is no constraint of the sketch, `WrongEntityKind` for a constraint without a value and `OutOfRange` from `check_value`; it costs O(constraints) to find each name. `SketchEdit::SetValue` keeps solving, as every edit of the open sketch does.

`Sketch::with_counts(counts: &[(Name, (u32, u32))]) -> Result<Sketch, SketchError>` does the same for the numbers of patterns: it sets them and makes no instance. The stored sketch then has instances beyond its numbers, or lacks some within them, until `Sketch::with_derived` brings them up to date before the solve of the regeneration. A sketch that fails with its new numbers opens with the instances it is meant to have (`Sketch::with_instances_up_to_date`).

Entering an expression into a field goes through the same functions:

- `FeatureEdit::Insert` and `FeatureEdit::Replace` carry, beside the spec, the expressions entered for its numbers. The session parses each, evaluates it under the part's table and checks it against its number with `NumberKind::accept`; the value replaces the value in the spec. An expression that names a variable is kept as the driver of the number; one that names none leaves no driver (row 1). So the UI sends what was typed and needs no answer of the kernel before it commits; a `Preview` of the edit evaluates the same way.
- The session applies the expressions of an edit with `with_expressions` in `pm-api`: an expression of a number the feature does not have, or two of one number, is a bad request; an expression without a value of its number refuses the edit with `RequestError::Expression`, which names the number, so that the field marks the error at its place.
- In the open sketch, `SketchOp::SetExpression` evaluates once against the part's table and becomes one `SketchEdit::SetExpression { constraint, expression: Option<Expression>, value: Value }`: the sketch takes the value by the kind of the dimension (`Constraint::number_kind`, with `NumberKind::accept`) and keeps the expression if it names a variable. The kind is decided in the sketch because only the sketch knows the dimension, also one an earlier op of the same batch created; a value of the wrong quantity is `SketchError::WrongQuantity { dimension, found }`.
- `SketchEdit::SetValue` on a driven dimension removes its expression in the same edit (row 23).
- `SketchOp::AddPattern` and `SketchOp::SetPattern` carry, beside the layout, the expressions entered for its numbers. The session evaluates each, and its value replaces the number of the layout; the pattern keeps those that name a variable. A number without an expression is a plain one (row 23).

Like every edit, both are part of a batch that solves once.

### Reading a file

`open_part` in `pm-api` reads a file into a part:

- `read_part` parses every expression and every driver (two drivers of one number are a `BadRequest`);
- `Part::restore` evaluates the table and applies it, and any refusal of it (a table with an error, a driver the feature lacks or without a value of its number, a dimension out of its range) is a `BadRequest`;
- the looks are set last.

A bug report keeps the table with the part, so that its reproduction opens with the same values.

`Part::restore` takes the table and applies it as steps 4 and 5 of `set_variables` do. It computes nothing, as before: the application regenerates the part afterwards. For a file the kernel wrote, the values are equal and no feature changes. A refusal (`NotACount`, `OutOfRange`) is a file the kernel did not write; `read_part` reports it as `BadRequest`.

**Reading a sketch solves nothing.** Today `Sketch::from_content` ends with a solve of the stored state, and `read_part` refuses a file with a sketch that does not solve. With rule 3 a file may hold a sketch whose stored positions do not satisfy its driven dimensions: the table was changed, and the sketch has not been solved with it in its feature (it solves in the state) or does not solve at all (row 17). Such a part must open as it was saved. So `Sketch::from_content` builds the sketch as stored and analyses it at its stored state (the degrees of freedom and the determined objects, from the Jacobian there); it does not solve, and the errors of the solve are no longer errors of the content. What it did besides the solve stays: it releases the relations that have lost their contact and brings the copies of a Surface Sketch up to date with their originals, which move no stored point. For a sketch that satisfies its constraints, which is every sketch of a file written before variables, the solve it leaves out moved nothing ("because the stored state is the start and the solver is deterministic, a sketch solved while it was edited comes out the same"), so such a file reads as before. A file is then read as it was written, and whether a sketch solves is found where it is solved, at regeneration.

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
- `VariableError` has these variants: `BadName { row }`, `Reserved { row }`, `Duplicate { row }`, `Expression { row, error: ExpressionError }`, `Cycle { row }` and `Upstream { row, on: row }`. Whether a variable is in use is no property of the table but of the part, so `InUse` is a refusal of `pm-features`.
- The invariants of `Expression` are that its program is the parse of its text, and that its names are the spans of variables in it. Only `Expression::parse` establishes them.
- The invariant of `VariableValues` is one value per row of a valid table. Only `VariableTable::evaluate` establishes it.

`pm-features`:

- `Part::set_variables` returns a `Result` with a `VariableRefusal`. It is one of: `Table`, the table's errors; `InUse { row, users }`; `Feature { feature, refusal: DriverRefusal }`, with `DriverRefusal` one of `Missing { number }`, `Number { number, error }`, `Dimension { dimension, error }` and `OutOfRange { dimension, range }`. On a refusal the part is unchanged.
- The preconditions of `Part::set_variables` are that the renames name rows of the current table and target rows of the new one, the old names distinct and the new names distinct. A violation is a bug of the session, which checks the renames of a request and answers a violation with `BadRequest`.
- The postcondition of `Part::set_variables` and of `Part::restore` is the part invariant of "Drivers". Neither reads or computes a state; `set_variables` drops the cached states from the first feature it replaced and counts one revision.

`pm-sketch`:

- `Sketch::with_values` changes the values of the named dimensions and nothing else: no point moves, the analysis stays that of the last structural change. It has no preconditions.
- `Sketch::with_counts` changes the numbers of the named patterns and nothing else: no instance is made or goes, no point moves.
- `Sketch::from_content` no longer solves (see "Reading a file"): its errors are those of the content (`Unknown`, `WrongEntityKind`, `NoOtherTurn`, `OutOfRange`, `Degenerate`), not `Overconstrained` or `NotConverged`; its cost is O(objects) and one analysis.
- A `Sketch` has no invariant that its positions satisfy its constraints; it has none today either (a sketch feature's stored sketch is the start of a solve), but today every way to one ends with a solve. `Sketch::with_values`, `Sketch::with_counts` and `Sketch::from_content` are those that do not. Where a number of a pattern follows an expression, `from_content` also keeps the instances as they are stored, and only checks that they can be brought up to date.

On the wire, every error is an `ErrorView`:

- the codes are `Expression.Syntax`, `Expression.UnknownName`, `Expression.Quantities`, `Expression.WrongQuantity.<found>`, `Expression.NoValue.<Operation>`, `Expression.NotACount`, `Variable.<variant>`, and `Variable.Expression.<…>` for the error of a row's expression; `found` is any quantity, so `WrongQuantity.Plain` is a code too, although no kind refuses a plain value;
- the numbers are `at`, `len` and `row` in the order of the fields, the row first for an error of a row;
- a refused table has the code of its first error; `Variable.InUse` has the features that use the variable as its objects and its row as its number;
- the refusal of a feature has the feature as its first object, the dimension or the pattern as the second for a sketch, and then the code of its error: the expression's, `Sketch.OutOfRange`, `Sketch.InstanceCount`, or `Driver.Missing`;
- a dimension whose expression is of the wrong quantity in the open sketch is `Sketch.WrongQuantity.<found>`, with the dimension as its object.

`at` and `len` count characters, as the user typed them; the UI converts them to the units of its strings to mark the place, and takes the name for `UnknownName` from the text it sent. The kernel delivers no text for the user.

## Costs

- **Size.** A table of n variables with expressions of t tokens in all takes:
  - about 64 bytes per variable;
  - 16 bytes per token of the program;
  - the text.

  The 15 variables of `gb-output-gear-z36-m125` take about 2 KB. A driver takes 24 bytes plus its expression. A part holds the table and its values in an `Arc`, so a step of the history clones it in O(1).
- **Evaluation.** Parsing costs O(length of the text). Evaluating costs O(t), with one stack allocation per evaluation. The table costs O(n + t + n log n) for the topological order and the sorted lookups.
- **Per number.** A driver and the expression of a dimension are one pointer each to a shared `Expression` (8 bytes, `Arc`), so a sketch without expressions grows by 8 bytes per constraint and 16 per pattern, and a feature without drivers by an empty vector.
- **Applying.** O(drivers + dimensions with an expression) evaluations, O(constraints) per changed sketch to set its values, no solve and no state. A number of a pattern counts as a dimension here. The regeneration from the first changed feature follows, which every edit costs. A rename costs O(drivers + dimensions with an expression) and regenerates nothing.
- **Reading.** Parsing the table and the expressions of the file, O(their length), and applying the table once. Per sketch one analysis, without the solve the reader runs today.
- **Evaluating in the UI.** A request `Evaluate` costs O(length of the text) in the kernel. Its cost is the round trip of the queue, which waits behind a regeneration that is running. Only the live view of a field waits for it; a commit does not (see "UI").

## Protocol

The changes to the protocol raise `PROTOCOL_VERSION` by one (to 76, after the 75 of Move Face).

- `FeatureEdit::Insert` and `FeatureEdit::Replace` get `expressions: Vec<DriverView { number: FeatureParameter, expression: String }>`, the texts entered for numbers of the spec. `FeatureView` reports `drivers: Vec<DriverView>`, those of them the feature kept: the ones that name a variable.
- `FeatureEdit::SetVariables { variables: Vec<VariableView { name, expression }>, renames: Vec<[String; 2]> }`. The variables are the new table in its new names; a rename is (name in the part's table, name in the new table).
- `PartView` gets `variables: Vec<VariableValueView { name, expression, value, quantity }>`. The value is in millimetres for a length, in degrees for an angle, and as it is for a plain number, as the dialog shows it.
- `SketchOp::SetExpression { constraint, expression: String }`, which the session answers by row 1 or 2 as for a number of a feature: the value is set, and the expression is kept if it names a variable. The constraint view gets `expression: Option<String>` beside `label`.
- `SketchOp::AddPattern` and `SketchOp::SetPattern` have `expressions: SketchPatternExpressions { first: Option<String>, second: Option<String>, distance: Option<String> }`, none where the message leaves it out, and `SketchPatternView` reports those the numbers follow.
- `RequestBody::Evaluate { text, kind: NumberKindView }`, where the view is the protocol's copy of `NumberKind`, is answered by `ReplyBody::Evaluated { result: EvaluationView, names_variable: bool }`, `EvaluationView` being `Value { value, quantity }` or `Error { error }`. The value is the stored number (radians, a share, a count). The current table of the part is used.
- `RequestBody::EvaluateVariables { variables, renames }` is answered by `ReplyBody::VariablesEvaluated { rows: Vec<EvaluationView>, expressions: Vec<String> }`: per row its value (in millimetres, degrees or plain, as `PartView.variables`) or its error, and its expression with the renames applied. It is the live view of the dialog before OK.
- `RequestError::Expression { number: Option<FeatureParameter>, error }` refuses an edit, a preview or a sketch op whose expression has no value of its number; the number is none for a dimension and for a number of a sketch pattern.
- A `Preview` carries the `FeatureEdit` of the draft, so that a preview evaluates the expressions as the edit does.
- `SeedParameterView.kind: NumberKindView` replaces the flag `angle` of the numbers Instances to Vary offers.

## File

A kernel refuses a file with a field it does not know (`deny_unknown_fields`) rather than dropping it silently.

- The part gets `variables: [{name, expression}]`, absent when the table is empty.
- A feature of the file (`FeatureFile`) has `drivers: [{number, expression}]` in its header, beside `name`, `suppressed` and `hidden`; `number` is the `FeatureParameter` of the wire.
- `ConstraintFile` gets `expression`, beside `label`, absent when the dimension is not driven.
- A pattern of a sketch gets `expressions: {first, second}`, absent when no number follows one.
- The stored numbers stay. They are caches of the evaluation, and the reader applies the variables again (see "Reading a file").

## UI

**Number fields.** Every field of a number accepts an expression.

- **Plain numbers.** A text that is a plain number (digits with a decimal point or comma, and a leading minus) is converted by the field itself, in the unit of the field, as before. Every other text is an expression.
- **Commit.** A field whose text is more than a plain number contributes the text to the edit: `expressions` beside the spec, `SetExpression` in the sketch, or `expressions` beside the layout of a sketch pattern. It goes into the draft as it is typed, so that a commit before the answer of `Evaluate` sends the text. The kernel evaluates it within the edit and decides whether a driver is kept. An error refuses the edit, and the field marks it at its place.
- **Live view.** While the user types, the field asks the kernel with `Evaluate`, on a short debounce, and shows the value or marks the error at its place. Until the answer arrives the field is marked as pending. A commit does not wait for it. Once the answer is there, the field takes its value into the spec; an expression that names no variable then leaves the draft, which keeps only the value (row 1).
- **The numbers of a draft.** The draft keeps expressions only for the numbers its spec has: every feature module names them (`FeatureModule.numbers`), and a change of the spec drops the expression of a number that goes, e.g. the length of an end that now runs through all. Removing a set of a Fillet or a Chamfer, a control of a set of a Fillet or an entry of Instances to Vary renumbers the expressions of the later ones as it renumbers their numbers (`withoutIndex`, with the set as the scope of a control). This is the client's side of "Numbers addressed by an index".
- **A field holds its number while it holds text.** A number that may be absent, such as the size of a control of a Fillet that gives only a rho, is absent while its field is empty, and the empty field shows in its place the value the number takes there (for a control the value the kernel reports with the preview, before a report that of a run without controls). Every entry into the empty field starts from that value: the wheel steps from it, a plain number replaces it, and an expression makes the number present at it at once and goes into the draft with it, as for every other number. The kernel evaluates the expression within every preview and edit, so that value is never built, and a commit before the answer of `Evaluate` sends the expression. A value typed at a vertex of a run without a control adds the control and is its number.
- **Fields outside the part** (rows 29 and 33) have no edit that evaluates: they ask `Evaluate` and send the value it answers. For a length, an angle or a percentage that is the value on the wire; a plain value is in the unit of the field and is converted as a plain number typed there is (a density from g/cm³ to g/mm³).
- A driven field shows its value with the mark Σ, and its expression as a tooltip.
- On focus, a driven field shows `=` and the expression for editing.
- A driven number's handle in the view is shown but does not drag.

**A sketch that fails with its driven values.** It is shown failed in the tree with the error of its solve, like a sketch whose model changed under it. Opening it shows the stored sketch, as for every failed sketch, here with dimensions its positions do not meet. Every edit of the open sketch solves, so the edits that go through are those that make it solvable: removing a dimension or a constraint the error names, or entering another expression or a value. Undoing the change of the table is the other way back.

The evaluator of the UI (`evaluateExpression`, `enteredWireValue`, `positiveWireValue` and its entry conversions) is removed. The kernel's evaluator is the only one. The conversions between the unit of a field and the wire (`displayValue`, `wireValue`) stay, because the wire carries radians and shares and the field converts plain numbers.

**Dimension editor.** The sketch's dimension editor (`components/DimensionEditor.tsx`) works like a field. A driven dimension's label shows its value with Σ.

**Equations dialog.** The command `equations` in the panel Tools of the Features tab opens a dialog that lists the variables in their order.

- **Columns.** Each row has a name, an expression, and the value or the error. The value is shown with its unit: mm, °, or none.
- **Editing.** Rows are added, with `D1`, `D2` … as the first free name, removed, and moved. Renaming a row is a rename, not a delete and an add: every row remembers the name it has in the part, and the texts stay as the user typed them.
- **Live view.** While the user edits, the dialog asks `EvaluateVariables` with the renames (name in the part, current name) and shows every row's value or error.
- **OK.** OK sends `SetVariables` with the expressions of the last answer, which have the renames applied, and the renames. It is disabled while any row has an error or the answer for the current rows is awaited. A refusal (`InUse`, a count that is not whole, a dimension out of its range) is shown with the features it names and keeps the dialog open. A feature that fails with the new values fails in the tree after the dialog closed, like after any edit; one undo takes the change back.
- **Cancel.** Cancel changes nothing.

i18n keys, English and German:

- `command.equations`, `tip.equations`, `panel.tools`;
- `equations.title`, `equations.name`, `equations.expression`, `equations.value`, `equations.add`, `equations.remove`, `equations.moveUp`, `equations.moveDown`, `equations.upSymbol`, `equations.downSymbol`, `equations.empty`, `equations.note` (explains Σ and `=`), `equations.refused`, `field.driven` (the tooltip "= {expression}"), `field.drivenMark`, `dimension.driven`, `expression.unknownName`, and `parameter.<number>` for every number of a feature;
- `error.Expression.Syntax`, `error.Expression.UnknownName`, `error.Expression.Quantities`, `error.Expression.WrongQuantity.Length`, `error.Expression.WrongQuantity.Angle`, `error.Expression.WrongQuantity.Plain`, `error.Expression.NoValue.Divide`, `error.Expression.NoValue.Power`, `error.Expression.NoValue.Root`, `error.Expression.NoValue.Tangent`, `error.Expression.NoValue.Overflow`, `error.Expression.NotACount`;
- `error.Variable.BadName`, `error.Variable.Reserved`, `error.Variable.Duplicate`, `error.Variable.Expression`, `error.Variable.Cycle`, `error.Variable.Upstream`, `error.Variable.InUse`, `error.Driver.Missing`, `error.Sketch.WrongQuantity.Length`, `error.Sketch.WrongQuantity.Angle`, `error.Sketch.WrongQuantity.Plain`.

## Translation of old files

The translator `kernel/crates/fwpart/src/lib.rs` works as follows.

- **The table.** The old `variables` become the table, in file order. Old names and expressions are taken as they are, because the grammar is the old one. A variable the old application could not evaluate either (a bad name, an expression without a value, a cycle, or one that names a variable left out) is left out, with a note in the translation. A variable whose expression mixes quantities, which the old application took, makes the part `Unsupported`.
- **Feature numbers.** A feature field `"=expr"` becomes a driver of the number the translator puts the field into:

  | Old field | Number |
  |---|---|
  | `plane.offset` | Distance |
  | `moveFace.distance` | Distance |
  | `draft.angle` | Draft, where every drafted Face stands upright to the pull; where Faces lean, the angle of each Draft is the old one plus a measured lean, which is no expression of the old angle, and the part is `Unsupported` ([draft.md](draft.md)) |
  | `extrude.depth`, `surfaceExtrude.depth` of a blind end | Extent for one side or symmetric; First or Second for two sides |
  | `hole.depth` | HoleDepth, once the translator translates holes; until then a part with a hole is `Unsupported` |
  | `cpattern.count`, `lpattern.count` | Count(First) |
  | `lpattern.count2`, where the old pattern has a second direction (`dir2`) | Count(Second) |

  The translation from degrees to radians is the language's own, so the text is kept. Where the translator computes the new number from the old one in another way, it composes the expression as text: `-(expr)` for a reversed side, `(expr)/2` for a half. A field it cannot compose is `Unsupported`.
- **Failed features.** An old feature whose expression has no value had failed in the old part too, because the old regeneration evaluated every expression of a feature before it built it. The part cannot hold a driver without a value (the part invariant), so such a feature is left out where features follow it, as a failed feature that cannot be translated is, rather than suppressed; as the last feature it makes the part `Unsupported`.
- **Sketch dimensions.** A sketch constraint's `expr` becomes the expression of the dimension. The distances of the old application are unsigned, `|x_b − x_a| − v`. So are this kernel's, which keep their side from the state. So the text is kept. **This depends on the translation of sketch constraints, which does not exist yet.** Sketches are translated as solved positions without constraints, so the 168 dimension expressions of the corpus cannot be carried over until it does.
- **Behaviour that changes.** Four things the earlier application accepted are refused or changed here:
  - a unit that mixes quantities (none in the corpus) is `Unsupported`;
  - a count that is not whole, which the old application rounded, is `Unsupported` (none in the corpus);
  - a count below 1, which it raised to 1, fails as typed (none in the corpus);
  - `cos(90)` and the like are now exact, so driven values change in the last bits, and the translated part regenerates with the new values.
- **Numbers of features not built yet.** The 15 expressions inside an `insertPart` belong to the inserted part: it is a part of its own with its own table, translated by these same rules when the component is ([assemblies.md](assemblies.md)). The one driven `freeform.edits[].dz` becomes a driver when the Freeform has that number ([freeform.md](freeform.md)). Until those features are built, a part that uses them is `Unsupported` as a whole.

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
- A count that is not whole is refused, and the part is unchanged.
- A sketch dimension out of range is refused, and the part is unchanged.
- A sketch that does not solve with the new values is accepted, and its feature fails at regeneration with the error of the solve; undoing the change brings the part back.
- `set_variables` computes nothing: on a part of which no state is computed, none is computed afterwards, and the numbers are those of a computed part.
- A driven sketch that is suppressed, behind the rollback marker or behind a failed feature gets its values, and solves with them when it regenerates.
- The part does not depend on the way: a table changed from A to C gives the same features and the same states as one changed from A over B to C.
- A driven Boolean that fails is accepted, with the feature failed.
- A rename keeps the states.
- Deleting a used variable is refused.
- After `restore`, the values are equal to those of a part built by edits.

`pm-sketch`:

- `with_values`: the values are set and no point moves; a name that is no constraint, a constraint without a value and a value out of its range are refused, each leaving the sketch as it was.
- `from_content` of a sketch whose positions satisfy its constraints gives the sketch the solving constructor gave (the existing tests of the content, unchanged); of a sketch whose positions do not satisfy a dimension, the sketch as stored, with the analysis of its structure.

`pm-api`:

- The file round trip of a table, of drivers and of dimension expressions.
- A file with a bad expression is refused.
- A part whose driven sketch does not solve with its values is saved and opened again: the file reads, the features are the same, and the sketch fails at regeneration with the same error as before saving.
- `Evaluate` and `EvaluateVariables` give the values and errors of the kernel.
- An edit with an expression that names a variable keeps the driver; one with a constant expression stores the value and keeps none; one with an error is refused with the error at its place.

Translation:

- The two gear parts and `classa-loft-y-pipe` keep their variables and the feature drivers.
- The regenerated volumes are those of the untranslated values.

UI (Vitest):

- A field with an expression sends its text with the edit, and a field with a plain number sends the value.
- A field shows the pending mark until `Evaluate` answers, and a commit before the answer sends the text.
- A driven field shows Σ.
- The dialog shows errors at their rows and refuses OK.

## Open points

Decided at the sign-off:

- **A sketch feature may store dimensions its stored positions do not meet, and the reader of a file no longer solves a sketch** (rule 3, "Reading a file"). It is the only one of the three ways that neither refuses a right change nor depends on which states of the part exist; the two others are under "Rejected alternatives". It changes one existing contract, that of `Sketch::from_content` and with it of `read_part`, and it removes a weakness the kernel has today without variables: a file whose sketch stops solving after a change of the solver would not open at all.

Open since the build:

- **Driving the numbers of Instances to Vary that depend on the seed** (row 33): the increment of a varied number and the value of a modified instance. Their kind is the kind of the varied number in the seed feature. To drive them, `Feature::parameters` of a pattern would have to take the kinds from its seed features, which the pattern names but does not hold; the part has them when it applies the table, so the rule would be a kind looked up across features, a decision that is not taken here.
- **`hole.depth` of old files** waits for the translation of holes.

A dependency, not a decision:

1. **Sketch constraints of old files.** The 168 dimension expressions of the corpus carry over only once the translator brings the constraints of a sketch, which is prerequisite 2 of the plan ([fwpart-compatibility.md](fwpart-compatibility.md)). Until then a translated part keeps its table and its feature drivers, and its sketches are solved positions without dimensions.

What the draft asked beyond this is decided in the text: no names of dimensions in an expression, the room for further functions and units, and millimetres as the plain length ("The language"); a constant expression stores its value (row 1); a used variable is not deleted (row 19); picked places are not driven, numbers are addressed by index, and a count is not varied ("Drivers"); the field commits without waiting for `Evaluate` ("UI"); `drivers` is a field of every variant ("File"); the numbers of an inserted part and of a Freeform come with those features ("Translation of old files").

## Corrections made while building

The text above is the design as built. Against the signed-off text it differs in these points, each following from the principle:

- Rule 4 names the expression without a value under the new table as the general refusal; row 32 is that case, rows 8 and 16 are instances of it (`DriverRefusal`).
- `InUse` is a refusal of the part (`VariableRefusal::InUse`), not an error of the table, because whether a variable is used is decided by the features.
- The numbers of a pattern are `Spacing`, `Count`, `Increment`, `UpToOffset` and `ModifiedPlace` (there is no separate arm angle); the increments and values of Instances to Vary are not drivable yet (row 33, Open points).
- Renames apply all at once; the table is sent in its new names with its expressions renamed by the kernel, and the renames rewrite the features only.
- The open sketch takes an expression as one edit `SetExpression` with the evaluated value, and `SetValue` itself removes an expression, instead of batches of two edits: the kind of a dimension is known only in the sketch.
- `from_content` keeps releasing relations without contact and settling copies; only its solve is replaced by the analysis at the stored state.
- The client keeps expressions only for the numbers its spec has and renumbers them with a removed set or entry; the distance of an offset in a sketch is a number of a sketch tool (row 29).
- The translator leaves out a feature whose expression has no value instead of suppressing it, translates `lpattern.count` as `cpattern.count`, reads the depth of an extrude only for a blind end, and cannot carry `hole.depth` while it does not translate holes.
- Move Face, built beside this row, has its distance as its number (`Distance`, a length) and carries the old `moveFace.distance`. A driven length that is not above 0 goes the way of a typed one: accepted, and the feature fails at regeneration with `ParameterError::check_length` (row 18).
- Draft, built beside this row, has its angle as its number (`Draft`, an angle, the number the draft of an extrusion has) and carries the old `draft.angle` where its Faces stand upright to the pull. A driven angle outside (0°, 90°) goes the way of a typed one: accepted, and the feature fails at regeneration with `ParameterError::check_draft_angle` (row 18).
