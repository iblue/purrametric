Status: draft, not signed off.

# Radius difference

This document specifies the radius difference, a sketch dimension between two circles or arcs. It covers its meaning, its equation in the solver, its degenerate cases, when the smart dimension offers it, how it is drawn, and how the dimension `raddiff` of the earlier application is translated. Driving it by an expression is the same as for every dimension, in [variables.md](variables.md). How the code is documented is in [writing-docs.md](../writing-docs.md).

## Goal

The earlier application has a dimension between two concentric circles or arcs: the difference of their radii, drawn from rim to rim (`raddiff`, "Radius difference"). It is the natural dimension of a wall between a bore and an outer contour, or of a groove. This kernel has no dimension for two concentric rounds. Picking two of them offers nothing, because the smart dimension offers the distance between the centres, and leaves out a distance between coinciding points.

The corpus of the earlier application (639 parts) has no `raddiff`. Parts outside the corpus may have it, since the old UI offered it for every pair of concentric rounds.

## Principle

**A dimension between two rounds measures what separates them.** Where their centres lie apart, that is the distance of the centres, as now. Where the centres coincide, it is the gap between their rims, the difference of their radii. Like every distance of the kernel, the radius difference is a magnitude ≥ 0. Which round is the larger, the side it keeps, comes from the state the solve starts from (`sign_of`), as it does for a distance in x or y.

**In the solver, equality of two measures is their difference held at 0.** One equation, the difference of two measures held at a value with a side, serves three constraints:

- the radius difference;
- `EqualRadius`, which is the difference 0;
- `EqualLength`, which is the difference 0 of two lengths.

Today `EqualRadius` and `EqualLength` are two copies of the same row.

### More general rules that were checked

- **A distance between two curves, the smallest gap between two circles.** For nested circles it is `r_b − r_a − |c_b − c_a|`, which equals the radius difference only where the centres coincide. It is rejected for two reasons:
  - It changes the meaning of old dimensions whose circles are not held concentric. The old dimension holds `r_b − r_a` wherever the centres are.
  - Its gradient with respect to the centres has no direction at `c_a = c_b`, so the Jacobian is singular exactly in the case the dimension is for.
- **A linear relation of lengths, `Σ cᵢ·Lᵢ = v`, as a user constraint.** `DistanceRatio` holds `L_a = k·L_b`: it has no right side and the user picks no coefficients. A free linear relation has no UI and no use in the earlier application. It is rejected as a user constraint. In the solver, the difference above is its one case in use.

## Table of cases

| # | Situation | Result |
|---|---|---|
| 1 | Two circles or arcs, centres apart | The value holds the size of `r_b − r_a`, with the side of the state. Nothing holds the centres. |
| 2 | Two concentric circles or arcs | The same. This is the case it is made for. |
| 3 | Equal radii in the state, value > 0 | `sign_of(0) = 1`, so `r_b = r_a + value`. |
| 4 | Value 0 | The radii are equal. Together with an `EqualRadius` between them it is redundant, which the analysis reports as for any redundant constraint. |
| 5 | Value < 0 or not finite | Refused with `OutOfRange(NonNegative)` by `check_value`, as every value entering the sketch is. |
| 6 | The same round twice | The row is identically `−value`. With value 0 it is redundant, otherwise `Overconstrained`. That follows from the general diagnosis, without a check of its own. |
| 7 | A line, a point, an ellipse, an elliptical arc, a spline, a text, a fixed curve or a fixed plane | `WrongEntityKind` by the existing check `round`, as for `EqualRadius`. |
| 8 | A round whose radius a derivation holds (Convert, Offset) | The dimension holds the other radius. If both are held, it is redundant or `Overconstrained`. |
| 9 | Arcs in a spatial sketch | Allowed, as `Radius` is. The radius is that of the arc, `held_radius`. |
| 10 | Surface Sketch | The radii are those in the metric (`held_radius` through `Lengths`), as for `Radius` and `EqualRadius`. |
| 11 | Smart dimension on two rounds, centres apart | The distances of the centres, as now. |
| 12 | Smart dimension on two rounds, centres coinciding, radii differing | The radius difference. |
| 13 | Smart dimension on two rounds, centres coinciding, radii equal within the resolution | Nothing, as for a distance of no extent. Equal radius is the geometric constraint. |
| 14 | Spatial sketch, arcs with a common centre in different planes | Nothing: their rims do not meet one ray from the centre. |

## Definition

`ValueConstraint::RadiusDifference { a: E, b: E, value: f64 }` in `pm-sketch` `constraint.rs`.

- **Entities.** `a` and `b` are circles or arcs, in the order the user picked them.
- **Meaning.** `value` is `|r_b − r_a|`, where `r` is the radius as a dimension holds it (`held_radius`). The sign of `r_b − r_a` is kept from the state.
- **Range.** `value_range` is `NonNegative`.
- **Mapping.** `map`, `value`, `with_value` and the kind check in `edit.rs` treat it as `EqualRadius` treats its entities: `round(a).and(round(b))`.

The solver equation, in `system.rs`, replaces `Equation::EqualRadius` and `Equation::EqualLength`:

```text
Equation::MeasureDifference { a: Measure, b: Measure, sign: f64, value: f64 }
Measure = Radius(RoundColumns) | Length(LineColumns)
residual  = sign · (m_b − m_a) − value
row       = rows.row(sign·(mb.value − ma.value) − value).scalar(sign, &mb).scalar(−sign, &ma)
```

- **The measures.** `m` is `round.held_radius(at)` for a radius, and `lengths.segment(start, end)` for a length. These are the scalars the two rows compute today.
- **Equality.** `EqualRadius { a, b }` builds `MeasureDifference { Radius(a), Radius(b), sign: 1, value: 0 }`, and `EqualLength` builds the same with `Length`.
- **The radius difference.** `RadiusDifference` builds it with `sign = sign_of(r_b − r_a)`. The radii are measured at `self.signs()`, the sketch before the change, as every side the system keeps is taken.
- **The Jacobian.** It is `±sign` on the gradients of the two measures. For a circle that is the radius unknown itself. For an arc it is the gradient of its held radius, which vanishes only for an arc of no radius, which the sketch reports as `Degenerate`. The row is linear in the measures, so it adds no nonlinearity of its own.
- **The count of equations.** The equation has one row (`count` 1), as both equations it replaces have.

The residual of an equality flips its sign against today (`r_b − r_a` instead of `r_a − r_b`). Neither the Newton step nor the analysis of redundancy depends on the sign of a row.

## Algorithm

### Measuring and the candidate

**Measuring.** `measure_value` in `dimension.rs` measures `|held_radius(b) − held_radius(a)|`, with the existing `held_radius(&lengths, e)` of the dimension module. It places the dimension at the second round, as the radius of `b` measured from the radius of `a`: `DimensionGeometry::RadialGap { center, from, to, normal }` with

- `center` the centre of `b`, and `normal` its normal, which is +z in a planar sketch;
- `from` the radius of `a` and `to` the radius of `b`, both from `self.round(e)`.

`anchor()` is `center`, as for `Radial`. For concentric rounds it is their common centre.

**The candidate.** `pair_candidates` gets one rule for two rounds, picked as entities, not as their centre points.

1. If the centres do not coincide (`coincides(c_a, c_b, LINEAR_RESOLUTION)` is false, the test `distances` uses to leave out a distance between coinciding points), the candidates are the distances of the centres, as now.
2. Otherwise, the rims must meet one ray from the centre. In a spatial sketch that means the normals are parallel: `is_parallel_within(n_a, n_b, lever, LINEAR_RESOLUTION)`, with the larger of the two radii as the lever, because a tilt moves the rim by angle times radius. In a planar sketch both normals are +z, so the test holds.
3. If the rims do meet one ray, the radius difference is offered, unless `classify(r_b − r_a, LINEAR_RESOLUTION)` is `Within`. A difference of no extent is left out, as a distance of no extent is.
4. In every other case there is no candidate.

Both tests are those of the module, with the resolution they already use. The old application compared centres within `1e-9·max(1, r_a, r_b)`. That constant is not taken over.

**Tolerances.**

- `coincides` and `classify` take `LINEAR_RESOLUTION`, because centres and radii are lengths.
- The parallel normals are compared as angle times lever.
- The `Within` of the radii is handled explicitly: there is no candidate.
- `sign_of` is the existing exact choice of a branch at a value of the state, with 1 as the convention at 0.

**Determinism.** The candidate keeps the pick order for `a` and `b`, and nothing iterates a hash map.

### Display

**The dimension line spans what the dimension holds.** `RadialGap` is drawn in the plane across `normal` through the anchor (`dimensionPlane` in `app/packages/ui/src/modes/sketch/dimension-geometry.ts`), on one ray from the centre of `b`:

- **The ray.** Let `u` be the unit direction from the anchor towards the label, in that plane. The UI uses the existing default direction of `Radial` while the label is not placed.
- **The dimension line.** It runs from `center + from·u` to `center + to·u`, with an arrow at each end. Its length is `|to − from|`, the value.
- **The witness arc.** A short arc of radius `from` about `center`, across the ray, marks the end of the line that is not on the rim of `b`: the radius of `a`, carried to the centre of `b`. Its half length is the length the UI gives the extension lines of a linear dimension beyond the dimension line.
- **The extension line.** If the label lies beyond the outer end, an extension runs from the outer end to the label.
- **The label.** It shows the value as a length, `dimension.length` ("{value}"), because the gap between two rims is a distance.

For concentric rounds the witness arc lies on the rim of `a`, and the line is the radial gap from rim to rim, as in the earlier application. For rounds whose centres have moved apart the same rule draws the same line at `b`, and the witness arc, which then lies on no curve of the sketch, shows that the radius of `a` is measured and not its rim. Hovering the dimension highlights both rounds, which tells which round `a` is.

Rejected: a line from the rim of `a` to the rim of `b` along `u`. Where the centres lie apart its length is not the value, and every other dimension of the sketch draws a line as long as what it holds.

`placementOps` stores the label as an offset from the anchor, as for every dimension. In `app/packages/ui/src/modes/sketch/dimensions.ts`:

- `unitOf('radiusDifference')` is `length`;
- `rangeOf('radiusDifference')` is `positive`, the range the UI enters every distance in. The kernel's range is `NonNegative`: it takes the 0 of an old file and of an expression that passes through 0, where the dimension says what `EqualRadius` says. A user who wants equal radii picks that constraint, so the editor does not offer 0, as it offers no distance of 0.

## Contracts

- **Errors.** `RadiusDifference` adds no error variant. It fails with the existing variants of `SketchError`:
  - `WrongEntityKind(name)` for an entity that is no round;
  - `OutOfRange(NonNegative)`;
  - `Overconstrained(names)`, `NotConverged(name)` and `Degenerate(name)`.

  On the wire they are `Sketch.WrongEntityKind`, `Sketch.OutOfRange.NonNegative` and so on, with the objects.
- **Preconditions** (violated = bug): `a` and `b` are entities of the sketch, which `SketchRef` resolution guarantees.
- **Postcondition** of the solve: `sign·(r_b − r_a) = value` within the solver's tolerance, with `sign` from the state before.

## Costs

- **Memory.** The constraint is two entity IDs and one `f64`, inside the existing size of `ValueConstraint`. The equation is two `Measure`s and two `f64`s, no larger than `EqualRadius` today.
- **Rows.** One row per constraint, with two scalars. For an arc in a metric, each held radius costs what it costs for `Radius`.
- **Candidate.** O(1) per pair.
- **Code.** Merging `EqualRadius` and `EqualLength` into `MeasureDifference` removes one of today's two copies of the row.

## Protocol, file and UI

- **Protocol.** `ValueConstraintView::RadiusDifference { a, b, value }` (camelCase `radiusDifference`) and `DimensionGeometryView::RadialGap { center, from, to, normal }`. `PROTOCOL_VERSION` is raised, together with the change of [variables.md](variables.md) if they are built together.
- **File.** `ConditionFile::RadiusDifference { a, b, value }`. It is a new tagged variant, which an older kernel refuses, so `FILE_VERSION` stays 1.
- **UI.**
  - The dimension painter draws `radialGap`.
  - `chooseCandidate` needs nothing new: the pair has one candidate.
  - The constraint list shows `constraint.radiusDifference`, "Radius difference" in English and "Radiendifferenz" in German, the word of the earlier application.
  - Hovering the dimension highlights both rounds.

## Translation of old files

The old dimension is `raddiff { e1, e2, sign s, value v }`, with the residual `(r(e2) − r(e1))·s − v`.

- It becomes `RadiusDifference { a: e1, b: e2, value: |v| }`.
- The sign is not stored. The translated sketch has the positions the old regeneration solved, where `(r(e2) − r(e1))·s = v`, so `sign_of(r(e2) − r(e1))` in that state is the old side. Where `v` is 0, the side does not matter.
- An expression on it goes as in [variables.md](variables.md).

**This depends on the translation of sketch constraints, which does not exist.** The translator (`kernel/crates/testing/src/fwpart/sketch.rs`) carries sketches over as solved positions without constraints. Until it translates constraints, `raddiff` is dropped with the rest of them.

## Tests

`pm-sketch`:

- **Concentric pair.** Two concentric circles with value 5 hold `r_b − r_a = 5`, for both orders of picking, and for an inner and an outer of each kind (circle with circle, circle with arc, arc with arc).
- **Centres apart.** Two circles with their centres apart hold the difference, and their centres stay free.
- **Equal radii.** In the state, value 3 gives `r_b = r_a + 3`.
- **Value 0** together with `EqualRadius` is reported as redundant.
- **The same circle twice** with value 1 gives `Overconstrained`.
- **Wrong kinds.** An ellipse or a line gives `WrongEntityKind`.
- **Range.** A negative value gives `OutOfRange(NonNegative)`.
- **Derived radii.** With a radius held by an offset, the other radius follows.
- **Surface Sketch.** The difference is held in the metric.
- **Spatial sketch.** Two arcs in one plane are offered the dimension and hold it. Two arcs in different planes are not offered it.
- **Equalities against the general case.** `EqualRadius` and `EqualLength` through `MeasureDifference` give the same solutions and the same redundancy reports as before, on the existing tests of both.
- **Candidates.** Two concentric rounds are offered exactly `RadiusDifference` with the measured value. Two rounds with their centres apart are offered the distances, as before. Two coinciding equal circles are offered nothing.
- **Measuring.** Its anchor is the centre of `b`, the common centre for concentric rounds; `from` and `to` are the radii of `a` and `b`, for both orders of their sizes.

`pm-api`:

- The file round trip.
- The view of the dimension geometry.

UI (Vitest):

- The painter draws the line on the ray from the centre of `b` towards the label, from the radius of `a` to the radius of `b`, with the witness arc at the radius of `a`; its length is the value for concentric rounds and for rounds whose centres lie apart.
- `unitOf` and `rangeOf`.

## Open points

Nothing is left for a decision. What the draft asked is decided in the text: the dimension line is as long as the value also where the centres lie apart ("Display"); the smart dimension offers the radius difference only for concentric rounds (rows 11 to 13), because for rounds apart the difference of the radii is no gap that can be seen; `EqualLength` moves to `MeasureDifference` in the same change as `EqualRadius`, because leaving it would keep two copies of one row ("Definition"); the editor enters the value as `positive`, as every distance ("Display").

One dependency is not this document's to resolve: an old `raddiff` carries over only once the translator brings the constraints of a sketch, which is prerequisite 2 of the plan ([fwpart-compatibility.md](fwpart-compatibility.md)).

## Links to add

The two new documents already link to each other. Links to add in existing files:

- From `README.md`, the bullet "Sketch" (geometric and dimensional constraints): "a radius difference between concentric circles and arcs (`doc/sketch-radius-difference.md`)".
