# Edit Curve: a curve rebuilt from curves and shaped by its control points

Status: draft, not signed off.

This document specifies Edit Curve. It takes picked curves (Edges, sketch curves, curve features) as one chain and rebuilds them as a clean B-spline of a chosen degree and number of control points, or with the fewest control points within a tolerance. The user then moves its control points, and may lay the result into a plane. The result is a construction curve, following the principle of curve features in [curve-features.md](curve-features.md). The rebuild of this document is also the optional rebuild of [project-curve.md](project-curve.md).

## Goal

1. **Compatibility.** Every `editCurve` of the earlier application builds its curve again, and what is built on it builds again. In the corpus that is 3 distinct features:
   - `F42` of the fill and knit fixtures and of the meowNURBS ripples case: an Edge, degree 2, 3 control points, the middle one moved 7 mm in y. A surface extrude of it follows.
   - `classa-edit-curve`: an Edge, degree 5, 8 control points, the second one moved 8 mm in y. A plane normal to it and a sweep along it follow.
   - `edit-curve-hook-swept-wide`: a sketch spline, degree 5, 9 control points, the fifth one moved 10 mm in z. A plane normal to it and a sweep along it follow.

   All three are open, without corners, held at their ends, with moves in the world frame, without weights, references or flattening.
2. **The user's case.** A designer takes a run of Edges or a rough sketch curve and turns it into a fair curve with few control points. They then shape it by pulling control points, for a sweep path, a guide or a crown line.
3. **One rebuild.** The rebuild is one function with one definition. Edit Curve and Project Curve call it, and it builds on the kernel's least squares.

## Principle

### 1. The curve is a base rebuilt from its input, plus moves of its control points

The input curves join into one chain. The **base** is the B-spline the rebuild fits to that chain (principle 2). The **moves** displace control points of the base (principle 3). The optional **flattening** projects the control points onto a plane (principle 4). The curve is split into its smooth pieces (principle 5). Nothing of the result is stored: the base is fitted anew from the input every time, and the moves are stored relative to it. When the input changes, the edit rides on the new base.

### 2. The one rebuild

The rebuild fits a B-spline of degree p with n control points to a chain by least squares. Its parameter range is [0, 1], so the Greville abscissa of a control point is its **share** of the curve.

- **Knots.** A kept corner (a `Corner` joint of the chain, by `ChainPiece::joint_with`, when corners are kept) is a knot of multiplicity p at its arc-length share. The remaining simple knots are spread over the stretches between kept corners in proportion to their lengths (largest remainder), and evenly in arc length within each stretch. Without kept corners, the knots are uniform.
- **Held points.** The base passes through every kept corner, whose control point lies on it. With ends held, the first and last control points lie on the ends of the chain. With tangents held, the second and second-to-last control points lie on the end tangents of the chain: the end plus an unknown length along the tangent.
- **Least squares.** The free control points and the unknown lengths minimize the squared distances at sample places along the chain. The sample places lie evenly in arc length. Each span of the base gets max(`FIT_SAMPLES_PER_SPAN`, p + 1) of them, so every span has at least as many places as its polynomial has coefficients. Each span of every input curve gets `FIT_SAMPLES_PER_SPAN` of them, so the fit sees every detail of the input. The kept corners are places too.
- **Parameter correction.** The parameter of each place is moved to the foot of its input point on the fit, within its stretch, and the fit is solved again. The rounds stop when a round no longer lowers the deviation.
- **Deviation** is measured both ways: from places on the input to the base, and from places on the base to the input. It is the larger of the two.
- **Count or tolerance.** With a count, n is given. With a tolerance, n is the smallest count found within it. The search starts at the fewest points, doubles the spans until the deviation is within the tolerance, then halves the interval between the last count above and the first within. If even the most points miss the tolerance, the base is the fit with the smallest deviation found, and a warning says so.
- **Closed chain.** The base is a periodic B-spline: C2 everywhere where no corner is kept, with no ends and no end tangents to hold.

The fewest control points follow from the held points: one span per stretch, p(k + 1) + 1 points for k kept corners on an open chain; with tangents held, the two tangent points must be distinct points, so at least 4. A closed chain needs p + 1 points without kept corners, and p · k with k ≥ 1. The most is `FIT_MAX_SPANS` + p, the most spans of any fit of the kernel.

Over a joint that is not kept (a corner when corners are not kept), the base runs smoothly. It is an approximation like any other, and its deviation says how far it is from the corner.

### 3. A move acts on the control point nearest to where it was made

A move stores the **share** of the control point it was made on, as the kernel reported it. It acts on the control point whose share in the current base is nearest to the stored share; on a closed base the distance runs around. On a tie it acts on the lower index. While the input, the degree, the count and the kept corners stay as they are, the base has the same shares, so a move acts on the same point. That is the same rule, not a special case. When they change, the move acts on the point at the same place along the curve.

A move gives the new place of its control point:

- **without a reference point:** the current place of the control point plus the offset;
- **with a reference point** (a Vertex, a point of a sketch, a construction point, a point of a curve): that point plus the offset. The control point follows the reference point.

The offset is given in a **frame**: the world's axes, or the curve's frame at the control point (tangent, normal, binormal of the base at the point's Greville parameter, see Algorithm). A move may also set the **weight** of its control point, which makes the curve rational.

Moves act in their order. Two moves on one control point both act, the later one on the place the earlier one gave. An inactive move does nothing but keeps its data. The held ends, tangents and corners are properties of the base: a move on a held point moves it, because the user asked for that.

### 4. Flattening projects the control points

With a plane, every control point (after the moves) is moved onto the plane along its normal. The image of a B-spline under an affine map is the B-spline of the images of its control points, with the same knots and weights. The flattened curve is therefore exactly the curve projected onto the plane.

### 5. The curve is split into its smooth pieces

The edited B-spline is cut at every knot whose multiplicity is above p − 2, by the one cut of the kernel (`Nurbs::smooth_pieces`, see [curve-features.md](curve-features.md)). That covers every kept corner (multiplicity p), and, for degree 2, every inner knot (multiplicity 1 > 0: degree 2 with simple knots is C1). For degree 3 and above, the pieces are exactly the stretches between kept corners. Every piece is C2, and the joints are those of [curve-features.md](curve-features.md), principle 2.

### Table of cases

| Case | Result | Follows from |
|---|---|---|
| One input curve, degree ≥ 3, count given | one piece; the base has n points over uniform knots | 2, 5 |
| Input of several curves joining tangentially | one chain, one smooth base | 2 |
| Input with a corner, corners kept | knot of multiplicity p at the corner; control point on it; two pieces, joint `Corner` | 2, 5 |
| Input with a corner, corners not kept | one smooth base across it; the deviation shows the distance at the corner | 2 |
| Input curves that are not one chain, or branch | the errors of `State::curve_chain` | Algorithm 1 |
| Closed input | periodic base; ends and tangents not held (nothing to hold) | 2 |
| Closed input with kept corners | a closed chain of clamped stretches, one piece per stretch | 2, 5 |
| Degree 2, 3 points | one Bézier span, one piece | 5 |
| Degree 2, more than 3 points | one piece per span, joints `Tangent` | 5 |
| Count below the fewest or above the most | `Curve.CountOutOfRange` with both bounds | 2 |
| Degree outside [2, `MAX_NURBS_DEGREE`] | `Curve.DegreeOutOfRange` | Contracts |
| Tolerance not above the linear resolution | `Curve.ToleranceBelowResolution` | Algorithm, tolerances |
| Tolerance not reached at the most points | the closest fit found; warning `Curve.ToleranceNotReached` | 2 |
| Held tangent whose length comes out not positive (the curve would leave its end backwards) | `Curve.TangentNotHeld` with the end | 2 |
| Move without reference, world frame | control point + offset | 3 |
| Move in the curve frame | control point + offset along tangent, normal, binormal | 3 |
| Move with a reference point | the point + offset; follows the point | 3 |
| Reference point gone | `Reference`, as every reference | 3 |
| Two moves on one control point | both act, in order | 3 |
| Count, degree or kept corners changed; a move's share is not that of any control point now | acts on the nearest point; warning `Curve.MovesMatchedByPlace` | 3 |
| Weight not positive | `Curve.WeightNotPositive` with the move | 3 |
| Inactive move | nothing | 3 |
| Moves or flattening fold the curve (a cusp, a vanishing derivative) | `Curve.EditedCurveSingular` with the place | Algorithm 8 |
| Flattening onto a plane | control points projected; exact | 4 |
| A joint of the result turns back | `Curve.TurnsBack` | [curve-features.md](curve-features.md), 2 |

## Feature definition

### Parameters

`EditCurveFeature`, `Feature::EditCurve`, named with a new feature token `Token::EditCurve`:

| Field | Type | Meaning | Default of a new feature |
|---|---|---|---|
| `inputs` | `Vec<Reference>` of `CURVE_KINDS` (Edge, EdgePiece, SketchEntity, SketchPiece, Curve) | the curves, in any order and direction; they join into one chain | — (required) |
| `rebuild` | `Rebuild` | see below | |
| `moves` | `Vec<ControlMove>` | in order | empty |
| `flatten_onto` | `Option<Reference>` of kinds Plane, Face (planar) | the plane the control points are projected onto | None |

`Rebuild` (shared with Project Curve):

| Field | Type | Default |
|---|---|---|
| `degree` | `u32`, 2 to `MAX_NURBS_DEGREE` | 5 |
| `method` | `Count(u32)` or `Tolerance(f64)` | `Count(6)` (degree + 1: one span) |
| `hold_ends` | `bool` | true |
| `hold_tangents` | `bool` | false |
| `keep_corners` | `bool` | false |

The tolerance of a new `Tolerance` method is 0.01 mm, as in the earlier application.

`ControlMove`:

| Field | Type | Meaning |
|---|---|---|
| `share` | `f64` in [0, 1] | the share of the control point the move was made on, as the kernel reported it |
| `frame` | `World` or `Curve` | the axes of `offset` |
| `offset` | `Vec3` | in `World`: x, y, z; in `Curve`: along the tangent, the normal, the binormal |
| `to` | `Option<Reference>` of `PointChoice::KINDS` (Vertex, SketchPoint, Point, CurvePoint) | the point the control point is placed at, plus `offset` |
| `weight` | `Option<f64>` | the weight of the control point |
| `active` | `bool` | whether it acts |

Lengths are finished numbers; expressions in the page's fields are evaluated by the UI, as for every feature.

### References

`inputs` resolve with `Need::Many`; `to` with `Need::One`; `flatten_onto` to one plane. An Edit Curve may take another Edit Curve or a Project Curve as input. It cannot take itself, because the feature resolves references in the state before it.

### Naming

- **The curve:** the feature's name.
- **A piece:** after the curve, with a `Piece` link keyed by `Evidence::Around` of what bounds its ends ([curve-features.md](curve-features.md), principle 4). At a kept corner, that is the two input curves meeting there; at an end of the curve, the input curve there. Pieces between knots of a degree 2 base have no named bounds and are ranked along the curve. A curve of one piece is named as the feature. That is the case for every curve of the corpus.
- **The points:** Start, End, and joints named by the pieces around them.

### Regeneration: what happens to the edits when the sources change

| Change | Base | Moves |
|---|---|---|
| An input curve moves or changes shape; count, degree and kept corners as before | fitted anew; the same shares (without kept corners the knots do not depend on the input at all) | act on the same control points; their offsets are added to the new base: the edit rides on the input |
| The same, with kept corners whose stretches change length | the knots move with the arc-length shares | act on the nearest points; warning where a share no longer matches |
| Tolerance method: the count found changes | new count | act on the nearest points by share; warning |
| The user changes count, degree or kept corners | new knots | act on the nearest points by share; warning. The page offers to update the moves to the shares of the points they now act on |
| The input becomes closed or open | periodic or clamped base | act on the nearest points by share |
| A reference point moves | — | its control point follows it |
| An input or a reference point is gone | — | the feature fails with `Reference` |

### Suppression, rollback

Those of every curve feature ([curve-features.md](curve-features.md)).

## Algorithm

1. **Chain.** `State::curve_chain(inputs)`: one chain, in the direction of its first input curve (`BoundaryCurve::chains`), with each curve's tolerance.
2. **Joints.** `ChainPiece::joint_with` at every joint, with the sum of the tolerances of the two curves. A `Reversal` is `Curve.TurnsBack`. With `keep_corners`, the `Corner` joints are kept. `Within` is `Tangent`.
3. **Checks.** Degree, count against the fewest and the most points, tolerance against the linear resolution, weights.
4. **Base.** The rebuild of principle 2, as a method of the chain: `CurveChain::rebuilt(&Rebuild) -> Result<Rebuilt, RebuildError>` in pm-geometric-algorithms, which has the foot points it needs. It is built from:
   - the sample places on the chain (`MeasuredChain::at_share`, and the spans of the input curves);
   - the knot rule;
   - the least squares of pm-geometry (`fit.rs`), extended to a fixed layout with held points;
   - the foot points of the parameter correction and the deviation (`foot_near`);
   - the stall test of the fit (`Progress::stalled`) to stop the corrections.

   The least squares of `fit.rs` already writes each control point as an affine combination of the free ones (`Affine`). That covers held ends and held corner points. A held tangent needs an unknown that is a length along a given direction: that couples the coordinates, so the normal equations are solved for all coordinates at once, still banded when the unknowns are ordered along the curve. `Rebuilt` holds the B-spline, its deviation, whether the tolerance was reached, and the shares (`KnotVector::greville`, new, which also replaces the inline Greville abscissae in `create.rs`).
5. **Frames.** For moves in the curve frame: the frames of the base at the Greville parameters of their points. At the start, the tangent T0 and the binormal B0. B0 is the normal of the plane through the base's control points (`Plane::through_points` with the linear resolution), which is the curve's own plane where it is planar; it is a perpendicular of the chord where the control points lie on a line. It is rejected from T0, and is any perpendicular of T0 where it lies along T0. The frame is carried along the base's pieces by `ChainCarriage::turning_at_corners`, which does not turn about the tangent and turns at a kept corner by the rotation taking one tangent into the other. At a joint, the frame is that of the piece starting there; at the end, that of the last piece.
6. **Moves.** The nearest share per move (`compare_exact` on shares: they are computed by one rule from knots, and equal places give equal values), then each move in order: place, weight.
7. **Flattening.** The control points projected onto the plane.
8. **Curve.** `Nurbs::new` with the knots, the control points and the weights (rational where any weight is not 1). Its regularity check (`NurbsError::Singular`) is `Curve.EditedCurveSingular` with the place.
9. **Pieces.** `Nurbs::smooth_pieces`, then `CurveEntry::new` with the names above.
10. **Report** for the page: the base's and the edited control points, the weights, the shares, the frames, for each move the control point it acts on and whether its share matched, the deviation of the base, the largest deviation of the edited curve from the input, that deviation at places along the curve (for the colours), the kept corners, the count.

Tolerances by kind:

- **Joining the input:** the sum of the tolerances of two ends (`BoundaryCurve::chains`).
- **Corners:** `joint_with` with the sum of the tolerances of the two curves.
- **Tolerance method:** `compare_with_tolerance(deviation, tolerance, LINEAR_RESOLUTION)`. `Less` and `Within` are reached, because the measurement cannot tell them apart; `Greater` is not. A tolerance must lie above the linear resolution: a deviation below it cannot be told from zero.
- **Held tangent length:** `classify(length, LINEAR_RESOLUTION)`. `Greater` holds the tangent. `Less` and `Within` are `Curve.TangentNotHeld`: a control point within the linear resolution of the end gives no tangent.
- **Shares:** `compare_exact`, as above.
- **Weights:** checked by `KnotVector::check_weights` (positive), the one check of the kernel's invariant of weights; the feature reports its failure as `Curve.WeightNotPositive` with the move. No second test of its own.
- **Flattening:** exact (an affine map of the control points).
- **Planarity of the base for its frame:** `Plane::through_points` with the linear resolution.

## Contracts

Errors (`FeatureError::Curve(CurveFailure)`, code `Curve.<Variant>`):

| Code | Data | When |
|---|---|---|
| `Curve.NoInput` | — | `inputs` is empty |
| `Curve.NotAChain`, `Curve.NotOneChain` | the curves at the branch point; the first curve of each chain | the input does not join into one chain (today `SubdFailure::NotAChain`, `NotOneChain` of `State::curve_chain`, to be moved here, see Open points) |
| `Curve.DegreeOutOfRange` | degree, 2, `MAX_NURBS_DEGREE` | |
| `Curve.CountOutOfRange` | count, the fewest, the most | |
| `Curve.ToleranceBelowResolution` | tolerance | |
| `Curve.TangentNotHeld` | which end (0 start, 1 end) | a held tangent comes out not positive |
| `Curve.RebuildSingular` | — | the normal equations are singular (`SolveError::Singular`); the sample rule makes this a bug guard, not an expected case |
| `Curve.WeightNotPositive` | the index of the move | |
| `Curve.EditedCurveSingular` | position | the moved or flattened curve is not regular |
| `Curve.TurnsBack` | position | |

Warnings: `Curve.ToleranceNotReached { deviation, tolerance, count }`; `Curve.MovesMatchedByPlace { moves, count }`.

The rebuild's own errors (`RebuildError` in pm-geometric-algorithms: `Singular`, `TangentNotHeld`) are mapped onto the codes above by the feature. Its preconditions (a degree in range, a count between the fewest and the most, a tolerance above the resolution) are asserts: the feature checks them first and fails with the codes above.

## Costs

- **One fit:** O(m · (p + 1)²) for the rows of m sample places and the normal equations within their band, O(n · (p + 1)²) for the decomposition, O(n · (p + 1)) per solve. The coupled tangent unknowns widen the band by the 3 coordinates. m is about max(`FIT_SAMPLES_PER_SPAN`, p + 1) · n plus 4 per input span.
- **Parameter correction:** one foot point per place per round, few rounds.
- **Count method:** one fit with its rounds. **Tolerance method:** about 2 log₂(n) fits (doubling, then halving), each with its rounds.
- **Frames:** one `ChainCarriage` over the base's pieces, one evaluation per control point.
- **Moves:** O(moves · log n) to match shares.
- **Realistic size:** a few to some tens of control points, a few moves; the tolerance method on a long chain of Edges reaches some hundreds. Allocations: the rows, the band, the sample places; none per sample.

## UI

The feature module `edit-curve-feature.tsx` (pattern: `helix-feature.tsx`), registered in the feature registry.

**Page:**

| Section | Field | Kind | Key |
|---|---|---|---|
| Input | Curves | picked: Edges, sketch curves, curves | `editCurve.inputs`, `editCurve.inputsHint` |
| Rebuild | Degree | integer, 2 to the kernel's highest degree | `curve.degree` |
| Rebuild | Method | choice: Count, Tolerance | `editCurve.method`, `editCurve.method.count`, `editCurve.method.tolerance` |
| Rebuild | Control points / Tolerance | integer / length | `editCurve.count`, `curve.tolerance` |
| Rebuild | Hold ends, Hold end tangents, Keep corners | toggles | `editCurve.holdEnds`, `editCurve.holdTangents`, `editCurve.keepCorners` |
| Moves | one row per move: the control point (its index from the report), Frame, x / along, y / normal, z / binormal, Reference point, Weight, Active, remove | table | `editCurve.move.point`, `editCurve.move.frame`, `editCurve.move.frame.world`, `editCurve.move.frame.curve`, `editCurve.move.x`, `editCurve.move.y`, `editCurve.move.z`, `editCurve.move.along`, `editCurve.move.normal`, `editCurve.move.binormal`, `editCurve.move.to`, `editCurve.move.toHint`, `editCurve.move.weight`, `editCurve.move.active`, `editCurve.move.remove` |
| Moves | Update moves to their points (shown with `MovesMatchedByPlace`) | button: writes the reported shares into the moves | `editCurve.updateMoves` |
| Flatten | Flatten onto a plane, Plane | toggle, picked plane or planar Face | `editCurve.flatten`, `editCurve.flattenPlane`, `editCurve.flattenHint` |
| Result | control points, corners, deviation of the rebuild, deviation of the edited curve | read-only | `curve.count`, `curve.corners`, `editCurve.rebuildDeviation`, `editCurve.editedDeviation` |

Section titles: `editCurve.inputSection`, `editCurve.rebuildSection`, `editCurve.movesSection`, `editCurve.flattenSection`, `curve.resultSection`.

**Control-point handles.** The viewer draws the edited control points and the control polygon from the report, and the base faintly. A handle on a control point shows the three axes of its frame (from the report). Dragging an axis changes that component of the move's offset by the length under the cursor along the axis. This is the screen computation every drag handle of the viewer does, rounded to the display precision of lengths. Dragging the point drags in the plane of the two axes nearest the view plane. A drag on a point without a move appends a move with that point's reported share. The page shows each move's row highlighted with its handle. The preview runs on every drag step (`Preview`), and the kernel answers with the report.

**Display.** The edited curve coloured by its deviation from the input (from the report), and its curvature comb on request. The `Comb` request takes construction curves too (today: Edges, parameter lines, sketch entities).

**Selection filters.** Inputs take `'curve'`, Edges and sketch entities; Reference point takes Vertices, sketch points, construction points and `'curvePoint'`; Plane takes planes and planar Faces.

**i18n:** the keys above in `en.ts` and `de.ts`; `token.EditCurve`; `tip.editCurve`; `error.Curve.NoInput`, `error.Curve.NotAChain`, `error.Curve.NotOneChain`, `error.Curve.DegreeOutOfRange`, `error.Curve.CountOutOfRange`, `error.Curve.ToleranceBelowResolution`, `error.Curve.TangentNotHeld`, `error.Curve.RebuildSingular`, `error.Curve.WeightNotPositive`, `error.Curve.EditedCurveSingular`; `warning.Curve.ToleranceNotReached`, `warning.Curve.MovesMatchedByPlace`. The `curve.*` keys are shared with Project Curve.

## Translation of old files

An old `editCurve`:

| Old field | Old default | Old meaning | New |
|---|---|---|---|
| `curves` | — (empty: error `EditCurveNoInput`) | `CurveRef`s, in chain order or not | `inputs`, each translated by the table of [curve-features.md](curve-features.md) (Edge by `{faces, at}`, sketch entity, curve feature) |
| `method` | `count` | `count` or `tolerance` | `Count` or `Tolerance` |
| `degree` | 5 | rounded | `degree` |
| `count` | degree + 1 | rounded | `Count(count)` |
| `tolerance` | 0.01 | mm | `Tolerance(tolerance)` |
| `keepEnds` | true | | `hold_ends` |
| `keepTangents` | false | | `hold_tangents` |
| `keepCorners` | false | | `keep_corners` |
| `entries[].cv` | — | control point index | `share`: see below |
| `entries[].of` | the current count | the count when the entry was made | used for `share` |
| `entries[].frame` | `world` | `world` or `curve` | `frame` |
| `entries[].dx`, `dy`, `dz` | 0 | mm; expressions allowed | `offset`; a number as it is; an expression the translator cannot read as a number is unsupported |
| `entries[].ref` | none | `vertex` or `sketchPoint` | `to`, by the translator's `point` |
| `entries[].weight` | none (1) | 0 < w < 10⁶ | `weight` |
| `entries[].disabled` | false | | `active = !disabled` |
| `planar`, `plane` | false, null | flatten onto the plane | `flatten_onto: Some(plane)` when `planar`; `planar` without a plane was an old error (`EditCurveNoPlane`) and is unsupported |
| `visible`, `userHidden`, `name`, `num` | | display | hidden where invisible; not geometry |

**The share of an old entry.** The translator builds the base of the translated feature in the state before it, with the old parameters, and reads its shares. With `of` equal to the count (every entry of the corpus), the share is that of control point `cv`. With `of` different, the old app matched the entry at every regeneration (`map_index`): the Greville share of `cv` among `of` points over uniform clamped knots, matched to the nearest point of the current base. The translator writes that share, which reproduces the old match.

Where the old behaviour differs:

- **Corners not kept.** The old app refused an input whose joints turned by more than 0.5° (`EditCurveNotSmooth` with the angle) unless corners were kept, and fitted smoothly over smaller turns. Here the base always runs smoothly over a joint that is not kept, and the deviation shows it. An old file that built still builds; one the old app refused builds now.
- **Corners kept.** The old app kept as corners the joints that turned by more than 0.5°. Here a corner is a `Corner` joint by the kernel's rule, so a joint turning by less than 0.5° but visibly is kept here and was smoothed there (open point 2 of [project-curve.md](project-curve.md)).
- **Closed input.** The old base was clamped, its ends held on the one point where the chain closes, with a possible kink there. Here it is periodic and smooth there. The corpus has no closed Edit Curve (open point 2).
- **The fit.** The old app took 12 n sample places (at least 400, at most 6000) evenly in arc length, and 3 rounds of parameter correction. Here the places follow the spans of the base and the input, and the rounds stop when the deviation stops falling. The control points differ within the deviation of the fit, not more.
- **Limits.** Old degrees 2 to 9, here 2 to `MAX_NURBS_DEGREE`. Old at most 400 points, here `FIT_MAX_SPANS` + p. Old weights below 10⁶, here any positive weight. Every old value lies within the new limits.
- **Entries outside the curve** (`cv` ≥ the count): the old app skipped them with a warning (`EditCurveEntryOutside`). The translator drops them. With shares, a move cannot lie outside the curve.
- **References gone:** the old app skipped such an entry with a warning (`EditCurveRefMissing`). Here a reference that does not resolve fails the feature. The translator drops an entry whose `ref` does not resolve in the translated state, which reproduces the old result.
- **The curve frame.** The old start frame took the normal of the plane fitted to the control points, with its sense chosen by the world axes (towards +z, else +y, else +x); in space it took the principal normal at the start. Here B0 comes from `Plane::through_points` (Algorithm 5). The corpus has no entry in the curve frame. For any that appears, the translator checks the old frame from `located` against the new one and rewrites the offset in the new frame where they differ.
- **The moved part.** The old app turned world offsets by the part's motion (`st.motion`), which is the identity for a part at rest, as every file is.
- **Errors.** `EditCurveNoInput` → `NoInput`; `EditCurveInputMissing` → `Reference`; `EditCurveNotChain` → `NotOneChain`; `EditCurveDegree` → `DegreeOutOfRange`; `EditCurveTooFewPoints`, `EditCurveTooManyPoints` → `CountOutOfRange`; `EditCurveWeight` → `WeightNotPositive`; `EditCurveFitFailed` → `RebuildSingular` or `EditedCurveSingular`; the warnings `EditCurveToleranceNotReached` → `ToleranceNotReached`, `EditCurveRemapped` → `MovesMatchedByPlace`.

What the translator needs from the `located` block of an old `editCurve` (today there is none; the exporter must add it):

- for each input Edge, its Faces' points and normals, as for every Edge (`located.faces`);
- `located.curve`, from the old marker: `degree`, `count`, `knots`, `cvs` (the edited control points), `base` (before the moves), `weights`, `frames`, `deviation`, `edited`, `corners`, and per entry `applied`. The part test compares the translated control points with `cvs` (within the old deviation plus the new one), and the translator takes the old frames from `frames` (see above).

## Tests

Unit tests:

- **Rebuild, special cases against the general case:**
  - a straight input gives a straight base for every degree and count, within `FIT_ACCURACY`;
  - an input that is a B-spline of degree p with uniform knots and points evenly spaced in arc length gives itself back with the same degree and count;
  - a count of p + 1 without kept corners gives one Bézier span.
- **Count method:** a quarter circle with degree 3 and 4, 6 and 10 points; the deviation falls with the count.
- **Fewest points:** p(k + 1) + 1 for k kept corners; 4 for degree 2 with held tangents; a closed chain p + 1 and p · k; one below fails with `CountOutOfRange`, carrying both bounds.
- **Held ends:** the ends of the base equal those of the chain exactly. **Held tangents:** the end derivatives are parallel to the chain's within the angular resolution and point forward; a tangent forced backwards fails with `TangentNotHeld`.
- **Kept corners:** the base passes through each corner exactly, has a knot of multiplicity p there, and gives one piece per stretch; the same input without kept corners gives one piece and a larger deviation.
- **Tolerance method:** the deviation found lies within the tolerance; a tolerance at or below the linear resolution fails; a tolerance out of reach gives the warning and the closest fit.
- **Deviation both ways:** an input longer than the base at one end (ends not held) shows in the deviation from the input to the base.
- **Closed input:** periodic, C2 at the start, no joint there.
- **Degree 2:** 3 points give one piece; 5 points give 3 pieces with `Tangent` joints.
- **Moves:** same count gives the same point; count 8 to 9 gives the point nearest by share and the warning; two moves on one point add; a reference point moves its control point and the control point follows it; a curve-frame move on a planar base along the binormal leaves the plane by the offset; a weight of 2 makes the curve rational and pulls it to the point; a weight of 0 fails.
- **Flattening:** every control point lies on the plane; the curve lies on it within the linear resolution; a curve that runs along the plane's normal somewhere fails with `EditedCurveSingular`.
- **Frames:** on a planar base the binormal is the plane's normal at every control point; on a base in space the frames equal those of `ChainCarriage::turning_at_corners`.
- **Names:** one piece named as the feature; with a kept corner, two pieces keyed by the input curves at the corner; changing the count keeps the piece and point names.
- **Greville:** `KnotVector::greville` against the inline computation in `create.rs` it replaces.

Part tests (translated from the earlier application's corpus):

- `tests/real-parts/classa-edit-curve.fwpart`: the Edit Curve on an Edge, the plane normal to it at its start, the profile on it, and the sweep "Saddle shell". Volume, area and Face count against the old values; control points against `located.curve.cvs`.
- `tests/user-check/edit-curve-hook-swept-wide/edit-curve-hook-swept-wide.fwpart`: the Edit Curve on a sketch spline, the plane normal to it, the sweep.
- `tests/fixtures/fill-fillet-gap-195123.fwpart` and its knit and fill copies: the Edit Curve of degree 2 with 3 points, then the surface extrude of it. This needs Extrude of curves ([curve-features.md](curve-features.md), open point 3); until then, the test checks the curve only.


## Open points

1. **How a move names its control point (decision).** Recommended: by its share, as the kernel reported it (principle 3). One rule covers the same count, a changed count, changed corners and a changed degree, and a move cannot lie outside the curve. Alternative: index and count, as the old app stored them (`cv`, `of`). That needs a separate rule for a changed count, and an index outside the curve.
2. **Closed input (decision).** Recommended: a periodic base, smooth where the chain closes. The old app built a clamped base with a possible kink there. The corpus has no closed Edit Curve, so no old file changes.
3. **Corners not kept (decision).** Recommended: the base runs smoothly over them, with no angle threshold. The old app refused joints above 0.5° (a constant with no reason but the old app's choice). Alternative: refuse a `Corner` joint that is not kept, with its angle, by the kernel's rule.
4. **Degree 2 with more than 3 points.** Recommended: pieces, as principle 5 gives them. Alternative: refuse. A sweep along such a curve splits its Faces at every knot.
5. **The start frame of a base in space.** Recommended: the normal of `Plane::through_points` of the control points, for planar and spatial bases alike. The old app took the principal normal at the start of a spatial curve, and the sense of its plane normal from the world axes. Its result depended on the axes, which the kernel avoids. No old file uses it.
6. **Limits.** Recommended: the most points `FIT_MAX_SPANS` + p, no upper bound on weights, so that no constant comes from the old app alone. Alternative: the old 400 points and 10⁶.
7. **Warnings with kept corners.** With kept corners, a change of the input moves the knots, and with them the shares, so `MovesMatchedByPlace` appears on every such change until the user updates the moves. Recommended: keep the warning, as it says the truth; the page's update button clears it. Alternative: warn only when the count changes. That would hide a move that slid along the curve.
8. **The bound on the rounds of parameter correction.** The rounds stop when the deviation stops falling. The guard against an endless loop is a named constant, whose value the implementation measures and justifies in its comment.
9. **The chain errors of `State::curve_chain`.** They are `SubdFailure::NotAChain` and `NotOneChain` today, although `curve_chain` serves every tool that takes a chain of curves. Recommended: move them to `CurveFailure` and let the subdivision tools report them from there.

## Links to add

For the coordinator, in existing files:

- [space-curves.md](../space-curves.md), open points: link to this document.
- [meownurbs.md](../meownurbs.md), guides: an Edit Curve as a guide (see [curve-features.md](curve-features.md), principle 6).
- [sketch-spline.md](../sketch-spline.md): a link to this document as the place where a curve is shaped by control points outside a sketch.
- README.md, list of documents: this document.
