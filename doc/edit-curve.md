# Edit Curve: a curve rebuilt from curves and shaped by its control points

Status: signed off, built. Where the code deviates from the text below, the section [As built](#as-built) says how; the open points hold what was measured and how it was decided.

This document specifies Edit Curve. It takes picked curves (Edges, sketch curves, curve features) as one chain and rebuilds them as a clean B-spline of a chosen degree and number of control points, or with the fewest control points within a tolerance. The user then moves its control points, and may lay the result into a plane. The result is a construction curve, following the principle of curve features in [curve-features.md](curve-features.md). The rebuild of this document is also the optional rebuild of [project-curve.md](project-curve.md).

## Goal

1. **Compatibility.** Every `editCurve` of the earlier application builds its curve again, and what is built on it builds again. In the corpus that is 5 files with 3 distinct features:
   - `F42` of `fill-fillet-gap-195123`, `fill-ripples-on-strip-202022` and `knit-solid-over-a-sliver-below-a-micron`: an Edge, degree 2, 3 control points, the middle one moved 7 mm in y. A surface extrude of it follows.
   - `classa-edit-curve`: an Edge, degree 5, 8 control points, the second one moved 8 mm in y. A plane normal to it and a sweep along it follow.
   - `edit-curve-hook-swept-wide`: a spline of a 3D sketch, degree 5, 9 control points, the fifth one moved 10 mm in z. A plane normal to it and a sweep along it follow.

   All three are open, by count, without corners, held at their ends, with one move in the world frame whose `of` equals the count, without weights, references or flattening.
2. **The user's case.** A designer takes a run of Edges or a rough sketch curve and turns it into a fair curve with few control points. They then shape it by pulling control points, for a sweep path, a guide or a crown line.
3. **One rebuild.** The rebuild is one function with one definition. Edit Curve and Project Curve call it, and it builds on the kernel's least squares.

## Principle

### 1. The curve is a base rebuilt from its input, plus moves of its control points

The input curves join into one chain. The **base** is the B-spline the rebuild fits to that chain (principle 2). The **moves** displace control points of the base (principle 3). The optional **flattening** projects the control points onto a plane (principle 4). The result is held as its smooth pieces (principle 5). Nothing of the result is stored: the base is fitted anew from the input every time, and the moves are stored relative to it. When the input changes, the edit rides on the new base.

That is what sets the feature apart from a spline by control points of a sketch ([sketch-spline.md](sketch-spline.md)), whose control points are the user's own: here they follow another curve, and the user's edit is the difference.

### 2. The one rebuild

The rebuild fits B-spline data (a degree p, knots over [0, 1] and n control points) to a chain. The Greville abscissa of a control point over [0, 1] is its **share** of the curve.

- **Knots.** A kept corner (a `Corner` joint of the chain, by `ChainPiece::joint_with`, when corners are kept) is a knot of multiplicity p at its arc-length share. The remaining simple knots are spread over the stretches between kept corners in proportion to their lengths (largest remainder, the earlier stretch first on a tie), and evenly in arc length within each stretch. Without kept corners, the knots are uniform.
- **Held points.** The base passes through every kept corner, whose control point lies on it. With ends held, the first and last control points lie on the ends of the chain. With tangents held, the second and second-to-last control points lie on the end tangents of the chain: the end plus an unknown length along the tangent.
- **A kept corner separates.** A knot of multiplicity p with its control point held leaves nothing in common between the two sides: the fit is one independent fit per stretch, each clamped at its corners. The data stay one list of control points, so that a move names a control point by one index along the whole curve.
- **The base stands for the chain share by share.** The base at the parameter s stands for the point of the chain at the share s of its length. The first fit is the B-spline data with these knots and held points whose sum of the squared distances between the base at s and the chain at the share s is least, over places that lie evenly in arc length: the sum stands for the integral of the squared distance over the arc length. It is a linear least squares with one solution (`SplineData::least_squares`), every component of every residual counted. The parameter of the base is the share, which is what "the Greville abscissa of a control point is its share of the curve" means.
- **Places.** On every stretch, 4 (p + 1) places per span of the base it holds (`REBUILD_PLACES_PER_POINT` = 4 per control point of a span), evenly in arc length over the stretch, its two ends included (of a closed chain without kept corners, evenly around it). Nothing else: no places on the spans of the input curves and none at the starts of its pieces, so that a chain cut into more pieces is the same curve and gives the same base. p + 1 places determine a span; four times as many make the sum stand for the integral. A detail of the input finer than the places the fit does not see; the deviation shows it. Open point 3 has the measurement behind the number.
- **Parameter correction: a fixed number of rounds.** Each round moves the parameter of every place to its foot on the fit, within its stretch, from its parameter before, and fits again at the new parameters. Moving to the foot lengthens no distance between a place and the point of the base that stands for it, and the fit at fixed parameters is the least for them, so every round lowers the sum of the squared distances. There are `REBUILD_CORRECTIONS` = 3 rounds, not an iteration to an end: 3 is the number of the earlier application, so that the base of an old file is the base its moves were made on. The rounds do not carry the correction to its least: after the first round, which takes the largest gain, it approaches it by a constant factor per round, the control points drifting in step with the gain (open point 2 has the gain per round, the drift, and how far three rounds lie from thirty). No end rule and no budget: the rounds fail only where a fit is not regular, so that the feet of its places cannot be found.
- **The ends stay the ends.** The places at the ends of a stretch (the ends of an open chain, at the shares 0 and 1, and the kept corners) keep their parameters in every round, whether their control points are held or not. The correspondence maps the chain onto the whole base: a free end does not run where no place sees it.
- **Deviation.** The largest distance between the base and the chain, both ways, stretch by stretch: of every point of the base from the nearest piece of the chain, and of every point of the chain from the nearest piece of the base. It is measured once, on the base after its rounds, by the largest distance of two curves of the kernel (`max_distance_between`, extended to chains), which finds the maxima between its start values and not at the places.
- **Count or tolerance.** With a count, n is given. With a tolerance, the search starts at the fewest points, doubles the spans until the deviation is within the tolerance, then halves the interval between the last count above and the first within. It finds a count within the tolerance whose predecessor is not; that is the fewest where the deviation falls with the count, which it need not do (open point 2: a chain whose windings the spans do not resolve). If even the most points miss the tolerance, the base is the fit with the smallest deviation found, and a warning says so.
- **Closed chain.** The base is periodic: as smooth where the chain closes as at any of its simple knots, with no ends and no end tangents to hold. With kept corners it is a closed chain of clamped stretches, begun at the first kept corner after the start of the chain.

The fewest control points follow from the held points: one span per stretch, p(k + 1) + 1 points for k kept corners on an open chain; with tangents held, the two tangent points must be distinct points, so at least 4. A closed chain needs max(p · k, p + 1) points for k kept corners: one span per stretch, but never fewer than the p + 1 points of any B-spline data of degree p (without a kept corner, or with one, which then takes a simple knot more). The most is `FIT_MAX_SPANS` + p, the most spans of any fit of the kernel; no other bound is taken from the earlier application (it had 400 points and degree 9).

Over a joint that is not kept (a corner when corners are not kept), the base runs smoothly. It is an approximation like any other, and its deviation says how far it is from the corner. No angle decides whether an input may be rebuilt.

### 3. A move acts on the control point it was made on

A move names its control point by its **index** and the **count** of control points the base had when the move was made (`index`, `of`), and keeps the **share** of that control point then, as the kernel reported it.

- **The base has `of` control points:** the move acts on control point `index`.
- **The base has another number:** the move acts on the control point whose share is nearest to the kept share (on a closed base the distance runs around; of two equally near, the one with the lower index), and the feature warns (`Curve.MovesMatchedByPlace`).

The first row is decided by integers alone. While the count stays, a move acts on the same control point whatever happens to the input, the degree or the corners, and no share is compared for equality. A changed count is the one change after which "the i-th of n" names nothing, and then the place along the curve decides.

A move gives the new place of its control point:

- **without a reference point:** the current place of the control point plus the offset;
- **with a reference point** (a Vertex, a point of a sketch, a construction point, a point of a curve): that point plus the offset. The control point follows the reference point.

The offset is given in a **frame**: the world's axes, or the curve's frame at the control point (tangent, normal, binormal of the base at the point's share, see Algorithm). A move may also set the **weight** of its control point, which makes the curve rational.

Moves act in their order. Two moves on one control point both act, the later one on the place the earlier one gave. An inactive move does nothing but keeps its data. The held ends, tangents and corners are properties of the base: a move on a held point moves it, because the user asked for that.

### 4. Flattening projects the control points

With a plane, every control point (after the moves) is moved onto the plane along its normal. The image of a B-spline under an affine map is the B-spline of the images of its control points, with the same knots and weights. The flattened curve is therefore exactly the curve projected onto the plane.

### 5. The curve is held as its smooth pieces

The edited data (the knots of the base, the moved control points, the weights) are cut at every knot whose multiplicity is above p − 2, by the one cut of the kernel ([curve-features.md](curve-features.md), Algorithm). That covers every kept corner (multiplicity p), and, for degree 2, every inner knot (multiplicity 1 > 0: degree 2 with simple knots is C1). For degree 3 and above, the pieces are exactly the stretches between kept corners. Every piece is a NURBS of the kernel, C2, and the joints are those of [curve-features.md](curve-features.md), principle 2. The data are never one NURBS: the kernel has none with such knots.

### Table of cases

| Case | Result | Follows from |
|---|---|---|
| One input curve, degree ≥ 3, count given | one piece; the base has n points over uniform knots | 2, 5 |
| Input of several curves joining tangentially | one chain, one smooth base | 2 |
| Input with a corner, corners kept | knot of multiplicity p at the corner; control point on it; two pieces, joint `Corner` | 2, 5 |
| Input with a corner, corners not kept | one smooth base across it; the deviation shows the distance at the corner | 2 |
| Straight input | a base on its line | 2 |
| Planar input | a base in the plane | 2 |
| The same curve cut into more pieces | the same base | 2 |
| Ends not held | the ends of the chain stand for the ends of the base (their places keep the parameters 0 and 1); the distances at the ends lie within the deviation | 2 |
| A B-spline whose parameter is its share of the length, rebuilt with its degree and count | itself | 2 |
| A B-spline parametrised otherwise, rebuilt with its degree and count | not itself: the base is parametrised by the share; the deviation says how far it lies | 2 |
| Input curves that are not one chain, or branch | `Curve.NotOneChain`, `Curve.NotAChain` | Algorithm 1 |
| Closed input | periodic base; ends and tangents not held (nothing to hold) | 2 |
| Closed input with kept corners | a closed chain of clamped stretches, one piece per stretch | 2, 5 |
| Degree 2, 3 points | one Bézier span, one piece | 5 |
| Degree 2, more than 3 points | one piece per span, joints `Tangent` | 5 |
| Count below the fewest or above the most | `Curve.CountOutOfRange` with both bounds | 2 |
| Degree outside [2, `MAX_NURBS_DEGREE`] | `Curve.DegreeOutOfRange` | Contracts |
| Tolerance not above the linear resolution | `Curve.ToleranceBelowResolution` | Algorithm, tolerances |
| Tolerance not reached at the most points | the closest fit found; warning `Curve.ToleranceNotReached` | 2 |
| Held tangent whose length comes out not positive (the curve would leave its end backwards) | `Curve.TangentNotHeld` with the end | 2 |
| Move, the count as when it was made | acts on its control point | 3 |
| Move, the count changed | acts on the control point nearest by share; warning `Curve.MovesMatchedByPlace` | 3 |
| Move without reference, world frame | control point + offset | 3 |
| Move in the curve frame | control point + offset along tangent, normal, binormal | 3 |
| Move with a reference point | the point + offset; follows the point | 3 |
| Reference point gone | `Reference`, as every reference | 3 |
| Two moves on one control point | both act, in order | 3 |
| Weight not positive | `Curve.WeightNotPositive` with the move | 3 |
| A weight other than 1 | rational pieces, which the sweep takes by their higher derivatives from the quotient rule ([sweep.md](sweep.md), principle 6) | 3, [curve-features.md](curve-features.md), 6 |
| Inactive move | nothing | 3 |
| Moves or flattening fold the curve (a cusp, a vanishing derivative) | `Curve.EditedCurveSingular` with the place | Algorithm 8 |
| Flattening onto a plane | control points projected; exact | 4 |
| A joint of the result turns back | `Curve.TurnsBack` | [curve-features.md](curve-features.md), 2 |

## Feature definition

### Parameters

`EditCurveFeature`, `Feature::EditCurve`, named with a new feature token `Token::EditCurve` (the next free value when it is built):

| Field | Type | Meaning | Default of a new feature |
|---|---|---|---|
| `inputs` | `Vec<Reference>` of kinds Edge, EdgePiece, SketchEntity, SketchPiece, Curve | the curves, in any order and direction; they join into one chain | — (required) |
| `rebuild` | `Rebuild` | see below | |
| `moves` | `Vec<ControlMove>` | in order | empty |
| `flatten_onto` | `Option<PlaneChoice>` | the plane the control points are projected onto | None |

`Rebuild` (pm-geometric-algorithms, shared with Project Curve):

| Field | Type | Default |
|---|---|---|
| `degree` | `u32`, 2 to `MAX_NURBS_DEGREE` | 5 |
| `method` | `Count(u32)` or `Tolerance(f64)` | `Count(6)` (degree + 1: one span) |
| `hold_ends` | `bool` | true |
| `hold_tangents` | `bool` | false |
| `keep_corners` | `bool` | false |

The defaults are those of the earlier application, as is the tolerance a page offers for a new `Tolerance` method (0.01 mm; the UI's constant).

`ControlMove`:

| Field | Type | Meaning |
|---|---|---|
| `index` | `u32` | the control point the move was made on |
| `of` | `u32` | the number of control points the base had then |
| `share` | `f64` in [0, 1] | the share of that control point then, as the kernel reported it |
| `frame` | `World` or `Curve` | the axes of `offset` |
| `offset` | `Vec3` | in `World`: x, y, z; in `Curve`: along the tangent, the normal, the binormal |
| `to` | `Option<Reference>` of `PointChoice::KINDS` (Vertex, SketchPoint, Point, CurvePoint) | the point the control point is placed at, plus `offset` |
| `weight` | `Option<f64>` | the weight of the control point |
| `active` | `bool` | whether it acts |

Invariant of `ControlMove`: `index` < `of`; `share` in [0, 1]; the offset finite. Established by `ControlMove::new` (`assert!`) and by the reader of a file, which refuses a move that breaks it. The weight is checked when the feature regenerates.

Lengths are finished numbers; expressions in the page's fields are evaluated by the UI, as for every feature.

### References

`inputs` resolve with `Need::Many`; `to` with `Need::One`; `flatten_onto` to one plane. An Edit Curve may take another Edit Curve or a Project Curve as input. It cannot take itself, because the feature resolves references in the state before it.

### Naming

- **The curve:** the feature's name.
- **A piece:** after the curve, with a `Piece` link keyed by `Evidence::Around` of what bounds its ends ([curve-features.md](curve-features.md), principle 4). At a kept corner, that is the two input curves meeting there; at an end of the curve, the input curve there. Pieces between knots of a degree 2 base have no named bounds and are ranked. A curve of one piece is named as the feature. That is the case for the classa and the hook curves of the corpus, and for `F42` (degree 2 with 3 points).
- **The points:** Start, End, and joints named by the pieces around them.

### Regeneration: what happens to the edits when the sources change

| Change | Base | Moves |
|---|---|---|
| An input curve moves or changes shape; the count as before | fitted anew, the same number of control points | act on the same control points; their offsets are added to the new base: the edit rides on the input |
| The degree or the kept corners change; the count as before | new knots, the same number of control points | act on the same control points by their index |
| The count changes (the user's, or the one a tolerance finds) | new count | act on the nearest points by share; warning. The page offers to update the moves to the points they now act on (their `index`, `of` and `share` from the report) |
| The input becomes closed or open | periodic or clamped base | by the count, as above |
| A reference point moves | — | its control point follows it |
| An input or a reference point is gone | — | the feature fails with `Reference` |

### Suppression, rollback

Those of every curve feature ([curve-features.md](curve-features.md)).

## Algorithm

1. **Chain.** `State::curve_chain(inputs)`: one chain, run along its first input curve (`BoundaryCurve::chains`), with each curve's tolerance. Its failures are `Curve.NotAChain` and `Curve.NotOneChain`.
2. **Joints.** `ChainPiece::joint_with` at every joint, with the sum of the tolerances of the two curves. A `Reversal` is `Curve.TurnsBack`. With `keep_corners`, the `Corner` joints are kept. `Within` is `Tangent`.
3. **Checks.** Degree, count against the fewest and the most points, tolerance against the linear resolution, weights.
4. **Base.** The rebuild of principle 2, as an operation on the chain in the lowest crate that has what it needs: `GeometricAlgorithmsChain::rebuilt(&self, kept: &[usize], rebuild: &Rebuild) -> Result<Rebuilt, RebuildError>` in pm-geometric-algorithms, the extension of `CurveChain` (pm-geometry has no foot points). `kept` are the joints of step 2 to keep. It is built from:
   - the sample places on the chain (`MeasuredChain::place_at_share`);
   - the knot rule;
   - the least squares of pm-geometry (`fit.rs`), extended to a fixed layout with held points;
   - the foot points of the rounds (`foot_near`);
   - the largest distance between two chains for the deviation (`curve_distance.rs`).

   The least squares of `fit.rs` already writes each control point as an affine combination of the free ones (`Affine`). That covers held ends and held corner points. A held tangent needs an unknown that is a length along a given direction: that couples the coordinates, so the normal equations are solved for all coordinates at once, still banded when the unknowns are ordered along the curve. `Rebuilt` holds the data (degree, knots, control points), the kept corners as indices of control points, the deviation, whether the tolerance was reached, and the shares. The shares are the Greville abscissae of the raw knots, by one function of pm-geometry beside the cut of the data, which also replaces the inline computation in `create.rs`.
5. **Frames.** For moves in the curve frame: the frames of the base at the shares of their points. The base data are cut into their pieces (principle 5) and joined as a `CurveChain`. At the start, the tangent T0 and the binormal B0. B0 is the normal of the plane through the base's control points (`Plane::through_points` with the linear resolution: the plane through the first control point, the one farthest from it and the one farthest from their line), which is the curve's own plane where it is planar; where the control points span no plane (a straight base) it is any perpendicular of T0 (`Vec3::any_perpendicular`). It is made perpendicular to T0. The frame is carried along the pieces by `ChainCarriage::turning_at_corners`, which does not turn about the tangent and turns at a kept corner by the rotation taking one tangent into the other. At a joint, the frame is that of the piece starting there; at the end, that of the last piece. The base has no weights, so the carriage has its derivatives in closed form.
6. **Moves.** Per move its control point by principle 3, then each move in order: place, weight.
7. **Flattening.** The control points projected onto the plane.
8. **Pieces.** The cut of the edited data. Each piece is made by `Nurbs::new` (rational where any of its weights is not 1), whose regularity check (`NurbsError::Singular`) is `Curve.EditedCurveSingular` with the place.
9. **Entry.** `CurveEntry::new` with the names above; a `Reversal` between pieces is `Curve.TurnsBack`.
10. **Report** for the page: the base's and the edited control points, the weights, the shares, the frames, for each move the control point it acts on and whether it was matched by place, the deviation of the base, the largest deviation of the edited curve from the input, that deviation at places along the curve (for the colours), the kept corners, the count.

Tolerances by kind:

- **Joining the input:** the sum of the tolerances of two ends (`BoundaryCurve::chains`).
- **Corners:** `joint_with` with the sum of the tolerances of the two curves.
- **Tolerance method:** `compare_with_tolerance(deviation, tolerance, LINEAR_RESOLUTION)`. `Less` and `Within` are reached, because the measurement cannot tell them apart; `Greater` is not. A tolerance must lie above the linear resolution (`compare_with_tolerance(tolerance, LINEAR_RESOLUTION, FIT_ACCURACY)`, `Greater` only): a deviation below it cannot be told from zero.
- **The rounds:** none; their number is fixed. A place at an end of its stretch is one by construction (the first and the last of the stretch), not by a comparison.
- **Deviation:** the largest distance of two curves (`max_distance_between`), whose extremes are refined to the target of its root searches.
- **Held tangent length:** `classify(length, LINEAR_RESOLUTION)`. `Greater` holds the tangent. `Less` and `Within` are `Curve.TangentNotHeld`: a control point within the linear resolution of the end gives no tangent.
- **The count of a move:** integers.
- **The nearest share:** the distances of two shares from the kept one by `compare_parameters`. `Within` takes the lower index.
- **Weights:** checked by `KnotVector::check_weights` (positive), the one check of the kernel's invariant of weights; the feature reports its failure as `Curve.WeightNotPositive` with the move. No second test of its own.
- **Flattening:** exact (an affine map of the control points).
- **Planarity of the base for its frame:** `Plane::through_points` with the linear resolution.

## Contracts

`GeometricAlgorithmsChain::rebuilt(kept, rebuild)`:

- **Preconditions** (violated = bug, `assert!`; the feature checks them first and fails with the codes below): a degree in [2, `MAX_NURBS_DEGREE`]; a count between the fewest and the most; a tolerance above the linear resolution; `kept` ascending joints of the chain.
- **Postconditions:** data with the knots of principle 2; with ends held the first and last control points on the ends of the chain exactly, with corners kept the control point of each on it exactly; the deviation measured both ways.
- **Errors:** `RebuildError::Singular` (the normal equations of the first fit, `SolveError::Singular`), `RebuildError::TangentNotHeld { end }`, `RebuildError::NotConverged` (a length or a foot point of the chain does not converge, `SolveError::NotConverged`; a fit is not regular, so that its feet cannot be found).
- **Cost:** below.

Errors of the feature (`FeatureError::Curve(CurveFailure)`, code `Curve.<Variant>`):

| Code | Data | When |
|---|---|---|
| `Curve.NoInput` | — | `inputs` is empty |
| `Curve.NotAChain`, `Curve.NotOneChain` | the curves at the branch point; the first curve of each chain | the input does not join into one chain |
| `Curve.DegreeOutOfRange` | degree, 2, `MAX_NURBS_DEGREE` | |
| `Curve.CountOutOfRange` | count, the fewest, the most | |
| `Curve.ToleranceBelowResolution` | tolerance | |
| `Curve.TangentNotHeld` | which end (0 start, 1 end) | a held tangent comes out not positive |
| `Curve.RebuildFailed` | — | the rebuild's `Singular` or `NotConverged`; the sample rule makes the first a guard, not an expected case |
| `Curve.WeightNotPositive` | the index of the move | |
| `Curve.EditedCurveSingular` | position | the moved or flattened curve is not regular |
| `Curve.TurnsBack` | position | |

Warnings (variants of `FeatureWarning`, coded `Curve.<What>` as `Sweep.SelfIntersecting` is): `Curve.ToleranceNotReached { deviation, tolerance, count }`; `Curve.MovesMatchedByPlace { moves, count }`.

## Costs

- **One least squares:** O(m · (p + 1)²) for the rows of m sample places and the normal equations within their band, O(n · (p + 1)²) for the decomposition, O(n · (p + 1)) per solve. m is 4 (p + 1) times the spans of the base.
- **One fit:** the places (a parameter by arc length each), the first least squares, then `REBUILD_CORRECTIONS` rounds of one foot point per place and one least squares. The deviation once: O(spans · `DISTANCE_SAMPLES`) projections each way, each onto the pieces of the stretch whose boxes come within the nearest distance found.
- **Count method:** one fit. **Tolerance method:** about 2 log₂(n) fits (doubling, then halving).
- **Frames:** one `ChainCarriage` over the base's pieces, one evaluation per control point.
- **Moves:** O(moves) with the count unchanged, O(moves · n) to match shares otherwise.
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
| Moves | one row per move: the control point (the one it acts on, from the report), Frame, x / along, y / normal, z / binormal, Reference point, Weight, Active, remove | table | `editCurve.move.point`, `editCurve.move.frame`, `editCurve.move.frame.world`, `editCurve.move.frame.curve`, `editCurve.move.x`, `editCurve.move.y`, `editCurve.move.z`, `editCurve.move.along`, `editCurve.move.normal`, `editCurve.move.binormal`, `editCurve.move.to`, `editCurve.move.toHint`, `editCurve.move.weight`, `editCurve.move.active`, `editCurve.move.remove` |
| Moves | Update moves to their points (shown with `MovesMatchedByPlace`) | button: writes the reported index, count and share into the moves | `editCurve.updateMoves` |
| Flatten | Flatten onto a plane, Plane | toggle, picked plane or planar Face | `editCurve.flatten`, `editCurve.flattenPlane`, `editCurve.flattenHint` |
| Result | control points, corners, deviation of the rebuild, deviation of the edited curve | read-only | `curve.count`, `curve.corners`, `editCurve.rebuildDeviation`, `editCurve.editedDeviation` |

Section titles: `editCurve.inputSection`, `editCurve.rebuildSection`, `editCurve.movesSection`, `editCurve.flattenSection`, `curve.resultSection`.

**Control-point handles.** The viewer draws the edited control points and the control polygon from the report, and the base faintly. A handle on a control point shows the three axes of its frame (from the report). Dragging an axis changes that component of the move's offset by the length under the cursor along the axis. This is the screen computation every drag handle of the viewer does, rounded to the display precision of lengths. Dragging the point drags in the plane of the two axes nearest the view plane. A drag on a point without a move appends a move with that point's reported index, count and share. The page shows each move's row highlighted with its handle. The preview runs on every drag step (`Preview`), and the kernel answers with the report.

**Display.** The edited curve coloured by its deviation from the input (from the report), and its curvature comb on request. The comb takes construction curves too (today: Edges, parameter lines, sketch entities).

**Selection filters.** Inputs take `'curve'`, Edges and sketch entities; Reference point takes Vertices, sketch points, construction points and `'curvePoint'`; Plane takes planes and planar Faces.

**i18n:** the keys above in `en.ts` and `de.ts`; `token.EditCurve`; `tip.editCurve`; `error.Curve.NoInput`, `error.Curve.NotAChain`, `error.Curve.NotOneChain`, `error.Curve.DegreeOutOfRange`, `error.Curve.CountOutOfRange`, `error.Curve.ToleranceBelowResolution`, `error.Curve.TangentNotHeld`, `error.Curve.RebuildFailed`, `error.Curve.WeightNotPositive`, `error.Curve.EditedCurveSingular`; `warning.Curve.ToleranceNotReached`, `warning.Curve.MovesMatchedByPlace`. The `curve.*` keys are shared with Project Curve.

## As built

What the code does where it differs from the text above, or where the text leaves it open:

- **Where it lives.** The rebuild is `GeometricAlgorithmsChain::rebuilt` (pm-geometric-algorithms, `rebuild.rs`), a method of the existing extension of `CurveChain` that also carries the spines, not of a new trait `GeometricAlgorithmsCurveChain`. It fits by `SplineData::least_squares` (pm-geometry, `fit.rs`): a `ControlLaying` per control point says whether it is free, held at a point, or a held point plus an unknown length along a direction, and the per-coordinate solve of the kernel's other fits is the case without lengths. `SplineData` (`spline_data.rs`) holds data with any knots, periodic or clamped, evaluates them on their raw knots and cuts them into the kernel's C2 pieces (`SplineData::chain`); `greville_abscissae` there gives the shares and replaces the inline computations of the sketch spline and of `create.rs`. The feature is `EditCurveFeature` (pm-features, `edit_curve.rs`), named by `Token::EditCurve` = 106.
- **The report** is `EditCurveReport` (`EditCurveFeature::report`), sent as `EditCurveView` in `CurvePreviewView::edit`; Project Curve's count and deviation are `CurvePreviewView::fit`. The regeneration hands the report out with the curve (`CurveEntry::edit`), and the api reads it from the curve in the state of the preview: a preview step of an Edit Curve costs one rebuild. The trace counts rebuilds (`Counter::Rebuilds`); a test holds the regeneration to one and the preview to none beside it. Until 2026-12-10 the api asked the feature for its report through `Feature::edit_curve_report`, which regenerated it a second time.
- **The page** has the sections and keys of the table above. A move's row shows the control point it acts on from the report, its axes, three offsets labelled x, y, z or along, normal, binormal by its axes, the reference point, the weight (1 where none is set), whether it is active, and a button that removes it. The result rows are those of every curve feature (pieces, corners, length, closed) plus the count, `editCurve.rebuildDeviation` and `editCurve.editedDeviation`. The control point under the pointer, by its knob or its manipulator in the 3D view or by the rows of a move acting on it on the page, is the hovered one of the UI (`UiState.hoverControlPoint`): its knob and those rows light up together.
- **The handles** are drawn over the 3D view from the report (`modes/control-points.ts`): the base polygon dashed, the edited polygon, a knob per edited control point, and the edited curve as segments between the places of the report, each tinted by its deviation between the colours of the deviation analysis (none to the largest). The control point last pressed carries the arrows and squares of the manipulator of the 3D view (`modes/manipulator.ts`, which the SubD mode and the assembly use), in the axes of the move acting on it, those of the world without one: an arrow changes that component of the offset, a square the two of its plane, by the travel of the pointer the manipulator measures on the screen. Dragging a knob moves its point in the plane of the two axes whose millimetre shows longest on the screen, by the same measure. A component lands on the steps of a length, as every drag of a mark does; the components a drag does not move stay as they are. A drag of a point without an active move appends a move with the point's reported index, count and share. An axis seen end on and a plane seen edge on give no handle.
- **The comb** is the Evaluate comb on a selected curve: `Evaluate` with `Comb` now takes construction curves (`Located::Curve`), along their pieces. The page has no toggle of its own.
- **Driven numbers** are `Degree`, `ControlPoints` or `Tolerance` (by the method), `MoveOffset(move, axis)` for every move and `MoveWeight(move)` where a weight is set ([variables.md](variables.md)); the file keeps them as `drivers` of the feature.
- **Translation.** An entry in the frame of the curve is unsupported: the files have no `located` block with the old frames to compare. An expression at `cv`, `of` or `weight` is unsupported; the degree, the count, the tolerance and the offsets take expressions as driven numbers.
- **Part tests** are not added: the corpus files have no `located` block for an Edit Curve yet, so the translated control points cannot be compared with the old ones. The three tests listed under Tests wait for the exporter.
- **Tests.** "An input that is a B-spline of degree p … gives itself back" is built in the form that follows from principle 2: the base at s stands for the chain at the share s of its length, and the parameter of a B-spline input need not be its share. A B-spline whose parameter is its share (a straight one, its control points at their Greville abscissae along a line) gives itself back within `FIT_ACCURACY`, for degrees 2, 3 and 5. A curved one (a cubic span, the wave of 8 cubic points) comes closer to itself through the rounds than its first fit, and its deviation says how far it stays (the wave: 3.02·10⁻² mm, against 3.66·10⁻² for the first fit). "The deviation falls with the count" is built on the quarter circle, where it does; on other inputs it need not (open point 2).
- **Walkthrough.** The rebuild has no walkthrough yet. The runner of the walkthroughs and the generator know their two catalogs (blend, intersection) by name, each with branches of its own; a third catalog is a third branch in both, so it waits for a runner that takes catalogs by one interface.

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
| `entries[].cv` | — | control point index | `index` |
| `entries[].of` | the current count | the count when the entry was made | `of`; absent: the count of the translated base. `share`: see below |
| `entries[].frame` | `world` | `world` or `curve` | `frame` |
| `entries[].dx`, `dy`, `dz` | 0 | mm; expressions allowed | `offset`; a number as it is; an expression the translator cannot read as a number is unsupported |
| `entries[].ref` | none | `vertex` or `sketchPoint` | `to`, by the translator's `point` |
| `entries[].weight` | none (1) | 0 < w < 10⁶ | `weight` |
| `entries[].disabled` | false | | `active = !disabled` |
| `planar`, `plane` | false, null | flatten onto the plane | `flatten_onto: Some(plane)` when `planar`; `planar` without a plane was an old error (`EditCurveNoPlane`) and is unsupported |
| `visible`, `userHidden`, `name`, `num` | | display | hidden where invisible; not geometry |

**The share of an old entry.** With `of` absent or equal to the count (every entry of the corpus), the old app acted on control point `cv`, as the new rule does; the translator regenerates the feature without its moves and writes the share the report gives control point `cv`. With `of` different, the old app matched the entry at every regeneration (`map_index`): the Greville share of `cv` among `of` points over uniform clamped knots, matched to the nearest point of the current base. The translator writes that share, and the new rule, whose count differs too, matches by it as the old one did.

Where the old behaviour differs:

- **Corners not kept.** The old app refused an input whose joints turned by more than 0.5° (`EditCurveNotSmooth` with the angle) unless corners were kept, and fitted smoothly over smaller turns. Here the base always runs smoothly over a joint that is not kept, and the deviation shows it. An old file that built still builds; one the old app refused builds now.
- **Corners kept.** The old app kept as corners the joints that turned by more than 0.5°. Here a corner is a `Corner` joint by the kernel's rule, so a joint turning by less than 0.5° but more than the kernel can tell from none is kept here and was smoothed there. No Edit Curve of the corpus keeps corners.
- **Closed input.** The old base was clamped, its ends held on the one point where the chain closes, with a possible kink there. Here it is periodic and smooth there: a closed curve has no ends. The corpus has no closed Edit Curve.
- **The fit.** The old app took 12 n sample places (at least 400, at most 6000) evenly in arc length over the whole chain, the kept corners among them, and 3 rounds of parameter correction; where the ends were not held, their places moved to their feet too. Here the places are 4 (p + 1) per span, evenly in arc length over each stretch, with the same 3 rounds; the places at the ends of the chain keep their parameters whether the ends are held or not. The control points differ by what the places change (open point 3), within the deviation of the fit; where the ends are free, by what the ends change.
- **Limits.** Old degrees 2 to 9, here 2 to `MAX_NURBS_DEGREE`. Old at most 400 points, here `FIT_MAX_SPANS` + p. Old weights below 10⁶, here any positive weight. Every old value lies within the new limits.
- **Entries outside the curve** (`cv` ≥ the count, `of` absent or equal to it): the old app skipped them with a warning (`EditCurveEntryOutside`). The translator drops them: a move's index lies below its count.
- **References gone:** the old app skipped such an entry with a warning (`EditCurveRefMissing`). Here a reference that does not resolve fails the feature. The translator drops an entry whose `ref` does not resolve in the translated state, which reproduces the old result.
- **The curve frame.** The old start frame took the normal of the plane fitted to the control points, with its sense chosen by the world axes (towards +z, else +y, else +x); in space it took the principal normal at the start. Here B0 comes from `Plane::through_points` (Algorithm 5) for planar and spatial bases alike, and depends on the curve alone, not on the axes of the world. The corpus has no entry in the curve frame. For any that appears, the translator checks the old frame from `located` against the new one and rewrites the offset in the new frame where they differ.
- **The moved part.** The old app turned world offsets by the part's motion (`st.motion`), which is the identity for a part at rest, as every file is.
- **Errors.** `EditCurveNoInput` → `NoInput`; `EditCurveInputMissing` → `Reference`; `EditCurveNotChain` → `NotOneChain`; `EditCurveDegree` → `DegreeOutOfRange`; `EditCurveTooFewPoints`, `EditCurveTooManyPoints` → `CountOutOfRange`; `EditCurveWeight` → `WeightNotPositive`; `EditCurveFitFailed` → `RebuildFailed` or `EditedCurveSingular`; the warnings `EditCurveToleranceNotReached` → `ToleranceNotReached`, `EditCurveRemapped` → `MovesMatchedByPlace`.

What the translator needs from the `located` block of an old `editCurve` (today there is none; the exporter must add it):

- for each input Edge, its Faces' points and normals, as for every Edge (`located.faces`);
- `located.curve`, from the old marker: `degree`, `count`, `knots`, `cvs` (the edited control points), `base` (before the moves), `weights`, `frames`, `deviation`, `edited`, `corners`, and per entry `applied`. The part test compares the translated control points with `cvs` (within the old deviation plus the new one), and the translator takes the old frames from `frames` (see above).

## Tests

Unit tests:

- **Rebuild, special cases against the general case:**
  - a straight input gives a straight base for every degree and count, within `FIT_ACCURACY`;
  - an input that is a B-spline of degree p with uniform knots gives itself back with the same degree and count, within `FIT_ACCURACY`;
  - a planar input gives a base in its plane, for every degree;
  - the same curve as one piece and cut into many pieces gives the same base within the linear resolution;
  - with ends not held, the distances at the ends lie within the deviation of the fit;
  - a count of p + 1 without kept corners gives one Bézier span;
  - a chain with a kept corner gives the control points of its two stretches rebuilt alone, each with its ends held.
- **Count method:** a quarter circle with degree 3 and 4, 6 and 10 points; the deviation falls with the count. With a tolerance: the count found lies within it, the one before it does not.
- **Fewest points:** p(k + 1) + 1 for k kept corners; 4 for degree 2 with held tangents; a closed chain p + 1 and p · k; one below fails with `CountOutOfRange`, carrying both bounds.
- **Held ends:** the ends of the base equal those of the chain exactly. **Held tangents:** the end derivatives are parallel to the chain's within the angular resolution and point forward; a tangent forced backwards fails with `TangentNotHeld`.
- **Kept corners:** the base passes through each corner exactly, has a knot of multiplicity p there, and gives one piece per stretch; the same input without kept corners gives one piece and a larger deviation.
- **Tolerance method:** the deviation found lies within the tolerance; a tolerance at or below the linear resolution fails; a tolerance out of reach gives the warning and the closest fit.
- **Rounds:** each lowers the sum of the squared distances between the places and the points of the base that stand for them; the places at the ends of the stretches keep their parameters.
- **Deviation both ways:** an input longer than the base at one end (ends not held) shows in the deviation from the input to the base.
- **Closed input:** periodic; for degree 3 and above C2 at the start and no joint there.
- **Degree 2:** 3 points give one piece; 5 points give 3 pieces with `Tangent` joints.
- **Moves:** the same count gives the same point after the input changed shape, the degree changed and corners were kept; count 8 to 9 gives the point nearest by share and the warning, and a tie the lower index; two moves on one point add; a reference point moves its control point and the control point follows it; a curve-frame move on a planar base along the binormal leaves the plane by the offset; a weight of 2 makes the curve rational and pulls it to the point; a weight of 0 fails.
- **Flattening:** every control point lies on the plane; the curve lies on it within the linear resolution; a curve that runs along the plane's normal somewhere fails with `EditedCurveSingular`.
- **Frames:** on a planar base the binormal is the plane's normal at every control point; on a base in space the frames equal those of `ChainCarriage::turning_at_corners`; on a straight base the frame is defined.
- **Names:** one piece named as the feature; with a kept corner, two pieces keyed by the input curves at the corner; changing the count keeps the piece and point names.
- **Shares:** the Greville abscissae of raw knots against the inline computation in `create.rs` they replace.
- **File:** a move with `index` not below `of` is refused.

Part tests (translated from the earlier application's corpus):

- `tests/real-parts/classa-edit-curve.fwpart`: the Edit Curve on an Edge, the plane normal to it at its start, the profile on it, and the sweep "Saddle shell". Volume (261668.133015 mm³ in the old `expected.json`), area and Face count against the old values; control points against `located.curve.cvs`.
- `tests/user-check/edit-curve-hook-swept-wide/edit-curve-hook-swept-wide.fwpart`: the Edit Curve on a spline of a 3D sketch, the plane normal to it, the sweep.
- `tests/fixtures/fill-fillet-gap-195123.fwpart` and the two other files with `F42`: the Edit Curve of degree 2 with 3 points, then the surface extrude of it (its sheet `F44`: area 3669.576 mm², rim 242.537 mm in the old `expected.json`). This needs Extrude of curves in space ([curve-features.md](curve-features.md), open point 1); until then, the test checks the curve only.

## Open points

Measured when it was built:

1. **The sweep along the curves of the corpus.** The corpus files cannot be translated yet (no `located` block), so curves of their shapes were rebuilt, edited as the files edit them and swept. The crown line of `classa-edit-curve` (degree 5, 8 points, the second moved 8 mm): the tangents of the base span a cone of 11°, those of the edited curve 29°; the sweep takes it in 0.45 to 0.72 s. `F42` (degree 2, 3 points, the middle one moved 7 mm): 40.2° and 47.9°; taken in about 1 ms. The hook of `edit-curve-hook-swept-wide` (degree 5, 9 points over a spline that turns back): the base does not follow the hook (deviation 1.35 mm), its tangents span 180° and its end tangent is turned by 97.3° from its start; the sweep refuses it with `UnsupportedPath` in 4 to 10 ms. That part needs the sweep along a path whose tangents span a right angle or more ([sweep.md](sweep.md)); whether the old base of the hook deviated as far is not known without its `located` block.
2. **The parameter correction: three rounds. Decided.** The text before this decision ended the rounds with the first that gained no more than `FIT_ACCURACY` of the largest deviation. The rounds converge linearly, and the rule compared a quantity they do not lower: a round that raised the largest deviation ended them early, a slow gain kept them going (on a quarter circle of radius 20 by cubics, count: rounds, deviation in mm: 4: 52, 1.16·10⁻³; 5: 1282, 6.5·10⁻⁴; 6: 41, 1.8·10⁻³; 8: 2, 3.2·10⁻⁴; on the chain of 40 arcs winding back and forth, up to 1725 rounds per fit and 2 to 4 s per tolerance search).

   **The orthogonal fit carried to convergence is not the base.** The first decision replaced the rounds by Gauss–Newton steps on the control points and the parameters of the places together, carried until no parameter moved by more than its resolution: the fit with the least sum of the squared distances from the places to the base. Built and measured on 85 inputs (the quarter circle by 4 to 12 cubic points, the wave and the planar wave of degrees 2 to 5, the 40 arcs, the hook, the span of degree 11, free ends), it did not converge on 22. Two findings stand behind that. First, the sum is taken one way, from the places to the base, and what of the base no place sees costs nothing: one parabola span over the wave ran out along its chord into a doubled line, 8.5·10³ mm off (2.4·10⁴ mm over the planar wave), the hook with held tangents 204.6 mm, the wave with free ends 20.4 mm; the rounds before had the same blindness at free ends (true distances of 0.108 and 2.90 mm, reported as 1.46·10⁻³ and 1.4·10⁻²). Second, the sum has a valley along the curve: the steps slide the base along itself while the sum barely falls (on the span of degree 11, control points moving about 1.8 mm per round for about 5 % of the sum), the step was halved in every round, and where the iteration stops is a property of its end rule, not of the input. A base that depends on how far a slide is carried is not what a rebuild is; it is not to be built again.

   **Decided:** the base stands for the chain share by share (principle 2), its parameters corrected by a fixed number of rounds, `REBUILD_CORRECTIONS` = 3, the number of the earlier application, so that the base of an old file is the base its moves were made on. The places at the ends of the stretches keep their parameters, so that the chain stands for the whole base and a free end does not run off (the first finding).

   **Measured on the built rebuild** (release build). S is the sum of the squared distances between the places and the points of the base that stand for them, in mm², with the gain of the round and the drift, the largest move of a control point in the round, in mm (S / gain / drift):

   | Round | Quarter circle, 4 cubic points | Quarter circle, 8 cubic points | Span of degree 11, 12 points |
   |---|---|---|---|
   | 0 (first fit) | 2.20·10⁻² | 2.29·10⁻⁶ | 8.36·10⁻⁶ |
   | 1 | 1.61·10⁻² / 5.86·10⁻³ / 5.0·10⁻² | 2.19·10⁻⁶ / 1.06·10⁻⁷ / 5.5·10⁻⁵ | 4.86·10⁻⁶ / 3.49·10⁻⁶ / 0.26 |
   | 2 | 1.29·10⁻² / 3.19·10⁻³ / 4.5·10⁻² | 2.17·10⁻⁶ / 1.80·10⁻⁸ / 5.2·10⁻⁵ | 3.42·10⁻⁶ / 1.45·10⁻⁶ / 0.20 |
   | 3 | 1.04·10⁻² / 2.55·10⁻³ / 4.0·10⁻² | 2.15·10⁻⁶ / 1.59·10⁻⁸ / 4.9·10⁻⁵ | 2.42·10⁻⁶ / 9.94·10⁻⁷ / 0.17 |
   | 6 | 5.37·10⁻³ / 1.32·10⁻³ / 2.9·10⁻² | 2.12·10⁻⁶ / 1.10·10⁻⁸ / 4.1·10⁻⁵ | 8.86·10⁻⁷ / 3.46·10⁻⁷ / 9.9·10⁻² |
   | 12 | 1.45·10⁻³ / 3.52·10⁻⁴ / 1.5·10⁻² | 2.07·10⁻⁶ / 5.29·10⁻⁹ / 2.8·10⁻⁵ | 1.64·10⁻⁷ / 4.21·10⁻⁸ / 3.5·10⁻² |
   | 30 | 4.17·10⁻⁵ / 6.87·10⁻⁶ / 2.1·10⁻³ | 2.04·10⁻⁶ / 6.13·10⁻¹⁰ / 9.9·10⁻⁶ | 6.14·10⁻⁸ / 2.06·10⁻¹⁰ / 1.8·10⁻³ |

   The first round takes the largest gain, from 4.6 % of the sum (the quarter circle by 8 points, whose first fit lies close already) to 53 % (the wave by its own 8 cubic points). After it the correction converges linearly, each gain 0.69 to 0.89 times the one before (the 40 arcs by 45 cubic points at the slow end), and the control points drift in step with the gain: there is no phase in which the sum has stopped falling and the control points slide on. Three rounds are therefore not where the correction has given what it has; they are the base of the earlier application. How far that base lies from the first fit and from thirty rounds (deviations and the largest distance between control points, in mm):

   | Input | Deviation: first fit | 3 rounds | 30 rounds | Control points, 3 rounds against the first fit | Against 30 rounds |
   |---|---|---|---|---|---|
   | Quarter circle, 4 cubic points | 4.89·10⁻² | 3.50·10⁻² | 2.68·10⁻³ | 0.136 | 0.329 |
   | Quarter circle, 8 cubic points | 2.874·10⁻⁴ | 2.895·10⁻⁴ | 2.995·10⁻⁴ | 1.6·10⁻⁴ | 6.3·10⁻⁴ |
   | Wave, its own 8 cubic points | 3.66·10⁻² | 3.02·10⁻² | 2.10·10⁻² | 7.5·10⁻² | 0.252 |
   | Wave, 9 points of degree 5 | 3.25·10⁻² | 2.84·10⁻² | 2.50·10⁻² | 0.210 | 0.712 |
   | 40 arcs, 45 cubic points | 0.456 | 0.384 | 5.73·10⁻² | 0.438 | 1.120 |
   | Span of degree 11, 12 points | 7.21·10⁻⁴ | 4.92·10⁻⁴ | 1.14·10⁻⁴ | 0.618 | 0.867 |

   Where the first fit lies close to the chain, the rounds lower the sum and raise the deviation slightly; where it lies far (one cubic span over a quarter circle, the 40 arcs), three rounds leave the deviation 13 and 6.7 times that after thirty.

   **The count.** The tolerance search finds a count within the tolerance whose predecessor is not. The deviation need not fall with the count: on the 40 arcs by cubics, 8: 0.587, 16: 0.611, 30: 0.688, 45: 0.384, 60: 7.67·10⁻² mm; on the planar wave of degree 5, 6: 2.95·10⁻², 7: 3.73·10⁻² mm. On the quarter circle it falls, from 4 to 12 points: 3.50·10⁻², 6.66·10⁻³, 2.21·10⁻³, 8.04·10⁻⁴, 2.90·10⁻⁴, 1.46·10⁻⁴, 7.65·10⁻⁵, 4.51·10⁻⁵, 2.80·10⁻⁵ mm; the tolerance 10⁻⁴ gives 10 points (7.65·10⁻⁵ mm) in 1.6 ms. Times (release build): a fit of the 40 arcs 0.9 to 8.8 ms (8 to 90 points), the tolerance search 191 ms for 10⁻² (176 points) and 858 ms for 10⁻³ (553 points); a fit of the waves 0.6 to 6.8 ms (degrees 2 to 5, 3 to 11 points), the search 120 ms for 10⁻³ (24 points) and 272 ms for 10⁻⁴ (43 points); the span of degree 11, 2.8 ms.
3. **The deviation and the places. Decided.** The deviation measured at the places, as the text had it before, could lie below the true one by more than the factor of the kernel's fits (one cubic span over a quarter circle: 1.16·10⁻³ against a true 1.99·10⁻³ mm). Decided and built: the deviation is the largest distance both ways, measured once on the finished base by the largest distance of two chains (`max_distance_between_chains`, the largest distance between curves of the kernel with a chain on either side); the places serve the fit alone. On the 83 rebuilds of the measurement above (the quarter circle, the 40 arcs, the wave and the planar wave of degrees 2 to 5, the hook, the span of degree 11, free ends), it agrees with a dense sampling both ways (4000 points of the base, 400 per piece of the chain) within 0.1 % (0.9991 to 1.0000 of it).

   **The largest distance between two curves** missed a maximum where the distance fell at both ends of a gap between its start values and was higher at its end than at its start: it had risen between them (on a fit of the quarter circle, 2.37·10⁻³ mm in a gap whose ends had 4.9·10⁻⁵ and 1.58·10⁻³). That is a defect of the shared function, fixed where it lives by one rule: a gap holds a maximum not only where the slope turns from rising to falling, but wherever its values contradict its slopes (falling at its start and higher at its end, or rising at its start and lower at its end); there the maximum is sought in the gap (`Extremum::maximize`). The tests of all callers stay green. The new search is reached in the tests of the curve intersection, the flattening, the blends, the sweeps, the surface sketch, Project Curve and the part tests (about 1900 times over the tests of the kernel, 690 of them in the part tests), not in the tests of the analysis. One part test moves a counter beyond its tolerance: `bugs/cylinder-on-a-block-whose-rim-round-passes-under-it-r60`, Fillet 2, Projections 685 → 1272 (with CurveEvaluations 40,508 → 42,273 and NewtonSolves 10,804 → 11,391), its Body the same; the snapshot is approved. The other 941 part and SSI tests stay within their tolerance. In the matrix of curves lying on curves, 5 of 34 cells ask 7 to 26 % more projections (the circle on a NURBS curve over a part 639 → 765; the helix on a cylinder against a NURBS curve 2146 → 2305, 1210 → 1349, 1212 → 1376 and over a part 976 → 1229), their verdicts the same.

   **The places.** p + 1 places determine a span; the question is how many make the sum stand for the integral. Measured by how far the base moves (the largest distance between the two bases at the same parameter) when the places are doubled, against its deviation, or against the linear resolution where the deviation is finer; the worst over 295 rebuilds of five inputs (the quarter and the half circle of radius 20, the wave, the span of degree 11, the hook), degrees 2 to 11, one, two and four spans, tangents held or not:

   | Degree | p + 1 per span | 12 per span | 4 (p + 1) per span | 96 per span |
   |---|---|---|---|---|
   | 2 | 0.36 | 0.005 | 0.005 | < 0.001 |
   | 3 | 0.36 | 0.017 | 0.009 | < 0.001 |
   | 4 | 0.61 | 0.058 | 0.014 | 0.001 |
   | 5 | 2.3 | 0.16 | 0.017 | 0.001 |
   | 6 | 2.0 | 0.30 | 0.023 | 0.005 |
   | 7 | 5.3 | 1.1 | 0.062 | 0.008 |
   | 8 | 5.2 | 0.91 | 0.11 | 0.016 |
   | 9 | 16 | 6.7 | 0.16 | 0.025 |
   | 10 | 8.2 | 6.3 | 0.17 | 0.035 |
   | 11 | 30 | 30 | 0.14 | 0.053 |

   The need grows with the degree, worst on a lone span (p + 1 points) of a high degree, where evenly spaced places on one polynomial are worst conditioned. A fixed number per span either fails the high degrees (12: the base of a lone span of degree 11 moves by 30 times its deviation) or costs the low ones for nothing. The number is therefore per control point of a span: 4 (p + 1) per span (`REBUILD_PLACES_PER_POINT` = 4), under a fifth of the deviation at every degree and under a fortieth up to degree 6 (the corpus has degrees 2 and 5). Against 12 per span, the tolerance searches above take 4 % (the 40 arcs, 10⁻³) to 24 % (the wave, 10⁻³) longer, and the span of degree 11 2.8 instead of 1.5 ms, its deviation 4.92·10⁻⁴ instead of 6.05·10⁻³ mm.
