# Project Curve: a curve projected onto Faces

Status: draft, not signed off.

This document specifies Project Curve: a curve of a sketch, or a curve feature, projected along a direction onto Faces of the part. The result is a construction curve, following the principle of curve features in [curve-features.md](curve-features.md). [edit-curve.md](edit-curve.md) specifies the rebuild that Project Curve can apply to its result. The Surface Sketch, which lays a sketch onto Faces by flattening them rather than by projecting, is in [surface-sketch.md](../surface-sketch.md). That document names "the Projected Curve, a feature of its own" as the way to project a planar sketch along a direction.

## Goal

1. **Compatibility.** Every `projectCurve` of the earlier application builds its curve again, and the sweeps and planes built on it build again. In the corpus that is 3 distinct features: `classa-project-curve` (a spline onto a cylindrical top), `sweep-over-a-corner-of-its-path` and the 23 probe variants of `p16-groove-over-ridge` (a line over the two planes of a roof ridge). All three take the sketch whole, name their Faces and have degree 3 and tolerance 0.001.
2. **The user's case.** A designer draws the course of a groove, a bead or a parting line in a plane and lays it onto the curved Faces of the part. The curve then serves as the path of a sweep, as a guide, or as the curve a plane stands normal to.
3. **Exact.** By default, the curve is the exact intersection of the Faces with the projection, without an approximation the user did not ask for.

## Principle

### 1. The projected curve is the part of the Faces that projects onto the source

Let d be the unit direction of the projection and P the plane of the source, normal to d. π is the projection along d onto P, and h(x) = (x − o) · d is the height of a point over P. The **source** C is a chain of curves; its image in P is C′ = π(C). The **projected curve** is the set of points x of the chosen Faces with π(x) on C′ and h(x) in the range of the sense: any height (Both), h ≥ 0 (Along), h ≤ 0 (Against).

That set is the intersection of the Faces with the extrusion of C′ along d. The projected curve exists where that set is one chain in the sense of [curve-features.md](curve-features.md), principle 2: one connected set of curves, without a point where more than two of them meet, open or closed. Everything below follows from this definition:

- A Face crossing the extrusion contributes the curve where they cross.
- A Face containing d (a wall parallel to the projection) contributes the segment above the point where its trace in P crosses C′. That segment is part of the set, and the curve runs up or down the wall.
- A Face lying on the extrusion over a region contributes a region, not a curve: no projected curve.
- Faces the projection meets twice (the top and the bottom of a solid), or a hole on the way, give more than one connected set: no projected curve.

### 2. It is computed by the arrangement, not stamped

The set is the set of cut curves of two participants of the arrangement (the `arrangement` module of pm-operations, phases 1 to 4): a sheet that is the extrusion of C′, and the chosen Faces. The arrangement finds every incidence once. An Edge of a Face crossing the sheet is decided once, on the Edge (phase 2), so the pieces on the two Faces of that Edge end at one group of points. No second intersection machine is written for the projection. The World is not changed: phase 5 (stamping) is not run.

### 3. The pieces join where they share a group

Two pieces join where they end at one group of the arrangement. That group is the one decision about the point, made for both. A group where more than two ends meet is a branch. Pieces that join into more than one chain give no projected curve.

**Direction and start.** The source parameter s(x) of a point is the parameter, along the source chain, of its image π(x). Points are ordered by s, and, where s is equal (on a wall parallel to d), by h. The curve starts at its first point in that order: for an open curve, the first of its two ends; for a closed curve, its first point. From there it runs in the direction in which s grows, or, where s stays, in which h grows. A curve over the source in the ordinary case therefore runs as its source runs.

### 4. Exact, or rebuilt by the one rebuild

The pieces are what the arrangement gives: exact where the intersection has an exact curve (a line, a circle or an ellipse on planes, cylinders and cones), otherwise the intersection curve of the kernel within its tolerance.

On request, the curve is rebuilt by the rebuild of [edit-curve.md](edit-curve.md) (principle 2), with its ends held and its corners kept: one B-spline per run between corners, within a tolerance the user gives. A translated old file always asks for it, because the earlier application always rebuilt (see Translation).

### Table of cases

| Case | Result | Follows from |
|---|---|---|
| Source crosses one Face transversally | one piece, the cut curve; open or closed as it runs | 1, 3 |
| Source crosses several Faces in a row (across Edges) | one piece per Face, joined at the groups on the Edges; joints `Tangent` where the Faces join smoothly, `Corner` at a crease | 1, 2, 3 |
| Source runs past the Faces at one or both ends | an open curve over the part of the source that projects onto the Faces | 1 |
| Source closed, its projection fully on the Faces | closed curve | 1, 3 |
| Source closed, its projection partly off the Faces | open curve | 1 |
| Source with a corner (two sketch lines) | the projections of the two lines join at the group where the sheet's Edge between them crosses the Face; joint `Corner` | 2, 3 |
| Projection meets the Faces twice along d (front and back of a solid, a Face folding over itself along d) | `Curve.ProjectionSeveral` with the count and a loose end, unless the two runs are connected over Faces containing d (see the next row) | 1, 3 |
| Projection over a closed set of Faces around the source (top, walls and bottom of a box, all chosen) | one closed curve around them, run from its first point in (s, h) | 1, 3 |
| A wall parallel to d crossed by C′ | a segment of the curve up or down the wall, joined to the pieces on the Faces above and below it | 1 |
| The source has a hole or a gap between chosen Faces in its way | `Curve.ProjectionSeveral` | 1, 3 |
| A Face lies on the extrusion over a region (a wall whose trace runs along C′) | `Curve.FaceOnProjection` with the Face and the source piece | 1 |
| A Face touches the extrusion at a point only | no piece there: a point is not a curve | 1 |
| A Face is tangent to the extrusion along a curve (a cylinder grazing a plane of the sheet) | that curve is a piece (the arrangement's tangential piece) | 1, 2 |
| Pieces meet at a point from more than two sides (C′ crosses itself, Faces of two Bodies cross on the way) | `Curve.ProjectionBranches` with the Faces and the point | 3 |
| No piece at all | `Curve.ProjectionMisses` | 1 |
| Sense Along or Against, Faces only on the other side | `Curve.ProjectionMisses` | 1 |
| Sense Along, a Face crossing P | the curve ends on P (the edge of the sheet at h = 0) | 1 |
| The source lies in no plane and no direction is chosen | `Curve.ProjectionNoDirection` | Algorithm 2 |
| The source has a tangent along d (its image in P has a cusp) | `Curve.SourceAlongDirection` with the point | Algorithm 3 |
| C′ crosses itself or lies on itself (a Helix along its axis) | the sheet fails as the extrude of curves fails for a profile that crosses itself | Algorithm 5 |
| Source of a Surface Sketch, a 3D sketch or a curve in space, with a chosen direction | flattened onto the chosen plane, as any source | 1 |
| A joint of the result turns back on itself | `Curve.TurnsBack` | [curve-features.md](curve-features.md), 2 |
| Rebuild on | one B-spline per run between corners, within the tolerance; a warning where the tolerance is not reached | 4 |

## Feature definition

### Parameters

`ProjectCurveFeature`, `Feature::ProjectCurve`, named with a new feature token `Token::ProjectCurve`:

| Field | Type | Meaning | Default of a new feature |
|---|---|---|---|
| `source` | `Vec<Reference>` of kinds SketchEntity, Curve | the curves to project; they join into one chain (`State::curve_chain`) | — (required) |
| `along` | `Option<Reference>` of kinds Plane, Face (planar) | P and its normal d. None: the plane of the source (the sketch's plane for sketch entities; the plane all pieces of a curve lie in) | None |
| `faces` | `FaceScope`: `Every` or `Chosen(Vec<Reference>)` of kind Face | the Faces projected onto; `Every` is every Face of every Body of the state | `Chosen`, picked |
| `sense` | `Both`, `Along`, `Against` | which heights over P count | `Both` |
| `rebuild` | `Option<Rebuild>` | the rebuild of [edit-curve.md](edit-curve.md) applied to the result, with ends held and corners kept; its degree and tolerance | None (exact) |

`Rebuild` is the type Edit Curve uses (degree, method, held ends, held tangents, kept corners). Project Curve sets the method to `Tolerance`, keeps the ends and corners, and holds no tangents. The page shows only the degree and the tolerance. One type, so that the rebuild of both features is one function with one definition.

The sense of d is that of the plane: the normal of the sketch's frame, of the chosen plane or planar Face, or of the plane the kernel finds for a curve (`Curve::plane`). The preview shows it as an arrow, and the user turns Along into Against where it points the wrong way.

### References

`source` resolves with `Need::Many` to sketch entities and curves. `along` resolves to one plane. `faces` resolves with `Need::Many` to Faces. A reference that does not resolve fails the feature with `Reference`, as everywhere.

### Naming

- **The curve:** the feature's name.
- **A piece:** after the curve, with a `Piece` link keyed by `Evidence::Around` of what it lies on and what bounds it ([curve-features.md](curve-features.md), principle 4). It lies on the Face and the source piece. An end is bounded by one of these: the Edge or Vertex of the Face where the piece leaves it; the point of the source where the source piece ends (a sketch point, a point of a curve); the start or end of the source. Pieces with equal keys (a Face crossed twice by one source piece, between the same Edges) are ranked along the curve.
- **The points:** Start, End, and joints named by the pieces around them.

### Regeneration

The curve is recomputed from the state before the feature every time. When the sketch changes, the curve follows. When the Faces change, `Chosen` Faces resolve by their names as every reference does, and `Every` takes the Faces of the state as they are. No user edit is stored on the projection. A user who edits control points does so in an Edit Curve on top of it.

### Suppression, rollback

Those of every curve feature ([curve-features.md](curve-features.md)).

## Algorithm

1. **Source.** `State::curve_chain(source)`: one chain of curves in space, with the name of each piece (sketch entities placed by their sketch, curves as their chains). Errors: those of `curve_chain` (not one chain, branches).
2. **Plane and direction.** P is the chosen plane, or the plane of the sketch for sketch entities of a planar sketch. Otherwise it is the plane all pieces lie in: `Curve::plane(LINEAR_RESOLUTION)` gives each piece `In(plane)` or `Straight`, the `In` planes are one plane, and the straight pieces lie in it. A source in no plane, or one of straight pieces on one line, has no P: `Curve.ProjectionNoDirection`. d is the normal of P.
3. **Flattening.** Each piece is moved onto P along d: `Curve::projected_along(d, P)`, exact for lines, conics and NURBS. A curve without an exact image (a curve on a surface, the Helix) is fitted first (`GeometricAlgorithmsCurve::fitted`) and its fit moved. A piece whose tangent lies along d somewhere (`CurveEval::tangent_along(d, t0, t1)`) has an image with a cusp or a stop: `Curve.SourceAlongDirection` with the point. A planar source in P is its own image.
4. **Heights.** [h0, h1] is the extent of the boxes of the chosen Faces along d over P (`extent_along`), grown on both sides by the largest local tolerance (`MAX_LOCAL_TOL`). No Face then meets the end Edges of the sheet within any tolerance, and the length beyond does not change the result. With `Along` it is cut to h ≥ 0, with `Against` to h ≤ 0. Empty: `Curve.ProjectionMisses`.
Steps 5 to 8 are one new public operation of pm-operations, `OperationsWorld::projection(profile, direction, heights, faces) -> Result<Projection, ProjectionError>`. The arrangement's types stay private to their crate, the World is changed and restored inside the operation only, and `ProjectionError` is the error enum of the operation's layer, which the feature maps onto the codes under Contracts.

5. **Sheet.** The image C′ extruded along d over [h0, h1], by the operation that extrudes curves into sheets (`OperationsWorld::extrude` of a profile of curves, the one `swept_curve_sheets` uses). One Face per piece of C′, named after the source piece. Its errors (a profile that crosses itself) are the feature's. The sheet is built in the World of the regeneration and removed after step 6, so the state after the feature has the World it had before.
6. **Arrangement.** `Participants::new` with two participants: the sheet's Faces (embedded, `Imprint::EdgesOnly`) and the chosen Faces (`Imprint::EdgesOnly`, embedded where they belong to one Body, not embedded otherwise). No continued Faces, `Neighbours::Intersected`. `Table::build` runs phases 1 to 4. A failed intersection is `Curve.ProjectionFailed` with the two Faces.
7. **Pieces.** Every `CutPiece` between a sheet Face and a chosen Face, `Placement::Inside` in both, transversal or tangential. A `Touch` gives no piece. `CoincidentFaces` of a sheet Face and a chosen Face is `Curve.FaceOnProjection`.
8. **Chains.** The pieces are joined at their end groups (`CutPiece::ends`, `Table::group_of_event`). A group with more than two ends is `Curve.ProjectionBranches`. No piece is `Curve.ProjectionMisses`. More than one chain is `Curve.ProjectionSeveral` with the count and the first loose end.
9. **Order.** s and h of every end and joint. Both are known without a projection: the sheet Face a piece lies on is an extrusion, whose parameters are the parameter of the profile (s, mapped into the source chain) and the height (h), and the piece's pcurve on it gives them at every point. The start and the direction follow from principle 3.
10. **Joints.** `ChainPiece::joint_with` at every joint, with the tolerance of its group. A `Reversal` is `Curve.TurnsBack`.
11. **Rebuild** (if asked): the rebuild of [edit-curve.md](edit-curve.md) on the chain. Its pieces are the runs between kept corners, named by principle 4 of [curve-features.md](curve-features.md): after the curve, keyed by the exact pieces that meet at their ends.
12. **Entry.** `CurveEntry::new` with the names of principle 4. The report for the page is: the number of pieces, the corners, the length (`MeasuredChain`), closed or not, and, rebuilt, the number of control points and the deviation.

Tolerances by kind:

- **Plane of the source:** `Curve::plane` with the linear resolution, the accuracy of solved sketches.
- **Tangent along d:** `tangent_along`, which halves the range of a piece while its tangent cone contains d or −d, down to the parameter resolution; a place it finds is a tangent along d. A source that comes close to d without reaching it has a regular image, which the sheet's own checks then judge.
- **Points:** the groups of the arrangement, each with its tolerance (the sum of the tolerances of what meets there, at most `MAX_LOCAL_TOL`). Two ends are one point exactly when they are one group; there is no second test.
- **Order:** s by `compare_parameters`. `Within` goes on to h, compared by `compare_with_tolerance` with the tolerance of the groups. `Within` on both means one group, which cannot be two ends of one open chain, because they would have joined.
- **Joints:** `joint_with` with the group's tolerance; `Within` is `Tangent`.

## Contracts

Errors (`FeatureError::Curve(CurveFailure)`, code `Curve.<Variant>`):

| Code | Data | When |
|---|---|---|
| `Curve.ProjectionNoDirection` | the source pieces | no plane for the source and none chosen |
| `Curve.SourceAlongDirection` | the source piece; position | a tangent of the source along d |
| `Curve.ProjectionMisses` | — | no piece; or no height in the sense |
| `Curve.ProjectionSeveral` | the first Face of each chain; the count; position of the first loose end | the pieces make more than one chain |
| `Curve.ProjectionBranches` | the Faces at the point; position | more than two pieces meet at a point |
| `Curve.FaceOnProjection` | the Face, the source piece | a Face lies on the extrusion over a region |
| `Curve.ProjectionFailed` | the two Faces | an intersection of the arrangement failed |
| `Curve.TurnsBack` | position | a joint turns back |
| `Operation.<...>` | as the extrude of curves reports | the sheet cannot be built |
| rebuild errors | see [edit-curve.md](edit-curve.md) | the rebuild fails |

Warnings: `Curve.ToleranceNotReached { deviation, tolerance, count }` when the rebuild stops at its most control points above the tolerance.

`ErrorView` carries one position. `ProjectionSeveral` gives the first loose end; the earlier application marked up to 24 (open point 4).

## Costs

- **Sheet:** one Face per source piece, built and removed: O(pieces). Allocations of a small Body.
- **Arrangement:** phase 1 O(N log N) over the objects of the sheet and the chosen Faces; one intersection per pair whose boxes meet, and each sheet Face meets only the Faces under its own strip. With `Every` on a part of F Faces, the boxes keep it to the Faces under the sheet, not all F. This is the cost of the Boolean's table for the same pair of participants, and nothing is stamped.
- **Chains and order:** O(pieces log pieces).
- **Rebuild:** that of [edit-curve.md](edit-curve.md).
- **Result:** a chain of as many pieces as Faces crossed, a few to some tens in a realistic part.

## UI

The feature module `project-curve-feature.tsx` (pattern: `helix-feature.tsx`), registered in the feature registry.

**Page:**

| Section | Field | Kind | Key |
|---|---|---|---|
| Source | Curves | picked: sketch entities, curves | `projectCurve.source`, `projectCurve.sourceHint` |
| Direction | Plane | picked, optional: plane, planar Face; empty shows "Plane of the source" | `projectCurve.along`, `projectCurve.alongHint`, `projectCurve.alongDefault` |
| Direction | Sense | choice: Both, Along, Against, with the flip button turning Along into Against | `projectCurve.sense`, `projectCurve.sense.both`, `projectCurve.sense.along`, `projectCurve.sense.against` |
| Faces | All Faces | toggle; off: picked Faces | `projectCurve.allFaces`, `projectCurve.faces`, `projectCurve.facesHint` |
| Rebuild | Rebuild | toggle | `projectCurve.rebuild` |
| Rebuild | Degree | integer, 2 to the kernel's highest degree | `curve.degree` (shared with Edit Curve) |
| Rebuild | Tolerance | length | `curve.tolerance` (shared) |
| Result | pieces, corners, length, closed, control points, deviation | read-only, from the report | `curve.pieces`, `curve.corners`, `curve.length`, `curve.closed`, `curve.count`, `curve.deviation` |

Section titles: `projectCurve.sourceSection`, `projectCurve.directionSection`, `projectCurve.facesSection`, `projectCurve.rebuildSection`, `curve.resultSection`.

**Selection filters:** Source takes `'curve'` and sketch entities; Plane takes planes and planar Faces; Faces takes Faces.

**Preview:** the curve of the preview state, the direction as an arrow at the source (from the kernel's report: a point and d), and on `ProjectionSeveral` or `ProjectionBranches` the marker at the error's position.

**i18n:** the keys above in `en.ts` and `de.ts`; `token.ProjectCurve`; `tip.projectCurve`; `error.Curve.ProjectionNoDirection`, `error.Curve.SourceAlongDirection`, `error.Curve.ProjectionMisses`, `error.Curve.ProjectionSeveral`, `error.Curve.ProjectionBranches`, `error.Curve.FaceOnProjection`, `error.Curve.ProjectionFailed`, `error.Curve.TurnsBack`; `warning.Curve.ToleranceNotReached`.

## Translation of old files

An old `projectCurve`:

| Old field | Old default | Old meaning | New |
|---|---|---|---|
| `sketch` | — | every chain of the sketch (its curves that are not construction) | `source`: the translated curves of the sketch, as the translator takes them for a profile (`curves(&sketch, None)`) |
| `curve` | — | a curve feature (`id`), projected into its plane exactly | `source`: `Curve` of the translated feature. A `curve` naming the feature itself is an old error and stays one. |
| `plane` | the curve's own plane | the plane whose normal it is projected along | `along`: the translated plane (`plane_choice`) |
| `faces` | none: every Face of the solid and the sheets | Face names | absent or empty: `Every`. Otherwise `Chosen`: each name located by `located.faces` (its points and normals), as the translator locates Faces for other features |
| `direction` | `both` | `both`, `forward`, `reverse` | `Both`, `Along`, `Against` |
| `degree` | 3 | the degree of the rebuild | `rebuild: Some { degree, Tolerance(tolerance), ends held, corners kept, no tangents }` |
| `tolerance` | 0.001 | the tolerance of the rebuild | as above |
| `visible`, `userHidden`, `name`, `num` | | display | hidden where invisible; not geometry |

Where the old behaviour differs:

- **Always rebuilt.** The old curve was always one NURBS (`curve_edit::rebuild` with `Method::Tolerance`, ends held, corners kept as knots of multiplicity p). The translator therefore always sets `rebuild`. The topology built on the curve (one sweep Face per profile edge and run between corners) then matches the old one; exact pieces would split the sweep at every Face crossed.
- **Corners.** The old app kept a joint as a corner where its tangents turned by more than 0.5° (`CORNER_ANGLE`) and fitted smoothly over smaller turns. The kernel keeps a corner by its joint rule (angle times length of the shorter piece against the tolerance). In the `p16-groove-over-ridge` probes, a ridge below 0.5° was smoothed by the old app and is a corner here, so the sweep along it gets a mitre and more Faces. The probes cover such ridges; their expected counts will differ (open point 2).
- **Several runs** were already an error in the old app (`ProjectCurveSeveral`, with the loose ends). The old app joined ends within `JOIN_TOL` = 0.001 mm; the arrangement joins them by its groups. An old curve whose pieces joined only within 0.001 mm but not within the groups' tolerances would fail here. None is known in the corpus.
- **The sheet's length.** The old sheet reached |hi − lo| + the distance of the box centre from the frame origin + 10 mm on each side. Here it is the extent of the chosen Faces' boxes. Both reach beyond every Face; the result is the same.
- **3D sketch.** The old UI refused a 3D sketch as a source. Here a 3D sketch's curves in a plane, or any with a chosen plane, are taken. Old files have none.
- **Errors.** `ProjectCurveNoFaces` and `ProjectCurveMisses` become `ProjectionMisses`; `ProjectCurvePlane` becomes `ProjectionNoDirection`; `ProjectCurveSeveral` becomes `ProjectionSeveral`; `EditCurveDegree` becomes the rebuild's degree error; `MissingReference` becomes `Reference`; the warning `ProjectCurveTolerance` becomes `ToleranceNotReached`. The translator does not reproduce errors. An old feature that failed fails here by the new rule.

What the translator needs from the `located` block of an old `projectCurve` (today there is none; the exporter must add it):

- `located.faces` for every name in `faces`: points and normals per Face, as for every feature that names Faces.
- `located.curve`: the old curve as points along it (e.g. 16 per span of the old NURBS), `closed`, `length`, and the old marker's `count`, `corners` and `deviation`. The part test compares the translated curve with them.

## Tests

Unit tests (pm-features, with small parts built in the test):

- A line projected onto a planar Face at an angle gives the exact line, and its length is that of the line over the Face.
- A circle projected onto a cylinder whose axis is normal to d gives one closed piece, and every sample lies on both the cylinder and the circle's extrusion.
- A line over a roof ridge (two planes) gives two line pieces with a `Corner` joint at the ridge, named by the Faces and the Edge between them.
- A line over two Faces of one cylinder split by an Edge gives two pieces with a `Tangent` joint (two sources, C2 across).
- A line across a solid with `Every` and `Both` (front and back) gives `ProjectionSeveral` with 2. The same with `Along` from above the solid gives `ProjectionSeveral` too, because both Faces lie ahead. Chosen top Face only gives one piece.
- A line across a top Face with a hole gives `ProjectionSeveral` with 2 and a loose end at the hole.
- A step (top, wall parallel to d, lower top) gives three pieces, the middle one a segment of length equal to the step's height.
- A box with all Faces chosen and a line through it gives one closed curve, started at the first point in (s, h).
- A wall whose trace runs along a sketch line gives `FaceOnProjection`.
- `Along` with every Face behind P gives `ProjectionMisses`.
- A curve feature in space with a chosen plane is flattened; a Helix projected along its axis fails as a profile that lies on itself.
- A source with a tangent along d gives `SourceAlongDirection` at that point.
- Direction: a line drawn right to left gives a curve that starts on the right (s), and the special case of one Face against the general case of several in a row gives the same start.
- Rebuild on: a projection over two Faces with a smooth join gives one B-spline within the tolerance; over a ridge it gives two, one per run.
- Naming: moving the sketch line within the same Faces keeps every piece's and point's name; adding a Face crossing in the middle renames only the pieces around it.

Part tests (translated from the earlier application's corpus):

- `tests/real-parts/classa-project-curve.fwpart`: the groove (sweep cut along the projected spline), its volume, area and Face count against the old `located` values; the curve against `located.curve`.
- `tests/fixtures/sweep-over-a-corner-of-its-path.fwpart`: the sheet swept along a projection over a ridge; the mitre at the corner.
- The `p16-groove-over-ridge` probes, with the expected difference at ridges below 0.5° written down per probe (open point 2).


## Open points

1. **Rebuild in Project Curve (decision).** Recommended: the optional `rebuild` inside Project Curve, with the shared `Rebuild` type and function. One old feature stays one new feature with the same name in the tree, and the page keeps degree and tolerance. Alternative: Project Curve is always exact, and the translator emits a Project Curve plus an Edit Curve without moves. That is purer, but the tree gains a feature per old projection, and downstream references move to the Edit Curve.
2. **The 0.5° corners of old files (decision).** Recommended: the kernel's joint rule, no 0.5° threshold. A turn the kernel can see is a corner, and smoothing over it is an approximation the user did not ask for. The probes below 0.5° then build a mitre where the old app built a smooth bend. Alternative: carry `CORNER_ANGLE` into `Rebuild` for translated files. That is a constant justified only by the old app.
3. **Default Faces of a new feature.** Recommended: `Chosen`, picked, with All Faces as a toggle. `Every` stays in the definition for old files and for the toggle. A projection onto a solid with `Every` and `Both` always meets the front and the back, so the old default fails on every solid unless the sense is one-sided.
4. **Several positions in an error.** `ErrorView` has one position. Recommended: keep one (the first loose end); the preview marks it. Extending `ErrorView` with several positions is a protocol change for one error.
5. **Tangential pieces.** Recommended: a tangential cut piece is part of the curve (principle 1). A Face grazing the extrusion is ill-conditioned, and the arrangement may report a touch or a short piece there depending on the Face.
6. **Sources of other kinds.** Edges and pieces (Edge, EdgePiece, SketchPiece) would follow from the same rule (`State::curve_chain` takes them). Recommended: add them when asked; the old app took sketches and curve features only.

## Links to add

For the coordinator, in existing files:

- [surface-sketch.md](../surface-sketch.md), at "It is the Projected Curve, a feature of its own (later)": link to this document.
- [space-curves.md](../space-curves.md), open points: link to this document.
- README.md, list of documents: this document.
