# Project Curve: a curve projected onto Faces

Status: signed off, built, with the rebuild that Edit Curve shares ([edit-curve.md](edit-curve.md)). Where the code deviates from the text below, the section [As built](#as-built) says how.

This document specifies Project Curve: a curve of a sketch, or a curve feature, projected along a direction onto Faces of the part. The result is a construction curve, following the principle of curve features in [curve-features.md](curve-features.md). [edit-curve.md](edit-curve.md) specifies the rebuild that Project Curve can apply to its result. The Surface Sketch, which lays a sketch onto Faces by flattening them rather than by projecting, is in [surface-sketch.md](surface-sketch.md). That document names "the Projected Curve, a feature of its own" as the way to project a planar sketch along a direction, and as the way a source that does not lie on the Faces gets into a Surface Sketch (its section 10).

## Goal

1. **Compatibility.** Every `projectCurve` of the earlier application builds its curve again, and the sweeps and planes built on it build again. In the corpus that is 5 files with 3 distinct features: `classa-project-curve` (a spline onto a cylindrical top, a groove swept along it), `sweep-over-a-corner-of-its-path` with its two copies under `probe-parts/findings` and the probe `p16-groove-over-ridge` (a line over the two planes of a roof ridge that turn by 60° against each other, a tube or a groove swept along it). All take a sketch whole, name their Faces, have no plane, no direction, degree 3 and tolerance 0.001 mm, and each is the path of a sweep and the curve of a plane normal to it at its start.
2. **The user's case.** A designer draws the course of a groove, a bead or a parting line in a plane and lays it onto the curved Faces of the part. The curve then serves as the path of a sweep, as a guide, as the curve a plane stands normal to, or as a curve of a Surface Sketch on those Faces.
3. **Exact.** By default the curve is the intersection of the Faces with the projection as the kernel holds every intersection, without an approximation the user did not ask for.

## Principle

### 1. The projected curve is the part of the Faces that projects onto the source, on the side that faces it

Let d be the unit direction of the projection and P the plane of the source, normal to d. π is the projection along d onto P, and h(x) = (x − o) · d is the height of a point over P. The **source** C is a chain of curves; its image in P is C′ = π(C). The **projection** is the set of points x of the chosen Faces with π(x) on C′ and h(x) in the range of the sense: any height (Both), h ≥ 0 (Along), h ≤ 0 (Against).

That set is the intersection of the Faces with the extrusion of C′ along d over those heights. Its connected parts are chains in the sense of [curve-features.md](curve-features.md), principle 2: connected sets of curves, without a point where more than two of them meet, open or closed. The **projected curve** is the one of these chains that faces the source (below); where there is only one, it is that one. Everything below follows from this definition:

- A Face crossing the extrusion contributes the curve where they cross.
- A Face containing d (a wall parallel to the projection) contributes the segment above the point where its trace in P crosses C′, or passes through an end or a corner of C′. That segment is part of the set, and the curve runs up or down the wall.
- A Face that closes around the direction (a full cylinder across d) is met on its near and its far side; the two runs join where the Face turns away from d (its silhouette), where the tangent of the curve lies along d. The set is one closed curve.
- A Face lying on the extrusion over a region contributes a region, not a curve: no projected curve.
- A Face that only touches the extrusion, at a point or along a curve at which no crossing ends (a cylinder the extrusion grazes), contributes nothing. Within the tolerance the two may as well not meet, so nothing can be built on the touch that holds when the part changes within its tolerance. It is the rule by which a touch makes no Edge in a Boolean, and the set is meant as the kernel takes every incidence of two sets of Faces. A touch along a curve at which crossings end is part of the curve: it joins them.
- Faces the projection meets twice without such a join (the top and the bottom of a solid), or a hole on the way, give several chains.

**Of several chains the one that faces the source.** A designer who draws a line just above a tube and projects it means the side of the tube the line lies on, not the far one behind it. The source C lies in space, so over every point of C′ a point of the set has a **gap** to it: its height minus that of the source there, signed along d. The chain b lies **behind** the chain a where

1. every gap of b lies on one side of the source, beyond the tolerance;
2. no gap of a lies on the other side beyond the tolerance (a source that lies on a Face has the gap 0 there, and that Face is the nearest on either side);
3. a and b lie over a common part of C′ longer than their tolerances;
4. at every place of that part the nearest point of a is nearer to the source than the nearest point of b, beyond the tolerance.

Chains behind another one fall out, whole: also where they reach beyond the other one, as the far side of a leaning tube does. The one chain left is the projected curve. Several left are no projected curve: one ahead of the source and one behind it (the sense chooses), or beside each other with a gap between them (the Faces choose).

Whole chains are compared, and no part of a chain is hidden by another one: that would be a question of visibility, in which pieces end where one Face hides another. Two chains share no point and each is connected, so over a common stretch of C′ their order does not change, and it is enough to compare them at places of every stretch. About a closed source two chains can have two common stretches that say opposite things, and three can each lie behind the next one: then neither of the two, and none of the three, falls out.

### 2. It is computed by the arrangement, not stamped

The set is what two participants of the arrangement share (the `arrangement` module of pm-operations, phases 1 to 4): a sheet that is the extrusion of C′, and the chosen Faces. The arrangement finds every incidence once. An Edge of a Face crossing the sheet is decided once, on the Edge (phase 2), so the pieces on the two Faces of that Edge end at one group of points. No second intersection machine is written for the projection. The World is not changed: phase 5 (stamping) is not run.

The pieces of the set are what the arrangement reports between a Face of the sheet and a chosen Face:

- every cut piece inside both Faces that the arrangement would imprint (`CutPiece::imprinted`: every transversal piece, a tangential one only where a transversal one ends at it). A mere touch, at a point or along a curve no other piece ends at, is no piece (principle 1): the arrangement decides it, and no second test is written here;
- every section between the two participants (`Section`: a piece of an Edge of one that lies on a Face or an Edge of the other). An Edge of the sheet on a chosen Face: the side Edge of the sheet over an end or a corner of C′ on a wall parallel to d, and the Edge of the sheet at the height 0 of a one-sided sense on a Face in P. An Edge of a chosen Face on the sheet: where the source runs exactly over an Edge of the Faces (a line drawn onto the outline of a step), the curve runs along that Edge, once, whether one or both of its Faces are chosen. They are points of the set by principle 1, which the arrangement reports as sections because it decides an Edge before the Faces beside it.

### 3. The pieces join where they share a group

Two pieces join where they end at one group of the arrangement. That group is the one decision about the point, made for both. A group where more than two ends meet is a branch. Pieces that join into more than one chain give the chains of principle 1, of which the one that faces the source is the curve.

**Direction and start.** The source parameter s(x) of a point is the parameter, along the source chain, of its image π(x). Points are ordered by s, and, where s is equal (on a wall parallel to d), by h. An open curve starts at the first of its two ends in that order. A closed curve starts at the first of its joints in that order (over every corner and joint of the source the sheet has an Edge, and a piece ends where it crosses an Edge). The start of a closed source of one segment (a circle of a sketch, which has no point on it) counts as a corner: the sheet has an Edge over it too, so a curve that goes around the extrusion once has a joint there and starts at it. A closed curve without any joint is one piece that does not go around the extrusion (a line across a full cylinder, whose curve closes over the near and the far side): it starts at its first point in (s, h), the place where s is least, where its tangent lies along d. Its start is a name only, since no two pieces meet there, but a geometric one: it stays where it is when the Faces change a little (see Open points, settled by a measurement). From its start a curve runs in the direction in which s grows, or, where s stays, in which h grows; at the first point of a piece without a joint s stays, and the curve runs the way along which h grows. A curve over the source in the ordinary case therefore runs as its source runs.

### 4. The pieces are the Curves on the Faces, or rebuilt by the one rebuild

**Exact.** A piece is the Curve the kernel holds for that intersection: the analytic Curve where it is one (a line, a circle or an ellipse, e.g. on planes, cylinders and cones), otherwise the Curve on the Surface of its Face over the curve in the parameter plane the arrangement found (`CutPiece::pcurves`), which lies on the Face exactly and on the extrusion within the tolerance of the intersection. Every piece keeps the Surface of its Face and its curve in the parameter plane (`CurveEntry::on`, [curve-features.md](curve-features.md)), so that a Surface Sketch on those Faces converts it, as its document signs off.

A Curve on a Surface has no derivatives in closed form: the sweep takes its fit in space ([curve-features.md](curve-features.md), principle 6). The curve feature does not fit it itself: the fit is what one consumer needs, and the Surface Sketch needs the Curve on the Face.

**Rebuilt.** On request, the curve is rebuilt by the rebuild of [edit-curve.md](edit-curve.md) (principle 2), with its ends held and its corners kept, within a tolerance the user gives: every run between two kept corners becomes one B-spline. **A run that is one curve with a form of its own stays as it is:** one piece that is a line, a circle or an ellipse, or several pieces on one such curve (decided by the kernel's coincidence of curves from their definitions, `Coincidence`), is that curve over the run. It lies within every tolerance of itself and is simpler than any B-spline; it is the kernel's rule that a curve is the analytic Curve wherever it is one ([surface-sketch.md](surface-sketch.md), section 8). It is also what a mitre needs: the sweep joins a corner between straight pieces only ([sweep.md](sweep.md)), and a line over a roof ridge has to stay two lines. A rebuilt run is a curve in space and no longer a Curve on the Faces; a Surface Sketch refuses it (`NotOnFaces`).

A translated old file always asks for the rebuild, because the earlier application always rebuilt (see Translation).

### Table of cases

| Case | Result | Follows from |
|---|---|---|
| Source crosses one Face transversally | one piece, the cut curve; open or closed as it runs | 1, 3 |
| Source crosses several Faces in a row (across Edges) | one piece per Face, joined at the groups on the Edges; joints `Tangent` where the Faces join smoothly, `Corner` at a crease | 1, 2, 3 |
| Source runs past the Faces at one or both ends | an open curve over the part of the source that projects onto the Faces | 1 |
| Source closed, its projection fully on the Faces | closed curve, started at its first joint; a source of one closed segment has a joint over its start | 1, 3 |
| A closed curve without a joint (one piece that does not go around the extrusion) | started at its first point in (s, h), running the way h grows | 3 |
| Source closed, its projection partly off the Faces | open curve | 1 |
| Source with a corner (two sketch lines) | the projections of the two lines join at the group where the sheet's Edge between them crosses the Face; joint `Corner` | 2, 3 |
| A Face that closes around the direction (a full cylinder across d), the source across it | one closed curve over its near and its far side, with its tangent along d where the Face turns away from d; a piece ends there only where an Edge of the Face lies there | 1, 3 |
| Projection meets the Faces twice along d without a join, both on one side of the source (the near and the far side of a tube or of a solid) | the curve on the near side, whole, and nothing of the far one | 1 |
| The same, the source on one of the Faces | the curve on the Face the source lies on | 1 |
| The same, the source between the two (front and back) | `Curve.ProjectionSeveral` with the count and a loose end; with the sense Along or Against the curve on that side | 1, 3 |
| The source runs through a Face to its other side, another Face lies beyond it | `Curve.ProjectionSeveral`: neither lies behind the other over the whole of their common part | 1 |
| Projection over a closed set of Faces around the source (top, walls and bottom of a box, all chosen) | one closed curve around them, run from its first joint in (s, h) | 1, 3 |
| A wall parallel to d crossed by C′ | a segment of the curve up or down the wall, joined to the pieces on the Faces above and below it | 1, 2 |
| A wall parallel to d through an end or a corner of C′ | the same segment, from the section of the sheet's Edge on the wall | 1, 2 |
| The source runs exactly over an Edge of the chosen Faces, none of which lies on the extrusion | the curve runs along the Edge there, from the section of that Edge on the sheet | 1, 2 |
| The source has a hole or a gap between chosen Faces in its way | `Curve.ProjectionSeveral`, with the chains beside each other; one behind them falls out | 1, 3 |
| A Face lies on the extrusion over a region (a wall whose trace runs along C′) | `Curve.FaceOnProjection` with the Face and the source piece | 1 |
| A Face touches the extrusion at a point, or along a curve no other piece ends at (a cylinder grazing a plane of the sheet) | no piece there | 1, 2 |
| A Face is tangent to the extrusion along a curve at which transversal pieces end | that curve is a piece | 1, 2 |
| C′ crosses itself, and the line along d over the crossing meets a chosen Face | the pieces of both branches end at one group: `Curve.ProjectionBranches` with the Faces and the point | 2, 3 |
| C′ crosses itself where no chosen Face lies over the crossing | no effect | 1 |
| C′ lies on itself over a stretch (a Helix along its axis) | two Faces of the sheet lie on each other: `Curve.SourceImageOverlaps` with the two source pieces | 2 |
| Pieces meet at a point from more than two sides for another reason (Faces of two Bodies crossing on the way) | `Curve.ProjectionBranches` | 3 |
| No piece at all | `Curve.ProjectionMisses` | 1 |
| Sense Along or Against, Faces only on the other side | `Curve.ProjectionMisses` | 1 |
| Sense Along or Against, a Face crossing P | the curve ends on P (at the Edge of the sheet at h = 0) | 1 |
| Sense Along or Against, a chosen planar Face in P under the source | the source itself over that Face, from the section of the sheet's Edge at h = 0 | 1, 2 |
| The source lies in no plane and no plane is chosen | `Curve.ProjectionNoDirection` | Algorithm 2 |
| The source has a tangent along d (its image in P has a cusp or is a point) | `Curve.SourceAlongDirection` with the point | Algorithm 3 |
| Source of a Surface Sketch, a 3D sketch or a curve in space, with a chosen plane | flattened onto the chosen plane, as any source | 1 |
| A joint of the result turns back on itself | `Curve.TurnsBack` | [curve-features.md](curve-features.md), 2 |
| Rebuild on, a run that is one line, circle or ellipse | that curve, exact | 4 |
| Rebuild on, every other run | one B-spline within the tolerance; a warning where the tolerance is not reached | 4 |

## Feature definition

### Parameters

`ProjectCurveFeature`, `Feature::ProjectCurve`, named with a new feature token `Token::ProjectCurve` (the next free value when it is built):

| Field | Type | Meaning | Default of a new feature |
|---|---|---|---|
| `source` | `Vec<Reference>` of kinds SketchEntity, Curve | the curves to project; they join into one chain (`State::curve_chain`) | — (required) |
| `along` | `Option<PlaneChoice>` (a base plane, a construction plane, a planar Face) | P and its normal d. None: the plane of the source (Algorithm 2) | None |
| `faces` | `FaceScope`: `Every` or `Chosen(Vec<Reference>)` of kind Face | the Faces projected onto, of solids and sheets; `Every` is every Face of every Body of the state | `Chosen`, picked |
| `sense` | `Both`, `Along`, `Against` | which heights over P count | `Both` |
| `rebuild` | `Option<Rebuild>` | the rebuild of [edit-curve.md](edit-curve.md) applied to the result, with ends held and corners kept; its degree and tolerance | None (exact) |

`Rebuild` is the type Edit Curve uses (degree, method, held ends, held tangents, kept corners). Project Curve sets the method to `Tolerance`, keeps the ends and corners, and holds no tangents. The page shows only the degree and the tolerance. One type, so that the rebuild of both features is one function with one definition. The rebuild stays inside Project Curve instead of a second feature on top of it (an Edit Curve without moves): one old feature stays one new feature with the same name in the tree, and what refers to it keeps its target.

`Every` exists for old files, whose default it was, and for the toggle of the page. With `Both` it fails on every solid the source lies inside of (front and back), and on several Bodies beside each other, so a new feature starts with `Chosen`.

The sense of d is that of the plane: the normal of the sketch's frame, of the chosen plane or planar Face, or of the plane the kernel finds for a curve. The preview shows it as an arrow, and the user turns Along into Against where it points the wrong way.

### References

`source` resolves with `Need::Many` to sketch entities and curves. `along` resolves to one plane. `faces` resolves with `Need::Many` to Faces. A reference that does not resolve fails the feature with `Reference`, as everywhere. Edges and pieces as sources would follow from the same rule (`State::curve_chain` takes them) and are not built: the earlier application took sketches and curve features only.

### Naming

- **The curve:** the feature's name.
- **A piece:** after the curve, with a `Piece` link keyed by `Evidence::Around` of what it lies on and what bounds it ([curve-features.md](curve-features.md), principle 4). It lies on the Face and the source piece. An end is bounded by one of these: the Edge or Vertex of the Face where the piece leaves it; the point of the source where the source piece ends (a sketch point, a point of a curve); the start or end of the source. Pieces with equal keys (a Face crossed twice by one source piece, between the same Edges) are ranked by their boxes. A rebuilt run is keyed by what bounds its two ends alone.
- **The points:** Start, End, and joints named by the pieces around them.

### Regeneration

The curve is recomputed from the state before the feature every time. When the sketch changes, the curve follows. When the Faces change, `Chosen` Faces resolve by their names as every reference does, and `Every` takes the Faces of the state as they are. No user edit is stored on the projection. A user who edits control points does so in an Edit Curve on top of it.

### Suppression, rollback

Those of every curve feature ([curve-features.md](curve-features.md)).

## Algorithm

1. **Source.** `State::curve_chain(source)`: one chain of curves in space, with the name of each piece (sketch entities placed by their sketch, curves as their chains). Its failures are `Curve.NotAChain` and `Curve.NotOneChain`.
2. **Plane and direction.** P is the chosen plane. Without one it is the plane the source lies in, by the rule of the planar surface (step 1 of `planar.rs`, `plane_of`, made callable for both): the first known plane that holds every piece (the planes of the sketches the entities come from), else the plane through the pieces. A source in no plane, or one of straight pieces on one line, has no P: `Curve.ProjectionNoDirection`. d is the normal of P.
3. **Flattening.** Each piece is moved onto P along d: `Curve::projected_along(d, P)`, exact for lines, conics and NURBS. A curve without an exact image (a Curve on a Surface, the Helix) is fitted first (`GeometricAlgorithmsCurve::fitted`) and its fit moved. A piece whose tangent lies along d somewhere (`CurveEval::tangent_along(d, t0, t1)`) has an image with a cusp or a stop: `Curve.SourceAlongDirection` with the point. A planar source in P is its own image.
4. **Heights.** [h0, h1] is the extent of the boxes of the chosen Faces along d over P (`extent_along`), grown on both sides by `THROUGH_ALL_MARGIN`, the length by which a tool through all leaves the Bodies so that its end meets none of their Faces within any tolerance. With `Along` it is cut to h ≥ 0, with `Against` to h ≤ 0. Empty: `Curve.ProjectionMisses`.

Steps 5 to 9 are one new public operation of pm-operations, `OperationsWorld::projection(plane, contours, heights, faces) -> Result<Vec<Projection>, ProjectionError>`, which returns every chain. The arrangement's types stay private to their crate, the World is changed and restored inside the operation only, and `ProjectionError` is the error enum of the operation's layer, which the feature maps onto the codes under Contracts.

5. **Sheet.** The image C′ as a profile of curves on P moved to the height h0 (`OperationsWorld::curve_profile`), extruded by (h1 − h0) · d (`OperationsWorld::extrude_curves`, the operation a surface Extrude builds its sheets with). One Face per piece of C′. The profile and the sheet are removed again before the operation returns, also where it fails, so the World after the feature is the World before it.
6. **Arrangement.** `Participants::new` with two participants: the sheet's Faces (not embedded: nothing proves beforehand that C′ does not meet itself, and the questions among its own Faces are those among neighbours only where it does not) and the chosen Faces (embedded where they belong to one Body, not embedded otherwise), both `Imprint::EdgesOnly`. No continued Faces, `Neighbours::Intersected`. `Table::build` runs phases 1 to 4. A failed intersection is `Curve.ProjectionFailed` with the two Faces.
7. **Pieces.** By principle 2: the imprinted cut pieces between a sheet Face and a chosen Face, `Placement::Inside` in both, and the sections between the sheet and the chosen Faces. A piece along an Edge of the Faces lies on the chosen Face of that Edge with the smaller name. `CoincidentFaces` of a sheet Face and a chosen Face is `Curve.FaceOnProjection`; of two sheet Faces `Curve.SourceImageOverlaps`. Cut pieces between two sheet Faces, or between two chosen Faces, are no pieces of the curve; the events they make on the pieces are (a branch).
8. **Chains.** The pieces are joined at their end groups (`CutPiece::ends`, `Section::ends`, `Table::group_of_event`). A group with more than two ends is `Curve.ProjectionBranches`. No piece is `Curve.ProjectionMisses`.
9. **Order.** s and h of every end and joint. Both are known without a projection: the sheet Face a piece lies on is an extrusion, whose parameters are the parameter of the profile (s, mapped into the source chain) and the height (h), and the piece's curve in its parameter plane gives them at every point. The start and the direction follow from principle 3. Each piece is returned with its Curve by principle 4, its Face, its curve in the parameter plane of that Face, the source piece, and for each end the group (place and tolerance) and what bounds it. The chains come in the order of their starts.
10. **The chain that faces the source** (`facing` in pm-features, which knows the source in space; only for several chains). Every chain is taken at the places where it or the source turns: the ends of chords within a ten-thousandth of the size of each. The parameter of the image under a place is its foot on the image, the point of the source over it follows by the map of the parameter (`CurveImage::source`), and the gap is their distance along d. Between two chains the stops of both and of the source are put in one order, and the order of the chains is asked in the middle of every stretch both lie over, the nearest point of each where one folds. One chain left goes on; several are `Curve.ProjectionSeveral` with the first Face of each, the count, and the start of the first open one.
11. **Joints.** `ChainPiece::joint_with` at every joint, with the tolerance of its group. A `Reversal` is `Curve.TurnsBack`.
12. **Rebuild** (if asked): by principle 4, per run between `Corner` joints, the rebuild of [edit-curve.md](edit-curve.md) on every run that is not one analytic curve.
13. **Entry.** `CurveEntry::new` with the names of the section Naming. The report for the page is: the number of pieces, the corners, the length (`MeasuredChain`), closed or not, and, rebuilt, the number of control points and the deviation.

Tolerances by kind:

- **Plane of the source:** the rule of the planar surface (each piece within its tolerance of the plane; a curve of a sketch within the linear resolution, the accuracy of solved sketches).
- **Tangent along d:** `tangent_along`, which halves the range of a piece while its tangent cone contains d or −d, down to the parameter resolution; a place it finds is a tangent along d. A source that comes close to d without reaching it has a regular image, which the sheet's own checks then judge.
- **Points:** the groups of the arrangement, each with its tolerance (the sum of the tolerances of what meets there, at most `MAX_LOCAL_TOL`). Two ends are one point exactly when they are one group; there is no second test.
- **Order:** s by `compare_parameters`. `Within` goes on to h, compared by `compare_with_tolerance` with the sum of the tolerances of the two groups. `Within` on both means one group, which cannot be two ends of one open chain, because they would have joined.
- **Gaps:** the tolerance of the chain (the largest of its groups) and that of the source piece, times the slope of the source against P there, |T| / |T across d|: moved across d by its tolerance, a steep source changes its height over a place by that much more. Two gaps over one place against each other: the tolerances of the two chains, each times the slope of the chain there, because the source under both is the same. `Within` never hides: the other chain stays.
- **Joints:** `joint_with` with the group's tolerance; `Within` is `Tangent`.
- **One analytic curve over a run:** `Coincidence` of the definitions of consecutive pieces. Undecided is not one curve: the run is rebuilt.

## Contracts

`OperationsWorld::projection(plane, contours, heights, faces)`:

- **Preconditions:** the contours lie on `plane` and are regular (`curve_profile`); `heights` is finite, not empty and longer than the minimum size; every Face is live; at least one Face.
- **Postconditions:** the World is as before the call; on success at least one chain, in the order of their starts; of each its pieces in its direction, each inside its Face, consecutive pieces ending at one group.
- **Errors:** `ProjectionError::{Misses, Branches, FaceOnSheet, SourceOverlaps, Intersection, Profile}`, with Faces, source pieces and places.
- **Cost:** below.

Errors of the feature (`FeatureError::Curve(CurveFailure)`, code `Curve.<Variant>`):

| Code | Data | When |
|---|---|---|
| `Curve.NotAChain`, `Curve.NotOneChain` | the curves at the branch; the first curve of each chain | the source does not join into one chain |
| `Curve.ProjectionNoDirection` | the source pieces | no plane for the source and none chosen |
| `Curve.SourceAlongDirection` | the source piece; position | a tangent of the source along d |
| `Curve.SourceImageOverlaps` | the two source pieces | the image of the source lies on itself |
| `Curve.ProjectionMisses` | — | no piece; or no height in the sense |
| `Curve.ProjectionSeveral` | the first Face of each chain that faces the source; their count; position of the first loose end of them | more than one chain faces the source: on both sides of it, or beside each other |
| `Curve.ProjectionBranches` | the Faces at the point; position | more than two pieces meet at a point |
| `Curve.FaceOnProjection` | the Face, the source piece | a Face lies on the extrusion over a region |
| `Curve.ProjectionFailed` | the two Faces | an intersection of the arrangement failed |
| `Curve.TurnsBack` | position | a joint turns back |
| `Operation.<...>` | as the profile and the extrusion of curves report | the sheet cannot be built |
| rebuild errors | see [edit-curve.md](edit-curve.md) | the rebuild fails |

Warnings (variants of `FeatureWarning`, coded `Curve.<What>` as `Sweep.SelfIntersecting` is): `Curve.ToleranceNotReached { deviation, tolerance, count }` when the rebuild stops at its most control points above the tolerance.

`ErrorView` carries one position, and `ProjectionSeveral` gives the first loose end; the preview marks it. The earlier application marked up to 24. Several positions would be a change of the protocol for one error and are not built.

## Costs

- **Sheet:** one Face per source piece, built and removed: O(pieces). Allocations of a small Body.
- **Arrangement:** phase 1 O(N log N) over the objects of the sheet and the chosen Faces; one intersection per pair whose boxes meet, and each sheet Face meets only the Faces under its own strip. With `Every` on a part of F Faces, the boxes keep it to the Faces under the sheet, not all F. Because the sheet is not embedded, each cut piece is also asked against the third Faces whose boxes meet it (phase 3b). This is the cost of the Boolean's table for the same participants, and nothing is stamped.
- **Chains and order:** O(pieces log pieces + pieces · chains).
- **The chain that faces the source:** nothing for one chain. For several with s places together: a foot on the image per place, and per pair of chains on one side of the source a root search per place of their common part and O(s²) comparisons of parameters; s is a few per straight piece and up to about 160 around a full circle.
- **Rebuild:** that of [edit-curve.md](edit-curve.md), per run.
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

**i18n:** the keys above in `en.ts` and `de.ts`; `token.ProjectCurve`; `tip.projectCurve`; `error.Curve.NotAChain`, `error.Curve.NotOneChain`, `error.Curve.ProjectionNoDirection`, `error.Curve.SourceAlongDirection`, `error.Curve.SourceImageOverlaps`, `error.Curve.ProjectionMisses`, `error.Curve.ProjectionSeveral`, `error.Curve.ProjectionBranches`, `error.Curve.FaceOnProjection`, `error.Curve.ProjectionFailed`, `error.Curve.TurnsBack`; `warning.Curve.ToleranceNotReached`.

## As built

What the code does where it differs from the text above, and why:

- **The rebuild** is that of Edit Curve, `GeometricAlgorithmsChain::rebuilt` ([edit-curve.md](edit-curve.md), As built), on every run between two `Corner` joints of the exact curve: a run that is one line, circle or ellipse (`one_curve`, by `Curve::coincidence`) stays that curve, every other run is rebuilt alone with its ends held, no tangents held and no corner inside it (a closed curve without corners is one periodic run). The type is `Rebuild` with the method `Tolerance` (`ProjectCurveFeature::rebuild_within`), which `ProjectCurveFeature::with_rebuild` asserts. The count of control points of the rebuilt runs and their largest deviation are the curve's `CurveFit`, reported as `CurvePreviewView::fit` and shown on the page; `Curve.ToleranceNotReached` warns where a run misses the tolerance. A new rebuild on the page starts with degree 3 and 0.001 mm, the defaults of the earlier application. The degree and the tolerance are driven numbers while the curve is rebuilt ([variables.md](variables.md)). What the measurements found about the rounds and the deviation of the rebuild is in [edit-curve.md](edit-curve.md), open points.
- **`OperationsWorld::projection(plane, contour, (h0, h1), faces)`** takes one contour: the source is one chain, and its image is one contour of the profile. The heights are a pair.
- **s of a point** is found by projecting the point onto the image of its segment, not read from the parameters of the sheet Face: the parameters of a Face of an extrusion are not those of the profile in general (the Face may be reparametrized), and the image of the segment is the curve s is measured along.
- **The direction of a piece** is the sign of the rate of s, else of h, along it at its start (the outgoing tangent), each against its tolerance. At the first point of a closed piece without a joint the rate of s vanishes by construction, so h alone decides there.
- **The rail at the start of a closed source of one segment** and **the first point of a closed piece** are the rule of principle 3 as settled by open point 1.
- **`tangent_along`** is the method of the trait `CurveEval` (pm-geometry), which existed for the sweep's binormal; Project Curve uses it as it is.
- **A failed intersection of two sheet Faces** whose question failed because what it asked about lies on a Face (`IntersectionError::Coincident`) is `Curve.SourceImageOverlaps`, as `CoincidentFaces` of two sheet Faces is: both say that the image of the source lies on itself. `Curve.ProjectionFailed` names the Faces of the failed question, and the source pieces of those of the sheet.
- **The direction arrow of the preview** is reported by the kernel (`CurvePreviewView::direction`, a point on the source and d), and the page shows the report; the viewer has no arrow marker yet, so it is not drawn.
- **Hide and show** are the commands of every curve feature ([curve-features.md](curve-features.md), As built).

## Translation of old files

An old `projectCurve`:

| Old field | Old default | Old meaning | New |
|---|---|---|---|
| `sketch` | — | every chain of the sketch (its curves that are not construction) | `source`: the translated curves of the sketch, as the translator takes them for a profile (`curves(&sketch, None)`) |
| `curve` | — | a curve feature (`id`), projected into its plane exactly | `source`: `Curve` of the translated feature. A `curve` naming the feature itself is an old error and stays one. |
| `plane` | the curve's own plane | the plane whose normal it is projected along | `along`: the translated plane (`plane_choice`) |
| `faces` | none: every Face of the solid and the sheets | Face names | absent or empty: `Every`. Otherwise `Chosen`: each name located by `located.faces` (its points and normals), as the translator locates Faces for other features |
| `direction` | `both` | `both`, `forward`, `reverse` | `Both`, `Along`, `Against`; `Along` and `Against` exchanged where the translated plane has the normal of the old one reversed (`plane_choice` says so) |
| `degree` | 3 | the degree of the rebuild | `rebuild: Some { degree, Tolerance(tolerance), ends held, corners kept, no tangents }` |
| `tolerance` | 0.001 | the tolerance of the rebuild | as above |
| `visible`, `userHidden`, `name`, `num` | | display | hidden where invisible; not geometry |

Where the old behaviour differs:

- **Always rebuilt.** The old curve was always one NURBS (`curve_edit::rebuild` with `Method::Tolerance`, ends held, corners kept as knots of multiplicity p). The translator therefore always sets `rebuild`. The topology built on the curve (one sweep Face per profile edge and run between corners) then matches the old one; exact pieces would split the sweep at every Face crossed.
- **Straight runs.** The old sweep cut its path at the kinks of the one NURBS and took its straight stretches as lines, so that a path over a ridge was mitred (the finding `sweep-over-a-corner-of-its-path`, fixed there on 2026-10-11). Here a run that is one line stays a line by principle 4, and the sweep mitres it as it mitres the lines of a sketch.
- **Corners.** The old app kept a joint as a corner where its tangents turned by more than 0.5° (`CORNER_ANGLE`) and fitted smoothly over smaller turns. The kernel keeps a corner by its joint rule (angle times length of the shorter piece against the tolerance), without a threshold of its own: a turn the kernel can tell is a corner, and smoothing over it is an approximation the user did not ask for. No file of the corpus has a joint between the two rules: the only joints are the ridges of 60°, corners by both.
- **Several runs** were already an error in the old app (`ProjectCurveSeveral`, with the loose ends), also a near and a far one; here the one that faces the source is the curve, so such an old feature builds. The old app joined ends within `JOIN_TOL` = 0.001 mm; the arrangement joins them by its groups. An old curve whose pieces joined only within 0.001 mm but not within the groups' tolerances would fail here. None is known in the corpus.
- **The sheet's length.** The old sheet reached the diagonal of the box of the bodies, the distance of its centre from the frame origin and 10 mm beyond on each side. Here it is the extent of the chosen Faces' boxes and the margin. Both reach beyond every Face; the result is the same.
- **3D sketch.** The old UI refused a 3D sketch as a source. Here a 3D sketch's curves in a plane, or any with a chosen plane, are taken. Old files have none.
- **Errors.** `ProjectCurveNoFaces` and `ProjectCurveMisses` become `ProjectionMisses`; `ProjectCurvePlane` becomes `ProjectionNoDirection`; `ProjectCurveSeveral` becomes `ProjectionSeveral`; `EditCurveDegree` becomes the rebuild's degree error; `MissingReference` becomes `Reference`; the warning `ProjectCurveTolerance` becomes `ToleranceNotReached`. The translator does not reproduce errors. An old feature that failed fails here by the new rule, or builds where the new rule gives a curve.

What the translator needs from the `located` block of an old `projectCurve` (today there is none; the exporter must add it):

- `located.faces` for every name in `faces`: points and normals per Face, as for every feature that names Faces.
- `located.curve`: the old curve as points along it ([curve-features.md](curve-features.md)), `closed`, `length`, and the old marker's `count`, `corners` and `deviation`. The part test compares the translated curve with them.

## Tests

Unit tests (pm-operations for the operation, pm-features for the feature, with small parts built in the test):

- A line projected onto a planar Face at an angle gives the exact line, and its length is that of the line over the Face.
- A circle projected onto a cylinder whose axis is normal to d, on a Face that covers only its near side, gives one closed piece that is a Curve on the cylinder, and every sample lies on both the cylinder and the circle's extrusion.
- A line across a full cylinder across d gives one closed curve over both sides (an ellipse), with its tangent along d at two points.
- A line over a roof ridge (two planes) gives two line pieces with a `Corner` joint at the ridge, named by the Faces and the Edge between them.
- A line over two Faces of one cylinder split by an Edge gives two pieces with a `Tangent` joint (two sources, C2 across).
- A line between the two sides of a solid with `Every` and `Both` gives `ProjectionSeveral` with 2, with `Along` and `Against` the curve on that side. A line beside the solid, ahead of it or behind it, gives the curve on the near side, a line on one of its Faces the curve on that Face.
- A leaning body and a line longer than both of its sides give the near side whole and nothing of the far side that sticks out.
- A bridge on two feet with the feet chosen gives `ProjectionSeveral` with 2, with the top chosen as well still 2; with every Face the near side is one curve through the gap. A step whose wall is not chosen gives 2: the two Faces meet over one place of the source only.
- A line that runs through a Face gives `ProjectionSeveral` with that Face and the one beyond it, also a wave that dips through it between places where the projected curve is straight.
- A circle beside a plate gives a closed curve on its near side, a circle inside of it `ProjectionSeveral` with 2.
- Two chains nearer in turns about a closed source, and three that each lie behind the next one, all stay.
- A step (top, wall parallel to d, lower top) gives three pieces, the middle one a segment of length equal to the step's height. The same with the line ending exactly over the wall gives the top piece and the segment (a section of the sheet's side Edge).
- A box with all Faces chosen and a line through it gives one closed curve, started at the first joint in (s, h). A circle of a sketch onto one planar Face gives a closed curve of one piece without a joint.
- A wall whose trace runs along a sketch line gives `FaceOnProjection`.
- A line exactly over the ridge of a roof, with one of its planes chosen and with both: the curve along the ridge, once. A line exactly over the Edge between a top and a wall parallel to d: with the top chosen the curve along that Edge, with the wall chosen `FaceOnProjection`.
- A line grazing a round wall parallel to d gives no piece there; a line whose extrusion is tangent to a cylinder along a ruling at which the pieces on the neighbouring Faces end gives that ruling as a piece.
- A figure of eight over a planar Face gives `ProjectionBranches` at the crossing; the same with the Face ending before the crossing gives a curve.
- `Along` with every Face behind P gives `ProjectionMisses`; `Along` with the sketch lying on the chosen planar Face gives the source itself.
- A curve feature in space with a chosen plane is flattened; a Helix projected along its axis gives `SourceImageOverlaps`.
- A source with a tangent along d gives `SourceAlongDirection` at that point.
- Direction: a line drawn right to left gives a curve that starts on the right (s), and the special case of one Face against the general case of several in a row gives the same start.
- Rebuild on: a spline projected over two Faces of a cylinder gives one B-spline within the tolerance; a line over a ridge stays two lines (exact, deviation 0), and the sweep along them is mitred; a line over two coplanar Faces is one line.
- The World after the operation equals the World before it, also after each failure.
- Naming: moving the sketch line within the same Faces keeps every piece's and point's name; adding a Face crossing in the middle renames only the pieces around it.
- A piece on the Faces of a Surface Sketch converts into it; a rebuilt run is refused (`NotOnFaces`).

Part tests (translated from the earlier application's corpus):

- `tests/real-parts/classa-project-curve.fwpart`: the groove (sweep cut along the projected spline), its volume (114780.7437 mm³ in the old `expected.json`), area and Face count against the old `located` values; the curve against `located.curve`.
- `tests/fixtures/sweep-over-a-corner-of-its-path.fwpart` and its two copies under `tests/probe-parts/findings`: the sheet swept along a projection over a ridge; the mitre at the corner (the old values: volume 85980.762 mm³, the swept sheet's area 652.968 mm² and rim 31.416 mm).
- `tests/probe-parts/p16-groove-over-ridge.fwpart`: the groove cut over the ridge.

## Open points

None is a decision. Decided at the sign-off:

- **The projection has one meaning, principle 1.** A line projected onto a full cylindrical Face gives the closed curve over both of its sides, since it is one chain. A projection of which only the first point along each line counts is a question of visibility (pieces end at silhouettes and where one Face hides another), a computation the kernel does not have; no old file needs it.

Revised after the sign-off:

- **Of several chains the one that faces the source is the curve.** Signed off was that several chains always fail and the user chooses the Faces of one side, or a one-sided sense with the plane between the sides. In use that failed where the wanted curve was plain: a line 0.017 mm above an open tube whose one Face is both its near and its far side, where neither a choice of Faces nor a sense separates the two. Whole chains are compared, which needs no visibility. Rejected: the nearest chain by its least distance alone, which would choose between chains beside each other and on both sides of the source, where the user has to say which is meant.

Settled by a measurement when it was built:

1. **The start of a closed curve without a joint.** Measured: where the parameter of its one Curve starts is not stable. A line across a cylinder gave one closed piece that started where the intersection began to trace it, and that start moved by 0.79 mm when the source moved by 0.01 mm. Built therefore: the rule of principle 3. The start of a closed source of one segment is a corner of the sheet, and a closed piece without a joint starts at its first point in (s, h), found as the least s along the piece (the samples of the piece, then a maximum search of −s down to the parameter resolution), the piece rebased to start there. The tests `the_first_point_of_a_closed_piece_that_does_not_go_around_follows_the_face` and `a_line_across_a_full_cylinder_is_one_closed_curve_over_both_sides` (pm-operations) hold the start in place.
