# Objects outside the sketch

This document says what an open sketch takes from the objects before it (vertices, edges and faces of the model, curves and points of earlier sketches), and what the relation Pierce does for curves that pierce its plane. The splines of the sketch are in [sketch-spline.md](sketch-spline.md), the sketch on Faces that are not planar in [surface-sketch.md](surface-sketch.md).

## Images in the plane

### Goal

A point of the sketch lies where a curve outside the sketch starts or ends, e.g. the center of a polygon at the start of the spline along which it is swept.

### Principle

**An object outside the sketch counts as what it becomes in the sketch.** Whoever names it in a relation, a dimension or while drawing names its image in the plane; the kernel takes the image into the sketch as construction geometry through an implicit derivation `Convert`. A point always becomes a point. That is why the points of a curve are there independently of the kind of curve: a spline for which a sketch has no image still gives it its ends and fit points.

| Object outside | Image | Relations |
|---|---|---|
| vertex, point of an earlier sketch (end, center, fit point, origin) | point | like a point of the sketch that does not move |
| edge or curve on a line | line | like a line |
| on a circle | circle, arc, ellipse or segment, depending on position | like a circle or arc |
| on an ellipse | ellipse or segment | point on curve |
| B-spline (an edge) | a point or a line where its image lies within the tolerance of one (a curve seen edge-on, as a conic), else a fixed curve of its image; none (`ProjectionUnsupported`) where its image folds without being a line | like a point or a line, or point on curve and tangency at the ends of the fixed curve; their points count according to the first row |
| intersection curve (a curve on a surface) | a fixed curve of its fit; none (`ProjectionUnsupported`) where the fit fails | point on curve and tangency at the ends; their points count according to the first row |
| text | none (`ProjectionUnsupported`) | none on the projection; its points count according to the first row |
| face | its edges | none, derivable only as a whole |

The points of the shown earlier sketches can be selected, including those of construction geometry, just as in every feature that takes a point of a sketch; for this they appear as points in the view. A point of the sketch itself takes precedence, then come the points of the model, then the curves.

If an end lies in the plane of the sketch (the plane is perpendicular to the curve at the end), its image is the place where the curve pierces the plane; a test checks this against the derivation `Intersection`. If it lies beside it, it is the projection.

### Pierce points

The place where a curve pierces the plane anywhere along its length is given by the derivation `Intersection` (command Intersection Points) for every kind of curve: it puts one fixed point per piercing into the sketch, which then becomes coincident like any point. In one step, for one point, the relation Pierce does it.

## The relation Pierce

### Goal

A point of the sketch and a curve outside, selected together, offer a relation that puts the point onto the piercing of the curve through the plane, e.g. the center of a profile onto the path of its sweep.

### Principle

**A curve outside has two images in the plane of the sketch: its projection and its pierce points.** Point on curve, tangent etc. mean the projection, Pierce means a pierce point. Pierce is not an equation: the point becomes one with the point of an implicit derivation `Intersection` of this curve, just as coincident with a vertex makes it one with the point of an implicit `Convert`. The sketch follows the model via the derivation, a contradiction with other relations is reported as for any fixed point, and the relation holds the same for every kind of curve, because `plane_crossings` holds for every one.

Which pierce point is meant is decided by one rule: **the place that is now nearest to the point of the sketch** (`Vec2::nearest_of`). Pierce points that coincide within the tolerance are one place, of which the first along the curve is taken; two different places whose distances differ only within the tolerance are equally near, and neither the noise nor the order decides. The tolerance is the sum of the tolerances of two places, twice the linear resolution. The derivation contains all pierce points, the relation hangs on the name of the selected one (`Pierce(curve)`, several by their order along the curve). Every further point on the same curve takes the same derivation.

### Cases

| Case | Places | Result |
|---|---|---|
| curve crosses the plane once, inside or at an end | 1 | the point lies on it |
| curve crosses several times (circle, spline) | n | the nearest |
| two places equally far from the point, within the tolerance | n | `PierceTied`: move the point closer |
| curve only touches the plane | as `plane_crossings` reports it | like a piercing |
| curve does not meet the plane, lies in it or parallel to it | 0 | `NotPierced`; if it lies in the plane, point on curve is meant |
| search fails | – | `PierceFailed` |
| after a change of the model a different set of pierce points | – | as for every derivation `Intersection`, see open points |
| selection: origin, point outside, several points, several curves | – | not offered |
| selection: text, face | – | not offered (several curves) |
| selection: curve of the sketch itself | – | not offered; it lies in the plane |

### Where it is built and what it costs

- **Protocol** (version 36): the reference `SketchRef::Pierce { curve, near }` next to `PointOf`; `near` is the point of the sketch as it lies before the batch. It is resolved in `sketch_edits` like a name outside, with `Intersection` instead of `Convert`. The UI cannot name the pierce point itself: it does not know their number.
- **UI:** the kind `pierce` in `constraints.ts`; it creates `mergePoints`. It is offered next to "Point on curve", also for lines, circles and edges.
- **Kernel:** no new constraint, no equation, no change to the solver or the file. Per curve one derivation with one source (about 60 bytes and n points) and on every regeneration one `plane_crossings`: O(1) for line, circle and ellipse, the general path for NURBS and intersection curves.

## Open points

- **Ranks of the pierce points:** A single one is called `Pierce(curve)` without a rank. If the curve is changed so that it crosses a second time, both are named differently, and the previous point is `Lost` although it still exists; if, with several, one is added before, the relation moves to a different one. This already held for the command Intersection Points and holds for Pierce as well. A different name (by the direction of the piercing) or re-finding by position changes names in saved parts.
- **Snapping while drawing:** Pierce points are not snapped to. As a kind of the kernel's points (`SnapKind`) this would cost one `plane_crossings` per curve of the view.

## History

- 11-24: Bug report 2026-11-24-192942. The kernel already took the points of earlier sketches as reference geometry, the view of the sketch did not offer them (`SKETCH_PICKABLE` without `sketchPoint`, `viewObjects` without points). The selection of the report, point and spline, is covered by the relation Pierce; draft signed off the same day.
