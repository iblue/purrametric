# Offset within a sketch

**Status:** built (2026-12-27), to be signed off. The user decided the link: an offset follows its source until it is edited.

This document specifies Offset Entities for curves drawn in the same sketch: what is offset, how the offset follows its source in every solve, and what becomes of it when either is edited. The offset of objects outside the sketch, its side and what the user takes over from it are in [sketch-outside.md](sketch-outside.md); the patterns, whose instances follow in the same way, in [sketch-mirror-pattern.md](sketch-mirror-pattern.md); splines in [sketch-spline.md](sketch-spline.md).

## Goal

1. **Every curve of the sketch has an offset**, of the same command and with the same page as an edge of the model: lines, arcs, circles, ellipses, conics, both kinds of splines, and chains of them.
2. **The offset follows at once**, also while the source is dragged. Its distance is changed with a double click, as that of every offset.
3. **It is geometry like any other:** it bounds regions, and relations and dimensions on it hold. One that pulls the offset moves the source, since the two are one shape.
4. **A curve of it that is trimmed, extended or reshaped is the user's from then on**, and the rest goes on following ([sketch-outside.md](sketch-outside.md#what-the-user-takes-over-from-an-offset)).

## Principle

**1. One kind of offset.** It is the derivation every offset is, with the same yield (`Derived::offset`), the same names, the same distance and the same record of what was taken over. Only its sources are entities of the sketch (`Derivation::own`) instead of references out of it.

**2. What it yields follows, it is not fixed.** What comes from outside is held by the solver where the model has it. What comes from the sketch moves with it, as an instance of a pattern does. So its points and entities are marked as what follows (`SketchPoint::follows`, `Entity::follows`) and do not count as taken from outside.

**3. A point that nothing holds has no unknowns.** The yield is taken anew from the solved sources and put where it lies then. An offset nobody hangs anything on costs the solver nothing.

**4. A point that something holds has unknowns and rows of its own**, owned by no constraint, so that a relation the source cannot fulfil is the one reported:

| Point of the offset | Rows | It moves with |
|---|---|---|
| a corner cut back between two sources | its signed distance from each of the two is the distance of the offset | the points of both, by how the curve changes at the foot |
| a free end, or the end at a round join | it lies at the end of the source, moved along the normal there | the points of the source, by how its end and its direction there change |
| the point of a tangent corner | as a free end of the first of the two | the same |
| the centre of an arc or a circle | that of the source | that point |
| the centre of a round join | the corner of the sources | that point |
| the middle of an arc | on the arc, halfway between its ends | the points of the arc |

The radius of an offset circle is that of the source and the distance.

**5. The parallel of a freeform curve has no unknowns of its own**, but it is not a fixed curve to the solver either: held as it was drawn, it would lie beside its source as soon as that moves.

| What is asked of the parallel of an ellipse, a conic, a spline or a fixed Curve | What happens |
|---|---|
| a point on it | the point lies at the distance from the source, by the same row as a cut corner; exact in every solve |
| dragging it | all points of its source go along with the pointer, and it with them |
| an offset of it | the parallel of the first curve by the sum of the distances |
| any other relation, a mirror, a pattern of it or along it | refused with `FollowsSource`: these take a curve by its points, and it has none. Once the link is broken, or the curve taken over by an edit, it is a spline by control points and takes them |

**6. After a solve the yield is taken again.** Where its structure is another one, e.g. a corner that turned the other way and has an arc now, the sketch is solved once more with the new points. Where that finds no end, or the offset does not exist any more, the edit is refused with `NotOffsettable` and the source it fails at; a drag stops at the last place that had one.

**7. Offsets are settled in the order they were made**, after the patterns they are taken from, so that an offset of an offset finds its sources as they are now. None can be taken from what follows from it: the edit is refused with `OffsetOfItself`.

## Cases

| What happens to a source | What becomes of the offset |
|---|---|
| it is moved, dragged or reshaped, a spline point is inserted, a spline is converted or its degree is raised | it follows |
| it is split | both pieces are sources; of an image of a pattern whose seed is split, the images of the pieces |
| it is trimmed or extended | it follows the new extent; a piece trimmed out of the middle leaves two sources |
| it is cut at an image of its own offset | the cut ends at a point of its own, as nothing follows from itself |
| a corner of the chain is rounded or chamfered | the arc or the line is a source too, so the offset has the corner as well |
| it is deleted | its curve of the offset goes with it, or becomes the user's where something of the user uses it; the last one takes the offset with it |
| it cannot be offset by the distance any more | the edit is refused with `NotOffsettable` |

| What is done to the offset | What happens |
|---|---|
| its distance is changed | it moves with what hangs on it, e.g. a curve of it that the user took over; the source stays, unless a relation or a dimension leaves no other way |
| a relation or a dimension on it | holds; the source moves where it has to; on the parallel of a freeform curve only a point (principle 5) |
| dragging a curve or a point of it | the source moves; a dragged circle or arc grows with its source |
| dropping a dragged point on it | the point snaps to it like to any curve, but not to the offset of its own curve, which goes along; nor does a point of the offset snap to what this is taken from |
| Trim, Extend, Split, a corner tool, an edit of a spline | the curve is the user's, the rest follows |
| the link is broken | all of it is the user's |
| an offset, a mirror image or a pattern of it | follows it, but for a mirror image and a pattern of a freeform parallel (principle 5) |
| the pattern whose step or instance it is taken from is dissolved or removed | dissolved, the step stays and the offset with it; removed, the offset of an instance goes with that |

| Selection | Offset |
|---|---|
| curves of the sketch | one offset of them |
| objects outside the sketch | one offset of them, as before |
| both | two offsets with the same distance, one of each, as the one follows the sketch and the other the model |
| a point, a text, a plane | refused |

## In the file

The derivation of an offset has its sources as `own`: the name of each entity and the side of it the offset lies on. The field is additive, a file without it has offsets of objects outside the sketch only, and the version of the format stays.

A few files say the side the other way round, as `isLeft` instead of `right`: the app wrote them on 2026-12-26 and 27 with another build of this command. They are read, and written with `right`. That build also let a relation or a pattern take the parallel of a freeform curve by its points, which principle 5 refuses. An offset of a file with a parallel that something takes so is held where it is when the file is opened, as one whose link to the model is broken: nothing moves and every relation holds, but the offset follows no more, and has to be made anew to follow again.

## Keys of points that several curves use

A point can serve several curves in different ways: a line starts at the centre of a circle, an arc has the end of a line as its middle. Offset, each use moves another way, and one point cannot lie at both places. So the centre and the middle keep the key of their point only where nothing else uses it; otherwise they are keyed `Center` and `Mid` by their curve.

## Open points

- [ ] A pattern along the parallel of a freeform curve, a pattern and a mirror image of it, tangency with it, without breaking the link.
- [ ] An ellipse arc and a conic, drawn or as parallels, cannot be extended.
- [ ] An offset of an offset whose first one is cut back at a corner beside a freeform curve: the end of the second is taken from the end of the first curve instead of the cut. Settling after the solve notices and refuses with `NotOffsettable`.
- [ ] At a corner so sharp that the moved curves cross only beyond the ends of the chain (a few degrees), the nearest crossing can lie on the continuation of a curve on the far side, and the offset runs out there instead of being refused. This is a rule of the offset of a chain (`chain_offset`), which Offset Entities on edges of the model and the walls of thin features share.
- [ ] Where the two sides of a narrow neck pass each other, far from any bend, the parallel crosses itself, of one spline as of a chain of lines. It is made as it is, and its regions end at the crossing; it is neither refused nor cut there.
- [ ] The parallel close to a cusp takes several hundred control points when it is taken over.

## Cost

A parallel of a freeform curve takes 1 to 13 ms (splines through 3 to 10 points, test build), which is taken once per solve and once per step of a drag. The last yield is remembered with where its sources lay, so an edit that moves none of them takes no parallel anew (31 µs for an empty edit of a sketch with one offset); a step of a drag of a spline with an offset takes 3.5 ms. Lines, arcs and circles are closed forms.

A distance that reaches the smallest radius of curvature on its side has no parallel: the closed spline through (0, 0), (10, 6), (22, 3), (35, 12) turns with a radius of 0.2 mm at its ends and is refused from there on, rightly.
