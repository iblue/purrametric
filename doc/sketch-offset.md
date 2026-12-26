# Offset of what a sketch holds

**Status:** built (2026-12-26), to be signed off.

Offset Entities takes faces, edges and curves outside the sketch ([sketch-outside.md](sketch-outside.md), The side of an offset) and what is drawn in the open sketch itself. This document is about the second.

## Goal

What the user has drawn is offset by a distance, of whatever kind it is, and the offset goes along wherever its curves go.

## Principle

**1. An offset is what its curves say.** It is a derivation whose sources are entities of the sketch ([`Derivation::own`](../kernel/crates/sketch/src/derivation.rs)). One algorithm yields every offset, of the sketch and of the model ([`Derived::offset`](../kernel/crates/sketch/src/offset.rs)): chains, moved with round joins. Its curves are geometry of the derivation, changed through their curves or through the distance, until the user edits one of them: then that one is the user's, and the rest goes on following, as with an offset of the model ([what the user takes over from an offset](sketch-outside.md#what-the-user-takes-over-from-an-offset)).

**2. It adds no freedom and takes none.** The points and radii of an offset are unknowns of the solver, held to the curves they follow from, one equation per unknown. So a relation or a dimension may stand between a curve and its own offset, or on the offset alone, and moves whatever it can: a radius on the offset of a circle drives the circle.

**3. Exact where a sketch has a kind for it, else fitted with a bound.** See the first table. The fit is refined until it lies within the linear resolution (10⁻⁵ mm) of the parallel, which is measured on the fit and not assumed.

**4. No fold, ever.** Where the distance reaches the radius of curvature on the side of the offset, the parallel has a cusp and runs back; where the two sides of a narrow neck pass each other, it crosses itself. Both are refused with `NotOffsettable` and the name of the curve. A drag or a dimension that would lead there is refused as every one without a solution is: a drag stays where it last was possible.

**5. The side belongs to the curve.** It is found once, when the offset is made, by the rule for curves taken on their own: a closed chain moves outward, an open one to the left of its first curve. Then every curve keeps it as left or right of its own direction. So the side does not turn over when a chain is opened, a curve is split, or its first curve is deleted.

## Kinds

| Kind | Offset | Exact |
|---|---|---|
| line | line | yes |
| arc, circle | arc, circle about the same centre | yes |
| ellipse, arc of an ellipse | fixed curve | fit; exact where it is a circle |
| conic | fixed curve | fit |
| spline through points, open and closed | fixed curve | fit; exact where it is a line |
| spline by control points, every degree, open and closed | fixed curve | fit; exact where it is a line |
| curve taken from outside (Convert, silhouette, cut) | as its kind | as its kind; it follows the model |
| offset of an offset | as its kind | follows the first offset |
| image of a pattern or of Mirror | as its kind | follows the image |
| copy on another turn of a Surface Sketch | stands for its original | as its kind |
| text | refused, `NotOffsettable` | its strokes are curves of the text, not entities: there is nothing for a stroke of the offset to be named after |
| point, plane | refused, `NotOffsettable` | they have no side |
| a curve that ends on its own offset, straight or through other offsets | refused, `OffsetOfItself` | it would follow from itself |
| any kind in a 3D sketch | refused, `PlanarOnly` | a curve in space has no side |

## Joints

| Where two curves of the offset meet | What the offset has there |
|---|---|
| tangent | the two parallels meet at the moved point |
| a corner that opens on the side of the offset | an arc about the corner with the distance as radius |
| a corner that closes on that side | the parallels cut at their crossing |
| a corner that closes, whose parallels do not cross, or a piece that would be cut back to nothing | refused, `NotOffsettable` |
| a point that more than two of the curves share | the chains end there |

## How it follows

What holds a point, while the solver looks for a solution:

| Point | Held by |
|---|---|
| moved end of a curve | the end, and the distance along the normal there |
| inner corner | the distance from the one curve and from the other |
| centre | the centre, or the corner |
| middle of an arc | half way between its ends on its circle |
| radius of a circle | the radius and the distance |

A corner between a curve that follows and one the user took over is an inner corner still, held at the distance from both curves of the sketch. The curve taken over ends there and goes along with that end.

The distance from a curve is taken at a place that keeps its share of the curve while the solver runs. That is exact to the first order, wherever the place is; the solve ends on the exact parallel because the offset is computed anew where the solve ended, and the solve goes on from there until every equation holds on it. Where only ends are held, the first solve is the last. Where something lies on the offset of a spline (a point on it, a tangent), each round leaves about the square of what was off; after 8 it is `NotConverged`.

| Edit | The offset |
|---|---|
| drag, dimension, relation | follows |
| the distance (page of the offset, double click on it) | anew, with the names, IDs and constraints of what it still yields. What hangs on the offset goes along, a curve of it that the user took over included, and the curves it is of stay where they are, unless the constraints leave no other way |
| split, trim | of the pieces, on the same side |
| fillet, chamfer of a corner between two of its curves | has the parallel of the new piece too |
| a curve is deleted | without it, with the constraints on its parallel gone; with the last curve the offset goes |
| trim, extend, split, a corner tool, an edit of a spline on one of its curves | without it: the curve is the user's, a parallel that was fitted a spline by control points. The others go on following, and it does not come back with a drag, another distance or a cut of its source |
| delete one of its curves | the whole offset goes, as every derivation |
| break the link | stays where it is, fixed |
| copy of the sketch, copy and paste | is one of the copied curves |

## What it costs

A solve of a sketch without such an offset does nothing more. With one, each solve computes every offset before and after: a fit per curve that is no line and no arc, and a search for crossings of the curve and of its parallel with themselves. The equations hold one curve per end of a yielded curve.

## Files

A derivation has the additional field `own`: the entities, each with `isLeft`. It is written only where there are some, so other files stay as they are; an older kernel refuses a file with it, as every field it does not know, and the version of the format stays.

## Not included

- An offset of a text, and one in a 3D sketch.
- An offset whose curves come partly from the sketch and partly from the model: two offsets do it.
- In a Surface Sketch the offset of a curve that closes around the Faces ends at two points a whole turn apart, not at one point and its copy, so it bounds no region.
- Crossings between the parallels of different curves of one chain that are not neighbours are not searched for, in the offset of the model as well: a narrow channel between two lines, moved inward by more than half its width, gives an offset whose sides have passed each other.
