# Edges between nearly tangent Faces in an offset

Where the new Edge of a skin lies when the two Faces beside it are tangent, or nearly so, at a place of the Edge and part elsewhere. The code is `crease_kind` in the module `skin/kind.rs` of `pm-operations`, `BisectorCurve` in `pm-geometric-algorithms` and, for the Vertices, `skin/shallow.rs`. The rules of the skin that uses it are in [surface-features.md](surface-features.md#offset-surface-and-thicken), the Edge that keeps its image is described in [hollow.md](hollow.md).

## Principle

Two Faces with the unit normals n₁ and n₂ at a place p of their Edge, offset by one distance t, meet beside p. For Planes the place is exactly

q = p + t · (n₁ + n₂) / (1 + n₁ · n₂)

and for curved Faces q lies off both offsets by the second order. q is defined for every angle except that of a Face that turns back onto the other, also for the angle 0, where it is the image of p. The crossing of the two offsets, by contrast, is determined only to the accuracy of the Faces over the sine of the angle between them: at a small angle the place found may lie far from the true one, and at the angle 0 there is none.

So q is where the search for the new Edge starts at every place. A crossing that is well determined is refined from it and stays the crossing. Where it is not, q itself is the place, and its measured distance from the two offsets goes into the tolerance of the Edge.

## Which Curve an Edge gets

Let k be how far the two Faces are known to lie from each other along the Edge: the deviation of the Curves of its Lanes from its own, at least the linear resolution. It is not the tolerance of the Edge, which may come from what the Edge was knitted or trimmed with. A place is **open** where the Faces, by the angle between them and the difference of their curvatures across the Edge, stay within k of each other for longer than the largest tolerance of an Edge.

| The images of the ends under the two Faces | The image under one Face, against the offset of the other | Places | New Edge |
|---|---|---|---|
| part along the whole Edge by no more than an Edge may be off, and by that times the angle by no more than the linear resolution | on it | any | the image: the Edge has no side over the distance |
| agree at both ends | within what a plan may hold | any | the image |
| part at an end, or there is no end (a ring) | within what a plan may hold | one is open, or the angle changes its sign between two of them | the Curve between the images, through the places q |
| any | beyond it | one at which the images part is open, or the angle changes its sign | the Curve between the images |
| part, or beyond it | | none is open and the angle keeps its sign | the crossing of the two offsets |

The images "agree" within the tolerance of the Edge, and what lies within a tolerance of a limit counts as open: there the crossing is the less certain of the two.

On the Curve between the images the choice is made again place by place: at a place that is not open the point is the crossing refined from q.

## Where the Edges of a Vertex meet

Take the Faces around a corner that are joined by Edges that keep an image or are open at the Vertex, and all Edges between two of them.

| These Edges | The new Vertex |
|---|---|
| at least one is open | the point nearest the new Curves of all of them, each where it runs; its largest distance from one goes into the tolerance of the Vertex |
| all are images | the image of the Vertex |
| none: both Edges of the corner have a determined crossing | where the offsets of the Faces meet |

An Edge with a determined crossing takes part in the first row. Edges between nearly tangent Faces often run through a Vertex nearly in one line, and then they tell where it lies across that line only; the determined Edge tells where it lies along it. The offsets of three such Faces tell neither: their point moves by the accuracy of the Faces over the sine of the angle between them.

At a Vertex of the boundary of a sheet the images of the Vertex under the Faces are the ends of the images of the boundary Edges as well, and a wall ends there:

| The images of the Vertex under the two Faces of an open Edge | The new Vertex |
|---|---|
| farther apart than one Vertex holds | q, the tip of a mitre between the two images |
| within what one Vertex holds, and both boundary Edges lie in the plane of the two normals, so that their images end in q | q: no Face as narrow as the images lie apart comes to be there |
| within what one Vertex holds, anything else | the middle of the images, with half their distance in its tolerance |

A Vertex whose tolerance would exceed the largest local tolerance is refused with `VertexSplits` and named.

## What is refused

| Case | Error |
|---|---|
| the offsets of the two Faces of an Edge do not meet between its ends (a Plane that moves away from a round that shrinks) | Thicken: `FacesPart` with the Edge, the angle and the place at which the Faces turn most; elsewhere `EdgeLost` with the Edge |
| the Curve between the images cannot be fitted on the offsets | the same |

The view marks the Edge and the place.

## Costs

The kind of an Edge costs two normals and the second derivatives of both Surfaces at each of five places, and only for an Edge that is not stored as smooth. The Curve between the images costs two fits, with one refinement of a crossing per place of a fit.
