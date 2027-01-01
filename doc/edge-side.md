# The side of an Edge

When is an Edge convex, when concave, and when neither? A Fillet, a Chamfer, an Offset and a Boolean decide on it which Face grows, where a band ends and whether a Vertex splits. This document holds the one rule they share. It is implemented by `convexity` and `joins_smoothly_at` in [convexity.rs](../kernel/crates/face-algorithms/src/convexity.rs) (`pm-face-algorithms`).

## The rule

**An Edge has a side only over a size.** The size s is how far what is made at the Edge reaches beside it: the radius of a round, the lever of a chamfer, the distance of an offset. By the angle α by which its two Faces turn against each other about the Edge they part over that size by α · s. An Edge may be off by `MAX_LOCAL_TOL` (0.001 mm), so:

| α · s | the Edge is | what an operation does |
|---|---|---|
| ≤ 0.001 mm, or the Edge is stored as smooth | without a side (`Smooth`) | goes over it as over a smooth Edge: it is no rim, no crease and no corner |
| > 0.001 mm, the Faces bend outwards | convex | the case of a convex Edge |
| > 0.001 mm, the Faces bend inwards | concave | the case of a concave Edge |

It is the rule for directions of the whole kernel (the angle times a lever against a tolerance) with the lever of the operation and not that of the Faces. A round of 1 mm has no use for the fact that two Faces of 100 mm part by 0.01 mm at their far ends.

**The angle is the turn about the Edge.** Where the Edge lies on the intersection of its Faces, both normals are perpendicular to it, and α is the whole angle between them. An Edge holds its Faces only within its tolerance, though, and within that they can part along it as well. Two fills with a common side lie 9·10⁻⁵ mm apart half a millimetre before the Vertex where they meet. Their normals lean against each other by the slope of that gap: 3.6·10⁻⁴ rad along the Edge, against 6·10⁻⁵ rad across it. The lean opens no wedge and moves no contact point of a round across the Edge. So `opening` measures α seen along the Edge, for its size and for its sign. With the lean counted in, the angle would not pass zero where the Faces turn from one side to the other, but jump there.

**Why the sign of the angle alone does not do.** Two Faces that join almost tangentially (a rebuilt Face, an imported Body, a loft along guides, knitted Faces) have normals that differ by the error of their fits. The sign of that difference changes from place to place and from fit to fit. An operation that reads it takes a smooth joint for a rim at one place and for a foot at the next.

## Which size

| Who asks | The size |
|---|---|
| Fillet: joints of a chain, change of support, rims and walls beside a band, corners | the radius of the piece or the chain; at the growth of the Faces of a whole sheet the largest radius of its pieces |
| Chamfer | the lever of the chain; at a corner with a triangle the diagonal of the solid that is cut there |
| Offset, Thicken, Hollow: is an Edge its image | the distance, where both Faces take the same one |
| Offset, Thicken, Hollow: which Face covers a place, where a corner ends | the longest move of the place under the two Faces |
| Hollow: beyond which Edges an image goes on, where the wall ends ([hollow.md](hollow.md#the-walls-as-a-set-of-points)) | the largest thickness of the wall, the same for every Edge: an Edge between two opened Faces has a side too |
| Boolean: the wedge at a seam | the length of the seam, the lever of all its directions; a Boolean makes nothing at the Edge that has a size of its own. An Edge without a side is flat there, and the normals of both Faces must agree on the side of the piece |
| who makes nothing of a size at the Edge (which features stand on a Face, which Loops are holes) | the diagonal of the box of the Edge (`middle_convexity`) |

**What does not ask for a side.** `opening` is the measured angle with its sign. It is for searches and lengths: the place at which an Edge turns from convex to concave, the radius of a round given by its width, the lengths of a chamfer. The Edge that a round is made on is compared by it with its own tolerance and not with 0.001 mm: a band there ends where it is narrower than the Edge is known, and an Edge built by the kernel is known better than an Edge may be off.

## An offset over an Edge without a side

The two images of such an Edge part by α · d, at most 0.001 mm. The line in which the two offsets cross exists, but it lies α · d / 2 beside the images only where the Faces are planes; where they are bent, the angle changes along the Edge and the line runs away from it or does not exist. So the image is the new Edge, as at a smooth Edge. This holds where the two offsets stay within the linear resolution of each other over the parting (α · α · d ≤ `LINEAR_RESOLUTION`, 0.00001 mm, the bound included): there the line is not known any better than the image. A sharp Edge moved by less than 0.001 mm has no side over the distance either, but its offsets cross at a known line, and it goes on there. Its Vertices lie in the middle of the images under both Faces and hold them in their tolerance ([hollow.md](hollow.md), one Vertex for corners that end within 0.001 mm of each other).

The Curve is the image under one of the two Faces, with the feet of its points on the offset of the other. Such feet can lie up to α · d beyond the Edge, and not every Surface goes on there (a loft ends with its guides, see [loft-guides.md](loft-guides.md)). The cases, in this order (`edge_plan`):

| The offset that goes on beyond the Edge | The new Edge | Its tolerance |
|---|---|---|
| that of the second Face | the image under the first Face | second order: d · (1 − cos α) and the fit |
| only that of the first Face | the image under the second Face | the same |
| none | there is none, the operation fails with `EdgeLost`. A rebuilt Face goes on beyond its Edges, so this needs two lofts that both end at the Edge and were not made as one | |

Where such an Edge ends on the boundary of a sheet, the side Faces of a Thicken close at the shared Vertex. The line from the old Vertex to it lies off the side of either Face by up to α · d / 2, within the tolerance of the new Vertex, and is measured against that one and not against the tolerance of the old Vertex ([ruled-side.md](ruled-side.md)).

Over a longer distance the Edge has a side again, and the offsets cross ([hollow.md](hollow.md)). Example: two walls that turn by 0.0003 rad keep their Edge at a distance of 2 mm (0.0006 mm) and cross at 5 mm (0.0015 mm).

## Related rules

- The flag `smooth` of an Edge is a property of the Body and not of an operation. Its lever is the diagonal of the boxes of both Faces and its tolerance that of the Edge (`joins_smoothly_along`); a [rebuilt Face](freeform.md) sets it.
- Whether a chain of a Fillet goes on over a kink of its guide is decided by angles of their own (the propagation), not by the side of an Edge.
