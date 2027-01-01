# Free ends of a wall

How a skin and a wall end at a Vertex of the boundary of a sheet where two Faces cut into each other and the wall over one of them ends before the wall over the other. The code is the module `skin/free_end.rs` in `pm-operations`; [edge-ends.md](edge-ends.md) holds the ends beside rims that do not lean, [hollow.md](hollow.md) the rest of the skin.

## Principle

The wall over a sheet is the union of the points on the normals of each Face up to the thickness. Everything below follows from it: where the wall over one Face has ended at its rim, the wall over the other stands free, and its side there is the surface of its own normals along the old Edge.

The alternative was to cut the wall that goes on back to where the other ends. It takes material away that belongs to the wall, and its result jumps where the lean of the rim goes to zero.

## Which wall ends first

Let the two Faces share an Edge that ends at the Vertex V of the boundary, and let each have one boundary Edge there, its rim. The side over a rim is the surface of the normals of its Face along it. The image of each rim meets the offset of the other Face in a point.

| The point of the first rim, seen from the side over the second | The point of the second rim, seen from the side over the first | Result |
|---|---|---|
| over the Face | beyond the rim | the first Face stops, the second goes on |
| beyond the rim | over the Face | the second Face stops, the first goes on |
| anything else, also within the tolerance | | refused, unless one point ends both |

The point of the Face that stops is A, the end of the new Edge. The decision does not depend on the order of the Faces.

## How the free part ends

The side over the Face that stops cuts the offset of the Face that goes on, from A. X is the place where the image of the old Edge on that offset reaches the side, I the image of V on it.

| X | Edges of the offset from A | Closing of the wall |
|---|---|---|
| nearer to I than the shortest Edge the tolerance allows | A to I; the tolerance of I takes the distance of X | the line from V to I |
| inside the Edge | A to X, then the image of the Edge from X to I | a Face over the Edge between V, X and I, on the normals of the Face that goes on |
| behind V | A to P, where the image of the rim of the Face that goes on reaches the side; that image ends at P | the two sides meet in the Curve from V to P |

At a right angle between the Faces the Curve from V to X runs along the rim of the Face that stops. That rim is divided at X, and its piece up to there bounds the Face over the Edge.

A Face over the Edge whose Edges would be shorter than their tolerance allows (`MIN_FEATURE_FACTOR`) does not come to be: this is the first row, with the distance in the tolerance of the Vertex. Where that would exceed the largest local tolerance, the end is refused.

## Both rims lean back

Each rim may lean its own way. Where both lean back over the Edge, the wall over the Face that stops stands free as well, close to V: a wedge of it, the **flap**, lies beyond the side over the Face that goes on. Let J be the image of V on the offset of the Face that stops, Y the place where the image of the old Edge there reaches that side, and Q the place where the image of its rim does, between J and A.

| Face | Corners |
|---|---|
| a second piece of the offset of the Face that stops | J, Y, Q |
| on the side over its rim | V, J, Q |
| over the Edge, on the normals of the Face that stops | V, J, Y |
| none, but cut out of the side over the Face that goes on | V, Y, Q |

The flap touches the rest of its wall at V only. It is therefore a part of the wall and not of the skin: Offset Surface, which builds the skin alone, refuses such a sheet. At a right angle between the Faces the Curve from V to Y runs along the rim of the Face that goes on, which is divided at Y.

| Rim of the first Face | Rim of the second Face | Result |
|---|---|---|
| leans back | across the Edge or forward | one Face over the Edge |
| forward | forward, by another slope | the two sides meet in a Curve |
| leans back | leans back, by another slope | one Face over the Edge and the flap |
| any | the same slope | one line ends both; where both lean back the two free parts meet along that line and the end is refused |

## What is refused

| Case | Error, always with the Vertex |
|---|---|
| both rims lean back alike, so that Q meets A, or an Edge of the flap is shorter than its tolerance allows | `OverlapsAtRim` |
| both rims lean back, for Offset Surface | `OverlapsAtRim` |
| Y lies inside the Edge and X does not | `OverlapsAtRim` |
| more than two Faces around the Vertex | `OverlapsAtRim` |
| an image of V lies beside the side over a curved rim, beyond the end of that rim, where the side does not run on | `OverlapsAtRim` |
| the Edge of the flap from V to Y leaves the side over the Face that goes on, as beside a rim that bends within the thickness | `OverlapsAtRim` |
| X or P lies beyond the far end of its Edge | `OverlapsAtRim` |
| a cut has no Curve between its points | `OverlapsAtRim` |
| the normal of the Face that goes on leaves the wall over the other, as at an acute angle | `OverlapsAtRim` |
| a second wall on the other side of the sheet, whose mitre ends in a Face of its own | `VertexSplits` |

The view marks the Vertex.

## Costs

Per free end three sides over an Edge, at most three places of a Curve on a side and two sections of Surfaces; a flap one more side, one place and three sections. Vertices without a free end pay nothing beyond the test for one point that ends both.
