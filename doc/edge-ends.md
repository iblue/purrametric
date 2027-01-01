# The end of a sharp Edge in an offset

In force since 2026-12-24 for [Offset Surface and Thicken](surface-features.md#offset-surface-and-thicken), [Hollow](hollow.md) and [Move Face](local-face-operations.md). In `pm-operations`: `skin/mitre` (where the offsets of the Faces end), `skin/step` (the end of a step), `thicken` (the wall between two offsets) and `ruled` (the side over an Edge).

## Goal

One rule for all features that offset Faces: where the new Edge between the offsets of two Faces ends if nothing goes on beyond the end of the old Edge, and what closes the corner there. Nothing is built that the definition does not give. Where the rule does not cover an end, the operation is refused with the Vertex.

## Principle

**Every point of an offset lies above the Faces: at the distance on a normal of a Face, or, over a sharp Edge whose Faces part on that side, on the offsets of both, each run on until they meet. The offset ends where the normals of the Faces end.**

Four consequences:

1. The new Edge over an Edge whose Faces part is as long as the Edge. It ends in the plane across the Edge at its Vertex.
2. No image of a boundary Edge runs on beyond its end, except inside that plane. Of a Surface nothing is asked but the strip up to the new Edge, and of a boundary Curve nothing beyond its data.
3. Where two offsets cut into each other, each is cut only where the other one is. An offset that has ended cuts nothing any more.
4. An offset that comes out in two parts gives two sheets. No part is dropped, and no size decides.

The names in the tables: E is the Edge between the Faces T and W, V its Vertex at the end in question, P_T and P_W are the ends of the normals of T and W at V (the images of V), and the **tip** is the point of the new Edge in the plane across E at V.

A boundary Edge that leaves V is **flat** beside E where it and the normals of its Face along it lie in the plane across E. The side over it then lies in that plane, and its image runs through the tip. It is the usual case: the end of a fold cut at a right angle.

## At the boundary of a sheet

### The Faces part

The wall over E ends in its **mitre**, the quadrilateral V, P_T, tip, P_W in the plane across E. The offset of T has an Edge from the tip to P_T there, that of W one from the tip to P_W.

| The boundary Edges beside the mitre | The Faces in the plane |
|---|---|
| none is flat | the mitre, a Face of its own |
| one is flat and leaves V on the side of its Face, so that its image runs on to the tip | the side over it, which takes the mitre into its Face |
| one is flat and leaves V on the side of the mitre, so that its image ends at the tip before its own end | the side over it covers its half of the mitre and faces into it; the other half, V, tip, P, is a Face of its own |
| both are flat | the two sides, which meet in the line from V to the tip |

**Where the wall meets the mitre again.** The wall over E and the walls over T and W meet in the mitre only. Seen from P_T, the offset of T goes on beyond E by a strip up to the new Edge, a quarter of the turn around P_T that ends in the mitre. Two walls share a part of space, and the outer boundary is no longer made of the Faces of this rule, where

- the boundary Edge of T, or its image on the offset, leaves V over that strip. Both are asked, because the side over a boundary Edge of a curved Face turns between them: the Edge may leave V beside the strip and its image over it;
- the strips beyond two Edges of T share a part of the turn, which is the case where T has more than half the turn between them.

Such an end is not covered: `OverlapsAtRim` with V.

V tells only how the boundary Edge leaves it. One that leaves V beside the strip, by however small an angle, leaves a wedge open between the mitre and the side over it, and both stand where this rule puts them. Where it bends over the strip farther on, the finished Body shows it: Thicken asks which Faces cut each other (`Crosses`, with the two), and the check at the end of every feature finds the boundary of an offset Face that crosses itself (`LoopsCross`).

With more than two Faces at V each Edge between two of them has its own row. A Face between two such Edges ends in the planes across both, with its image of V between them. An Edge whose Faces have one normal at V is no such Edge: its Faces share their image of V.

### The Faces cut into each other

Each offset lies above its own Face only. Beside E both are cut in the new Edge, which ends where the first of the two offsets ends. The other one goes on from there, up to the side over the boundary Edge of the Face that has ended.

A Face **stops** in the plane across E where its boundary Edge is flat and the image of that ends at the tip before its own end. It **goes on** beyond the plane where the line in the plane from its image of V to the tip lies above it. It **hands on** to the Face X across its other Edge at V where the two have one normal at V, that line runs along the image of their Edge, and X goes on beyond the plane.

| T and W | Their ends |
|---|---|
| both stop | both offsets and the new Edge end at the tip; the two sides lie in the plane and meet in the line from V to the tip |
| W stops, T goes on | the new Edge and the offset of W end at the tip; the offset of T has a new Edge in the plane from the tip to P_T and goes on beyond it. The side over the boundary Edge of W ends at that new Edge. The usual case: the top of a plate and one of its sides beside a rounded corner |
| W stops, T hands on to X | the new Edge, the offset of W, that of T and the image of the Edge between T and X end at the tip; the offset of X has the new Edge in the plane from the tip to its image of V and goes on beyond it. The usual case: a side that goes on in a round tangent to it, the Edge between the two at a right angle to E |
| both go on, and the images of both boundary Edges meet the new Edge in one point | that point. Checked by places: every piece of an image between that point and its own end lies above the other Face, and in the side over the other boundary Edge where the image runs on |
| one ends beside a side that leans out of the plane across E | the wall over the other stands free beyond the end: [free-ends.md](free-ends.md), with the cases that are refused |
| anything else | not covered: `OverlapsAtRim` with V |

The last row holds the case in which the Edge between T and X leaves V before the plane: the new Edge crosses its image and goes on between W and X. Its sections come with the arrangement of all offsets and sides (below, "Limits"). In the row before it the boundary is the section of the offset of one Face with the side over the other: a Curve between Faces that are no neighbours in the sheet.

### The wall between the offsets

The side over a boundary Edge is the Surface that its normals sweep, C(t) + s · n(t), over the part of the Edge that has an image on either side ([ruled-side.md](ruled-side.md)). It does not lean towards the end of an image that was cut or run on: what the mitre and the cut leave at its end closes it.

Where W stops and T goes on, the line from V to P_T ends the side over the boundary Edge of W:

| The line from V to P_T, seen from the boundary Edge of W | The side over that Edge |
|---|---|
| leaves the Edge into the side (T and W stand at an obtuse angle on the side of the wall) | begins at V and runs along the line |
| runs along the Edge (a right angle), and that Edge is one of the Body because the wall stands on one side of the sheet only | begins at P_T: the Edge is divided there, and its piece from V to P_T bounds the side over the boundary Edge of T |
| leaves the side beyond W (an acute angle), or ends beyond the Edge | not covered: `OverlapsAtRim` with V. The wall over T passes W there |

**A wall on both sides.** T and W part on one side of the sheet and cut into each other on the other. The two ends fit together where a side takes the mitre into its Face on both sides of the sheet: one line then runs through V from the end of one normal to that of the other. A mitre that is a Face of its own has a corner at V, which lies inside the wall then: `VertexSplits`.

## At the end of a step

A step is a smooth Edge whose Faces T and W move by different distances (Hollow, Move Face). At its end stands a third Face X, with a sharp Edge to T and one to W; both run through the Vertex in one line, so the planes across them are one plane Π. The step Face ends with the normal of the Vertex, in a ruling from P_W to P_T in Π. Both new Edges end in Π as well, at their tips.

| The two tips, seen from P_T into T and from P_W into W | What ends the step Face |
|---|---|
| none lies before its Edge, one lies beyond it | the ruling. What lies in Π between it and the offset of X is a mitre, a Face of its own |
| the same, and the step Face itself lies in Π | the offset of X: the step Face takes the mitre |
| none lies beyond its Edge | the offset of X, which cuts the step Face |
| one lies beyond and one before | the rule of steps as it was: an Edge ends where it meets the image of the step on its Face, and the line between two such ends belongs to the Face and to the step Face |

## Limits

| What | Refusal | What it needs |
|---|---|---|
| Faces that cut into each other at an end beside a side that leans, in the cases [free-ends.md](free-ends.md#what-is-refused) lists, or at an Edge that does not lie at the rim of the fan of V | `OverlapsAtRim` | the arrangement of the offsets with the sides over the boundary Edges |
| the wall over a Face that passes the Face beside it at V (an acute angle) | `OverlapsAtRim` | the same |
| a wall that meets the mitre of the wall beside it again | `OverlapsAtRim` | the same |
| a mitre that is a Face of its own beside a wall on the other side of the sheet | `VertexSplits` | a corner of the mitre inside the wall is no corner: the union of the walls of both sides |
| a boundary Edge that turns back along the mitre (its interior angle is 270°) in a thickened sheet: two sides lie on each other in a triangle | `Crosses` | the same |

`OverlapsAtRim` is no statement that the offset does not exist. It exists by the principle.

## What it replaces

Until 2026-12-24 the image of a boundary Edge ran on along its Curve until it met the new Edge, and where the two at a Vertex met it at different places, a new free Edge of the Face that reached farther joined the two points, with a cone or a triangle between it and V. The side was the Surface between the images by equal shares of their ranges and leaned towards their ends. Three things were wrong with it, each measured:

- **It covered what lies above no point of the sheet.** The free Edge lay beyond the rim of its Face, and the boundary Curve was asked beyond its data. At a rim that turns away from the Edge, an arc for instance, there was no such point at all. 148 of the 253 open bugs of Offset Surface and 90 of 195 of Thicken had such a rim.
- **It leaned.** Of a plate with round corners, top and one side thickened by 0.41, the side stood 0.104 mm beside the normals.
- **It left out what lies above the sheet.** Where the Faces cut into each other, one image ran on along the new Edge over a place where the other offset had ended:

| Sheet | Distance | Area of the Faces without an image | Farthest from the offset |
|---|---|---|---|
| bug 752cb6ecc1e2 | 0.6 | 1.59 mm² | 0.599 mm |
| bug 99906896875f | 5.02 | 58.3 mm² | 2.46 mm |
| bug 5223ffc0a717 | 0.94 | 8.40 mm² | 1.17 mm |
| the rim at a shallow mirrored join | 5 | 9.17 mm² | 3.11 mm |
| report 202059, turned to the other side | 5 | 3.36 mm² | 4.98 mm |
