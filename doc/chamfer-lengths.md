# Chamfers measured from their Edge

**Status:** built. That such a chamfer is built where the opening of its Edge changes, and not refused, was decided while building without the user, to be confirmed ([fwpart-compatibility.md](fwpart-compatibility.md), "Decided while building without the user").

## Goal

A chamfer of two lengths, and one of a length and an angle, has these measures at every place of its Edge, whatever the Faces beside the Edge do there: however they turn against each other, whether that changes along the Edge or from one Edge of a chain to the next, and whether they are curved.

A chamfer of one equal distance is another thing: its size is the offset of a centre from both Faces, as for a round, and it stays as it is.

## Principle

The measures are taken from the Edge. In the plane across the Edge at each of its points E:

- A **length** is the straight distance of the contact point from E. The contact point is the first point of its Face at that distance, on the way over the Face away from the Edge.
- The **chamfer** is the chord between the two contact points.
- An **angle** is that of the triangle of E and both contact points, in the contact point of the given length. The other contact point is the first in which the chord at that angle meets the other Face.

Nothing else decides: no ball, no centre and no offset. On a plane a length is the length along the Face, so a caliper laid on the Face reads it. On a curved Face the straight distance and the length along the arc differ in the third order of the length over the radius of curvature; the straight one is what a cut at a set distance has, and it needs no integration along the Face.

In the code this is a cross section of its own, `BlendSection::EdgeChord`, beside the ball (`Ball`) and the chamfer of two offsets (`Chamfer`), which stays for equal distances and for what is read back from a Body without a record. The equations are in the module `blend_build::edge_chord` of `pm-geometric-algorithms`, the closed form between Faces that share a symmetry with the Edge in `Surface::fold`.

## Why no ball

Until now the two lengths were turned into two constant offsets of the Faces, those of a centre whose feet are the contact points. That is exact for one angle between the Faces. Where the angle changes the offsets were those of a right angle: 0.1 and 0.07 became 0.25 and 0.24 on an Edge of 142°. Two ways were open to keep the lengths: offsets that change along the Edge and are solved at each place, or contact points found without a centre.

| | Offsets solved at each place | Contact points found directly |
|---|---|---|
| Unknowns | the centre by the four places of both feet, and in an outer iteration the two offsets that give the lengths | the four places of both contact points |
| A length beside a flat opening | the centre runs away without bound: at an opening θ it lies ℓ / tan(θ / 2) from the Faces for equal lengths | nothing happens |
| One length far shorter than the other | one offset becomes negative where their ratio falls below \|cos θ\| at an opening θ beyond a right angle: the foot of the centre lies beyond the Edge | nothing happens |
| A Face more tightly curved than the offset | the centre lies beyond the centres of curvature, and its feet are no longer the nearest points: no solution, although both contact points exist | the length exists as long as the Face reaches that far |
| Where the measure is taken | in the plane across the Edge through the centre; the feet lie beside it where the Faces turn along the Edge | in the plane across the Edge |
| Derivatives along the Edge, which the fit of the band needs | of both offsets too, through the outer iteration | from one linear system |
| One length and an angle | a second outer iteration | one equation of the four |
| What reads the ball (reach of the strip, ends, sectors between bands) | keeps working where the centre exists | asks for the contact points, or for the point of the Edge as the origin |

The second way is built. The last row is its price: everything in the operations that asked for a centre was gone through. The strip of the band and what it takes away are told by the chord, its two contact points and the point of the Edge; the ends are found where the boundary of a Face is as far from the Edge as the contact point of its cross section there.

The equal chamfer keeps its offsets because they are its definition, and with them it can stand on whatever Faces its ball touches.

## Cases

| Case | What happens |
|---|---|
| The angle between the Faces changes along the Edge | The lengths, or the length and the angle, hold at every place. |
| The angle changes from Edge to Edge of a chain | One chain with one cross section; at the joints both bands have the same contact points. |
| The Faces turn by an angle that is constant along the Edge, both plane | The chamfer is the one of the two offsets, up to rounding. |
| The Faces turn by a constant angle, one of them curved | The lengths hold on the curved Face. The former offsets were those of the tangent planes at the Edge, which misses them in the second order of the length over the radius of curvature. |
| An angle, and the Faces turn by no more than it at a place, the other Face plane | Refused, `Blend.AngleMisses`: the chord runs along that Face or away from it, whatever the length. The first such place along the Edge is named. |
| An angle, and the chord misses a curved other Face at the asked length | Refused, `Blend.TooBig`: a shorter length meets it. |
| A Face bends back before the length is reached, or the two Faces cross before it | Refused, `Blend.TooBig`: no point lies so far, or the contact points pass each other. |
| The Edge bends more tightly than a contact point is far, on its inner side | Refused, `Blend.TooBig`: the band folds over itself. |
| The Faces become tangent at an end of the Edge | Refused, `Blend.CannotRunOut`: the chamfer keeps its lengths there and has no depth. |
| A chosen Edge goes on tangentially in an Edge that cannot carry the chamfer, e.g. since the Faces turn there by less than the angle | The chain ends at the joint, as for every blend, and what is found there caps it; refused with the reason of that Edge where nothing caps it. |

A limit is a proof about the size: a chamfer a little smaller is built, unless something else stops it.

### A contact point beyond the rim of its Face

The rules are those of every chamfer without a ball ([fillet-radius.md](fillet-radius.md)): a sharp rim is notched. Beyond a smooth rim

| The Face beyond | What happens |
|---|---|
| is the next support of the chain on the same side | The contact point goes on over it: the band of the next Edge stands there with the same lengths, and the two bands meet at the joint. |
| continues the surface of the Face | It goes on over it. |
| is any other Face | The chamfer keeps the chord it has on the two Faces of its Edge, and the Face beyond trims it. |

The last row is what the two lengths mean to whoever sets them: they are set on the two Faces of the Edge. Going on over any smooth skin would hold the distances from the Edge as well, but it can take away more than was asked: on a plate 0.5 thick with a small round at its lower rim, a chamfer of 1.0 down and 0.4 across would find its lower contact point on the underside, 0.87 inside the side, and cut the whole side off along a chord that leans the other way.

### At the ends

The band ends where the boundary of each Face passes its contact curve, also beyond the end of the Edge ([The end of a chain](fillet-radius.md)). For a chamfer measured from its Edge the walk along that boundary asks for each point: which plane across the Edge holds it, and does it lie nearer to the Edge than the contact point of that plane, or farther? The first place where it is as far is the cap point. No band is needed for that beyond the end of the Edge.

### Built again

A chamfer measured from its Edge is recorded with its lengths, or its length and its angle, and on which Face each of them lies. When a local operation changes the Faces beside it, it is taken out and built again with the same measures on the new Edge, whatever the angle is then ([local-face-operations.md](local-face-operations.md)). Mirroring swaps the sides, scaling scales the lengths and leaves the angle.

## What the shape check reads

The check of the finder measures each chamfer on the finished Body: the distances of the two contact curves from the old Edge, in the plane across it. The bands of its tolerance are wide (0.6 to 1.5 times the asked amount), so it does not see an error of a third.
