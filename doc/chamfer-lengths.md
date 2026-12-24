# Chamfers measured from their Edge

**Status:** built. That such a chamfer is built where the opening of its Edge changes, and not refused, was decided while building without the user, to be confirmed ([fwpart-compatibility.md](fwpart-compatibility.md), "Decided while building without the user").

## Goal

A chamfer of two lengths, and one of a length and an angle, has these measures at every place of its Edge, whatever the Faces beside the Edge do there: however they turn against each other, whether that changes along the Edge or from one Edge of a chain to the next, and whether they are curved.

A chamfer of one equal distance is another thing: its size is the offset of a centre from both Faces, as for a round, and it stays as it is.

## Principle

The measures are taken from the Edge. In the plane across the Edge at each of its points E:

- A **length** is the straight distance of the contact point from E. The contact point is the first point of its Face at that distance, on the way over the Face away from the Edge. The continuation of the Face behind the Edge holds a second point at that distance; it is never taken, however short the length is.
- The **chamfer** is the chord between the two contact points.
- An **angle** is that of the triangle of E and both contact points, in the contact point of the given length. The other contact point is the first in which the chord at that angle meets the other Face, on the way over that Face from the Edge.
- The Faces have to turn by more than the angle at every place of the Edge. Only then does the chord meet the other Face however short the length is, so that the chamfer comes to its Edge as its length gets shorter. A curved Face that turns by less can bend back and meet the chord farther away, but what it meets there is no chamfer of this Edge: on a rod cut obliquely, whose Faces turn by 38.4° at the lowest place of the rim, a chord that leaves the cut at 40° runs down inside the rod and meets the wall on its other side. A chamfer of 1 mm would take the rod apart down to its base.

Nothing else decides: no ball, no centre and no offset. On a plane a length is the length along the Face, so a caliper laid on the Face reads it. On a curved Face the straight distance and the length along the arc differ in the third order of the length over the radius of curvature; the straight one is what a cut at a set distance has, and it needs no integration along the Face.

In the code this is a cross section of its own, `BlendSection::EdgeChord`, beside the ball (`Ball`) and the chamfer of two offsets (`Chamfer`), which stays for equal distances and for what is read back from a Body without a record. The equations are in the module `blend_build::edge_chord` of `pm-geometric-algorithms`, the closed form between Faces that share a symmetry with the Edge in `Surface::fold`.

## Why no ball

Before, the two lengths were turned into two constant offsets of the Faces, those of a centre whose feet are the contact points. That is exact for one angle between the Faces. Where the angle changes the offsets were those of a right angle: 0.1 and 0.07 became 0.25 and 0.24 on an Edge of 142°. Two ways were open to keep the lengths: offsets that change along the Edge and are solved at each place, or contact points found without a centre.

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
| An angle, and the Faces turn by no more than it at a place | Refused, `Blend.AngleMisses`, whatever the length: from its contact point the chord starts along the other Face or away from it. The place where the Faces turn least is named. |
| An angle, the Faces turn by more, and a curved other Face bends away before the chord at the asked length meets it | Refused, `Blend.TooBig`: a shorter length meets it. |
| A Face bends back before the length is reached, or the two Faces cross before it | Refused, `Blend.TooBig`: no point lies so far, or the contact points pass each other. |
| The Edge bends more tightly than a contact point is far, on its inner side | Refused, `Blend.TooBig`: the band folds over itself. |
| The Faces become tangent at an end of the Edge | Refused, `Blend.CannotRunOut`: the chamfer keeps its lengths there and has no depth. |
| A chosen Edge goes on tangentially in an Edge that cannot carry the chamfer, e.g. since the Faces turn there by less than the angle or become tangent at its far end | The chain ends at the joint, as for every blend: a Face there caps it, or a flat end Face in the plane across the Edge closes it. Where neither can, it is refused with the reason of that Edge. |
| A contact point goes on over a Face that rises beyond the rim, e.g. an older inner round, and the chord leaves the Body | Refused, `Blend.WrongMaterial`: under a part of the chord there is nothing to take away. |

A limit is a proof about the size: a chamfer a little smaller is built, unless something else stops it.

An example of the last row is a flat Face that runs out between its Edge and the hollow round at the foot of a wall, as beside a countersink that reaches a rib. Towards the end of the Edge the flat Face gets narrower than the length, and the point at the length lies on the round. Once it has come about to the bottom of the round, the chord from there to the other contact point bridges the hollow and runs outside the Body, for 1.5 and 0.6 beside a round of 0.5 by up to 0.065. No chamfer has these lengths there. Before, one was built whose contact points came ever closer to the Edge, down to 0.16 instead of 0.6 and 1.43 instead of 1.5.

### Which Face has which length

The sides are those of the chain: `first`, or the length given with the angle, lies on the right of its direction, seen from outside the material, `second` on the left; `flip` exchanges them. The direction of the chain is that of the Edge given first among its Edges, and it is known before an Edge is checked.

| Edge | Its sides are read |
|---|---|
| given, and the first of its chain | along itself |
| given, and it shares the chain with one given before | along the chain. Where it runs against the chain and its set names the same two lengths the other way round, it asks for the same chamfer. |
| taken up by the propagation, also beyond a kink, where the blend begins a chain of its own | in the direction in which the propagation came to it |

So a length stays on its side over every joint, whichever way the curves of the Edges run, and the check of a joint asks each Face for the length the band has there.

### A contact point beyond the rim of its Face

A sharp rim is notched, as by every chamfer ([fillet-radius.md](fillet-radius.md)). Over a smooth rim the contact point goes on where it crosses the rim on its way along the Edge: it runs on over the Face beyond with the same lengths, whatever Face that is, as the contact of a ball does. The rim of the chamfer has no step there.

Where the contact point lies beyond the rim along the whole Edge, there is no such crossing, and the Face beyond decides:

| The Face beyond | What happens |
|---|---|
| is the next support of the chain on the same side | The contact point lies on it: the band of the next Edge stands there with the same lengths, and the two bands meet at the joint. |
| is any other Face, and the chord on the two Faces of the Edge passes through it before it ends (an older outer round beside an outer Edge) | The chamfer keeps that chord, and the Face beyond trims it. |
| is any other Face, and that chord ends before it reaches it, or on it (an older inner round beside an outer Edge, or a Face that continues the surface) | The contact point lies on it, at its length from the Edge. |

The second row is what the two lengths mean to whoever sets them: they are set on the two Faces of the Edge. Going on over any smooth skin would hold the distances from the Edge as well, but it can take away more than was asked: on a plate 0.5 thick with a small round at its lower rim, a chamfer of 1.0 down and 0.4 across would find its lower contact point on the underside, 0.87 inside the side, and cut the whole side off along a chord that leans the other way. In the third row there is no such choice: the chord on the two Faces of the Edge ends inside the Body under the round, and nothing could trim it. The rule holds at an inner Edge as well, with the material and the air exchanged.

A chamfer that is built again after a change of the Body keeps its lengths on whatever Face its contact has moved to ([local-face-operations.md](local-face-operations.md)).

### At the ends

The band ends where the boundary of each Face passes its contact curve, also beyond the end of the Edge ([The end of a chain](fillet-radius.md)). For a chamfer measured from its Edge the walk along that boundary asks for each point: which plane across the Edge holds it, and does it lie nearer to the Edge than the contact point of that plane, or farther? The first place where it is as far is the cap point. No band is needed for that beyond the end of the Edge.

### Built again

A chamfer measured from its Edge is recorded with its lengths, or its length and its angle, and on which Face each of them lies. When a local operation changes the Faces beside it, it is taken out and built again with the same measures on the new Edge, whatever the angle is then ([local-face-operations.md](local-face-operations.md)). Mirroring swaps the sides, scaling scales the lengths and leaves the angle.

## Open

1. **The reason at a chain that ends at an Edge whose Faces turn by less than the angle.** Beyond the joint the Faces go on towards the place where they turn by just the angle, and there the length beside the angle grows without bound: the band folds or ends before a cap is found, and the chamfer says `Blend.TooBig` although no smaller length builds, where it should give the reason of the Edge beyond. The search for the first contact point there also takes many steps, up to seconds at a hundredth of the size.
2. **A crease that begins at a joint of the chain,** as between two walls of a loft from a circle to a square: at the joint the walls are tangent, above it they turn against each other. Where the crease rises in the plane across the Edge, both bands have the same cross section at the joint, and their contact curves lie on each other instead of crossing there, so that no mitre is found: `Blend.IntersectionFailed`. Where it leaves that plane to one side, the contact point of one band has to pass over the crease beside the joint, and `Blend.NoCap` comes out. Such a chamfer is refused at any size at which the walls have turned against each other by more than the tolerance at its contact points. An equal chamfer meets in a mitre there, since its ball touches the two walls in two points.
3. **The reason where the chord leaves the Body.** Whether the chord leads into the Body can be read off the Face at each contact point, and whether it cuts the Edge off, off the point of the Edge. The first is not asked: that such a chamfer is refused comes from what the pieces of its band meet, so that beside `Blend.WrongMaterial` it is `Check.LoopsCross` on some parts. The second is asked, but the refusal is `Blend.UnresolvedSection` and not a limit of the size.
