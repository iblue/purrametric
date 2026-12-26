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
- Whether an angle can be had is asked of that chord alone, and not of the angle between the Faces at the Edge. A plane other Face that turns by no more than the angle is missed at every length, and so is one that bends away from the chord. One that bends towards the chord meets it all the same: from a flat on a ball of radius 20, which opens by 30° against the ball, a chord of 40° that starts 2 inside the Edge leaves the ball 11.36 beyond it. The way over the other Face stays in the plane across the Edge: at the lowest place of the rim of a rod cut obliquely, whose Faces turn there by 38.4°, a chord of 40° runs down inside the rod and meets the wall on its other side. That is no contact of this Edge, and the chamfer would take the rod apart down to its base.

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
| An angle, and at a place where the Faces turn by no more than it the chord does not meet the other Face | Refused, `Blend.AngleMisses`: a smaller angle is needed. The place is named, and it is asked first where the Faces turn least. |
| An angle, and the other Face bends towards the chord until it meets it | The chamfer is built, however little the Faces turn. Where the Face ends before that at a sharp Edge and only its continuation meets the chord, the Face after it trims the chamfer. |
| An angle, the Faces turn by more, and a curved other Face bends away before the chord at the asked length meets it | Refused, `Blend.TooBig`: a shorter length meets it. |
| A Face bends back before the length is reached, or the two Faces cross before it | Refused, `Blend.TooBig`: no point lies so far, or the contact points pass each other. |
| The Edge bends more tightly than a contact point is far, on its inner side, and the chain goes on beside it | The band folds over itself, and the chamfer is [what all its cross sections take away together](blend-folds.md): the bands beside the arc meet in a sharp Edge. Refused with `Blend.Unsupported.Fold` where that trim is not built. |
| The same, and the Edge is alone in its chain | Refused, `Blend.TooBig`, where it bounds the Face alone and the contact point there runs back at every place, as on the rim of a rod: the whole Face goes. Elsewhere refused with `Blend.Unsupported.Fold` ([When a blend is too big](blend-folds.md#when-a-blend-is-too-big)). |
| The Faces become tangent at an end of the Edge | Refused, `Blend.CannotRunOut`: the chamfer keeps its lengths there and has no depth. |
| A chosen Edge goes on tangentially in an Edge that cannot carry the chamfer, e.g. since the Faces become tangent at its far end, or since the chamfer would move away from it ([Where a chain ends](#where-a-chain-ends)) | The chain ends at the joint, [as for every blend](#how-the-chamfer-ends-there): a wall there that reaches both contact Curves ends it, and only where none does a flat end Face. Where neither can, it is refused with the reason of that Edge. |
| A contact point goes on over a Face that rises beyond the rim, e.g. an older inner round, and the chord leaves the Body | Refused, `Blend.TooBig`: under a part of the chord there is nothing to take away. |
| The chord leaves the Body only beyond the end of the Edge, before the contact points come to the Face that ends the chamfer | Refused, `Blend.CannotExtend`: along the Edge the lengths hold, but the band cannot go on as far as it has to. |
| The chamfer fails on the Body as it is, and an older round built again after it takes the whole Face beside it ([An older round in the way](#an-older-round-in-the-way)) | Refused with the reason for which it failed on the Body as it is. |

A limit is a proof about the size: a chamfer a little smaller is built, unless something else stops it.

A chord leaves the Body for example beside a flat Face that runs out between its Edge and the hollow round at the foot of a wall, as beside a countersink that reaches a rib. Towards the end of the Edge the flat Face gets narrower than the length, and the point at the length lies on the round. Once it has come about to the bottom of the round, the chord from there to the other contact point bridges the hollow and runs outside the Body, for 1.5 and 0.6 beside a round of 0.5 by up to 0.065. No chamfer has these lengths there. Before, one was built whose contact points came ever closer to the Edge, down to 0.16 instead of 0.6 and 1.43 instead of 1.5.

Whether it does so on the Edge or only beyond it is told apart on the ridge between two bores of radius 7 that cross at 30°. It opens towards the crossing, and with it the chord of a chamfer of 3 by 1.2 comes to lie flatter on the walls, until it leaves the Body 13.33 from the crossing. A hole around the crossing ends the ridge, and the contact points reach the wall of the hole up to 0.3 closer to the crossing than the Edge does.

| Radius of the hole | The chord leaves the Body | |
|---|---|---|
| [14](../kernel/parts/bugs/chamfer-3-by-1-2-of-the-ridge-between-two-crossing-bores-up-to-a-hole-r-14.test.toml) | nowhere: the contact points reach the hole 13.71 from the crossing | built |
| [13.3](../kernel/parts/bugs/chamfer-3-by-1-2-of-the-ridge-between-two-crossing-bores-up-to-a-hole-r-13-3.test.toml) | beyond the end of the Edge, between 13.3 and 12.99 from the crossing | `Blend.CannotExtend` |
| [12](../kernel/parts/bugs/chamfer-3-by-1-2-of-the-ridge-between-two-crossing-bores-up-to-a-hole-r-12.test.toml) | on the Edge, at its end by 0.0033 | `Blend.TooBig` |

### What one place of the Edge proves

The measures determine both contact points in the plane across the Edge, and with them the chord. So a single place where there is no such chord proves that the chamfer does not exist, whatever the rest of its band does and however far its construction came. The places asked are the one where the Faces turn least, before anything is built, and those at which a construction failed. Where it failed all along the Edge alike, as at a [fold](blend-folds.md#when-a-blend-is-too-big), these are the ends of the Edge and the places between eight equal parts of it. At an end of the Edge a Face can stand across it, and the plane there would run along the rims of the Faces beside the Edge, so the place just inside is asked.

The proof is the definition itself, walked: on each side of the Edge a way leads over the Body in the plane across the Edge, and the first point of it at the length, or on the chord at the angle, is the contact point. The way is the curve in which the plane cuts one Face after the other.

| Where the way comes to | It goes on |
|---|---|
| a smooth Edge | over the next Face. The continuation of the Face it leaves counts for nothing there, even if the chord met it: the Body does not go on along it. |
| a sharp Edge | over the continuation of the Face it leaves, as the band takes it, for an angle as for a length. The Face after it trims the chamfer, so it does not matter how far beyond the Body the continuation meets the chord. |
| the Edge of the chamfer | not at all: it has come around the Body. |

| In the plane across the Edge | What it proves |
|---|---|
| Both contact points lie on their Faces, and the chord cuts the Edge off | Nothing: here is a cross section. |
| Both lie on their Faces, and the chord runs through the Edge or over it | `Blend.TooBig` |
| Both lie on their Faces, and from one of them the chord leaves the material, or the air at an inner Edge | `Blend.TooBig` |
| A way never comes to its contact point: it leads back to the Edge, or closes on the continuation of a Face, or runs on there straight, along the chord or away from it | `Blend.AngleMisses` for the way beside the angle where the Faces turn by no more than the angle, otherwise `Blend.TooBig` |
| A way cannot be followed: it runs along an Edge or through a Vertex, or on the continuation of a Face it ends with the data of the surface, or leaves the size of the Body in a bend that may come back to the chord, or it comes to the chord from the other side of its line, which it has crossed behind the start of the chord | Nothing. |

So a chord is proven to miss in three ways. Each has a plain shape with an angle on either side of its limit, and between the two the angles for which the chamfer is refused with another reason:

| The way on the side beside the angle | Builds | In between | Proven to miss |
|---|---|---|---|
| runs on straight, along the chord or away from it: two plane walls that turn by 30° | [at 29°](../kernel/parts/bugs/chamfer-0-2-at-29-degrees-of-an-edge-whose-faces-turn-by-30-degrees.test.toml), 5.56 from the Edge | – | [at 30°](../kernel/parts/bugs/chamfer-0-2-at-30-degrees-of-an-edge-whose-faces-turn-by-30-degrees.test.toml): both are parallel |
| leads back to the Edge: a flat of radius 10 on a ball, the length on the ball | [at 27°](../kernel/parts/bugs/chamfer-2-at-27-degrees-on-a-ball-beside-its-flat.test.toml), 8.88 from the Edge | from 27.6° on the contact points lie beyond the middle of the flat: `Blend.TooBig` | [at 31°](../kernel/parts/bugs/chamfer-2-at-31-degrees-on-a-ball-beside-its-flat.test.toml): the chord comes to the plane of the flat 31.6 from the Edge, and after 20 the flat has ended at the other side of the same Edge |
| closes on the continuation of the Face: a groove that falls off by 30° | [at 25°](../kernel/parts/bugs/chamfer-0-04-at-25-degrees-beside-a-groove-that-falls-off-by-30-degrees.test.toml), up to 25.2° | from 25.3° on the chord passes the groove by, and a smaller length would meet it: `Blend.TooBig` | [at 31°](../kernel/parts/bugs/chamfer-0-04-at-31-degrees-beside-a-groove-that-falls-off-by-30-degrees.test.toml): no length does. [At 60°](../kernel/parts/bugs/chamfer-0-04-at-60-degrees-beside-a-groove-that-falls-off-by-30-degrees.test.toml) the way crosses the line of the chord behind the point the chord starts at, in the air, and goes on |

A length has a second place where the first Face ends at a smooth Edge: the point of its continuation, which the chamfer keeps if the next Face trims it ([below](#a-contact-point-beyond-the-rim-of-its-face)). Then the refusal has to hold for both. An angle has none: a chord trimmed by the next Face runs through that Face, so the way over it meets the chord there.

The chord leaves the material where one of its points lies over the Face of the contact point by more than the tolerances. That it rises over the tangent plane there is not enough: the Face may bend up to it, or end at a smooth Edge beyond which the next one does.

Between the twisted walls of a [loft](../kernel/parts/bugs/chamfer-0-4-at-11-degrees-between-twisted-walls-that-turn-by-10-degrees-at-the-bottom.test.toml) that turn by 10.4° at the bottom and by 84.7° at the top, a chamfer of 0.4 at 11° is built: at the bottom the second wall, 5 wide, goes on beyond its end until it meets the chord 5.8 from the Edge, and the wall after it trims the chamfer there, as it does beside a plane Face narrower than the second length. At [40°](../kernel/parts/bugs/chamfer-0-4-at-40-degrees-between-twisted-walls-that-turn-by-10-degrees-at-the-bottom.test.toml) they meet 31.6 from the Edge, farther than any point of the Body, and the chamfer exists all the same.

The surfaces of the two Faces beside the Edge alone prove nothing, also where they keep their shape along it, as two planes along a line: where they hold no contact point, a Face behind them may. An angle on a Face that a smooth round continues finds its contact point on the round.

An Edge where nothing is proven and no band is found stays `Blend.UnresolvedSection`, which says of the size nothing.

On an Edge that was chosen the proof says that the chamfer asked for does not exist. On one that the propagation took up it says less: the chamfer cannot run along the whole chain, but it may still end before that Edge, for which nothing but a Face that closes it there is needed. So the error tells the two apart: the Edge with the missing cross section stands alone where it was chosen, and is followed by the chosen Edge it was taken up from where it was not ([a corner that goes on to the rim of a bore](../kernel/parts/bugs/chamfer-0-002-at-60-degrees-up-a-corner-that-goes-on-to-the-rim-of-a-bore.test.toml)). The same holds for a round (`Blend.TooBig`, `Blend.UnresolvedSection`) and for `Blend.CannotRunOut`.

### Where a chain ends

A chamfer given by a length and an angle stands beside its Edge where the Faces turn by more than the angle: with the length both contact points come to the Edge. Where they turn by no more, the chord meets only a second Face that bends back to it, at a distance that has nothing to do with the length. Such a chamfer is built on an Edge that is asked for. The propagation takes up the next Edge of a chain only as long as the chamfer stays what it is:

| At the joint the Faces turn | Along the next Edge they turn | The chain |
|---|---|---|
| by more than the angle | by more everywhere | goes on |
| by more than the angle | somewhere by no more | ends at the joint: farther along the next Edge the chamfer would move away from it and cut off something else |
| by no more | in any way | goes on, unless the chord is proven to miss: the contact point is far from the Edge already |

On the rim of a [counterbore sunk into a narrow chamfer](../kernel/parts/bugs/chamfer-0-1-at-60-degrees-on-the-rim-of-a-counterbore-sunk-into-a-narrow-chamfer.test.toml), whose Faces turn along the next Edge from 90° to 45°, a chamfer of 0.1 at 60° so ends at the joint, although its chord would meet the continuation of the other Face 0.7 farther. If nothing closes the chain there, it is refused with the reason of the next Edge where that is proven, `Blend.AngleMisses`, and otherwise with `Blend.NoCap`.

### How the chamfer ends there

One rule holds for rounds and for chamfers of all measures: a wall that reaches both contact Curves beyond the end of the chain ends the blend. Only where no wall does may it end in a flat Face, in the plane across the Edge at its Vertex. A flat end Face in front of a wall that reaches both is wrong. How such a wall is found, and the other ends, are described in [Fillets at smaller radii](fillet-radius.md#a-chain-that-ends-where-the-edges-go-on); how the kernel tells that no wall stands behind a flat end, in [End Faces of a blend](blend-end-faces.md).

Which of the two it is can change with the size. A chamfer along the bottom rim of a loft that stands over the corner of a pocket ends at the slanted Face of the pocket's rim as long as its contact line on the bottom reaches that rim. The contact line of a larger one passes the rim by, and it ends in a flat Face.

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

### An older round in the way

Where a blend fails on the Body as it is and an older round lies in its way, that round is taken out, the blend built on the sharp Edges under it, and the round built again on the result. This gives the Body of the opposite order. A chamfer measured from its Edge is then measured on the sharp Faces, and what the older round does to it decides:

| The older round, built again | What happens |
|---|---|
| leaves a strip of the Face beside the chamfer | The chamfer ends at its contact point. |
| cuts the chamfer off before its contact point | The chamfer keeps its chord, and the round trims it, as a Face beyond a smooth rim does. |
| takes the whole Face beside the chamfer and does not reach its chord | The Face of the chamfer would go on beyond its contact point until it meets the round. That chamfer is longer than the one asked for, so it is not built: the reason for which it failed on the Body as it is stands. |

This is asked along the Edges of the Body as it is. Where only the sharp Edge under the round goes on, no length is asked for.

An example of the last row is [a slot that rises to the top of a block](../kernel/parts/bugs/chamfer-4-at-60-degrees-of-the-wall-of-a-slot-that-rises-to-the-top-above-a-round-r-4.test.toml), with a round of 4 at the foot of its wall. Towards the end of the upper Edge of the wall the round comes up to the top, and the wall beside the Edge has no height left. A chamfer of 4 on the top at 60° has its other contact point 6.93 down the wall. Before, it was built with up to 10.58, for the round took the wall away beside it.

### At the ends

The band ends where the boundary of each Face passes its contact curve, also beyond the end of the Edge ([The end of a chain](fillet-radius.md)). For a chamfer measured from its Edge the walk along that boundary asks for each point: which plane across the Edge holds it, and does it lie nearer to the Edge than the contact point of that plane, or farther? The first place where it is as far is the cap point. No band is needed for that beyond the end of the Edge.

### Built again

A chamfer measured from its Edge is recorded with its lengths, or its length and its angle, and on which Face each of them lies. When a local operation changes the Faces beside it, it is taken out and built again with the same measures on the new Edge, whatever the angle is then ([local-face-operations.md](local-face-operations.md)). Mirroring swaps the sides, scaling scales the lengths and leaves the angle.

## Open

1. **A crease that leans along the Edge, at very small lengths.** Where the Edge between two walls leaves a joint of the chain to one side, as on a loft from a circle to a square, the contact point of one band passes over it beside the joint, and the band has a piece on the next wall that is about as long as the length times the lean. Once that piece is shorter than the shortest Edge allowed the chamfer is refused, `Check.EdgeTooShort`: on the lofts tried, for lengths of 0.003 and less.
2. **A miss found late on an Edge that was taken up.** Whether the next Edge of a chain carries the chamfer is asked before the band is built, at the place where its Faces turn least and at eight parts of it. A miss that only the construction finds there refuses the whole chamfer, although the chain could end at the joint before that Edge. This concerns lengths, and angles where the contact point is far from the Edge at the joint already.
3. **A band that folds only beyond the Face that ends it.** Where a contact point lies on the continuation of its Face beyond a sharp rim, the Face after it trims the chord before that point. If the contact point runs back along the Edge there, the chamfer is refused, `Blend.Unsupported.Fold`, although the part of the band that it would use does not fold: a chamfer of these measures exists.
