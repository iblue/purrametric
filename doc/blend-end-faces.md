# End Faces of a blend

A chain of blended Edges ends at a Vertex where it does not go on: the selection leaves the next Edge out, the next Edge was refused, or no Edge continues the chain. Faces around the Vertex close the band there, or the end gets a flat Face of its own in the cross section through the Vertex. This page states when such a flat end Face may stand. How each kind of end is built stands in [Fillets at smaller radii](fillet-radius.md#a-chain-that-ends-where-the-edges-go-on).

## Goal

A flat end Face stands only where the band is open: where no Face of the Body, nor several of them together, reach from the one contact to the other. Beside Faces that do reach, a flat end is wrong, however well it is sewn. In front of them a rest of what the blend has to take away stays (at a concave Edge: a gap that it has to fill), and behind them it takes too much. A blend whose finished Body holds such a Face is refused, and the refusal names the Vertex, a Face of those that close the band, and the two points at which both contacts come to them.

## Principle

**Whether something ends the band is asked apart from how the end is built.** The search for a cap needs rims that go on far enough, contacts that meet them and cuts that can be sewn. Where one of these fails it finds no cap, although one is there. The question therefore has an answer of its own, from the ball and the Body alone. From the end of the last Edge on the ball rolls on over the Surfaces of both supports, and across smooth Edges onto the next Face, as anywhere along a chain. It keeps the size it has at that end, also where the size changes along the Edge: the course of the sizes says nothing about what comes beyond the Edge. What is left of the cross section in the Body, place after place, tells whether the band is closed.

| Answer | The flat end Face |
|---|---|
| Nothing ends the band. | Stands. |
| A Face ends the band, or several do together. | Refused with `WallBeyondEnd`: the Vertex, a Face of those that end it, and where each contact comes to them. |
| Not to be told: a cut with the Body fails, no cross section stands at the Vertex, or a Face beyond its rims does not surely cut every section. | Stands. A question without an answer proves nothing against it. |

Every flat end Face of a round or a chamfer, and every end of one at which the search finds no cap and that would be refused for it, is asked at one [place](../kernel/crates/operations/src/blend/trace/wall_ahead.rs), whichever step of the search has made it.

**Only what is left in the finished Body is refused.** The question is asked while the sheet of the blend is laid out, before it is sewn into the Body. The sheet can hold a flat end Face that the Body never gets: the sewing cuts it away with everything that lies behind a wall which crosses the band before it, and where convex and concave Edges are blended one after the other, the later blend can take the end of the earlier one. So the answer stays with the end Face and decides only once the whole blend is built. A blend that fails after such a Face was laid out is refused with `WallBeyondEnd` as well: that Face is wrong for a known reason, and what fails after it can be a consequence.

## What ends a band

The rows are asked from top to bottom. A contact leaves its supports for good where it crosses an Edge that is not smooth for the ball.

| Around the end of the chain | Answer |
|---|---|
| Another Edge between the supports leaves the Vertex along the chain, with a kink of at most 5 degrees, and its Faces meet those of the last Edge across creases of at most 5 degrees. | Nothing: the chain ends by the choice of its Edges. 5 degrees is the largest kink over which any choice of the propagation takes the next Edge. |
| The Vertex lies on the open boundary of a sheet, and no Face stands beside either support there. | Nothing, and no end Face stands: the band ends in the boundary itself ([At the boundary of a sheet](#at-the-boundary-of-a-sheet)). |
| A Face at the Vertex has a rim there on both supports, or on what continues them, and both contacts come to it. | That Face, however slowly it crosses the band. |
| The same, but one of the contacts passes the rim of that Face by, and the Face looks back at the chain (concave: on). Somewhere on the chain, or beyond its start as far as the sheet holds this contact, its Surface, carried on beyond the rim, comes to the contact and cuts every section from there to where the other contact comes to the Face. | That Face: it grows over the end. |
| The same, but the Face looks on (concave: back at the chain). | Nothing by this Face: the band goes on beside it, e.g. before a side of the Body that is lower than the radius. |
| Both contacts pass the rims of that Face by. | Nothing by this Face: the band ends around it, e.g. before a block that stands around the Edge and is smaller than the blend. |
| Several Faces follow each other over sharp Edges from the one support around the Vertex to the other. Each contact comes to one of them across its rim, and between the two places these Faces, each carried on beyond its rims, cut every section together. | These Faces together, though none of them reaches from the one contact to the other. |
| One Face or several as above, but a contact only touches the rim. | Nothing by these Faces: both places are found, but the contact goes on on its support beyond the touch. |
| Both contacts leave their supports, and behind the first of the two places less and less of the section lies in the material, until nothing is left (concave: less and less outside of it). | The Faces around that place together. |
| The same, but a contact that has left its supports stands in the material itself (concave: outside of it), e.g. below a rib that rises beside the ridge. | Nothing: no Face bounds the band on that side. |
| The same, but on the way along the boundary of the supports from the Vertex to one of these places comes an Edge between both supports. | Nothing: the blended line goes on there after an interruption, and what ends the contact ends another stretch of it. |
| The same, but over more than one width of the band in all the Faces take less from it than a wall at 5 degrees would. | Nothing: the Faces run along the band and leave a narrower ridge of its own beside them. What ends that ridge ends another Edge. |
| A Face stands at the Vertex beside one support, and another Face stands between it and the other support. | Nothing by this Face alone. The two Faces together are asked as in the rows above. |
| A contact never leaves its supports, or no cross section stands any more before both have left them. | Nothing: the band ends by itself. |

**One wall or several.** One Face that both contacts reach is a wall at any angle. A bore of radius 10 that lies 1.04 mm beside a pin of the same radius leaves the band of a round of 1 mm slowly: its Surface comes to the second contact 13 mm beyond the Vertex, and the round ends in the bore. Such a wall may also turn away from the second contact for a while: it ends the band as long as it crosses every section on the way there. Several Faces have to cross the band to end it. The rib that grows out of a support, and the ledge beyond which only one support goes on, cut every section too, but in its middle, and the rest runs on along them.

One Face can close the blend at both ends of a chain. Beside a support that is lower than the ball everywhere, its two cuts meet in the middle, and the blend is cut off by that Face all along ([A cliff beside a notch](fillet-centres.md#a-cliff-beside-a-notch)).

Two ends that look alike are told apart by how much of the section is left. At both a Face begins at the Vertex without a width, between two Edges that go on along the chain, and takes most of the section away. At a chamfer of 2 mm in the inner corner beside a rounded boss 11 % are left where the first contact leaves its support, 4.6 mm beyond the Vertex, and nothing from 6.6 mm on: the wall ends the band. At a round of 1.8 mm beside a slope 5 % are left at the first contact, 4.2 mm beyond the Vertex, and 3.3 % stay all along the next 30 mm: the slope never comes to the second contact, and a narrow ridge goes on beside it.

**Before and beyond the Vertex.** A contact comes to a Face across its rim. Once one of them has, the Surface of a Face that looks back at the chain counts for the other one beyond its rim as well, before the Vertex: the blend works between its contacts as far as the section through the Vertex, and before that section only as far as such a wall and what continues it allow. A bore whose wall leans back over the blended Edge ends the band there. That place may lie on an earlier Edge of the chain, where the last one is short: a round of 1.5 mm along the rim that the tip of a blind hole cuts out of the drafted side of a plate runs into the wall of that hole, and its last Edge is 0.45 mm long. At which end of the chain a contact comes to a Face itself is told by the middle of the chain, by the length of its Edges: beyond it, the Face belongs to the other end. The Surface beyond the rim counts all along the chain, and beyond its start as far as the sheet holds the contact there, up to a mitre with another blend or a cap. The tip of a narrow blade on a disc is 2.5 mm long, and its side leans in over it at 25 degrees. The side crosses the contact of a round of 1.4 mm 0.4 mm beyond the tip, where the round goes on to its mitre with the round along the other side: it ends the band all the same. A Face that looks on is the end of the Body there, not a wall in the way of the blend: where a contact passes its rim by, the material goes on beside that Face, and the band with it.

**Every section, not the two places.** Where Surfaces count beyond the rims of their Faces, the places at which the two contacts meet them do not tell what lies between. Between them the whole way of both contacts is asked. Its meetings with the Surfaces divide it into parts, and on each part a contact has one side of the wall. The wall cuts every section exactly where the contact that came to it first stays behind it all along, and the other one stays before it. A contact that runs along a Surface, or a Surface that ends as near as the band, leaves that undecided, and the end stays as it is.

**Smooth Edges.** A contact that crosses a smooth Edge goes on over the next Face, also just before the Vertex. A wall goes on over its smooth Edges in the same way.

## At the boundary of a sheet

A sheet has no inside that would have to be closed. Where a chain ends at a Vertex of its open boundary, the band therefore gets no end Face: it ends in a free Edge, which becomes a part of the boundary.

**What decides.** At such a Vertex the boundary leaves in two directions, one on the side of each support. Each contact is followed over its support, and over Faces that continue it smoothly for the ball, and is asked what it comes to first.

- *It leaves*: it comes to the free Edges that run from the Vertex on its side.
- *It stays*: the free Edges on its side go on beside it, e.g. in line with the rounded Edge, and it never comes to them.
- *A wall*: at the Vertex a Face stands beside the support across an Edge that is not smooth.

| The one contact | The other contact | The end of the band | Built |
|---|---|---|---|
| Leaves | Leaves | A free Edge on the band from the one place to the other. Between them it advances along the band in proportion to the turn of the section. Where the boundary lies in the section plane, that is the cross section. | Yes |
| Leaves, on one side or on both only after it has crossed a smooth Edge at the Vertex | Leaves | The same: how a support is divided into Faces changes nothing. | Yes |
| Leaves | Stays | The chain ends by the choice of its Edges, as in a solid: at the cross section through the Vertex. The free Edge runs from the place where the one contact leaves to the place of the other in that section, and from there on the support back to the Vertex, along the foot of the section or along an Edge that lies in it. | No, `SheetOpen` with the Vertex and the free Edge beside the contact |
| Stays | Stays | The same section. Its foot runs back to the Vertex on both supports. | No, `SheetOpen` |
| A wall | A wall | Between the walls the boundary runs, as a gap that begins at the Vertex. A gap that goes on beyond the band leaves the band without an end there. One that closes before the band would lose its boundary, and the walls could end the band as in a solid. | No: `Unclosed` where the gap goes on, `NotManifold` where it closes before |
| A wall | Leaves or stays | The wall ends the band as far as it reaches. What follows beyond its own free Edge has no single answer: the band could end at the section there, or the wall could grow. | No, `NoCap` |

**A boundary along the band.** Where a free Edge of a support runs beside the rounded Edge at less than the reach of the contact, the contact has left the support all along and not at an end. No rule for ends applies: the support is too narrow for the size, and the round is refused as too big (`NoSection`).

**The boundary meets the Edge at a slant.** This is no case of its own. Each contact leaves at another place along the Edge, before the Vertex on the one side and beyond it on the other, and the first row holds. The flatter the angle φ between the boundary and the Edge, the farther beyond the Vertex a contact at the distance a from the Edge leaves: a / tan φ. At φ = 0 it stays. A contact counts as staying where it lies on its support in the section through the Vertex and does not leave within the length to which the band is laid beyond the Vertex, twice the radius between two planes at a right angle.

**Why a contact that stays is refused.** The section would leave a step of the size of the round in the opening, which nobody who picks the Edge expects and beside which a Face that filled the opening before no longer fits: not building is better there than a surprise. The message names the Vertex and the free Edge and says what helps: closing the opening first with Knit, or rounding the Edge before the opening is made.

One [place](../kernel/crates/operations/src/blend/trace/rim.rs) decides all rows that end in a free Edge. Its [unit tests](../kernel/crates/operations/src/blend/trace/rim_tests.rs) go through the rows on two planes, where the ends and the area are known by hand.

## Limits

| Limit | What it means |
|---|---|
| Beyond the mitre or the cap at the start of the chain nothing is asked. | A wall that leans back so far that its Surface comes to the line of the other contact only there stands across the whole band. It is not seen, and the flat end stands: the front of a block that turns outwards by 10° at the Vertex comes to the line of a contact 2 mm from the Edge 11.3 mm before the Vertex, on an Edge of 10 mm whose other end is square. |
| Beyond the Vertex a Face beyond its rim does not count. | A wall that looks back at the chain, to which one contact comes, and whose Surface the other one meets only beyond the Vertex, beside the Face, is not seen, and the flat end stands. |
| A Face beyond its rim counts only as far as its Surface goes. | Where the Surface of a freeform Face ends before it comes to a contact, the wall is not seen, and the flat end stands. |
| Faces that follow each other are known only where the search for a cap has found the places of both contacts on their rims, and where none of them supports another blend of the same feature. | Two walls that lean together, so that a contact would meet the second one only beyond its rim, are not seen: beyond the size at which that begins, a flat end stands in front of the same walls. |
| Several Faces count as they are, without what would continue them. | Where two Faces rise from the Vertex, one from each support, and only their continuations would meet above the band, the flat end stands. |
| The section is asked at 8 places per width of the band. | An opening between several Faces that is shorter than an eighth of the width can be missed: the blend is refused although it is open there. |
| Several Faces that cross the band at less than 5 degrees over more than a width count as running along it. | The flat end stands in front of them. |
| Beyond the Face of a support the ball rolls on the Surface that continues it. For a freeform Surface that is a [convention of the kernel](nurbs-extension.md), at about every fourth flat end. | The blend is built on the same continuation, so the question and the result speak of the same shape. |

In none of these cases does the guard refuse a flat end that is right: what it does not see leaves an end as it was.

Not asked are ends that something else decides: the flat Face of a corner, which stands where the ball rests between the Faces of that corner; the section in which two blends meet, at which no Face is made; and an end where the wall itself lies in the section or grows over the end.

## Checks

The [unit tests](../kernel/crates/operations/src/blend/trace/wall_ahead_tests.rs) ask the question at the end of an Edge of a block whose end Face is upright, turned, below a bore, behind a groove, bent away from the band for a while, parted into two Faces, under an overhang, or that of a block around the Edge, for a round and a chamfer, and compare the answer with the shape that was made. The bore beside the pin is blended as a whole and has to be refused without a change to the Body.
