# The corner of chamfers

**Status:** the flat corner is built since the corner face of chamfers (`chamfer_corner` in `pm-operations`); the choice of the mitre for a chamfer, and the rule that a translated chamfer asks for it, were decided on 2026-12-13 while building without the user, to be confirmed ([fwpart-compatibility.md](fwpart-compatibility.md), "Decided while building without the user"). The flat corner of chamfers of both convexities was asked for by the user in the bug report of 2026-12-20 ("Should generate a proper cap like selected face") and built on the same day.

## Goal

What a chamfer builds where its chamfers end together at a vertex, so that a chamfer made in this application builds what CADFS builds, and a chamfer translated from the earlier application keeps the body that application built.

## Rule

Two chamfers that end at a vertex and share a face there meet in their mitre: the line along which their two planes cut each other, from the point where their contact lines meet on the shared face. That is the general case at every vertex where chamfers end together.

A vertex is a **closed corner** where three chamfers end and every sharp edge at the vertex is one of them, whatever their convexities. The chamfer builds there, by its choice `corner`:

- **Face** (the default): a flat triangle through the three points where the contact lines meet pairwise on the three faces at the vertex. Every contact line runs on its face up to its meeting point with the other contact line there, every band ends at the straight edge between the meeting points on its two faces, and the triangle closes the corner. The triangle faces out of the material on the side its edges run counterclockwise, as every face does.
- **Mitre:** nothing more: the chamfers cut each other as they meet.

The triangle follows from what the mitre leaves, by the same steps at every closed corner:

- **One convexity:** the three mitres meet in the one point of the three chamfer planes, and the contact lines already meet on each face. The triangle cuts off the point of the mitres; each band loses the triangle of its mitre beyond the corner.
- **Both convexities:** the chamfers use the [order of a mixed corner](fillet-centres.md#mixed-corners). With the minority first (the single concave edge where two convex edges of an end face meet a notch), the band of the minority runs through to the third face between the two bands of the other convexity, which cut its end, and the contact lines of those two bands on the third face stop at it short of their meeting point. The contact lines run on to their meeting point, the band of the minority ends at the edge between its two meeting points, the bands of the other convexity grow up to the triangle, and the third face gives up the corner between its contact lines and the band of the minority. Against the mitre the corner loses the pyramid over the end of the band of the minority whose apex is the meeting point on the third face, where the minority is concave; where it is convex, it gains that pyramid (the solid and the room around it trade places, and with them the convexities).

Four or more chamfers that close a corner have no plane through the points where their contact lines meet, except by chance. A flat corner is not defined there, so under Face such a vertex is refused, under Mitre the chamfers cut each other in the mitres of every two neighbours.

For three equal chamfers of width w on three faces at right angles to each other, the triangle removes w³/12 more than the mitre: of the box of side w at the corner the mitre leaves the solid a + b ≥ w, b + c ≥ w, a + c ≥ w, of volume w³/4, the triangle the tetrahedron a + b + c ≥ 2w, of volume w³/6.

For one concave and two convex chamfers of width w on three faces at right angles (the end of a block with a notch along it), the triangle removes 2w³ more than the mitre: the end of the band of the concave chamfer is the trapezoid between its contact lines, w·√2 wide where the convex contact lines on the two side faces cross it and 3w·√2 wide on the end face, w long, of area 2√2·w²; the meeting point on the end face lies 3w/√2 above its plane, and the pyramid holds 2w³. Two concave and one convex chamfer (the foot of a vertical edge of a block on a plate) keep 2w³ more than the mitre.

## Cases

| At the vertex | Face (default) | Mitre |
|---|---|---|
| two chamfers that share a face, another sharp edge at the vertex not cut | the mitre of the two | the same |
| three chamfers of one convexity, every sharp edge at the vertex cut (a closed corner) | the triangle through the three meetings of the contact lines | the three mitres, meeting in the point of the three planes |
| three chamfers of both convexities, every sharp edge at the vertex cut (a closed corner) | the triangle through the three meetings of the contact lines, after both rounds | the two rounds in the order of the blend (`MixedOrder`): the band of the minority runs through to the third face |
| three such chamfers of one call, with another face in what the triangle takes away or fills | the triangle, cut off where that face stands ([below](#another-face-in-the-corner)) | as without that face |
| three such chamfers of different calls (two Chamfer features) | each ends at what the earlier ones left, no triangle | the same |
| four or more chamfers, every sharp edge cut | refused, `Unsupported.Vertex` | the mitres of every two neighbours |
| three or more chamfers, another sharp edge at the vertex not cut | the mitres of every two neighbours | the same |
| chamfers of both convexities, no closed corner | the two convexities in two rounds, in the order of the blend (`MixedOrder`) | the same |

The triangle is refused (`Unsupported.Vertex`) where the corner does not have this shape after the rounds: the three faces at the vertex and the band of each chamfer between two of them are not found next to the corner, a contact line that has to run on to its meeting point is not straight or does not meet the other one, the three meeting points do not span a plane, or a band does not hold the straight edge between its two meeting points (on a cone with different offsets it is no generator).

## Another face in the corner

(2026-12-21, after the report 2026-12-21-221902.) Where the band of the minority runs through to the third face, the triangle takes away the pyramid over the end of that band, or fills it. Its apex is the meeting point of the contact lines on the third face, and at a slanted wall that point can lie outside the face: a wall leaning by 20° over a post of the width b loses it for a chamfer wider than b / (1 / cos 20° + tan 20°). The corner used to be closed by rerouting the loops of its six faces all the same, which gave a face whose loops cross (`Check.LoopsCross`).

**Rule: the flat corner is the body with mitres less that pyramid, or with it, as far as the body goes there.** That is the general case (`Pyramid::close` in `chamfer_corner/solid.rs`): a boolean with the pyramid as a solid. The solid changes steadily with the width, also where the tip crosses the edge; ending in mitres there instead would let it jump by 2w³. Rerouting the loops stays the special case. It holds where every other face of the body lies apart from the pyramid: its box does not reach it, or it is plane and the whole pyramid lies on one side of it.

| An edge of the third face that a contact line crosses before they meet | The pyramid is taken away | The pyramid is filled |
|---|---|---|
| convex: the third face ends there | it ends with the material; the third face falls into two | it is cut off at the plane of the face beyond, flush with it |
| concave: a wall stands on the third face | it is cut off at the plane of the wall, which stays | it ends in the wall |
| smooth | refused, `Unsupported.Vertex` | refused |

A hole or a boss in the pyramid needs no rule of its own: the boolean leaves the hole and what stands beside it. Refused (`Unsupported.Vertex`) are a corner with a band or a third face that is not plane, a face beyond that is not plane where the pyramid has to be cut off at it, and a boolean that fails or leaves pieces.

The bands gain faces in their own planes, which are merged into them and record the contact line on the third face like the one they continue, so that a local operation takes the corner out and builds it again.

Tests (`chamfer_corner/tests.rs`): the general case against the special one, with the solid and the room around it trading places; the lid ending, and a wall standing on it, before the tip, each against the volume of the pyramid without its tip in closed form; the tip brought across the edge in steps down to 10⁻⁶ mm; a hole in the tip.

## Two Chamfers meeting across a crease

The simultaneous construction has priority. Where both supporting Faces turn at a Vertex, the two Chamfers may have no common mitre. A contact Curve can miss the continuation of the opposite Chamfer even though each Chamfer can end on a section across its own rail.

| Condition | Construction |
| --- | --- |
| A Chamfer ends at a crease with no paired mitre | Use the rim where it closes the end. Otherwise try a cross section at the crease. |
| A simultaneous pass fails to form the mitre and exactly two distinct Chamfer chains end there | Cut one chain first, then locate the remaining Edges on the resulting Body and cut the remaining chains together. Try the chain with the least Edge ID first so that selection order cannot decide which result wins. |
| The first order fails | Retry from the same input with the other chain first. |
| Both orders fail, or the joint involves other chains, a Fillet or a returning chain | Keep the original error. |

The retry uses the same two rounds and Edge lineage as a corner of mixed convexity. It makes at most two further attempts, each with a fresh World and two rounds. Successful simultaneous joints incur no search for alternative orders.

## A mitre beyond the contact lines

Two chamfers that take different lengths of the two walls at an inner corner of an outline (the Edge between the walls is concave) meet in a line that leads from the meeting point of their contact lines on the shared Face down through the material: the shallower one ends at its contact line on its wall, the deeper one goes on below it up to the plane of the other wall. That line can leave the bands between the contact lines of both. For 1 on the shared Face and 0.7 on the wall against 0.7 and 1 it does so where the walls open by about 120° or more; the same happens with material and air exchanged, at an outer corner of a boss, along whose foot both chamfers run.

A cut of the Surfaces of two blends beyond the contact Curves of one of them is no part of the result as a rule: there a blend is only its own continuation. It is a mitre where both blends take material away on both sides of it, or both fill:

| The two Edges | The middle of the cut lies | The cut |
|---|---|---|
| share a Vertex, both convex | in the material of the Body as it was | a mitre: both take away there, and what they leave is bounded by the Surfaces of both |
| share a Vertex, both concave | in the air | a mitre: both fill there |
| share a Vertex | on the other side of the boundary of the Body, or on it | none: nothing is taken away or filled |
| share a Vertex, one convex and one concave | anywhere | none: the two convexities are cut in two rounds |
| have no Vertex in common | anywhere | none: the continuation of a blend beyond its mitre meets a third blend |

The two Surfaces cut each other in one Curve, which the points where it crosses the Body divide into several cuts. One of them in the first or second row makes the whole Curve the mitre: its other cuts, along the boundary of the Body and past it, split both blends where nothing of either stays. Without them the split would end inside a blend. At the corner of a bore the mitre of two rounds begins tangentially to the Edge between the two walls and runs within the tolerance of it at first (over 1.7·10⁻³ at r = 10), and it goes on beyond the far side of a thin wall.

The rule holds for rounds as well. A wall thinner than the radius of the round of its rim has no contact line on its far side, and the mitres of the rounds cross it; the rounds of two Edges opposite each other at a Vertex of four, which roll on two bands of a chamfer, meet over the mitre of that chamfer.

Tests (`blend_tests.rs`): two chamfers of 1 by 0.7 with every order of their lengths, and equal chamfers, at inner and outer corners of 10° to 170°, and rounds of 1 by 1 and 1 by 0.7 there, against the volume in closed form. The smaller the opening, the farther beyond the Vertex the mitre begins ([fillet-centres.md](fillet-centres.md)): 11.4 widths at 10°.

## What the reference and the earlier application build

- **CADFS** builds the triangle: in the part `00857889` of the library ([library-goal.md](library-goal.md)), a block chamfered on every edge, each of its eight corners is a triangle in the plane through the points at the chamfer distance on each two faces of the corner.
- **The earlier application** builds the mitre at every vertex where its chamfers end together. Measured with its kernel (`tools/fwpart_compat/earlier.mjs`): a block of 20 × 10 × 5 whose three edges at one corner are chamfered by 1 has 983.25, the mitre (the triangle gives 983.1667); the tutorial part `tut-chamferAll`, a cube of 40 chamfered by 3 on every edge, has 62002.0, against 61984.0 with the triangle, eight times 3³/12.

## The rule for translated parts

A chamfer translated from the earlier application asks for the mitre, so that the part keeps the body it had. A chamfer made in this application builds the triangle of the reference; the page of the chamfer keeps the corner of a chamfer it edits and does not offer the choice, as it keeps the body a translated fillet reads its tangential edges from.

## Where it is built

- `pm-operations`: `CornerStyle::Mitre` in `BlendOptions::corner` builds no corner face (`chamfer_corners` in the module `chamfer_corner`, `sphere_corner` in the module `trace`). The closed corners are found on all chains before the first round and closed after the last one (`cut_corners`).
- `pm-features`: `ChamferCorner` on `ChamferFeature` (`with_corner`, `corner`), passed to the blend as its corner style.
- `pm-api` and `pm-protocol`: the field `corner` of the chamfer in the file, written only for the mitre, and in the protocol (version 99).
- `pm-fwpart`: the translation of an old `chamfer` asks for the mitre.

Tests: the blend's mitre at three chamfers (`the_mitre_is_still_asked_for_explicitly_at_three_chamfers`); the block chamfered on every edge with both corners, against the volumes above, and the lid of the block, where only two chamfers meet at each corner and the choice changes nothing (`chamfer_tests.rs`); the translation of three chamfered edges at a corner against the earlier kernel's 983.25 (`pm-fwpart`); the part tests `chamfer/three-edges-at-a-corner` (the triangle) and `chamfer/three-edges-at-a-corner-with-a-mitre`; the corners of both convexities against the mitre, at the end of a block with a notch and at the foot of a block on a plate (`chamfer_tests.rs`), and the part tests `chamfer/mixed-convexity-at-a-vertex` and `bugs/report-194915-chamfer-cap-at-a-corner-of-both-convexities`.
